"""Read-only plant data, local calibration drafts and isolated bench runs."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os, mimetypes, json, sqlite3, sys, threading, webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ADDR = ("127.0.0.1", 8765)
URL = "http://127.0.0.1:8765/#/"

def plants(path):
    db = sqlite3.connect(path.resolve().as_uri()+"?mode=ro",uri=True,timeout=2)
    db.row_factory = sqlite3.Row
    try:
        return [dict(row) for row in db.execute("""
        SELECT i.aruco_id,p.scientific_name,p.local_name_ar,
               r.moisture_pct,r.raw_adc,r.measured_at_utc,
               w.logged_at_utc,w.water_delivered_ml
        FROM pot_identity i JOIN plants p ON p.id=i.plant_id
        LEFT JOIN sensor_readings r ON r.id=(
            SELECT id FROM sensor_readings WHERE aruco_id=i.aruco_id AND plant_id=i.plant_id
            ORDER BY julianday(measured_at_utc) DESC,id DESC LIMIT 1)
        LEFT JOIN watering_logs w ON w.id=(
            SELECT id FROM watering_logs WHERE aruco_id=i.aruco_id AND plant_id=i.plant_id
            AND outcome='completed' AND water_delivered_ml>0
            ORDER BY julianday(logged_at_utc) DESC,id DESC LIMIT 1)
        ORDER BY i.aruco_id""")]
    finally:
        db.close()

import live_frame, webots_api
from urllib.parse import parse_qs

def records(path, route, args):
    db = sqlite3.connect(path.resolve().as_uri()+"?mode=ro",uri=True,timeout=2)
    db.row_factory=sqlite3.Row
    try:
        db.execute("BEGIN")
        if route=="/api/summary":
            summary=dict(db.execute("""
            SELECT (SELECT count(*) FROM pot_identity) AS pots,
                   (SELECT count(*) FROM plants) AS species,
                   (SELECT count(*) FROM sensor_readings) AS readings,
                   (SELECT count(*) FROM watering_logs WHERE outcome='completed' AND water_delivered_ml>0) AS cycles,
                   (SELECT coalesce(sum(water_delivered_ml),0) FROM watering_logs WHERE water_delivered_ml>0) AS volume,
                   (SELECT count(*) FROM watering_profiles) AS profiles
            """).fetchone())
            summary['camera']=live_frame.live()
            summary['alerts']=[dict(r) for r in db.execute("""
                SELECT aruco_id,reason,captured_utc AS stamp,'Identification' AS kind FROM pending_identity
                UNION ALL
                SELECT w.aruco_id,coalesce(nullif(w.reason,''),w.outcome),w.logged_at_utc,'Watering'
                FROM watering_logs w WHERE w.outcome IN ('failed','stopped')
                AND w.id=(SELECT id FROM watering_logs l WHERE l.aruco_id IS w.aruco_id
                          AND l.plant_id IS w.plant_id AND l.outcome!='skipped'
                          ORDER BY julianday(l.logged_at_utc) DESC,l.id DESC LIMIT 1)
                ORDER BY stamp DESC""")]
            return summary
        page=int(args.get("page",["0"])[0])
        if not 0<=page<=100000:
            raise ValueError()
        tag=args.get("tag",[""])[0]
        kind=args.get("kind",[""])[0]
        if kind not in ("","Reading","Watering","Identified"):
            raise ValueError()
        if tag and not 0<=int(tag)<=49:
            raise ValueError()
        rows=db.execute("""
          WITH events AS (
            SELECT 'Watering' kind,id,logged_at_utc stamp,aruco_id,plant_id,moisture_before_pct moisture,
                   moisture_after_pct after_pct,NULL raw,water_delivered_ml ml,outcome,reason FROM watering_logs
            UNION ALL
            SELECT 'Reading',id,measured_at_utc,aruco_id,plant_id,moisture_pct,NULL,raw_adc,NULL,NULL,NULL FROM sensor_readings
            UNION ALL
            SELECT 'Identified',aruco_id,identified_utc,aruco_id,plant_id,NULL,NULL,NULL,NULL,NULL,NULL FROM pot_identity
          )
          SELECT e.*,p.scientific_name FROM events e LEFT JOIN plants p ON p.id=e.plant_id
          WHERE (?='' OR kind=?) AND (?='' OR aruco_id=CAST(? AS INTEGER))
          ORDER BY julianday(stamp) DESC,kind,id DESC LIMIT 26 OFFSET ?
        """,(kind,kind,tag,tag,25*page)).fetchall()
        return dict(rows=[dict(r) for r in rows[:25]],more=len(rows)>25)
    finally:
        db.close()


def bench_module():
    if not (ROOT/"bench_api.py").exists():
        sys.path.insert(0,str(ROOT.parents[1]/"raspberry_pi"))
    import bench_api
    return bench_api


class Handler(BaseHTTPRequestHandler):
    def local_host(self):
        return self.headers.get("Host","").split(":")[0] in ("127.0.0.1","localhost")

    def do_POST(self):
        if self.path not in ("/api/calibration","/api/bench","/api/webots","/api/mission-sim"):
            return self.send_error(404)
        if (not self.local_host() or self.headers.get("Origin")!="http://"+self.headers["Host"]
            or self.headers.get("X-ViraBot")!="dashboard"
            or self.headers.get_content_type()!="application/json"):
            return self.send_error(403)
        try:
            size=int(self.headers.get("Content-Length","0"))
            if not 0<size<=4096:
                return self.send_error(413)
            payload=json.loads(self.rfile.read(size))
            if self.path=="/api/mission-sim":
                if not isinstance(payload,dict):raise ValueError("Expected scenario")
                bench_module()
                from ros.mission_sim import run
                response=run(payload.get("case"))
            elif self.path=="/api/webots":
                response=webots_api.command(payload)
            else:
                response=bench_module().update(self.server.db,self.path,payload)
            data=json.dumps(response,allow_nan=False).encode()
            self.send_response(200)
        except (ValueError,TypeError) as e:
            data=json.dumps({"error":str(e)}).encode()
            self.send_response(400)
        except OSError:
            return self.send_error(503)
        self.send_header("Content-Type","application/json")
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Length",str(len(data)))
        self.end_headers()
        self.wfile.write(data)


    def log_message(self,*args):
        pass

    def do_GET(self):
        if not self.local_host():
            return self.send_error(403)
        route = self.path.split("?")[0]
        if self.headers.get("Sec-Fetch-Site")=="cross-site" and route.startswith("/api/"):
            return self.send_error(403)
        if route=="/api/webots":
            try:
                case=parse_qs(self.path.partition("?")[2],max_num_fields=2).get("case",["normal"])[0]
                data=json.dumps(webots_api.read(case)).encode()
            except ValueError:
                return self.send_error(400)
            except OSError:
                return self.send_error(503)
            mime="application/json"
        elif route=="/api/calibration":
            try:
                data=json.dumps(bench_module().calibration(self.server.db)).encode()
            except (ValueError,OSError):
                return self.send_error(503)
            mime="application/json"
        elif route == "/api/frame.jpg":
            data=live_frame.read()
            if not data:
                return self.send_error(503)
            mime="image/jpeg"
        elif route in ("/api/summary","/api/history"):
            try:
                args=parse_qs(self.path.partition("?")[2],max_num_fields=6)
                data=json.dumps(records(self.server.db,route,args),allow_nan=False).encode()
            except ValueError:
                return self.send_error(400)
            except sqlite3.Error:
                return self.send_error(503)
            mime="application/json"
        elif route == "/api/plants":
            try:
                data = json.dumps(plants(self.server.db)).encode()
            except sqlite3.Error:
                return self.send_error(503)
            mime = "application/json"
        elif route in ("/","/index.html"):
            page=ROOT/"ViraBot.html"
            data=(page if page.exists() else ROOT/"dist/index.html").read_bytes()
            mime = "text/html"
        elif route.startswith("/assets/") or route == "/favicon.svg":
            root = (ROOT/"dist").resolve()
            asset = (root/route[1:]).resolve()
            if root not in asset.parents or not asset.is_file():
                return self.send_error(404)
            data = asset.read_bytes()
            mime = mimetypes.guess_type(asset.name)[0] or "application/octet-stream"
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type",mime if mime=="image/jpeg" else mime+"; charset=utf-8")
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Frame-Options","DENY")
        self.send_header("Content-Length",str(len(data)))
        self.end_headers()
        self.wfile.write(data)

def server(addr=ADDR,db=Path(os.getenv("VIRABOT_DB", ROOT/"virabot.db"))):
    http = ThreadingHTTPServer(addr,Handler)
    http.db = db
    return http

def background():
    try:
        http = server()
    except OSError:
        return
    threading.Thread(target=http.serve_forever,daemon=True).start()

if __name__=="__main__":
    try:
        http = server()
    except OSError:
        if "--open" in sys.argv:
            webbrowser.open(URL)
    else:
        if "--open" in sys.argv:
            webbrowser.open(URL)
        http.serve_forever()
