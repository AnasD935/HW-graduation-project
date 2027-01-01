"""Local read-only ViraBot dashboard."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os, mimetypes, json, sqlite3, sys, threading, webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ADDR = ("127.0.0.1", 8765)
URL = "http://127.0.0.1:8765/#/plants"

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

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def do_GET(self):
        if self.headers.get("Host") != "%s:%d"%self.server.server_address:
            return self.send_error(403)
        route = self.path.split("?")[0]
        if route == "/api/plants":
            try:
                data = json.dumps(plants(self.server.db)).encode()
            except sqlite3.Error:
                return self.send_error(503)
            mime = "application/json"
        elif route in ("/","/index.html"):
            data = (ROOT/"dist/index.html").read_bytes()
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
        self.send_header("Content-Type",mime+"; charset=utf-8")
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

