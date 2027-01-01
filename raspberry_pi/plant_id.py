"""One pot per frame. No network on a local hit. No actuator access."""
import argparse
import json
import math
import os
from pathlib import Path
import sqlite3
import time

import cv2
import requests

DB = Path(__file__).with_name("virabot.db")
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
URL = "https://my-api.plantnet.org/v2/identify/all"
MIN_SCORE = 0.80


def connect(path=DB):
    db = sqlite3.connect(Path(path).resolve().as_uri()+"?mode=rw", uri=True, timeout=10)
    db.row_factory = sqlite3.Row
    db.execute("PRAGMA foreign_keys=ON")
    db.execute("SELECT id, scientific_name FROM plants LIMIT 0")
    db.executescript("""
    CREATE TABLE IF NOT EXISTS pot_identity(
      aruco_id INTEGER PRIMARY KEY CHECK(aruco_id BETWEEN 0 AND 49),
      plant_id INTEGER NOT NULL REFERENCES plants(id),
      score REAL NOT NULL CHECK(score BETWEEN 0 AND 1),
      identified_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP
    ) STRICT;
    CREATE TABLE IF NOT EXISTS pending_identity(
      aruco_id INTEGER PRIMARY KEY CHECK(aruco_id BETWEEN 0 AND 49),
      photo BLOB NOT NULL, reason TEXT NOT NULL,
      captured_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP
    ) STRICT;
    CREATE INDEX IF NOT EXISTS by_pot_reading ON sensor_readings(aruco_id,plant_id,id);
    CREATE INDEX IF NOT EXISTS by_pot_watering ON watering_logs(aruco_id,plant_id,id);
    """)
    return db


def lookup(db, tag):
    row = db.execute("""SELECT i.*,p.scientific_name,p.local_name_ar FROM pot_identity i
                        JOIN plants p ON p.id=i.plant_id WHERE aruco_id=?""",(tag,)).fetchone()
    if not row:
        pending = db.execute("SELECT reason,captured_utc FROM pending_identity WHERE aruco_id=?",(tag,)).fetchone()
        return dict(aruco_id=tag,status="pending" if pending else "unknown",**dict(pending or {}))
    result = dict(row,status="known",source="sqlite")
    for table, key in (("sensor_readings","last_reading"),("watering_logs","last_watering")):
        record = db.execute(f"SELECT * FROM {table} WHERE aruco_id=? AND plant_id=? ORDER BY id DESC LIMIT 1",
                            (tag,row["plant_id"])).fetchone()
        result[key] = dict(record) if record else None
    result["profiles"] = [dict(r) for r in db.execute("SELECT * FROM watering_profiles WHERE plant_id=?",(row["plant_id"],))]
    return result


def identify(photo):
    key = os.getenv("PLANTNET_API_KEY","").strip()
    if not key:
        raise ValueError("missing_api_key")
    try:
        response = requests.post(URL,params={"api-key":key,"nb-results":1},
            files={"images":("plant.jpg",photo,"image/jpeg")},data={"organs":"auto"},
            timeout=(6,25),allow_redirects=False)
    except requests.RequestException:
        raise ValueError("network_error") from None
    if response.status_code != 200:
        raise ValueError(f"http_{response.status_code}")
    try:
        best = response.json()["results"][0]
        name = best["species"]["scientificNameWithoutAuthor"]
        score = float(best["score"])
        if not isinstance(name,str) or not name.strip() or not math.isfinite(score) or not 0 <= score <= 1:
            raise ValueError
        return name.strip(),score
    except (KeyError,IndexError,TypeError,ValueError):
        raise ValueError("invalid_result") from None


def register(db, tag, photo):
    current = lookup(db,tag)
    if current["status"] == "known":
        return current
    try:
        name,score = identify(photo)
        if score < MIN_SCORE:
            raise ValueError("low_confidence")
    except ValueError as error:
        with db:
            db.execute("INSERT OR REPLACE INTO pending_identity(aruco_id,photo,reason) VALUES(?,?,?)",
                       (tag,photo,str(error)))
        return lookup(db,tag)
    with db:
        db.execute("INSERT INTO plants(scientific_name,local_name_ar) VALUES(?,?) ON CONFLICT(scientific_name) DO NOTHING",
                   (name,"غير مترجم"))
        db.execute("""INSERT OR IGNORE INTO pot_identity(aruco_id,plant_id,score)
                      SELECT ?,id,? FROM plants WHERE scientific_name=?""",(tag,score,name))
        db.execute("DELETE FROM pending_identity WHERE aruco_id=?",(tag,))
    return dict(lookup(db,tag),source="plantnet")


def marker(frame):
    if frame is None:
        raise ValueError("No image")
    gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    if hasattr(cv2.aruco,"ArucoDetector"):
        _,ids,_ = cv2.aruco.ArucoDetector(DICT).detectMarkers(gray)
    else:
        _,ids,_ = cv2.aruco.detectMarkers(gray,DICT)
    return int(ids[0][0]) if ids is not None and len(ids)==1 else None


def visit(db,frame,plant_frame=None):
    tag = marker(frame)
    if tag is None:
        return {"status":"need_one_marker"}
    local = lookup(db,tag)
    if local["status"] == "known":
        return local
    ok,data = cv2.imencode(".jpg",frame if plant_frame is None else plant_frame,
                           [cv2.IMWRITE_JPEG_QUALITY,90])
    if not ok:
        raise ValueError("JPEG encoding failed")
    return register(db,tag,data.tobytes())


def retry(db,tag):
    row = db.execute("SELECT photo FROM pending_identity WHERE aruco_id=?",(tag,)).fetchone()
    return register(db,tag,row[0]) if row else lookup(db,tag)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--db",type=Path,default=DB)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--lookup",type=int,choices=range(50))
    group.add_argument("--retry",type=int,choices=range(50))
    group.add_argument("--image")
    group.add_argument("--camera",help="pi, device number, or stream URL")
    group.add_argument("--list",action="store_true")
    p.add_argument("--plant-image",help="Optional closeup of same plant with --image")
    args = p.parse_args()
    db = connect(args.db)
    def show(value):
        print(json.dumps(value,ensure_ascii=False,indent=2),flush=True)
    try:
        if args.list:
            show([lookup(db,r[0]) for r in db.execute("SELECT aruco_id FROM pot_identity UNION SELECT aruco_id FROM pending_identity")])
        elif args.lookup is not None:
            show(lookup(db,args.lookup))
        elif args.retry is not None:
            show(retry(db,args.retry))
        elif args.image:
            plant = cv2.imread(args.plant_image) if args.plant_image else None
            if args.plant_image and plant is None:
                p.error("Cannot read plant image")
            show(visit(db,cv2.imread(args.image),plant))
        else:
            if args.camera=="pi":
                from picamera2 import Picamera2
                cam = Picamera2()
                cam.configure(cam.create_preview_configuration(main={"size":(1280,720),"format":"RGB888"}))
                cam.start()
                read,close = cam.capture_array,cam.close
            else:
                cam = cv2.VideoCapture(int(args.camera) if args.camera.isdigit() else args.camera)
                read,close = lambda:cam.read()[1],cam.release
            try:
                time.sleep(1)
                last,count = None,0
                deadline = time.monotonic()+15
                while time.monotonic()<deadline:
                    frame = read()
                    tag = marker(frame)
                    count = count+1 if tag is not None and tag==last else 1
                    last = tag
                    if tag is not None and count>=3:
                        show(visit(db,frame))
                        break
                else:
                    show({"status":"need_one_stable_marker"})
            finally:
                close()
    finally:
        db.close()


if __name__=="__main__":
    main()
