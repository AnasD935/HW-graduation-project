import time
import json
from pathlib import Path
from vision_observation import observation
import live_frame
from concurrent.futures import ThreadPoolExecutor
import plant_id as pid


class Monitor:
    def __init__(self, db):
        self.db = db
        self.last = None
        self.count = 0
        self.done = None
        self.next_attempt = {}
        self.home = 4
        try:
            self.home = json.loads(Path("/etc/virabot-approval/mission.json").read_text())["home"]
        except (OSError,KeyError,TypeError,ValueError):
            pass

    def step(self, frame, now, stamp):
        tag = pid.marker(frame)
        if tag != self.last:
            self.last, self.count, self.done = tag, 0, None
        obs=observation(frame,tag) if tag is not None else None
        self.count = self.count+1 if obs else 0
        if obs:
            obs.update(time=stamp,count=self.count,cx=frame.shape[1]/2)
        # Publish a fresh camera heartbeat even while searching for a marker.
        snap=live_frame.CACHE/"vision.tmp"
        snap.write_text(json.dumps(dict(time=stamp,marker=obs,home=self.home)))
        snap.replace(live_frame.CACHE/"vision.json")
        tmp=live_frame.CACHE/"tag.tmp"
        tmp.write_text(json.dumps(obs))
        tmp.replace(live_frame.CACHE/"tag.json")
        if tag is None or tag==self.home or self.count < 4 or self.done == tag:
            return
        result = pid.lookup(self.db, tag)
        if result["status"] != "known":
            if now < self.next_attempt.get(tag, 0):
                return
            result = pid.visit(self.db, frame)
        if result["status"] == "known":
            self.done = tag
        else:
            self.next_attempt[tag] = now + 300
        return result


def main():
    from picamera2 import Picamera2
    import cv2
    cv2.setNumThreads(2)
    from threading import local
    worker=local()
    def process(frame,stamp):
        if not hasattr(worker,"monitor"):
            worker.monitor=Monitor(pid.connect())
        return worker.monitor.step(frame,time.monotonic(),stamp)
    jobs=ThreadPoolExecutor(max_workers=1)
    job=None
    camera = Picamera2()
    try:
        camera.configure(camera.create_preview_configuration(
            main={"size": (1280,720),"format":"RGB888"}))
        camera.start()
        time.sleep(2)
        while True:
            frame=camera.capture_array()
            live_frame.publish(frame)
            if job is None or job.done():
                if job is not None:
                    result=job.result()
                    if result:
                        print(result["status"],result.get("aruco_id"),flush=True)
                job=jobs.submit(process,frame.copy(),time.time())
            time.sleep(.20)
    finally:
        camera.close()
        jobs.shutdown(wait=True,cancel_futures=True)


if __name__=="__main__":
    main()
