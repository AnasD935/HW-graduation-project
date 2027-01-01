"""Latest JPEG only. Pi uses a private tmpfs directory, Windows uses local app cache."""
from pathlib import Path
import time, os, tempfile

CACHE = Path(os.getenv("VIRABOT_RUNTIME", Path(tempfile.gettempdir())/"virabot-live"))
FRAME = CACHE/"latest.jpg"
last = 0

def live():
    try:
        stamp = FRAME.stat().st_mtime
        return -.01 <= time.time()-stamp < 3
    except OSError:
        return False

def read():
    try:
        return FRAME.read_bytes() if live() else None
    except OSError:
        return None

def publish(frame):
    global last
    now=time.monotonic()
    if now-last < .19:
        return
    last=now
    import cv2
    if frame.shape[1]>800:
        frame=cv2.resize(frame,(800,round(800*frame.shape[0]/frame.shape[1])))
    ok,jpg=cv2.imencode(".jpg",frame,[cv2.IMWRITE_JPEG_QUALITY,76])
    if not ok:
        return
    CACHE.mkdir(exist_ok=True,mode=0o700)
    with tempfile.NamedTemporaryFile(dir=CACHE,delete=False) as tmp:
        tmp.write(jpg.tobytes())
    try:
        os.replace(tmp.name,FRAME)
    except PermissionError:
        Path(tmp.name).unlink(missing_ok=True)
