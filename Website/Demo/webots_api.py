"""Loopback dashboard adapter. Only launch the bundled simulation, never ROS or serial."""
import base64,json,os,subprocess,sys,threading
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=next((p for p in (HERE,HERE/'raspberry_pi',HERE.parent/'raspberry_pi',HERE.parents[1]/'raspberry_pi') if (p/'webots/runs').is_dir()),HERE)
W=ROOT/'webots'
LIVE=W/'results'
CASES=('normal','dynamic','heights','blocked','missing','pump','slip','drift')
lock=threading.Lock()
proc=None
current=None

def binary():
    cfg=ROOT/'.webots-home'
    home=os.getenv('WEBOTS_HOME') or (cfg.read_text().strip() if cfg.exists() else '')
    if home and Path(home).is_absolute():
        exe=Path(home)/'msys64/mingw64/bin/webots.exe'
        if exe.is_file() and (W/'worlds/ThreePots.wbt').is_file():return exe

def active():
    return current if proc and proc.poll() is None else None

def command(body):
    global proc,current
    if not isinstance(body,dict):raise ValueError('Invalid request')
    with lock:
        case=body.get('case')
        if body.get('action')=='stop' and active():
            (LIVE/'stop').touch()
            return dict(stopping=True)
        exe=binary()
        if case not in CASES or body.get('action')!='start' or active() or not exe:
            raise ValueError('Simulation unavailable or already running')
        LIVE.mkdir(exist_ok=True)
        for name in ['report.json','stop','pot-1.jpg','pot-2.jpg','pot-3.jpg','pot-4.jpg']:
            (LIVE/name).unlink(missing_ok=True)
        env=dict(os.environ,WEBOTS_HOME=str(exe.parents[3]),VIRABOT_CASE=case,VIRABOT_OUT=str(LIVE),
                 PATH=os.pathsep.join([str(Path(sys.executable).parent),str(exe.parent),os.environ['PATH']]))
        proc=subprocess.Popen([str(exe),'--batch','--minimize','--mode=fast','--no-rendering',str(W/'worlds/ThreePots.wbt')],
             env=env,cwd=W,creationflags=subprocess.CREATE_NO_WINDOW,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        current=case
        return dict(started=case)

def read(case):
    if case not in (*CASES,'live'):raise ValueError('Unknown case')
    folder=LIVE if case=='live' else W/'runs'/case
    with lock:
        path=folder/'report.json'
        data=json.loads(path.read_bytes()) if path.exists() else {}
        data.update(active=active(),available=bool(binary()),frames={})
        if data.get('status') in ('Complete','Stopped'):
            for tag in (1,2,3,4):
                jpg=folder/f'pot-{tag}.jpg'
                if jpg.exists():data['frames'][tag]=base64.b64encode(jpg.read_bytes()).decode()
        return data
