import sys,shutil,json,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import webots_api as a
for name in sys.argv[1:] or a.CASES:
 start=time.monotonic()
 a.command(dict(action='start',case=name))
 a.proc.wait(timeout=105)
 d=json.loads((a.LIVE/'report.json').read_text())
 print(name,d['status'],d.get('reason'),d['seconds'],round(time.monotonic()-start,1),d['events'][-2:],flush=True)
 target=a.W/'runs'/name
 target.mkdir(exist_ok=True)
 for p in [a.LIVE/'report.json',*a.LIVE.glob('pot-*.jpg')]:shutil.copy2(p,target)
