"""Read-only readiness check and a portable CPU benchmark. No GPIO, ROS or camera."""
import sys,time,sqlite3,json,platform,statistics,os
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
from ros.mission_sim import run
from vision_observation import observation
import cv2,numpy as np
cv2.setNumThreads(2)
def profile():
    frames=[]
    for tag in (1,2,3,4):
        img=cv2.imread(str(root/'webots/worlds'/f'tag{tag}.png'))
        canvas=np.full((720,1280,3),255,np.uint8)
        canvas[220:500,500:780]=img
        frames.append(canvas)
    samples=[]
    for i in range(40):
        t=time.perf_counter()
        if not observation(frames[i%4],i%4+1):raise RuntimeError('Marker not read')
        samples.append((time.perf_counter()-t)*1000)
    t=time.perf_counter()
    for _ in range(5):
        assert run('Normal')['phase']=='Complete'
    data=dict(machine=platform.machine(),os=platform.system(),opencv=cv2.__version__,
              marker_median_ms=round(statistics.median(samples),2),marker_p95_ms=round(sorted(samples)[37],2),
              synthetic_mission_cpu_wall_ms=round(200*(time.perf_counter()-t),2))
    if sys.platform=='linux':
        import resource
        data['peak_rss_MiB']=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,1)
    else:
        try:
            import psutil
            data['rss_MiB']=round(psutil.Process().memory_info().rss/1024**2,1)
        except ImportError:pass
    return data
if __name__=='__main__':
    info=profile()
    db=Path(sys.argv[1]) if len(sys.argv)>1 else Path('/var/lib/virabot-plants/virabot.db')
    if db.is_file():
        conn=sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True)
        info['pots']={}
        for i in range(1,4):
            row=conn.execute('SELECT i.plant_id,count(p.id) FROM pot_identity i LEFT JOIN watering_profiles p ON p.plant_id=i.plant_id WHERE i.aruco_id=? GROUP BY i.plant_id',(i,)).fetchone()
            info['pots'][i]='unregistered' if not row else 'one profile' if row[1]==1 else 'check profiles'
        conn.close()
    print(json.dumps(info,indent=2))
