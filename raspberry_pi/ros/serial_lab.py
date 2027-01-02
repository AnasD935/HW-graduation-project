"""Run only inside the isolated test container, never attach a device."""
import json,os,time,sqlite3,subprocess,sys
from pathlib import Path
from controller import DEFAULT
from mega_sim import Mega,fixture

class VirtualWire:
    def __init__(self):
        self.pending=b''
        self.mega=Mega()
        self.seen=[]
    def feed(self,data):
        self.pending+=data
        while b'\n' in self.pending:
            line,self.pending=self.pending.split(b'\n',1)
            text=line.decode().strip()
            self.seen.append(text)
            if not text.startswith('W '):self.mega.send(text)
    def tick(self,t):
        lines=self.mega.tick(t)+['ID VIRABOT_PI_1 1','SENS 100 100 100 100']
        return ('\n'.join(lines)+'\n').encode()

def main():
    import pty,tty,rclpy
    from std_msgs.msg import String
    if os.getenv('VIRABOT_PTY_LAB')!='1' or not Path('/.dockerenv').exists():
        raise SystemExit('Use kit/ros-lab.sh')
    for folder in ('/data','/approval','/runtime'):
        if list(Path(folder).iterdir()):raise SystemExit('Expected empty temporary mounts')
    cal=dict(DEFAULT,reach=320,steps=10)
    for path in ('/data/calibration.json','/approval/approved.json'):
        Path(path).write_text(json.dumps(cal))
    Path('/approval/mission.json').write_text(json.dumps(dict(home=4,homeRange=450,
        calibration=cal,commissioned=True,dropSteps=[180,120,60])))
    db=fixture()
    db.executemany('INSERT INTO pot_identity(aruco_id,plant_id,score) VALUES(?,1,1)',[(2,),(3,)])
    db.commit()
    dest=sqlite3.connect('/data/virabot.db')
    db.backup(dest)
    dest.close()
    master,slave=pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master,False)
    wire=VirtualWire()
    rclpy.init()
    node=rclpy.create_node('virabot_pty_test')
    pub=node.create_publisher(String,'/virabot/mission/request',1)
    state={}
    node.create_subscription(String,'/virabot/mission/state',lambda msg:state.update(json.loads(msg.data)),1)
    child=subprocess.Popen([sys.executable,'bridge.py',os.ttyname(slave)],env=dict(os.environ,VIRABOT_STATION='1'))
    try:
        start=time.monotonic()
        last=-1
        while time.monotonic()-start<40:
            if child.poll() is not None:raise RuntimeError('Bridge exited')
            t=time.monotonic()-start
            try:wire.feed(os.read(master,4096))
            except BlockingIOError:pass
            if t-last>=.10:
                last=t
                frame=Path('/runtime/vision.tmp')
                frame.write_text(json.dumps(dict(home=4,time=time.time(),marker=None)))
                frame.replace('/runtime/vision.json')
                os.write(master,wire.tick(t))
                if state.get('locked') and 'W right' in wire.seen and wire.seen[-1]=='X':
                    print('PASS ROS 2 -> PTY -> Mega: preflight, search, stop')
                    return
                if state and all(state['checks'].values()):
                    op='stop' if 'W right' in wire.seen else 'keep' if state['active'] else 'start'
                    pub.publish(String(data=json.dumps(dict(op=op,nonce=state['nonce'],confirmed=True,owner='pty'))))
            rclpy.spin_once(node,timeout_sec=.01)
        raise RuntimeError('PTY timeout: '+str(state.get('checks')))
    finally:
        child.terminate()
        child.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)
if __name__=='__main__':main()
