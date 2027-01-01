"""Standalone ROS 2 lab. Uses a private DB and simulated Mega, never opens serial."""
import json
import time
import tempfile
from pathlib import Path
from controller import DEFAULT
from station import Station
from mega_sim import fixture,Mega

def main():
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node=rclpy.create_node("virabot_station_lab")
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)
        db=fixture()
        mega=Mega()
        station=Station(db,mega.send,path,path,path/"approved.json")
        for filename in ("calibration.json","approved.json"):
            (path/filename).write_text(json.dumps(DEFAULT))
        pub=node.create_publisher(String,"/virabot/lab/state",1)
        def tick():
            t=time.monotonic()
            for line in mega.tick(t):
                station.cycle.receive(line,t)
            station.cycle.tick(t)
        def status():
            (path/"tag.json").write_text(json.dumps(dict(time=time.time(),count=5,id=1,width=600*50/110,cx=640,u=640+30*600/110)))
            pub.publish(String(data=station.status(time.monotonic())))
        node.create_subscription(String,"/virabot/lab/request",lambda msg:station.command(msg.data,time.monotonic()),1)
        node.create_timer(.04,tick)
        node.create_timer(.25,status)
        try:
            rclpy.spin(node)
        finally:
            db.close()
            node.destroy_node()
            rclpy.try_shutdown()

if __name__=="__main__":
    main()
