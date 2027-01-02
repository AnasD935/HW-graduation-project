"""Install camera and dashboard on Raspberry Pi OS. USB bridge is opt-in."""
import argparse
import os
from pathlib import Path
import re
import shutil
import sqlite3
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parent
APP=Path("/opt/virabot-plants")
DATA=Path("/var/lib/virabot-plants")
USER="virabot-plants"
MODULES=("dashboard","watch_plants")
FILES=("ros/journal.py","ros/autonomous.py","ros/mission_sim.py","webots_api.py","ros/navigation.py","bench_api.py","ros/controller.py","ros/mega_sim.py","ros/schema.sql","plant_id.py","watch_plants.py","live_frame.py","dashboard.py","vision_observation.py","ViraBot.html")

def run(*args):
    subprocess.run(list(map(str,args)),check=True)

def check(path):
    for f in FILES:
        assert (ROOT/f).stat().st_size>0, f
        if f.endswith(".py"):
            compile((ROOT/f).read_bytes(),f,"exec")
    with sqlite3.connect(path.resolve().as_uri()+"?mode=ro",uri=True) as db:
        if db.execute("pragma quick_check").fetchone()[0]!="ok" or db.execute("pragma foreign_key_check").fetchone():
            raise RuntimeError("Database integrity check failed")
        for table in ("plants","sensor_readings","watering_logs","watering_profiles","pot_identity","pending_identity"):
            db.execute("select * from "+table+" limit 0")
    import dashboard
    dashboard.plants(path)
    dashboard.records(path,"/api/summary",{})
    dashboard.records(path,"/api/history",{})
    print("Application and database checks passed")

def unit(module):
    key="EnvironmentFile=-/etc/virabot-plants.env" if module=="watch_plants" else ""
    return f"""[Unit]
Description=ViraBot {module}
After=local-fs.target

[Service]
User={USER}
WorkingDirectory={APP}
Environment=OPENBLAS_NUM_THREADS=1
Environment=OMP_NUM_THREADS=2
Environment=VIRABOT_RUNTIME=/run/virabot-plants
RuntimeDirectory=virabot-plants
RuntimeDirectoryMode=0700
{key}
ExecStart=/usr/bin/python3 -Bu {APP}/{module}.py
NoNewPrivileges=yes
Restart=always
RestartSec=8
UMask=0077

[Install]
WantedBy=multi-user.target
"""

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",action="store_true")
    parser.add_argument("--usb",help="Optional verified MegaPi device, e.g. /dev/ttyACM0")
    args=parser.parse_args()
    target=DATA/"virabot.db"
    seed=ROOT/"virabot.db"
    if not seed.exists():
        with sqlite3.connect(seed) as empty:
            empty.executescript((ROOT/"schema.sql").read_text(encoding="utf8"))
    if args.check:
        check(seed)
        return
    if sys.platform!="linux" or os.geteuid()!=0 or not Path("/run/systemd/system").exists():
        raise SystemExit("Run with sudo on the Raspberry Pi with systemd")
    check(seed)
    if args.usb and not re.fullmatch(r"/dev/tty(?:USB|ACM)[0-9]+",args.usb):
        raise SystemExit("Invalid serial device")
    run("apt-get","update")
    run("apt-get","install","-y","python3-picamera2","python3-opencv","python3-requests")
    run("/usr/bin/python3","-B","-c","import picamera2,plant_id")
    import pwd,grp
    try:
        pwd.getpwnam(USER)
    except KeyError:
        run("useradd","--system","--user-group","--home-dir",DATA,"--shell","/usr/sbin/nologin",USER)
    for group in ("video","render"):
        try:
            grp.getgrnam(group)
        except KeyError:
            continue
        run("usermod","-aG",group,USER)
    run("install","-d","-m","750","-o",USER,"-g",USER,DATA)
    APP.mkdir(exist_ok=True)
    if target.exists():
        check(target)
        with sqlite3.connect(target.as_uri()+"?mode=ro",uri=True) as src, sqlite3.connect(DATA/("backup-%s.db"%time.time_ns())) as backup:
            src.backup(backup)
    else:
        run("install","-m","600","-o",USER,"-g",USER,seed,target)
    link=APP/"virabot.db"
    if not link.is_symlink() and link.exists():
        raise SystemExit("Existing application database found. Check before migrating.")
    if link.is_symlink():
        if link.resolve()!=target.resolve():
            raise SystemExit("Unexpected database link")
    else:
        link.symlink_to(target)
    (APP/"ros").mkdir(exist_ok=True)
    for name in FILES:
        run("install","-m","644",ROOT/name,APP/name)
    shutil.copytree(ROOT/"webots/runs",APP/"webots/runs",dirs_exist_ok=True)
    env=Path("/etc/virabot-plants.env")
    if not env.exists():
        import getpass
        key=getpass.getpass("Pl@ntNet API key (Enter to skip): ") if sys.stdin.isatty() else ""
        if key and not re.fullmatch(r"[A-Za-z0-9._-]+",key):
            raise SystemExit("Invalid key format")
        with os.fdopen(os.open(env,os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o600),"w") as f:
            f.write("PLANTNET_API_KEY="+key+"\n")
    units=[]
    for module in MODULES:
        name="virabot-"+module+".service"
        (Path("/etc/systemd/system")/name).write_text(unit(module))
        units.append(name)
    run("systemctl","daemon-reload")
    run("systemctl","enable",*units)
    run("systemctl","restart",*units)
    run("systemctl","is-active",*units)
    if args.usb:
        if not Path(args.usb).is_char_device() or not shutil.which("docker"):
            raise SystemExit("Web installed. Check Docker and MegaPi device.")
        if shutil.which("fuser") and subprocess.run(["fuser",args.usb]).returncode==0:
            raise SystemExit("USB busy. No changes to the existing bridge.")
        run("systemctl","enable","--now","docker.service")
        run("docker","build","-t","virabot-manual:local",ROOT/"ros")
        approvals=Path("/etc/virabot-approval")
        approvals.mkdir(exist_ok=True)
        run("docker","run","-d","--name","virabot-manual","--restart","unless-stopped",
            "--env","VIRABOT_STATION=1","--user",str(pwd.getpwnam(USER).pw_uid)+":"+str(pwd.getpwnam(USER).pw_gid),
            "--group-add",str(Path(args.usb).stat().st_gid),"-e","ROS_HOME=/tmp/ros","-e","HOME=/tmp",
            "-v",str(DATA)+":/data","-v","/run/virabot-plants:/runtime:ro",
            "-v","/etc/virabot-approval:/approval:ro","--device="+args.usb+":/dev/mega","-p","127.0.0.1:9090:9090","virabot-manual:local")

if __name__=="__main__":
    main()
