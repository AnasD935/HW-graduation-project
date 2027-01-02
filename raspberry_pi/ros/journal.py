"""Durable phase checkpoints. History is data only and can never replay commands."""
import json,sqlite3,time
from pathlib import Path

class Journal:
    def __init__(self,root):
        self.db=sqlite3.connect(Path(root)/'missions.sqlite',timeout=.15)
        self.db.execute('PRAGMA synchronous=FULL')
        self.db.execute('CREATE TABLE IF NOT EXISTS runs(id INTEGER PRIMARY KEY, stamp INTEGER, status TEXT, payload TEXT)')
        self.key=None
        self.number=None
        self.recovery=None
        row=self.db.execute("SELECT id,payload FROM runs WHERE status='active' ORDER BY id DESC LIMIT 1").fetchone()
        if row:self.recovery=dict(id=row[0],**json.loads(row[1]))

    def save(self,m,ranges):
        if self.recovery:return
        key=(m.start if hasattr(m,'start') else None,m.phase,m.target,m.cycle.phase,len(m.results))
        if self.key==key or (not m.active and self.number is None):return
        status='active' if m.active else m.phase
        with self.db:
            if self.number is None:
                self.number=self.db.execute("INSERT INTO runs(stamp) VALUES(?)",(int(time.time()),)).lastrowid
                self.db.execute('DELETE FROM runs WHERE id<=?',(self.number-30,))
            data=dict(phase=m.phase,target=m.target,results=m.results,reason=m.reason,
                      events=m.events[-100:],station=m.cycle.phase,ranges=ranges)
            self.db.execute("UPDATE runs SET status=?,payload=? WHERE id=?",(status,json.dumps(data,allow_nan=False),self.number))
        self.key=key
        if not m.active:self.number=None

    def history(self):
        return [dict(id=i,stamp=t,status=s,**json.loads(p)) for i,t,s,p in
                self.db.execute("SELECT * FROM runs ORDER BY id DESC LIMIT 5")]

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--reviewed-run',type=int,required=True)
    args=parser.parse_args()
    log=Journal('/var/lib/virabot-plants')
    if not log.recovery or args.reviewed_run!=log.recovery['id']:raise SystemExit('No matching interruption')
    with log.db:log.db.execute("UPDATE runs SET status='Interrupted' WHERE id=? AND status='active'",(args.reviewed_run,))
    print('Archived interrupted run. No motion requested.')
