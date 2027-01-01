"""Adapter between String ROS messages and one serialized station controller."""
import json
import time
import sqlite3
import secrets
from pathlib import Path
from controller import Cycle,validate,geometry

class Station:
    def __init__(self,db,send,root=Path('/data'),runtime=Path('/runtime'),approval=Path('/approval/approved.json')):
        self.root,self.runtime,self.approval=root,runtime,approval
        self.cycle=Cycle(db,send)
        self.nonce=secrets.token_hex(8)
        self.owner=None
        self.error=""
        self.observed=None
        self.armed=None

    def preflight(self):
        self.armed=None
        self.observed=None
        try:
            c=validate(json.loads((self.root/'calibration.json').read_text()))
            marker=json.loads((self.runtime/'tag.json').read_text())
            if not 0<=time.time()-marker['time']<1.2 or marker['count']<4:
                raise ValueError()
            self.observed=dict(id=marker['id'],**geometry(marker,c))
            if json.loads(self.approval.read_text())==c:
                self.armed=c
        except (OSError,ValueError,TypeError,KeyError,OverflowError):
            pass

    def aligned(self):
        self.preflight()
        m=self.observed
        return bool(self.armed and self.armed==self.cycle.c and m and m['id']==self.cycle.tag
                    and abs(m['shift_mm'])<=5 and abs(m['range_mm']-self.armed['reach'])<=8)

    def status(self,t):
        self.preflight()
        c=self.cycle
        return json.dumps(dict(c.state(),nonce=self.nonce,marker=self.observed,
             enabled=self.armed is not None and t-c.cap<=2.4 and t-c.last<=2.4 and not c.fault,
             arm=c.arm,pump=c.pump,error=self.error,owner=self.owner,
             board=t-c.cap<=2.4),allow_nan=False)

    def command(self,text,t):
        try:
            msg=json.loads(text)
            if not isinstance(msg,dict): return
            op=msg.get('op')
            if op=='stop':
                self.cycle.stop("Operator stop")
                self.nonce=secrets.token_hex(8)
                return
            if msg.get('nonce')!=self.nonce:return
            owner=msg.get('owner')
            if not isinstance(owner,str) or not 1<=len(owner)<=64:return
            if op=='keep' and self.cycle.active and self.owner==owner:
                self.cycle.keep=t
            if op not in ('measure','water') or self.cycle.active:return
            self.nonce=secrets.token_hex(8)
            self.preflight()
            if self.armed is None or not self.observed or msg.get('confirmed') is not True:
                raise ValueError("Station not approved or marker not stable")
            if self.observed['id']!=msg.get('tag'):
                raise ValueError("Marker changed")
            if abs(self.observed['shift_mm'])>5 or abs(self.observed['range_mm']-self.armed['reach'])>8:
                raise ValueError("Outside alignment tolerance")
            self.cycle.aligned=self.aligned
            self.owner=owner
            self.error=""
            self.cycle.start(msg['tag'],self.armed,t,op=='water')
        except (ValueError,KeyError,sqlite3.Error) as e:
            self.error=str(e)[:100]
