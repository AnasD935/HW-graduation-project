// All distances in mm unless specified. Synthetic fixture, never sent to ROS.
export const pots = [
  {id:1,x:13,y:1,soil:310,wet:29},
  {id:2,x:1,y:10,soil:210,wet:67},
  {id:3,x:25,y:10,soil:410,wet:37}
]
const calibration = {fx:300,fy:300,cx:320,tag:50,probeX:30,reach:110,tipBelow:90,depth:20,maxZ:560}
const policy = {start:45,target:55,dose:15,cap:45,flow:10,delay:3}
const home=[13,16]
export const same=(a,b)=>a[0]===b[0] && a[1]===b[1]
const steps=[[0,-1],[-1,0],[1,0],[0,1]]

// One cell of clearance around each obstacle for the simulated footprint.
export function route(from,to,blocks){
  const open=([x,y])=>x>=1 && x<=25 && y>=1 && y<=17 &&
    blocks.every(([u,v])=>Math.max(Math.abs(x-u),Math.abs(y-v))>1)
  if(!open(from)||!open(to))return null
  const q=[[from]], seen=new Set([from.join()])
  for(let i=0;i<q.length;i++){
    const path=q[i], [x,y]=path.at(-1)
    if(same([x,y],to))return path.slice(1)
    for(const [dx,dy] of steps){
      const pt=[x+dx,y+dy]
      if(open(pt)&&!seen.has(pt.join())){
        seen.add(pt.join())
        q.push([...path,pt])
      }
    }
  }
  return null
}

// Frontal square tag after heading alignment. Invalid observations fail closed.
export function estimate(obs,id,c=calibration){
  if(!obs||obs.id!==id||![obs.width,obs.u,obs.v].every(Number.isFinite)||
      obs.width<12||obs.u<0||obs.u>640||obs.v<0||obs.v>960)return null
  const z=c.fx*c.tag/obs.width
  return {side:(obs.u-c.cx)*z/c.fx-c.probeX, forward:z-c.reach,
    vertical:(obs.v-440)*z/c.fy-20-c.tipBelow}
}
export function dose(wet,used,available,profile=policy){
  const {start,target,dose:ml,cap,flow}=profile
  if(![wet,used,available,start,target,ml,cap,flow].every(Number.isFinite)||
    wet<0||wet>100||used<0||available<0||start<0||start>target||target>100||
    ml<=0||cap<=0||flow<=0)return null
  const amount=wet>=(used?target:start)?0:Math.min(ml,Math.max(0,cap-used),available)
  return {ml:amount,seconds:amount/flow}
}
export function arm(z,goal,homed,stationary){
  if(!homed||!stationary||![z,goal].every(n=>Number.isFinite(n)&&n>=0&&n<=calibration.maxZ))return null
  return z+Math.max(-30,Math.min(30,goal-z))
}
export function initial(mode='Normal'){
  return {moisture:pots.map(p=>p.wet),mode,phase:'Ready',running:false,idx:0,pos:home,trail:[home],path:[],
    blocks:mode==='Blocked'?Array.from({length:9},(_,i)=>[1+3*i,8]):[[13,9],[7,6],[18,11]],
    water:mode==='Empty tank'?0:300,used:0,total:0,z:560,wet:null,events:[],ticks:0,
    log:[],homed:false,aligned:false,pose:null,obs:null,stable:0,pump:false,wait:0}
}
function go(s,phase,note=phase){
  s.phase=phase
  s.events=[{t:s.ticks,note},...s.events]
  return s
}
function halt(s,note){
  s.running=false
  s.pump=false
  return go(s,'Stopped',note)
}
export function action(s,name){
  if(name==='Reset')return initial(s.mode)
  if(name==='Stop')return halt({...s},'Emergency stop · simulated outputs off')
  if(name==='Start'&&s.phase==='Ready')return go({...s,running:true},'Self check')
  if(name==='Pause'&&s.running)return {...s,running:false,pump:false}
  if(name==='Resume'&&!s.running&&!['Ready','Stopped','Complete'].includes(s.phase))return {...s,running:true}
  return s
}
export function tick(prev){
  if(!prev.running)return prev
  const s={...prev,ticks:prev.ticks+1,pump:false}, p=pots[s.idx], c=calibration
  if(s.ticks>600)return halt(s,'Mission timeout')
  const move=(goal)=>{
    const z=arm(s.z,goal,s.homed,s.path.length===0)
    if(z===null){halt(s,'Arm travel interlock');return false}
    s.z=z
    return z===goal
  }
  switch(s.phase){
    case 'Self check':
      if(s.mode==='Arm fault')return halt(s,'Missing home reference')
      if(!s.water)return halt(s,'Empty tank')
      s.homed=true
      return go(s,'Plan route')
    case 'Plan route': {
      if(s.z!==c.maxZ||!s.homed)return halt(s,'Retract arm before driving')
      const dest=p?[p.x===13?13:p.x===1?4:22,p.y===1?4:p.y]:home
      const path=route(s.pos,dest,[...s.blocks,...pots.map(q=>[q.x,q.y])])
      if(!path)return halt(s,'No clear path')
      s.path=path
      return go(s,'Navigate',p?'Route to #'+p.id:'Return to base')
    }
    case 'Navigate':
      if(s.mode==='New obstacle'&&s.trail.length===3&&s.blocks.length===3){
        s.blocks=[...s.blocks,s.path[2]]
        s.path=[]
        return go(s,'Plan route','Obstacle detected · replanning')
      }
      if(s.path.length){
        s.pos=s.path[0]; s.path=s.path.slice(1); s.trail=[...s.trail,s.pos]
      }
      if(s.path.length)break
      if(!p){s.running=false;return go(s,'Complete')}
      s.pose={x:55,z:300}
      return go(s,'Find marker')
    case 'Find marker': {
      // Scan down until the marker (20 mm below soil) is in frame.
      if(440+c.fy*(s.z-p.soil+20)/s.pose.z>900){
        move(s.z-20)
        break
      }
      const vScan=440+c.fy*(s.z-p.soil+20)/s.pose.z
      s.soil=Math.round(s.z-(vScan-440)*s.pose.z/c.fy+20)
      if(!move(s.soil+140))break
      return go(s,'Align')
    }
    case 'Align': {
      // Synthetic camera projection is separate from the visual feedback controller.
      const {x,z}=s.pose
      s.obs=s.mode==='Lost marker'?null:{id:p.id,width:c.fx*c.tag/z,u:c.cx+c.fx*x/z,v:440+c.fy*(s.z-p.soil+20)/z}
      const error=estimate(s.obs,p.id)
      if(!error)return halt(s,'Marker lost or invalid')
      if(Math.abs(error.side)>2||Math.abs(error.forward)>2){
        s.pose={x:x-Math.sign(error.side)*Math.min(10,Math.abs(error.side)),z:z-Math.sign(error.forward)*Math.min(25,Math.abs(error.forward))}
        s.stable=0
      }else if(++s.stable>=3){
        s.aligned=true
        return go(s,'Lower probe')
      }
      break
    }
    case 'Lower probe':
      if(!s.aligned||s.stable<3)return halt(s,'Alignment lost')
      if(move(s.soil+c.tipBelow-c.depth))return go(s,'Read soil')
      break
    case 'Read soil': {
      s.wet=s.mode==='Sensor fault'?null:Math.min(100,s.moisture[s.idx]+(s.mode==='No response'?0:s.used*0.7))
      if(!s.water && s.wet<policy.target)return halt(s,'Tank depleted · inspection required')
      const d=dose(s.wet,s.used,s.water)
      if(!d)return halt(s,'Invalid moisture or profile')
      if(!d.ml)return go(s,'Raise probe',s.used?'Dose complete':'Moisture sufficient · skip')
      s.batch=d.ml;s.remaining=d.ml
      return go(s,'Water')
    }
    case 'Water': {
      if(s.mode==='Pump fault')return halt(s,'Flow not confirmed · pump stopped')
      if(!s.aligned||s.z!==s.soil+c.tipBelow-c.depth||!s.water||s.used>=policy.cap)return halt(s,'Pump interlock')
      const ml=Math.min(policy.flow/2,s.remaining,s.water,policy.cap-s.used)
      s.pump=true;s.remaining-=ml;s.water-=ml;s.used+=ml;s.total+=ml
      if(!s.remaining){s.pump=false;s.wait=policy.delay*2;return go(s,'Soak','Added '+s.batch+' mL · waiting')}
      break
    }
    case 'Soak':
      if(--s.wait<=0)return go(s,'Read soil')
      break
    case 'Raise probe':
      if(!move(c.maxZ))break
      s.aligned=false
      s.obs=null
      return go(s,'Withdraw')
    case 'Withdraw':
      if(s.pose.z<300){
        s.pose={...s.pose,z:Math.min(s.pose.z+25,300)}
        break
      }
      s.log=[...s.log,{id:p.id,wet:s.wet,ml:s.used}]
      s.idx++;s.used=0;s.wet=null;s.obs=null;s.aligned=false;s.stable=0;s.pose=null
      return go(s,'Plan route','Finished #'+p.id)
  }
  return s
}
