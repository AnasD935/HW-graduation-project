import {useState,useEffect} from "react"
import {Play, Pause, RotateCcw, OctagonX, Crosshair, Droplet, Route} from "lucide-react"
import {initial,action,tick,pots} from "./engine"
import "./mission.css"

const modes=["Normal","New obstacle","Blocked","Lost marker","Sensor fault","Arm fault","Empty tank","No response","Pump fault"]
const points=a=>a.map(([x,y])=>[x*20,y*20].join(",")).join(" ")
function Floor({s}){
  const [x,y]=s.pos
  return <svg viewBox="-10 -10 540 380" role="img" aria-label="Simulated robot route and three pots">
    <defs><pattern id="tiles" width="20" height="20" patternUnits="userSpaceOnUse"><path d="M20 0H0V20" fill="none" stroke="#dce6dd" strokeWidth="1"/></pattern></defs>
    <rect width="520" height="360" rx="12" fill="url(#tiles)" stroke="#cddacc"/>
    <polyline points={points(s.trail)} stroke="#24855b" strokeWidth="4" fill="none" strokeLinejoin="round"/>
    <polyline points={points([s.pos,...s.path])} stroke="#71a78e" strokeWidth="3" strokeDasharray="5 6" fill="none"/>
    {s.blocks.map(([a,b])=><g key={a+":"+b} transform={`translate(${20*a},${20*b})`}>
      <rect x="-13" y="-13" width="26" height="26" rx="5" fill="#f6d9b3" stroke="#c58544"/>
      <path d="M-6 -6L6 6M-6 6L6 -6" stroke="#aa682c" strokeWidth="2"/>
    </g>)}
    {pots.map((p,i)=><g key={p.id} transform={`translate(${20*p.x},${20*p.y})`}>
      <circle r="19" fill={i<s.idx?"#217451":"#fff"} stroke="#419365" strokeWidth="2"/>
      <text textAnchor="middle" y="5" fontSize="15" fontWeight="bold" fill={i<s.idx?"white":"#216244"}>{p.id}</text>
    </g>)}
    <text x="260" y="350" textAnchor="middle" fill="#63766b" fontSize="12">BASE</text>
    <g transform={`translate(${20*x},${20*y}) rotate(${[0,-90,90,180][s.idx]})`}>
      <circle r="19" fill="#bbe3d8" opacity=".65"/>
      <rect x="-12" y="-12" width="24" height="24" rx="7" fill="#153f39"/>
      <path d="M-6 4L0 -5L6 4" stroke="white" strokeWidth="3" fill="none"/>
    </g>
  </svg>
}
export default function Mission(){
  const [s,set]=useState(()=>initial())
  const [speed,scale]=useState(4)
  useEffect(()=>{
    if(!s.running)return
    const t=setInterval(()=>set(tick),500/speed)
    return ()=>clearInterval(t)
  },[s.running,speed])
  const paused=!s.running&&!["Ready","Stopped","Complete"].includes(s.phase)
  const button=(name,Icon,disabled=false)=><button className={"m"+name} disabled={disabled} onClick={()=>set(old=>action(old,name))}><Icon size={16}/>{name==="Stop"?"Emergency stop":name}</button>
  return <div className="mission">
    <div className="mTitle"><h1>Autonomous Mission</h1><b>SIMULATION</b></div>
    <p>Virtual sensors and water only. Leaving this page resets the run.</p>
    <div className="mTools">
      <select aria-label="Scenario" disabled={s.phase!=="Ready"} value={s.mode} onChange={e=>set(initial(e.target.value))}>{modes.map(m=><option key={m}>{m}</option>)}</select>
      <select aria-label="Speed" value={speed} onChange={e=>scale(Number(e.target.value))}>{[1,4,10,25].map(n=><option key={n} value={n}>{n}×</option>)}</select>
      {paused?button("Resume",Play):s.running?button("Pause",Pause):button("Start",Play,s.phase!=="Ready")}
      {button("Reset",RotateCcw,s.running)}
      {button("Stop",OctagonX,!s.running&&!paused)}
    </div>
    <details className="mOptions">
      <summary>Simulation inputs · soil moisture and tank</summary>
      <fieldset disabled={s.phase!=="Ready"}>
        {s.moisture.map((v,i)=><label key={i}>Pot #{i+1} · {v}%
          <input aria-label={"Pot "+(i+1)} type="range" value={v} min="0" max="100" onChange={e=>set({...s,moisture:s.moisture.map((n,j)=>j===i?+e.target.value:n)})}/></label>)}
        <label>Tank · {s.water} mL<input aria-label="Initial water" type="range" max="300" value={s.water} disabled={s.mode==="Empty tank"} onChange={e=>set({...s,water:+e.target.value})}/></label>
      </fieldset>
    </details>
    {["Complete","Stopped"].includes(s.phase)&&<a className="mExport" download="ViraBot-simulation.json" href={"data:application/json;charset=utf-8,"+encodeURIComponent(JSON.stringify({simulation:true,scenario:s.mode,phase:s.phase,initialMoisture:s.moisture,initialWater:s.water+s.total,seconds:s.ticks/2,waterUsed:s.total,waterLeft:s.water,pots:s.log,events:[...s.events].reverse()},null,2))}>Download simulation report ↓</a>}
    <div className="mPanels">
      <section><h3><Route size={18}/> Floor plan <span>{s.idx}/3 visited</span></h3>
      <Floor s={s}/><div className="mLegend">● Robot  <em>× Obstacle</em>  ┄ Planned route</div></section>
      <section><h3><Crosshair size={18}/> {paused?"Paused":s.phase}<span>{s.ticks/2} s</span></h3>
      <div role="status" className={s.phase==="Stopped"?"mError":"mNote"}>{s.events[0]?.note||"Select a scenario and press Start"}</div>
      {[["Target",pots[s.idx]?"ArUco #"+pots[s.idx].id:"Base"],["Tag range",s.obs?Math.round(15000/s.obs.width)+" mm":"—"],["Probe offset",s.obs?Math.round(s.pose.x-30)+" mm":"—"],["Arm height",s.z+" mm"],["Soil moisture",s.wet===null?"—":s.wet+"%"],["Pump",s.pump?"On":"Off"],["Water used",s.total+" mL"]].map(([k,v])=><div key={k} className="mLine">{k}<strong>{v}</strong></div>)}
      <div className="mTank"><Droplet size={14}/> Tank · {s.water} mL</div><progress max="300" value={s.water}/></section>
    </div>
    <div className="mPanels">
    <section><h3>Pot results</h3>{pots.map(p=>{
      const r=s.log.find(row=>row.id===p.id)
      return <div className="mLine" key={p.id}>#{p.id} · {p.soil} mm<strong>{r?r.wet+"% · "+(r.ml?r.ml+" mL":"Skipped"):"—"}</strong></div>
    })}<p>Simulated start below 45% · target 55% · 45 mL limit per pot</p></section>
    <section><h3>Mission log</h3><div className="mLog">{s.events.length?s.events.map((e,i)=><div key={i}><time>{e.t/2}s</time>{e.note}</div>):"Waiting for start"}</div></section></div>
  </div>
}

