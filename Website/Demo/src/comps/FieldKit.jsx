import {useState,useEffect} from "react"

const pages=[
 ["Camera & marker","Measure the black square without its white margin. Capture the marker straight on at a known distance.",{tagSize:"Black width · mm",distance:"Measured range · mm",pixels:"Marker width · px",offset:"Probe right of lens · mm",reach:"Docking range · mm"}],
 ["Probe & pump","Use measured ADC endpoints and a graduated cup. The wizard never powers the pump.",{dry:"Dry ADC",wet:"Wet ADC",volume:"Collected · mL",duration:"Pump time · s"}],
 ["Arm reference","Record each downward travel from the same raised reference to above the soil, before insertion.",{steps:"Steps per mm",stroke:"Insertion · mm",left:"Left #1 · steps",front:"Front #2 · steps",right:"Right #3 · steps"}],
 ["Safety & home","Use measured limits. Keep #4 separate from the plants. Check the physical stop and both limit switches.",{stop:"Obstacle clearance · cm",tankMin:"Tank reserve · %",batteryMin:"Battery cutoff · V",homeRange:"Home stand-off · mm"}]
]
export function Wizard({config,apply}){
 const [page,go]=useState(0),[v,set]=useState({}),[done,finish]=useState(false)
 const [title,hint,fields]=pages[page]
 const n=k=>Number(v[k])
 const cal=Object.fromEntries(Object.keys(config.settings).map(k=>[k,n(k)]))
 cal.fx=Math.round(n("pixels")*n("distance")/n("tagSize")*100)/100
 cal.flow=Math.round(n("volume")/n("duration")*1000)/1000
 const draft={commissioned:false,calibration:cal,home:4,homeRange:n("homeRange"),dropSteps:["left","front","right"].map(n)}
 const valid=Object.keys(fields).every(k=>{
  const [lo,hi]=config.limits[k]|| (k==="homeRange"?[100,1500]:["left","front","right"].includes(k)?[0,50000]:[.01,100000])
  return v[k]?.trim()&&n(k)>=lo&&n(k)<=hi&&(!["left","front","right","homeRange","dry","wet"].includes(k)||Number.isInteger(n(k)))
 })&&[cal.fx>=50&&cal.fx<=5000,cal.flow>=.1&&cal.flow<=200&&Math.abs(cal.dry-cal.wet)>=50,cal.steps*cal.stroke>=1&&cal.steps*cal.stroke<=3500,true][page]
 return <section className="calCard"><h2>Calibration wizard · {page+1} / 4</h2>
 <fieldset><legend>{title}</legend><p>{hint}</p>
 {Object.entries(fields).map(([k,label])=><label key={k}>{label}<input required type="number" step="any" value={v[k]??""} onChange={e=>{finish(false);set({...v,[k]:e.target.value})}}/></label>)}</fieldset>
 <div className="calRow"><button disabled={!page} onClick={()=>{go(page-1);finish(false)}}>Back</button>
 <button disabled={!valid} onClick={()=>{if(page<3)go(page+1);else{apply(cal);finish(true)}}}>{page===3?"Apply to draft":"Next step"}</button>
 {done&&<a download="mission-draft.json" href={"data:application/json;charset=utf-8,"+encodeURIComponent(JSON.stringify(draft,null,2))}>Download unapproved draft</a>}</div>
 {done?<p>Focal length {cal.fx} px · Flow {cal.flow} mL/s. Review below and save the draft. Motion remains locked.</p>:<p>Use measured values only. Check the field ranges below if Next is disabled.</p>}
 </section>
}

export function Replay({runs=[]}){
 const [id,choose]=useState(null),[pos,seek]=useState(0),[play,start]=useState(false)
 const run=runs.find(r=>String(r.id)===id)||runs[0]
 const events=run?.events||[]
 useEffect(()=>{
  if(!play)return
  if(pos>=events.length-1){start(false);return}
  const timer=setTimeout(()=>seek(pos+1),650)
  return ()=>clearTimeout(timer)
 },[play,pos,events.length])
 if(!events.length)return null
 const i=Math.min(pos,events.length-1),e=events[i]
 return <article><h2>Event replay · read only</h2>
 <div className="wbbar"><select aria-label="Recorded run" value={run.id} onChange={x=>{choose(x.target.value);start(false);seek(0)}}>
 {runs.map(r=><option key={r.id} value={r.id}>{r.stamp?new Date(r.stamp*1000).toLocaleString():r.id} · {r.status}</option>)}</select>
 <button onClick={()=>{if(i===events.length-1)seek(0);start(!play)}}>{play?"Pause events":"Replay events"}</button>
 <input type="range" aria-label="Recorded event" min="0" max={events.length-1} value={i} onChange={x=>{start(false);seek(+x.target.value)}}/></div>
 <strong>{i+1} / {events.length} · {e.t}s · #{e.tag} · {e.phase}</strong><p>{run.reason}</p>
 </article>
}
