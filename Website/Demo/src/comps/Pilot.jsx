import {Replay} from "./FieldKit.jsx"
import {useEffect,useRef,useState} from "react"
import {Topic} from "roslib"
import "./Webots.css"
import "./Pilot.css"

const cases=["Normal","Detour","Blocked","Missing tag","Camera loss","Heartbeat loss","Pump fault","USB loss","Empty tank","Limit","Stop","Lost ACK","Rear blocked","Dock drift","Probe fault"]

function Report({data}){
 if(!data)return null
 const total=data.results.reduce((n,r)=>n+r.ml,0)
 return <>
 <div className="wbbar"><strong>{data.phase} {data.target!=null?" · #"+data.target:""}</strong>
 <span>{data.results.length} / 3 visited</span><span>{total.toFixed(1)} mL estimated</span>
 {data.seconds!=null&&<span>{data.seconds}s · {data.pulses} wheel commands</span>}</div>
 {data.reason&&<p role="alert">{data.reason}</p>}
 {data.locked&&<p>Stop latched. Inspect the probe and drive before restarting the controller.</p>}
 <div className="pots">{[2,1,3].map((id,i)=>{
 const row=data.results.find(r=>r.id===id)
 return <div key={id}><strong>#{id} · {["Front","Left","Right"][i]}</strong>
 <p>{row?row.moisture+"% · "+row.ml+" mL":data.target===id&&data.active?"In progress":"Pending"}</p></div>
 })}</div>
 <details open><summary>Recent steps</summary>
 <div className="log">{data.events.slice().reverse().map((e,i)=><p key={i}>{e.t}s · #{e.tag} · {e.phase}</p>)}</div></details>
 </>
}

export default function Pilot({ros}){
 const [state,set]=useState(null),[confirmed,confirm]=useState(false)
 const [scenario,select]=useState("Normal"),[sim,result]=useState(null),[error,fail]=useState("")
 const link=useRef(null)
 useEffect(()=>{
   set(null);confirm(false)
   if(!ros)return
   const owner=crypto.randomUUID()
   const topic=name=>new Topic({ros,name:"/virabot/mission/"+name,messageType:"std_msgs/msg/String",reconnect_on_close:false})
   const input=topic("state"),output=topic("request")
   let latest,stamp=0,alive=true,stopping=false
   function send(op){
     if(op==="stop")stopping=true
     if(op==="start")stopping=false
     if(ros.isConnected)output.publish({data:JSON.stringify({owner,op,nonce:latest?.nonce,confirmed:op==="start"})})
   }
   link.current=send
   input.subscribe(msg=>{
     if(!alive)return
     try{
       const s=JSON.parse(msg.data)
       if(!s?.checks||!s.nonce)return
       if(latest?.nonce!==s.nonce||!Object.values(s.checks).every(Boolean))confirm(false)
       latest=s;stamp=performance.now();set(s)
     }catch{ /* stale state expires below */ }
   })
   const timer=setInterval(()=>{
     if(performance.now()-stamp>750){set(null);confirm(false);return}
     if(!stopping&&latest?.active&&latest.owner===owner)send("keep")
   },200)
   function leave(){if(latest?.active&&latest.owner===owner)send("stop")}
   window.addEventListener("pagehide",leave)
   return ()=>{alive=false;leave();clearInterval(timer);input.unsubscribe();output.unadvertise();link.current=null;window.removeEventListener("pagehide",leave)}
 },[ros])
 async function test(){
   fail("");result(null)
   try{
     const r=await fetch("/api/mission-sim",{method:"POST",headers:{"Content-Type":"application/json","X-ViraBot":"dashboard"},body:JSON.stringify({case:scenario})})
     if(!r.ok)throw Error()
     result(await r.json())
   }catch{fail("Open this page through the local ViraBot server.")}
 }
 const ready=state&&!state.active&&!state.locked&&Object.keys(state.checks).length>0&&Object.values(state.checks).every(Boolean)
 return <section className="wb pilot">
 <small>VIRABOT &nbsp; / &nbsp; ROS 2</small><h1>Mission control</h1>
 <article><div className="wbbar"><h2>Robot · {state?"Connected":"Offline"}</h2>
 <button className="halt" disabled={!ros} onClick={()=>link.current?.("stop")}>Emergency Stop</button></div>
 {!state?<p>Waiting for ROS 2 mission telemetry. Drive locked from this page.</p>:<>
 <div className="checks">{Object.entries(state.checks).map(([k,v])=><span className={v?"pass":"wait"} key={k}>{v?"✓ ":"× "}{k}</span>)}</div>
 <p>Front / left / right / rear (cm) · {state.ranges.join(" / ")} &nbsp; Battery {state.cycle.voltage??"—"} V · Tank {state.cycle.water??"—"}%</p>
 <p>{state.marker?"Marker #"+state.marker.id+" · range "+state.marker.range_mm+" mm · shift "+state.marker.shift_mm+" mm":"No marker"} · {state.motion||"Wheels stopped"} · Station {state.cycle.phase}</p>
 <Report data={state}/></>}
 <label><input type="checkbox" disabled={!ready} checked={confirmed} onChange={e=>confirm(e.target.checked)}/> I verified the raised reference position, clear route and physical stop.</label>
 <button disabled={!ready||!confirmed} onClick={()=>{confirm(false);link.current?.("start")}}>Start Autonomous Mission</button>
 <p>Stay on this page. Leaving or losing the heartbeat stops the run. The software stop requires a working connection.</p></article>
 <Replay runs={state?.history}/>
 <article><small>ISOLATED SIMULATION · NO USB</small><h2>Test the mission controller</h2>
 <div className="wbbar"><select aria-label="Mission scenario" value={scenario} onChange={e=>{select(e.target.value);result(null)}}>{cases.map(x=><option key={x}>{x}</option>)}</select>
 <button onClick={test}>Run simulation</button><a href="#/webots">Webots map</a></div>
 {error&&<p role="alert">{error}</p>}<Report data={sim}/></article>
 {sim&&<Replay key={sim.scenario} runs={[{...sim,id:sim.scenario,status:sim.phase}]}/>}</section>
}
