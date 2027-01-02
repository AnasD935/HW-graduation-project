import {Wizard} from "./FieldKit.jsx"
import {useEffect,useState,useRef} from "react"
import {Topic} from "roslib"
import {SlidersHorizontal, Cpu, Plug, ShieldCheck} from "lucide-react"
import "./Calibration.css"

const groups=[
 ["Soil & irrigation",{dry:"Dry ADC",wet:"Wet ADC",flow:"Flow · mL/s",tankMin:"Min. tank · %",batteryMin:"Min. battery · V"}],
 ["Arm & clearance",{stroke:"Probe travel · mm",steps:"Steps per mm",stop:"Clearance · cm"}],
 ["Camera · 1280 px",{tagSize:"Black square · mm",fx:"Focal length · px",offset:"Probe right · mm",reach:"Target range · mm"}]
]
async function post(endpoint,payload){
 const res=await fetch("/api/"+endpoint,{method:"POST",headers:{"Content-Type":"application/json","X-ViraBot":"dashboard"},body:JSON.stringify(payload)})
 const data=await res.json()
 if(!res.ok)throw Error(data.error||"Request failed")
 return data
}
function StationPanel({ros,dirty,lab}){
 const [packet,setPacket]=useState(null)
 const [confirmed,confirm]=useState(false)
 const [link,setLink]=useState(null)
 const owner=useRef("")
 const state=packet?.ros===ros?packet?.data:null
 useEffect(()=>{
   if(!ros)return
   let active=true,expiry
   const id=crypto.randomUUID()
   owner.current=id
   const make=name=>new Topic({ros,name:(lab?"/virabot/lab/":"/virabot/station/")+name,messageType:"std_msgs/msg/String",reconnect_on_close:false})
   const input=make("state"),out=make("request")
   let last=null,lastTime=0
   const send=payload=>{if(ros.isConnected)out.publish({data:JSON.stringify({...payload,owner:id})})}
   input.subscribe(msg=>{
     if(!active)return
     let v
     try{v=JSON.parse(msg.data)}catch{return}
     if(!v||typeof v.nonce!=="string")return
     if(last?.marker?.id!==v.marker?.id||last?.nonce!==v.nonce)confirm(false)
     last=v;lastTime=performance.now()
     setPacket({ros,data:v})
     setLink({send})
     clearTimeout(expiry)
     expiry=setTimeout(()=>{setPacket(null);confirm(false)},1300)
   })
   const cancel=()=>{if(last?.active&&last.owner===id)send({op:"stop"})}
   const pulse=setInterval(()=>{
     if(last?.active&&last.owner===id&&performance.now()-lastTime<850&&!document.hidden)send({op:"keep",nonce:last.nonce})
   },180)
   document.addEventListener("visibilitychange",cancel)
   window.addEventListener("pagehide",cancel)
   return ()=>{active=false;cancel();clearInterval(pulse);clearTimeout(expiry);input.unsubscribe();out.unadvertise();window.removeEventListener("pagehide",cancel);document.removeEventListener("visibilitychange",cancel)}
 },[ros,lab])
 const tag=state?.marker
 const enabled=!!(state?.enabled&&tag&&(!dirty||lab)&&confirmed&&!state.active&&!state.fault)
 function command(op){
   link?.send({op,tag:tag?.id,nonce:state?.nonce,confirmed})
   confirm(false)
 }
 return <section className="calCard">
   <h2><Plug size={18}/> {lab?"ROS lab · virtual hardware":"Supervised hardware"}</h2>
   <p>{lab?"Isolated ROS lab uses its own test values, not the draft.":"One aligned pot at a time. Stay on this page. Leaving it during a cycle requests a stop."}</p>
   <strong>{state?state.phase+" · "+(state.enabled?"Calibration approved":"Locked"):"Waiting for ROS 2 station"}</strong>
   {state&&<p>{state.board?"MegaPi connected":"No CAP2 handshake"} · {tag?"#"+tag.id+" · "+tag.range_mm+" mm range · "+tag.shift_mm+" mm offset":"No stable marker"}<br/>{state.error||state.note}</p>}
   {state&&<p>Live ADC {state.board?state.adc??"—":"—"} · Sample {state.raw??"—"} · Soil {state.moisture??"—"}% · Estimated {state.estimated_ml} mL</p>}
   <label className="calCheck"><input type="checkbox" disabled={!state?.enabled||state.active||(!lab&&dirty)} checked={confirmed} onChange={e=>confirm(e.target.checked)}/> I verified the pot, clearance and probe position.</label>
   <div className="calRow"><button disabled={!enabled} onClick={()=>command("measure")}>Measure</button><button disabled={!enabled||!state?.pump} onClick={()=>command("water")}>Check &amp; water</button>
    <button disabled={!link||!ros?.isConnected} className="calStop" onClick={()=>command("stop")}>Stop station</button></div>
 </section>
}
export default function Calibration({ros}){
 const [lab,setLab]=useState(false)
 const [config,setConfig]=useState(null),[values,set]=useState({}),[mode,select]=useState("Dry")
 const [result,show]=useState(null),[notice,say]=useState(""),[busy,wait]=useState(false)
 useEffect(()=>{
   let live=true
   if(location.protocol!=="file:")fetch("/api/calibration",{cache:"no-store"}).then(r=>r.json()).then(v=>{if(live){setConfig(v);set(v.settings)}}).catch(()=>{if(live)say("Calibration service unavailable")})
   return ()=>{live=false}
 },[])
 const dirty=!config?.saved||Object.keys(values).some(k=>Number(values[k])!==config.settings[k]||values[k]==="")
 async function run(e,save){
   e.preventDefault()
   wait(true);say("")
   try{
     const settings=Object.fromEntries(Object.entries(values).map(([k,v])=>[k,v===""?null:Number(v)]))
     if(save){
       const v=await post("calibration",{settings})
       setConfig(v);say("Saved locally. Hardware approval is separate.")
     }else show(await post("bench",{settings,scenario:mode}))
   }catch(err){say(err.message)}
   finally{wait(false)}
 }
 if(!config)return <div className="cal"><h1>Calibration</h1>{location.protocol==="file:"?<a href="http://127.0.0.1:8765/#/calibration">Open local calibration service</a>:notice||"Loading…"}</div>
 return <div className="cal">
  <div className="calRow"><h1>Calibration</h1><b className="calFlag">{dirty?"Draft":"Saved locally"}</b></div>
  <p><ShieldCheck size={16}/> Sample values are for bench tests. Saving a draft cannot enable the motors or pump.</p>
  <Wizard config={config} apply={v=>{set(v);show(null);say("Review and save draft below")}}/>
  <form onSubmit={e=>run(e,false)}>
  <div className="calGrid">
   <section className="calCard"><h2><SlidersHorizontal size={18}/> Parameters</h2>
   {groups.map(([group,labels])=><fieldset disabled={busy} key={group}><legend>{group}</legend>
     {Object.entries(labels).map(([key,title])=><label key={key}>{title}<input type="number" min={config.limits[key][0]} max={config.limits[key][1]} step="any" required value={values[key]} onChange={e=>{set({...values,[key]:e.target.value});show(null);say("")}}/></label>)}
   </fieldset>)}
   <div className="calRow"><button type="button" disabled={busy||!dirty} onClick={e=>run(e,true)}>Save draft</button><button type="button" className="calPlain" disabled={busy} onClick={()=>{set(config.settings);show(null);say("")}}>Undo edits</button></div>
   </section>
   <section className="calCard"><h2><Cpu size={18}/> Mega emulator</h2>
   <p>Runs the Pi controller against a virtual Mega with an isolated database. Test profile · 45% threshold, 10 mL dose.</p>
   <div className="calRow"><select aria-label="Mega scenario" disabled={busy} value={mode} onChange={e=>{select(e.target.value);show(null);say("")}}>{config.scenarios.map(m=><option key={m}>{m}</option>)}</select><button disabled={busy}>Run test</button></div>
   <div role="status">{notice}</div>
   {result?<><div className={"calOutcome "+(result.fault?"bad":"")}><strong>{result.phase} · {result.seconds} s</strong><p>{result.note}</p></div>
    <div className="calData">{[["Moisture",result.moisture===null?"—":result.moisture+"%"],["Estimated dose",result.estimated_ml+" mL"],["Probe offset",result.position+" steps"],["Test records","Readings "+result.readings+" · Logs "+result.logs.length]].map(([k,v])=><div key={k}>{k}<strong>{v}</strong></div>)}</div>
    <h3>Serial commands</h3><pre>{result.wire.join("\n")}</pre></>:<p>Select a scenario to see controller commands and results.</p>}
   </section>
  </div>
  </form>
  <div className="calRow"><label>ROS endpoint <select value={lab?"lab":"station"} onChange={e=>setLab(e.target.value==="lab")}><option value="station">Supervised station</option><option value="lab">Isolated ROS lab</option></select></label></div>
  <StationPanel key={String(lab)} ros={ros} dirty={dirty} lab={lab}/>
 </div>
}
