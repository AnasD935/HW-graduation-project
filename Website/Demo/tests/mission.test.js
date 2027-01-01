import test from 'node:test'
import assert from 'node:assert/strict'
import {initial,action,tick,dose,arm,estimate,route} from '../src/mission/engine.js'
function run(mode,stop=()=>false){
  let s=action(initial(mode),'Start')
  while(s.running&&!stop(s)){
    const next=tick(s)
    assert.ok(next.ticks<610)
    if(next.pos!==s.pos)assert.equal(next.z,560)
    if(next.total>s.total)assert.ok(next.aligned&&s.phase==='Water')
    assert.equal(next.water+next.total,mode==='Empty tank'?0:300)
    assert.ok(next.used<=45)
    s=next
  }
  return s
}
test('Three distinct pots, skip wet soil and return',()=>{
 const s=run('Normal')
 assert.equal(s.phase,'Complete')
 assert.deepEqual(s.pos,[13,16])
 assert.deepEqual(s.log.map(p=>[p.id,p.ml]),[[1,45],[2,0],[3,30]])
})
test('Detour after a new obstacle',()=>{
 const s=run('New obstacle')
 assert.ok(s.events.some(e=>e.note.includes('replanning')))
 assert.equal(s.phase,'Complete')
 for(const [x,y] of s.trail)for(const [u,v] of s.blocks)assert.ok(Math.max(Math.abs(x-u),Math.abs(y-v))>1)
})
for(const mode of ['Blocked','Lost marker','Sensor fault','Empty tank','Arm fault']){
 test(mode,()=>{const s=run(mode);assert.equal(s.phase,'Stopped');assert.equal(s.total,0);assert.equal(s.pump,false)})
}
test('Pump pause, restart and latched emergency stop',()=>{
 const s=run('Normal',v=>v.pump)
 assert.equal(s.pump,true)
 const pause=action(s,'Pause')
 assert.equal(pause.pump,false)
 assert.equal(tick(pause),pause)
 assert.ok(tick(action(pause,'Resume')).total>s.total)
 const stop=action(s,'Stop')
 assert.equal(stop.pump,false)
 assert.equal(tick(action(stop,'Resume')),stop)
})
test('Cap water when moisture never rises',()=>assert.deepEqual(run('No response').log.map(p=>p.ml),[45,0,45]))
test('Reject malformed observations, impossible moves and missing data',()=>{
 assert.equal(estimate({id:2,width:20,u:320,v:240},1),null)
 assert.equal(arm(20,-5,true,true),null)
 assert.equal(arm(20,30,true,false),null)
 assert.equal(dose(null,0,50),null)
 assert.equal(route([1,1],[2,2],[[2,2]]),null)
})
test('All wet pots skip irrigation',()=>{
 let s=action({...initial(),moisture:[67,91,55]},'Start')
 while(s.running)s=tick(s)
 assert.equal(s.phase,'Complete')
 assert.equal(s.total,0)
})
test('Partial dose and depletion stop',()=>{
 let s=action({...initial(),water:7},'Start')
 while(s.running)s=tick(s)
 assert.equal(s.total,7)
 assert.equal(s.phase,'Stopped')
 assert.equal(s.pump,false)
})
test('Pump failure does not dispense',()=>{
 const s=run('Pump fault')
 assert.equal(s.total,0)
 assert.equal(s.phase,'Stopped')
})
