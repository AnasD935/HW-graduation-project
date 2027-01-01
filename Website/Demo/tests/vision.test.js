import process from 'node:process'
import {execFileSync} from 'node:child_process'
import {test} from 'node:test'
import assert from 'node:assert/strict'
import {estimate} from '../src/mission/engine.js'
test('OpenCV marker corners feed the alignment controller',()=>{
 const images=JSON.parse(execFileSync(process.platform==='win32'?'python':'python3',['-B','vision_observation.py'],{encoding:'utf8'}))
 const errors=images.map((obs,i)=>estimate(obs,i+1))
 assert.equal(errors[0].side,25)
 assert.equal(errors[0].forward,190)
 assert.equal(errors[1].side,0)
 assert.ok(Math.abs(errors[2].forward)<1 && Math.abs(errors[2].side)<1)
})

