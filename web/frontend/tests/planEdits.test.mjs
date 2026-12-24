import assert from 'node:assert/strict'
import test from 'node:test'
import {build} from 'vite'

// Use the shipped TS functions. No browser, dev server or generated files.
const [{output}]=await build({configFile:false,logLevel:'error',build:{
  write:false,lib:{entry:'tests/planTestEntry.ts',formats:['es']}
}})
const {applyChanges,changesBetween,mergeDraft,sameBase,sameValue,createRenderer,nextTick,ref,useWorkbench,
  useFlight,checks,targetsFor,assignRole,applyAircraft,editAircraft,fitMount,parseListener,readEVLog,stationaryEV,averageEV}=
  await import('data:text/javascript;base64,'+Buffer.from(output[0].code).toString('base64'))

test('pair changes preserve plan visual settings, network identity and frame checks',()=>{
  const p={ground:{source_system_id:245},aircraft:{},leader:'body_5',follower:'body_4',
    flight_xyz:{enabled:true,polarity:[-1,1,1,-1],target_mm:[4,8,null],camera_rpy_deg:[0,90,0]}}
  for(const role of ['leader','follower']){
    const d=editAircraft(p)
    d.id=p[role]
    Object.assign(d.aircraft,{role,ip:'192.168.32.'+d.aircraft.sys_id,frame_check:'a'.repeat(64)})
    assert.equal(applyAircraft(p,d),'')
  }
  p.aircraft.body_4.frame_check='b'.repeat(64)
  const edit=editAircraft(p,'body_4')
  edit.aircraft.label='子机'
  assert.equal(applyAircraft(p,edit),'')
  assert.equal(p.aircraft.body_4.frame_check,'b'.repeat(64))
  const original=structuredClone(p)
  assignRole(p,'body_4','leader')
  assert.equal(p.follower,'body_5')
  assert.equal(p.aircraft.body_4.ip,original.aircraft.body_4.ip)
  assert.deepEqual(p.flight_xyz,original.flight_xyz)
  for(const a of Object.values(p.aircraft)){
    assert.ok(!Object.hasOwn(a,'camera')&&!Object.hasOwn(a,'tag'))
  }
  assert.equal(p.aircraft.body_4.frame_check,'b'.repeat(64))
  assert.equal(p.aircraft.body_5.frame_check,'a'.repeat(64))
  assignRole(p,'body_4','follower')
  assert.deepEqual(p,original)
  const d=editAircraft(p)
  assert.equal(d.aircraft.frame_check,null)
  assert.equal('airframe' in d.aircraft,false)
  assert.doesNotMatch(JSON.stringify(d.aircraft),/hover_local|arm_reference_mm|arm_notes|local_x_yaw_deg|translation_m|"calibrated"/)
  d.aircraft.ip='192.168.32.77'
  assert.equal(applyAircraft(p,d),'')
  assert.equal(p.follower,d.id)
  assert.ok(!('camera' in d.aircraft)&&!('tag' in d.aircraft))
  assert.deepEqual(p.aircraft.body_5,original.aircraft.body_5)
  assert.deepEqual(p.flight_xyz,original.flight_xyz)
  p.aircraft.body_4.enabled=false
  assignRole(p,'body_4','leader')
  assert.equal(p.leader,'body_5')
  assignRole(p,d.id,'leader')
  assert.equal(p.leader,d.id)
  assert.ok(!Object.hasOwn(p.flight_xyz,"tag_id"))
  const rename=editAircraft(p,'body_5')
  rename.id='replacement'
  assert.equal(applyAircraft(p,rename),'')
  assert.equal(p.aircraft.replacement.frame_check,null)
  assert.deepEqual(p.flight_xyz,original.flight_xyz)
})

async function flightPage(t,initial=null,changed=false){
  const posts=[], reads=[]
  const state={busy:!!initial,generation:'A',session:initial,defaults:{
    hover:{offboard_wait_s:60},intermediate:{dwell_s:0},final:{dwell_s:1}}}
  const plan={flight_busy:false,base:{plan_id:'selected',version:2},
    plan:{name:'测试',version:2},profile:{version:11,leader:'body_5',follower:'body_4',points:[{x:'hold'},{x:1}]}}
  state.handover={base:plan.base,revision:'h1',aircraft:{body_4:{verified:true},body_5:{verified:true}}}
  const session={id:'once',review:'123',phase:'GROUND_REVIEW',can_start:true,age_ms:0,released:false,cancel_pending:false}
  if(changed){
    state.airframes={body_4:{sys_id:4},body_5:{sys_id:5}}
    state.handover.aircraft.body_7={verified:false}
    Object.assign(plan.profile,{leader:'body_4',follower:'body_7',aircraft:{body_4:{sys_id:4},body_7:{sys_id:7}}})
  }
  let model,poll,offline=false
  t.mock.method(globalThis,'fetch',async(path,options)=>{
    assert.equal(options.mode,'same-origin')
    assert.equal(options.redirect,'error')
    if(path==='/api/flight-enabled'){
      assert.equal(options.headers.Authorization,undefined)
      return {ok:true,json:async()=>({enabled:true,local_ui:true})}
    }
    if(path==='/api/workbench'){
      assert.equal(options.headers.Authorization,undefined)
      return {ok:true,json:async()=>plan}
    }
    assert.equal(options.headers.Authorization,undefined)
    assert.equal(options.headers['X-Multi-UAV-Client'],'flight-workbench')
    if(options.method==='POST'){
      const payload=JSON.parse(options.body)
      posts.push([path,payload])
      if(path==='/api/flight/configure'){
        const saved=structuredClone(plan)
        saved.plan.version=saved.base.version=3
        saved.profile={...saved.profile,points:payload.points,flight_hover:payload.hover}
        state.handover.base=saved.base
        return {ok:true,json:async()=>saved}
      }
      if(path==='/api/flight/handover'){
        state.handover.revision='h2'
        state.handover.aircraft[payload.name].verified=payload.verified
      }
      if(path==='/api/flight/trim')state.session.trim.pending=true
      if(path==='/api/flight/connect')Object.assign(state,{busy:true,generation:'B',session})
      if(path==='/api/flight/start')session.released=true
    }else reads.push(path)
    if(offline)throw new Error('connection lost')
    return {ok:true,json:async()=>structuredClone(state)}
  })
  t.mock.method(globalThis,'setInterval',callback=>{poll=callback})
  const renderer=createRenderer({insert(){},remove(){},createComment:()=>({})})
  const app=renderer.createApp({setup(){model=useFlight();return ()=>null}})
  app.mount({})
  t.after(()=>app.unmount())
  await new Promise(setImmediate)
  assert.equal(model.enabled.value,true)
  assert.deepEqual(reads,['/api/flight'])
  assert.deepEqual(posts,[])
  return {model,posts,poll,session,plan,disconnect:()=>{offline=true}}
}
const allChecks=()=>Object.fromEntries(Object.keys(checks).map(key=>[key,true]))

test('live connection requires independent records and pins their revision alongside both IDs',async t=>{
  const {model:m,posts}=await flightPage(t,null,true)
  assert.equal(m.canConnect.value,false)
  await m.act('connect')
  assert.equal(posts.length,0)
  await m.recordHandover('body_7',true)
  assert.equal(posts[0][0],'/api/flight/handover')
  assert.equal(posts[0][1].revision,'h1')
  assert.equal(posts[0][1].name,'body_7')
  await m.act('reload')
  assert.equal(m.canConnect.value,true)
  await m.act('connect')
  assert.deepEqual(posts[1][1].pair,['body_4','body_7'])
  assert.equal(posts[1][1].handover_revision,'h2')
  assert.equal(posts[1][1].sources,undefined)
})

test('flight editor isolates per-point drafts and pins the saved version before consent',async t=>{
  const {model:m,posts,plan,poll}=await flightPage(t)
  assert.equal(m.canConnect.value,true)
  m.edit()
  assert.equal(m.canConnect.value,false)
  assert.deepEqual(m.draft.value.points.map(p=>p.arrival.dwell_s),[0,1])
  m.draft.value.points[1].arrival.dwell_s=.45
  m.draft.value.points[1].x=1.03
  m.draft.value.hover.offboard_wait_s=39
  assert.equal(plan.profile.points[1].x,1)
  await m.act('connect')
  assert.equal(posts.length,0)
  await m.save()
  assert.equal(m.draft.value,undefined)
  assert.equal(m.canConnect.value,false)
  await poll()
  assert.equal(m.canConnect.value,true)
  assert.equal(posts.length,1)
  assert.equal(m.configuration.value.points[1].arrival.dwell_s,.45)
  assert.equal(m.configuration.value.hover.offboard_wait_s,39)
  assert.equal(posts[0][0],'/api/flight/configure')
  assert.equal(posts[0][1].base.version,2)
  await m.act('connect')
  assert.equal(posts[1][1].base.version,3)
})

test('visual trim only sends a single XYZ step for the observed leg and allows takeover',async t=>{
  const s={id:'live',phase:'VISUAL_YAW',released:true,stamp:1234,active:3,age_ms:20,
    follower:{mode:'OFFBOARD'},trim:{revision:2,pending:false}}
  const {model:m,posts}=await flightPage(t,s)
  await m.trim('yaw',1)
  assert.equal(posts.length,0)
  await Promise.all([m.trim('y',.01),m.trim('y',.01)])
  await m.trim('y',.01)
  assert.deepEqual(posts,[['/api/flight/trim',{id:'live',phase:'VISUAL_YAW',stamp:1234,
    index:3,revision:2,axis:'y',delta:.01}]])
  await m.act('takeover')
  assert.equal(posts[1][0],'/api/flight/takeover')
})

test('flight: separate connection consent, pinned revision and one confirmation per route',async t=>{
  const {model:m,posts,plan}=await flightPage(t)
  assert.equal(m.canConnect.value,true)
  assert.deepEqual(posts,[])
  await Promise.all([m.act('connect'),m.act('connect')])
  assert.deepEqual(posts,[['/api/flight/connect',{base:plan.base,ground:true,generation:'A',pair:['body_5','body_4'],handover_revision:'h1'}]])
  assert.equal(posts.length,1)
  assert.equal(m.canStart.value,true)
  await Promise.all([m.act('start'),m.act('start')])
  await m.act('start')
  assert.equal(posts.length,2)
  assert.deepEqual(posts[1],['/api/flight/start',{id:'once',review:'123',confirmations:allChecks()}])
})

test('flight: unready plans block connection and a lost connect response is not retried',async t=>{
  const {model:m,posts,poll,disconnect,plan}=await flightPage(t)
  for(const invalid of [{flight_busy:true},{warning:'invalid'},{base:{version:0}}]){
    m.plan.value={...plan,...invalid}
    assert.equal(m.canConnect.value,false)
    await m.act('connect')
  }
  assert.deepEqual(posts,[])
  m.plan.value=plan
  disconnect()
  await m.act('connect')
  await poll()
  assert.equal(m.canConnect.value,false)
  assert.deepEqual(posts,[['/api/flight/connect',{base:plan.base,ground:true,generation:'A',pair:['body_5','body_4'],handover_revision:'h1'}]])
})

test('flight: only a fresh ground review allows a click, lost response never retries start',async t=>{
  const {model:m,posts,poll,session,disconnect}=await flightPage(t)
  await m.act('connect')
  for(const invalid of [{age_ms:1000},{age_ms:null},{review:null},{can_start:false},{cancel_pending:true}]){
    const original={...session}
    Object.assign(session,invalid)
    await poll()
    assert.equal(m.canStart.value,false)
    await m.act('start')
    assert.equal(posts.length,1)
    Object.assign(session,original)
  }
  session.review='456'
  await poll()
  assert.equal(m.canStart.value,true)
  assert.equal(posts.length,1)
  disconnect()
  await m.act('start')
  await poll()
  assert.equal(m.online.value,false)
  assert.equal(posts.length,2)
  assert.equal(posts[1][1].review,'456')
})

test('flight: reopening a running mission only observes and can request manual takeover',async t=>{
  const {model:m,posts,poll}=await flightPage(t,{id:'live',phase:'WAIT_OFFBOARD',
    released:true,age_ms:500,remaining_s:.1})
  await poll()
  assert.equal(m.remaining.value,0)
  await m.act('start')
  await m.act('connect')
  await m.act('takeover')
  assert.deepEqual(posts,[['/api/flight/takeover',{id:'live'}]])
})

test('flight map: completed targets and current measured hold survive changes of leader pose',()=>{
  const anchor={x:5,y:4,z:1,yaw:90}
  const points=Array(3).fill({x:'hold',y:'hold',z:2,yaw:'hold'})
  const s={leader:{x:2,y:1,z:1,yaw:135},follower:{x:0,y:0,z:0,yaw:0},
    active:1,target:anchor,completed:[anchor],points}
  assert.deepEqual(targetsFor(s),[anchor,anchor,{...anchor,z:3}])
})

function tabs(){
  const profile={
    version:11,leader:'body_5',follower:'body_4',
    aircraft:{
      body_5:{label:'A'},body_4:{label:'B'}
    },
    flight_tuning:{speed:.30,deadband_deg:1},flight_hover:{hover_dwell_s:2,hover_max_speed_mps:.1},
    flight_xyz:{yaw_target_deg:0,yaw_enabled:true,axes:[true,true,false]},
    points:[{name:'目标',x:'hold',y:'hold',z:1,yaw:0}]
  }
  const base={session:'workbench',plan_id:'main',revision:0,version:0}
  const origin={profile,base}
  const latest={...base,revision:1,version:1}
  const a=structuredClone(profile),b=structuredClone(profile)
  return {origin,latest,a,b,merge:()=>mergeDraft(origin,a,latest,b,false)}
}

// Mount only the production composable. Advance the poll manually so an
// update can arrive between opening and applying the parameter sheet.
async function editor(t,profile,base){
  const editing=ref(false)
  let model,poll
  let state={profile,base,plan:{id:base.plan_id,name:'主方案',version:base.version},
    flight_busy:false,revision:base.revision}
  t.mock.method(globalThis,'fetch',async(path,options)=>{
    assert.equal(path,'/api/workbench')
    assert.equal(options.method,'GET')
    return {ok:true,json:async()=>structuredClone(state)}
  })
  t.mock.method(globalThis,'setTimeout',callback=>{poll=callback})
  const renderer=createRenderer({insert(){},remove(){},createComment:()=>({})})
  const app=renderer.createApp({setup(){
    model=useWorkbench(editing)
    return ()=>null
  }})
  app.mount({})
  t.after(()=>app.unmount())
  await new Promise(setImmediate)
  assert.ok(model.online.value)
  editing.value=true
  await nextTick()
  const opened=model.origin.value.base
  return {model,opened,
    async receive(profile,base){
      state={...state,profile,base,plan:{...state.plan,version:base.version}}
      await poll()
      await nextTick()
    },
    async apply(draft){
      model.draft.value=applyChanges(model.draft.value,changesBetween(profile,draft))
      editing.value=false
      await nextTick()
    }
  }
}

test('polling during the editor keeps its base and rebases only after applying',async t=>{
  const {origin,a,b,latest}=tabs()
  const {model,opened,receive,apply}=await editor(t,origin.profile,origin.base)
  b.flight_tuning.speed=.15
  await receive(b,latest)
  assert.equal(model.conflict.value,true)
  assert.equal(model.draft.value.flight_tuning.speed,.30)
  assert.deepEqual(model.origin.value.base,opened)
  a.flight_hover.hover_dwell_s=3.5
  await apply(a)
  assert.equal(model.conflict.value,false)
  assert.equal(model.dirty.value,true)
  assert.equal(model.draft.value.flight_tuning.speed,.15)
  assert.equal(model.draft.value.flight_hover.hover_dwell_s,3.5)
  assert.deepEqual(model.origin.value.base,latest)
})

test('a newer poll invalidates a pending resolution of the same field',async t=>{
  const {origin,a,b,latest}=tabs()
  const {model,receive,apply}=await editor(t,origin.profile,origin.base)
  a.flight_hover.hover_dwell_s=3.5
  b.flight_hover.hover_dwell_s=4
  await receive(b,latest)
  await apply(a)
  assert.equal(model.collisions.value[0].remote,4)
  const newest={...latest,revision:2,version:2}
  b.flight_hover.hover_dwell_s=5
  b.flight_tuning.speed=.15
  await receive(b,newest)
  model.resolveConflict(latest,[true])
  assert.equal(model.conflict.value,true)
  assert.equal(model.collisions.value[0].remote,5)
  model.resolveConflict(newest,[true])
  assert.equal(model.conflict.value,false)
  assert.equal(model.draft.value.flight_hover.hover_dwell_s,3.5)
  assert.equal(model.draft.value.flight_tuning.speed,.15)
})

test('A changes hover after B saves speed. Only hover is submitted',()=>{
  const {origin,a,b,merge}=tabs()
  b.flight_tuning.speed=.15
  a.flight_hover.hover_dwell_s=3.5
  const {combined,collisions}=merge()
  assert.deepEqual(collisions,[])
  assert.equal(combined.flight_tuning.speed,.15)
  assert.equal(combined.flight_hover.hover_dwell_s,3.5)
  assert.deepEqual(changesBetween(b,combined),[{path:['flight_hover','hover_dwell_s'],value:3.5}])
  assert.equal(origin.profile.flight_hover.hover_dwell_s,2)
  assert.equal(b.flight_hover.hover_dwell_s,2)
})

test('conflicting fields require individual choices, preserving both other edits',()=>{
  const {a,b,merge}=tabs()
  a.flight_hover.hover_dwell_s=3.5
  a.flight_hover.hover_max_speed_mps=.12
  a.flight_xyz.yaw_enabled=false
  b.flight_hover.hover_dwell_s=4
  b.flight_hover.hover_max_speed_mps=.14
  b.flight_tuning.speed=.15
  const {combined,collisions}=merge()
  assert.deepEqual(collisions,[
    {path:['flight_hover','hover_dwell_s'],original:2,value:3.5,remote:4},
    {path:['flight_hover','hover_max_speed_mps'],original:.1,value:.12,remote:.14}
  ])
  const chosen=applyChanges(combined,[collisions[0]])
  assert.deepEqual(chosen.flight_hover,{hover_dwell_s:3.5,hover_max_speed_mps:.14})
  assert.equal(chosen.flight_xyz.yaw_enabled,false)
  assert.equal(chosen.flight_tuning.speed,.15)
  assert.equal(combined.flight_hover.hover_dwell_s,4)
})

test('identical edits converge even with different key order. Zero is a value',()=>{
  const {a,b,merge}=tabs()
  a.flight_hover.hover_dwell_s=3
  b.flight_hover={hover_max_speed_mps:.1,hover_dwell_s:3}
  a.flight_tuning.deadband_deg=0
  const {combined,collisions}=merge()
  assert.deepEqual(collisions,[])
  assert.deepEqual(changesBetween(b,combined),[{path:['flight_tuning','deadband_deg'],value:0}])
  assert.ok(sameValue(a,combined))
})

test('changing array order or an axis never splices two competing queues or sets of axes',()=>{
  const {a,b,merge}=tabs()
  a.points[0].x=0
  b.points.unshift({...b.points[0],name:'新航点'})
  a.flight_xyz.axes[0]=false
  b.flight_xyz.axes[2]=true
  const {combined,collisions}=merge()
  assert.deepEqual(combined,b)
  assert.deepEqual(collisions.map(c=>c.path),[['flight_xyz','axes'],['points']])
  assert.deepEqual(applyChanges(combined,collisions),a)
})

test('concurrent Yaw target edits conflict without touching the fleet',()=>{
  const {a,b,merge}=tabs()
  a.flight_xyz.yaw_target_deg=12
  b.flight_xyz.yaw_target_deg=9
  const {combined,collisions}=merge()
  assert.deepEqual(collisions.map(c=>c.path),[['flight_xyz','yaw_target_deg']])
  assert.deepEqual(combined,b)
  assert.deepEqual(applyChanges(combined,collisions),a)
})

test('an updated roster and an edit to an existing aircraft collide as a group',()=>{
  const {a,b,merge}=tabs()
  a.aircraft.body_4.label='子机'
  b.aircraft.reserve={label:'备用'}
  const {combined,collisions}=merge()
  assert.deepEqual(collisions.map(c=>c.path),[['aircraft']])
  assert.deepEqual(combined,b)
})

test('session, selected plan, saved version and revision are all part of the stamp',()=>{
  const {origin,latest,a,b,merge}=tabs()
  assert.ok(sameBase(origin.base,{...origin.base}))
  for(const key of Object.keys(origin.base)){
    const changed={...origin.base,[key]:String(origin.base[key])+'2'}
    assert.equal(sameBase(origin.base,changed),false)
    if(['session','plan_id'].includes(key))assert.equal(mergeDraft(origin,a,changed,b,false),undefined)
  }
  assert.equal(mergeDraft(origin,a,latest,b,true),undefined)
  b.leader='body_6'
  assert.equal(merge(),undefined)
  b.leader='body_5'
  b.aircraft.body_5.label='另一机组'
  a.follower='body_7'
  assert.equal(merge(),undefined)
})

test('four mocap headings recover FRD signs and pivot in FLU and NED',()=>{
  const flu=[[2.04,.98],[2.02,1.04],[1.96,1.02],[1.98,.96]]
  const ned=[[2.04,1.02],[1.98,1.04],[1.96,.98],[2.02,.96]]
  for(const [frame,rows] of [['WORLD_FLU',flu],['NED',ned]]){
    const result=fitMount(rows.map(([x,y],i)=>({x,y,yaw:[0,90,-180,-90][i]})),frame)
    for(const [field,value] of Object.entries({forward:.04,right:.02,cx:2,cy:1,rms:0}))
      assert.ok(Math.abs(result[field]-value)<1e-12,field)
  }
})
test('mocap fit uses measured headings and detects inconsistency instead of fitting a circle only',()=>{
  const samples=[-1,87,181,273].map(yaw=>{
    const t=yaw*Math.PI/180,c=Math.cos(t),s=Math.sin(t)
    return {yaw,x:-5-.035*c-.012*s,y:3-.035*s+.012*c}
  })
  const result=fitMount(samples,'WORLD_FLU')
  assert.ok(Math.abs(result.forward+.035)<1e-12)
  assert.ok(Math.abs(result.right+.012)<1e-12)
  samples[0].x+=.04
  assert.ok(fitMount(samples,'WORLD_FLU').rms>.01)
  assert.throws(()=>fitMount(samples.slice(1),'WORLD_FLU'))
  assert.throws(()=>fitMount(samples.map(p=>({...p,yaw:0})),'WORLD_FLU'))
  assert.throws(()=>fitMount(samples.map(p=>({...p,x:NaN})),'WORLD_FLU'))
})

test('PX4 listener requires the raw topic and averages angles across the wrap',()=>{
  const line=(time,k)=>[
    'TOPIC: vehicle_visual_odometry instance 0 #1',' vehicle_visual_odometry',
    '    timestamp: '+time+' (0.02 seconds ago)','    position: [1.00, 1.20, -0.15]',
    '    q: [0.001, 0, 0, '+k+'] (Roll: 0.0 deg, Pitch: 0.0 deg, Yaw: 179.9 deg)',
    '    pose_frame: 2','    reset_counter: 0',''].join('\n')
  const src=line(100,1)+line(200,-1)
  const c=averageEV(parseListener(src))
  assert.equal(c.index,2)
  assert.equal(c.count,2)
  assert.equal(c.yaw,-180)
  assert.equal(c.z,-.15)
  assert.throws(()=>parseListener(src.replace('vehicle_visual_odometry','vehicle_odometry')))
  assert.throws(()=>parseListener(src.replace('1.00','NaN')))
  assert.throws(()=>parseListener(src.replace('pose_frame: 2','pose_frame: 0')))
  assert.throws(()=>averageEV(parseListener(src.replace('200','100'))))
  assert.throws(()=>averageEV(parseListener(src.replace('1.20','1.21'))))
  assert.throws(()=>averageEV(parseListener(src.replace('reset_counter: 0','reset_counter: 1'))))
})

test('ULog import checks SYS, reads fields by format, extracts only static pre-EKF samples',()=>{
  const records=[Buffer.from([85,76,111,103,1,18,53,1,0,0,0,0,0,0,0,0])]
  function add(type,...chunks){
    const data=Buffer.concat(chunks.map(a=>Buffer.from(a)))
    const h=Buffer.alloc(3)
    h.writeUInt16LE(data.length)
    h.write(type,2)
    records.push(h,data)
  }
  const name='vehicle_visual_odometry',key='int32_t MAV_SYS_ID'
  add('B',Buffer.alloc(40))
  add('F',name+':uint64_t timestamp;uint64_t timestamp_sample;float[3] position;float[4] q;uint8_t pose_frame;uint8_t reset_counter;')
  add('P',[key.length],key,[4,0,0,0])
  const file=()=>Uint8Array.from(Buffer.concat(records)).buffer
  assert.throws(()=>readEVLog(file(),4),/缺少 vehicle_visual_odometry/)
  add('A',[0,17,0],name)
  for(let i=0;i<4;i++){
    const t=i*Math.PI/2
    for(let j=0;j<11;j++){
      const data=Buffer.alloc(46)
      data.writeBigUInt64LE(BigInt(1000000*(i+1)+50000*j))
      const nums=[1+.04*Math.cos(t)-.02*Math.sin(t),2+.04*Math.sin(t)+.02*Math.cos(t),-.15,
        Math.cos(t/2),0,0,Math.sin(t/2)]
      nums.forEach((n,index)=>data.writeFloatLE(n,16+index*4))
      data[44]=1
      add('D',[17,0],data)
    }
  }
  const samples=readEVLog(file(),4)
  const groups=stationaryEV(samples)
  assert.deepEqual(groups.map(g=>g.index),[0,1,2,3])
  assert.ok(Math.abs(fitMount(groups,'NED').right-.02)<1e-6)
  samples[4]=null
  assert.equal(stationaryEV(samples).length,3)
  assert.throws(()=>readEVLog(file(),5),/不匹配/)
  assert.throws(()=>readEVLog(file().slice(0,-2),4),/截断/)
})
