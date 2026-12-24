import assert from 'node:assert/strict'
import test from 'node:test'
import {build} from 'vite'
import vue from '@vitejs/plugin-vue'
import {createRenderer,reactive,nextTick} from 'vue'

// Mount the actual templates in memory with no HTTP, sockets or flight service.
async function panel(name,props){
  const [{output}]=await build({configFile:false,plugins:[vue()],logLevel:'error',build:{
    write:false,lib:{entry:'src/'+name+'.vue',formats:['es']},rollupOptions:{external:['vue']}
  }})
  const source=output.find(o=>o.type==='chunk').code.replaceAll('"vue"',JSON.stringify(import.meta.resolve('vue')))
  const {default:component}=await import('data:text/javascript;base64,'+Buffer.from(source).toString('base64'))
  const element=(tag,text='')=>({tag,tagName:tag.toUpperCase(),text,children:[],props:{},
    addEventListener(){},get options(){return this.children},querySelectorAll(){return []},
    style:{setProperty(){}},showModal(){this.open=true},close(){this.open=false}})
  const renderer=createRenderer({
    insertStaticContent(html,parent,before){
      const node=element('static',html)
      node.parent=parent
      parent.children.splice(before?parent.children.indexOf(before):parent.children.length,0,node)
      return [node,node]
    },
    insert(node,parent,before){
      node.parent=parent
      parent.children.splice(before?parent.children.indexOf(before):parent.children.length,0,node)
    },
    remove(node){const c=node.parent.children;c.splice(c.indexOf(node),1)},
    createElement:tag=>element(tag),createText:text=>element('text',text),createComment:()=>element('comment'),
    setText(node,text){node.text=text},setElementText(node,text){node.text=text;node.children=[]},
    parentNode:node=>node.parent,nextSibling:node=>node.parent.children[node.parent.children.indexOf(node)+1],
    patchProp(node,k,_,v){node.props[k]=v;if(k==='value')node.value=v}
  })
  const root=element('root')
  const app=renderer.createApp(component,props)
  app.mount(root)
  function walk(node){return [node,...node.children.flatMap(walk)]}
  const text=(node=root)=>walk(node).map(n=>n.text).join('')
  return {find:f=>walk(root).find(f),text,close:()=>app.unmount()}
}

test('actual editor buttons trim a numeric coordinate without mutating other legs',async()=>{
  const arrival={xy_tolerance_m:.05,z_tolerance_m:.03,yaw_tolerance_deg:5,dwell_s:1,max_gap_ms:100,
    max_age_ms:100,max_relative_speed_mps:.05,max_relative_yaw_rate_deg_s:5}
  const point={name:'对接',x:'hold',y:-.485999,z:.3,yaw:160,arrival}
  const draft=reactive({points:[structuredClone(point),structuredClone(point)],hover:{hover_dwell_s:1.5}})
  const panelUI=await panel('FlightEditor',{draft,defaults:{final:arrival,intermediate:arrival},canSave:true})
  for(let i=0;i<3;i++)panelUI.find(n=>n.props['aria-label']==='Y 左增加').props.onClick()
  assert.equal(draft.points[0].y,-.455999)
  assert.equal(draft.points[1].y,-.485999)
  assert.equal(draft.points[0].x,'hold')
  assert.match(panelUI.text(),/最大相对角速度/)
  panelUI.close()
})

test('visual XYZ starts blank and disabled, accepts mm and invalidates changed orientation',async()=>{
  const xyz=reactive({enabled:false,verified:false,axes:[true,true,true],target_mm:[null,null,null],camera_rpy_deg:[null,null,null],
    wait_s:60,duration_s:15,limit_wait:false,limit_duration:false,max_offset_mm:100,max_error_mm:100,
    camera_axes:[true,true,false],polarity:[1,1,1,-1],yaw_enabled:true,yaw_target_deg:0,yaw_verified:false})
  const ui=await panel('FlightXYZEditor',{xyz,point:{x:0,y:0,z:'hold',yaw:0}})
  const input=label=>ui.find(n=>n.props['aria-label']===label)
  const enable=()=>ui.find(n=>n.tag==='input'&&n.parent?.tag==='label'&&ui.text(n.parent).includes('启用末点'))
  assert.match(ui.text(),/末点视觉 XYZ · 关闭/)
  assert.equal(input('目标 Tag ID'),undefined)
  assert.ok(!Object.hasOwn(xyz,'tag_id'))
  assert.equal(xyz.enabled,false)
  for(const label of ['视觉闭环持续秒数','最大累计补偿 mm','视觉误差门限 mm']){
    assert.equal(input(label).props.type,'number')
    assert.equal(input(label).props.max,undefined)
  }
  assert.ok(enable().props.disabled)
  for(const [key,value] of Object.entries({'相机目标 X 右':15,'相机目标 Y 下':-20,'相机目标 Z 光轴向前':310,
      '安装角 Roll':0,'安装角 Pitch':90,'安装角 Yaw':0})){
    input(key).props.onInput({target:{valueAsNumber:value}})
  }
  await nextTick()
  assert.deepEqual(xyz.target_mm,[15,-20,310])
  assert.deepEqual(xyz.camera_rpy_deg,[0,90,0])
  assert.ok(enable().props.disabled)
  const verify=ui.find(n=>n.tag==='input'&&n.parent?.tag==='label'&&ui.text(n.parent).includes('已实测核对'))
  verify.props.onChange({target:{checked:true}})
  await nextTick()
  assert.ok(!enable().props.disabled)
  xyz.enabled=true
  await nextTick()
  assert.match(ui.text(),/已启用/)
  input('视觉 Yaw 极性').props.onChange({target:{value:'1'}})
  await nextTick()
  assert.match(ui.text(),/已实测确认 Yaw/)
  assert.equal(xyz.enabled,true)
  input('视觉 Y 下 极性').props.onChange({target:{value:'-1'}})
  assert.deepEqual(xyz.polarity,[1,-1,1,1])
  assert.equal(xyz.enabled,false)
  assert.equal(xyz.verified,false)
  xyz.enabled=xyz.verified=true
  verify.props.onChange({target:{checked:false}})
  assert.equal(xyz.enabled,false)
  verify.props.onChange({target:{checked:true}})
  xyz.enabled=true
  input('安装角 Pitch').props.onInput({target:{valueAsNumber:20}})
  assert.equal(xyz.verified,false)
  assert.equal(xyz.enabled,false)
  ui.close()
})

test('waypoint trim excludes heading during visual yaw and reports the selected increment',async()=>{
  const events=[]
  const run=reactive({active:0,points:[{name:'对接'}],phase:'VISUAL_YAW',trim:{pending:false}})
  const ui=await panel('FlightTrim',{run,step:5,enabled:true,onTrim:(...args)=>events.push(args)})
  assert.match(ui.text(),/视觉闭环控制中/)
  assert.doesNotMatch(ui.text(),/顺时针/)
  ui.find(n=>n.tag==='button'&&n.text.includes('左')).props.onClick({})
  assert.deepEqual(events,[['y',.005]])
  run.phase='NAVIGATING'
  await nextTick()
  ui.find(n=>n.tag==='button'&&n.text.includes('逆时针')).props.onClick({})
  assert.deepEqual(events[1],['yaw',.5])
  ui.close()
})

test('combined trim only changes enabled board targets in mm and degrees',async()=>{
  const events=[]
  const run=reactive({active:0,points:[{name:'对接'}],phase:'VISUAL_COMBINED',trim:{pending:false},
    visual_axes:[true,true,false,true],visual_targets:[10,-3,null,179],tag_xyz_mm:[12,1,300],raw_error_deg:-179})
  const ui=await panel('FlightTrim',{run,step:5,enabled:true,onTrim:(...args)=>events.push(args)})
  const action=label=>ui.find(n=>n.props['aria-label']===label)
  assert.match(ui.text(),/179.0 \/ -179.0 \/ 2.0/)
  assert.equal(action('视觉 Z 增加'),undefined)
  action('视觉 X 减少').props.onClick({})
  action('视觉 YAW 增加').props.onClick({})
  assert.deepEqual(events,[['tag_x',-5],['tag_yaw',.5]])
  ui.close()
})

const flush=()=>new Promise(setImmediate)
async function workbench(t,enabled=true,initialSession=null,localUI=true,dual=false,board=false){
  let ui
  t.after(()=>ui?.close())
  const events={addEventListener(){},removeEventListener(){}}
  const globals={window:{...events,scrollTo(){}},document:{...events,hidden:false},
    history:{replaceState(_a,_b,url){location.href=url.href}},location:{href:'http://workbench.invalid/'},
    ResizeObserver:class{observe(){}disconnect(){}}}
  for(const [k,v] of Object.entries(globals)){
    const previous=Object.getOwnPropertyDescriptor(globalThis,k)
    Object.defineProperty(globalThis,k,{configurable:true,value:v})
    t.after(()=>{if(previous)Object.defineProperty(globalThis,k,previous);else delete globalThis[k]})
  }
  const frame='a'.repeat(64)
  const aircraft=role=>({role,label:'',enabled:true,frame_check:frame})
  const points=[{name:'对齐',x:'hold',y:'hold',z:'hold',yaw:0},{name:'对接',x:.5,y:1,z:1,yaw:0}]
  const plan={revision:0,warning:'',flight_busy:false,
    preview:{leader:{x:0,y:0,z:1,yaw:0},follower:{x:0,y:-1.2,z:1,yaw:0}},
    plan:{id:'test',name:'实机测试',version:1},base:{version:1},profile:{
      version:11,leader:'body_5',follower:'body_4',aircraft:{body_5:aircraft('leader'),body_4:aircraft('follower')},
      points,ground:{}}}
  const final={xy_tolerance_m:.05,z_tolerance_m:.03,yaw_tolerance_deg:5,dwell_s:1,max_gap_ms:100,
    max_age_ms:100,max_relative_speed_mps:.05,max_relative_yaw_rate_deg_s:5}
  const defaults={hover:{hover_dwell_s:1.5,hover_max_age_ms:100,hover_max_gap_ms:150,handover_max_age_ms:300,
      hover_yaw_max_age_ms:100,handover_yaw_max_age_ms:300,offboard_wait_s:60},
    xyz:{enabled:false,verified:false,axes:[true,true,false],target_mm:[null,null,null],camera_rpy_deg:[null,null,null],
      camera_axes:[true,true,false],polarity:[1,1,1,-1],yaw_enabled:true,yaw_target_deg:0,yaw_verified:false,
      wait_s:60,duration_s:15,limit_wait:false,limit_duration:false,max_offset_mm:100,max_error_mm:100},
    final,intermediate:{...final,dwell_s:0}}
  const status={busy:!!initialSession,generation:'A',session:initialSession,defaults}
  status.handover={revision:'h1',base:plan.base,frames:{known:{body_4:frame,body_5:frame},shared:frame},
    aircraft:{body_4:{verified:true,source:'project'},
    body_5:{verified:true,source:'project'}}}
  if(dual)Object.assign(status,{leader_modes:['ground','airborne_position'],offboard_modes:['manual','auto'],
    airframes:structuredClone(plan.profile.aircraft)})
  if(board){
    status.unload_modes=['manual','auto']
    defaults.unload={enabled:false,duration_s:3,remaining_pct:20,auto_hold_ms:100}
    plan.profile.flight_unload={enabled:true,duration_s:2,remaining_pct:10}
  }
  const requests=[],posts=[]
  let poll
  t.mock.method(globalThis,'fetch',async(path,options)=>{
    requests.push([path,options.method,options.headers.Authorization])
    if(options.method==='POST'){
      posts.push([path,JSON.parse(options.body)])
      if(path==='/api/flight/handover'){
        const {name,verified}=JSON.parse(options.body)
        status.handover.aircraft[name]={verified,source:verified?'manual':'revoked'}
        status.handover.revision+='x'
        return {ok:true,json:async()=>structuredClone(status)}
      }
      if(path==='/api/flight/configure'){
        plan.profile.flight_hover=JSON.parse(options.body).hover
        plan.profile.flight_xyz=JSON.parse(options.body).xyz
        plan.profile.flight_unload=JSON.parse(options.body).unload
        plan.profile.flight_tuning=JSON.parse(options.body).tuning
        plan.plan.version++
        return {ok:true,json:async()=>structuredClone(plan)}
      }
      if(path==='/api/flight/vision-start'||path==='/api/flight/vision-stop'){
        const active=path.endsWith('-start')
        Object.assign(status.vision_preview,{active,id:active?'reader':'released',data:active?
          {connected:true,usable:false,reason:'WAITING_TARGET',target:null}:null})
        return {ok:true,json:async()=>structuredClone(status)}
      }
      if(path==='/api/flight/connect'){
        status.busy=true
        status.session={id:'connected',name:plan.plan.name,points:plan.profile.points,base:plan.base,
          leader_mode:JSON.parse(options.body).leader_mode,
          unload_mode:JSON.parse(options.body).unload_mode,
          offboard_mode:JSON.parse(options.body).offboard_mode,
          phase:'CONNECTING',active:-1,settings:defaults.hover,arrivals:[defaults.intermediate,defaults.final]}
        return {ok:true,json:async()=>structuredClone(status)}
      }
      if(path==='/api/flight/start'){
        status.session.released=true
        return {ok:true,json:async()=>structuredClone(status)}
      }
      if(path==='/api/flight/unload'){
        status.session.capture={pending:true,result:''}
        return {ok:true,json:async()=>structuredClone(status)}
      }
      throw new Error('Unexpected POST '+path)
    }
    if(path==='/api/workbench/plans'){
      const item={...plan.plan,leader:plan.profile.leader,follower:plan.profile.follower,
        speed_mps:.3,dwell_s:1.5,point_count:points.length,history:[]}
      return {ok:true,json:async()=>structuredClone({base:plan.base,plans:[item]})}
    }
    const data=path==='/api/flight-enabled'?{enabled,local_ui:localUI}:path==='/api/flight'?status:plan
    return {ok:true,json:async()=>structuredClone(data)}
  })
  t.mock.method(globalThis,'setInterval',callback=>{poll=callback})
  ui=await panel('Workbench',{})
  const button=name=>ui.find(n=>n.tag==='button'&&ui.text(n).trim()===name)
  const click=async name=>{
    const node=button(name)
    assert.ok(node,'missing '+name)
    assert.ok(!node.props.disabled,'disabled '+name)
    node.props.onClick({})
    await flush()
  }
  await flush()
  return {ui,click,button,requests,posts,status,plan,defaults,poll:()=>poll()}
}

test('unload editor accepts fractional times and retains a strictly positive remaining percentage',async t=>{
  const previous=Object.getOwnPropertyDescriptor(globalThis,'document')
  Object.defineProperty(globalThis,'document',{configurable:true,value:{activeElement:null}})
  t.after(()=>{if(previous)Object.defineProperty(globalThis,'document',previous);else delete globalThis.document})
  const arrival={xy_tolerance_m:.05,z_tolerance_m:.03,yaw_tolerance_deg:5,dwell_s:1,
    max_gap_ms:100,max_age_ms:100,max_relative_speed_mps:.05,max_relative_yaw_rate_deg_s:5}
  const draft=reactive({points:[{name:'对接',x:0,y:0,z:.3,yaw:0,arrival}],hover:{},
    unload:{enabled:false,duration_s:3,remaining_pct:20,auto_hold_ms:100}})
  const ui=await panel('FlightEditor',{draft,defaults:{final:arrival},canSave:true})
  ui.find(n=>n.tag==='button'&&ui.text(n).includes('抓取后卸力')).props.onClick()
  await nextTick()
  assert.match(ui.text(),/地面与空中共用/)
  assert.match(ui.text(),/起飞前单独授权/)
  const field=label=>ui.find(n=>n.props['aria-label']===label)
  const set=(label,value)=>field(label).props['onUpdate:modelValue'](value)
  ui.find(n=>n.props.type==='checkbox').props['onUpdate:modelValue'](true)
  assert.ok(draft.unload.enabled)
  set('最终剩余推力',0)
  await nextTick()
  assert.match(ui.text(),/剩余推力须大于/)
  set('最终剩余推力',27.5)
  set('卸力时间',.01)
  await nextTick()
  assert.match(ui.text(),/至少需要两个发送周期/)
  set('卸力时间',4.5)
  await nextTick()
  set('板卡连续确认时长',0)
  await nextTick()
  assert.match(ui.text(),/板卡连续确认时长须为正数/)
  assert.equal(field('板卡连续确认时长').props.max,undefined)
  set('板卡连续确认时长',125.5)
  await nextTick()
  assert.deepEqual(draft.unload,{enabled:true,duration_s:4.5,remaining_pct:27.5,auto_hold_ms:125.5})
  ui.close()
})

test('ground unload needs a fresh final review and a second click, then never offers a motor stop',async t=>{
  const s={id:'g1',name:'地面',base:{version:1},points:[{name:'末点',x:0,y:0,z:.3,yaw:0}],
    phase:'WAIT_VISUAL_TARGET',active:0,age_ms:0,stamp:2000,leader_mode:'ground',settings:{},arrivals:[],
    leader:{x:0,y:0,z:0,yaw:0,armed:false,airborne:false},follower:{x:0,y:0,z:.3,yaw:0,armed:true,airborne:true,mode:'OFFBOARD'},
    released:true,trim:{revision:1},unload:{enabled:true,duration_s:3,remaining_pct:20},thrust_sample:.4,
    unload_review:'r1',capture:{pending:false}}
  const {ui,button,click,poll,posts,status}=await workbench(t,true,s)
  await click('核对夹持状态')
  assert.equal(posts.length,0)
  s.age_ms=1300
  await poll()
  assert.ok(!button('确认已锁稳并开始卸力'))
  assert.ok(button('核对夹持状态').props.disabled)
  s.settings={trim_review_ms:100,unload_review_ms:2500}
  await poll()
  assert.ok(!button('核对夹持状态').props.disabled)
  s.settings={trim_review_ms:2500,unload_review_ms:100}
  await poll()
  assert.ok(button('核对夹持状态').props.disabled)
  Object.assign(s,{age_ms:0,unload_review:'r2',stamp:2300})
  await poll()
  await click('核对夹持状态')
  button('确认已锁稳并开始卸力').props.onClick({detail:2})
  assert.equal(posts.length,0)
  await click('确认已锁稳并开始卸力')
  assert.deepEqual(posts,[['/api/flight/unload',{id:'g1',index:0,phase:'WAIT_VISUAL_TARGET',stamp:2300,review:'r2',confirmed:true}]])
  assert.ok(button('核对夹持状态').props.disabled)
  assert.ok(button('中止任务 / 请求接管'))
  Object.assign(s,{phase:'UNLOAD_HOLD',unload_review:null,capture:{pending:false},completed:[{x:0,y:0,z:.3,yaw:0}],
    unload_status:{phase:'UNLOAD_HOLD',initial:.4,command:.08,target:.08,elapsed_s:3,displacement_m:.002}})
  await poll()
  assert.match(ui.text(),/最近发出 0.0800/)
  assert.match(ui.text(),/卸力完成，子机仍解锁.*子机遥控器手动 Kill.*确认上锁/)
  assert.equal(ui.find(n=>n.tag==='h2'&&ui.text(n).includes('手动 Kill')).props['aria-live'],'assertive')
  s.follower.airborne=false
  await poll()
  assert.match(ui.text(),/PX4 报告已落地，子机仍解锁/)
  assert.match(ui.text(),/网页中止不能代替手动 Kill/)
  s.age_ms=s.settings.trim_review_ms+1
  await poll()
  assert.match(ui.text(),/卸力后子机状态待核实/)
  assert.doesNotMatch(ui.text(),/子机仍解锁|仍在发送末端推力指令/)
  s.age_ms=0
  await poll()
  assert.match(ui.text(),/卸力前的航线，仅供回看/)
  assert.ok(!button('核对夹持状态')&&!button('左 10 mm'))
  assert.ok(!ui.find(n=>n.tag==='button'&&ui.text(n).includes('Kill')))
  s.leader_mode='airborne_position'
  await poll()
  assert.ok(!ui.find(n=>n.props['aria-label']==='地面母机抓取卸力'))
  status.busy=false
  Object.assign(s,{phase:'ENDED',reason:'UNLOAD_DISARMED'})
  await poll()
  assert.match(ui.text(),/收到子机已上锁反馈/)
  assert.doesNotMatch(ui.text(),/未确认子机上锁|子机仍解锁/)
  assert.equal(posts.length,1)
})

test('new mother uses a separate explicit handover review, with no automatic connection',async t=>{
  const {ui,click,button,posts,plan,status,poll}=await workbench(t)
  plan.profile.leader='body_8'
  plan.profile.aircraft.body_8={...plan.profile.aircraft.body_5,sys_id:8,ip:'192.168.32.207',
    local_port:14553,remote_port:14550,comp_id:1}
  status.handover.aircraft.body_8={verified:false,source:'pending'}
  status.generation='refresh'
  await poll()
  assert.doesNotMatch(ui.text(),/请选择原编号/)
  assert.match(ui.text(),/body_8 待核对/)
  assert.equal(button('一键连接地面遥测').props.disabled,true)
  await click('登记验证 · body_8')
  assert.match(ui.text(),/我已在 body_8 实体机上验证/)
  await click('取消')
  assert.deepEqual(posts,[])
  await click('登记验证 · body_8')
  await click('确认已完成接管验证 · body_8')
  assert.equal(button('一键连接地面遥测').props.disabled,false)
  assert.match(ui.text(),/人工登记/)
  assert.deepEqual(posts,[['/api/flight/handover',{base:plan.base,generation:'refresh',
    revision:'h1',name:'body_8',verified:true,confirmed:true}]])
  await click('飞机配置')
  await click('撤销验证 · body_8')
  await click('确认撤销 · body_8')
  assert.equal(posts[1][1].verified,false)
  await click('返回任务')
  assert.equal(button('一键连接地面遥测').props.disabled,true)
  assert.equal(posts.length,2)
})

test('aircraft cards and dialogs keep the EKF mount tool without frame or simulation inputs',async t=>{
  const {ui,click,posts}=await workbench(t)
  await click('飞机配置')
  function checkFields(container){
    assert.ok(container)
    assert.doesNotMatch(ui.text(container),/母机相机|子机 Tag|相机编号|板卡 IPv4|光心相对|Tag 中心下移|Tag 安装角|已核对本机|目标 Tag ID/)
    assert.equal(ui.find(n=>n.props['data-equipment']||n.props['aria-label']==='目标 Tag ID'),undefined)
    assert.match(ui.text(container),/动捕安装位置标定.*EKF2_EV_POS/)
    assert.match(ui.text(container),/listener vehicle_visual_odometry/)
    assert.doesNotMatch(ui.text(container),/机体尺寸|定位来源|机体参考点|轴距|旋翼数/)
    assert.equal(ui.find(n=>/^(model|rotors|wheelbase_mm|dimensions_[0-2]|reference_point|localization)$/.test(n.props.name)),undefined)
    assert.doesNotMatch(ui.text(container),/相机基准方向|视觉 Yaw 基准|机械臂档案|机械臂参考点|动捕坐标偏置|动捕坐标已标定|模拟悬停输入|世界坐标预览/)
    assert.equal(ui.find(n=>/^(arm_notes|hover_[0-3]|offset_[XYZ]|local_x_yaw_deg)$/.test(n.props.name)),undefined)
  }
  assert.doesNotMatch(ui.text(),/已核对坐标系/)
  for(const role of ['leader','follower'])checkFields(ui.find(n=>n.props['data-role']===role))
  assert.doesNotMatch(ui.text(),/视觉 Yaw 基准|不符合实机视觉基准/)
  for(const action of ['新建飞机','编辑']){
    await click(action)
    const dialog=ui.find(n=>n.tag==='dialog'&&n.open)
    checkFields(dialog)
    dialog.props.onCancel({preventDefault(){}})
    await flush()
  }
  assert.deepEqual(posts,[])
})

test('a new live aircraft needs explicit frame review in the draft, separate from handover',async t=>{
  const {ui,click,button,posts,plan}=await workbench(t)
  await click('飞机配置')
  await click('新建飞机')
  const form=ui.find(n=>n.tag==='form'&&n.parent?.open)
  function inForm(n){return n===form||!!n.parent&&inForm(n.parent)}
  for(const [name,value] of [['aircraft_id','body_8'],['ip','192.0.2.8']]){
    ui.find(n=>n.props.name===name&&inForm(n)).props['onUpdate:modelValue'](value)
  }
  await nextTick()
  form.props.onSubmit({preventDefault(){}})
  await flush()
  const review='已核对坐标系 · body_8'
  assert.ok(button(review))
  assert.equal(button('已核对坐标系 · body_4'),undefined)
  await click(review)
  assert.equal(button(review),undefined)
  assert.match(ui.text(),/未保存/)
  assert.equal(plan.profile.aircraft.body_8,undefined)
  assert.deepEqual(posts,[])
})

test('live pair selectors swap both roles locally without issuing a device command',async t=>{
  const {ui,click,posts}=await workbench(t)
  await click('飞机配置')
  const select=role=>ui.find(n=>n.props['aria-label']==='本次'+role)
  assert.equal(select('母机').value,'body_5')
  select('母机').props.onChange({target:{value:'body_4'}})
  await flush()
  assert.equal(select('子机').value,'body_5')
  await click('交换母机与子机')
  assert.equal(select('子机').value,'body_4')
  assert.equal(posts.length,0)
})

test('flight workbench is the only page and does not connect devices on mount',async t=>{
  const {ui,click,button,requests}=await workbench(t)
  const scene=()=>ui.find(n=>n.props.role==='img')?.props['aria-label']
  assert.doesNotMatch(ui.text(),/经典诊断|离线演练|开始演练|演练参数|模拟起飞/)
  assert.equal(ui.find(n=>n.props.href?.includes('classic=')),undefined)
  assert.equal(ui.find(n=>n.props.type==='password'),undefined)
  assert.deepEqual(requests.map(r=>r[0]),['/api/flight-enabled','/api/flight','/api/workbench'])
  assert.match(scene(),/预览/)
  assert.match(ui.text(),/视觉微调数据源/)
  assert.equal(button('实机飞行'),undefined)
  assert.equal(button('一键连接地面遥测').props.disabled,false)
  await click('飞机配置')
  assert.ok(button('新建飞机'))
  await click('返回任务')
  await click('微调与判稳')
  assert.ok(ui.find(n=>n.tag==='dialog'&&n.open))
  assert.equal(button('离线演练'),undefined)
  assert.match(ui.text(),/最大相对角速度/)
  await click('返回草稿')
  assert.ok(!button('一键连接地面遥测'))
  await click('添加航点')
  assert.ok(ui.find(n=>n.props['aria-label']==='航点 3 名称'))
  await click('放弃草稿')
  assert.ok(!ui.find(n=>n.props['aria-label']==='航点 3 名称'))
  assert.doesNotMatch(ui.text(),/离线演练|模拟起飞/)
  assert.match(scene(),/预览/)
  for(const [,method,auth] of requests){
    assert.equal(method,'GET')
    assert.equal(auth,undefined)
  }
})

const originalTuning={position_age_ms:1000,yaw_age_ms:1000,vision_rx_ms:200,vision_age_ms:200,vision_gap_ms:200,
    sse_timeout_s:1,sse_reconnect_s:.5,tracking_limit_m:.2,takeover_timeout_s:10,integration_gap_ms:200,
    gain_per_s:.3,filter_tau_s:.25,deadband_deg:.5,max_yaw_rate_deg_s:2,max_offset_deg:15,yaw_no_progress_s:1,
    xyz_gain_per_s:1.2,xyz_filter_tau_s:.15,xyz_deadband_mm:1,xyz_max_rate_mm_s:30,xyz_tolerance_mm:3,xyz_dwell_s:.5}
const navigationDefaults={
  final_yaw_max_age_ms:100,final_yaw_max_gap_ms:100,
  heartbeat_timeout_ms:3000,landed_timeout_ms:3000,estimator_timeout_ms:3000,reset_timeout_ms:3000,
  reset_pair_gap_ms:1000,reset_position_m:.1,reset_yaw_deg:5,prepare_timeout_s:20,hover_timeout_s:60,
  ground_review_ms:1000,trim_review_ms:1000,unload_review_ms:1000,setpoint_hz:20,send_gap_ms:200,
  prestream_duration_s:1.5,prestream_count:30,prestream_timeout_s:5,auto_confirm_s:3,speed:.3,yaw_rate:20,
  entry_xy_m:.05,entry_z_m:.03,entry_yaw_deg:5,thrust_age_ms:200,thrust_attitude_age_ms:200,
  thrust_skew_ms:200,unload_request_ms:200,unload_displacement_m:.2,unload_takeover_s:10}

test('final yaw timing is plan-wide, validated on the last point and saved independently',async t=>{
  const {ui,click,button,posts,plan,defaults}=await workbench(t)
  defaults.tuning={...originalTuning,...navigationDefaults}
  const prior={...defaults.tuning,yaw_age_ms:2000}
  delete prior.final_yaw_max_age_ms
  delete prior.final_yaw_max_gap_ms
  plan.profile.flight_tuning=prior
  await click('重新读取方案')
  await click('实机参数')
  const field=label=>ui.find(n=>n.tag==='input'&&n.props['aria-label']===label)
  const age='末点最大航向帧龄',gap='末点最大航向采样间隔',save='保存整条实机方案'
  const set=async(label,value)=>{
    const el=field(label)
    assert.ok(el?.props['aria-describedby'],label)
    el.props['onUpdate:modelValue'](value)
    await nextTick()
  }
  await click('P1对齐')
  assert.equal(field(age),undefined)
  await click('P2对接')
  assert.match(ui.text(),/全程航向超时 2000 ms/)
  assert.match(ui.text(),/末点航向判稳 · 最大帧龄 100 ms · 最大采样间隔 100 ms/)
  await set(age,.5)
  assert.ok(button(save).props.disabled)
  await set(age,1200.5)
  await set(gap,3500)
  assert.equal(field(age).props.max,undefined)
  assert.equal(field(gap).props.max,undefined)
  assert.ok(!button(save).props.disabled)
  assert.equal(posts.length,0)
  assert.ok(!('final_yaw_max_gap_ms' in prior))
  await click(save)
  assert.equal(posts.length,1)
  assert.equal(posts[0][0],'/api/flight/configure')
  assert.deepEqual(posts[0][1].tuning,{...prior,final_yaw_max_age_ms:1200.5,final_yaw_max_gap_ms:3500})
  assert.deepEqual(posts[0][1].points.map(p=>p.arrival),[defaults.intermediate,defaults.final])
  assert.match(ui.text(),/末点航向判稳 · 最大帧龄 1200.5 ms · 最大采样间隔 3500 ms/)
  await click('编辑航线')
  await click('添加航点')
  await click('实机参数')
  await click('P2对接')
  assert.equal(field(gap),undefined)
  await click('P3航点 3')
  assert.ok(field(gap))
  ui.find(n=>n.props['aria-label']==='恢复末点航向反馈默认值').props.onClick()
  await nextTick()
  assert.match(ui.text(),/末点航向判稳 · 最大帧龄 100 ms · 最大采样间隔 100 ms/)
  assert.equal(plan.profile.flight_tuning.final_yaw_max_gap_ms,3500)
})

test('both entry yaw ages upgrade independently, save without a cap and reset together',async t=>{
  const {ui,click,button,posts,plan,defaults}=await workbench(t)
  defaults.tuning={...originalTuning,...navigationDefaults,yaw_age_ms:2000}
  const {hover_yaw_max_age_ms,handover_yaw_max_age_ms,...legacy}=defaults.hover
  plan.profile.flight_hover={...legacy,hover_max_age_ms:80,handover_max_age_ms:245}
  await click('重新读取方案')
  await click('实机参数')
  await click('悬停与接管')
  const field=label=>ui.find(n=>n.tag==='input'&&n.props['aria-label']===label)
  const first='判稳航向帧龄',second='等待及切换航向帧龄',save='保存整条实机方案'
  assert.match(ui.text(),/全程航向门限（2000 ms）始终有效/)
  assert.match(ui.text(),/航向帧龄（判稳 \/ 切换）100 \/ 300 ms/)
  for(const [label,value] of [[first,12000.5],[second,25000]]){
    assert.equal(field(label).props.max,undefined)
    assert.ok(field(label).props['aria-describedby'])
    field(label).props['onUpdate:modelValue'](.9)
    await nextTick()
    assert.ok(button(save).props.disabled)
    field(label).props['onUpdate:modelValue'](value)
    await nextTick()
    assert.ok(!button(save).props.disabled)
  }
  assert.equal(posts.length,0)
  assert.ok(!('hover_yaw_max_age_ms' in plan.profile.flight_hover))
  const expected={...plan.profile.flight_hover,hover_yaw_max_age_ms:12000.5,handover_yaw_max_age_ms:25000}
  await click(save)
  assert.equal(posts.length,1)
  assert.deepEqual(posts[0][1].hover,expected)
  assert.match(ui.text(),/航向帧龄（判稳 \/ 切换）12000.5 \/ 25000 ms/)
  assert.match(ui.text(),/判稳航向帧龄\s+100 → 12000.5 ms/)
  assert.match(ui.text(),/等待及切换航向帧龄\s+300 → 25000 ms/)
  await click('实机参数')
  await click('悬停与接管')
  await click('恢复悬停与接管默认值')
  assert.match(ui.text(),/航向帧龄（判稳 \/ 切换）100 \/ 300 ms/)
  assert.deepEqual(plan.profile.flight_hover,expected)
})

test('large live settings can be reviewed and saved without clipping or losing linked checks',async t=>{
  const {ui,click,button,posts,defaults}=await workbench(t)
  defaults.tuning={...originalTuning,...navigationDefaults}
  await click('重新读取方案')
  await click('实机参数')
  const save='保存整条实机方案'
  const set=async(label,value)=>{
    const field=ui.find(n=>n.tag==='input'&&n.props['aria-label']===label)
    assert.ok(field,label)
    assert.equal(field.props.max,undefined,label)
    field.props['onUpdate:modelValue'](value)
    await nextTick()
  }
  await click('悬停与接管')
  await set('判稳位置帧龄',2000)
  assert.ok(button(save).props.disabled)
  await set('最大采样间隔',3500)
  await set('等待及切换位置帧龄',2400)
  await click('P2对接')
  await set('最大采样间隔',1950)
  await set('最大位置帧龄',1650)
  await set('航向容差',210)
  await click('轨迹与发送')
  await set('控制指令发送频率',125)
  await set('最大发送间隔',650)
  await set('轨迹航向速率上限',220)
  await set('首次保持航向容差',190)
  assert.match(ui.text(),/飞控可能在本机超时前退出 Offboard/)
  await click('视觉闭环参数')
  await set('Yaw 增益',1.2)
  await set('Yaw 修正速率上限',6)
  await set('Yaw 累计补偿上限',225)
  await set('Yaw 限幅无改善时间',45)
  await set('Yaw 死区',180)
  assert.match(ui.text(),/死区覆盖所有航向误差/)
  await set('积分间隔上限',350)
  await set('末点跟踪偏差门限',.35)
  await set('接管保持时间',50)
  await set('XYZ 合速度上限',65)
  await click('末点视觉与极性')
  await set('视觉 Yaw 目标读数',270)
  assert.ok(!button(save).props.disabled)
  await click(save)
  assert.equal(posts.length,1)
  const {hover,points,tuning,xyz}=posts[0][1]
  assert.equal(hover.hover_max_age_ms,2000)
  assert.equal(hover.handover_max_age_ms,2400)
  assert.equal(points.at(-1).arrival.max_gap_ms,1950)
  assert.equal(points.at(-1).arrival.max_age_ms,1650)
  assert.equal(points.at(-1).arrival.yaw_tolerance_deg,210)
  assert.equal(xyz.yaw_target_deg,270)
  assert.deepEqual(tuning,{...defaults.tuning,setpoint_hz:125,send_gap_ms:650,yaw_rate:220,entry_yaw_deg:190,
    gain_per_s:1.2,max_yaw_rate_deg_s:6,max_offset_deg:225,yaw_no_progress_s:45,deadband_deg:180,
    integration_gap_ms:350,tracking_limit_m:.35,takeover_timeout_s:50,xyz_max_rate_mm_s:65})
})

test('live navigation upgrades old limits, links clocks, saves a plan only and displays changes',async t=>{
  const {ui,click,button,posts,plan,defaults}=await workbench(t)
  defaults.tuning={...originalTuning,...navigationDefaults}
  defaults.unload={enabled:false,duration_s:3,remaining_pct:20}
  plan.profile.flight_tuning={...originalTuning,vision_gap_ms:4000,position_age_ms:2000}
  const legacy=structuredClone(plan.profile.flight_tuning)
  await click('重新读取方案')
  await click('导航与保护')
  const field=label=>ui.find(n=>n.tag==='input'&&n.props['aria-label']===label)
  const set=async(label,value)=>{
    const el=field(label)
    assert.ok(el?.props['aria-describedby'],label)
    el.props['onUpdate:modelValue'](value)
    await nextTick()
  }
  const save='保存整条实机方案'
  assert.match(ui.text(),/PX4 遥测请求频率保持不变/)
  await set('控制指令发送频率',2)
  assert.ok(button(save).props.disabled)
  await set('控制指令发送频率',5)
  assert.match(ui.text(),/最大发送间隔须大于/)
  await set('最大发送间隔',270)
  assert.match(ui.text(),/预发送超时须大于/)
  await click('启动与预发送')
  await set('预发送最低次数',13.5)
  assert.ok(button(save).props.disabled)
  await set('预发送最低次数',15)
  await click('轨迹与发送')
  await set('控制指令发送频率',4)
  assert.match(ui.text(),/控制周期不能超过视觉积分间隔上限/)
  await set('控制指令发送频率',5)
  await click('启动与预发送')
  await set('起飞及悬停总窗口',1.5)
  assert.match(ui.text(),/稳定时间须/)
  await set('起飞及悬停总窗口',75)
  await set('自动切换确认超时',4)
  await click('飞控与重置')
  await set('心跳超时',4500)
  await set('重置位置跳变',.16)
  await set('重置航向跳变',181)
  assert.ok(!button(save).props.disabled)
  assert.match(ui.text(),/最短航向差不会超过 180°/)
  await set('重置航向跳变',3)
  await click('抓取后卸力')
  ui.find(n=>n.props.type==='checkbox').props['onUpdate:modelValue'](true)
  const duration=v=>field('卸力时间').props['onUpdate:modelValue'](v)
  duration(.35)
  await nextTick()
  assert.ok(button(save).props.disabled)
  duration(.4)
  await set('夹持后位移门限',.15)
  await set('卸力异常接管时间',12)
  assert.deepEqual(plan.profile.flight_tuning,legacy)
  await click(save)
  assert.deepEqual(posts.map(p=>p[0]),['/api/flight/configure'])
  assert.deepEqual(posts[0][1].tuning,{...navigationDefaults,...legacy,setpoint_hz:5,send_gap_ms:270,
    prestream_count:15,hover_timeout_s:75,auto_confirm_s:4,heartbeat_timeout_ms:4500,reset_position_m:.16,
    reset_yaw_deg:3,unload_displacement_m:.15,unload_takeover_s:12})
  assert.match(ui.text(),/心跳超时\s+3000 → 4500 ms/)
  assert.match(ui.text(),/重置位置跳变\s+0.1 → 0.16 m/)
  await click('导航与保护')
  ui.find(n=>n.props['aria-label']==='恢复子机控制指令默认值').props.onClick()
  await nextTick()
  assert.match(ui.text(),/当前 20 Hz/)
  assert.equal(plan.profile.flight_tuning.setpoint_hz,5)
})

test('real editor separates the three vision clocks, shared aircraft ages and feedback limits',async t=>{
  const {ui,click,button,posts,status}=await workbench(t)
  const original=originalTuning
  status.defaults.tuning=original
  status.defaults.unload={enabled:false,duration_s:3,remaining_pct:20}
  await click('重新读取方案')
  await click('反馈与延迟')
  const input=label=>ui.find(n=>n.tag==='input'&&n.props['aria-label']===label)
  const set=(label,value)=>input(label).props['onUpdate:modelValue'](value)
  const save='保存整条实机方案'
  for(const label of ['位置反馈门限','航向反馈门限','本机等待','等待加积压','相邻帧间隔']){
    assert.equal(input(label).props.max,undefined)
    assert.ok(input(label).props['aria-describedby'])
  }
  assert.match(ui.text(),/STALE_BACKLOG/)
  set('位置反馈门限',0)
  await nextTick()
  assert.ok(button(save).props.disabled)
  set('位置反馈门限',5500.25)
  set('航向反馈门限',9800)
  set('本机等待',180)
  set('等待加积压',360)
  set('相邻帧间隔',220)
  await nextTick()
  assert.match(ui.text(),/已放宽飞控反馈门限/)
  await click('视觉闭环参数')
  set('XYZ 合速度上限',31)
  await nextTick()
  assert.ok(!button(save).props.disabled)
  set('XYZ 合速度上限',20)
  set('Yaw 滤波时间常数',.32)
  set('XYZ 达标容差',4)
  set('接管保持时间',8)
  await click('末点视觉与极性')
  assert.match(ui.text(),/合速度上限 20 mm\/s，合成误差 ≤ 4 mm/)
  await click(save)
  assert.deepEqual(posts.map(p=>p[0]),['/api/flight/configure'])
  assert.deepEqual(posts[0][1].tuning,{...original,position_age_ms:5500.25,yaw_age_ms:9800,
    vision_rx_ms:180,vision_age_ms:360,vision_gap_ms:220,xyz_max_rate_mm_s:20,filter_tau_s:.32,
    xyz_tolerance_mm:4,takeover_timeout_s:8})
  await click('反馈与延迟')
  assert.match(ui.text(),/等待加积压 360 ms/)
  ui.find(n=>n.props['aria-label']==='恢复视觉帧时效默认值').props.onClick()
  await nextTick()
  assert.match(ui.text(),/等待加积压 200 ms/)
  assert.match(ui.text(),/位置 5500.25 ms/)
})

test('the real visual editor saves targets without a marker selector or plan ID field',async t=>{
  const {ui,click,posts,plan,defaults}=await workbench(t)
  assert.doesNotMatch(ui.text(),/目标 Tag (0|—)/)
  await click('微调与判稳')
  await click('末点视觉与极性')
  assert.equal(ui.find(n=>n.props['aria-label']==='目标 Tag ID'),undefined)
  assert.doesNotMatch(ui.text(),/每个方案只跟踪一个 Tag|目标 Tag ID/)
  assert.ok(ui.find(n=>n.props['aria-label']==='安装角 Pitch'))
  ui.find(n=>n.props['aria-label']==='相机目标 X 右').props.onInput({target:{valueAsNumber:17}})
  await nextTick()
  await click('保存整条实机方案')
  assert.deepEqual(posts.map(p=>p[0]),['/api/flight/configure'])
  assert.deepEqual(plan.profile.flight_xyz,{...defaults.xyz,target_mm:[17,null,null]})
  assert.doesNotMatch(JSON.stringify([plan.profile,posts]),/"tag_id"/)
})

test('live timing and independent XYZ limits validate and save without enabling XYZ or connecting',async t=>{
  const {ui,click,button,posts}=await workbench(t)
  await click('微调与判稳')
  await click('末点视觉与极性')
  const set=(label,v)=>ui.find(n=>n.props['aria-label']===label).props['onUpdate:modelValue'](v)
  const save='保存整条实机方案'
  assert.match(ui.text(),/等待 Tag 不限时 · 视觉闭环 不限时/)
  const disabled=label=>ui.find(n=>n.props['aria-label']===label).props.disabled
  assert.ok(disabled('等待有效 Tag 秒数'))
  assert.ok(disabled('视觉闭环持续秒数'))
  set('自定义首次等待时限',true)
  await nextTick()
  assert.equal(disabled('等待有效 Tag 秒数'),false)
  assert.match(ui.text(),/等待 Tag 60 s · 视觉闭环 不限时/)
  set('自定义闭环时限',true)
  await nextTick()
  assert.equal(disabled('视觉闭环持续秒数'),false)
  set('等待有效 Tag 秒数',0)
  await nextTick()
  assert.ok(button(save).props.disabled)
  set('自定义首次等待时限',false)
  await nextTick()
  assert.ok(!button(save).props.disabled)
  assert.match(ui.text(),/等待 Tag 不限时 · 视觉闭环 15 s/)
  set('自定义首次等待时限',true)
  await nextTick()
  assert.match(ui.text(),/等待 Tag 60 s · 视觉闭环 15 s/)
  set('等待有效 Tag 秒数',80.5)
  for(const bad of ['',0,-1,1e-15,Infinity,1e308]){
    set('视觉闭环持续秒数',bad)
    await nextTick()
    assert.ok(button(save).props.disabled)
    assert.match(ui.text(),/视觉闭环持续时间须/)
  }
  set('视觉闭环持续秒数',3600.25)
  await nextTick()
  assert.ok(!button(save).props.disabled)
  set('最大累计补偿 mm',0)
  await nextTick()
  assert.ok(button(save).props.disabled)
  assert.match(ui.text(),/最大累计补偿须为有限正数/)
  set('最大累计补偿 mm',650.5)
  set('视觉误差门限 mm',-1)
  await nextTick()
  assert.ok(button(save).props.disabled)
  assert.match(ui.text(),/视觉误差门限须为有限正数/)
  set('视觉误差门限 mm',415.2)
  await nextTick()
  await click(save)
  assert.deepEqual(posts.map(p=>p[0]),['/api/flight/configure'])
  const xyz=posts[0][1].xyz
  assert.deepEqual([xyz.limit_wait,xyz.limit_duration],[true,true])
  assert.deepEqual([xyz.wait_s,xyz.duration_s,xyz.enabled],[80.5,3600.25,false])
  assert.deepEqual([xyz.max_offset_mm,xyz.max_error_mm],[650.5,415.2])
  assert.match(ui.text(),/等待 Tag 80.5 s · 视觉闭环 3600\.25 s/)
})

test('direct flight link on an offline service never loads an authorized view',async t=>{
  const {ui,requests}=await workbench(t,false)
  assert.match(ui.text(),/未启用实机接口/)
  assert.equal(ui.find(n=>n.props.type==='password'),undefined)
  assert.deepEqual(requests,[['/api/flight-enabled','GET',undefined]])
})

test('relative height can be below Takeoff without a minimum rise or any yaw condition',async t=>{
  const {ui,click,button,status,defaults,poll,posts}=await workbench(t)
  const field=label=>ui.find(n=>n.tag==='input'&&n.props['aria-label']===label)
  await click('实机参数')
  await click('P1对齐')
  assert.doesNotMatch(ui.text(),/目标高度 = 母机实时高度/)
  await click('P2对接')
  assert.match(ui.text(),/目标高度 = 母机实时高度 \+ 指定 Z/)
  assert.equal(field('Z 上目标值').props.max,undefined)
  await click('返回草稿')
  const points=[{name:'对齐',x:'hold',y:'hold',z:'hold',yaw:161.445046},
    {name:'上升',x:'hold',y:'hold',z:1.3,yaw:'hold'},{name:'末点',x:.5,y:1,z:1,yaw:0}]
  const s={id:'test',name:'测试',base:{version:1},points,phase:'GROUND_REVIEW',active:-1,age_ms:0,
    can_start:true,review:'111',leader:{x:0,y:0,z:.21,yaw:0},follower:{x:2,y:0,z:.1,yaw:0},
    settings:{...defaults.hover,takeoff_height_m:1.5,takeoff_tolerance_m:.05},
    arrivals:[defaults.intermediate,defaults.intermediate,defaults.final]}
  Object.assign(status,{busy:true,session:s})
  for(const [first,second] of [[161.445046,'hold'],[166.52,166.52]]){
    points[0].yaw=first
    points[1].yaw=second
    await poll()
    assert.match(ui.text(),/P2 预计离地 1\.410 m/)
    assert.match(ui.text(),/高于目标时下降，低于目标时上升/)
    assert.doesNotMatch(ui.text(),/必须高于实测悬停点|最小上升量/)
    assert.equal(button('一键确认全部事项并启动任务').props.disabled,false)
  }
  points[1].z='hold'
  await poll()
  assert.doesNotMatch(ui.text(),/P2 预计离地/)
  assert.match(ui.text(),/P3 预计离地 1\.110 m/)
  assert.deepEqual(posts,[])
})

test('busy session excludes preview, retains abort and disables trim on stale telemetry and takeover',async t=>{
  const s={id:'test',name:'测试',base:{version:1},points:[{name:'对齐',x:'hold',y:'hold',z:'hold',yaw:0},
    {name:'对接',x:.5,y:1,z:1,yaw:0}],phase:'CONNECTING',active:-1,settings:{},arrivals:[],age_ms:0}
  const {ui,button,defaults,poll,requests}=await workbench(t,true,s)
  Object.assign(s,{settings:defaults.hover,arrivals:[defaults.intermediate,defaults.final]})
  assert.ok(button('结束地面连接'))
  assert.equal(button('离线演练'),undefined)
  assert.equal(button('飞机配置').props.disabled,true)
  assert.equal(ui.find(n=>n.props.role==='img'),undefined)
  Object.assign(s,{phase:'GROUND_REVIEW',leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0},can_start:true,
    settings:{...defaults.hover,takeoff_height_m:1.5,takeoff_tolerance_m:.05}})
  await poll()
  assert.match(ui.text(),/双机实测位姿/)
  assert.match(ui.text(),/P2 预计离地 0\.900 m/)
  assert.equal(button('一键确认全部事项并启动任务').props.disabled,true)
  Object.assign(s,{phase:'HOVER_CHECK',released:true,reason:'TAKEOFF_HEIGHT',lift_m:1.31,
    settings:{...defaults.hover,takeoff_height_m:1.5,takeoff_tolerance_m:.05}})
  Object.assign(s.follower,{mode:'AUTO_TAKEOFF',airborne:null,armed:true})
  await poll()
  assert.match(ui.text(),/等待进入 Takeoff 高度范围/)
  assert.match(ui.text(),/实测离地 1.310 m · 目标 1.5 ± 0.05 m/)
  assert.match(ui.text(),/AUTO_TAKEOFF · 已解锁 · 空地待确认/)
  Object.assign(s,{phase:'VISUAL_YAW',active:1,trim:{revision:1},released:true})
  s.follower.mode='OFFBOARD'
  await poll()
  assert.ok(button('中止任务 / 请求接管'))
  assert.ok(!button('左 10 mm').props.disabled)
  assert.match(ui.text(),/视觉闭环控制中/)
  Object.assign(s,{phase:'VISUAL_COMBINED',tag_xyz_mm:[1,-2,301],
    xyz:{...defaults.xyz,enabled:true,max_offset_mm:240,max_error_mm:125},
    xyz_status:{status:'ALIGNED',axes:[true,true,false],offset_mm:[2,-3,0],
      stable_s:.65,error_mm:[1,-1,5],error_norm_mm:Math.sqrt(2)}})
  await poll()
  assert.match(ui.text(),/位置达标/)
  assert.match(ui.text(),/相机 Tag XYZ/)
  assert.match(ui.text(),/合成补偿 3\.6 \/ 240 mm/)
  assert.match(ui.text(),/合成误差 1\.4 \/ 125 mm/)
  assert.equal(ui.find(n=>n.props['aria-label']==='最大累计补偿 mm'),undefined)
  assert.equal(button('左 10 mm'),undefined)
  delete s.xyz
  s.phase='VISUAL_YAW'
  s.age_ms=1100
  await poll()
  assert.match(ui.text(),/最后快照/)
  assert.equal(button('左 10 mm').props.disabled,true)
  Object.assign(s,{phase:'WAIT_VISUAL_RECOVERY',age_ms:0,reason:'VISION_INTERRUPTED',takeover_detail:'STALE_BACKLOG',
    remaining_s:null,target:{...s.follower,x:2.012},arrival:{reason:'STABLE',stable_s:1,speed:0,rate:0},
    vision:{vision_offset_deg:1.25},visual_axes:[true,true,false,true],
    xyz_status:{...s.xyz_status,status:'FROZEN',error_mm:null,error_norm_mm:null,stable_s:0},
    recovery:{cause:'STALE_BACKLOG',elapsed_s:11,issue:'STABILIZING',frames:4,minimum_frames:3,
      stable_s:.15,required_s:.5,goal:{...s.follower,x:2.012}}})
  await poll()
  assert.match(ui.text(),/相对跟随中 · 已等待 11.0 s · 不限时/)
  assert.match(ui.text(),/子机继续跟随补偿后的相对末点/)
  assert.match(ui.text(),/视觉补偿已冻结/)
  assert.match(ui.text(),/母机前 \/ 左 \/ 上 2\.0 \/ -3\.0 \/ 0\.0 mm/)
  assert.match(ui.text(),/Yaw 1\.25°/)
  assert.match(ui.text(),/实测与补偿后末点的偏差/)
  assert.doesNotMatch(ui.text(),/视觉补偿已清零|从零开始|定点等待|不跟随母机|子机保持原地/)
  assert.match(ui.text(),/合格新帧 4 帧/)
  assert.match(ui.text(),/等待加积压超限/)
  assert.match(ui.text(),/水平 12.0 /)
  assert.match(ui.text(),/重新判稳后自动恢复/)
  assert.ok(!button('左 10 mm'))
  assert.ok(!button('中止任务 / 请求接管').props.disabled)
  s.settings={...s.settings,final_yaw_max_age_ms:70,final_yaw_max_gap_ms:110}
  s.leader.yaw_ms=80
  s.follower.yaw_ms=20
  s.arrival={...s.arrival,reason:'YAW_SAMPLE_STALE',yaw_gap_ms:{leader:35,follower:50}}
  await poll()
  assert.match(ui.text(),/末点航向反馈过期，重新判稳/)
  assert.match(ui.text(),/航向帧龄（母 \/ 子）80.0 \/ 20.0 ms，限 70 ms/)
  assert.match(ui.text(),/相邻间隔（母 \/ 子）35.0 \/ 50.0 ms，限 110 ms/)
  delete s.recovery
  delete s.arrival
  Object.assign(s,{phase:'VISUAL_COMBINED',reason:'VISION_RESUMED',takeover_detail:''})
  await poll()
  assert.match(ui.text(),/视觉已恢复，沿用冻结的补偿/)
  assert.doesNotMatch(ui.text(),/相对跟随中|补偿从零开始/)
  Object.assign(s,{phase:'TAKEOVER_HOLD',age_ms:0,reason:'VISION_LOST_TAKEOVER',
    xyz:{...defaults.xyz,enabled:true,max_error_mm:125},takeover_detail:'XYZ_OUT_OF_RANGE'})
  await poll()
  assert.match(ui.text(),/视觉合成误差超过 125 mm/)
  assert.ok(!button('左 10 mm'))
  assert.ok(!button('中止任务 / 请求接管').props.disabled)
  assert.ok(requests.every(([path,method])=>path!=='/api/workbench'&&method==='GET'))
})

test('disconnected flight shows blank camera fields without simulated poses or the prior session',async t=>{
  const {ui,status,poll,requests,button}=await workbench(t)
  function checkIdle(){
    const card=ui.find(n=>n.props['aria-label']==='视觉微调数据源')
    assert.ok(card)
    const text=ui.text(card)
    assert.match(text,/NOT_CONNECTED/)
    assert.match(text,/母机相机 · 子机底部 Tag · OpenCV 相机坐标系/)
    for(const label of ['X 右 / mm','Y 下 / mm','Z 前 / mm','Yaw Error / °','Tag ID','总帧龄上限','本机等待','Yaw OK','板卡卸力信号']){
      assert.ok(text.includes(label),label)
    }
    assert.equal(text.match(/—/g)?.length,9)
    assert.doesNotMatch(ui.text(),/方案预览位姿|预览使用方案中的模拟悬停位姿|双机实测位姿/)
  }
  checkIdle()
  status.busy=true
  status.session={id:'mock',name:'测试',base:{version:1},points:[{name:'末点',x:1,y:1,z:1,yaw:0}],
    phase:'GROUND_REVIEW',active:-1,age_ms:0,settings:status.defaults.hover,arrivals:[status.defaults.final],
    leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0},sse:true,tag_xyz_mm:[12,34,567]}
  await poll()
  assert.match(ui.text(),/双机实测位姿/)
  assert.match(ui.text(),/相机 Tag XYZ.*567/)
  assert.doesNotMatch(ui.text(),/视觉微调数据源/)
  Object.assign(status.session,{tag_age_ms:70.790853,tag_backlog_ms:132.367949,tag_gap_ms:122.02,
    tag_reason:'STALE_BACKLOG',settings:{...status.defaults.hover,position_age_ms:4200,yaw_age_ms:5100,
      vision_rx_ms:180,vision_age_ms:200,vision_gap_ms:250,takeover_timeout_s:10}})
  await poll()
  assert.match(ui.text(),/本机等待 70.79 \/ 180 ms.*相对积压 132.37 ms.*等待加积压 203.16 \/ 200 ms.*相邻帧间隔 122.02 \/ 250 ms/s)
  assert.match(ui.text(),/两机反馈门限 · 位置 4200 ms · 航向 5100 ms/)
  assert.match(ui.text(),/反馈或视觉时限已放宽/)
  assert.equal(button('反馈与延迟'),undefined)
  status.busy=false
  status.session.phase='ENDED'
  await poll()
  checkIdle()
  assert.doesNotMatch(ui.text(),/相机 Tag XYZ/)
  assert.ok(requests.every(([path,method])=>method==='GET'&&['/api/flight-enabled','/api/flight','/api/workbench'].includes(path)))
})

test('stored mission history explains the hold and final mode without accessing a vehicle',async t=>{
  const {ui,status,poll,posts}=await workbench(t)
  status.generation='after-restart'
  status.flight_logs=[{folder:'test-1',name:'视觉对接',started_at:'2026-12-21T11:07:43+08:00',
    status:'CLOSED',elapsed_s:10,waypoint:4,last_phase:'TAKEOVER_HOLD',exit_mode:'POSCTL',
    takeover_reason:'VISION_LOST_TAKEOVER',takeover_message:'视觉闭环中目标数据失效。',takeover_detail:'STALE',
    exit_reason:'MODE_EXIT',exit_message:'子机已退出 Offboard。',csv:{written:199,dropped:0,error:false}},
    {folder:'test-2',name:'未结束',status:'OPEN',started_at:'2026-12-20T10:00:00+08:00',
     exit_message:'未记录结束事件，退出原因未知。'}]
  await poll()
  const text=ui.text()
  assert.match(text,/本机飞行日志 · 2 \/ 5 份/)
  for(const term of ['P4','视觉闭环中目标数据失效','STALE','MODE_EXIT','POSCTL','199','logs/flights/test-1/',
    '退出原因未知','summary.json','telemetry.csv'])assert.ok(text.includes(term),term)
  status.busy=true
  status.session={id:'mock',name:'测试',phase:'CONNECTING',points:[],base:{version:1},active:-1,age_ms:null}
  await poll()
  assert.doesNotMatch(ui.text(),/本机飞行日志|logs\/flights\/test-1/)
  assert.deepEqual(posts,[])
})

test('camera preview only uses explicit read-only actions and expires frozen readings',async t=>{
  const {ui,status,poll,click,button,posts}=await workbench(t,true,null,true,true)
  const card=()=>ui.text(ui.find(n=>n.props['aria-label']==='视觉微调数据源'))
  status.vision_preview={id:'idle',active:false,stopping:false,max_age_ms:200,idle_s:10,address:'192.0.2.2:5001',data:null}
  await poll()
  assert.match(card(),/NOT_CONNECTED/)
  assert.deepEqual(posts,[])
  await click('空中母机')
  await click('自动切换')
  await click('连接视觉板卡')
  assert.match(card(),/板卡在线 · 等待数据/)
  assert.equal(button('一键连接地面遥测').props.disabled,true)
  assert.ok(!button('一键确认全部事项并启动任务'))
  const source=status.vision_preview
  source.max_age_ms=650
  source.max_rx_ms=200
  source.max_gap_ms=250
  const target={frame_id:28,tag_id:0,tag_xyz_mm:[1,-2,367],yaw_error_deg:1.2,yaw_ok:false}
  source.data={target,connected:true,usable:true,timing_mode:'RECEIPT',rx_age_ms:4,backlog_ms:2}
  await poll()
  assert.match(card(),/数据有效.*367\.00.*1\.20.*Tag ID 0.*帧号 28/)
  // No subsequent HTTP response arrives.
  await new Promise(resolve=>setTimeout(resolve,230))
  assert.match(card(),/接收超时/)
  assert.doesNotMatch(card(),/367\.00/)
  source.data={connected:true,usable:false,reason:'INVALID_TARGET',target:null,child_power_off:true,rx_age_ms:1}
  await poll()
  assert.match(card(),/板卡在线 · 未识别到 Tag/)
  assert.match(card(),/板卡卸力信号 true/)
  await new Promise(resolve=>setTimeout(resolve,230))
  assert.doesNotMatch(card(),/板卡卸力信号 true/)
  source.data={connected:false,usable:false,reason:'DISCONNECTED',target:null}
  await poll()
  assert.match(card(),/断线 · 正在重连/)
  assert.equal(button('一键连接地面遥测').props.disabled,true)
  await click('断开视觉板卡')
  assert.match(card(),/NOT_CONNECTED/)
  assert.equal(button('一键连接地面遥测').props.disabled,false)
  assert.equal(button('空中母机').props['aria-pressed'],true)
  assert.equal(button('自动切换').props['aria-pressed'],true)
  assert.deepEqual(posts,[['/api/flight/vision-start',{id:'idle'}],['/api/flight/vision-stop',{id:'reader'}]])
})

test('preview in another tab blocks ground until the receiver actually exits and preserves edits',async t=>{
  const {ui,status,poll,click,button,posts}=await workbench(t)
  await click('编辑航线')
  await click('添加航点')
  status.vision_preview={id:'other',active:true,stopping:true,max_age_ms:200,idle_s:10,address:'192.0.2.2:5001',data:null}
  await poll()
  assert.ok(ui.find(n=>n.props['aria-label']==='航点 3 名称'))
  await click('放弃草稿')
  assert.equal(button('正在断开…').props.disabled,true)
  assert.equal(button('一键连接地面遥测').props.disabled,true)
  Object.assign(status.vision_preview,{id:'idle',active:false,stopping:false})
  await poll()
  assert.equal(button('一键连接地面遥测').props.disabled,false)
  assert.deepEqual(posts,[])
})

test('standalone vision data retains zero values, receipt timing and diagnostic warnings',async t=>{
  const vision=reactive({usable:true,reason:null,timing_mode:'RECEIPT',backlog_ms:0,rx_age_ms:4,
    target:{tag_xyz_mm:[0,-4.5,300],yaw_error_deg:0,tag_id:0,yaw_ok:false}})
  const ui=await panel('VisionSource',{vision})
  t.after(()=>ui.close())
  assert.match(ui.text(),/有效/)
  assert.match(ui.text(),/0\.00.*-4\.50.*300\.00/)
  assert.match(ui.text(),/Tag ID 0.*相对积压 0\.00 ms.*本机等待 4\.00 ms.*Yaw OK false/)
  Object.assign(vision,{usable:false,reason:'UNVERIFIED_CAPTURE_TIME',timing_mode:null,
    diagnostic_target:vision.target,target:null})
  await nextTick()
  assert.match(ui.text(),/300\.00.*采集时间未确认/)
})

test('one ground click connects only, even after telemetry becomes ready for a separate start',async t=>{
  const {ui,button,click,status,plan,poll,posts}=await workbench(t)
  assert.equal(ui.find(n=>n.props.type==='checkbox'),undefined)
  assert.match(ui.text(),/两机均在地面、未解锁、未进入 Offboard/)
  await poll()
  assert.deepEqual(posts,[])
  await click('一键连接地面遥测')
  assert.ok(button('结束地面连接'))
  assert.equal(button('一键连接地面遥测'),undefined)
  Object.assign(status.session,{phase:'GROUND_REVIEW',can_start:true,review:'111',age_ms:0,
    leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0}})
  await poll()
  assert.equal(button('一键确认全部事项并启动任务').props.disabled,false)
  assert.deepEqual(posts,[['/api/flight/connect',{base:plan.base,ground:true,generation:'A',pair:['body_5','body_4'],handover_revision:'h1'}]])
})

for(const air of [false,true])test('board unload defaults to manual and has its own grant, airborne='+air,async t=>{
  const {ui,button,click,status,poll,posts,plan}=await workbench(t,true,null,true,true,true)
  assert.equal(button('人工确认').props['aria-pressed'],true)
  if(air)await click('空中母机')
  await click('板卡自动卸力')
  assert.equal(button('板卡自动卸力').props['aria-pressed'],true)
  assert.match(ui.text(),/连续收到 true 满 100 ms/)
  assert.equal(posts.length,0)
  await click('一键连接地面遥测')
  assert.equal(posts[0][1].unload_mode,'auto')
  assert.equal(plan.profile.flight_unload.auto_hold_ms,undefined)
  const s=status.session
  Object.assign(s,{phase:'GROUND_REVIEW',can_start:true,review:'11',age_ms:0,
      leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0},
      unload:{...plan.profile.flight_unload,auto_hold_ms:100},unload_frame:air?'LEADER_FLU':'WORLD_FLU'})
  await poll()
  const start='一键确认全部事项并启动任务'
  const grant=name=>ui.find(n=>n.props['aria-label']==='单独授权本次'+name+'卸力')
  if(air)grant('空中').props['onUpdate:modelValue'](true)
  await nextTick()
  assert.ok(button(start).props.disabled)
  grant('板卡自动').props['onUpdate:modelValue'](true)
  await nextTick()
  assert.equal(button(start).props.disabled,false)
  s.id='new-session'
  await poll()
  assert.ok(button(start).props.disabled)
  grant('板卡自动').props['onUpdate:modelValue'](true)
  await nextTick()
  if(air){
    assert.ok(button(start).props.disabled)
    grant('空中').props['onUpdate:modelValue'](true)
    await nextTick()
  }
  await click(start)
  assert.equal(posts[1][1].confirmations.auto_unload,true)
  assert.equal(posts[1][1].confirmations.airborne_unload,air?true:undefined)
  Object.assign(s,{auto_unload_authorized:true,child_power_off:true,child_power_off_ms:60,
    phase:'WAIT_VISUAL_RECOVERY',auto_unload_state:'TIMING'})
  await poll()
  assert.match(ui.text(),/正在核对连续 true.*60 \/ 100 ms/)
  assert.deepEqual(posts.map(([path])=>path),['/api/flight/connect','/api/flight/start'])
})

test('airborne unload has a separate opt-in bound to the current session before launch',async t=>{
  const {ui,button,click,status,poll,posts}=await workbench(t,true,null,true,true)
  await click('空中母机')
  await click('自动切换')
  await click('一键连接地面遥测')
  const s=status.session
  Object.assign(s,{phase:'GROUND_REVIEW',can_start:true,review:'111',age_ms:0,
    leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0},
    unload:{enabled:true,duration_s:2,remaining_pct:10},unload_frame:'LEADER_FLU'})
  await poll()
  const start='一键确认全部事项并启动任务'
  const grant=()=>ui.find(n=>n.props['aria-label']==='单独授权本次空中卸力')
  assert.match(ui.text(),/空中夹持卸力 2 s/)
  assert.doesNotMatch(ui.text(),/预计离地/)
  assert.ok(button(start).props.disabled)
  await button(start).props.onClick({})
  assert.equal(posts.length,1)
  grant().props['onUpdate:modelValue'](true)
  await nextTick()
  assert.ok(!button(start).props.disabled)
  s.id='another'
  await poll()
  assert.ok(button(start).props.disabled)
  grant().props['onUpdate:modelValue'](true)
  await nextTick()
  await click(start)
  assert.deepEqual(posts[1],['/api/flight/start',{id:'another',review:'111',confirmations:{
    route:true,site:true,heading:true,recovery:true,rc:true,airborne_position:true,
    auto_offboard:true,unload:true,airborne_unload:true}}])
})

test('airborne grip confirmation requires granted Position leader and never permits a stale second click',async t=>{
  const s={id:'air',name:'空中',base:{version:1},points:[{name:'末点',x:0,y:0,z:.3,yaw:0}],
    phase:'VISUAL_COMBINED',active:0,age_ms:0,stamp:2000,leader_mode:'airborne_position',settings:{},arrivals:[],
    leader:{x:0,y:0,z:1,yaw:0,mode:'POSCTL',armed:true,airborne:true},
    follower:{x:0,y:0,z:1.3,yaw:0,armed:true,airborne:true,mode:'OFFBOARD'},
    released:true,trim:{revision:1},unload:{enabled:true,duration_s:2,remaining_pct:10},thrust_sample:.4,
    unload_frame:'LEADER_FLU',unload_review:'r1',capture:{pending:false}}
  const {ui,button,click,poll,posts,status}=await workbench(t,true,s,true,true)
  assert.ok(button('核对夹持状态').props.disabled)
  s.airborne_unload_authorized=true
  await poll()
  await click('核对夹持状态')
  s.leader.mode='AUTO'
  await poll()
  assert.ok(!button('确认已锁稳并开始卸力'))
  assert.ok(button('核对夹持状态').props.disabled)
  s.leader.mode='POSCTL'
  s.unload_review='r2'
  await poll()
  await click('核对夹持状态')
  assert.equal(posts.length,0)
  await click('确认已锁稳并开始卸力')
  assert.deepEqual(posts,[['/api/flight/unload',{id:'air',index:0,phase:'VISUAL_COMBINED',stamp:2000,review:'r2',confirmed:true}]])
  Object.assign(s,{phase:'UNLOAD_HOLD',unload_review:null,capture:{pending:false},completed:[],
    unload_status:{phase:'UNLOAD_HOLD',initial:.4,command:.04,target:.04,elapsed_s:2,displacement_m:.012}})
  await poll()
  assert.match(ui.text(),/相对母机位移 0.012 m/)
  assert.match(ui.text(),/卸力完成，子机仍解锁.*子机遥控器手动 Kill/)
  assert.equal(posts.length,1)
  assert.ok(!button('核对夹持状态'))
  s.phase='UNLOAD_TAKEOVER'
  await poll()
  assert.match(ui.text(),/卸力已中断/)
  assert.doesNotMatch(ui.text(),/卸力完成，子机仍解锁/)
  status.busy=false
  Object.assign(s,{phase:'ENDED',reason:'MODE_EXIT'})
  await poll()
  assert.match(ui.text(),/已停止发送，未确认子机上锁/)
  assert.equal(posts.length,1)
})

test('airborne mode locks at connect and requires its own preflight confirmation',async t=>{
  const {ui,button,click,status,plan,poll,posts}=await workbench(t,true,null,true,true)
  assert.equal(button('地面母机').props['aria-pressed'],true)
  assert.equal(button('手动切换').props['aria-pressed'],true)
  await click('空中母机')
  assert.equal(button('空中母机').props['aria-pressed'],true)
  await poll()
  assert.deepEqual(posts,[])
  await click('一键连接地面遥测')
  assert.deepEqual(posts,[['/api/flight/connect',{base:plan.base,ground:true,generation:'A',
    leader_mode:'airborne_position',offboard_mode:'manual',pair:['body_5','body_4'],handover_revision:'h1'}]])
  assert.equal(button('地面母机'),undefined)
  Object.assign(status.session,{phase:'GROUND_REVIEW',can_start:true,review:'111',age_ms:0,
    leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0}})
  await poll()
  assert.match(ui.text(),/两套遥控链路独立/)
  assert.match(ui.text(),/指定相对高度将叠加母机实时高度/)
  assert.equal(ui.find(n=>n.props.id==='preflight-checks').children.filter(n=>n.tag==='li').length,6)
  await click('一键确认全部事项并启动任务')
  assert.deepEqual(posts[1],['/api/flight/start',{id:'connected',review:'111',
    confirmations:{route:true,site:true,heading:true,recovery:true,rc:true,airborne_position:true}}])
})

for(const leader of ['ground','airborne_position']){
  test('automatic Offboard is explicit and session locked for '+leader,async t=>{
    const {ui,button,click,status,plan,poll,posts}=await workbench(t,true,null,true,true)
    assert.equal(button('手动切换').props['aria-pressed'],true)
    await click('自动切换')
    if(leader!=='ground')await click('空中母机')
    await poll()
    assert.equal(button('自动切换').props['aria-pressed'],true)
    assert.deepEqual(posts,[])
    await click('一键连接地面遥测')
    assert.deepEqual(posts,[['/api/flight/connect',{base:plan.base,ground:true,generation:'A',
      leader_mode:leader,offboard_mode:'auto',pair:['body_5','body_4'],handover_revision:'h1'}]])
    assert.equal(button('手动切换'),undefined)
    Object.assign(status.session,{phase:'GROUND_REVIEW',can_start:true,review:'222',age_ms:0,
      leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0}})
    await poll()
    assert.match(ui.text(),/授权本次任务.*自动请求子机进入 Offboard/)
    assert.doesNotMatch(ui.text(),/手动切换 Offboard/)
    await click('一键确认全部事项并启动任务')
    assert.deepEqual(posts[1],['/api/flight/start',{id:'connected',review:'222',
      confirmations:{route:true,site:true,heading:true,recovery:true,rc:true,auto_offboard:true,
        ...(leader==='ground'?{}:{airborne_position:true})}}])
    Object.assign(status.session,{phase:'WAIT_OFFBOARD',offboard_requested:true,remaining_s:2.8})
    await poll()
    assert.match(ui.text(),/等待飞控心跳确认/)
    assert.doesNotMatch(ui.text(),/手动切换窗口|遥控器手动切换/)
    assert.equal(posts.length,2)
  })
}

test('reopening an airborne session shows independent hover progress and prompts only the child',async t=>{
  const s={id:'air',name:'测试',base:{version:1},points:[{name:'对接',x:.5,y:1,z:1,yaw:0}],
    phase:'HOVER_CHECK',active:-1,leader_mode:'airborne_position',released:true,
    settings:{hover_dwell_s:1.5},arrivals:[],age_ms:0,remaining_s:45,
    leader:{x:0,y:0,z:.8,yaw:0,airborne:true},follower:{x:2,y:0,z:.2,yaw:0,airborne:false},
    hover_pair:{leader:{ready:true,stable_s:1.5},follower:{ready:false,reason:'NOT_AIRBORNE',stable_s:0}}}
  const {ui,button,poll,posts}=await workbench(t,true,s,true,true)
  assert.equal(button('地面母机'),undefined)
  assert.match(ui.text(),/母机已判稳，保持 Position 悬停/)
  assert.doesNotMatch(ui.text(),/母机保持地面未解锁/)
  s.phase='WAIT_OFFBOARD'
  s.follower.airborne=true
  s.hover_pair.follower={ready:true,stable_s:1.5}
  await poll()
  assert.match(ui.text(),/仅子机手动切换 Offboard/)
  s.phase='HOVER_RECHECK'
  s.hover_pair.leader={ready:false,stable_s:0,reason:'SPEED_HIGH'}
  await poll()
  assert.match(ui.text(),/悬停条件未满足/)
  assert.match(ui.text(),/子机 · 已判稳/)
  assert.doesNotMatch(ui.text(),/双机已判稳/)
  s.entry_yaw_limit_ms=100
  s.leader.yaw_ms=240
  s.follower.yaw_ms=20
  s.hover_pair.leader.reason='LEADER_HOVER_YAW_STALE'
  await poll()
  assert.match(ui.text(),/母机 · 航向反馈过期，重新判稳/)
  assert.match(ui.text(),/航向帧龄（母 \/ 子）240.0 \/ 20.0 ms，当前门限 100 ms/)
  assert.doesNotMatch(ui.text(),/仅子机手动切换 Offboard/)
  assert.deepEqual(posts,[])
})

test('preflight has five read-only items and one explicit start action for the reviewed session',async t=>{
  const {ui,button,click,status,plan,defaults,poll,posts}=await workbench(t)
  const session={id:'ground',name:'测试',base:plan.base,points:plan.profile.points,phase:'GROUND_REVIEW',
    active:-1,settings:{...defaults.hover,wait_s:75,duration_s:12},arrivals:[defaults.intermediate,defaults.final],age_ms:0,
    leader:{x:0,y:0,z:.1,yaw:0},follower:{x:2,y:0,z:.2,yaw:0},can_start:true,review:'111'}
  Object.assign(status,{busy:true,session})
  await poll()
  const label='一键确认全部事项并启动任务'
  assert.match(ui.text(),/等待 Tag 75 秒，激活后视觉闭环持续 12 秒/)
  assert.equal(ui.find(n=>n.props.type==='checkbox'),undefined)
  assert.equal(ui.find(n=>n.props.id==='preflight-checks').children.filter(n=>n.tag==='li').length,5)
  assert.equal(button(label).props.disabled,false)
  session.age_ms=1200
  await poll()
  assert.equal(button(label).props.disabled,true)
  Object.assign(session,{age_ms:0,review:'222'})
  await poll()
  assert.deepEqual(posts,[])
  await click(label)
  assert.deepEqual(posts,[['/api/flight/start',{id:'ground',review:'222',
    confirmations:{route:true,site:true,heading:true,recovery:true,rc:true}}]])
  assert.equal(button(label),undefined)
})

test('unsaved aircraft configuration blocks connection until explicitly discarded',async t=>{
  const {ui,click,button,requests}=await workbench(t)
  await click('飞机配置')
  const input=()=>ui.find(n=>n.props['aria-label']==='启用 body_4')
  input().props['onUpdate:modelValue'](false)
  await nextTick()
  await click('返回任务')
  assert.match(ui.text(),/未保存的更改/)
  assert.equal(button('编辑航线').props.disabled,true)
  assert.equal(button('一键连接地面遥测').props.disabled,true)
  await click('飞机配置')
  await click('放弃草稿并重新读取')
  await click('返回任务')
  assert.equal(button('一键连接地面遥测').props.disabled,false)
  assert.ok(requests.every(([,method])=>method==='GET'))
})

test('live aircraft configuration retains the named plan library without a device action',async t=>{
  const {ui,click,button,requests}=await workbench(t)
  await click('飞机配置')
  await click('方案管理')
  assert.ok(requests.some(([path])=>path==='/api/workbench/plans'))
  assert.ok(button('新建视觉对接方案'))
  assert.doesNotMatch(ui.text(),/离线演练|模拟相机方向|演练参数/)
  assert.ok(requests.every(([,method])=>method==='GET'))
})

test('token-only service requires an explicit service change, without a login page or flight requests',async t=>{
  const {ui,requests}=await workbench(t,true,null,false)
  assert.match(ui.text(),/当前后台未启用/)
  assert.equal(ui.find(n=>n.props.type==='password'),undefined)
  assert.deepEqual(requests,[['/api/flight-enabled','GET',undefined]])
})

test('mount panel distinguishes height above ground from PX4 down offset and clears stale outputs',async t=>{
  globalThis.document={activeElement:null}
  t.after(()=>{delete globalThis.document})
  const ui=await panel('MocapMount',{aircraftId:'body_4',sysId:4})
  t.after(()=>ui.close())
  const field=key=>ui.find(n=>n.props['aria-label']===key)
  const set=(key,v)=>field(key).props['onUpdate:modelValue'](v)
  set('动捕输入单位','mm')
  await nextTick()
  const positions=[[1040,1980,150],[1020,2040,148],[960,2020,152],[980,1960,150]]
  positions.forEach((xyz,i)=>xyz.forEach((v,j)=>set('动捕第'+(i+1)+'组 '+'xyz'[j],v)))
  await nextTick()
  assert.match(ui.text(),/0.04000 m/)
  assert.match(ui.text(),/0.02000 m/)
  assert.match(ui.text(),/原点离地 150.00 mm/)
  assert.match(ui.text(),/无法确定/)
  assert.equal(field('动捕输入单位').props.disabled,true)
  set('高度依据',90)
  await nextTick()
  assert.match(ui.text(),/-0.06000 m/)
  set('动捕第3组 yaw',0)
  await nextTick()
  assert.match(ui.text(),/重复航向/)
  assert.doesNotMatch(ui.text(),/0.04000 m/)
  ui.find(n=>n.tag==='button'&&ui.text(n)==='清空测量').props.onClick()
  await nextTick()
  assert.equal(field('动捕输入单位').props.disabled,false)
  assert.doesNotMatch(ui.text(),/0.04000 m/)
})

test('listener paste places each capture by measured yaw and locks units and frame',async t=>{
  globalThis.document={activeElement:null}
  t.after(()=>{delete globalThis.document})
  const ui=await panel('MocapMount',{aircraftId:'body_4',sysId:4})
  t.after(()=>ui.close())
  const field=key=>ui.find(n=>n.props['aria-label']===key)
  for(const i of [3,0,2,1]){
    const angle=i*Math.PI/2
    const text=['TOPIC: vehicle_visual_odometry','timestamp: '+(i+1),'pose_frame: 1',
      'position: ['+(1+.04*Math.cos(angle))+','+(2+.04*Math.sin(angle))+',-0.15]',
      'q: ['+Math.cos(angle/2)+',0,0,'+Math.sin(angle/2)+']','reset_counter: 0'].join('\n')
    field('动捕原始输出').props['onUpdate:modelValue'](text)
    await nextTick()
    ui.find(n=>n.tag==='button'&&ui.text(n)==='按航向填入粘贴数据').props.onClick()
    await nextTick()
  }
  assert.match(ui.text(),/0.04000 m/)
  assert.match(ui.text(),/原点离地 150.00 mm/)
  assert.match(ui.text(),/-0.15000 m/)
  assert.match(ui.text(),/无法确定/)
  assert.equal(field('动捕输入单位').props.disabled,true)
  assert.equal(field('动捕第2组 x').props.readonly,true)
})

test('mocap record persists per aircraft and SYS, copies signed numbers and leaves unknown Z blank',async t=>{
  const data=new Map(),clipboard=[],links=[]
  let file
  const stubs={
    document:{activeElement:null,createElement:()=>({click(){links.push(this.download)}})},
    localStorage:{getItem:k=>data.get(k)??null,setItem:(k,v)=>data.set(k,v)},
    navigator:{clipboard:{writeText:async v=>clipboard.push(v)}}
  }
  for(const [key,value] of Object.entries(stubs)){
    const previous=Object.getOwnPropertyDescriptor(globalThis,key)
    Object.defineProperty(globalThis,key,{configurable:true,value})
    t.after(()=>{if(previous)Object.defineProperty(globalThis,key,previous);else delete globalThis[key]})
  }
  t.mock.method(URL,'createObjectURL',blob=>{file=blob;return 'blob:offline'})
  const props={aircraftId:'body_4',sysId:4}
  let ui=await panel('MocapMount',props)
  t.after(()=>ui.close())
  const field=key=>ui.find(n=>n.props['aria-label']===key)
  const button=name=>ui.find(n=>n.tag==='button'&&ui.text(n)===name)
  const click=async name=>{await button(name).props.onClick();await nextTick()}
  const set=(key,v)=>field(key).props['onUpdate:modelValue'](v)
  assert.match(ui.text(),/listener vehicle_visual_odometry/)
  await click('复制命令')
  assert.deepEqual(clipboard,['listener vehicle_visual_odometry'])
  assert.ok(!button('保存标定结果'))
  const rows=[[1.04,1.02,.15],[.98,1.04,.15],[.96,.98,.15],[1.02,.96,.15]]
  rows.forEach((xyz,i)=>xyz.forEach((v,j)=>set('动捕第'+(i+1)+'组 '+'xyz'[j],v)))
  await nextTick()
  await click('保存标定结果')
  assert.equal(data.size,1)
  assert.equal(field('复制 EKF2_EV_POS_Z 数值'),undefined)
  await click('下载已保存结果 TXT')
  assert.match(links[0],/body_4_SYS4_EKF2_EV_POS_.*\.txt/)
  const partial=await file.text()
  assert.match(partial,/EKF2_EV_POS_Y = -0.020000/)
  assert.doesNotMatch(partial,/EKF2_EV_POS_Z =/)
  set('高度依据',.09)
  await nextTick()
  await click('保存标定结果')
  await click('清空测量')
  assert.match(ui.text(),/-0.060000/)
  ui.close()
  ui=await panel('MocapMount',props)
  assert.match(ui.text(),/已保存 · QGC/)
  field('复制 EKF2_EV_POS_Z 数值').props.onClick()
  await nextTick()
  assert.equal(clipboard.at(-1),'-0.060000')
  await click('下载已保存结果 TXT')
  assert.match(await file.text(),/EKF2_EV_POS_Z = -0.060000/)
  set('选择标定记录',1)
  await nextTick()
  assert.equal(field('复制 EKF2_EV_POS_Z 数值'),undefined)
  for(const identity of [{aircraftId:'body_4',sysId:5},{aircraftId:'body_5',sysId:4}]){
    ui.close()
    ui=await panel('MocapMount',identity)
    assert.doesNotMatch(ui.text(),/已保存 · QGC/)
  }
  ui.close()
  stubs.localStorage.setItem=()=>{throw Error('quota')}
  ui=await panel('MocapRecords',{...props,values:{X:0,Y:0,Z:null,rms:0,maximum:0,basis:'none'}})
  await click('保存标定结果')
  assert.match(ui.text(),/无法读写/)
  await click('下载当前结果 TXT')
  assert.match(await file.text(),/EKF2_EV_POS_X = 0.000000/)
})
