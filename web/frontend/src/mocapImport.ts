// Read only the pre-EKF PX4 topic. In particular, vehicle_odometry is never
// a substitute even though the two messages have exactly the same layout.
const topic='vehicle_visual_odometry'
export type EVSample={x:number,y:number,z:number,yaw:number,time:number,frame:number,reset:number}
export type Capture=EVSample & {index:number,count:number,spread:number,end:number}

function sample(time:number,frame:number,reset:number,pos:number[],q:number[]):EVSample{
  if(![1,2].includes(frame))throw Error('只接受 pose_frame 为 1 (NED) 或 2 (固定 FRD) 的位置。')
  if(pos.length!==3||q.length!==4||![time,reset,...pos,...q].every(Number.isFinite)||
    !Number.isSafeInteger(time)||time<=0||!Number.isInteger(reset)||reset<0||reset>255)
    throw Error('动捕时间、位置、复位计数或四元数缺失或无效。')
  const norm=Math.hypot(...q)
  if(Math.abs(norm-1)>.01)throw Error('动捕四元数未归一化。')
  const [w,i,j,k]=q.map(n=>n/norm)
  if(1-2*(i*i+j*j)<Math.cos(5*Math.PI/180))throw Error('机身倾斜超过 5°，请选取水平静置数据。')
  const yaw=Math.atan2(2*(w*k+i*j),1-2*(j*j+k*k))*180/Math.PI
  return {time,frame,reset,x:pos[0],y:pos[1],z:pos[2],yaw}
}

export function parseListener(text:string){
  const clean=text.replace(/\x1b\[[\d;]*[a-z]/gi,'').replace(/\r/g,'')
  const blocks=clean.split(/^[ \t]*TOPIC:\s*/m).slice(1)
  if(!blocks.length)throw Error('请粘贴带 TOPIC: vehicle_visual_odometry 标题的完整输出。')
  return blocks.map(block=>{
    if(!/^vehicle_visual_odometry(?:\s|$)/.test(block)||/^.*instance [1-9]/.test(block))
      throw Error('请仅粘贴 vehicle_visual_odometry 的实例 0。')
    const scalar=(key:string)=>Number(block.match(new RegExp('^[ \\t]*'+key+':[ \\t]*(\\d+)\\b','m'))?.[1])
    function vector(key:string){
      const matches=[...block.matchAll(new RegExp('^[ \\t]*'+key+':[ \\t]*\\[([^\\]]+)\\]','gm'))]
      if(matches.length!==1)throw Error('每帧须有唯一的 '+key+' 字段。')
      return matches[0][1].split(',').map(v=>v.trim()?Number(v):NaN)
    }
    return sample(scalar('timestamp'),scalar('pose_frame'),scalar('reset_counter'),vector('position'),vector('q'))
  })
}

const widths:Record<string,number>={int8_t:1,uint8_t:1,int16_t:2,uint16_t:2,int32_t:4,uint32_t:4,
  int64_t:8,uint64_t:8,float:4,double:8,bool:1,char:1}

// ULog field offsets are defined by the file, not the order in VehicleOdometry.msg.
function offsets(format:string){
  let offset=0
  const fields=new Map<string,{type:string,offset:number}>()
  for(const field of format.split(';').filter(Boolean)){
    const m=/^(\w+)(?:\[(\d+)\])? (\w+)$/.exec(field)
    if(!m||!Object.hasOwn(widths,m[1])||fields.has(m[3]))throw Error('不支持的动捕日志字段布局。')
    fields.set(m[3],{type:field.split(' ')[0],offset})
    offset+=widths[m[1]]*Number(m[2]??1)
  }
  function get(name:string,type:string){
    const f=fields.get(name)
    if(!f||f.type!==type)throw Error('动捕日志字段不匹配 '+name)
    return f.offset
  }
  return {time:get('timestamp','uint64_t'),frame:get('pose_frame','uint8_t'),pos:get('position','float[3]'),
    q:get('q','float[4]'),reset:get('reset_counter','uint8_t')}
}

export function readEVLog(buffer:ArrayBuffer,sysId:number){
  const view=new DataView(buffer)
  const decoder=new TextDecoder()
  const str=(start:number,n:number)=>decoder.decode(new Uint8Array(buffer,start,n))
  if(buffer.byteLength<16||str(0,7)!=='ULog\x01\x12\x35'||view.getUint8(7)>1)throw Error('不是支持的 PX4 ULog 文件。')
  let id:number|undefined,layout:ReturnType<typeof offsets>|undefined,loggedId:number|undefined
  const samples:(EVSample|null)[]=[]
  const bad=()=>Error('日志损坏、截断或格式不支持，请重新导出。')
  for(let i=16;i<buffer.byteLength;){
    if(i+3>buffer.byteLength)throw bad()
    const size=view.getUint16(i,true),type=String.fromCharCode(view.getUint8(i+2))
    const start=i+3
    i=start+size
    if(i>buffer.byteLength)throw bad()
    if(type==='F'&&str(start,size).startsWith(topic+':')){
      layout=offsets(str(start,size).slice(topic.length+1))
    }else if(type==='P'&&size>0){
      const n=view.getUint8(start)
      if(n+5===size&&str(start+1,n)==='int32_t MAV_SYS_ID'){
        loggedId=view.getInt32(start+1+n,true)
        if(loggedId!==sysId)throw Error('日志 SYS '+loggedId+' 与本机配置 SYS '+sysId+' 不匹配。')
      }
    }else if(type==='A'&&size>=3&&str(start+3,size-3)===topic){
      if(id!=null||view.getUint8(start)!==0)throw Error('动捕实例不唯一，无法确认数据来源。')
      id=view.getUint16(start+1,true)
    }else if(type==='O'){
      if(id!=null)samples.push(null)
    }else if(type==='D'&&size>=2&&id!=null&&view.getUint16(start,true)===id){
      const p=start+2
      if(!layout||p+Math.max(layout.pos+12,layout.q+16,layout.frame+1,layout.reset+1,layout.time+8)>i)throw bad()
      const vector=(offset:number,n:number)=>Array.from({length:n},(_,j)=>view.getFloat32(p+offset+j*4,true))
      try{
        samples.push(sample(Number(view.getBigUint64(p+layout.time,true)),view.getUint8(p+layout.frame),
          view.getUint8(p+layout.reset),vector(layout.pos,3),vector(layout.q,4)))
      }catch{samples.push(null)}
    }
  }
  if(id==null||!samples.length)throw Error('日志缺少 vehicle_visual_odometry，不能使用融合位置替代。')
  if(loggedId==null)throw Error('日志缺少 MAV_SYS_ID，无法核对飞机编号。')
  return samples
}

const wrap=(angle:number)=>((angle+540)%360)-180
export function averageEV(samples:EVSample[]):Capture{
  const first=samples[0]
  if(!first)throw Error('尚无动捕样本。')
  const index=(Math.round(first.yaw/90)+4)%4
  let x=0,y=0,z=0,yaw=0
  for(const [i,s] of samples.entries()){
    if(s.frame!==first.frame||s.reset!==first.reset||i&&s.time<=samples[i-1].time)
      throw Error('存在重复帧、时间回退、坐标系变化或复位。')
    if(Math.abs(wrap(s.yaw-index*90))>15||Math.abs(wrap(s.yaw-first.yaw))>2||
      Math.hypot(s.x-first.x,s.y-first.y,s.z-first.z)>.005)
      throw Error('请取同一航向静置片段，距目标航向不超过 15°，组内相对首帧不超过 2° 和 5 mm。')
    x+=s.x/samples.length
    y+=s.y/samples.length
    z+=s.z/samples.length
    yaw+=wrap(s.yaw-index*90)/samples.length
  }
  let spread=0
  for(const s of samples)spread=Math.max(spread,Math.hypot(s.x-x,s.y-y,s.z-z))
  return {...first,index,x,y,z,yaw:wrap(index*90+yaw),count:samples.length,spread,end:samples.at(-1)!.time}
}

// Show candidate windows for explicit selection. Never pick a whole flight
// or merge independent visits to the same yaw without the operator.
export function stationaryEV(samples:(EVSample|null)[]){
  const choices:Capture[]=[]
  let group:EVSample[]=[]
  function flush(){
    if(group.length>=3&&group.at(-1)!.time-group[0].time>=500000)choices.push(averageEV(group))
    group=[]
  }
  for(const s of samples){
    if(!s||Math.abs(s.yaw-Math.round(s.yaw/90)*90)>15){flush();continue}
    const f=group[0],last=group.at(-1)
    if(last&&f&&(s.time<=last.time||s.time-last.time>250000||s.frame!==f.frame||s.reset!==f.reset||
      Math.abs(wrap(s.yaw-f.yaw))>2||Math.hypot(s.x-f.x,s.y-f.y,s.z-f.z)>.005))flush()
    group.push(s)
  }
  flush()
  return choices
}
