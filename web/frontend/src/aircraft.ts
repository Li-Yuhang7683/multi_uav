import {checkAircraft,copy,roles,type Profile,type Aircraft,type Role} from './workbench'

export type AircraftDraft={original?:string,id:string,aircraft:Aircraft,assign:boolean}

export function selected(p:Profile,key:string){
  return p.leader===key||p.follower===key
}

export function swapPair(p:Profile){
  const {leader,follower}=p
  p.aircraft[leader].role='follower'
  p.aircraft[follower].role='leader'
  p.leader=follower
  p.follower=leader
}

export function chooseRole(p:Profile,key:string,role:Role){
  if(!roles.includes(role)||p.aircraft[key].role===role)return
  if(selected(p,key))swapPair(p)
  else p.aircraft[key].role=role
}

export function assignRole(p:Profile,id:string,role:Role){
  if(!Object.hasOwn(p.aircraft,id)||!p.aircraft[id].enabled||!roles.includes(role))return
  chooseRole(p,id,role)
  p[role]=id
}

function unused(values:number[],max:number,start:number){
  const used=new Set(values)
  for(let i=0;i<max;i++){
    const n=(start-1+i)%max+1
    if(!used.has(n))return n
  }
  return 0
}

export function editAircraft(p:Profile,original?:string):AircraftDraft{
  if(original){
    return {original,id:original,aircraft:copy(p.aircraft[original]),assign:selected(p,original)}
  }
  const all=Object.values(p.aircraft)
  const ids=all.map(a=>a.sys_id).filter(Number.isInteger)
  const ports=all.map(a=>a.local_port).filter(Number.isInteger)
  const sys=unused([...ids,p.ground.source_system_id],255,Math.max(0,...ids)+1)
  const port=unused(ports,65535,Math.max(14550,...ports)+1)
  let n=sys||1
  while(Object.hasOwn(p.aircraft,'body_'+n))n++
  return {id:'body_'+n,assign:true,aircraft:{
    label:'',role:'follower',enabled:true,ip:'',sys_id:sys,comp_id:1,local_port:port,remote_port:14550,
    frame_check:null
  }}
}

export function applyAircraft(p:Profile,d:AircraftDraft){
  const {id,original,aircraft:a}=d
  const problem=checkAircraft(p,id,a,original)
  if(problem)return problem
  const active=!!original&&selected(p,original)
  if(original){
    if(!Object.hasOwn(p.aircraft,original))return '飞机列表已更新，请重新打开配置。'
    chooseRole(p,original,a.role)
    if(id!==original)delete p.aircraft[original]
  }
  p.aircraft[id]=copy(a)
  if(original&&id!==original)p.aircraft[id].frame_check=null
  if(active||(d.assign&&a.enabled))p[a.role]=id
  return ''
}
