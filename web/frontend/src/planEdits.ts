import {copy,type Profile} from './workbench'

export type EditBase={session:string,revision:number,plan_id:string,version:number}
export type Plan={id:string,name:string,version:number}
export type SavedVersion={version:number,saved_at:string|null,leader:string,follower:string,
  point_count:number,speed_mps:number,dwell_s:number}
export type PlanInfo=Plan & SavedVersion & {history:SavedVersion[]}
export type Catalog={base:EditBase,plans:PlanInfo[]}
export type Change={path:string[],value:unknown}
export type Collision=Change & {original:unknown,remote:unknown}
export type PlanAction='save_as'|'select_plan'|'rename_plan'|'delete_plan'

export function sameBase(a:EditBase,b:EditBase){
  return a.session===b.session&&a.revision===b.revision&&a.plan_id===b.plan_id&&a.version===b.version
}

export type EditOrigin={profile:Profile,plan:Plan,base:EditBase}

type Fields=Record<string,unknown>
function fields(value:unknown):value is Fields{
  return !!value&&typeof value==='object'&&!Array.isArray(value)
}
function sameKeys(a:Fields,b:Fields){
  return Object.keys(a).length===Object.keys(b).length&&Object.keys(a).every(k=>Object.hasOwn(b,k))
}
export function sameValue(a:unknown,b:unknown):boolean{
  if(a===b)return true
  if(Array.isArray(a)&&Array.isArray(b))return a.length===b.length&&a.every((v,i)=>sameValue(v,b[i]))
  return fields(a)&&fields(b)&&sameKeys(a,b)&&Object.keys(a).every(k=>sameValue(a[k],b[k]))
}

// Arrays and a changed fleet are applied as complete values.
export function changesBetween(before:Profile,after:Profile,wholeFleet=false){
  const changes:Change[]=[]
  function walk(a:unknown,b:unknown,path:string[]){
    if(sameValue(a,b))return
    const atomic=wholeFleet&&path.length===1&&path[0]==='aircraft'
    if(!atomic&&fields(a)&&fields(b)&&sameKeys(a,b)){
      for(const key of Object.keys(a))walk(a[key],b[key],[...path,key])
    }else{
      changes.push({path,value:copy(b)})
    }
  }
  walk(before,after,[])
  return changes
}

function parent(profile:Profile,path:string[]){
  let node:Fields=profile
  for(const key of path.slice(0,-1)){
    const child=node[key]
    if(!Object.hasOwn(node,key)||!fields(child))throw Error('方案结构已变化，请重新核对。')
    node=child
  }
  if(!Object.hasOwn(node,path.at(-1)!))throw Error('方案字段已变化，请重新核对。')
  return node
}

export function applyChanges(profile:Profile,changes:Change[]){
  const result=copy(profile)
  for(const {path,value} of changes)parent(result,path)[path.at(-1)!]=copy(value)
  return result
}

// An older tab must not transplant settings into another session or aircraft
// pair. A full restore is also an explicit choice of a complete configuration.
export function mergeDraft(origin:EditOrigin,draft:Profile,current:EditBase,latest:Profile,replacement:boolean){
  const {base:opened,profile:base}=origin
  if(replacement||opened.session!==current.session||opened.plan_id!==current.plan_id||
     base.leader!==latest.leader||base.follower!==latest.follower)return
  if((draft.leader!==base.leader||draft.follower!==base.follower)&&!sameValue(latest.aircraft,base.aircraft))return
  const clean:Change[]=[],collisions:Collision[]=[]
  const rosterChanged=!sameKeys(base.aircraft,latest.aircraft)
  for(const change of changesBetween(base,draft,rosterChanged)){
    const {path,value}=change,key=path.at(-1)!
    const original=parent(base,path)[key],remote=parent(latest,path)[key]
    if(sameValue(value,remote))continue
    if(sameValue(original,remote))clean.push(change)
    else collisions.push({...change,original,remote})
  }
  return {combined:applyChanges(latest,clean),collisions}
}

const fieldNames:Record<string,string>={
  'ground.ground_ip':'电脑 IPv4 地址','ground.source_system_id':'源系统 ID',
  'ground.source_component_id':'源组件 ID','ground.heartbeat_rate_hz':'心跳频率 / Hz',
  'flight_xyz':'末点视觉与极性',points:'相对航点队列',aircraft:'飞机列表'
}
const aircraftNames:Record<string,string>={
  label:'显示名称',role:'角色',ip:'飞机 IP',sys_id:'系统 ID',
  comp_id:'组件 ID',local_port:'本地端口',remote_port:'远端端口',enabled:'启用',
  frame_check:'项目坐标系核对'
}
export function fieldName(path:string[]){
  if(path[0]==='aircraft'&&path.length===3)return path[1]+' · '+(aircraftNames[path[2]]||path[2])
  return fieldNames[path.join('.')]||path.join(' · ')
}
export function displayValue(value:unknown){
  if(typeof value==='boolean')return value?'开启':'关闭'
  if(typeof value==='string')return value||'（空）'
  return JSON.stringify(value)
}
