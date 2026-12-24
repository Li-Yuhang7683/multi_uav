import {computed,onMounted,onUnmounted,ref,shallowRef,watch,type Ref} from 'vue'
import {applyChanges,changesBetween,mergeDraft,sameBase,sameValue,
  type Catalog,type EditBase,type EditOrigin,type PlanAction} from './planEdits'
import {checkedState,checkProfile,copy,type Profile,type State} from './workbench'

class StaleEdit extends Error {}

async function request<T>(suffix='',body?:object):Promise<T>{
  const response=await fetch('/api/workbench'+suffix,{
    method:body?'POST':'GET',cache:'no-store',
    headers:body?{'Content-Type':'application/json'}:{},
    body:body?JSON.stringify(body):undefined
  })
  const data=await response.json()
  if(!response.ok){
    if(response.headers.get('X-Workbench-Conflict')==='stale')throw new StaleEdit(data.detail)
    throw new Error(typeof data.detail==='string'?data.detail:'方案请求失败')
  }
  return data
}

export function useWorkbench(editing:Ref<boolean>,suspended:Ref<boolean>=ref(false)){
  const state=ref<State>(),draft=ref<Profile>()
  const origin=shallowRef<EditOrigin>(),replacement=ref(false)
  const online=ref(false),busy=ref(false),error=ref(''),notice=ref(''),merged=ref('')
  const editable=computed(()=>!!state.value&&!state.value.flight_busy)
  const dirty=computed(()=>!sameValue(draft.value,origin.value?.profile))
  const conflict=computed(()=>!!origin.value&&!!state.value&&!sameBase(origin.value.base,state.value.base))
  const pending=computed(()=>{
    const old=origin.value,s=state.value,local=draft.value
    if(!old||!s||!local||!conflict.value||!editable.value)return
    return mergeDraft(old,local,s.base,s.profile,replacement.value)
  })
  const collisions=computed(()=>pending.value?.collisions||[])
  const validation=computed(()=>draft.value?checkProfile(draft.value):'')
  let timer:ReturnType<typeof setTimeout>,toast:ReturnType<typeof setTimeout>,closed=false
  function notify(text:string){
    notice.value=text
    clearTimeout(toast)
    toast=setTimeout(()=>notice.value='',3200)
  }
  function adopt(s:State,local?:Profile){
    origin.value={profile:copy(s.profile),base:copy(s.base),plan:copy(s.plan)}
    draft.value=copy(local??s.profile)
    replacement.value=false
    merged.value=''
  }
  function discard(){
    if(state.value)adopt(state.value)
    error.value=''
  }
  function reconcile(){
    if(!state.value||!conflict.value||editing.value)return
    if(!dirty.value){adopt(state.value);return}
    const merge=pending.value
    if(!merge||merge.collisions.length)return
    adopt(state.value,merge.combined)
    merged.value='其他页面已更新方案，已合并不同字段的改动。请核对后保存。'
  }
  watch(editing,open=>{if(!open)reconcile()})
  function resolveConflict(expected:EditBase,keepLocal:boolean[]){
    const s=state.value,merge=pending.value
    if(!s||!merge||!sameBase(expected,s.base)||keepLocal.length!==merge.collisions.length)return
    const chosen=merge.collisions.filter((_,i)=>keepLocal[i])
    adopt(s,applyChanges(merge.combined,chosen))
    error.value=''
    merged.value='已按选择合并到草稿。请核对后保存。'
  }
  function accept(s:State,replace=false){
    state.value=checkedState(s)
    if(!origin.value||replace)adopt(s)
    else reconcile()
    online.value=true
  }
  let epoch=0,viewEpoch=0
  async function poll(){
    if(suspended.value||closed)return
    const ticket=epoch,view=viewEpoch
    try{
      if(!busy.value){
        const s=await request<State>()
        if(ticket===epoch&&!busy.value)accept(s)
      }
    }catch{
      if(ticket===epoch)online.value=false
    }finally{
      if(!closed&&!suspended.value&&view===viewEpoch)timer=setTimeout(poll,online.value?1200:1500)
    }
  }
  watch(suspended,pause=>{
    ++viewEpoch
    ++epoch
    clearTimeout(timer)
    online.value=false
    if(!pause)void poll()
  })
  onMounted(poll)
  onUnmounted(()=>{closed=true;clearTimeout(timer);clearTimeout(toast)})
  async function act(name:'save'|PlanAction,extra:object={},expected?:EditBase){
    if(suspended.value||!state.value||!draft.value||!origin.value||busy.value||!online.value||state.value.flight_busy)return false
    if(expected&&!sameBase(expected,state.value.base)){error.value='方案列表已更新，请刷新后重试。';return false}
    if(name==='save'&&conflict.value)return false
    if(name==='save'&&validation.value){error.value=validation.value;return false}
    busy.value=true
    epoch++
    error.value=''
    try{
      const base=expected??origin.value.base
      const payload=name!=='save'?extra:replacement.value?{profile:draft.value}:
        {changes:changesBetween(origin.value.profile,draft.value)}
      const result=await request<State>('/'+name,{...payload,base,revision:base.revision})
      const preserve=dirty.value&&(name==='rename_plan'||name==='delete_plan')
      const local=preserve?draft.value:undefined,wasReplacement=replacement.value
      if(preserve&&conflict.value)accept(result)
      else{
        accept(result,true)
        if(local){draft.value=local;replacement.value=wasReplacement}
      }
      if(name==='save'||name==='save_as')notify('已保存「'+result.plan.name+'」 · v'+result.plan.version)
      if(name==='select_plan')notify('已载入「'+result.plan.name+'」')
      if(name==='rename_plan'||name==='delete_plan')notify(name==='rename_plan'?'已重命名方案':'已删除备用方案')
      return true
    }catch(e){
      if(e instanceof StaleEdit){
        try{accept(await request<State>())}catch{online.value=false}
        error.value=conflict.value?'':'其他页面刚刚更新了方案，本次操作未执行。请核对后重试。'
        return false
      }
      error.value=e instanceof Error?e.message:'服务请求失败'
      return false
    }finally{busy.value=false}
  }
  function loadDraft(p:Profile,expected:EditBase,description:string){
    if(!editable.value||!state.value||conflict.value||!sameBase(state.value.base,expected))return false
    draft.value=copy(p)
    replacement.value=true
    merged.value=''
    error.value=''
    notify(description+'已载入草稿，保存后生效')
    return true
  }
  async function defaults(){
    if(!editable.value||busy.value||!state.value||conflict.value)return
    const expected=state.value.base
    try{
      busy.value=true
      epoch++
      loadDraft(await readDefaults(),expected,'项目默认值')
    }catch{error.value='无法读取项目默认配置'}
    finally{busy.value=false}
  }
  async function manage(action:PlanAction,fields:object,expected:EditBase){
    if(await act(action,fields,expected))return
    throw new Error(error.value||'方案已变化，请刷新列表后再试。')
  }
  const locked=computed(()=>busy.value||!!state.value?.flight_busy)
  return {state,draft,origin,online,busy:locked,dirty,conflict,error,notice,validation,
          act,discard,defaults,notify,manage,loadDraft,resolveConflict,
          collisions,merged}
}

export const readDefaults=(visualDocking=false)=>request<Profile>(
  visualDocking?'/defaults?visual_docking=true':'/defaults')
export const readPlans=()=>request<Catalog>('/plans')
export const readVersion=(id:string,version:number)=>
  request<{profile:Profile,base:EditBase}>('/plans/'+encodeURIComponent(id)+'/'+version)
export const validateImport=(profile:object)=>request<Profile>('/validate',profile)
