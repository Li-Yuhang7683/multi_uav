<script setup lang="ts">
import {computed,onMounted,ref} from 'vue'
import {checkProfile,copy,type Profile,type State} from './workbench'
import {readDefaults,readPlans,readVersion,validateImport} from './useWorkbench'
import {sameBase,type Catalog,type EditBase,type PlanAction} from './planEdits'
import Icon from './Icon.vue'

type View='browse'|'saveAs'|'new'|'docking'|'import'|'rename'|'remove'|'select'|'restore'|'defaults'
const props=defineProps<{
  state:State,draft:Profile,draftName:string,dirty:boolean,conflict:boolean,online:boolean,fork:boolean,
  manage:(action:PlanAction,fields:object,expected:EditBase)=>Promise<void>,
  loadDraft:(profile:Profile,expected:EditBase,description:string)=>boolean
}>()
const emit=defineEmits<{close:[]}>()
const dialog=ref<HTMLDialogElement>(),fileInput=ref<HTMLInputElement>(),nameInput=ref<HTMLInputElement>()
const catalog=ref<Catalog>(),selection=ref(''),view=ref<View>('browse')
const working=ref(false),error=ref(''),name=ref(''),source=ref<Profile>()
const historyVersion=ref(0)
const labels:Record<View,string>={browse:'方案管理',saveAs:'另存为',new:'新建方案',docking:'新建视觉对接方案',import:'导入方案',
  rename:'重命名',remove:'删除方案',select:'切换方案',restore:'恢复历史版本',defaults:'恢复项目默认值'}
const submitLabels:Record<View,string>={browse:'',saveAs:'保存并切换',new:'创建并切换',docking:'创建并切换',import:'导入并切换',
  rename:'确认重命名',remove:'确认删除',select:'确认切换',restore:'载入草稿',defaults:'载入草稿'}
const selected=computed(()=>catalog.value?.plans.find(p=>p.id===selection.value))
const current=computed(()=>selection.value===props.state.plan.id)
const stale=computed(()=>!!catalog.value&&!sameBase(catalog.value.base,props.state.base))
const blocked=computed(()=>working.value||!props.online||!catalog.value||stale.value||props.state.flight_busy)
const takesName=computed(()=>['saveAs','new','docking','import','rename'].includes(view.value))
const replacesDraft=computed(()=>['new','docking','import','select','restore','defaults'].includes(view.value))
const nameError=computed(()=>{
  if(!takesName.value)return ''
  const proposed=name.value.trim()
  if(!proposed)return '请填写方案名称'
  if(catalog.value?.plans.some(p=>p.name.toLowerCase()===proposed.toLowerCase()&&
      (view.value!=='rename'||p.id!==selection.value)))return '方案名称已存在，请换一个名称。'
  return ''
})
const dateLabel=(stamp:string|null)=>stamp?new Date(stamp).toLocaleString('zh-CN',{hour12:false}):'项目初始值'
const describe=(p:Profile)=>p.leader+' → '+p.follower+' · '+p.points.length+' 个航点'
function close(){
  if(working.value)return
  dialog.value?.close()
  emit('close')
}
function back(){
  view.value='browse'
  error.value=''
  source.value=undefined
  name.value=''
}
async function task(fn:()=>Promise<void>){
  if(working.value)return
  working.value=true
  error.value=''
  try{await fn()}
  catch(e){error.value=e instanceof Error?e.message:'本次操作未完成。'}
  finally{working.value=false}
}
async function refresh(){
  await task(async()=>{
    const data=await readPlans()
    catalog.value=data
    selection.value=data.base.plan_id
    back()
  })
}
function select(id:string){
  if(working.value)return
  selection.value=id
  error.value=''
}
async function versionProfile(version:number){
  const item=await readVersion(selection.value,version)
  if(!catalog.value||!sameBase(item.base,catalog.value.base))throw Error('版本已变化，请刷新方案列表。')
  return item.profile
}
async function show(next:View,version=0,file?:File){
  if(blocked.value||!selected.value)return
  const chosen=selected.value
  await task(async()=>{
    let payload:Profile|undefined
    if(next==='saveAs'){
      const problem=checkProfile(props.draft)
      if(problem)throw Error(problem)
      payload=copy(props.draft)
    }
    if(next==='new'||next==='defaults'||next==='docking')payload=await readDefaults(next==='docking')
    if(next==='restore')payload=await versionProfile(version)
    if(next==='import'&&file){
      let raw
      try{raw=JSON.parse((await file.text()).replace(/^\uFEFF/,''))}
      catch{throw Error('无法解析 JSON，请选择导出的单个方案文件。')}
      if(!raw||typeof raw!=='object'||Array.isArray(raw)||!Number.isInteger(raw.version))
        throw Error('请选择单个方案 JSON 文件。')
      payload=await validateImport(raw)
    }
    if(stale.value)throw Error('方案已变化，请刷新后重试。')
    historyVersion.value=version
    source.value=payload
    name.value=next==='rename'?chosen.name:next==='saveAs'?(props.draftName.slice(0,58)+' 副本'):
      file?file.name.replace(/\.json$/i,'').slice(0,64):next==='docking'?'四航点视觉对接':''
    view.value=next
  })
  nameInput.value?.select()
}
function pick(e:Event){
  const input=e.target as HTMLInputElement,file=input.files?.[0]
  input.value=''
  if(file)void show('import',0,file)
}
function download(profile:Profile,title:string){
  const link=document.createElement('a')
  const blob=new Blob([JSON.stringify(profile,null,2)+'\n'],{type:'application/json'})
  link.href=URL.createObjectURL(blob)
  link.download=title.replace(/[\\/:*?"<>|]/g,'_')+'.json'
  link.click()
  setTimeout(()=>URL.revokeObjectURL(link.href),1000)
}
async function exportSaved(version:number){
  const title=selected.value!.name+'-v'+version
  await task(async()=>download(await versionProfile(version),title))
}
async function exportDraft(){
  await task(async()=>{
    const problem=checkProfile(props.draft)
    if(problem)throw Error(problem)
    download(await validateImport(props.draft),props.draftName+'-草稿')
  })
}
async function submit(){
  if(blocked.value||!catalog.value||!selected.value||nameError.value)return
  const expected=catalog.value.base,plan_id=selection.value,op=view.value
  if(props.conflict&&op!=='saveAs')return
  await task(async()=>{
    if(op==='restore'||op==='defaults'){
      if(!props.loadDraft(source.value!,expected,op==='restore'?'历史版本 v'+historyVersion.value:'项目默认值'))
        throw Error('方案已变化，未载入草稿。请刷新后重试。')
    }else if(op==='select'){
      await props.manage('select_plan',{plan_id},expected)
    }else if(op==='rename'){
      await props.manage('rename_plan',{plan_id,name:name.value.trim()},expected)
    }else if(op==='remove'){
      await props.manage('delete_plan',{plan_id},expected)
    }else if(source.value){
      await props.manage('save_as',{name:name.value.trim(),profile:source.value},expected)
    }
  })
  if(!error.value)close()
}
onMounted(async()=>{
  dialog.value?.showModal()
  await refresh()
  if(props.fork&&!blocked.value)await show('saveAs')
})
</script>

<template>
  <dialog ref="dialog" class="plan-manager" aria-labelledby="plans-title" @cancel.prevent="close" @click.self="close">
    <article>
      <div class="bar">
        <h2 id="plans-title"><Icon name="layers"/>{{labels[view]}}<span v-if="view==='browse'" class="tag">本机方案</span></h2>
        <button class="icon" aria-label="关闭方案管理" :disabled="working" @click="close"><Icon name="close"/></button>
      </div>
      <div v-if="stale||!catalog&&!working" class="alert" role="alert">
        {{stale?'其他页面已更新，旧操作不会写入。':'无法读取方案库。'}}
        <button class="plain" :disabled="working" @click="refresh">刷新列表</button>
      </div>
      <p v-else-if="conflict" class="alert">本页草稿与最新方案有冲突，可以另存为独立方案。</p>
      <template v-if="view==='browse'">
        <div class="actions">
          <button class="primary small" :disabled="blocked" @click="show('saveAs')"><Icon name="copy" :size="15"/>另存为</button>
          <button class="secondary small" :disabled="blocked||conflict" @click="show('new')"><Icon name="plus" :size="15"/>新建方案</button>
          <button class="secondary small" :disabled="blocked||conflict" @click="show('docking')">新建视觉对接方案</button>
          <button class="plain" :disabled="blocked||conflict" @click="fileInput?.click()"><Icon name="import" :size="15"/>导入 JSON</button>
          <input type="file" hidden ref="fileInput" accept=".json,application/json" aria-label="导入方案文件" @change="pick">
          <button class="plain" :disabled="working||!online" @click="exportDraft"><Icon name="export" :size="15"/>导出草稿</button>
          <button class="plain" :disabled="blocked||conflict" @click="show('defaults')"><Icon name="reset" :size="15"/>恢复默认值</button>
        </div>
        <div v-if="catalog&&selected" class="library">
          <div class="plans" aria-label="本机方案列表">
            <button v-for="p in catalog.plans" :key="p.id" :aria-pressed="selection===p.id"
              :disabled="working" :class="{chosen:selection===p.id}" @click="select(p.id)">
              <span><b>{{p.name}}</b><small v-if="p.id===catalog.base.plan_id">当前</small></span>
              <span>{{p.version?'v'+p.version:'初始'}} · {{p.point_count}} 个航点</span>
            </button>
          </div>
          <section class="selected-plan">
            <h3>{{selected.name}}</h3>
            <p>母机 {{selected.leader}} · 子机 {{selected.follower}}</p>
            <p>参考速度 {{selected.speed_mps}} m/s · 悬停 {{selected.dwell_s}} s</p>
            <div class="tools">
              <button v-if="!current" class="primary small" :disabled="blocked||conflict" @click="show('select')">切换方案</button>
              <button class="plain" :disabled="blocked||conflict" @click="show('rename')">重命名</button>
              <button v-if="!current" class="plain remove" :disabled="blocked||conflict" @click="show('remove')">删除</button>
            </div>
            <h4>历史版本 <span>{{selected.history.length}}</span></h4>
            <p v-if="!selected.history.length">首次保存后可查看历史版本。</p>
            <p v-else-if="!current">切换到该方案后可以恢复历史版本。</p>
            <div v-for="r in selected.history" :key="r.version" class="revision">
              <div>
                <b>v{{r.version}}</b> {{dateLabel(r.saved_at)}}
                <span>{{r.point_count}} 个航点 · {{r.speed_mps}} m/s · 悬停 {{r.dwell_s}} s</span>
              </div>
              <button class="plain" :aria-label="'导出 v'+r.version" :disabled="blocked" @click="exportSaved(r.version)">导出</button>
              <button v-if="current" class="plain" :aria-label="'恢复 v'+r.version" :disabled="blocked||conflict" @click="show('restore',r.version)">恢复</button>
            </div>
          </section>
        </div>
        <p class="footnote">另存为使用当前草稿。新建使用项目默认值。导出的 JSON 含飞机和网络配置，请妥善保管。</p>
      </template>
      <form v-else class="edit-plan" @submit.prevent="submit">
        <div class="body">
          <div v-if="takesName" class="inputs">
            <label>方案名称<input name="plan_name" ref="nameInput" autocomplete="off" :disabled="blocked"
              maxlength="64" placeholder="例如 室内双机 · 视觉 Yaw" v-model="name"></label>
          </div>
          <p v-if="view==='saveAs'">复制「{{draftName}}」的当前草稿，原方案及其历史版本保持不变。</p>
          <p v-else-if="view==='docking'">悬停对齐、调整至指定相对高度、平移到母机右后方，再斜降至对接点。末点判稳后仅启用视觉 Yaw。新建后请核对航线、飞机身份和控制参数。</p>
          <p v-else-if="view==='new'">使用项目默认机组、四个航点及实机默认参数创建独立方案。</p>
          <p v-else-if="view==='import'">文件校验通过。导入后生成独立方案，请在连接前核对机组、航点和视觉参数。</p>
          <p v-else-if="view==='select'">切换到「{{selected?.name}}」后，所有页面将使用该方案。不会连接设备。</p>
          <p v-else-if="view==='remove'">删除「{{selected?.name}}」及其全部 {{selected?.history.length}} 个历史版本。此操作无法撤销。</p>
          <p v-else-if="view==='rename'">更改「{{selected?.name}}」的名称，保留配置和历史版本。</p>
          <p v-else>将{{view==='restore'?'「'+selected?.name+'」的 v'+historyVersion:'项目默认配置'}}载入本页草稿。保存后生效，已有历史版本保留。</p>
          <p v-if="source" class="preview">{{describe(source)}}</p>
          <p v-if="replacesDraft&&dirty" class="alert">当前有未保存的修改。继续将替换本页草稿，建议先另存为。</p>
          <p v-if="nameError&&name.trim()" class="error" role="alert">{{nameError}}</p>
        </div>
        <div class="dialog-actions">
          <button type="button" class="secondary" :disabled="working" @click="back">返回列表</button>
          <button type="submit" :class="view==='remove'?'secondary danger':'primary'" :disabled="blocked||!!nameError||conflict&&view!=='saveAs'">
            {{submitLabels[view]}}
          </button>
        </div>
      </form>
      <p v-if="error" class="alert" role="alert">{{error}}</p>
    </article>
  </dialog>
</template>

<style scoped>
.plan-manager{max-width:min(760px,96vw);max-height:92dvh;overflow:auto}
article{font-size:13px;overflow-wrap:anywhere}
.actions,.tools,.revision,.plans button span{display:flex;align-items:center;gap:8px}
.actions,.tools{flex-wrap:wrap}
.actions{padding:14px 20px;border-bottom:1px solid var(--line)}
.actions button:last-child{margin-left:auto}
.library{display:grid;grid-template-columns:224px minmax(0,1fr);min-height:280px}
.plans,.selected-plan{max-height:53dvh;overflow:auto;overscroll-behavior:contain;scrollbar-width:thin}
.plans{background:#f6f9fd;padding:12px;border-right:1px solid var(--line)}
.plans button{width:100%;padding:12px;border:1px solid transparent;display:grid;gap:4px;justify-content:stretch;
  text-align:left;line-height:1.45;color:#384e69;margin-bottom:6px}
.plans button:hover:not(:disabled){background:#edf3ff}
.plans button.chosen{background:white;border-color:#a8c3ff;color:#2157c6;box-shadow:0 2px 4px #2f50700b}
.plans button span{font-size:12px;color:var(--soft);justify-content:space-between}
.plans button span:first-child{font-size:14px;color:inherit}
.plans small{font-size:11px;white-space:nowrap;color:#086d5b;background:#ddf7ee;border-radius:4px;padding:2px 6px}
.selected-plan{padding:20px 24px 15px}
.selected-plan h3{font-size:17px;margin-bottom:6px}
p{line-height:1.65;color:#556986}
.tools{margin:10px 0 16px;gap:12px}
.tools .plain{padding-inline:0}
.tools .remove,.error{color:#b23636}
h4{font-size:14px;margin:0 0 9px;border-top:1px solid var(--line);padding-top:14px}
h4 span{font-size:12px;color:var(--soft);background:#f3f6fb;border-radius:8px;padding:2px 7px}
.revision{padding:9px 0;border-bottom:1px solid #edf1f7;font-variant-numeric:tabular-nums;font-size:12px;color:#536986}
.revision div{margin-right:auto}
.revision button{flex-shrink:0}
.revision b{color:var(--ink);margin-right:5px}
.revision span{display:block;color:var(--soft);margin-top:3px}
.footnote{padding:13px 20px;font-size:12px;border-top:1px solid var(--line)}
.edit-plan .body{padding:22px}
.inputs{grid-template-columns:1fr;margin-bottom:15px}
.preview{padding:10px 13px;background:#f0f5ff;border-radius:8px;color:#28539a;margin-top:12px}
.alert{margin:10px 18px;line-height:1.6;flex-wrap:wrap}
.body .alert,.body .error{margin:10px 0 0}
@media(max-width:640px){
  .library{grid-template-columns:minmax(0,1fr)}
  .plans{max-height:21dvh;border-right:0;border-bottom:1px solid var(--line);padding:8px 12px}
  .plans button{padding:7px 10px;gap:1px}
  .selected-plan{max-height:40dvh;padding:13px 16px}
  .actions,.footnote{padding:10px 14px}
  .actions{gap:6px 10px}
  .actions button:last-child{margin-left:0}
  .actions button{font-size:12px;padding-inline:6px}
  .revision{gap:3px}
  .edit-plan .body,.dialog-actions{padding:14px}
}
</style>
