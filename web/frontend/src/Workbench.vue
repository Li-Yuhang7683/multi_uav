<script setup lang="ts">
import {computed,ref,watch} from 'vue'
import Icon from './Icon.vue'
import ProfileEditor from './ProfileEditor.vue'
import EditConflict from './EditConflict.vue'
import PlanManager from './PlanManager.vue'
import Flight from './Flight.vue'
import {useWorkbench} from './useWorkbench'
import './console.css'

const real=ref<InstanceType<typeof Flight>>()
const page=ref<'route'|'config'>('route')
const aircraftEditing=ref(false),manager=ref<'browse'|'fork'>()
const {state,draft,origin,online,busy,dirty,conflict,error,notice,act,discard,defaults,
       manage,loadDraft,collisions,resolveConflict,merged}=useWorkbench(
  aircraftEditing,computed(()=>page.value!=='config'||!!real.value?.busy))
const dialog=ref<HTMLDialogElement>()
const savingPlan=computed(()=>busy.value&&!state.value?.flight_busy)
const locked=computed(()=>busy.value||!online.value||!real.value?.canConfigure)
watch(()=>real.value?.busy,v=>{
  if(v){page.value='route';manager.value=undefined;dialog.value?.close()}
})
function setPage(next:'route'|'config'){
  if(savingPlan.value||aircraftEditing.value||manager.value)return
  if(next==='config'&&!real.value?.canConfigure)return
  page.value=next
  window.scrollTo(0,0)
}
async function loadDefaults(){
  dialog.value?.close()
  await defaults()
}
</script>

<template>
  <header class="topbar">
    <div class="top-inner">
      <div class="brand">
        <svg viewBox="0 0 38 38" width="36" height="36" fill="none" aria-hidden="true">
          <rect x="1" y="1" width="36" height="36" rx="10" fill="#336dff"/>
          <g stroke="white" stroke-width="2.2"><path d="m11 11 16 16M27 11 11 27"/>
            <circle cx="11" cy="11" r="4"/><circle cx="27" cy="11" r="4"/><circle cx="11" cy="27" r="4"/><circle cx="27" cy="27" r="4"/>
          </g><path fill="white" d="m19 13 5 9-5-2-5 2z"/>
        </svg>
        <b>Multi-UAV</b>
      </div>
      <nav aria-label="工作台功能">
        <button :class="{current:page==='route'}" :disabled="savingPlan" @click="setPage('route')"><Icon name="route"/>任务工作台</button>
        <button :class="{current:page==='config'}" :disabled="!real?.canConfigure"
          @click="setPage('config')"><Icon name="sliders"/>飞机配置</button>
        <button :disabled="!real?.canTune" @click="real?.parameters()"><Icon name="gear"/>实机参数</button>
      </nav>
      <div class="system">
        <span class="health"><i class="status-dot" :class="{off:!real?.online}"/>{{real?.connection}}</span>
        <span class="flight-label"><Icon name="plane" :size="15"/>实机飞行</span>
      </div>
    </div>
  </header>
  <Flight ref="real" :page="page" :config-dirty="dirty" :config-base="state?.base">
    <template #config="{frames}">
      <template v-if="draft&&state&&origin">
        <div class="page-head">
          <div class="title"><h1>飞机配置</h1><span class="plan-name">{{origin.plan.name}} · v{{origin.plan.version}}</span>
            <span v-if="dirty" class="draft">未保存</span></div>
          <div class="group head-actions">
            <button class="secondary" :disabled="locked" @click="manager='browse'"><Icon name="layers"/>方案管理</button>
            <button class="secondary" :disabled="locked||conflict" @click="act('save')"><Icon name="save"/>保存方案</button>
            <button class="primary" :disabled="savingPlan" @click="setPage('route')">返回任务<Icon name="right"/></button>
          </div>
        </div>
        <div class="alert">保存后返回任务，核对两机编号和通信地址，选择母机模式及子机 Offboard 手动或自动切换。连接时两机均须在地面未解锁，连接后锁定分工和模式。</div>
        <p v-if="error||!online||state.warning" class="alert" role="alert">{{error||state.warning||'等待本机方案服务'}}</p>
        <EditConflict v-if="conflict&&!aircraftEditing" :key="state.base.session+'-'+state.revision"
          :items="collisions" :original="origin.plan.name" :current="state.plan.name" :latest="state.base"
          :disabled="locked" @resolve="resolveConflict" @fork="manager='fork'" @discard="discard"/>
        <div v-else-if="dirty" class="merge-notice">{{merged||'草稿尚未保存，连接前请保存或放弃修改。'}}
          <button class="plain" :disabled="busy" @click="discard">放弃草稿并重新读取</button>
        </div>
        <ProfileEditor :frames="frames" :profile="draft" :locked="locked||conflict&&!aircraftEditing"
          :stale="conflict" @editing="aircraftEditing=$event" @reset="dialog?.showModal()"/>
        <PlanManager v-if="manager" :state="state" :draft="draft" :draft-name="origin.plan.name"
          :online="online" :dirty="dirty" :conflict="conflict" :fork="manager==='fork'"
          :manage="manage" :load-draft="loadDraft" @close="manager=undefined"/>
      </template>
      <p v-else class="loading">正在读取飞机配置…</p>
    </template>
  </Flight>
  <div v-if="notice" role="status" class="toast"><Icon name="check"/>{{notice}}</div>
  <dialog ref="dialog" @click.self="dialog?.close()">
    <article>
      <div class="bar"><h2>载入项目默认值</h2></div>
      <div class="dialog-body guide">当前草稿将恢复为项目默认的两架飞机、通信配置和四个航点。已保存的方案在下次保存前不变。</div>
      <div class="dialog-actions">
        <button class="secondary" @click="dialog?.close()">取消</button>
        <button class="primary" :disabled="locked||conflict" @click="loadDefaults">载入默认值</button>
      </div>
    </article>
  </dialog>
</template>
