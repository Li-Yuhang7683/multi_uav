<script setup lang="ts">
import {computed,ref,watch} from 'vue'
import {sameBase} from './planEdits'
import type {State} from './workbench'
import type {HandoverBook} from './useFlight'

const props=defineProps<{plan:State,book?:HandoverBook|null,disabled:boolean,expanded?:boolean}>()
const emit=defineEmits<{record:[name:string,verified:boolean]}>()
const labels={project:'已验证 · 项目记录',manual:'已验证 · 人工登记',revoked:'已撤销',
  changed:'配置已变更，待重新验证',pending:'待验证',blocked:'配置待核对'}
const review=ref('')
const pair=computed(()=>[props.plan.profile.leader,props.plan.profile.follower])
const current=computed(()=>!!props.book&&sameBase(props.book.base,props.plan.base))
const rows=computed(()=>{
  const aircraft=props.plan.profile.aircraft
  return [...pair.value,...Object.keys(aircraft).filter(id=>!pair.value.includes(id))]
    .map(name=>({name,link:aircraft[name],record:props.book?.aircraft[name]}))
})
const missing=computed(()=>pair.value.filter(id=>!props.book?.aircraft[id]?.verified))
watch([()=>props.book?.revision,()=>props.plan.base,()=>props.disabled,current],()=>review.value='')
function confirm(name:string,verified:boolean){
  if(props.disabled||review.value!==name||!current.value)return
  review.value=''
  emit('record',name,verified)
}
</script>

<template>
  <section class="handover" aria-label="实机接管验证">
    <p v-if="!current" class="blocked">接管验证记录与方案版本不一致，请重新读取方案。</p>
    <p v-else-if="book?.warning" class="blocked">{{book.warning}}</p>
    <details v-else :open="expanded||missing.length>0">
      <summary>接管验证 <span :class="{blocked:missing.length}">{{missing.length?missing.join('、')+' 待核对':'本次两机均已验证'}}</span></summary>
      <p>请在这架飞机实际完成人工接管验证后登记。登记只保存本机记录，不连接设备。更换实体机前请撤销原记录。</p>
      <article v-for="({name,link,record},index) in rows" :key="name">
        <div class="row">
          <div>
            <b>{{index===0?'母机':index===1?'子机':'备用'}} {{name}}</b>
            <span v-if="link.enabled===false" class="inactive">未启用</span>
            <span v-else :class="{blocked:!record?.verified}">{{record?labels[record.source]:'缺少记录'}}</span>
            <small>SYS {{link.sys_id}} · {{link.ip}}:{{link.remote_port}} · 本地 {{link.local_port}}
              <template v-if="record?.at"> · {{record.at.slice(0,19).replace('T',' ')}}</template>
            </small>
          </div>
          <button v-if="record&&!record.problem&&review!==name" type="button" class="secondary"
            :disabled="disabled" @click="review=name">{{record.verified?'撤销验证':'登记验证'}} · {{name}}</button>
        </div>
        <p v-if="link.enabled&&record?.problem" class="blocked">{{record.problem}}</p>
        <div v-if="record&&review===name" class="review">
          <p v-if="record.verified">撤销 {{name}} 的接管验证后，使用该机的实机任务须重新登记才能连接。</p>
          <p v-else>我已在 {{name}} 实体机上验证遥控器可接管，并确认系统 ID、IP、端口和动捕标定与本机配置一致。</p>
          <p>组件 {{link.comp_id}} · 项目坐标系 WORLD_FLU</p>
          <button type="button" class="secondary" @click="review=''">取消</button>
          <button type="button" class="primary" :disabled="disabled" @click="confirm(name,!record.verified)">
            {{record.verified?'确认撤销':'确认已完成接管验证'}} · {{name}}
          </button>
        </div>
      </article>
    </details>
  </section>
</template>

<style scoped>
.handover{background:white;border:1px solid var(--line);border-radius:12px;padding:12px 17px;margin-bottom:12px;color:#526581;font-size:13px;line-height:1.7;overflow-wrap:anywhere}
summary{cursor:pointer;font-size:14px;font-weight:650;color:var(--ink)}
span{margin-left:10px;color:#007566}
.blocked{color:#9b5200}
.inactive{color:#617590}
article{border-top:1px solid var(--line);margin-top:10px;padding-top:10px}
.row{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:8px}
b{color:var(--ink)}
small{display:block;font-size:12px}
.review{padding:10px 12px;background:#f2f6ff;border-radius:8px;margin-top:8px}
button{font-size:13px}
.review button{margin:8px 8px 0 0}
</style>
