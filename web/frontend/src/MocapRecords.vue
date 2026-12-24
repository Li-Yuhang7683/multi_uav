<script setup lang="ts">
import {computed,ref,watch} from 'vue'
import {axes,formatMetres,heightBasis,readRecords,recordText,storeRecord,
  type MountRecord,type MountValues} from './mocapRecords'

const props=defineProps<{aircraftId:string,sysId:number,values?:MountValues}>()
const emit=defineEmits<{copy:[text:string,label:string]}>()
const records=ref<MountRecord[]>([])
const index=ref(0)
const saved=computed(()=>records.value[index.value])
const status=ref(''),error=ref('')
const validId=computed(()=>!!props.aircraftId.trim()&&Number.isInteger(props.sysId)&&props.sysId>0&&props.sysId<=255)
const unavailable='无法读写本机记录。请下载当前结果 TXT 留存。'
watch(()=>[props.aircraftId,props.sysId],()=>{
  records.value=[]
  index.value=0
  error.value=status.value=''
  if(!validId.value)return
  try{records.value=readRecords(props.aircraftId,props.sysId)}
  catch{error.value=unavailable}
},{immediate:true})
watch(()=>props.values,()=>status.value='')
function snapshot():MountRecord{
  return {...props.values!,aircraft:props.aircraftId,sys:props.sysId,saved:new Date().toISOString()}
}
function save(){
  if(!props.values||!validId.value)return
  status.value=''
  try{
    records.value=storeRecord(snapshot())
    index.value=0
    error.value=''
    status.value='已保存到此浏览器。清空测量不会删除记录。'
  }catch{error.value=unavailable}
}
function download(r:MountRecord){
  const a=document.createElement('a')
  a.download=r.aircraft.replace(/[^A-Za-z0-9_.-]/g,'_')+'_SYS'+r.sys+'_EKF2_EV_POS_'+r.saved.replace(/[:.]/g,'-')+'.txt'
  const url=URL.createObjectURL(new Blob(['\uFEFF'+recordText(r)],{type:'text/plain;charset=utf-8'}))
  a.href=url
  try{a.click()}finally{setTimeout(()=>URL.revokeObjectURL(url),1000)}
}
</script>

<template>
  <div v-if="values" class="actions">
    <button type="button" class="primary small" :disabled="!validId" @click="save">保存标定结果</button>
    <button type="button" class="secondary small" :disabled="!validId" @click="download(snapshot())">下载当前结果 TXT</button>
    <span v-if="!validId">请先填写飞机编号和系统 ID。</span>
  </div>
  <p v-if="status" role="status">{{status}}</p>
  <p v-if="error" class="alert" role="alert">{{error}}</p>
  <section v-if="saved" class="records">
    <h3>已保存 · QGC 手动核对</h3>
    <p>{{saved.aircraft}}　SYS {{saved.sys}}　单位 m</p>
    <div class="inputs">
      <select v-model.number="index" aria-label="选择标定记录" @change="status=''">
        <option v-for="(r,i) in records" :key="r.saved" :value="i">
          {{i===0?'最新 · ':''}}{{new Date(r.saved).toLocaleString()}} · {{r.Z===null?'XY':'XYZ'}}
        </option>
      </select>
    </div>
    <div v-for="axis in axes" :key="axis" class="row">
      <code>EKF2_EV_POS_{{axis}}</code>
      <template v-if="saved[axis]!=null">
        <strong>{{formatMetres(saved[axis]!)}}</strong>
        <button type="button" class="plain" :aria-label="'复制 EKF2_EV_POS_'+axis+' 数值'"
          @click="emit('copy',formatMetres(saved[axis]!), 'EKF2_EV_POS_'+axis)">复制数值</button>
      </template>
      <span v-else>未确定，保留原值</span>
    </div>
    <p class="hint">Z 依据 · {{heightBasis[saved.basis]}}<br>
      水平残差 RMS {{(saved.rms*1000).toFixed(2)}} mm · 最大 {{(saved.maximum*1000).toFixed(2)}} mm</p>
    <p v-if="saved.rms>Math.hypot(saved.X,saved.Y)+1e-9" class="alert">残差超过拟合偏移量，请重测。</p>
    <button type="button" class="tinted" @click="download(saved)">下载已保存结果 TXT</button>
  </section>
</template>

<style scoped>
.actions,.row{display:flex;align-items:center;flex-wrap:wrap;gap:6px}
.actions,.records,p,.inputs,.tinted{margin-top:9px}
.records{background:#fff;border:1px solid #b7dcca;border-radius:8px;padding:12px;overflow-wrap:anywhere}
.records h3,[role=status]{color:#007461}
.inputs{grid-template-columns:minmax(0,1fr)}
.row{padding:6px 0;justify-content:space-between;border-bottom:1px solid #eef2f8}
.row strong,.row code{user-select:all}
.row strong{color:#1c4f9c;font-family:monospace}
</style>
