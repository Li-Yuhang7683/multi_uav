<script setup lang="ts">
import {computed,ref,onUnmounted} from 'vue'
import {fitMount,type MocapFrame} from './mocapMount'
import MocapSource from './MocapSource.vue'
import MocapRecords from './MocapRecords.vue'
import {listenerCommand,type MountValues} from './mocapRecords'
import type {Capture} from './mocapImport'

defineProps<{aircraftId:string,sysId:number}>()
const imported=ref<Record<number,Capture>>({})
const sourceError=ref('')
const fromPX4=computed(()=>Object.keys(imported.value).length>0)
const generation=ref(0)
const frame=ref<MocapFrame>('WORLD_FLU')
const unit=ref<'m'|'mm'>('m')
const scale=computed(()=>unit.value==='mm' ? .001 : 1)
const vertical=ref<'ground'|'none'|'height'>('ground')
type Field=number|''
const blank=()=>[0,90,180,270].map(yaw=>({yaw:yaw as Field,x:'' as Field,y:'' as Field,z:'' as Field}))
const rows=ref(blank())
const height=ref<Field>('')
const count=computed(()=>rows.value.filter(p=>[p.yaw,p.x,p.y].every(Number.isFinite)).length)
const hasValues=computed(()=>height.value!==''||rows.value.some(p=>p.x!==''||p.y!==''||p.z!==''))
const result=computed(()=>{
  if(count.value<4)return {}
  try{
    const samples=rows.value.map(p=>({yaw:Number(p.yaw),x:Number(p.x)*scale.value,y:Number(p.y)*scale.value}))
    return {fit:fitMount(samples,frame.value)}
  }catch(e){return {error:(e as Error).message}}
})
const ground=computed(()=>{
  if(vertical.value!=='ground'||!rows.value.every(p=>Number.isFinite(p.z)))return null
  const zs=rows.value.map(p=>Number(p.z)*scale.value*(frame.value==='WORLD_FLU'?1:-1))
  return {mean:zs.reduce((sum,z)=>sum+z/4,0),spread:Math.max(...zs)-Math.min(...zs)}
})
const down=computed(()=>{
  if(vertical.value==='none'||height.value===''||!Number.isFinite(height.value))return null
  if(vertical.value==='height')return -height.value*scale.value
  if(!ground.value||height.value<0)return null
  const value=height.value*scale.value-ground.value.mean
  return Number.isFinite(value)?value:null
})
const parameters=computed(()=>[
  {axis:'X',value:result.value.fit?.forward,positive:'前',negative:'后'},
  {axis:'Y',value:result.value.fit?.right,positive:'右',negative:'左'},
  {axis:'Z',value:down.value,positive:'下',negative:'上'}
])
const values=computed<MountValues|undefined>(()=>{
  const fit=result.value.fit
  if(!fit||sourceError.value)return
  return {X:fit.forward,Y:fit.right,Z:down.value,rms:fit.rms,maximum:Math.max(...fit.residuals),
    basis:down.value==null?'none':vertical.value}
})
const feedback=ref('')
let timer:ReturnType<typeof setTimeout>
onUnmounted(()=>clearTimeout(timer))
async function copyText(text:string,label:string){
  clearTimeout(timer)
  try{
    await navigator.clipboard.writeText(text)
    feedback.value='已复制 '+label+' · '+text
  }catch{
    feedback.value='浏览器未允许复制，请手动选取 '+text
  }
  timer=setTimeout(()=>feedback.value='',4000)
}
function fixed(n:number,digits=5){
  return (Math.abs(n)<.5*10**-digits?0:n).toFixed(digits)
}
function fill(c:Capture){
  sourceError.value=''
  if(hasValues.value&&!fromPX4.value){
    sourceError.value='请先清空手动输入。'
    return
  }
  if(Object.values(imported.value).some(v=>v.frame!==c.frame||v.reset!==c.reset)){
    sourceError.value='坐标系或复位计数不同，请清空后使用同一组标定数据。'
    return
  }
  frame.value='NED'
  unit.value='m'
  imported.value[c.index]=c
  rows.value[c.index]={yaw:Number(c.yaw.toFixed(4)),x:Number(c.x.toFixed(6)),y:Number(c.y.toFixed(6)),z:Number(c.z.toFixed(6))}
}
function clear(){
  rows.value=blank()
  height.value=''
  sourceError.value=''
  imported.value={}
  generation.value++
}
</script>

<template>
  <details class="mount">
    <summary>动捕安装位置标定 · 四航向 <span>EKF2_EV_POS</span></summary>
    <div class="command">
      <span>QGC · MAVLink Console</span>
      <code>{{listenerCommand}}</code>
      <button type="button" class="tinted" @click="copyText(listenerCommand,'命令')">复制命令</button>
    </div>
    <p v-if="feedback.includes(listenerCommand)" class="feedback" role="status">{{feedback}}</p>
    <p class="hint">{{aircraftId}} · 保持机身水平，固定重心的水平投影，原地转动。输入送入 PX4 融合前的动捕刚体原点坐标，勿填飞控融合位置。若上游已移到重心，勿重复补偿。</p>
    <MocapSource :key="generation" :sys-id="sysId" :disabled="hasValues&&!fromPX4" @fill="fill"/>
    <p v-if="sourceError" class="alert" role="alert">{{sourceError}}</p>
    <p v-if="fromPX4">已导入　<span v-for="c in imported" :key="c.index">{{c.index*90}}° · {{c.count}} 帧 · 最大离均值 {{fixed(c.spread*1000,2)}} mm　</span></p>
    <div class="inputs options">
      <label>原始坐标约定
        <select v-model="frame" :disabled="hasValues">
          <option value="WORLD_FLU">WORLD_FLU · 左转为正，Z 向上</option>
          <option value="NED">NED / 固定 FRD · 右转为正，Z 向下</option>
        </select>
      </label>
      <label>输入单位
        <select v-model="unit" :disabled="hasValues" aria-label="动捕输入单位"><option>m</option><option>mm</option></select>
      </label>
    </div>
    <p class="hint">机头朝世界 +X 为 0°，朝 +Y 为 90°。可改为各次实测航向，−90° 与 270° 等价。每次静止后取平均坐标。</p>
    <div class="inputs samples" :class="{four:vertical==='ground'}">
      <b>航向 / °</b><b>X / {{unit}}</b><b>Y / {{unit}}</b><b v-if="vertical==='ground'">Z / {{unit}}</b>
      <template v-for="(row,i) in rows" :key="i">
        <input v-for="key in (['yaw','x','y','z'] as const).slice(0,vertical==='ground'?4:3)" :key="key"
          type="number" step="any" :readonly="fromPX4" v-model.number="row[key]" :aria-label="'动捕第'+(i+1)+'组 '+key" placeholder="—">
      </template>
    </div>
    <div class="inputs">
      <label>Z 的依据
        <select v-model="vertical" @change="height=''" aria-label="Z 的依据">
          <option value="none">仅解算 X、Y</option>
          <option value="height">另测相对高度</option>
          <option value="ground">动捕地面为零</option>
        </select>
      </label>
      <label v-if="vertical!=='none'">{{vertical==='height'?'原点高于重心为正':'重心离地高度（选填）'}} / {{unit}}
        <input type="number" step="any" :min="vertical==='ground'?0:undefined" v-model.number="height" aria-label="高度依据" placeholder="—">
      </label>
    </div>
    <p v-if="vertical==='ground'" class="hint">假设动捕地面 Z = 0。四次 Z 的均值给出原点离地高度。PX4 以重心为参考，机下为正，需用重心离地高度减去原点离地高度。</p>
    <p v-if="ground">原点离地 {{fixed(ground.mean*1000,2)}} mm · 高度极差 {{fixed(ground.spread*1000,2)}} mm<br>
      落地零点下的 Z（向下为正） {{fixed(-ground.mean)}} m</p>
    <p v-if="ground&&ground.mean<0" class="alert">原点低于地面，请检查动捕零点和 Z 方向。</p>
    <div class="actions">
      <span>已录入 {{count}} / 4 组水平坐标</span>
      <button type="button" class="plain" @click="clear">清空测量</button>
    </div>
    <p v-if="result.error" class="alert" role="alert">{{result.error}}</p>
    <section v-if="result.fit" class="output" aria-live="polite">
      <h3>机体系偏移估计 · FRD</h3>
      <div class="param" v-for="p in parameters" :key="p.axis">
        <code>EKF2_EV_POS_{{p.axis}}</code>
        <template v-if="p.value!=null">
          <strong>{{fixed(p.value)}} m</strong>
          <span>{{Math.abs(p.value)<.000005?'':p.value>0?p.positive:p.negative}} {{fixed(Math.abs(p.value)*1000,2)}} mm</span>
        </template>
        <span v-else>无法确定</span>
      </div>
      <p>旋转中心 XY（m）　{{fixed(result.fit.cx)}} / {{fixed(result.fit.cy)}}</p>
      <p>水平残差 RMS {{fixed(result.fit.rms*1000,2)}} mm · 最大 {{fixed(Math.max(...result.fit.residuals)*1000,2)}} mm</p>
      <p v-if="result.fit.rms>Math.hypot(result.fit.forward,result.fit.right)+1e-9" class="alert">残差超过拟合偏移量，请复核旋转中心、转向和读数后重测。</p>
    </section>
    <MocapRecords :aircraft-id="aircraftId" :sys-id="sysId" :values="values" @copy="copyText"/>
    <p v-if="feedback&&!feedback.includes(listenerCommand)" class="feedback" role="status">{{feedback}}</p>
    <p class="hint">结果按飞机编号和系统 ID 保存在此浏览器、此地址下。换电脑或清除浏览器数据前请下载 TXT。原始测量仅在当前面板保留。不会写入飞控或坐标偏置。</p>
  </details>
</template>

<style scoped>
.mount{margin-top:16px;padding:12px;background:#f5f8fc;border-radius:9px;font-size:13px;color:#354b69}
summary{cursor:pointer;color:#254467;font-weight:600}
summary span{font:12px monospace;color:#526581}
.command{display:flex;align-items:center;gap:6px 10px;flex-wrap:wrap;margin-top:12px;background:white;padding:10px;border-radius:8px}
.command span{width:100%;font-size:12px;color:#526581}
.command code{color:#154590;overflow-wrap:anywhere;user-select:all;flex:1 1 auto}
.feedback{color:#17614d;user-select:text;overflow-wrap:anywhere}
.mount p,.inputs,.output{margin-top:10px}
.options{grid-template-columns:minmax(0,3fr) minmax(70px,1fr)}
.samples{grid-template-columns:repeat(3,minmax(0,1fr));gap:6px}
.samples.four{grid-template-columns:repeat(4,minmax(0,1fr))}
.samples b{font-size:12px;font-weight:500}
.samples input{min-width:0;padding-inline:6px}
.actions,.param{display:flex;align-items:center;gap:6px;justify-content:space-between;flex-wrap:wrap}
.actions{margin-top:6px}
.output{background:white;padding:12px;border:1px solid #dce6f4;border-radius:8px}
.param{padding:8px 0;border-bottom:1px solid #eef2f8}
.param strong{color:#2057be}
.param span{font-size:12px;color:#526581}
</style>
