<script setup lang="ts">
import {ref,shallowRef} from 'vue'
import {averageEV,parseListener,readEVLog,stationaryEV,type Capture} from './mocapImport'

const props=defineProps<{sysId:number,disabled:boolean}>()
const emit=defineEmits<{fill:[sample:Capture]}>()
const raw=ref(''),error=ref(''),loading=ref(false),logName=ref('')
const choices=shallowRef<Capture[]>([])
const selected=ref('')
function paste(){
  error.value=''
  try{
    const value=averageEV(parseListener(raw.value))
    emit('fill',value)
    raw.value=''
  }catch(e){error.value=(e as Error).message}
}
async function read(event:Event){
  const input=event.target as HTMLInputElement
  const file=input.files?.[0]
  input.value=''
  if(!file)return
  loading.value=true
  logName.value=file.name
  error.value=selected.value=''
  choices.value=[]
  try{
    if(file.size>128*1024*1024)throw Error('请选择不超过 128 MiB 的标定日志。')
    choices.value=stationaryEV(readEVLog(await file.arrayBuffer(),props.sysId))
    if(!choices.value.length)throw Error('没有连续静置至少 0.5 秒的有效四航向片段。')
  }catch(e){error.value=(e as Error).message}
  finally{loading.value=false}
}
</script>

<template>
  <details class="source">
    <summary>从 PX4 粘贴或导入 .ulg · SYS {{sysId}}</summary>
    <p class="hint">只读取 vehicle_visual_odometry 实例 0，单位 m，Z 向下。请确认来自当前飞机、同一动捕原点及同一旋转中心。文件仅在浏览器内解析。</p>
    <fieldset :disabled="disabled||loading">
      <p v-if="disabled">已有手动输入，请先清空测量再导入。</p>
      <p>粘贴同一航向的完整 listener 输出，可包含多帧。文本不含系统 ID，请自行核对飞机。</p>
      <textarea v-model="raw" rows="3" aria-label="动捕原始输出" placeholder="TOPIC: vehicle_visual_odometry …" maxlength="200000"/>
      <button type="button" class="tinted" :disabled="!raw.trim()" @click="paste">按航向填入粘贴数据</button>
      <label>或选择地面标定日志<input type="file" accept=".ulg" @change="read"></label>
      <span v-if="loading">正在解析…</span>
      <p v-else-if="logName">{{logName}}</p>
      <template v-if="choices.length">
        <select v-model="selected" aria-label="静置片段">
          <option value="">选择静置片段 · 时间为开机后秒数</option>
          <option v-for="(c,i) in choices" :key="i" :value="String(i)">
            {{c.index*90}}° · {{(c.time/1e6).toFixed(2)}}–{{(c.end/1e6).toFixed(2)}} s · {{c.count}} 帧 · Z {{c.z.toFixed(4)}} m
          </option>
        </select>
        <button type="button" class="tinted" :disabled="selected===''" @click="emit('fill',choices[Number(selected)])">填入选中片段</button>
      </template>
      <p class="hint">填入会替换对应航向的一行。请只选机身水平、重心未移动的地面数据。</p>
    </fieldset>
    <p v-if="error" class="alert" role="alert">{{error}}</p>
  </details>
</template>
<style scoped>
.source{margin-top:10px;background:white;border:1px solid #dce6f4;border-radius:8px;padding:10px;overflow-wrap:anywhere}
summary{cursor:pointer;color:#2057be;font-weight:550}
fieldset{display:grid;grid-template-columns:minmax(0,1fr);justify-items:start;gap:8px}
p,fieldset{margin-top:8px;font-size:12px}
textarea,select{width:100%;min-width:0;padding:6px;border-radius:6px;border:1px solid #d5deeb;font-size:12px}
textarea{resize:vertical}
label,input{display:block;max-width:100%}
input{margin-top:5px;font-size:12px}
</style>
