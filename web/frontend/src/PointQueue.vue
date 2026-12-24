<script setup lang="ts">
import {nextTick,onMounted,onUnmounted,ref,watch} from 'vue'
import Icon from './Icon.vue'
import {dimensions,ordinal,copy,type Point,type Pose} from './workbench'
const props=defineProps<{points:Point[], selected:number, active:number, editable:boolean, running:boolean, takeover:boolean}>()
const emit=defineEmits<{select:[number]}>()
const list=ref<HTMLElement>(), menu=ref(-1), left=ref(0), top=ref(0)
const locked=(i:number)=>!props.editable||i<=props.active
const done=(i:number)=>i<props.active||(props.takeover&&i===props.active)
const lastNumbers=new WeakMap<Point,Partial<Pose>>()
function setMode(i:number,k:keyof Pose,event:Event){
  if(locked(i))return
  const point=props.points[i],value=point[k]
  if((event.target as HTMLSelectElement).value==='hold'){
    if(typeof value==='number'&&Number.isFinite(value)){
      lastNumbers.set(point,{...lastNumbers.get(point),[k]:value})
    }
    point[k]='hold'
  }else if(value==='hold'){
    // Never copy a preview pose into a real command.
    point[k]=lastNumbers.get(point)?.[k]??0
  }
}
function close(){menu.value=-1}
function open(e:MouseEvent,i:number){
  if(menu.value===i)return close()
  const r=(e.currentTarget as HTMLElement).getBoundingClientRect()
  left.value=Math.max(6,r.right-165)
  top.value=r.bottom+244<window.innerHeight?r.bottom+3:Math.max(8,r.top-241)
  menu.value=i
}
function escape(e:KeyboardEvent){if(e.key==='Escape')close()}
onMounted(()=>{window.addEventListener('click',close);window.addEventListener('keydown',escape);window.addEventListener('resize',close)})
onUnmounted(()=>{window.removeEventListener('click',close);window.removeEventListener('keydown',escape);window.removeEventListener('resize',close)})
async function reveal(i:number){
  await nextTick()
  const box=list.value, row=box?.querySelectorAll('tbody tr')[i]
  if(!box||!row)return
  const a=box.getBoundingClientRect(),b=row.getBoundingClientRect()
  if(b.bottom>a.bottom)box.scrollTop+=b.bottom-a.bottom
  if(b.top<a.top+34)box.scrollTop-=a.top+34-b.top
}
watch(()=>props.selected,reveal)
watch(()=>props.active,close)
watch(()=>props.editable,close)
watch(()=>props.takeover,close)
function insert(at:number,duplicate=false){
  if(locked(at))return
  const base=copy(props.points[Math.max(0,at-1)])
  const name=duplicate?(base.name.slice(0,16)+' 副本'):'航点 '+(props.points.length+1)
  props.points.splice(at,0,{...base,name})
  emit('select',at)
  reveal(at)
}
function change(i:number,by:number){
  const j=i+by
  if(locked(i)||locked(j)||j>=props.points.length)return
  const [p]=props.points.splice(i,1)
  props.points.splice(j,0,p)
  emit('select',j)
}
function remove(i:number){
  if(locked(i)||props.points.length===1)return
  props.points.splice(i,1)
  emit('select',Math.min(i,props.points.length-1))
}
</script>

<template>
  <section class="panel queue">
    <div class="bar">
      <h2><Icon name="route"/>相对航点<span class="count">{{points.length}}</span></h2>
      <button class="tinted" :disabled="!editable" @click="insert(points.length)"><Icon name="plus" :size="16"/>添加航点</button>
    </div>
    <div class="frame-line">指定值相对母机 · 保持值在入点时锁定 <span>坐标 m · 航向 °</span></div>
    <div ref="list" class="list" @scroll="close">
      <table>
        <thead><tr><th class="index">序号</th><th class="name">名称</th><th v-for="[key,label] in dimensions" :key="key">{{label}}</th><th class="more"></th></tr></thead>
        <tbody>
          <tr v-for="(p,i) in points" :key="i" :class="{selected:i===selected,now:i===active&&!takeover,done:done(i)}"
              @focusin="emit('select',i)" @click="emit('select',i)">
            <td class="index"><span class="pin"><Icon v-if="done(i)" name="check" :size="14"/><template v-else>{{ordinal(i)}}</template></span></td>
            <td><span v-if="locked(i)" class="value">{{p.name}}</span>
              <input v-else v-model="p.name" maxlength="20" type="text" :aria-label="'航点 '+(i+1)+' 名称'" :disabled="locked(i)"></td>
            <td v-for="[k,title] in dimensions" :key="k">
              <div class="axis-cell" :class="{held:p[k]==='hold',locked:locked(i)}">
                <span v-if="p[k]==='hold'">保持</span>
                <span v-else-if="locked(i)" class="value">{{p[k]}}</span>
                <input v-else type="number" :step="k==='yaw'?1:0.01" v-model.number="p[k]" :aria-label="'航点 '+(i+1)+' '+title" :disabled="locked(i)">
                <Icon v-if="!locked(i)" name="down" :size="12"/>
                <select v-if="!locked(i)" :aria-label="'航点 '+(i+1)+' '+title+' 模式'" :title="p[k]==='hold'?'保持入点时的当前值，点击切换为指定目标':'指定相对目标，点击切换为保持当前'"
                  :value="p[k]==='hold'?'hold':'target'" @change="setMode(i,k,$event)">
                  <option value="hold">保持当前</option>
                  <option value="target">指定目标</option>
                </select>
              </div>
            </td>
            <td><button v-if="editable" class="icon" :aria-label="'航点 '+(i+1)+' 操作'" :disabled="!editable||i<active" @click.stop="open($event,i)"><Icon name="dot"/></button>
              <button v-else class="icon" :aria-label="'查看航点 '+(i+1)" @click="$emit('select',i)"><Icon name="right" :size="14"/></button></td>
          </tr>
        </tbody>
      </table>
    </div>
    <div class="queue-foot">
      <Icon name="info" :size="15"/>
      <span v-if="takeover">相对导航已停止，原航点仅供回看。</span>
      <span v-else-if="running">航线已锁定，表内为原目标。本段微调不写回方案。</span>
      <span v-else-if="editable">保持轴首次切到指定值默认为 0，请逐轴核对。</span>
      <span v-else>选择航点查看详情，点击编辑航线后可修改。</span>
    </div>
    <slot/>
    <div class="row-menu" v-if="menu>=0 && menu<points.length" :style="{top:top+'px',left:left+'px'}" role="menu">
      <button :disabled="locked(menu)||locked(menu-1)" @click="change(menu,-1)"><Icon name="up"/>上移</button>
      <button :disabled="locked(menu)||menu===points.length-1" @click="change(menu,1)"><Icon name="down"/>下移</button>
      <button @click="insert(menu+1)"><Icon name="plus"/>在下方插入</button>
      <button @click="insert(menu+1,true)"><Icon name="copy"/>复制航点</button>
      <button class="danger" :disabled="locked(menu)||points.length===1" @click="remove(menu)"><Icon name="trash"/>删除航点</button>
    </div>
  </section>
</template>
<style scoped>
.queue{min-width:0}
.bar{padding-bottom:8px}
.count{font-size:12px;color:#245fda;background:#eaf1ff;min-width:24px;line-height:21px;border-radius:6px;text-align:center}
.frame-line{padding:0 19px 13px;display:flex;align-items:center;justify-content:space-between;color:var(--soft);font-size:12px}
.list{max-height:clamp(234px,34vh,425px);overflow:auto;scrollbar-width:thin}
table{table-layout:fixed;width:100%;border-collapse:separate;border-spacing:0;min-width:406px}
th{background:#f5f7fb;color:#687992;font-size:12px;font-weight:550;height:34px;border-block:1px solid #e7ecf3;position:sticky;top:0;z-index:1}
.index{width:54px}
.name{width:22%}
.more{width:40px}
td{height:48px;text-align:center;border-bottom:1px solid #ecf0f5;padding:4px 3px}
td:last-child{padding-right:8px}
.value{font-size:13px;overflow-wrap:anywhere;color:#29405f;line-height:1.35}
tr{transition:background .16s}
tr:hover{background:#f8faff}
tr.selected{background:#f0f5ff}
tr.now{background:#fff7e9}
tr.selected td:first-child{box-shadow:inset 3px 0 #366fea}
tr.now td:first-child{box-shadow:inset 3px 0 #ee9a31}
td input{font-size:13px;background:transparent;border:1px solid transparent;width:100%;min-width:0;padding:6px 0;text-align:center;border-radius:6px;color:#233954;font-weight:550;font-variant-numeric:tabular-nums;appearance:textfield;-moz-appearance:textfield}
td input::-webkit-inner-spin-button,td input::-webkit-outer-spin-button{appearance:none;margin:0}
td input:disabled{opacity:1;color:#687b93}
td input:not(:disabled):hover,tr.selected td input:not(:disabled){border-color:#dce4f1;background:white}
td input:not(:disabled):focus{border-color:#5381fe;outline:2px solid #dae8ff;background:white}
.axis-cell{display:flex;align-items:center;justify-content:center;position:relative;min-height:32px;border-radius:6px}
.axis-cell:not(.locked) input{padding-left:3px;padding-right:16px}
.axis-cell.held{color:#047d72;background:#e2f5f1;border:1px solid #c5ebe4;font-size:12px;font-weight:550}
.held:not(.locked) span{padding-right:13px}
.axis-cell svg{position:absolute;right:4px;color:#7186a5;pointer-events:none}
.axis-cell.held svg{color:#168376}
.axis-cell select{position:absolute;right:0;top:0;width:19px;height:100%;opacity:0;cursor:pointer;font-size:13px}
.axis-cell.held select{width:100%}
.axis-cell:has(select:focus-visible){outline:2px solid #5187fe}
.axis-cell:has(select:hover) svg{color:#1743a3;stroke-width:2.5}
.axis-cell.held:has(select:hover){background:#ceefe8}
.pin{display:inline-flex;height:24px;width:24px;border-radius:50%;align-items:center;justify-content:center;background:#edf3ff;color:#3067da;font-size:11px;font-weight:650}
.selected .pin{background:var(--blue);color:white}
.done .pin{background:#dcf4ef;color:#0c9578}
.now .pin{background:#df850c;color:white}
.queue-foot{font-size:12px;color:var(--soft);display:flex;align-items:center;gap:7px;padding:13px 18px}
.row-menu{position:fixed;z-index:20;width:165px;background:white;box-shadow:0 8px 32px #15366525;border:1px solid var(--line);border-radius:10px;display:grid;padding:5px}
.row-menu button{justify-content:flex-start;height:38px;font-size:13px;background:white;color:var(--ink);font-weight:500}
.row-menu button.danger{color:#d84141}
.row-menu button:hover{background:#f1f5fc}
@media(max-width:560px){
  .list table{min-width:314px}
  .index{width:38px}
  .more{width:30px}
  td{padding:3px 1px}
  td:last-child{padding-right:1px}
  td .icon{width:28px}
  td input{font-size:12px}
  .frame-line{padding-inline:12px;font-size:11px}
  .axis-cell svg{right:1px}
  .axis-cell:not(.locked) input{padding-right:12px;padding-left:0}
  .axis-cell select{width:14px}
}
</style>
