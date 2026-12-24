<script setup lang="ts">
import {computed,onMounted,onUnmounted,ref,watch} from 'vue'
import AircraftMarker from './AircraftMarker.vue'
import Icon from './Icon.vue'
import {fmt,ordinal,rad,previewTargets,type Point,type Pose,type Vehicle} from './workbench'

const props=defineProps<{
  leader:Pose; follower:Pose; leaderName:Vehicle; followerName:Vehicle; leaderLabel:string; followerLabel:string
  points:Point[]; targets:Pose[]; active:number; selected:number
  home:{leader:Pose;follower:Pose}
  running:boolean; airborne:boolean; paused:boolean; takeover:boolean; trail:Pose[]
  leaderAirborne?:boolean
}>()
const emit=defineEmits<{select:[number]}>()
const box=ref<HTMLElement>(), width=ref(760), height=ref(440)
const az=ref(38), el=ref(32), zoom=ref(1), panX=ref(0), panY=ref(0)
const view=ref('3D')
const viewNames=['3D','俯视','侧视']
const activePointers=new Map<number,{x:number,y:number}>()
let observer:ResizeObserver
onMounted(()=>{
  observer=new ResizeObserver(([entry])=>{
    width.value=Math.max(1,entry.contentRect.width)
    height.value=Math.max(1,entry.contentRect.height)
  })
  observer.observe(box.value!)
})
onUnmounted(()=>{observer.disconnect()})
function reset(name='3D'){
  view.value=name
  az.value=name==='3D'?38:0
  el.value=name==='俯视'?90:name==='侧视'?0:32
  zoom.value=1;panX.value=panY.value=0
  fit()
}
function magnify(f:number){zoom.value=Math.min(6,Math.max(.28,zoom.value*f))}
function down(e:PointerEvent){
  if(e.button!==0&&e.button!==2)return
  activePointers.set(e.pointerId,{x:e.clientX,y:e.clientY})
  ;(e.currentTarget as Element).setPointerCapture(e.pointerId)
}
function move(e:PointerEvent){
  const last=activePointers.get(e.pointerId)
  if(!last)return
  const dx=e.clientX-last.x,dy=e.clientY-last.y
  const otherFinger=[...activePointers].find(([id])=>id!==e.pointerId)?.[1]
  if(otherFinger){
    const old=Math.hypot(last.x-otherFinger.x,last.y-otherFinger.y)
    if(old>0)magnify(Math.hypot(e.clientX-otherFinger.x,e.clientY-otherFinger.y)/old)
  }else if(e.shiftKey || e.buttons===2){
    panX.value+=dx;panY.value+=dy
  }else{
    view.value='3D'
    az.value=(az.value-dx*.32)%360
    el.value=Math.min(90,Math.max(1,el.value+dy*.28))
  }
  activePointers.set(e.pointerId,{x:e.clientX,y:e.clientY})
}
function up(e:PointerEvent){activePointers.delete(e.pointerId)}

type XY={x:number,y:number}
type XYZ=XY&{z:number}
const targets=computed(()=>props.targets)
const frame=ref<XYZ[]>([])
function fit(){
  const {leader,follower}=props.home
  frame.value=[leader,follower,...previewTargets(leader,follower,props.points)]
  if(props.running){
    frame.value.push({...leader,z:0},{...follower,z:0},props.leader,props.follower,...targets.value)
  }
}
// Keep the grid still while the aircraft move. Reframe on explicit edits,
// a view reset, or when the formation would leave the default view.
watch(()=>JSON.stringify([props.running,props.home,props.points]),fit,{immediate:true})
// Orthographic projection after orbiting the camera about the WORLD_FLU Z axis.
const camera=computed(()=>{
  const a=az.value*rad,b=el.value*rad
  const c=Math.cos(a),s=Math.sin(a),u=Math.cos(b),v=Math.sin(b)
  function rotate(p:XYZ){
    const depth=-s*p.x+c*p.y
    return {x:c*p.x+s*p.y,y:-depth*v-p.z*u,depth:depth*u-p.z*v}
  }
  const coords=frame.value.flatMap(p=>[rotate(p),rotate({...p,z:p.z*.3})])
  const xs=coords.map(p=>p.x),ys=coords.map(p=>p.y)
  const l=Math.min(...xs),r=Math.max(...xs),t=Math.min(...ys),d=Math.max(...ys)
  const scale=zoom.value*Math.max(.0001,Math.min(
    Math.max(width.value-(width.value<480?114:166),50)/Math.max(1.4,r-l),
    Math.max(height.value-130,50)/Math.max(1.35,d-t)))
  const cx=width.value*.5+panX.value-(l+r)*scale/2
  const cy=height.value*.5+panY.value-(t+d)*scale/2-3
  function project(p:XYZ){
    const q=rotate(p)
    return {x:cx+q.x*scale,y:cy+q.y*scale,depth:q.depth}
  }
  return {rotate,project,scale,cx,cy,tilt:Math.max(.29,v)}
})
function project(p:XYZ){return camera.value.project(p)}
watch(targets,()=>{
  if(!props.running||zoom.value!==1||panX.value||panY.value)return
  if([props.leader,props.follower,...targets.value].map(project).some(
    p=>p.x<40||p.x>width.value-40||p.y<33||p.y>height.value-47))fit()
})
function xy(p:XY){return p.x+','+p.y}
function at(p:XY){return 'translate('+p.x+' '+p.y+')'}
const grid=computed(()=>{
  const {scale}=camera.value
  const step=Math.pow(2,Math.round(Math.log2(58/scale)))
  const sub=step/2, leader=props.leader
  const x=Math.round(leader.x/step)*step,y=Math.round(leader.y/step)*step
  const span=Math.ceil(Math.hypot(width.value,height.value)/scale/sub)+8
  const z=el.value===0?leader.y:0
  const paths=['','']
  for(let i=-span;i<=span;i++){
    const k=i*sub,limit=span*sub
    if(el.value===0){
      const left=project({x:x-limit,y:z,z:k}),right=project({x:x+limit,y:z,z:k})
      paths[i%2?1:0]+='M'+xy(left)+'L'+xy(right)+'M'+xy(project({x:x+k,y:z,z:-limit}))+'L'+xy(project({x:x+k,y:z,z:limit}))
    }else{
      paths[i%2?1:0]+='M'+xy(project({x:x-limit,y:y+k,z:0}))+'L'+xy(project({x:x+limit,y:y+k,z:0}))
      paths[i%2?1:0]+='M'+xy(project({x:x+k,y:y-limit,z:0}))+'L'+xy(project({x:x+k,y:y+limit,z:0}))
    }
  }
  return {paths,step}
})
const small=computed(()=>width.value<480)
const axis=computed(()=>({x:small.value?34:46,y:height.value-(small.value?31:42)}))
type Rect=XY&{w:number;h:number}
function reservations():Rect[]{
  return [{...axis.value,w:small.value?28:38,h:small.value?28:38},
    {x:109,y:29,w:96,h:15},{x:width.value-32,y:66,w:21,h:52}]
}
function place(pos:XY,w:number,h:number,offsets:number[][],taken:Rect[]){
  for(const [dx,dy] of offsets){
    const x=pos.x+dx,y=pos.y+dy
    if(x<w+2||y<h+2||x>width.value-w-2||y>height.value-h-2)continue
    if(taken.some(r=>Math.abs(x-r.x)<r.w+w&&Math.abs(y-r.y)<r.h+h))continue
    taken.push({x,y,w,h})
    return {x,y}
  }
  return pos
}
function nameplate(name:string){
  let text='',size=0
  for(const ch of name){
    size+=ch.charCodeAt(0)>127?13:8
    if(size>88){text+='…';break}
    text+=ch
  }
  const half=Math.max(48,26+size/2)
  return {text,half,space:half*(small.value ? .85 : 1)+2}
}
const planes=computed(()=>{
  const unit=Math.max(.47,Math.min(1,width.value/700,height.value/390))
  const flights=[
    {pose:props.leader,name:props.leaderName,alias:props.leaderLabel,ink:'#009c90',role:'母机',hex:true,scale:2*unit},
    {pose:props.follower,name:props.followerName,alias:props.followerLabel,ink:'#2863ed',role:'子机',hex:false,scale:unit}
  ].map(a=>({...a,plate:nameplate(a.alias||a.name),at:project(a.pose),foot:project({...a.pose,z:0}),
    w:46*a.scale,h:(44*camera.value.tilt+5)*a.scale})).sort((a,b)=>b.at.depth-a.at.depth)
  const taken=reservations()
  flights.forEach(p=>taken.push({...p.at,w:p.w,h:p.h}))
  return flights.map(p=>{
    const h=p.h,side=p.w+p.plate.space+2
    const offsets=[[0,h+15],[0,-h-15],[64,h+15],[-64,h+15],[64,-h-15],[-64,-h-15],[side,0],[-side,0],[0,h+56],[0,-h-56]]
    const label=place(p.at,p.plate.space,13,offsets,taken)
    return {...p,dx:label.x-p.at.x,dy:label.y-p.at.y,label}
  })
})
const markers=computed(()=>{
  // Reserve the aircraft and nameplates before placing point numbers.
  const taken=reservations()
  for(const a of planes.value)taken.push({...a.at,w:a.w,h:a.h},{...a.label,w:a.plate.space,h:14})
  return targets.value.map((p,i)=>{
    const pos=project(p), prev=i?project(targets.value[i-1]):null
    const foot=project({...p,z:0})
    const a=(p.yaw-az.value)*rad
    const angle=Math.atan2(-Math.sin(a)*camera.value.tilt,Math.cos(a))/rad
    const gap=small.value?54:69
    const offsets=[[0,0],[-40,0],[40,0],[-gap,0],[gap,0],[0,-40],[0,40]]
    for(const radius of [58,85,118,154]){
      for(let n=0;n<12;n++)offsets.push([Math.cos(n*Math.PI/6)*radius,Math.sin(n*Math.PI/6)*radius])
    }
    const label=place(pos,19,19,offsets,taken)
    const arrow=prev&&Math.hypot(prev.x-pos.x,prev.y-pos.y)>62?
      'translate('+((prev.x+pos.x)/2)+' '+((prev.y+pos.y)/2)+') rotate('+(Math.atan2(pos.y-prev.y,pos.x-prev.x)/rad)+')':''
    const color=i===props.active&&!props.takeover?'#dc760e':i<=props.active?'#059886':'#3769e7'
    return {i,pos,label,foot,angle,arrow,color}
  })
})
const axes=computed(()=>[
  {p:{x:1,y:0,z:0},label:'X',color:'#da6360'},
  {p:{x:0,y:1,z:0},label:'Y',color:'#109880'},
  {p:{x:0,y:0,z:1},label:'Z',color:'#336deb'}
].map(v=>({...v,q:camera.value.rotate(v.p)})).filter(({q})=>Math.hypot(q.x,q.y)>.2))
</script>
<template>
  <section class="panel scene">
    <div class="bar">
      <h2><Icon name="cube"/>三维航迹</h2>
      <div class="group">
        <div class="switch views">
          <button v-for="v in viewNames" :key="v" :class="{chosen:view===v}" @click="reset(v)">{{v}}</button>
        </div>
      </div>
    </div>
    <div ref="box" class="projection">
      <svg class="map" :viewBox="'0 0 '+width+' '+height" @pointerdown="down" @pointermove="move" @pointerup="up" @pointercancel="up" @lostpointercapture="up" @contextmenu.prevent @wheel.prevent="magnify(Math.exp(-$event.deltaY*.0012))" role="img" :aria-label="running?'两机实测位置、航向与三维相对航点':'实机方案预览，未连接遥测'">
        <defs>
          <radialGradient id="floor"><stop offset="0%" stop-color="#edf3fd"/><stop offset="100%" stop-color="#f8fafe"/></radialGradient>
          <radialGradient id="fade"><stop offset="40%" stop-color="white"/><stop offset="100%" stop-color="white" stop-opacity=".32"/></radialGradient>
          <mask id="soft"><rect width="100%" height="100%" fill="url(#fade)"/></mask>
          <radialGradient id="shadow"><stop offset="0%" stop-color="#203c73" stop-opacity=".23"/><stop offset="100%" stop-color="#203c73" stop-opacity="0"/></radialGradient>
        </defs>
        <rect width="100%" height="100%" fill="url(#floor)"/>
        <g mask="url(#soft)">
          <path :d="grid.paths[1]" fill="none" stroke="#dbe5f2" stroke-width=".8"/>
          <path :d="grid.paths[0]" fill="none" stroke="#c0d0e8" stroke-width="1"/>
          <polyline v-if="el!==0" :points="markers.map(m=>xy(m.foot)).join(' ')" fill="none" stroke="#bbcee8" stroke-width="2.5" stroke-dasharray="5 5"/>
          <g v-for="m in markers" :key="m.i">
            <line :x1="m.pos.x" :y1="m.pos.y" :x2="m.foot.x" :y2="m.foot.y" stroke="#839fcf" stroke-width="1.25" stroke-dasharray="3 5"/>
            <ellipse :cx="m.foot.x" :cy="m.foot.y" rx="6" :ry="6*camera.tilt" fill="#c3d7fa" stroke="#88aaf3"/>
          </g>
          <g v-for="a in planes" :key="a.role">
            <ellipse :cx="a.foot.x" :cy="a.foot.y" :rx="45*a.scale" :ry="36*camera.tilt*a.scale" fill="url(#shadow)"/>
            <line :x1="a.at.x" :y1="a.at.y" :x2="a.foot.x" :y2="a.foot.y" :stroke="a.ink" stroke-width="1.5" stroke-dasharray="3 4"/>
            <ellipse :cx="a.foot.x" :cy="a.foot.y" rx="18" :ry="18*camera.tilt" :stroke="a.ink" fill="none" opacity=".52"/>
          </g>
        </g>
        <polyline :points="trail.map(p=>xy(project(p))).join(' ')" fill="none" stroke="#13a596" stroke-width="2.6" stroke-linecap="round" opacity=".8"/>
        <polyline :points="markers.map(m=>xy(m.pos)).join(' ')" fill="none" stroke="white" stroke-width="6" stroke-linejoin="round"/>
        <polyline :points="markers.map(m=>xy(m.pos)).join(' ')" fill="none" stroke="#4c7aef" stroke-width="2.7" stroke-linejoin="round"/>
        <line v-if="!takeover&&markers[active]" :x1="project(follower).x" :y1="project(follower).y" :x2="markers[active].pos.x" :y2="markers[active].pos.y" stroke="#e48824" stroke-width="2.8" stroke-dasharray="6 5"/>
        <g v-for="m in markers" :key="'link'+m.i">
          <path v-if="m.arrow" :transform="m.arrow" d="M-5 -5 6 0 -5 5Z" fill="#3d70ed"/>
          <path :d="'M'+xy(m.pos)+'L'+xy(m.label)" :stroke="m.color" stroke-width="1.4" stroke-dasharray="4 3"/>
          <circle :cx="m.pos.x" :cy="m.pos.y" r="4.4" :fill="m.color"/>
        </g>
        <!-- Vertical legs can share a screen position in plan view. Draw all
             labels last so a following point never paints over a number. -->
        <g v-for="m in markers" :key="'pin'+m.i" :transform="at(m.label)" class="way-marker"
           @pointerdown.stop @click.stop="emit('select',m.i)">
            <title>{{ordinal(m.i)}} · {{points[m.i].name}} · WORLD_FLU ({{fmt(targets[m.i].x)}}, {{fmt(targets[m.i].y)}}, {{fmt(targets[m.i].z)}}) m · {{fmt(targets[m.i].yaw,1)}}°</title>
            <circle r="21" :fill="m.color" :opacity="selected===m.i||active===m.i ? .18 : 0"/>
            <path d="M12 -5 23 0 12 5Z" :transform="'rotate('+m.angle+')'" :fill="m.color" stroke="white" stroke-width="1.5"/>
            <circle r="14" :fill="selected===m.i||active===m.i?m.color:'white'" :stroke="selected===m.i||active===m.i?'white':m.color" stroke-width="2.2"/>
            <text text-anchor="middle" y="4" font-size="11" font-weight="750" :fill="selected===m.i||active===m.i?'white':m.color">{{ordinal(m.i)}}</text>
        </g>
        <g v-for="a in planes" :key="a.role" :transform="at(a.at)" pointer-events="none">
          <line v-if="a.dx" x1="0" y1="0" :x2="a.dx" :y2="a.dy" :stroke="a.ink" stroke-dasharray="2 2"/>
          <g :transform="'scale('+a.scale+')'" :data-airframe="a.name" :data-role="a.hex?'leader':'follower'">
            <AircraftMarker :hex="a.hex" :angle="90-a.pose.yaw+az" :tilt="camera.tilt" :ink="a.ink" :rotating="(a.hex?!!leaderAirborne:airborne)&&!paused"/>
          </g>
          <g :transform="'translate('+a.dx+' '+a.dy+') scale('+(small ? .85 : 1)+')'" pointer-events="auto">
            <title>{{[a.role,a.name,a.alias].filter(Boolean).join(' · ')}}</title>
            <rect :x="-a.plate.half" y="-12" :width="2*a.plate.half" height="24" rx="7" :fill="a.ink" stroke="white" stroke-width="1.5"/>
            <text text-anchor="middle" y="4" font-size="12" fill="white" font-weight="650">{{a.role}} · {{a.plate.text}}</text>
          </g>
        </g>
        <g :transform="at(axis)+(small?' scale(.72)':'')" pointer-events="none">
          <circle r="36" fill="#fff" opacity=".68"/>
          <g v-for="a in axes" :key="a.label">
            <line :x2="a.q.x*25" :y2="a.q.y*25" :stroke="a.color" stroke-width="2.1" stroke-linecap="round"/>
            <text :x="a.q.x*32" :y="a.q.y*32+4" text-anchor="middle" :fill="a.color" font-size="11" font-weight="750">{{a.label}}</text>
          </g>
        </g>
      </svg>
      <div class="map-note"><span class="status-dot" :class="{off:!running||paused}"></span>{{!running?'方案预览 · 未连接':paused?'最后快照':'实机遥测'}}<b>·</b> WORLD_FLU</div>
      <div class="tools">
        <button class="icon" title="放大" @click="magnify(1.18)"><Icon name="plus"/></button>
        <button class="icon" title="缩小" @click="magnify(1/1.18)"><Icon name="minus"/></button>
        <button class="icon" title="复位视角" @click="reset()"><Icon name="fit"/></button>
      </div>
      <span class="scale">主网格 {{Number(grid.step.toPrecision(3))}} m</span>
    </div>
    <footer>
      <div class="group legend">
        <span><i class="leader-dot"/>母机{{small?'':' · 六旋翼'}}</span>
        <span><i class="follower-dot"/>子机{{small?'':' · 四旋翼'}}</span>
        <span><i class="line"/>目标航线</span>
        <span v-if="running"><i class="line trail"/>实测轨迹</span>
      </div>
      <span class="gesture">拖动旋转 · 滚轮缩放 · 右键平移</span>
    </footer>
  </section>
</template>
<style scoped>
.scene{display:flex;flex-direction:column;overflow:hidden;min-height:402px;flex:1}
.views button{padding:5px 12px}
.projection{position:relative;flex:1;min-height:300px;background:#f6f9fd;border-block:1px solid #e4eaf3}
.map{position:absolute;inset:0;width:100%;height:100%;user-select:none;touch-action:none;cursor:grab}
.map:active{cursor:grabbing}
.way-marker{cursor:pointer}
.way-marker:hover{filter:drop-shadow(0 2px 3px #3469ed55)}
.tools{position:absolute;top:16px;right:14px;background:#fff;box-shadow:0 2px 8px #243f6710;border:1px solid #dae3ef;border-radius:9px;display:grid;padding:2px}
.tools .icon{width:31px;height:31px}
.tools button+button{border-top:1px solid #ecf0f6;border-radius:0}
.map-note,.scale{display:flex;align-items:center;gap:7px;position:absolute;color:#62738b;font-weight:500;font-size:11px;pointer-events:none}
.map-note{left:16px;top:16px;background:#ffffffdf;border:1px solid #dfe7f1;padding:5px 9px;border-radius:6px}
.map-note b{color:#a6b2c3}
.scale{bottom:14px;right:16px}
footer{display:flex;align-items:center;justify-content:space-between;padding:12px 18px;gap:8px;font-size:12px;color:#62728b}
.legend{gap:16px;flex-wrap:wrap}
.legend span{display:flex;gap:6px;align-items:center;white-space:nowrap}
.legend i{width:8px;height:8px;border-radius:50%}
.legend .line{width:19px;height:2px;background:#4278f1;border-radius:1px}
.legend .trail{background:#13a596}
.gesture{font-size:11px;color:#7d8ca1}
@media(max-width:1200px){.gesture{display:none}}
@media(max-width:560px){.views button{padding:5px 7px}.scene .bar{padding:10px}.legend{gap:10px}.scene{min-height:380px}}
</style>
