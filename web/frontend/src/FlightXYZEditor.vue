<script setup lang="ts">
import type {FlightXYZ, Point} from './workbench'
import type {FlightTuning} from './flightTuning'
import {validVisualSeconds} from './flightFields'
import {computed} from 'vue'
const props=defineProps<{xyz:FlightXYZ,point:Point,tuning?:FlightTuning}>()
// Do not strand a blank or invalid duration in a disabled field.
function timerSwitch(flag:'limit_wait'|'limit_duration',field:'wait_s'|'duration_s',fallback:number){
  let preset=validVisualSeconds(props.xyz[field])?props.xyz[field]:fallback
  return computed({
    get:()=>props.xyz[flag]===true,
    set:(enabled:boolean)=>{
      if(validVisualSeconds(props.xyz[field]))preset=props.xyz[field]
      else if(!enabled)props.xyz[field]=preset
      props.xyz[flag]=enabled
    }
  })
}
const customWait=timerSwitch('limit_wait','wait_s',60)
const customDuration=timerSwitch('limit_duration','duration_s',15)
const axes=['x','y','z'] as const
const labels=['X 右','Y 下','Z 光轴向前','Yaw']
const filled=computed(()=>props.xyz.camera_rpy_deg.every(Number.isFinite)&&
  props.xyz.camera_axes.some(Boolean)&&props.xyz.camera_axes.every((on,i)=>!on||Number.isFinite(props.xyz.target_mm[i])))
function invalidate(){
  props.xyz.verified=props.xyz.enabled=false
}
function setPolarity(i:number,event:Event){
  props.xyz.polarity[i]=Number((event.target as HTMLSelectElement).value)
  if(i===3)props.xyz.yaw_verified=false
  else invalidate()
}
function update(key:'target_mm'|'camera_rpy_deg',i:number,event:Event){
  const n=(event.target as HTMLInputElement).valueAsNumber
  props.xyz[key][i]=Number.isFinite(n)?n:null
  if(key==='camera_rpy_deg'||(!Number.isFinite(n)&&props.xyz.camera_axes[i]))invalidate()
}
function verify(event:Event){
  props.xyz.verified=(event.target as HTMLInputElement).checked
  if(!props.xyz.verified)props.xyz.enabled=false
}
</script>
<template>
  <div class="xyz">
    <h3>实机视觉时限</h3>
    <div class="inputs">
      <div>
        <label class="check"><input type="checkbox" v-model="customWait" aria-label="自定义首次等待时限">自定义首次等待时限</label>
        <label>等待有效 Tag · {{xyz.limit_wait?'秒':'不限时'}}
          <input type="number" step="any" min="0.000000001" :disabled="!xyz.limit_wait"
            v-model.number="xyz.wait_s" aria-label="等待有效 Tag 秒数">
        </label>
      </div>
      <div>
        <label class="check"><input type="checkbox" v-model="customDuration" aria-label="自定义闭环时限">自定义闭环时限</label>
        <label>视觉闭环持续时间 · {{xyz.limit_duration?'秒':'不限时'}}
          <input type="number" step="any" min="0.000000001" :disabled="!xyz.limit_duration"
            v-model.number="xyz.duration_s" aria-label="视觉闭环持续秒数">
        </label>
      </div>
    </div>
    <p>默认均不限时。灰色数字仅保留上次设置。勾选后填写正数秒，支持小数。首次等待从末点判稳起算，闭环只累计激活时间。连接后锁定，微调不续时，限时到期进入人工接管保持。</p>
    <p>丢标、帧超时或断连后冻结最后有效的 XYZ 和 Yaw 补偿，保留手动微调的目标。子机按原限速跟随补偿后的相对末点，等待不限时。该末点重新判稳后，目标 Tag 须连续提供至少 0.5 秒且不少于 3 帧合格新数据。恢复首帧仅初始化滤波，后续新帧沿用原补偿继续修正。</p>
    <h3>末点视觉 XYZ · {{xyz.enabled?'已启用':'关闭'}}</h3>
    <p>填写对接时希望板卡返回的读数。XYZ 为 tag_xyz_mm，Yaw 为 yaw_error_deg。目标 Yaw 和安装角按 360° 循环，保存时换算为 ±180° 内的等效方向。仅离线验证。</p>
    <div class="readings">
      <b>板卡测量轴</b><b>目标读数</b><b>极性</b>
      <template v-for="(label,i) in labels" :key="label">
        <label>
          <input v-if="i===3" type="checkbox" v-model="xyz.yaw_enabled">
          <input v-else type="checkbox" v-model="xyz.camera_axes[i]" @change="invalidate">
          {{label}}
        </label>
        <label>
          <input v-if="i===3" type="number" step="any" aria-label="视觉 Yaw 目标读数" v-model.number="xyz.yaw_target_deg">
          <input v-else type="number" step="any" :aria-label="'相机目标 '+label" placeholder="未设置"
            :value="xyz.target_mm[i]" @input="update('target_mm',i,$event)">
          {{i===3?'°':'mm'}}
        </label>
        <select :aria-label="'视觉 '+label+' 极性'" :value="xyz.polarity[i]" @change="setPolarity(i,$event)">
          <option value="1">+1</option><option value="-1">−1</option>
        </select>
      </template>
    </div>
    <p>+1 保留读数减目标的偏差，−1 将偏差反号，随后执行坐标换算和负反馈。已验证 Yaw 极性为 −1。极性接通地面遥测后锁定，闭环中仅可微调目标读数。</p>
    <label v-if="xyz.yaw_enabled&&xyz.polarity[3]===1" class="check">
      <input type="checkbox" v-model="xyz.yaw_verified">已实测确认 Yaw 极性变更为 +1，方向错误会放大偏差
    </label>
    <h3>相机相对母机安装角</h3>
    <p>此处是本方案唯一的相机安装角。零角度时镜头朝母机前方，画面上方朝机顶。正 Roll 为右翼下沉，正 Pitch 仰视，正 Yaw 向左。修改后须重新核对方向并启用 XYZ 闭环。</p>
    <div class="inputs">
      <label v-for="(label,i) in ['Roll','Pitch','Yaw']" :key="label">{{label}} / °
        <input type="number" step="any" :aria-label="'安装角 '+label" placeholder="未标定"
          :value="xyz.camera_rpy_deg[i]" @input="update('camera_rpy_deg',i,$event)">
      </label>
    </div>
    <h3>允许修正的母机运动轴</h3>
    <p>上表选择相机输入，下方限制子机运动。只做水平修正时关闭母机 Z。相机轴若只对应被禁用的运动轴，将不参与修正。</p>
    <div class="picks">
      <label v-for="(axis,i) in axes" :key="axis">
        <input v-if="point[axis]==='hold'" type="checkbox" disabled>
        <input v-else type="checkbox" v-model="xyz.axes[i]">
        {{['X 前','Y 左','Z 上'][i]}}{{point[axis]==='hold'?'（保持，不修正）':''}}
      </label>
    </div>
    <h3>视觉位置补偿与误差门限</h3>
    <div class="inputs">
      <label>最大累计补偿 / mm
        <input type="number" step="any" min="0" v-model.number="xyz.max_offset_mm" aria-label="最大累计补偿 mm">
      </label>
      <label>视觉误差门限 / mm
        <input type="number" step="any" min="0" v-model.number="xyz.max_error_mm" aria-label="视觉误差门限 mm">
      </label>
    </div>
    <p>最大累计补偿限制子机相对原航点的视觉修正距离，各轴合成计算。达到上限且误差仍大于 {{tuning?.xyz_tolerance_mm??3}} mm 时进入接管保持。</p>
    <p>视觉误差门限检查参与修正的合成误差。超过门限时不启动，闭环中超限则进入接管保持。会使误差超限的目标微调将被拒绝。</p>
    <p>两项均填正数，连接后锁定。请按现场可用净空设置。补偿合速度上限 {{tuning?.xyz_max_rate_mm_s??30}} mm/s，合成误差 ≤ {{tuning?.xyz_tolerance_mm??3}} mm 持续 {{tuning?.xyz_dwell_s??0.5}} s 显示达标。视觉位置闭环期间暂停手动航点微调。</p>
    <label class="check"><input type="checkbox" :checked="xyz.verified" @change="verify"
      :disabled="!filled">已实测核对板卡三轴方向、极性和安装角</label>
    <label class="check"><input type="checkbox" v-model="xyz.enabled" :disabled="!xyz.verified">启用末点视觉 XYZ 闭环</label>
  </div>
</template>
<style scoped>
h3:not(:first-child){border-top:1px solid var(--line);padding-top:16px;margin-top:18px}
p{font-size:13px;color:var(--soft);margin:6px 0 12px}
.picks,.picks label,.check{display:flex;align-items:center;gap:8px;flex-wrap:wrap}
.picks{gap:18px;margin:12px 0}
.check{padding:9px 0;font-weight:600}
.inputs .check{flex-direction:row;flex-wrap:nowrap;line-height:1.4}
.inputs .check input{min-height:0;padding:0;margin:0;flex-shrink:0}
input[type=checkbox]{width:17px;height:17px;accent-color:#205bd5}
.readings{display:grid;grid-template-columns:minmax(98px,1fr) minmax(96px,1.4fr) 68px;gap:9px 12px;align-items:center;font-size:13px}
.readings label{display:flex;align-items:center;gap:6px;min-width:0}
.readings input[type=number],select{border:1px solid var(--line);background:white;border-radius:7px;padding:8px 6px;min-width:0;width:100%}
@media(max-width:530px){.readings{gap:8px 4px;grid-template-columns:1fr 1fr 52px}}
</style>
