<script setup lang="ts">
import {computed} from 'vue'

import type {Vision} from './visionSource'

const props=defineProps<{vision?:Vision|null,statusLabel?:string}>()
const reading=computed(()=>props.vision?.target??props.vision?.diagnostic_target)
</script>

<template>
  <section class="panel vision-source" aria-label="视觉微调数据源">
    <div class="panel-head">
      <h2>视觉微调数据源</h2>
      <span role="status" :class="['pill',vision?.usable?'green':'amber']">{{statusLabel??(vision?.usable?'有效':vision?.reason??'NOT_CONNECTED')}}</span>
    </div>
    <p class="subtle">母机相机 · 子机底部 Tag · OpenCV 相机坐标系</p>
    <div class="metrics">
      <div v-for="(name,i) in ['X 右','Y 下','Z 前']" :key="name"><small>{{name}} / mm</small><strong>{{reading?.tag_xyz_mm[i]?.toFixed(2)??'—'}}</strong></div>
      <div><small>Yaw Error / °</small><strong>{{reading?.yaw_error_deg?.toFixed(2)??'—'}}</strong></div>
    </div>
    <div v-if="vision?.reason==='UNVERIFIED_CAPTURE_TIME'" class="notice">采集时间未确认。数据仅供诊断，禁止用于视觉补偿。</div>
    <p v-if="vision?.timing_mode==='RECEIPT'" class="subtle">原协议按本机接收时间和相对积压判定，无法测出从首帧开始的固定延迟。</p>
    <div class="detail">
      <span>Tag ID {{reading?.tag_id??'—'}}</span>
      <span v-if="reading">帧号 {{reading.frame_id}}</span>
      <span v-if="vision?.timing_mode==='RECEIPT'">相对积压 {{vision.backlog_ms?.toFixed(2)??'—'}} ms</span>
      <span v-else>总帧龄上限 {{vision?.age_ms??'—'}} ms</span>
      <span>本机等待 {{vision?.rx_age_ms?.toFixed(2)??'—'}} ms</span>
      <span v-if="vision?.rx_age_ms!=null&&vision.backlog_ms!=null">等待加积压 {{(vision.rx_age_ms+vision.backlog_ms).toFixed(2)}} ms</span>
      <span v-if="vision?.receipt_gap_ms!=null">相邻间隔 {{vision.receipt_gap_ms.toFixed(2)}} ms</span>
      <span>Yaw OK {{reading?.yaw_ok??'—'}}</span>
      <span>板卡卸力信号 {{vision?.child_power_off??'—'}} · 仅预览</span>
    </div>
    <slot/>
  </section>
</template>

<style scoped>
.vision-source{display:grid;gap:13px;padding:18px}
.panel-head{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap}
.pill{font-size:11px;font-weight:600;border-radius:5px;padding:5px 8px;white-space:nowrap}
.green{background:#d9f5e7;color:#166534}
.amber{background:#fff0cc;color:#985300}
.subtle{font-size:12px;color:#64748b}
.metrics{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:8px}
.metrics div{background:#f4f7fa;padding:12px;border-radius:6px;display:grid;gap:5px}
.metrics small{color:#64748b;font-size:11px}
.metrics strong{font-size:19px;font-variant-numeric:tabular-nums}
.detail{display:flex;gap:6px 14px;flex-wrap:wrap;font-size:12px;color:#475467}
@media(max-width:850px){.metrics{grid-template-columns:repeat(2,minmax(0,1fr))}}
@media(max-width:580px){.vision-source{padding:13px}}
</style>
