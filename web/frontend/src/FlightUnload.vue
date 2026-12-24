<script setup lang="ts">
import {ref,watch} from 'vue'
import type {Session} from './useFlight'

const props=defineProps<{run:Session,enabled:boolean,fresh:boolean}>()
const emit=defineEmits<{confirm:[review:string]}>()
const review=ref('')
const boardStates:Record<string,string>={
  WAIT_FINAL:'等待末点稳定到达',WAIT_SIGNAL:'等待有效的板卡卸力信号',BLOCKED:'接管或未授权，禁止自动卸力',
  WAIT_FALSE:'等待板卡复位为 false',WAIT_TRUE:'已收到 false，等待夹持',
  TIMING:'正在核对连续 true',REJECTED:'本次信号未执行，须重新收到 false 或人工核对'
}
const value=(n?:number|null)=>n==null?'—':n.toFixed(4)
watch(()=>[props.run.id,props.run.unload_review,props.enabled] as const,()=>{
  if(!props.enabled||review.value!==props.run.unload_review)review.value=''
})
function confirm(){
  const key=review.value
  review.value=''
  if(props.enabled&&key&&key===props.run.unload_review)emit('confirm',key)
}
</script>
<template>
  <section v-if="run.unload?.enabled&&(run.leader_mode==='ground'||run.leader_mode==='airborne_position')" class="runbar capture"
    :aria-label="run.leader_mode==='ground'?'地面母机抓取卸力':'空中母机抓取卸力'">
    <div>
      <h3>抓取后卸力 · {{run.unload.duration_s}} s · 保留 {{run.unload.remaining_pct}}%</h3>
      <p v-if="run.leader_mode==='airborne_position'">空中母机 · {{run.airborne_unload_authorized?'已单独授权':'等待起飞前单独授权'}} · 母机保持人工 Position。
        位移按母机实时航向换算，比较夹持前后子机相对母机的位置。</p>
      <template v-if="run.unload_status">
        <p>卸力触发方式 · {{run.unload_status.source==='board'?'板卡自动':'人工确认'}}</p>
        <p>{{fresh?'推力指令':'最后快照'}} · 起点 {{value(run.unload_status.initial)}} → 末端 {{value(run.unload_status.target)}}
          · 最近发出 {{value(run.unload_status.command)}} · {{run.unload_frame==='LEADER_FLU'?'相对母机位移':'夹持后世界位移'}} {{run.unload_status.displacement_m.toFixed(3)}} m</p>
        <progress aria-label="卸力指令进度" :max="run.unload.duration_s" :value="run.unload_status.elapsed_s"/>
        <p v-if="fresh&&run.phase==='UNLOAD_HOLD'&&!run.cancel_pending&&run.follower?.armed===true&&run.follower.mode==='OFFBOARD'">
          <strong v-if="run.follower.airborne===false">PX4 报告已落地，子机仍解锁。</strong>
          仍在发送末端推力指令。切换模式或失联后动力可能回升。网页中止不能代替手动 Kill。
        </p>
        <p v-else>进度只表示指令变化，无法确认承重或停桨。遥控器 Kill 由飞手独立控制。</p>
      </template>
      <template v-else>
        <p v-if="run.unload_mode==='auto'" role="status">
          板卡自动卸力 · {{run.auto_unload_authorized?'已授权':'等待起飞前单独授权'}}
          <template v-if="fresh">
            · 信号 {{run.child_power_off??'—'}}
            <template v-if="run.released">
              · {{boardStates[run.auto_unload_state??'']??'等待反馈'}}
              <template v-if="run.auto_unload_state==='TIMING'"> {{run.child_power_off_ms?.toFixed(0)}} / {{run.unload.auto_hold_ms}} ms</template>
            </template>
          </template>
        </p>
        <p v-if="!fresh">等待最新遥测，暂不可确认夹持。</p>
        <p v-else-if="run.capture?.pending" role="status">已提交，等待控制循环核验。请勿重复操作。</p>
        <p v-else-if="run.unload_issue">{{run.unload_issue}}</p>
        <p v-else-if="enabled">子机回报的推力指令 {{value(run.thrust_sample)}} · 仅在机械臂已锁稳、能够独立承重时确认。</p>
        <p v-if="run.capture?.result" role="status">{{run.capture.result}}</p>
        <p v-if="review" class="alert">确认后子机将退出定点、停止视觉修正并逐渐卸力，不能自动恢复。网页不执行 Kill。</p>
      </template>
    </div>
    <div v-if="!run.unload_status&&run.released" class="capture-actions">
      <button v-if="!review" type="button" class="secondary" :disabled="!enabled"
        @keydown="$event.repeat && $event.preventDefault()" @click="review=run.unload_review||''">核对夹持状态</button>
      <template v-else>
        <button type="button" class="secondary danger" :disabled="!enabled"
          @keydown="$event.repeat && $event.preventDefault()" @click="($event.detail||0)<2 && confirm()">确认已锁稳并开始卸力</button>
        <button type="button" class="secondary" @click="review=''">取消</button>
      </template>
    </div>
  </section>
</template>
<style scoped>
.capture{flex-wrap:wrap;gap:12px;font-variant-numeric:tabular-nums}
.capture-actions{display:flex;align-items:center;flex-wrap:wrap;gap:10px}
.capture progress{display:block;max-width:100%;width:360px;accent-color:var(--blue);margin:6px 0}
</style>
