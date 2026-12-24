<script setup lang="ts">
import MocapMount from './MocapMount.vue'
import type {Aircraft} from './workbench'

defineProps<{aircraft:Aircraft;aircraftId:string;locked:boolean}>()
const network=[['sys_id','系统 ID',255],['comp_id','组件 ID',255],['local_port','电脑本地端口',65535],['remote_port','飞机远端端口',65535]] as const
</script>

<template>
  <fieldset :disabled="locked">
    <div class="inputs network">
      <label class="ip">飞机 IPv4 地址<input v-model.trim="aircraft.ip" autocomplete="off" placeholder="填写飞机 IP" name="ip"></label>
      <label v-for="[k,title,max] in network" :key="k">{{title}}<input :name="k" type="number" min="1" :max="max" v-model.number="aircraft[k]"></label>
    </div>
    <MocapMount :aircraft-id="aircraftId" :sys-id="aircraft.sys_id" :key="aircraftId+'@'+aircraft.sys_id"/>
  </fieldset>
</template>

<style scoped>
.network{grid-template-columns:repeat(4,minmax(0,1fr))}
.ip{grid-column:1/-1}
@media(max-width:560px){.network{grid-template-columns:repeat(2,minmax(0,1fr))}}
</style>
