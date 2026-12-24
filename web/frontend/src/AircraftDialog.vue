<script setup lang="ts">
import {computed,onMounted,ref} from 'vue'
import AircraftFields from './AircraftFields.vue'
import Icon from './Icon.vue'
import {applyAircraft,editAircraft,selected} from './aircraft'
import {checkAircraft,roleName,roles,type Profile} from './workbench'

const props=defineProps<{profile:Profile;original?:string;locked:boolean;stale:boolean}>()
const emit=defineEmits<{close:[]}>()
const dialog=ref<HTMLDialogElement>()
const draft=ref(editAircraft(props.profile,props.original))
const submitted=ref(false)
const current=computed(()=>!!props.original&&selected(props.profile,props.original))
const changingRole=computed(()=>current.value&&props.profile[draft.value.aircraft.role]!==props.original)
const problem=computed(()=>checkAircraft(props.profile,draft.value.id,draft.value.aircraft,props.original))
const replacement=computed(()=>props.profile[draft.value.aircraft.role])
function close(){
  // Clear the parent's edit session immediately. A native close event is
  // queued and could otherwise dismiss a newly opened aircraft editor.
  dialog.value?.close()
  emit('close')
}
function apply(){
  if(props.locked)return
  submitted.value=true
  if(!applyAircraft(props.profile,draft.value))close()
}
onMounted(()=>dialog.value?.showModal())
</script>

<template>
  <dialog ref="dialog" class="aircraft-dialog" aria-labelledby="aircraft-title" @cancel.prevent="close">
    <form @submit.prevent="apply" novalidate autocomplete="off">
      <div class="bar">
        <h2 id="aircraft-title"><Icon :name="draft.aircraft.role==='leader'?'hexacopter':'drone'" :size="21"/>{{original?'编辑飞机':'新建飞机'}}</h2>
        <button type="button" class="icon" aria-label="关闭" @click="close"><Icon name="close"/></button>
      </div>
      <div class="editor">
        <fieldset :disabled="locked" class="inputs basics">
          <label>飞机编号<input name="aircraft_id" v-model.trim="draft.id" maxlength="64" placeholder="例如 body_6" autofocus></label>
          <label>显示名称（选填）<input name="label" v-model.trim="draft.aircraft.label" maxlength="32" placeholder="可填写中文名称"></label>
          <label>飞机角色<select name="role" v-model="draft.aircraft.role">
            <option v-for="role in roles" :value="role" :key="role">{{roleName[role]}}</option>
          </select></label>
        </fieldset>
        <div class="assignment">
          <label class="toggle">启用<input type="checkbox" v-model="draft.aircraft.enabled" :disabled="locked" name="enabled"><i/></label>
          <label v-if="!current" class="use">
            <input type="checkbox" name="assign" :checked="draft.assign&&draft.aircraft.enabled" :disabled="locked||!draft.aircraft.enabled"
              @change="draft.assign=($event.target as HTMLInputElement).checked">用于本次任务
          </label>
          <span v-if="changingRole">将与 {{replacement}} 交换角色。</span>
          <span v-else-if="current">本次{{roleName[draft.aircraft.role]}}{{draft.aircraft.enabled?'':'已停用，启动前请重新启用或换机'}}。</span>
          <span v-else-if="draft.assign&&draft.aircraft.enabled">原{{roleName[draft.aircraft.role]}} {{replacement}} 将保留为备用。</span>
          <span v-else>保留为备用飞机，不改变当前配对。</span>
        </div>
        <AircraftFields :aircraft="draft.aircraft" :aircraft-id="draft.id" :locked="locked"/>
      </div>
      <div class="dialog-actions">
        <p v-if="submitted&&problem" class="problem" role="alert">{{problem}}</p>
        <p v-else-if="stale" class="problem" role="status">其他页面已更新方案。应用后请核对草稿。</p>
        <p v-else class="hint">修改先写入草稿，点击“保存方案”后保留。</p>
        <button type="button" class="secondary" @click="close">取消</button>
        <button type="submit" class="primary" :disabled="locked">{{original?'应用修改':'创建飞机'}}</button>
      </div>
    </form>
  </dialog>
</template>

<style scoped>
.aircraft-dialog{max-width:min(700px,95vw);max-height:94dvh}
form{display:flex;flex-direction:column;max-height:94dvh}
.editor{overflow-y:auto;overscroll-behavior:contain;padding:16px 21px}
.basics{grid-template-columns:1fr 1.1fr .75fr}
.assignment{display:flex;gap:7px 17px;align-items:center;flex-wrap:wrap;font-size:12px;padding:12px;margin:13px 0;background:#f1f6ff;border-radius:8px}
.assignment span,.problem{overflow-wrap:anywhere}
.assignment span{color:#526986}
.use{display:flex;align-items:center;gap:6px;font-size:13px;cursor:pointer}
.use input{margin:0;accent-color:var(--blue)}
.dialog-actions{align-items:center}
.dialog-actions p{margin-right:auto}
.problem{font-size:13px;color:#b53937}
@media(max-width:560px){
  .basics{grid-template-columns:repeat(2,minmax(0,1fr))}
  .basics label:last-child{grid-column:1/-1}
  .editor,.dialog-actions{padding:12px 14px}
  .dialog-actions{flex-wrap:wrap}
  .dialog-actions p{width:100%}
}
</style>
