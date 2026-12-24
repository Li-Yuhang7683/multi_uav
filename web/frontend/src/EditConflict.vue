<script setup lang="ts">
import {computed,ref} from 'vue'
import {displayValue,fieldName,type Collision,type EditBase} from './planEdits'
import Icon from './Icon.vue'

const props=defineProps<{items:Collision[],latest:EditBase,original:string,current:string,disabled:boolean}>()
const emit=defineEmits<{resolve:[EditBase,boolean[]],discard:[],fork:[]}>()
const choices=ref<Array<boolean|undefined>>(Array(props.items.length).fill(undefined))
const complete=computed(()=>choices.value.every(v=>v!==undefined))
const confirming=ref(false)
</script>

<template>
  <section class="conflict-card" role="alert">
    <h2><Icon name="info"/>{{items.length?'同一参数有不同修改':'工作台已更新'}}</h2>
    <template v-if="items.length">
      <p>请选择每一项要保留的值。其他字段会自动合并，合并后仍需保存。</p>
      <div v-for="(item,i) in items" :key="i" class="conflict-row">
        <div><b>{{fieldName(item.path)}}</b><small>原值 {{displayValue(item.original)}}</small></div>
        <label v-for="mine in [true,false]" :key="String(mine)">
          <input type="radio" :name="'resolve-'+i" :value="mine" v-model="choices[i]" :disabled="disabled">
          <span>{{mine?'本页':'最新'}} <strong>{{displayValue(mine?item.value:item.remote)}}</strong></span>
        </label>
      </div>
    </template>
    <p v-else>本页「{{original}}」的草稿已保留。当前服务、方案或机组发生变化，请另存草稿或读取最新的「{{current}}」。</p>
    <div class="group">
      <button v-if="items.length" class="primary small" :disabled="disabled||!complete"
        @click="emit('resolve',latest,choices.map(Boolean))">合并到草稿</button>
      <button class="secondary small" :disabled="disabled" @click="emit('fork')">草稿另存为</button>
      <button v-if="!confirming" class="plain" :disabled="disabled" @click="confirming=true">读取最新方案</button>
      <template v-else>
        <button class="secondary small danger" :disabled="disabled" @click="emit('discard')">放弃本页修改并载入</button>
        <button class="plain" @click="confirming=false">取消</button>
      </template>
    </div>
  </section>
</template>

<style scoped>
.conflict-card{padding:16px 18px;border:1px solid #efce93;border-radius:12px;background:#fffbf2;color:#714413;
  margin-bottom:16px;overflow-wrap:anywhere;font-size:13px}
h2 svg{color:#b46a12}
p{margin:6px 0 12px}
.conflict-row{display:grid;grid-template-columns:1.1fr 1fr 1fr;gap:12px;margin:9px 0}
.conflict-row>div,small,label{min-width:0;max-height:110px;overflow:auto}
small{display:block;font-size:12px;color:#886642}
label{cursor:pointer;background:white;border:1px solid #e3d7c5;padding:9px;border-radius:8px;display:flex;align-items:flex-start;gap:6px}
label:has(:checked){background:#edf4ff;border-color:#87acfa;color:#1656c2}
input{accent-color:var(--blue);flex-shrink:0}
.group{flex-wrap:wrap;margin-top:12px}
@media(max-width:680px){
  .conflict-card{padding:12px}
  .conflict-row{grid-template-columns:repeat(2,minmax(0,1fr));gap:6px}
  .conflict-row>div{grid-column:1/-1}
  .group{gap:5px}
}
</style>
