<script setup lang="ts">
import {computed} from 'vue'
const props=defineProps<{angle:number;tilt:number;ink:string;rotating:boolean;hex:boolean}>()
// Both drawings have a 40-unit centre-to-blade-tip radius before role scaling.
// Use smaller, non-overlapping rotors on the six-arm airframe.
const motors=computed(()=>{
  const count=props.hex?6:4, radius=props.hex?28:26
  return Array.from({length:count},(_,i)=>{
    const a=(i+(props.hex?0:.5))*2*Math.PI/count
    return {x:Math.cos(a)*radius,y:Math.sin(a)*radius}
  })
})
const arms=computed(()=>motors.value.map(p=>'M0 0L'+p.x+' '+p.y).join(''))
</script>

<template>
  <g class="aircraft" :data-rotors="motors.length">
    <g :transform="'translate(0 5) scale(1 '+tilt+') rotate('+angle+')'" stroke="#263951" stroke-linecap="round">
      <path :d="arms" stroke-width="6"/>
      <ellipse rx="10" ry="15" fill="#122844"/>
      <circle v-for="(p,i) in motors" :key="i" :cx="p.x" :cy="p.y" r="4.5" fill="#1b314a"/>
    </g>
    <g :transform="'scale(1 '+tilt+') rotate('+angle+')'">
      <path d="M0 -55 9 -37 0 -40 -9 -37Z" :fill="ink" stroke="white" stroke-width="2.4" stroke-linejoin="round"/>
      <path :d="arms" stroke="#384e68" stroke-width="6" stroke-linecap="round"/>
      <path :d="arms" stroke="#9eb0c6" stroke-width="2.3"/>
      <g v-for="(p,i) in motors" :key="i" class="rotor" :transform="'translate('+p.x+' '+p.y+') scale('+(hex?12/14:1)+')'">
        <circle r="14" :fill="ink" fill-opacity=".14" :stroke="ink" stroke-opacity=".65" stroke-width="1.1"/>
        <circle r="12" fill="white" fill-opacity=".44" stroke="#354f71" stroke-opacity=".32"/>
        <g :transform="'rotate('+(i%2?38:-34)+')'">
          <path d="M0 1C-5 4 -12 2 -12 0S-7 -2 0 -1C5 -4 12 -2 12 0S7 2 0 1" fill="#36506d" opacity=".8" :class="{turning:rotating,reverse:i%2}"/>
        </g>
        <circle r="3.6" fill="#162f49"/>
        <circle r="2.2" :fill="ink" stroke="white" stroke-width="1"/>
      </g>
      <path d="M-9 -10 -4 -16 4 -16 9 -10 8 10 5 15 -5 15 -8 10Z" fill="#243b58" stroke="#e8f3ff" stroke-width="1.5"/>
      <path d="M-7 -9 -3 -14 3 -14 7 -9 6 7 0 11 -6 7Z" :fill="ink"/>
      <path d="M0 -9 5 2 0 0 -5 2Z" fill="white"/>
      <path d="M-3 9H3" stroke="#d6e8ff" stroke-width="1.5"/>
    </g>
  </g>
</template>

<style scoped>
.turning{animation:spin .25s linear infinite}
.turning.reverse{animation-direction:reverse}
@keyframes spin{to{transform:rotate(360deg)}}
@media (prefers-reduced-motion:reduce){.turning{animation:none}}
</style>
