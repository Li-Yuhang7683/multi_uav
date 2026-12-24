<script setup lang="ts">
import {computed} from 'vue'
import Icon from './Icon.vue'
import Scene3D from './Scene3D.vue'
import PointQueue from './PointQueue.vue'
import {distance,fmt,roles,roleName,type Point,type Pose} from './workbench'

type Pair={leader:Pose,follower:Pose}
const props=defineProps<{
  home:Pair,pose:Pair,leaderName:string,followerName:string,leaderLabel:string,followerLabel:string,
  points:Point[],targets:Pose[],trail:Pose[],
  active:number,selected:number,editable:boolean,running:boolean,airborne:boolean,leaderAirborne?:boolean,paused:boolean,
  takeover:boolean
}>()
defineEmits<{select:[index:number]}>()
const pair=computed(()=>roles.map(role=>({
  id:role==='leader'?props.leaderName:props.followerName,
  label:role==='leader'?props.leaderLabel:props.followerLabel,
  role:roleName[role],pose:props.pose[role]
})))
</script>

<template>
  <div class="dashboard">
    <div class="visual-column">
      <Scene3D :home="home" :leader="pose.leader" :follower="pose.follower" :leader-name="leaderName"
        :follower-name="followerName" :leader-label="leaderLabel" :follower-label="followerLabel"
        :points="points" :targets="targets" :active="active" :selected="selected"
        :running="running" :airborne="airborne" :leader-airborne="leaderAirborne" :paused="paused" :takeover="takeover" :trail="trail"
        @select="$emit('select',$event)"/>
      <slot v-if="!running" name="vision-source"/>
      <section v-else class="panel telemetry">
        <div class="bar">
          <h2><Icon name="heart"/>{{paused?'最后位姿快照':'双机实测位姿'}}</h2>
          <div class="group">
            <span class="hint">空间距离 <b class="distance">{{fmt(distance(pose.leader,pose.follower))}} m</b></span>
          </div>
        </div>
        <div class="telegrid">
          <div class="tele-head"><span>WORLD_FLU</span><span>X / m</span><span>Y / m</span><span>Z / m</span><span>Yaw / °</span></div>
          <div v-for="(a,i) in pair" :key="a.role" class="tele-row">
            <div class="identity" :class="i?'child':'mother'" :title="[a.role,a.id,a.label].filter(Boolean).join(' · ')">
              <Icon :name="i?'drone':'hexacopter'" :size="19"/><b>{{a.role}}</b><span>{{a.id}}</span>
            </div>
            <span>{{fmt(a.pose.x,3)}}</span><span>{{fmt(a.pose.y,3)}}</span><span>{{fmt(a.pose.z,3)}}</span>
            <span class="yaw-read"><Icon name="plane" :size="14" :style="{transform:'rotate('+(90-a.pose.yaw)+'deg)'}"/>{{fmt(a.pose.yaw,1)}}</span>
          </div>
        </div>
        <slot name="telemetry"/>
      </section>
    </div>
    <div class="settings-column">
      <slot name="controls"/>
      <PointQueue :points="points" :selected="selected" :active="active" :editable="editable"
        :takeover="!!takeover" :running="running" @select="$emit('select',$event)">
        <slot name="queue"/>
      </PointQueue>
      <slot/>
    </div>
  </div>
</template>
