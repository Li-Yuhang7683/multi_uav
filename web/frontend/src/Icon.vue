<script setup lang="ts">
defineProps<{name:string,size?:number}>()
const paths:Record<string,string>={
  route:'M5 5h12a3.5 3.5 0 0 1 0 7H7a3.5 3.5 0 0 0 0 7h12M7.5 5a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0M21.5 19a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0',
  sliders:'M3 6h4m4 0h10M3 12h10m4 0h4M3 18h5m4 0h9M7 4h4v4H7zM13 10h4v4h-4zM8 16h4v4H8z',
  heart:'M2 12h5l3-9 4 18 3-9h5',save:'M4 3h13l4 4v13H3V3zM7 3v6h9V3M7 20v-7h10v7',
  plus:'M5 12h14M12 5v14',minus:'M5 12h14',
  cube:'M12 2 3 7v10l9 5 9-5V7L12 2ZM3 7l9 5 9-5M12 12v10M7.5 4.5l9 5',
  reset:'M3 10a9 9 0 1 1 2 8M3 4v6h6',fit:'M4 9V4h5m6 0h5v5M4 15v5h5m6 0h5v-5M12 9v6M9 12h6',
  close:'m6 6 12 12M6 18 18 6',
  arrows:'M3 8h17l-4-4m5 12H4l4 4',up:'M5 15l7-7 7 7',down:'m5 9 7 7 7-7',right:'m9 5 7 7-7 7',
  dot:'M5 12h.01M12 12h.01M19 12h.01',check:'m4 12 5 5L20 6',info:'M12 11v5M12 7h.01M21 12a9 9 0 1 1-18 0 9 9 0 0 1 18 0',
  target:'M3 12h5m8 0h5M12 3v5m0 8v5M20 12a8 8 0 1 1-16 0 8 8 0 0 1 16 0',
  plane:'M12 3 3 21l9-5 9 5z',
  auto:'m14 2-11 12h8l-1 8 11-12h-8z',monitor:'M3 4h18v12H3zM12 16v4M8 20h8',
  drone:'m6 6 12 12M6 18 18 6M9 6A3 3 0 1 1 3 6 3 3 0 1 1 9 6M21 6a3 3 0 1 1-6 0 3 3 0 1 1 6 0M9 18a3 3 0 1 1-6 0 3 3 0 1 1 6 0M21 18a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
  copy:'M8 8h12v12H8zM4 16V4h12',trash:'M3 6h18M9 6V3h6v3m-10 0 1 15h12l1-15M10 10v7m4-7v7',
  gear:'M4 9 3 6l3-3 3 1 1-2h4l1 2 3-1 3 3-1 3 2 1v4l-2 1 1 3-3 3-3-1-1 2h-4l-1-2-3 1-3-3 1-3-2-1v-4zM16 12a4 4 0 1 1-8 0 4 4 0 0 1 8 0',
  layers:'M12 3 2 8l10 5 10-5zM2 12l10 5 10-5M2 16l10 5 10-5',
  compass:'m16 8-2.5 5.5L8 16l2.5-5.5zM21 12a9 9 0 1 1-18 0 9 9 0 0 1 18 0',
  export:'M3 15v5h18v-5M12 3v12m-5-5 5 5 5-5',import:'M3 15v5h18v-5M12 15V3m-5 5 5-5 5 5'
}
</script>
<template>
  <svg :width="size??18" :height="size??18" viewBox="0 0 24 24" fill="none" stroke="currentColor" :stroke-width="name==='dot'?3.4:1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">
    <template v-if="name==='hexacopter'">
      <g v-for="i in 6" :key="i" :transform="'rotate('+i*60+' 12 12)'">
        <path d="M12 12h6"/>
        <circle cx="20.2" cy="12" r="2.45"/>
      </g>
    </template>
    <path v-else :d="paths[name]"/>
  </svg>
</template>
