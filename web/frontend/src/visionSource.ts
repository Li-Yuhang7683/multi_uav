type StreamTiming={timing_mode:'RECEIPT'|'CAPTURE'|null,age_ms:number|null,rx_age_ms:number|null,backlog_ms:number|null,receipt_gap_ms?:number|null}
type VisionTarget={frame_id:number,tag_id:number,stamp_ns:number,tag_xyz_mm:number[],arm_yaw_deg:number,aircraft_yaw_deg:number,yaw_error_deg:number,yaw_ok:boolean}
export type Vision=StreamTiming & {connected:boolean,usable:boolean,reason:string,target:VisionTarget|null,diagnostic_target?:VisionTarget|null,child_power_off?:boolean|null}
export type VisionPreview={
  id:string,active:boolean,stopping:boolean,address:string,max_age_ms:number,max_rx_ms?:number,max_gap_ms?:number,idle_s:number,data:Vision|null
}

// Subtract the whole local HTTP round trip. A stalled status request must
// never leave the last camera reading displayed as current.
export function displayLifetime(preview:VisionPreview,roundTripMs:number){
  const s=preview.data
  if(!s?.connected||s.rx_age_ms==null)return 0
  const age=Math.max(s.age_ms??0,s.rx_age_ms+(s.backlog_ms??0))
  const rxLeft=(preview.max_rx_ms??preview.max_age_ms)-s.rx_age_ms
  return Math.max(0,Math.min(rxLeft,preview.max_age_ms-age)-Math.max(0,roundTripMs))
}
