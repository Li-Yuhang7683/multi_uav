export const listenerCommand='listener vehicle_visual_odometry'
export const axes=['X','Y','Z'] as const
export type MountValues={
  X:number,Y:number,Z:number|null,rms:number,maximum:number,
  basis:'ground'|'height'|'none'
}
export type MountRecord=MountValues & {aircraft:string,sys:number,saved:string}

export function formatMetres(value:number){
  return (Math.abs(value)<0.0000005?0:value).toFixed(6)
}

function key(aircraft:string,sys:number){
  return 'multi-uav.mocap.v1.'+JSON.stringify([aircraft,sys])
}

export function readRecords(aircraft:string,sys:number):MountRecord[]{
  const raw=localStorage.getItem(key(aircraft,sys))
  if(raw===null)return []
  const records=JSON.parse(raw)
  if(!Array.isArray(records)||!records.every(r=>r&&r.aircraft===aircraft&&r.sys===sys&&
      typeof r.saved==='string'&&Number.isFinite(Date.parse(r.saved))&&
      [r.X,r.Y,r.rms,r.maximum].every(Number.isFinite)&&r.rms>=0&&r.maximum>=0&&
      ['ground','height','none'].includes(r.basis)&&
      (r.Z===null?r.basis==='none':Number.isFinite(r.Z)&&r.basis!=='none'))){
    throw Error('无效的标定记录')
  }
  return records
}

export function storeRecord(record:MountRecord){
  const records=[record,...readRecords(record.aircraft,record.sys)]
  localStorage.setItem(key(record.aircraft,record.sys),JSON.stringify(records))
  return records
}

export const heightBasis={ground:'重心离地高度减去原点离地高度',height:'另测相对高度',none:'未确定，请保留原值'}

export function recordText(r:MountRecord){
  return [
    'Multi-UAV  动捕安装位置标定 · 供 QGC 手动核对',
    r.aircraft+'    SYS '+r.sys+'    '+r.saved,
    '单位 m    机体系 FRD（前、右、下为正）',
    ...axes.filter(axis=>r[axis]!==null).map(axis=>'EKF2_EV_POS_'+axis+' = '+formatMetres(r[axis]!)),
    'Z 依据    '+heightBasis[r.basis],
    '水平残差 RMS '+(r.rms*1000).toFixed(2)+' mm    最大 '+(r.maximum*1000).toFixed(2)+' mm',
    ...(r.rms>Math.hypot(r.X,r.Y)+1e-9?['残差超过拟合偏移量，请重测。']:[]),
    '请核对飞机编号及系统 ID。本文件仅供查阅，未写入飞控。',''
  ].join('\r\n')
}
