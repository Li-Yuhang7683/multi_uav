// Horizontal coordinates and heading share a frame. In FLU, +yaw turns left
// and body right at yaw=0 points toward -Y. In NED both signs reverse.
export type MocapFrame='WORLD_FLU'|'NED'
export type MountSample={yaw:number,x:number,y:number}
const mean=(v:number[])=>v.reduce((sum,n)=>sum+n,0)/v.length

/** Least squares for p_i = center + R(yaw_i) * [forward, side].
 * Centering observations AND rotation matrices eliminates the unknown pivot.
 * Inputs and outputs are in metres. Y output is positive to body right (FRD).
 */
export function fitMount(samples:MountSample[],frame:MocapFrame){
  if(samples.length!==4||!['WORLD_FLU','NED'].includes(frame)||
    samples.some(({yaw,x,y})=>![yaw,x,y].every(Number.isFinite)))
    throw Error('请完整填写四组航向和水平坐标。')
  const quadrants=samples.map(({yaw})=>((Math.round(yaw/90)%4)+4)%4)
  if(new Set(quadrants).size!==4)throw Error('请在 0°、90°、180°、270° 附近各测一次，避免重复航向。')
  const points=samples.map(({yaw,x,y})=>{
    const theta=(yaw%360)*Math.PI/180
    return {x,y,c:Math.cos(theta),s:Math.sin(theta)}
  })
  const mx=mean(points.map(p=>p.x)),my=mean(points.map(p=>p.y))
  const mc=mean(points.map(p=>p.c)),ms=mean(points.map(p=>p.s))
  let a=0,b=0,norm=0
  for(const p of points){
    const c=p.c-mc,s=p.s-ms,dx=p.x-mx,dy=p.y-my
    a+=c*dx+s*dy
    b+=c*dy-s*dx
    norm+=c*c+s*s
  }
  const forward=a/norm,side=b/norm,right=frame==='WORLD_FLU'?-side:side
  const cx=mx-mc*forward+ms*side,cy=my-ms*forward-mc*side
  const residuals=points.map(({x,y,c,s})=>Math.hypot(x-cx-c*forward+s*side,y-cy-s*forward-c*side))
  const rms=Math.sqrt(mean(residuals.map(r=>r*r)))
  if(![cx,cy,forward,right,rms].every(Number.isFinite))throw Error('坐标范围异常，请检查数值和单位。')
  return {forward,right,cx,cy,rms,residuals}
}
