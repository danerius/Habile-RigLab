// Symmetric pure-mode quarter-car reference only. Complex harmonic solution.
const add=(a,b)=>[a[0]+b[0],a[1]+b[1]],mul=(a,b)=>[a[0]*b[0]-a[1]*b[1],a[0]*b[1]+a[1]*b[0]],sub=(a,b)=>add(a,[-b[0],-b[1]]),abs=a=>Math.hypot(...a);
export function response({k,c,ms,mu,kt,hz}){const w=2*Math.PI*hz,S=[k,w*c],A=sub(S,[ms*w*w,0]),B=add(S,[kt-mu*w*w,0]),det=sub(mul(A,B),mul(S,S));const body=abs(mul(S,[kt,0]))/abs(det),wheel=abs(mul(A,[kt,0]))/abs(det);return {body,wheel,bodyToWheel:body/wheel,accelerationPerRoad:w*w*body};}
