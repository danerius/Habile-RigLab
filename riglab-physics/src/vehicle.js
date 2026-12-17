export const defaults={mass:1500,front:55,unsprung:40,wheelbase:2.7,track:1.6,frontBore:80,frontRod:40,rearBore:80,rearRod:36,frontUpper:.6,frontLower:.45,rearUpper:.6,rearLower:.45,pressure:30,gamma:1.4,frontSpring:35000,rearSpring:30000,frontMotion:.95,rearMotion:.9,frontArb:10000,rearArb:6000,frontCompression:1600,frontRebound:3200,rearCompression:1400,rearRebound:2800,tyre:220000};
export const modes={heave:[1,1,1,1],roll:[-1,1,-1,1],pitch:[1,1,-1,-1],warp:[1,-1,-1,1]};
export function modal(K,u){return u.reduce((sum,a,i)=>sum+a*K[i].reduce((v,b,j)=>v+b*u[j],0),0)/4;}
export function targetLoads(s){return [0,1,2,3].map(i=>(s.mass*(i<2?s.front:100-s.front)/200-s.unsprung)*9.81);}
