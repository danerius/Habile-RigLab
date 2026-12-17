// Generic helper retained from phase 1; idealised nested topology follows below.
import {zeros,addOuter,gasStiffness} from './pneumatics.js';
// Generic conservative gas stiffness for explicitly supplied chamber geometry.
export function chamberMatrix(chambers,n){const K=zeros(n);for(const {gradient,pressure,volume,gamma=1.4} of chambers){if(gradient.length!==n||!(pressure>0&&volume>0&&gamma>0))throw Error('Invalid chamber');addOuter(K,gradient,gasStiffness(pressure,volume,gamma));}return K;}

// Ideal series stage: d = total compression, y = outer compression.
// V1=U-A(d-y), V2=D+B(d-y), V3=W-O*y. Gauge forces at equilibrium.
import {area,ATM} from './pneumatics.js';
import {targetLoads} from './vehicle.js';
import {geometry,conductance,solve} from './dynamic.js';
export function nested(s){const {A,B,U,D}=geometry(s),loads=targetLoads(s),O=A.map((_,i)=>area(s[i<2?'frontOuter':'rearOuter']??s.outer??55)),W=A.map((_,i)=>(s[i<2?'frontV3':'rearV3']??s.v3??.2)/1000),oil=s.oil??2500;if([...O,...W,...loads,oil].some(x=>!(x>0)))throw Error('Invalid nested geometry');const p2=O.map((_,i)=>loads[3-i]/O[3-i]),p1=A.map((a,i)=>(loads[i]+B[i]*p2[i])/a);const vector=(i,d,y)=>Array.from({length:8},(_,j)=>j===i?d:j===i+4?y:0);return {A,B,U,D,O,W,oil,p1,p2,loads, circuits:A.map((a,i)=>({a:vector(i,-B[i],B[i]),b:vector(3-i,0,O[3-i]),v:D[i],w:W[3-i],p:p2[i]+ATM})),sealed:A.map((a,i)=>({a:vector(i,a,-a),v:U[i],p:p1[i]+ATM}))};}
export function nestedFull(s,hz,G=conductance(s)){if(!(hz>=0&&G>=0))throw Error('Invalid frequency or flow');const n=nested(s),w=2*Math.PI*hz,K=Array.from({length:8},()=>Array.from({length:8},()=>[0,0]));for(const c of n.sealed)for(let i=0;i<8;i++)for(let j=0;j<8;j++)K[i][j][0]+=s.gamma*c.p/c.v*c.a[i]*c.a[j];for(const c of n.circuits){const u=c.v/(s.gamma*c.p),v=c.w/(s.gamma*c.p),t=G===0?Infinity:G===Infinity?0:w*u*v/(G*(u+v)),h= t===Infinity?[1,0]:t>1?[1/(1+1/t**2),(1/t)/(1+1/t**2)]:[t*t/(1+t*t),t/(1+t*t)];for(let i=0;i<8;i++)for(let j=0;j<8;j++){const lo=(c.a[i]+c.b[i])*(c.a[j]+c.b[j])/(u+v),hi=c.a[i]*c.a[j]/u+c.b[i]*c.b[j]/v;K[i][j][0]+=lo+h[0]*(hi-lo);K[i][j][1]+=h[1]*(hi-lo);}}for(let i=4;i<8;i++)K[i][i][1]+=w*n.oil;return K;}
// Massless stage equilibrium: Kyd*d + Kyy*y=0; Schur complement.
export function nestedStiffness(s,hz,G){const K=nestedFull(s,hz,G),Y=K.slice(4).map(r=>r.slice(4)),R=Array.from({length:4},()=>Array(4));for(let j=0;j<4;j++){const y=solve(Y,K.slice(4).map(r=>r[j].map(x=>-x)));for(let i=0;i<4;i++){let [a,b]=K[i][j];for(let k=0;k<4;k++){const [c,d]=K[i][k+4],[e,f]=y[k];a+=c*e-d*f;b+=c*f+d*e;}R[i][j]=[a,b];}}return R;}
