import {area,calculate} from './model.js';
export const extra={cg:.55,unsprung:40,tyre:220000,spring:30000,damper:2200,arb:8000,frontSpring:35000,rearSpring:30000,frontCompression:1600,frontRebound:3200,rearCompression:1400,rearRebound:2800,frontMotion:.95,rearMotion:.9,frontArb:10000,rearArb:6000,pipe:6,length:2,port:2,outer:55,v3:.2,oil:2500,stroke:150,limit:80,amp:30,freq:1,duration:6,targetRoll:0,targetPitch:0};
export const tests=['Heave','Pitch','Roll','Warp','Single wheel','Bump','Rough road','Step steering','Braking','Double lane change','Corner braking'];
export function simulate(s,kind='Concept 1',test='Heave'){
 if(kind!=='Conventional')calculate(s); const m=s.mass-4*s.unsprung;if(m<=0)throw Error('Unsprung mass exceeds vehicle mass');
 const L=s.wheelbase,T=s.track, x=[-T/2,T/2,-T/2,T/2],z=[L*(1-s.front/100),L*(1-s.front/100),-L*s.front/100,-L*s.front/100],I=m*T*T/5,J=m*L*L/5;
 const A=[0,1,2,3].map(i=>area(i<2?s.frontBore:s.rearBore)),B=A.map((a,i)=>a-area(i<2?s.frontRod:s.rearRod)),O=area(s.outer),P=s.pressure*1e5+101325,atm=101325;
 const U=A.map((_,i)=>(i<2?s.frontUpper:s.rearUpper)/1000),D=A.map((_,i)=>(i<2?s.frontLower:s.rearLower)/1000),V3=s.v3/1000;
 const dt=.0005, n=Math.ceil(s.duration/dt),q=Array(7).fill(0),v=q.slice(),stage=Array(4).fill(0),gas=Array(8).fill(0),rows=[];let acc2=0,load2=0,maxRoll=0,maxPitch=0,maxTravel=0,minLoad=Infinity,maxP=0,invalid=false;
 const base=A.map((a,i)=>m*9.81*(i<2?s.front:100-s.front)/200), staticF=A.map((a,i)=>(P-atm)*(a-B[i]));
 const bias=kind==='Conventional'?0:Math.max(...base.map((b,i)=>Math.abs(b-staticF[i])/b));
 for(let k=0;k<n;k++){let t=k*dt,w=Math.sin(2*Math.PI*s.freq*t),a=s.amp/1000, road=[0,0,0,0],ay=0,ax=0;let signs={Heave:[1,1,1,1],Pitch:[1,1,-1,-1],Roll:[1,-1,1,-1],Warp:[1,-1,-1,1],'Single wheel':[1,0,0,0]}[test];if(signs)road=signs.map(j=>j*a*w);if(test==='Bump')road=road.map((_,i)=>{let u=t-1-(i>=2?.4:0);return u>0&&u<.25?a*Math.sin(Math.PI*u/.25):0});if(test==='Rough road')road=road.map((_,i)=>a*(.6*Math.sin(13*t+i)+.4*Math.sin(37*t+i*2)));let ramp=Math.min(1,Math.max(0,(t-1)*4));if(['Step steering','Corner braking'].includes(test))ay=.7*9.81*ramp;if(test==='Double lane change')ay=.7*9.81*Math.sin(2*Math.PI*(t-1)/3)*ramp;if(['Braking','Corner braking'].includes(test))ax=-.8*9.81*ramp;
 let d=A.map((_,i)=>q[i+3]-q[0]-x[i]*q[1]-z[i]*q[2]),dv=A.map((_,i)=>v[i+3]-v[0]-x[i]*v[1]-z[i]*v[2]),F=[],p=[];
 if(kind==='Conventional'){F=conventionalForces(s,d,dv);}
 else {let inner=d.map((e,i)=>kind==='Concept 2'?e-stage[i]:e),vol=inner.flatMap((e,i)=>[U[i]-A[i]*e,D[i]+B[i]*e]);if(kind==='Concept 2')for(let i=0;i<4;i++)vol[2*i]=U[i]-A[i]*inner[i];
 if(vol.some(e=>e<=1e-6)){invalid=true;break;}
 p=vol.map((e,i)=>P*Math.pow(Math.max(.01,1+gas[i]/(i%2?D[i>>1]:U[i>>1]))*(i%2?D[i>>1]:U[i>>1])/e,s.gamma));
 const flowArea=area(Math.min(s.port,s.pipe)), resistance=1+s.length/Math.max(.1,s.pipe/6);
 if(kind==='Concept 1'){for(let i=0;i<4;i++){let j=2*(3-i)+1,h=2*i,dp=p[h]-p[j],flow=flowArea*.65*Math.sign(dp)*Math.sqrt(2*Math.abs(dp)/Math.max(1,P/287/293))/resistance;let g=Math.max(-.1*D[3-i],Math.min(.1*U[i],flow*dt));gas[h]-=g;gas[j]+=g;}F=A.map((a,i)=>a*(p[2*i]-atm)-B[i]*(p[2*i+1]-atm)-staticF[i]);}
 else { // idealised massless intermediate stage, isolated V1; V2 paired with partner V3, instantaneous pressure equalisation
 let pp=A.map((_,i)=>{let volume=vol[2*i+1]+V3-O*stage[3-i];if(volume<=1e-6)return NaN;return P*Math.pow((D[i]+V3)/volume,s.gamma)});if(pp.some(e=>!Number.isFinite(e))){invalid=true;break;} F=A.map((a,i)=>O*(pp[3-i]-P));for(let i=0;i<4;i++){let fi=A[i]*(p[2*i]-P)-B[i]*(pp[i]-P),speed=(fi-F[i])/s.oil;stage[i]+=dt*speed;F[i]+=s.oil*speed;}p.push(...pp);}
 maxP=Math.max(maxP,...p.map(e=>(e-atm)/1e5));}
 let loads=road.map((r,i)=>Math.max(0,base[i]+s.unsprung*9.81+s.tyre*(r-q[i+3]))),tf=loads.map((l,i)=>l-base[i]-s.unsprung*9.81);let ac=[F.reduce((a,b)=>a+b,0)/m,(F.reduce((a,b,i)=>a+b*x[i],0)+m*ay*s.cg)/I,(F.reduce((a,b,i)=>a+b*z[i],0)-m*ax*s.cg)/J,...F.map((f,i)=>(tf[i]-f)/s.unsprung)];for(let i=0;i<7;i++){v[i]+=ac[i]*dt;q[i]+=v[i]*dt;}if(q.some(e=>!Number.isFinite(e)||Math.abs(e)>5)){invalid=true;break;}acc2+=ac[0]**2;load2+=tf.reduce((a,b)=>a+b*b,0)/4;maxRoll=Math.max(maxRoll,Math.abs(q[1]));maxPitch=Math.max(maxPitch,Math.abs(q[2]));maxTravel=Math.max(maxTravel,...d.map(Math.abs));minLoad=Math.min(minLoad,...loads);if(k%40===0)rows.push({t,road,wheel:q.slice(3),heave:q[0],roll:q[1],pitch:q[2],acc:ac[0],loads,pressure:p.map(e=>(e-atm)/1e5)});}
 let count=Math.max(1,rows.length*40);return {kind,test,rows,invalid,bias,rms:Math.sqrt(acc2/count),loadRms:Math.sqrt(load2/count),roll:maxRoll*180/Math.PI,pitch:maxPitch*180/Math.PI,travel:maxTravel*1000,minLoad,maxP,finalRoll:q[1]*180/Math.PI,finalPitch:q[2]*180/Math.PI};
}

export function conventionalForces(s,d,dv){return d.map((e,i)=>{const a=i<2?'front':'rear',r=s[a+'Motion'];return r*r*(s[a+'Spring']*e+s[a+(dv[i]>=0?'Compression':'Rebound')]*dv[i])+s[a+'Arb']*(e-d[i^1]);});}
