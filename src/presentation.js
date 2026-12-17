import {harmonic} from '../riglab-physics/src/dynamic.js';
import {defaults,modes} from '../riglab-physics/src/vehicle.js';
import {valveConductance} from '../riglab-physics/src/valving.js';
export const config={...defaults,pipe:6,port:2,length:2};
export function playback(s,kind,mode,hz,amp=.005,opening=1){const road=(modes[mode]??[1,0,0,0]).map(x=>x*amp),r=harmonic(s,hz,road,kind,kind==='Concept 1'?valveConductance(s,opening):undefined,true),w=2*Math.PI*hz;const rows=Array.from({length:300},(_,i)=>{const t=i/50,c=Math.cos(w*t),v=Math.sin(w*t),q=r.phasors.map(([a,b])=>a*c-b*v);return {t,road:road.map(x=>x*c),wheel:q.slice(3),heave:q[0],roll:q[1],pitch:q[2]}});return {...r,rows,test:`${mode} · ${hz} Hz`,kind};}
