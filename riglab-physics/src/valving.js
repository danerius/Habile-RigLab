import {conductance,harmonic,stiffness,solve,equilibrium} from './dynamic.js';
import {modes} from './vehicle.js';
export const openings={Comfort:1,Sport:.15};
// Illustrative variable effective port diameter; opening is area fraction.
export function valveConductance(s,opening){if(!Number.isFinite(opening)||opening<0||opening>1)throw Error('Opening outside [0,1]');return opening===0?0:conductance({...s,port:(s.port??2)*Math.sqrt(opening)});}
// Feed-forward supervisory policy, not a time-domain controller.
export function adaptiveOpening({ay=0,ax=0,roughness=0}={}){return Math.max(.15,Math.min(1,1-.85*Math.min(1,Math.hypot(ax,ay)/(.5*9.81))+.25*Math.max(0,roughness)));}
export function response(s,hz,mode,opening=1){return harmonic(s,hz,modes[mode]??[1,0,0,0],'Concept 1',valveConductance(s,opening));}
export function attitude(s){const K=stiffness(s,0,Infinity),L=s.wheelbase,T=s.track,m=s.mass-4*s.unsprung,H=Array.from({length:4},(_,i)=>[1,(i%2?1:-1)*T/2,i<2?L*(1-s.front/100):-L*s.front/100]);const A=Array.from({length:3},(_,i)=>Array.from({length:3},(_,j)=>[H.reduce((sum,r,k)=>sum+r[i]*H.reduce((v,t,l)=>v+K[k][l][0]*t[j],0),0),0]));const moment=m*9.81*(s.cg??.55);const roll=solve(A,[[0,0],[moment,0],[0,0]]),pitch=solve(A,[[0,0],[0,0],[moment,0]]);return {rollDegPerG:Math.abs(roll[1][0])*180/Math.PI,pitchDegPerG:Math.abs(pitch[2][0])*180/Math.PI,pressureBar:Math.max(...equilibrium(s).map(p=>(p-101325)/1e5))};}
