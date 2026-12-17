import test from 'node:test';import assert from 'node:assert/strict';import {defaults,modes,modal} from './src/vehicle.js';import {concept1} from './src/concept1.js';import {conventional} from './src/conventional.js';import {response} from './src/frequency.js';import {chamberMatrix} from './src/concept2.js';
const near=(a,b,t=1e-6)=>assert.ok(Math.abs(a-b)<=t*Math.max(1,Math.abs(b)),`${a} != ${b}`);
test('nonlinear force derivative equals analytic matrix',()=>{const p=concept1(defaults),h=1e-7;for(let j=0;j<4;j++){const d=[0,0,0,0];d[j]=h;const a=p.force(d);d[j]=-h;const b=p.force(d);for(let i=0;i<4;i++)near((a[i]-b[i])/(2*h),p.K[i][j]);}});
test('symmetric geometry separates soft and stiff modes',()=>{const p=concept1({...defaults,rearRod:40});near(modal(p.K,modes.heave),modal(p.K,modes.warp));near(modal(p.K,modes.roll),modal(p.K,modes.pitch));assert.ok(modal(p.K,modes.roll)>modal(p.K,modes.heave)*10);});
test('blocked circuits stiffer in every tested mode',()=>{const p=concept1(defaults);for(const u of Object.values(modes))assert.ok(modal(p.locked,u)>=modal(p.K,u));});
test('conventional antiroll does not affect heave',()=>near(modal(conventional(defaults),modes.heave),modal(conventional({...defaults,frontArb:0,rearArb:0}),modes.heave)));
test('static frequency response follows road',()=>{const r=response({k:30000,c:2000,ms:335,mu:40,kt:220000,hz:0});near(r.body,1);near(r.wheel,1);});
test('generic gas matrix is symmetric',()=>{const k=chamberMatrix([{gradient:[1,-2],pressure:100,volume:2}],2);near(k[0][1],k[1][0]);near(k[0][0]*k[1][1],k[0][1]**2);});
