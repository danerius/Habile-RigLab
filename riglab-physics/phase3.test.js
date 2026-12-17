import test from 'node:test';import assert from 'node:assert/strict';import {nested,nestedStiffness,nestedFull} from './src/concept2.js';import {defaults,modes} from './src/vehicle.js';import {harmonic} from './src/dynamic.js';
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-7*Math.max(1,Math.abs(b)),`${a} != ${b}`);
test('nested static force balance',()=>{let n=nested(defaults);n.loads.forEach((f,i)=>{near(n.A[i]*n.p1[i]-n.B[i]*n.p2[i],f);near(n.O[i]*n.p2[3-i],f);});});
test('nested reciprocity and passive dissipation',()=>{for(let f of [0,.1,1,10,30]){let K=nestedStiffness(defaults,f);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let a=0;a<2;a++)near(K[i][j][a],K[j][i][a]);for(let u of [...Object.values(modes),[1,2,3,4]])for(let a of [0,1])assert.ok(u.reduce((v,x,i)=>v+x*K[i].reduce((z,y,j)=>z+y[a]*u[j],0),0)>=-1e-7);}});
test('locked circuits have no cross coupling',()=>{let K=nestedStiffness(defaults,1,0);for(let i=0;i<4;i++)for(let j=0;j<4;j++)if(i!==j)near(K[i][j][0],0);});
test('static heave follows road',()=>near(harmonic(defaults,0,modes.heave,'Concept 2').bodyToRoad,1));
test('finite nested sweep',()=>{for(let u of Object.values(modes))for(let f of [.1,1,3,10,30])assert.ok(Object.values(harmonic(defaults,f,u,'Concept 2')).every(Number.isFinite));});
