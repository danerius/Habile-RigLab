import {zeros} from './pneumatics.js';
export function conventional(s){const K=zeros(4);for(let i=0;i<4;i++){const a=i<2?'front':'rear';K[i][i]=s[a+'Spring']*s[a+'Motion']**2+s[a+'Arb'];K[i][i^1]=-s[a+'Arb'];}return K;}
