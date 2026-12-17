export const area = mm => Math.PI*(mm/1000)**2/4;
export const ATM=101325;
export function pressure(p0,v0,v,gamma=1.4){if(!(v>0&&v0>0&&p0>0&&gamma>0))throw Error('Invalid gas state');return p0*(v0/v)**gamma;}
export function gasStiffness(p,v,gamma=1.4){return gamma*p/v;}
export const zeros=n=>Array.from({length:n},()=>Array(n).fill(0));
export function addOuter(K,a,k){for(let i=0;i<a.length;i++)for(let j=0;j<a.length;j++)K[i][j]+=k*a[i]*a[j];return K;}
