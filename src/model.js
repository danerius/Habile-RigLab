export const defaults={mass:1500,front:55,wheelbase:2.7,track:1.6,frontBore:80,frontRod:40,rearBore:80,rearRod:36,frontUpper:0.6,frontLower:0.45,rearUpper:0.6,rearLower:0.45,pressure:30,gamma:1.4};
export const area=d=>Math.PI*(d/1000)**2/4;
export function calculate(s){
 const f=area(s.frontBore),r=area(s.rearBore),fr=area(s.frontRod),rr=area(s.rearRod),fa=f-fr,ra=r-rr,p=s.pressure*1e5,pa=p+101325;
 if(!(fa>0&&ra>0&&s.pressure>0&&s.gamma>0&&[s.frontUpper,s.frontLower,s.rearUpper,s.rearLower].every(v=>v>0)))throw Error('Use positive chamber volumes and pressure; rods must be smaller than bores.');
 const v1=(s.frontUpper+s.rearLower)/1000,v2=(s.frontLower+s.rearUpper)/1000;
 const k1=s.gamma*pa/v1,k2=s.gamma*pa/v2;
 const mode=(a,b)=>2*(k1*(f*a-ra*b)**2+k2*(r*b-fa*a)**2);
 return {frontForce:p*fr,rearForce:p*rr,frontTarget:s.mass*9.81*s.front/200,rearTarget:s.mass*9.81*(100-s.front)/200,heave:mode(1,1),pitch:mode(1,-1),roll:mode(1,-1),warp:mode(1,1)};
}
