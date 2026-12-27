// Simplified per-phase induction motor model (1.5 kW class, 4-pole, 380 V, 50 Hz, star). Teaching values, linear magnetics.
const M={Vn:380,fn:50,p:2,R1:4.6,R2:3.6,X1:5.2,X2:5.2,Xm:130};
const CELL={gear:30,drum:0.08,pitch:0.5,target:4}; // gearbox ratio, drum diameter m, part spacing m, seconds per part
function lineVoltage(f,mode,boost){
  if(mode==='fixed') return M.Vn;
  const b=boost?0.07:0;
  return Math.min(M.Vn, M.Vn*(b+(1-b)*f/M.fn));
}
function torque(f,V,n){ // f in Hz, V line volts, n rotor rpm
  const ns=60*f/M.p, s=(ns-n)/ns; if(s<=0) return 0;
  const k=f/M.fn, X1=M.X1*k, X2=M.X2*k, Xm=M.Xm*k, vp=V/Math.sqrt(3);
  const d=M.R1*M.R1+(X1+Xm)*(X1+Xm);
  const Vth2=vp*vp*Xm*Xm/d, Rth=M.R1*Xm*Xm/d, Xth=Xm*(M.R1*M.R1+X1*(X1+Xm))/d;
  const ws=2*Math.PI*ns/60, r=M.R2/s;
  return 3/ws*Vth2*r/((Rth+r)*(Rth+r)+(Xth+X2)*(Xth+X2));
}
function current(f,V,n){
  const ns=60*f/M.p, s=Math.max(1e-6,(ns-n)/ns), k=f/M.fn;
  const a=M.R2/s, b=M.X2*k, m=M.Xm*k, den=a*a+(b+m)*(b+m);
  const re=M.R1+a*m*m/den, im=M.X1*k+m*(a*a+b*(b+m))/den;
  return V/Math.sqrt(3)/Math.hypot(re,im);
}
function operate(f,mode,boost,load){
  const V=lineVoltage(f,mode,boost), ns=60*f/M.p;
  let best=0,nb=0; for(let i=0;i<=600;i++){const n=ns*i/600,t=torque(f,V,n); if(t>best){best=t;nb=n}}
  const start=torque(f,V,0), flux=(V/f)/(M.Vn/M.fn)*100;
  let n=0,stalled=true;
  if(start>=load){ let lo=nb,hi=ns; for(let i=0;i<50;i++){const m=(lo+hi)/2; torque(f,V,m)>load?lo=m:hi=m} n=(lo+hi)/2; stalled=false; }
  const belt=n/CELL.gear/60*Math.PI*CELL.drum;
  return {V,ns,n,slip:(ns-n)/ns*100,flux,I:current(f,V,n),Tmax:best,start,stalled,belt,gap:belt>0?CELL.pitch/belt:Infinity};
}
if(typeof module!=='undefined') module.exports={operate,torque,lineVoltage,M,CELL};
