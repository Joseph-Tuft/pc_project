# Builds the report figures (fig_sp.png, fig_dist.png) from the CSVs in ../data and
# simulates each tuning on the fitted FOPDT model (the "Final tuning" table).
# Run: python report/make_report_figures.py
import numpy as np, pandas as pd, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt, glob, sys
import os; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE,'..','analysis')); os.chdir(os.path.join(HERE,'..','data')); import gimbal_lab as gl
runs=[('imc_aggr','IMC aggressive: Kc=1.17, τI=0.055 s, τD=0.0099 s'),('imc_mod','IMC moderate: Kc=0.18, τI=0.055 s, τD=0.0099 s'),('pi_default','PI: Kc=0.30, τI=0.050 s, τD=0')]
def fig(test,out,title):
    f,(a1,a2)=plt.subplots(2,1,figsize=(7.5,5.2),sharex=True,gridspec_kw={'height_ratios':[2,1]})
    for i,(lab,name) in enumerate(runs):
        d=pd.read_csv(glob.glob(f'{test}_pitch_{lab}_*.csv')[0],comment='#')
        if i==0:
            a1.plot(d.t_s,d.sp_pitch,'k--',lw=1.4,label='Setpoint')
            if test=='dist': a2.plot(d.t_s,d.dist,'k:',lw=1.3,label='Injected disturbance')
        a1.plot(d.t_s,d.pv_pitch,f'C{i}',lw=1.5,label=name); a2.plot(d.t_s,d.op_pitch,f'C{i}',lw=1.3)
    a2.axhline(70,color='r',lw=0.8,ls='--'); a2.text(14.2,60,'OP limit (+70°)',color='r',fontsize=8)
    a1.set_ylabel('Platform pitch (deg)'); a2.set_ylabel('OP, servo offset (deg)'); a2.set_xlabel('Time (s)')
    a1.set_title(title); a1.legend(fontsize=7.5,loc='lower right'); a2.legend(fontsize=7.5,loc='center right') if test=='dist' else None
    for a in (a1,a2): a.grid(alpha=.3)
    f.tight_layout(); f.savefig(os.path.join(HERE,out),dpi=160); plt.close(f)
fig('sp','fig_sp.png','Setpoint changes (hardware, pitch axis)')
fig('dist','fig_dist.png','Disturbance rejection (hardware, pitch axis)')
# step test baseline & model
d=pd.read_csv('step_pitch_20261210_221433.csv',comment='#')
print('pv at OP=0 (1-1.9s):',d.pv_pitch[(d.t_s>1)&(d.t_s<1.9)].mean(),' at OP=20 (5-6.9):',d.pv_pitch[(d.t_s>5)&(d.t_s<6.9)].mean())
# closed-loop sim on FOPDT
Kp,tau,th=0.4324,0.01303,0.08321
def sim(Kc,ti,td,mode,dt=0.01,T=6):
    n=int(T/dt); t=np.arange(n)*dt; y=0; hist=[0.0]*200; op=0; e1=0; p1=p2=0; PV=[];SP=[];OP=[]; D=[]
    for k in range(n):
        sp=10.0 if (mode=='sp' and t[k]>=1) else 0.0; dd=15.0 if (mode=='dist' and t[k]>=1) else 0.0
        # fine internal integration
        pv=y; e=sp-pv
        dop=Kc*((e-e1)+(dt/ti*e if ti>0 else 0)-(td/dt*(pv-2*p1+p2) if td>0 else 0)); op=float(np.clip(op+dop,-70,70)); e1=e;p2=p1;p1=pv
        u=op+dd; hist.append(u)
        for j in range(10):
            ud=hist[-1-int(round(th/dt))]; y+=dt/10/tau*(Kp*ud-y) if tau>dt/10 else 0
        PV.append(pv);SP.append(sp);OP.append(op);D.append(dd)
    return t,np.array(SP),np.array(PV),np.array(OP),np.array(D)
tun=[('IMC aggressive PID',1.17,0.055,0.0099),('IMC moderate PID',0.18,0.055,0.0099),('PI (stabilizer default)',0.30,0.05,0.0)]
res={}
for name,kc,ti,td in tun:
    t,sp,pv,op,_=sim(kc,ti,td,'sp'); m=gl.step_metrics(t,sp,pv,1.0,t[-1]+1e-9,0.05)
    t2,sp2,pv2,op2,d2=sim(kc,ti,td,'dist'); dm=gl.dist_metrics(t2,sp2,pv2,d2)[0]
    res[name]=(m,dm); print(f"{name:25s} rise {m['rise_time']:.3f} OS {m['overshoot_ratio']:.3f} settle {m['settling_time']:.3f} | dist peak {dm['peak_dev']:.2f} rec {dm['recovery_time']:.3f} IAE {dm['iae']:.2f}")
# sweep for a best tuning: try Kc range with tauI=tau+th/2
best=[]
for kc in np.arange(0.2,2.01,0.05):
  for ti in [0.03,0.04,0.055,0.07,0.1,0.15]:
    for td in [0,0.0099]:
      t,sp,pv,op,_=sim(kc,ti,td,'sp'); m=gl.step_metrics(t,sp,pv,1.0,t[-1]+1e-9,0.05)
      if m and m['overshoot_ratio']<=0.10 and not np.isnan(m['settling_time']): best.append((m['settling_time'],kc,ti,td,m['rise_time'],m['overshoot_ratio']))
best.sort(); print(best[:8])
for name,kc,ti,td in [('Recommended PI',0.70,0.04,0.0)]:
    t,sp,pv,op,_=sim(kc,ti,td,'sp'); m=gl.step_metrics(t,sp,pv,1.0,t[-1]+1e-9,0.05)
    t2,sp2,pv2,op2,d2=sim(kc,ti,td,'dist'); dm=gl.dist_metrics(t2,sp2,pv2,d2)[0]
    print(f"{name:25s} rise {m['rise_time']:.3f} OS {m['overshoot_ratio']:.3f} settle {m['settling_time']:.3f} | dist peak {dm['peak_dev']:.2f} rec {dm['recovery_time']:.3f} IAE {dm['iae']:.2f}")
# hardware: OP dip on SP drop at 7s shows no windup
for lab,_ in runs:
    d=pd.read_csv(glob.glob(f'sp_pitch_{lab}_*.csv')[0],comment='#'); w=d[(d.t_s>7)&(d.t_s<7.6)]
    s=d[(d.t_s>3)]; print(lab,'min OP after SP drop',w.op_pitch.min(),'frac sat',(d.op_pitch>=69.9).mean().round(2),'PV plateau',d.pv_pitch[(d.t_s>4)&(d.t_s<7)].mean().round(1))
    dd=pd.read_csv(glob.glob(f'dist_pitch_{lab}_*.csv')[0],comment='#'); print('  dist PV before',dd.pv_pitch[(dd.t_s>2)&(dd.t_s<3)].mean().round(1),'during',dd.pv_pitch[(dd.t_s>7)&(dd.t_s<10)].mean().round(1),'after',dd.pv_pitch[dd.t_s>15].mean().round(1))
