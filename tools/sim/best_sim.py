# Closed-loop simulation of the "Best" aim (absolute alpha-beta + Smith + feed-forward), 2026-12-08.
# 60 fps, vision 25 ms, servo lag 45 ms, target 20 deg/s ramp then stop. Prints overshoot after the
# stop [deg] and steady lag [ms] per K / FF / alpha-beta. Result: Smith removes the delay from the loop
# (no oscillation even at K 16) but the lag / overshoot frontier is set by the delay itself.
import numpy as np
def run(K, ff, alpha, beta, pipe=0.025, lag=0.045, fps=60, v=20.0, smith=True, noise=0.15, seed=1):
    rng=np.random.default_rng(seed)
    dt=0.002; T=1/fps
    def tgt(t): return 0 if t<0.5 else (v*(min(t,1.5)-0.5))   # deg
    goal=0.0; phys=0.0; hist_t=[]; hist_g=[]; pk=[]
    x=None; vv=0; tl=None; nf=0.0; cur=None; g0=0; age=0
    errs=[]; over=0
    t=0.0
    while t<3.0:
        hist_t.append(t); hist_g.append(goal)
        if t>=nf-1e-9:
            tc=nf; nf+=T
            # physical at capture (goal lagged first-order approx -> use delay lag)
            gphys=np.interp(tc-lag,hist_t,hist_g) if tc-lag>0 else 0
            z_rel=tgt(tc)-gphys+rng.normal(0,noise)
            z=z_rel+gphys   # absolute (assumes calibrated)
            if x is None: x=z; vv=0; tl=tc
            else:
                d=tc-tl; xp=x+vv*d; r=z-xp; x=xp+alpha*r; vv+=beta/d*r; tl=tc
            arr=tc+pipe+0.003
            ve=vv if abs(vv)>=2 else 0
            h=min(arr+lag-tc,0.15)
            xpred=x+ve*h
            pk.append((arr,xpred,ff*ve,tc))
        while pk and pk[0][0]<=t+1e-12:
            a,xp_,r,tc=pk.pop(0)
            ga=goal   # goal at arrival (STM32 now)
            cur=(xp_-ga, r); g0=goal; age=0
        if cur:
            e,r=cur
            e_eff=e + r*age*dt - (goal-g0)
            goal+=(K*e_eff+r)*dt; age+=1
        if t>1.5: over=max(over,np.interp(t-lag,hist_t,hist_g)-tgt(t))
        if 0.8<t<1.5: errs.append(tgt(t)-np.interp(t-lag,hist_t,hist_g))
        t+=dt
    return over, np.mean(errs)/v*1000
print("K  ff  a   b   -> overshoot deg, lag ms")
for K in (6,8,10):
  for ff in (0.5,0.7,1.0):
    for a,b in ((0.5,0.1),(0.4,0.05),(0.6,0.2)):
      o,l=run(K,ff,a,b); print(f"{K:2} {ff:.1f} {a} {b:4} -> {o:5.2f} {l:6.0f}")
