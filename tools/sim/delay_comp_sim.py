# Closed-loop simulation of the Stage 1 camera loop (30 fps, vision 60 ms, UART 3 ms, servo lag 30 ms):
# target still 0.3 s, 30 deg/s for 1 s, then stops. Prints, per K and scheme, the overshoot after the
# stop [deg] / RMS lag while moving [deg]. old = current STM32 law, smith = self-motion compensation
# (Pi + STM32 LINK_F_SELF_COMP), ex = share of the target rate used to extrapolate, ff = feed-forward.
#   python3 delay_comp_sim.py
import math
def sim(K, mode, ff=0.0, ex=1.0, pipe=0.060, fps=30, uart=0.003, tl=0.030, v=30.0, D=0.0):
    dt=0.002; T=1/fps
    # target: still 0.3 s, ramp v deg/s for 1.0 s, then stop
    def tgt(t): return 0 if t<0.3 else (v*(min(t,1.3)-0.3))
    goal=0.0; phys=0.0; hist=[]  # (t, goal)
    pkts=[]  # (t_arrive, err, rate)
    next_f=0.0; cur=None; g0=0; age=0
    est_prev=None
    maxpos=-1e9; errs=[]
    t=0.0
    while t<3.0:
        hist.append((t,goal))
        if t>=next_f-1e-9:
            tc=next_f; next_f+=T
            # camera sees target - phys at tc (phys recorded)
            ph=phys_at(tc,hist,tl)
            rel=tgt(tc)-ph
            arr=tc+pipe+uart
            if mode=='old' or mode=='stm':
                err=rel; rate=0
            else:
                # Pi smith: target abs = rel + phys(tc); v_abs from finite diff of abs
                ab=rel+ph
                va=0 if est_prev is None else (ab-est_prev[1])/(tc-est_prev[0])
                est_prev=(tc,ab)
                ga=goal_at(arr-uart*0, hist)  # Pi knows goal up to now (approx: goal at decision)
                gd=goal_rate(hist)
                ga=ga+gd*uart+gd*pipe*0  # goal at arrival ~ goal_now + rate*uart
                h=(arr-tc)+tl
                err=ab+ex*va*h-ga; rate=ff*va
            pkts.append((arr,err,rate))
        while pkts and pkts[0][0]<=t+1e-12:
            a,e,r=pkts.pop(0); cur=(e,r); g0=goal; age=0
        if cur:
            e,r=cur
            if mode in('stm','smith'):
                e_eff=e+r*age*dt-(goal-g0)
            else:
                e_eff=e if age<50 or mode=='old' else 0
            vcmd=K*e_eff+r
            goal+=vcmd*dt; age+=1
        phys+= (goal-phys)*dt/tl
        hist[-1]=(t,goal); hist.append((t,goal)); hist.pop()
        globals()['PH'].append((t,phys))
        if t>1.3: maxpos=max(maxpos,phys)
        if 0.6<t<1.3: errs.append(tgt(t)-phys)
        t+=dt
    final=tgt(3)
    return (maxpos-final), math.sqrt(sum(x*x for x in errs)/len(errs))
PH=[]
def phys_at(tc,hist,tl):
    # use recorded physical
    for (t,p) in reversed(PH):
        if t<=tc: return p
    return 0
def goal_at(t,hist):
    return hist[-1][1]
def goal_rate(hist):
    if len(hist)<12: return 0
    return (hist[-1][1]-hist[-11][1])/(hist[-1][0]-hist[-11][0]+1e-9)

for K in (3,5,8,12):
    row=[]
    for mode,ff,ex in (('old',0,0),('smith',0,0),('smith',0,0.5),('smith',0,1),('smith',0.5,0.5),('smith',1,1)):
        PH.clear(); ov,rms=sim(K,mode,ff,ex); row.append(f"{mode} ex{ex} ff{ff}: {ov:4.2f}/{rms:4.2f}")
    print(f"K={K:>2} "+" | ".join(row))
