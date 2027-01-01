"""Final figures, with the independent review's corrections. Run: python final.py"""
from equipment import *
P=sum(v[0] for v in GEAR.values())+150; W=sum(v[1] for v in GEAR.values())*1.1; U=sum(v[2] for v in GEAR.values())
CH=.95   # dock charges to 4.15 V per cell
print("Reviewer's corrections: +150 g, 4.15 V charge, 8.6% saving when circling. * = efficiency estimated, no bench data")
for c,ns in ((C[1],(24,36,48)),(C[2],(36,48)),(C[5],(48,60,72))):
    for n in ns:
        m,w,t,u=fly(c,P,W,n); t*=CH; lo=fly(c,P,W,n,real=1.28)[2]*CH; hi=fly(c,P,W,n,real=1.1)[2]
        print(f"{c[0]:16s} {n} cells {m/1000:.2f} kg {geom(c)[1]:.2f} m hover {t:.0f} min ({lo:.0f}-{hi:.0f}) circling {t*w/((w-W)*.914+W):.0f} ${u+U:.0f}")
m,w,t,u=fly(C[0],140+150,9,24)
print(f"No security equipment: V4004/15in 24 cells {m/1000:.2f} kg hover {t*CH:.0f} min, aircraft ${u:.0f} plus basic electronics")
