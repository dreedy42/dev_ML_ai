"""Extends ../sizing/endurance.py. S=sourced, E=estimate. Not weighed or flown."""
import numpy as np, sys
from scipy.optimize import linprog
RHO=1.225; G=9.81
def T(rows): return tuple(map(np.array,zip(*rows)))
# thrust g, g/W (S)
V15=T([(200,20.0),(300,16.9),(400,13.86),(500,12.51),(600,11.75),(700,10.87),(800,10.01),(1000,8.66)])   # SunnySky V4004 KV300 15x5.5, 22.2 V
V15=T([(300,16.0),*[(a,b) for a,b in zip(*V15) if a>300]])   # 300 g: midpoint of 22.2 V and 25 V rows, held flat below
UL16=T([(347,15),(374,14.4),(410,13.9),(453,13.4),(529,12.8),(613,12.2),(702,11.7),(793,11.2)])
HP16=T([(300,15.8),(329,15.4),(361,15.0),(398,14.5),(458,13.9),(527,13.2),(601,12.6),(681,12.1),(766,11.5)])
HP17=T([(356,16),(394,15.4),(436,14.8),(482,14.3),(557,13.6),(639,12.9),(724,12.3),(813,11.7)])
def est(d,fm):                       # constant electrical figure of merit (E)
    A=np.pi*(d*.0254/2)**2; g=np.arange(250,1200,25.)
    return g, fm*g*np.sqrt(2*RHO*A)/(g/1000*G)**1.5
# name,n,dia in,table,motor g,prop g,motor $,prop $ each,max g per motor,stack
C=[("8xV4004/15in",8,15,V15,51,21,50,9,1153,1),
   ("8xM4006UL/16in",8,16,UL16,66.1,13,55,39.4,2251,1),
   ("8xM4006HP/17in",8,17,HP17,72,15,60,45.5,2331,1),
   ("8xMN5006/18in*",8,18,est(18,.50),108,17,85,51.6,2996,1),
   ("8xMN5006/20in*",8,20,est(20,.50),108,23,85,70,3000,1),
   ("8xMN5006/22in*",8,22,est(22,.50),108,28,85,104,3000,1),
   ("X8 M4006HP/17in",8,17,HP17,72,15,60,45.5,2331,.75)]
CELL={"M65A":(74.5,23.4,11.99),"58E":(74,19.4,4.99)}   # 58E: 5.33 Ah min x ~3.64 V (E)
REAL=1.20; USED=.90
def geom(c):
    D=c[2]*.0254
    if c[-1]<1: R=1.05*D/2**.5; arms=4
    else: R=1.05*D/(2*np.sin(np.pi/8)); arms=8
    return R,2*R+D,arms
def frame(c,light=0):
    R,span,arms=geom(c); d=c[2]
    gm,usd=(63,12.6) if d<=16 else (73,12.6) if d<=18 else (83,12.6)
    L=R-.06; tubes=arms if L>.5 else arms/2
    m=arms*L*gm + 8*R*20 + 100 + 48 + 35          # tubes, arm wiring, hub plates, mounts, legs (E)
    return m-light, tubes*usd+60+40               # + plates, screws/filament/wire (E)
def eff(t,g):
    return t[1][-1]*(t[0][-1]/g)**.5 if g>t[0][-1] else float(np.interp(g,*t))
def fly(c,P,W,n,cell="M65A",packs=2,real=REAL,light=0):
    cg,wh,usd=CELL[cell]; fm,fu=frame(c,light)
    m=c[1]*(c[4]+c[5]+6)+fm+P+n*cg*1.05+(35 if packs==2 else 0)     # ESC 3.6 g + leads
    w=m/(eff(c[3],m/8)*c[-1])*real+W
    cost=8*(c[6]+c[7]+19.49)+fu+n*usd+30*packs+(40 if packs==2 else 0)
    return m,w,n*wh*USED/w*60,cost
def worst_factor():
    """flat eight, one dead: max motor thrust / (weight/8), roll=pitch=yaw=0"""
    a=np.radians(np.arange(8)*45+22.5); s=np.array([1,-1]*4)
    A=[np.r_[np.cos(a),0],np.r_[np.sin(a),0],np.r_[s,0],np.r_[np.ones(8),0]]
    r=linprog(np.r_[np.zeros(8),1],A_ub=np.c_[np.eye(8),-np.ones(8)],b_ub=np.zeros(8),A_eq=A,b_eq=[0,0,0,8],bounds=[(0,0)]+[(0,None)]*8)
    return r.x[-1],r.x[:8].round(2)
if __name__=="__main__":
    k,x=worst_factor(); print("one-out LP peak factor",round(k,2),x)
    for c in C: R,s,a=geom(c); print(f"{c[0]:18s} span {s:.2f} m frame {frame(c)[0]:.0f} g dry aircraft {fly(c,0,0,0)[0]:.0f} g")
    N=(12,18,24,30,36,42,48)
    print("\nP=250 W=10 all configs, two packs, minutes (kg, W, $)")
    for cell in CELL:
      for c in C: print(cell,f"{c[0]:18s}"," | ".join("%d: %.0f (%.2f, %.0f, $%.0f)"%(n,r[2],r[0]/1e3,r[1],r[3]) for n in N for r in [fly(c,250,10,n,cell)]))
    print("\npayload table: best measured-data config: minutes / kg / $")
    for c in C[:3]:
      for n in (24,30,36):
        print(c[0],n); 
        for P,W in ((100,5),(140,9),(200,10),(300,12),(400,15),(500,20),(600,25),(700,30)):
            m,w,t,u=fly(c,P,W,n); t0=fly(c,P,W,n,real=1)[2]; tl=fly(c,P,W,n,light=100)[2]; t1=fly(c,P,W,n,real=1.1)[2]
            print(f"  {P} g {W} W: {t:.0f} min (bench {t0:.0f}, 10%pen {t1:.0f}, frame -100g {tl:.0f}) {m/1e3:.2f} kg {w:.0f} W ${u:.0f} one-out peak {m/8*k:.0f}/{c[8]} g, T/W all {8*c[8]/m:.1f}")
    print("\nmax P for 120 min by W and penalty, over N<=48; cheapest config")
    for real in (1.0,1.1,1.2):
      for cc,lab in ((C[:3],"measured"),(C,"incl est 18-22in")):
        out=[]
        for W in (5,10,15,20,30):
            b=None
            for P in range(100,1001,10):
                ok=[(fly(c,P,W,n,real=real)[3],c[0],n,fly(c,P,W,n,real=real)) for c in cc for n in N if fly(c,P,W,n,real=real)[2]>=120]
                if ok: b=(P,min(ok))
            out.append(f"W{W}: "+("none" if b is None else f"P<={b[0]} {b[1][1]} {b[1][2]} cells ${b[1][0]:.0f} {b[1][3][0]/1e3:.2f}kg"))
        print(real,lab,"; ".join(out))
    print("\npeak minutes any N<=48 at P,W, real 1.2")
    for P,W in ((100,5),(140,9),(300,12),(500,20),(700,30)):
        for cc,lab in ((C[:3],"meas"),(C,"est")):
            r=max((fly(c,P,W,n)[2],c[0],n) for c in cc for n in N); print(P,W,lab,r)
