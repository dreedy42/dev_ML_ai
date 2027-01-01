"""Combined design: every requirement's equipment on a flat eight. S=sourced price somewhere, E=estimate; see README.
Run: python equipment.py"""

from airframe import C,fly,geom,frame
# g, W, $
GEAR={"Flight controller (H743, 13 outputs)":(7,.75,123),"Power sharing and pack sensors":(10,.2,43),"5 V regulator":(5,.4,10),
"Pi Zero 2 W, storage":(10.5,1.5,37),"OpenMV N6 AI camera (person detection)":(24,.75,225),"12 MP infrared-sensitive camera":(4,.3,25),
"Camera tilt servo and mount":(6,.1,8),"Infrared light, pulsed":(8,.6,25),"White spotlight":(10,0,15),"RTK GPS and compass (UM980)":(41,.8,315),
"Height sensor":(5,.35,25),"ELRS receiver":(5,.4,25),"915 MHz telemetry pair":(23.5,.3,150),"Remote ID":(1.3,.3,102),"Strobe":(6,.15,22),
"Charge contacts, balancing leads":(35,0,45),"Sealing: coating, gaskets, sleeves":(45,0,30),"Wiring and mounts":(35,0,30)}
CHEAP=dict(GEAR); CHEAP.pop("OpenMV N6 AI camera (person detection)")
CHEAP.update({"RTK GPS and compass (LG290P)":(35,.5,118),"Second 2.4 GHz link (ESP32)":(8,.5,30)})
for k in("RTK GPS and compass (UM980)","915 MHz telemetry pair"): CHEAP.pop(k)
CIRCLE=.90   # slow circling at about 5 m/s, against hovering
if __name__=="__main__":
    for lab,g in (("FULL",GEAR),("CHEAPEST",CHEAP)):
        P,W,U=(sum(v[i] for v in g.values()) for i in range(3)); W*=1.1
        print(f"\n{lab}: equipment {P:.0f} g, {W:.1f} W, ${U:.0f}")
        for c in C[:3]:
            for n in (12,24,36,48):
                for cell in ("M65A","58E"):
                    if cell=="58E" and (lab=="FULL" or n>24): continue
                    m,w,t,u=fly(c,P,W,n,cell); mc=(w-W)*CIRCLE+W; b=fly(c,P,W,n,cell,real=1)[2]
                    print(f"{c[0]:16s} {n} {cell} {m/1000:.2f} kg {geom(c)[1]:.2f} m hover {w:.0f} W {t:.0f} min | circling {t*w/mc:.0f} | bench hover {b:.0f} | total ${u+U:.0f} | T/W {8*c[8]/m:.1f}")
