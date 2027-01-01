"""Recipes for SwBuild: python make_recipes.py OUTDIR SHARD_SOURCE_DIR [part name ...]      (the front body's source folder needs only shard.py, facet.py and a pod8.py with hull, core, box, cyl)"""
import sys,os; H_=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[H_,os.path.dirname(H_),sys.argv[2]]; os.environ["V7_BAY_NUTS"]="1"; os.environ["RCP"]=sys.argv[1]
import rec,em; want=sys.argv[3:]; ASA=(.08,.08,.09)
J={"Rear bay tub":lambda:bay.tub(True),"Side cover left":lambda:bay.cover(),"Side cover right":lambda:bay.mir(bay.cover(True)),"Arm wire clip":lambda:H.arm_clip(),"Mast clip":lambda:H.mast_clip(),"GPS holder E1":lambda:GT.build(base.E1)}
S={"Front body base":"base","Front body sensor clamp":"clamp","Front body cover":"cover"}
if not want or set(want)&set(J): import base,bay,harness as H,gps_twin as GT
for n,f in J.items():
    if not want or n in want: s=f(); em.make(n,s.val() if hasattr(s,"val") else s,ASA)
if not want or set(want)&set(S):
    import shard; shard.build()
    for n,k in S.items():
        if not want or n in want: em.make(n,shard.S[k].val(),ASA)
