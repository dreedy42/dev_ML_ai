"""Turn a recorded part into steps SolidWorks can do: sketch + extrude (new body), combine, copy body. Replays them here to check."""
import cadquery as cq,numpy as np,math,json,itertools,rec
from cadquery import Vector as V
import os; RCP=os.environ.get('RCP','/home/user/w/nat/rcp'); O=rec._o; AX=np.eye(3)
def bbs(s): b=s.BoundingBox(.001); return [b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax]
def frame(n):
    n=np.array(n,float); n/=np.linalg.norm(n)
    for i in range(3):
        if abs(n[i])>1-1e-9: n=np.sign(n[i])*AX[i]; x=AX[(i+1)%3]; break
    else:
        x=np.cross(n,AX[np.argmin(np.abs(n))]); x/=np.linalg.norm(x)
    return n,x,np.cross(n,x)
def extr(p):
    n,x,y=[np.array(p[k]) for k in('n','x','y')]; o=n*p['d0']; h=p['d1']-p['d0']
    P=lambda q:V(*map(float,o+x*q[0]+y*q[1])); ws=[]
    for L in p['loops']:
        es=[]
        for e in L:
            es.append(cq.Edge.makeLine(P(e[1]),P(e[2])) if e[0]=='L' else cq.Edge.makeThreePointArc(P(e[1]),P(e[2]),P(e[3])) if e[0]=='A' else cq.Edge.makeCircle(e[2],P(e[1]),V(*map(float,n))))
        ws.append(cq.Wire.assembleEdges(es))
    if p.get('grow'):
        g=p['grow']; top=cq.Workplane(cq.Plane(V(*map(float,o+n*h)),xDir=V(*map(float,x)),normal=V(*map(float,n))))
        L=p['loops'][0]
        if L[0][0]=='C': w=top.center(*L[0][1]).circle(L[0][2]+g*h).val()
        else: w=top.polyline([e[1] for e in L]).close().offset2D(g*h,'intersection').val()
        return cq.Solid.makeLoft([ws[0],w],True)
    return cq.Solid.extrudeLinear(ws[0],ws[1:],V(*map(float,n*h)))
def prism(l):
    n,x,y=frame(l['normal'])
    if max(abs(n))<1-1e-9 or True:
        d0=float(np.dot(l['origin'],n)); q=lambda p:[round(float(np.dot(p,x)),7),round(float(np.dot(p,y)),7)]
        L=[[[e[0]]+[q(v) for v in e[1:]] if e[0]!='C' else ['C',q(e[1]),e[2]] for e in lp] for lp in l['loops']]
        return dict(t='ext',n=n.tolist(),x=x.tolist(),y=y.tolist(),d0=round(d0,7),d1=round(d0+l['depth'],7),loops=L)
def pick(s):
    """among the ways to see a solid as a sketch + extrude, prefer one square to the axes"""
    l=rec.leaf(s); return l
def halfplanes(hp,big):
    """polygon = intersection of a.x<=b, by clipping a big square"""
    P=[np.array(q,float) for q in((-big,-big),(big,-big),(big,big),(-big,big))]
    for a,b in hp:
        out=[]
        for i in range(len(P)):
            p,q=P[i],P[(i+1)%len(P)]; fp,fq=a@p-b,a@q-b
            if fp<=1e-9: out.append(p)
            if (fp<-1e-9 and fq>1e-9) or (fp>1e-9 and fq<-1e-9): out.append(p+(q-p)*fp/(fp-fq))
        P=out
        if len(P)<3: return None
    r=[]
    for p in P:
        if not r or np.linalg.norm(p-r[-1])>1e-5: r.append(p)
    if np.linalg.norm(r[0]-r[-1])<1e-5: r.pop()
    return r
def convex(l):
    """corner-point body = a few extrusions in common; each extrusion carries every face parallel to it"""
    N=np.array([n for c,n in l['planes']]); D=np.array([np.dot(c,n) for c,n in l['planes']]); X=np.array(l['verts'])
    left=set(range(len(N))); cand=[a for a in AX]
    for i,j in itertools.combinations(range(len(N)),2):
        c=np.cross(N[i],N[j]); m=np.linalg.norm(c)
        if m>1e-3: cand.append(c/m)
    out=[]; 
    while left:
        best=None
        for k,d in enumerate(cand):
            side={i for i in left if abs(N[i]@d)<1e-6}; cap={i for i in left if abs(N[i]@d)>1-1e-8}
            sc=len(side)*1.0+len(cap)*1.0+(.5 if k<3 else 0)
            if side and (best is None or sc>best[0]): best=(sc,d,side,cap)
            elif not side and cap and best is None: best=(.5,d,side,cap)
        _,d,side,cap=best; n,x,y=frame(d)
        allside=[i for i in range(len(N)) if abs(N[i]@d)<1e-6]
        hp=[(np.array([N[i]@x,N[i]@y]),D[i]) for i in allside]; u,v,w=X@x,X@y,X@n; m=3.0
        hp+=[(np.array([1,0]),u.max()+m),(np.array([-1,0]),m-u.min()),(np.array([0,1]),v.max()+m),(np.array([0,-1]),m-v.min())]
        P=halfplanes(hp,500)
        caps=[i for i in range(len(N)) if abs(N[i]@d)>1-1e-8]
        lo,hi=w.min()-m,w.max()+m
        for i in caps:
            if N[i]@n>0: hi=D[i]
            else: lo=-D[i]
        P=[[round(float(a),7),round(float(b),7)] for a,b in P]
        out.append(dict(t='ext',n=n.tolist(),x=x.tolist(),y=y.tolist(),d0=round(float(lo),7),d1=round(float(hi),7),loops=[[['L',P[i],P[(i+1)%len(P)]] for i in range(len(P))]]))
        left-=side|cap|set(allside)|set(caps)
    return out
def taper(s):
    """cone or sloping-sided solid: an extrusion with draft"""
    F=s.Faces(); pl=[f for f in F if f.geomType()=='PLANE']
    pr=[(f,g) for f in pl for g in pl if not f.isSame(g) and f.normalAt().dot(g.normalAt())<-1+1e-7]
    f,g=max(pr,key=lambda q:q[0].Area()+q[1].Area())
    if f.Area()<g.Area(): f,g=g,f
    nn=(g.Center()-f.Center()); n,x,y=frame((f.normalAt()*-1).toTuple()); h=float(np.dot(nn.toTuple(),n)); E=rec._edges(f)[0]
    q=lambda p:[float(np.dot(p,x)),float(np.dot(p,y))]
    if E[0][0]=='C': L=[['C',q(E[0][1]),E[0][2]]]; gr=(rec._edges(g)[0][0][2]-E[0][2])/h
    else:
        L=[['L',q(e[1]),q(e[2])] for e in E]; gr=None
        A,B,p=f.Area(),g.Area(),None
        lo,hi=-5.,0.
        for _ in range(60):
            m=(lo+hi)/2; a=cq.Workplane().polyline([e[1] for e in L]).close().offset2D(m,'intersection').val(); ar=cq.Face.makeFromWires(a).Area()
            if ar>B: hi=m
            else: lo=m
        gr=m/h
    d0=float(np.dot(f.Center().toTuple(),n)); return dict(t='ext',n=n.tolist(),x=x.tolist(),y=y.tolist(),d0=d0,d1=d0+h,loops=[L],grow=gr)
def ky(sh): c=sh.Center(); return (round(sh.Volume(),2),round(c.x,2),round(c.y,2),round(c.z,2))
def count(n,c):
    ks=n.kids; seen=set()
    for k in ks:
        if hasattr(k,'base'):
            b=id(k.base[0])
            if b in seen: continue
            if sum(1 for q in ks if hasattr(q,'base') and q.base[0] is k.base[0])>3: seen.add(b); count(rec.simplify(k.base[0]),c); continue
        count(k,c)
    if n.op=='leaf' and n.shape.Volume()>1e-6: c[ky(n.shape)]=c.get(ky(n.shape),0)+1
    return c
class Em:
    def __init__(s,name): s.name=name; s.steps=[]; s.B={}; s.k=0; s.warn=[]; s.lab=''; s.M={}; s.cnt={}
    def new(s,sh): s.k+=1; i=f"b{s.k}"; s.B[i]=sh; return i
    def out(s,i): return dict(id=i,vol=round(s.B[i].Volume(),4),bb=[round(v,4) for v in bbs(s.B[i])])
    def ext(s,p): sh=extr(p); i=s.new(sh); s.steps.append(dict(p,lab=s.lab,out=[s.out(i)])); return i
    def comb(s,op,main,tools):
        f={'add':'fuse','cut':'cut','common':'intersect'}[op]; r=s.B[main]
        if op=='common':
            for t in tools: r=O[f](r,s.B[t])
        else: r=O[f](r,*[s.B[t] for t in tools])
        r=O['clean'](r); L=[x for x in O['Solids'](r) if x.Volume()>1e-6]; ids=[s.new(x) for x in L]
        s.steps.append(dict(t='comb',lab=s.lab,op=op,main=main,tools=tools,out=[s.out(i) for i in ids])); return ids
    def copy(s,i,d): sh=O['translate'](s.B[i],V(*d)); j=s.new(sh); s.steps.append(dict(t='copy',lab=s.lab,src=i,d=list(d),out=[s.out(j)])); return j
    def touch(s,a,b,vol=False):
        A,B=s.B[a],s.B[b]; p,q=bbs(A),bbs(B)
        if any(p[2*k]>q[2*k+1]+1e-4 or q[2*k]>p[2*k+1]+1e-4 for k in range(3)): return False
        return O['intersect'](A,B).Volume()>1e-7 if vol else A.distance(B)<1e-5
    def leaf(s,sh):
        l=rec.leaf(sh)
        if l is None: return []
        if isinstance(l,tuple): return [i for x in O['Solids'](sh) for i in s.leaf(x)]
        if l['kind']=='prism': return [s.ext(prism(l))]
        if l['kind']=='convex':
            key=ky(sh); m=s.M.get(key)
            if m and s.cnt.get(key,0)>1:
                s.cnt[key]-=1; return [s.copy(i,(0,0,0)) for i in m]
            if m: return m
            P=convex(l); I=[s.ext(p) for p in P]; r=I if len(I)==1 else s.comb('common',I[0],I[1:])
            v=sum(s.B[i].Volume() for i in r)
            if abs(v-l['vol'])>.01+2e-4*l['vol']: s.warn.append(('convex',round(l['vol'],3),round(v,3)))
            if s.cnt.get(key,0)>1: s.M[key]=r; s.cnt[key]-=1; return [s.copy(i,(0,0,0)) for i in r]
            return r
        try:
            i=s.ext(taper(sh)); v=s.B[i].Volume()
            if abs(v-l['vol'])>.01*l['vol']: s.warn.append(('taper',l['faces'],l['vol'],v))
            return [i]
        except Exception as e: s.warn.append(('raw',l['faces'],round(l['vol'],2),repr(e)[:80])); return []
    def ev(s,n):
        r=s.ev0(n); return r
    def ev0(s,n):
        s.lab=n.lab or s.lab; mylab=s.lab
        if n.op=='leaf': return s.leaf(n.shape)
        if n.op=='piece':
            r=s.ev(n.kids[0]); c=n.shape.Center(); return [min(r,key=lambda i:(s.B[i].Center()-c).Length+abs(s.B[i].Volume()-n.shape.Volume()))]
        main=s.ev(n.kids[0]); T=[]; kids=n.kids[1:]; j=0
        while j<len(kids):
            k=kids[j]
            if hasattr(k,'base'):
                grp=[q for q in kids[j:] if hasattr(q,'base') and q.base[0] is k.base[0]]
                if len(grp)>3:
                    src=s.ev(rec.simplify(k.base[0]))
                    for g in grp:
                        for i in src: T.append(s.copy(i,g.base[1]))
                    s.steps.append(dict(t='drop',ids=src,out=[])); j+=len(grp); continue
            T.append(s.ev(k)) if n.op=='common' else T.extend(s.ev(k)); j+=1
        s.lab=mylab
        if n.op=='add':
            todo=main+T; out=[]
            while todo:
                c=[todo.pop(0)]; go=True
                while go:
                    go=[i for i in todo if any(s.touch(i,a) for a in c)]; c+=go; todo=[i for i in todo if i not in go]
                out+=c if len(c)==1 else s.comb('add',c[0],c[1:])
            return out
        if n.op=='cut':
            out=[]; used=set(); pl=[]
            for m in main: t=[i for i in T if s.touch(m,i,True)]; pl.append((m,t))
            for a,(m,t) in enumerate(pl):
                later={i for _,q in pl[a+1:] for i in q}; t=[s.copy(i,(0,0,0)) if i in later else i for i in t]; used|=set(t)
                out+=s.comb('cut',m,t) if t else [m]
            un=[i for i in T if i not in used and not any(i in q for _,q in pl)]
            if un: s.steps.append(dict(t='drop',ids=un,out=[]))
            return out
        for t in T:
            prs=[(a,b) for a in main for b in t if s.touch(a,b,True)]; out=[]; cnt={}
            for p in prs:
                for i in p: cnt[i]=cnt.get(i,0)+1
            un=[i for i in main+t if i not in cnt]
            for a,b in prs:
                P=[]
                for i in(a,b): cnt[i]-=1; P.append(s.copy(i,(0,0,0)) if cnt[i] else i)
                out+=s.comb('common',P[0],P[1:])
            if un: s.steps.append(dict(t='drop',ids=un,out=[]))
            main=out
        return main
    def prune(s,final):
        """leave out everything that only feeds a dropped body"""
        live=set(final); keep=[]
        for st in reversed(s.steps):
            if st['t']=='drop':
                continue
            o={q['id'] for q in st['out']}
            if o&live:
                keep.append(st); live|=set(st.get('tools',[]))|({st['main']} if 'main' in st else set())|({st['src']} if 'src' in st else set())
        keep.reverse(); cons={}
        for st in keep:
            for i in st.get('tools',[])+([st['main']] if 'main' in st else []): cons[i]=1
        extra=[q['id'] for st in keep for q in st['out'] if q['id'] not in cons and q['id'] not in final]
        if extra: keep.append(dict(t='drop',ids=extra,out=[]))
        s.steps=keep
def make(name,sh,rgb,outdir=RCP):
    import os,time; os.makedirs(outdir,exist_ok=True); t=time.time(); e=Em(name); n0=rec.simplify(rec.rec(sh)); e.cnt=count(n0,{}); r=e.ev(n0); e.prune(r)
    S=[e.B[i] for i in r]; v=sum(x.Volume() for x in S); so=O['Solids'](sh); d1=sum(O['cut'](x,*S).Volume() for x in so); dc=sum(O['intersect'](x,y).Volume() for x in so for y in S); d2=sum(O['cut'](x,*so).Volume() for x in S)
    text(json.load(open(f'{outdir}/{name}.json')),f'{outdir}/{name}.txt') if 0 else None
    c={}
    for st in e.steps: c[st['t']]=c.get(st['t'],0)+1
    json.dump(dict(name=name,rgb=rgb,vol=sh.Volume(),bb=bbs(sh),final=r,steps=e.steps),open(f"{outdir}/{name}.json",'w'))
    text(json.load(open(f'{outdir}/{name}.json')),f'{outdir}/{name}.txt'); mo=[sum(len(q['out'])>1 for q in e.steps if q['t']=='comb'),sum(q['t']=='copy' and not any(q['d']) for q in e.steps),len({tuple(np.round(q['n'],6)) for q in e.steps if q['t']=='ext' and max(map(abs,q['n']))<1-1e-9})]; cm=sum((x.Center()*x.Volume() for x in S),V(0,0,0))*(1/v)-sh.Center(); print('  splits, same-place copies, tilted planes',mo,'centre off',round(cm.Length,4))
    print(f"{name}: true {sh.Volume():.1f} rebuilt {v:.1f}, missing {d1:.2f} extra {d2:.2f} common {dc:.1f}, bodies {len(r)}, steps {c}, {time.time()-t:.0f}s",e.warn[:6],flush=True)

def text(r,f):
    """plain text for the SolidWorks builder (metres are left to the builder; everything here is mm)"""
    g=lambda *v:' '.join(f"{x:.7g}" if isinstance(x,float) else str(x) for x in v); L=["PART "+r['name'],"COLOR "+g(*r['rgb']),"VOL "+f"{r['vol']:.4f} "+' '.join(f"{x:.4f}" for x in r['bb'])]
    for s in r['steps']:
        lab=s.get('lab') or 'step'
        if s['t']=='ext':
            L.append("E "+' '.join(repr(float(x)) for x in [s['d0'],s['d1'],s.get('grow') or 0.]+s['n'])+" | "+lab); o,x,y=[np.array(s[k],float) for k in('n','x','y')]
            P=lambda q:' '.join(f"{v:.8f}" for v in x*q[0]+y*q[1])
            for lp in s['loops']:
                for e in lp: L.append(e[0]+' '+(P(e[1])+f" {e[2]:.8f}" if e[0]=='C' else ' '.join(P(q) for q in e[1:])))
        elif s['t']=='comb': L.append(f"K {s['op']} {s['main']} {','.join(s['tools'])} | {lab}")
        elif s['t']=='copy': L.append("P "+s['src']+' '+' '.join(repr(float(v)) for v in s['d'])+" | "+lab)
        else: L.append("D "+','.join(s['ids'])+" | spare bodies")
        for o_ in s['out']: L.append(f"O {o_['id']} {o_['vol']} "+' '.join(map(str,o_['bb'])))
        L.append(".")
    L.append("FINAL "+','.join(r['final'])); open(f,'w').write('\n'.join(L)+'\n')
