"""Records how a CadQuery part is put together, and turns every primitive into something SolidWorks can sketch."""
import cadquery as cq, numpy as np, math
from cadquery import Vector, Location
S=cq.Shape; ON=True
import sys,re
_src={}
def label():
    """the nearest comment above (or beside) the source line that asked for this step: it names the feature"""
    f=sys._getframe(1)
    while f:
        fn=f.f_code.co_filename
        if re.search(r"(bay|harness|gps_twin|shard)\.py$",fn) and f.f_code.co_name not in("<lambda>","bx","xy","xz","yz","mir","L","LP","cylL","W"):
            if fn not in _src: _src[fn]=open(fn).read().splitlines()
            L=_src[fn]; i=f.f_lineno-1; lo=f.f_code.co_firstlineno
            for j in range(i,max(lo-1,i-14),-1):
                m=re.search(r"#[\s\-#]*([A-Za-z].*)",L[j]) if j==i or L[j].lstrip().startswith("#") else None
                if m: t=re.split(r"[:;,(.]| so | - ",m.group(1)+" ")[0].strip() if not re.match(r"(right|left):",m.group(1)) else re.split(r"[,;(]",m.group(1))[0]; return re.sub(r"[^A-Za-z0-9 \-]","",t)[:44].strip()
            return f.f_code.co_name.strip("_").replace("_"," ")
        f=f.f_back
    return ""
class N:
    def __init__(s,op,kids=(),shape=None,lab=None): s.op=op; s.kids=list(kids); s.shape=shape; s.lab=lab
def rec(s):
    r=getattr(s,'_rec',None)
    if r is None: r=N('leaf',shape=s); 
    return r
def put(out,op,kids):
    k2=[]; seen={}
    for k in kids:
        if k.op=='piece': seen.setdefault(id(k.kids[0]),[]).append(k)
    done=set()
    for k in kids:
        if k.op=='piece' and len(seen[id(k.kids[0])])==k.of:
            if id(k.kids[0]) not in done: done.add(id(k.kids[0])); k2.append(k.kids[0])
        else: k2.append(k)
    kids=k2
    try:
        out._rec=N(op,kids,None,label())
        for k in kids:
            if k.lab is None: k.lab=out._rec.lab
    except Exception: pass
    return out
_o={k:getattr(S,k) for k in('cut','fuse','intersect','clean','moved','translate','rotate','Solids')}
S.cut=lambda s,*t,**k:put(_o['cut'](s,*t,**k),'cut',[rec(s)]+[rec(x) for x in t])
S.fuse=lambda s,*t,**k:put(_o['fuse'](s,*t,**k),'add',[rec(s)]+[rec(x) for x in t])
S.intersect=lambda s,*t,**k:put(_o['intersect'](s,*t,**k),'common',[rec(s)]+[rec(x) for x in t])
for _C in(cq.Compound,cq.Solid):
    for _n,_op in(('cut','cut'),('fuse','add'),('intersect','common')):
        if _n in _C.__dict__:
            def _mk(f,op): return lambda s,*t,**k:put(f(s,*t,**k),op,[rec(s)]+[rec(x) for x in t])
            setattr(_C,_n,_mk(_C.__dict__[_n],_op))
def clean(s):
    r=_o['clean'](s)
    if hasattr(s,'_rec'): r._rec=s._rec
    return r
S.clean=clean
def tnode(n,f):
    if n.op=='leaf': return N('leaf',(),f(n.shape),n.lab)
    r=N(n.op,[tnode(k,f) for k in n.kids],f(n.shape) if n.op=='piece' else None,n.lab)
    if n.op=='piece': r.of=n.of
    return r
def wrap(name):
    def g(s,*a,**k):
        r=_o[name](s,*a,**k)
        if hasattr(s,'_rec'):
            r._rec=tnode(s._rec,lambda q:_o[name](q,*a,**k))
            if name=='translate' and not k and len(a)==1: r._rec.base=(s._rec,cq.Vector(a[0]).toTuple())
        return r
    setattr(S,name,g)
for n in('moved','translate','rotate'): wrap(n)
_mir=S.mirror
def mirror(s,*a,**k):
    r=_mir(s,*a,**k)
    if hasattr(s,'_rec'): r._rec=tnode(s._rec,lambda q:_mir(q,*a,**k))
    return r
S.mirror=mirror
def Solids(s):
    L=_o['Solids'](s)
    if hasattr(s,'_rec') and len(L)==1: L[0]._rec=s._rec
    elif hasattr(s,'_rec'):
        for x in L: x._rec=N('piece',[s._rec],x); x._rec.of=len(L)
    return L
S.Solids=Solids
def _edges(f):
    """loops of a planar face: [[('L',p,q)|('A',p,mid,q)|('C',centre,r,axis)]] ordered"""
    out=[]
    for w in [f.outerWire()]+f.innerWires():
        es=w.Edges(); L=[]
        for e in es:
            g=e.geomType()
            if g=='LINE': L.append(['L',e.startPoint().toTuple(),e.endPoint().toTuple()])
            elif g=='CIRCLE':
                if e.IsClosed(): L.append(['C',e.arcCenter().toTuple(),e.radius()])
                else: L.append(['A',e.startPoint().toTuple(),e.positionAt(.5).toTuple(),e.endPoint().toTuple()])
            else: return None
        out.append(L)
    return out
def leaf(s):
    if s.Volume()<1e-6: return None
    so=_o['Solids'](s)
    if len(so)!=1: return ('multi',[leaf(x) for x in so])
    s=so[0]; F=s.Faces(); P=[(f,f.normalAt(),f.Center()) for f in F if f.geomType()=='PLANE']
    best=None
    for f,n,c in P:
        opp=[(g,h) for g,m,h in P if m.dot(n)<-1+1e-7 and abs(g.Area()-f.Area())<1e-4*max(1,f.Area())]
        for g,h in opp:
            d=(c-h).dot(n)
            if d>1e-6 and abs(f.Area()*d-s.Volume())<1e-4*max(1,s.Volume()):
                E=_edges(g)
                side=[q for q in F if not(q.isSame(f) or q.isSame(g))]
                if E and all((q.geomType()=='PLANE' and abs(q.normalAt().dot(n))<1e-6) or q.geomType()=='CYLINDER' for q in side):
                    k=(len([1 for e in E for _ in e]),) 
                    if best is None or k>best[0]: best=(k,dict(kind='prism',origin=h.toTuple(),normal=n.toTuple(),depth=d,loops=E,vol=s.Volume()))
    if best: return best[1]
    if len(P)==len(F):
        pl=[(c.toTuple(),n.toTuple()) for f,n,c in P]; V=np.array([v.toTuple() for v in s.Vertices()])
        if all(((V-np.array(c))@np.array(n)).max()<2e-2 for c,n in pl):
            b=s.BoundingBox(); return dict(kind='convex',planes=pl,bb=[b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax],vol=s.Volume(),verts=V.tolist())
    g={}
    for f in F: g[f.geomType()]=g.get(f.geomType(),0)+1
    return dict(kind='raw',faces=g,vol=s.Volume(),shape=s)
def simplify(n):
    """flatten nested adds and cuts; drop empty tools"""
    if n.op=='leaf': return n
    k=[simplify(x) for x in n.kids]
    if n.op=='piece': r=N('piece',k,n.shape,n.lab); r.of=n.of; return r
    if n.op in('add','cut') and k[0].op==n.op and n.op=='add': k=k[0].kids+k[1:]
    elif n.op=='cut' and k[0].op=='cut': k=k[0].kids+k[1:]
    if n.op=='add':
        k=[y for x in k for y in(x.kids if x.op=='add' else [x])]
    r=N(n.op,k,None,n.lab)
    if hasattr(n,'base'): r.base=n.base
    return r
def stats(n,c=None):
    c={} if c is None else c; c[n.op]=c.get(n.op,0)+1
    if n.op=='leaf':
        l=leaf(n.shape); t='none' if l is None else l[0] if isinstance(l,tuple) else l['kind']; c[t]=c.get(t,0)+1
        if t=='raw': c.setdefault('raws',[]).append((l['faces'],round(l['vol'],1)))
        n.leaf=l
    for k in n.kids: stats(k,c)
    return c
_ft=cq.Workplane._findType
def ft(self,types,searchStack=True,searchParents=True):
    r=_ft(self,types,searchStack,searchParents)
    if r is not None and not hasattr(r,'_rec'):
        w=self
        while w is not None:
            for o in w.objects:
                if hasattr(o,'_rec') and isinstance(o,S) and abs(o.Volume()-r.Volume())<1e-6*max(1,r.Volume()): r._rec=o._rec; return r
            w=w.parent
    return r
cq.Workplane._findType=ft
