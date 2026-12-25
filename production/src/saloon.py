"""Retopology from metric Automotive-Lab sections. Y up, S measured from the front bumper."""
from shape import *
from functools import lru_cache
def sat(x):return max(0.,min(1.,x))
def mix(a,b,t):return a+(b-a)*t
def smooth(t):
 t=sat(t);return t*t*(3-2*t)
def sym(a):return [-v for v in a[:0:-1]]+a
def assemble(p,far):
 init(p,far)
 f,L,T,B,C,U,V,r=p.f,p.L,p.W/2,p.B,p.C,p.U,p.V,p.rad
 fn,rr=.119,L-.123
 old,formal=p.old,p.old and not p.coupe
 ax=[p.A,p.Z];base=.257 if old else .232
 data=p.form
 # Clamp the effects of camera pitch and mirrors. De-stretch longer cars at
 # the door section, keeping the same front and rear pressings.
 @lru_cache(None)
 def sample(key,t,row=None):
  q=data[key] if row is None else data[key][row]
  x=sat(t)*(len(q)-1);i=min(int(x),len(q)-2)
  return .001*mix(q[i],q[i+1],x-i)
 def pos(s):return (s-min(max(s-2.49,0.),p.extra))/(L-p.extra)
 def bound(x,a):return max(-a,min(a,x))
 @lru_cache(None)
 def belt(s):
  if s<B:
   a=(s-fn)/(B-fn)
   start=(.907 if f==110 else .875 if p.low else .914 if old else .876)
   h=mix(start,p.base,sat(a)**.64)
   z=sample('spine',.046+.209*a)
   guide=mix(sample('spine',.046),sample('spine',.255),a)
   return h+(.64*bound(z-guide,.028)-.016*(1-a)**7)*max(0,1-a**5)
  if s>C:
   t=sat((s-C)/(rr-C))
   if p.amb:return p.tail-.015*t
   h=mix(p.tail,.919 if formal else .886 if old else .884,t**1.5)
   z=sample('spine',.824+.127*t)
   return h+.48*bound(z-mix(sample('spine',.824),sample('spine',.951),t),.028)-.01*t**6
  return mix(p.base,p.tail,(s-B)/(C-B))
 @lru_cache(None)
 def widths(s):
  t=pos(s)
  return [bound(sample('widths',t,i)-sample('widths',.5,i),.034) for i in range(3)]
 def tip(s):
  return max(0,1-(s-fn)/.48)**2,max(0,1-(rr-s)/.48)**2
 def station(s,t):
  a,b=tip(s)
  return s+(.074*a-.077*b)*abs(t)**4
 def fin(s):
  return (.120 if formal else .03 if old else .009)*smooth((s-p.Z+.32)/1.23)*(not p.amb)
 @lru_cache(None)
 def width(s,y):
  t=pos(s);a,b=tip(s)
  lo,mid,hi=widths(s)
  x=mix(lo,mid,sat((y-.40)/.28)) if y<.68 else mix(mid,hi,sat((y-.68)/.17))
  u=sat((belt(s)-y)/(belt(s)-base))
  flare=sum(.009*smooth(1-abs(s-g)/.57) for g in ax)
  return T-.012-.080*a-.074*b-.018*(2*t-1)**2+.28*x+flare-.084*u**3-.025*(1-u)**6+.009*smooth((y-.72)*48)
 def height(s,t):
  v=abs(t)
  brow=smooth((B-s)/(B-fn))**2*smooth((v-.715)/.14)*(1-smooth((v-.90)/.1))
  wing=fin(s)*smooth((v-.805)/.162)+(.035 if f!=110 else .014)*brow
  center=(.043 if old else .029)*smooth((B-s)/.92)
  cut=(.023 if old else .014)*smooth((B-s)/.45)
  return belt(s)+.016*(1-v*v)+center*(1-smooth((v-.34)/.45))-cut*smooth((v-.69)/.098)*(1-smooth((v-.77)/.114))+wing-(.036 if formal else .043)*v**15
 def deck(s,t):
  return t*width(s,height(s,1)),height(s,t),station(s,t)
 span=r+.053
 def opening(s):
  for j,g in enumerate(ax):
   t=abs(s-g)/span
   if t<1:
    roundness=2.35 if j==0 else 2.95
    peak=2*r+(.052 if j==0 else .008 if old else .028)
    return base+(peak-base)*(1-t**roundness)**.52
  return base
 arcs=[[g+span*sin(t) for t in seq(20,10,-pi/2,pi/2)] for g in ax]
 intervals=[(fn,ax[0]-span),(ax[0]+span,ax[1]-span),(ax[1]+span,rr)]
 ss=sorted(set([B+.014]+doors(p)+[ax[1]-.103]+sum(arcs,[])+list(lin(fn,ax[0]-span,5 if not far else 3))+list(lin(ax[0]+span,ax[1]-span,13 if not far else 5))+list(lin(ax[1]+span,rr,9 if not far else 5))+[B,C]))
 ss=[v for i,v in enumerate(ss) if i==0 or v-ss[i-1]>.00005]
 def flank(d,s,h,off=0):return d*(width(s,h)+off),h,station(s,1)
 def wall(d,s,v):return flank(d,s,mix(opening(s),height(s,1),v))
 def side_uv(d,s,v):
  # Isolate the continuous painted area. Service cars retain the centre lettering.
  if p.amb or p.beacons:
   u=interp(s,[0,B+.014,doors(p)[0],ax[1]-.103,L],[0,.302,.523,.743,1])
  else:u=.018+.255*s/L
  q=.90-.62*(wall(d,s,v)[1]-base)/.876
  return (u if d>0 else 1-u,1-q if d<0 and old else q)
 for d in (-1,1):
  nm='left' if d>0 else 'right'
  patch(nm,ss,[0,.48,.87,1] if far else [0,.08,.26,.52,.715,.739,.79,.926,1],lambda s,v:wall(d,s,v),(d,0,0),
        lambda s,v:side_uv(d,s,v))
  for g,arc in zip(ax,arcs):
   patch('well',arc,S,lambda s,u:(d*mix(width(s,opening(s)),.53,u),opening(s),station(s,1)),lambda q:([0,r,g]-q)*[0,1,1],lambda s,u:((s-g)*.49/span+.5,u))
   patch('well',arc,S,lambda s,u:(d*.53,mix(base,opening(s),u),station(s,1)),(d,0,0),lambda s,u:((s-g)*.49/span+.5,u))
   if not far:
    pipe('chrome' if f==112 or p.coupe and old else 'roof',[flank(d,s,opening(s),.001)for s in arc],.012,(1,0,0),5,.008)
  if not far:
   for y,a,b,size,n in [(.272,ax[0]+span,ax[1]-span,.018,'sill'),(.778 if old else .752,fn+.05,rr-.037,.009,'chrome' if (p.coupe or f in (112,114,115)) else 'roof')]:
    pipe(n,[flank(d,s,y,.006)for s in lin(a,b,30)],size,k=5,w=.008)
   if f==112:pipe('chrome',[flank(d,s,.345,.006) for s in lin(ax[0]+span,ax[1]-span,13)],.017,k=5,w=.009)
   for edge in [B+.014]+doors(p)+([] if p.coupe else [ax[1]-.103]):
    a=base+.023
    if opening(edge)>a:a=opening(edge)+.006
    pipe('black',[flank(d,edge+.014*sin(pi*u),mix(a,height(edge,1)-.003,u),.002) for u in lin(0,1,11)],.004,(1,0,0),4)
   for edge in doors(p)+([] if p.coupe else [ax[1]-.103]):
    s=edge-.162;y=belt(s)-.126
    pipe('black',[flank(d,s+i,y,.006) for i in [-.091,.091]],.018,k=6,w=.009)
    pipe('handle',[flank(d,s+i,y+.005,z) for i,z in [(-.086,.01),(-.068,.036),(.058,.036),(.081,.012)]],.015,k=7,w=.014)
    tube('chrome',flank(d,s+.094,y,.005),flank(d,s+.094,y,.03),.018,9,'silver')
 box('underside',(0,base+.035,L/2),(1.08,.07,L-.30))
 for a,b in intervals:
  patch('underside',lin(a,b,6),[-1,0,1],lambda s,t:(t*width(s,base),base,station(s,t)),(0,-1,0),lambda s,t:(s/L,.5+.49*t))
 across=sym([0,.68,.87,.96,1] if far else [0,.28,.46,.58,.68,.73,.765,.807,.85,.901,.944,.977,.994,1])
 for name,a,b in [('bonnet',fn,B),('roof',B,C),('boot',C,rr)]:
  pts=sorted(set([a,b]+[s for s in ss if a+.0001<s<b-.0001]))
  if name=='roof':
   # Preserve the shoulder reveals beneath the side glazing.
   for d in (-1,1):
    patch(name,pts,[d*t for t in across if t>=.68],deck,(0,1,0),lambda s,t:(s/L,.5+.49*t))
  elif name!='roof':
   patch(name,pts,across,deck,(0,1,0),lambda s,t:((s-a)/(b-a),.5+.49*t))
   if not far:
    for d in (-1,1):
     pipe('black',[deck(s,d*((.745+.031*(s-fn)/(B-fn)) if name=='bonnet' else .812)) for s in pts],.0036,k=4)
     if formal and name=='boot':
      pipe('chrome',[deck(s,d*.965) for s in pts],.008,k=5)
 for s,d in [(fn,1),(rr,-1)]:
  def wallend(t,u):
   h=mix(base,height(s,t),u)
   return t*width(s,h),h,station(s,t)
  patch('nose' if d==1 else 'tail',across,[0,.4,.78,1],wallend,(0,0,-d),lambda t,u:(.5+d*.492*t,1-u))
 cabin(p,far,deck,belt,flank,sample)
 fittings(p,far,fn,rr,flank,deck)
 for j,g in enumerate(ax):
  for d in (1,-1):wheel(d,g,r,p.track[j],p.tyre,'hub',axle=j)
 return export(None,None,L)
def doors(p):
 if p.coupe:return [p.B+1.349]
 if p.extra>.3:return [p.B+.988,p.B+1.626] if not p.amb else [p.B+.988]
 return [p.B+1.02]

def cabin(p,far,deck,belt,flank,sample):
 B,C,U,V,H,T=p.B,p.C,p.U,p.V,p.H,p.W/2
 formal=p.old and not p.coupe
 amb=p.amb
 # True roof width is constrained by the drip rail in the end views.
 # Lab silhouettes include perspective taper, which otherwise narrows the roof.
 g0=T-(.094 if amb else .142 if p.old else .115)
 g1=T-(.192 if amb else .268 if formal else .281 if p.old else .244)
 glassTop=(1.425 if p.old else 1.431) if amb else H-(.085 if formal else .090)
 def wid(v):
  raw=sample('greenhouse',mix(p.base,glassTop,v)/H)
  x=mix(g0,g1,v)+.014*sin(pi*v)
  return x+.46*max(-.065,min(.043,raw-x+.020))*sin(pi*v)
 def upper(t):
  if amb:return glassTop-.012*(2*t-1)**4
  a,b=U/p.L,(V-p.extra)/(p.L-p.extra)
  m=sample('spine',mix(a,b,t))-p.form['mm'][2]*.001
  return glassTop+.43*max(-.065,min(m,0.))-.008*(2*t-1)**4
 def coord(t,v):
  a=mix(B,U,v)-.016*sin(v*pi)
  z=mix(C,V,v)+.027*sin(v*pi)
  return mix(a,z,t)
 def frame(d,t,v):
  s=coord(t,v)
  h=mix(belt(s)+.005,upper(t),v)
  return np.array([d*wid(v),h,s])
 def screen(d,u,v):
  x,h,s=frame(1,0 if d>0 else 1,v)
  q=(1-u*u)
  return np.array([x*u,h+(.022+.027*v)*q**.83,s-d*(.115 if d>0 else .055 if amb else .133)*(1-.30*v)*q**.83])
 angles=seq(16,8,-1,1)
 levels=seq(8,4)
 group('glass')
 for d in (1,-1):
  if d<0 and p.opened:continue
  patch('wind' if d>0 else 'rear',angles,levels,lambda u,v:screen(d,u,v),(0,.5,-d),lambda u,v:(.5+.493*d*u,1-v))
  for v in S:
   pipe('chrome',[screen(d,u,v) for u in angles],.014 if v==0 else .018,k=4 if far else 6)
  for side in [-1,1]:
   pipe('chrome',[screen(d,side,t) for t in levels],.024,(1,0,0),4 if far else 7,.019)
  def apron(u,v):
   a=deck(B if d>0 else C,u*g0/(T-.04))
   b=screen(d,u,0)
   return [b[0],mix(a[1]-.006,b[1],v),mix(a[2]-.17*d,b[2],v)]
  patch('cowl' if d>0 else 'boot',angles,S,apron,(0,1,0),lambda u,v:(.5+.49*u,v))
  if p.opened:
   patch('wind',angles,levels,lambda u,v:screen(d,u,v),(0,-.5,d),lambda u,v:(.5+.493*d*u,1-v))
  if amb and d<0 and not far:
   pipe('chrome',[screen(d,0,v) for v in levels],.015,(1,0,0),5)
   pipe('black',[(0,y,p.L-.128) for y in [.434,.957]],.007,(1,0,0),4)
  if not far and d>0:
   for j in (-.43,.43):
    pipe('black',[screen(d,j+t,.079+.048*t)+[0,.008,-.008] for t in lin(-.37,.37,8)],.007,k=4)
 if p.opened:
  interior(p,far,g0)
  return
 group('body')
 # Each roof row has the same boundary vertices as the upper glass.
 def lid(t,u):
  a,b=screen(1,u,1),screen(-1,u,1)
  if amb:
   rise=(H-glassTop-.061)*min(1.,(max(0,t)/.129)**.55)*min(1.,((1.-t)/.079)**.58)
   top=mix(a[1],b[1],t)+rise*(1-.16*u**8)+.023*(1-u**4)*sin(t*pi)
   return (g1-.087*rise)*u,top,mix(a[2],b[2],t)
  h=upper(t)
  arch=1-u*u
  w=sin(t*pi)
  drop=sample('crown',g1*abs(u)/T)-sample('crown',0.)
  correction=max(-.031,min(.012,drop+.025*u*u))
  middle=mix(mix(a[1],b[1],t),H,w**.67)
  top=h+(.049*arch**.83)*(1-w**.67)+(middle-h)*w**.67*(1-.36*u*u-.64*u**8)+.32*correction*arch*w
  return g1*u,top,mix(a[2],b[2],t)
 rows=([0,.012,.038,.075,.105,.129,.20,.38,.64,.822,.921,.95,.981,1.] if amb else list(seq(18,8)))
 panel=sym([0,.53,.87,1] if far else [0,.24,.48,.69,.83,.91,.964,.987,1])
 patch('roof',rows,panel,lid,(0,1,0),lambda t,u:(t,.5+.49*u))
 for d in [-1,1]:
  if amb:
   patch('roof',rows,S,lambda t,v:(mix(d*g1,lid(t,d)[0],v),mix(upper(t),lid(t,d)[1],v),coord(t,1)),(d,0,0),lambda t,v:(t,v))
  if not far:
   pipe('chrome',[lid(t,d) for t in rows],.009,(1,0,0),5,.01)
  # Widen the C pillars at the belt, retain quarterlights and a pillarless coupe.
  def pillar(v):return mix(.043 if amb else .095 if formal else .132 if p.coupe else .122,.063 if amb else .10 if formal else .137,v)
  def end(v):return 1-pillar(v)
  def start(v):return .013+.013*v
  def side(u,v):return frame(d,mix(start(v),end(v),u),v)
  for a,b in [(lambda v:0,start),(end,lambda v:1)]:
   patch('roof',seq(4,2),levels,lambda u,v:frame(d,mix(a(v),b(v),u),v),(d,0,0),lambda u,v:(u,v))
  group('glass')
  if amb:
   cuts=[(0,.35),(.35,1)]
  else:cuts=[(0,1)]
  for start0,end0 in cuts:
   glass=('extraL' if d>0 else 'extraR') if amb and start0 else ('sideL' if d>0 else 'sideR')
   patch(glass,seq(14,5),levels,lambda u,v:side(mix(start0,end0,u),v),(d,0,0),lambda u,v:(u if d>0 else 1-u,1-v))
  group('body')
  for v in S:
   path=[frame(d,t,v) for t in seq(17,7)]
   pipe('chrome',path,.012 if v else .017,(0,1,0),5,.015)
   def lip(t,u):
    a=frame(d,t,0)
    return [a[0]+d*.016*u,a[1]-.05*u,a[2]]
   if not v:patch('roof',seq(16,5),S,lip,(d,.1,0),lambda t,u:(t,u))
  # Maintain vertical pillars as the roof tapers.
  for which in (start,end):
   pipe('chrome',[frame(d,which(v),v) for v in levels],.012,(1,0,0),5)
  def locate(s,v):
   a=coord(0,v);b=coord(1,v)
   return frame(d,(s-a)/(b-a),v)
  pillars=[]
  if not p.coupe:
   pillars=[(s,.038) for s in doors(p)]
  elif not far:pillars=[(doors(p)[0],.008)]
  if not p.late or p.old:pillars.append((B+(U-B)+.075,.011))
  if (formal or p.extra>.3) and not amb:pillars.append((V-.204 if not amb else V-.88,.012 if not amb else .034))
  for s,size in pillars:
   def bar(u,v):
    q=locate(s+u*size+.012*v,v)
    return q+[d*.006,0,0]
   patch('black' if size>.025 else 'chrome',[-1,1],levels,bar,(d,0,0),lambda u,v:(.5+.47*u,v))
   if not far:
    for u in ([-1,1] if size>.025 else [0]):
     pipe('chrome',[bar(u,v) for v in levels],.008,(1,0,0),4)
  if not far and formal and not amb:
   for i in range(3):
    pipe('black',[frame(d,end(v)+.023+i*.012,v)+[d*.004,0,0] for v in [.238,.515]],.004,(1,0,0),4)
 if not far and amb:
  pipe('chrome',[lid(.13,u) for u in angles],.008,k=4)
def interior(p,far,g0):
 B,C=p.B,p.C
 group('body')
 for side in [-1,1]:
  box('black',(side*.63,.752,C-.347),(.278,.068,.847))
  box('extraL',(side*.481,.577,(B+C)/2),(.071,.355,C-B))
  def rail(t,u):
   return (side*(g0+u*.069),p.base+.012+t*.018-.025*u,B+t*(C-B))
  patch('roof',S,S,rail,(0,1,0))
 for d in [-1,1]:
  pipe('chrome',[(d*g0,p.base+.012,mix(B,C,u))for u in S],.02,k=5)
  box('extraL',(d*(g0-.021),.885,(B+C)/2),(.058,.205,C-B))
 box('black',(0,.510,(B+C)/2),(1.005,.19,C-B))
 box('extraL',(0,.821,B+.126),(1.56,.259,.36))
 for j,s in enumerate([B+.77,B+1.402]):
  for d in [-1,1]:
   w=.552 if j==0 else .528
   c=d*(.306 if j else .376)
   box('extraL',(c,.673,s),(w,.167,.482))
   def seat(u,v):
    return c+u*w*(.50-.07*v**3),.706+.385*v-.03*u**6,s+.144+.122*v+.052*u*u
   patch('extraL',seq(9,4,-1,1),seq(6,3),seat,(0,.2,-1),lambda u,v:(.5+.48*u,v))
   patch('extraR',seq(9,4,-1,1),S,lambda u,v:np.array(seat(u,v))+[0,0,.085],(0,.1,1),lambda u,v:(.5+.48*u,v))
   for u in [-1,1]:
    patch('extraL',S,S,lambda t,v:np.array(seat(u,v))+[0,0,.085*t],(u,0,0))
   patch('extraL',seq(9,4,-1,1),S,lambda u,t:np.array(seat(u,1))+[0,0,.085*t],(0,1,0),lambda u,t:(.5+.48*u,t))
   if not far:pipe('sill',[seat(u,1) for u in lin(-1,1,12)],.009,k=5)
 box('black',(0,.988,C-.225),(1.52,.102,.436))
 for z in [C-.349,C-.243,C-.136]:
  pipe('black',[(u*.751,1.04-.034*u**6,z+.081*u*u) for u in seq(12,6,-1,1)],.055,k=6,w=.075)
 if not far:
  center=np.array([.389,.923,B+.418])
  def rim(t):return center+[.181*sin(t),.142*cos(t),-.106*cos(t)]
  pipe('black',[rim(t) for t in lin(0,2*pi,25)],.016,(0,.6,.8),6)
  for t in [1.57,4.71,pi]:tube('silver',center,rim(t),.01)
  tube('black',center,center+[0,-.14,-.195],.037,10,'chrome')

def points(p):
 f=p.f
 # Visible centres and indicator positions in model coordinates.
 nose=(.696,.717,.099) if f==110 else (.694,.72,.092) if p.old else (.699,.702,.093)
 if f==110:blink=(.698,.522,.104) if p.late else (.794,1.031,p.B-.242)
 elif p.old:blink=(.694,.844,.09)
 else:blink=(.70,.829 if p.late or f==114 else .595,.09)
 lamp=(.673,.586,p.L-.10) if f==110 else (.609,.621,p.L-.098) if p.old else (.626,.621,p.L-.091)
 rear=(.748,lamp[1]+.019,p.L-.103)
 return nose,blink,lamp,rear

def fittings(p,far,fn,rr,flank,deck):
 group('body')
 f,L,T=p.f,p.L,p.W/2
 old=p.old
 head,blink,back,turn=points(p)
 # Build bezelled units in the local X/Y plane. Lenses have real depth.
 def unit_lens(n,centre,w,h,d=1,power=2.,slope=.0,mapping=None,bez=.01,depth=.094,skew=0.):
  x,y,s=centre
  angles=lin(0,2*pi,13 if far else 25)
  def powercos(v):return math.copysign(abs(v)**(2./power),v)
  def lens(a,t):
   u=powercos(cos(a));v=powercos(sin(a))
   xx=x+t*w*.5*(u+v*skew)
   return xx,y+t*h*.5*v,s+d*(slope*(abs(xx)-abs(x))+.021*t*t)
  def tex(a,t):
   u=.5+.478*t*powercos(cos(a))*(1 if x>0 else -1)
   v=.5-.478*t*powercos(sin(a))
   return (u,v) if not mapping else mapping(u,v)
  patch(n,angles,[0,1] if far else [0,.77,1],lens,(0,0,-d),tex)
  edge=[lens(a,1.)for a in angles]
  patch('chrome',range(len(edge)),S,lambda i,t:np.array(edge[i])+[0,0,d*depth*t],lambda q:(q-[x,y,s])*[1,1,0],lambda i,t:(i/(len(edge)-1),t))
  if not far:pipe('chrome',edge,bez,(0,0,1),6,.012)
 def star(x,y,s,r):
  path=[(x+r*cos(a),y+r*sin(a),s)for a in lin(0,2*pi,23)]
  pipe('chrome',path,.004,(0,0,1),5,.0032)
  for a in [pi/2,pi*7/6,pi*11/6]:
   tube('silver',(x,y,s),(x+r*cos(a),y+r*sin(a),s),.004,5)
 gw=.536 if f==110 else .657 if p.low else .566 if old else .667 if p.late else .603
 gt=.956 if f==110 else .934 if p.low else .995 if old else .874 if p.late else .902
 gb=.461 if old else .453
 gu=seq(14,6,-1,1);gv=seq(10,4)
 def grill(u,v):
  a=abs(u)
  return (.50*gw*u*(1-.07*(v**7+(1-v)**8)),mix(gb+.009*a**6,gt-.020*a**2-.033*a**12,v),.036+.042*a**1.52+.022*v)
 patch('grille',gu,gv,grill,(0,0,-1),lambda u,v:(.5+.49*u,.99-.98*v))
 edge=[grill(u,0)for u in gu]+[grill(1,v)for v in gv[1:]]+[grill(u,1) for u in gu[-2::-1]]+[grill(-1,v)for v in gv[-2::-1]]
 patch('chrome',range(len(edge)),S,lambda i,t:np.array(edge[i])+[0,-.031*t,t*.114],lambda q:(q-[0,.705,.063])*[1,1,0],lambda i,v:(i/(len(edge)-1),v))
 pipe('chrome',edge,.019,(0,0,1),4 if far else 7,.021)
 if not far:
  for v in lin(.14,.86,6):
   pipe('silver',[np.array(grill(u,v))+[0,0,-.004]for u in gu],.0045,k=4)
  pipe('chrome',[grill(0,v)for v in gv],.008,(1,0,0),6)
  tube('chrome',(0,gt,.081),(0,gt+.047,.081),.013,8,'silver')
  star(0,gt+.085,.081,.044)
  star(0,.797,L-.112,.056)
  pipe('chrome',[(-.371,.752,L-.11),(0,.752,L-.098),(.371,.752,L-.11)],.012,k=5)
 for d in [1,-1]:
  # Full-width wraparound impact bar with a separate rubber strip.
  h=.417 if d==1 else .424
  def rail(t,o=0):
   return (t*(T-.061+o),h,(.061+.062*t*t+.122*t**14-o) if d==1 else L-(.062+.069*t*t+.137*t**14-o))
  def wrap(o):
   a=rail(-1,o);b=rail(1,o)
   return [(a[0],h,a[2]+d*.195),(a[0],h,a[2]+d*.061)]+[rail(t,o)for t in sym([0,.57,.81,.94,1] if far else [0,.2,.36,.56,.7,.79,.85,.902,.939,.971,1])]+[(b[0],h,b[2]+d*.061),(b[0],h,b[2]+d*.195)]
  for q in (-1,1):
   box('black',(q*.471,h,.118 if d==1 else L-.118),(.117,.066,.145))
  pipe('chrome',wrap(0),.057,k=6 if far else 10,w=.058)
  if not far:
   pipe('black',wrap(.052),.019,k=6,w=.012)
   pipe('sill',[(x,y-.046,s) for x,y,s in wrap(.018)],.011,k=4,w=.024)
   if (old and f!=110) or (f==114 and not p.late):
    for side in (-1,1):
     path=[rail(u*side)for u in lin(.417,.984,12)]
     pipe('chrome',[(x,y+.098,s)for x,y,s in path],.029,k=6,w=.041)
  # The licence plate is below the grille and between the rear lamps.
  ph=.354 if d==1 else .599
  z=.011 if d==1 else L-.061
  box('black',(0,ph,z),(.491,.133,.02),{(2,-d):'plate'})
  if d<0:box('sill',(0,ph,L-.1),(.459,.105,.077))
  def at(pt):return (d*pt[0],pt[1],pt[2])
  if f==110:
   unit_lens('lamps',at(head),.240,.241,1,2,.13,lambda u,v:(.045+.418*u,.064+.872*v),.016)
   if p.late:
    unit_lens('lamps',at(blink),.188,.087,1,3,.11,lambda u,v:(.728+.26*u,.195+.61*v),.008)
   else:
    unit_lens('guard',at(blink),.076,.038,1,2,.08,None,.004,.097)
    box('chrome',(d*.794,1.007,p.B-.183),(.085,.048,.139))
  elif old:
   unit_lens('lamps',at(head),.21,.353,1,2.86,.18,lambda u,v:(.355+.289*u,.014+.963*v),.014)
   if not far:
    unit_lens('lamps',at(blink),.139,.044,1,2.4,.16,lambda u,v:(.898+.078*u,.07+.78*v),.005,.024)
  else:
   unit_lens('square',at(head),.222,.324,1,3.68,.171,lambda u,v:(.23+.54*u,.017+.965*v),.014)
   unit_lens('guard',at(blink),.19,.062,1,4.,.162,None,.006,.058)
   if not far and f==114:
    unit_lens('square',(d*.434,.60,.1),.133,.133,1,2,.055,lambda u,v:(.26+.48*u,.02+.956*v),.009)
  unit_lens('lampL' if d==1 else 'lampR',at(back),.268 if f==110 else .371 if old else .398,.103 if f==110 else .141,-1,4.5,.093,None,.009,.115,-.15*d if old else 0)
  if not far:
   bx,by,bs=at(back)
   if p.late and not old:
    for dy in [-.045,-.02,.005,.03,.055]:
     pipe('lampR',[(bx+.17*d*t,by+dy,bs-.014-.015*t)for t in [-1,0,1]],.005,k=4)
   if old and not p.coupe and f!=110:
    unit_lens('lampR',(d*.788,.805,L-.158),.055,.149,-1,3,.20,None,.005,.063)
   # Stalks are attached to the doors beneath the lower glass reveal.
   s=p.B+.196;y=p.base+.094
   a=flank(d,s,p.base-.062,-.01);b=(d*(T+.058),y-.014,s-.039)
   tube('chrome',a,b,.016,8)
   x=d*(T+.066)
   unit_lens('mirror',(x,y,s-.007),.141,.106,-1,2.2 if old else 3.45,.23,None,.008,.037)
   unit_lens('silver',(x,y,s-.054),.14,.104,1,2.2 if old else 3.45,-.23,None,.008,.04)
 for x,y,z in p.beacons:
  s=L/2-z
  tube('black',(x,p.H-.079,s),(x,y-.060,s),.078,12,'black')
  tube('blue',(x,y-.059,s),(x,y+.033,s),.063,13,'blue')
  tube('chrome',(x,y-.067,s),(x,y-.052,s),.069,12)
 x,y,z=p.exhaust;s=L/2-z
 box('underside',(x,.258,s-.405),(.124,.079,.288))
 tube('silver',(x,y+.048,s-.562),(x,y,s),.031,9,'black')
