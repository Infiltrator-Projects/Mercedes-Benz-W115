"""Body dimensions and fittings for the numbered game module. Units are metres."""
from types import SimpleNamespace
from design import P,Path,json
from saloon import assemble

def config(k,v):
    f=P['series']
    coupe='coupe' in k or 'cabriolet' in k or k.startswith('c')
    amb='ambulance' in k
    form='two' if coupe else 'four'
    section=json.loads(Path(__file__).with_name(form+'.json').read_text())
    length,W,H=[x/1000 for x in section['mm']]
    m=v.get('dimensions',{})
    old=f<=112
    year=int(next(t.split()[1] for t in v['script'] if t.startswith('$AVAILABLE ')))
    late=year>=(1965 if f==110 else 1973)
    low='3_5' in k
    if coupe and f==112:H=1.395
    if low:length=4.905;H=1.410
    extra=.1 if 'lang' in k else .63 if (k.startswith('v') or amb and not old) else 0.
    L=length+extra+(.17 if amb and old else 0)
    # Length to front wheel, wheelbase, glass feet and roof joins, belt and deck.
    A,wb,B,C,U,V,base,tail={
        110:(.73,2.70,1.296,3.72,1.694,3.275,.998,1.009),
        111:(.86,2.75,1.422,3.85,1.835,3.415,1.000,1.013),
        112:(.86,2.75,1.424,3.85,1.835,3.415,.998,1.013),
        114:(.845,2.75,1.341,3.795,1.844,3.244,.932,.958),
        115:(.845,2.75,1.341,3.795,1.844,3.244,.932,.958)}[f]
    if coupe:
        B,C,U,V,base,tail=(1.505,3.891,1.954,3.408,.956,.977) if old else (1.36,3.725,1.901,3.140,.919,.942)
    # Fit screen/header stations through the upper section of the actual STL.
    # The leading and trailing glass bows project beyond the side pillars.
    import numpy as np
    z=np.array(section['spine'])/1000
    s=np.linspace(0,length,len(z))
    def extent(h):
        x=s[z>=h]
        return float(x[0]),float(x[-1])
    x1,x2=extent(1.20)
    r1,r2=extent(section['mm'][2]/1000-.073)
    U=.34*U+.66*(r1+.102)
    V=.34*V+.66*(r2-.092)
    B=.42*B+.58*(x1+.103-(U-x1-.103)*(1.20-base)/(H-.059-1.20))
    C=.42*C+.58*(x2-.127+(x2-.127-V)*(1.20-tail)/(H-.059-1.20))
    A=(.782 if coupe else .665 if f==110 else .78 if old else .764)
    C+=extra;V+=extra
    Z=A+wb+extra
    if amb:C=L-.178;V=L-(.416 if old else .387);tail=base
    lamps=[tuple(map(float,s.split()[1:4])) for s in v['script'] if s.startswith('$SIREN_POINT')]
    if amb:H=lamps[0][1]-(.105 if old else .086)
    r=m.get('wheel_radius',.339 if old else .326)
    track=m.get('track_half',[.741,.743])
    exhaust=next(tuple(map(float,t.split()[-3:])) for t in v['script'] if t.startswith('$PARTICLE_MOVEMENT '))
    return SimpleNamespace(k=k,f=f,L=L,W=W,H=H,A=A,Z=Z,B=B,C=C,U=U,V=V,low=low,late=late,rad=r,
        base=base,tail=tail,extra=extra,track=track,tyre=m.get('tyre_width',.188),old=old,
        coupe=coupe,opened='cabriolet' in k,amb=amb,beacons=lamps,exhaust=exhaust,form=section)
def base_shape(k,v,level):
    return assemble(config(k,v),level=='lod1')

def fittings_ini(k,v):
    return []

def construct(k, v, level):
    from refit import refit
    return refit(k, level, base_shape(k, v, level))
