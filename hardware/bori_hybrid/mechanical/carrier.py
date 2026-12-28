"""Regenerate the flat drill carrier and test against exported assembly triangles."""
from pathlib import Path
import csv,math,sys,json,struct,collections
out=Path(__file__).resolve().parent
holes=[]
boards=[]
for name,x,y,right in [('FL',.72,1,False),('FR',67.28,1,True),('BL',.72,35.5,False),('BR',67.28,35.5,True)]:
    boards.append((name,x,y,28,31.5))
    for u,v in [(3.5,28.5),(25.5,2.5)]:
        holes.append((name,x+(28-u if right else u),y+(31.5-v if right else v),2.4))
boards.append(('Core',30.22,.98,35.56,66.04))
for a,b in [(2,2),(13,25)]:
    holes.append(('Core',30.22+(a-.5)*2.54,.98+(b-.5)*2.54,2.4))
for i in (-1,1):
    for j in (-1,1):holes.append(('Body',48+i*28.6665,34+j*9.9872,3.4))
with open(out/'drill.csv','w') as f:
    c=csv.writer(f);c.writerow(['Mount','right_mm','down_mm','diameter_mm'])
    for label,x,y,d in holes:c.writerow([label,round(x,4),round(y,4),d])
# Subdivide at bisectors between hole columns and rows. Each tile fans
# from a round cutout to its boundary, including all T junctions.
columns=sorted(set(round(x,5) for _,x,_,_ in holes))
bounds=[0]+[(a+b)/2 for a,b in zip(columns,columns[1:])]+[96]
tiles=[];vertices=set()
for i,cx in enumerate(columns):
    hh=sorted((y,d) for _,x,y,d in holes if abs(x-cx)<.001)
    rows=[0]+[(a[0]+b[0])/2 for a,b in zip(hh,hh[1:])]+[68]
    for j,(cy,d) in enumerate(hh):
        l,r=bounds[i:i+2];t,b=rows[j:j+2]
        assert min(cx-l,r-cx,cy-t,b-cy)>d/2
        tiles.append((cx,cy,d/2,l,r,t,b))
        vertices.update([(l,t),(l,b),(r,t),(r,b)])
tri=[]
def xyz(p,z):return (round(p[0],6),round(68-p[1],6),z)
def face(a,b,c):
    A,B,C=[xyz(p,2) for p in (a,b,c)]
    if (B[0]-A[0])*(C[1]-A[1])<(C[0]-A[0])*(B[1]-A[1]):b,c=c,b
    tri.append([xyz(p,2) for p in (a,b,c)])
    tri.append([xyz(p,0) for p in (a,c,b)])
for x,y,r,l,h,t,b in tiles:
    ang=lambda p:math.atan2(p[1]-y,p[0]-x)
    outer=sorted([p for p in vertices if l<=p[0]<=h and t<=p[1]<=b],key=ang)
    for a,z in zip(outer,outer[1:]+outer[:1]):
        start=ang(a);span=(ang(z)-start)%(2*math.pi)
        count=math.ceil(span*48/(2*math.pi))
        ring=[(x+r*math.cos(start+span*i/count),y+r*math.sin(start+span*i/count)) for i in range(count+1)]
        # Split the outer edge at its angular midpoint using the inner arc.
        m=count//2
        for k in range(count):face(a if k<m else z,ring[k],ring[k+1])
        face(a,z,ring[m])
edges=collections.Counter((u,v) for pts in tri[::2] for u,v in zip(pts,pts[1:]+pts[:1]))
for u,v in edges:
    if (v,u) not in edges:
        a=(*u[:2],0);b=(*v[:2],0)
        tri.extend([[v,u,a],[v,a,b]])
edges=collections.Counter((u,v) for pts in tri for u,v in zip(pts,pts[1:]+pts[:1]))
assert all(edges[u,v]==edges[v,u]==1 for u,v in edges)
with open(out/'carrier.stl','wb') as f:
    f.write(struct.pack('<80sI',b'Bori hybrid C1 / 96 x 68 x 2 mm',len(tri)))
    for a,b,c in tri:
        p=[u-v for u,v in zip(b,a)];q=[u-v for u,v in zip(c,a)]
        n=[p[i-2]*q[i-1]-q[i-2]*p[i-1] for i in range(3)]
        f.write(struct.pack('<12fH',*[v/math.hypot(*n) for v in n],*a,*b,*c,0))
print('Closed carrier mesh, 96 x 68 x 2 mm, 14 bores')
if len(sys.argv)<2:sys.exit()
mesh=json.load(open(sys.argv[1]))
# Front is +X, left is +Y. Account for PCB and insulating hardware.
for i,(n,x,y,w,h) in enumerate(boards):
    for m,a,b,c,d in boards[:i]:
        gap=max(a-x-w,x-a-c,b-y-h,y-b-d)
        assert gap>=1.49,(n,m,gap)
print('5 substrates, minimum nominal lateral gap 1.50 mm')
def intersects(poly,limits):
    for k,(lo,hi) in enumerate(limits):
        if max(v[k] for v in poly)<lo or min(v[k] for v in poly)>hi:return False
        for wall,d in [(lo,1),(hi,-1)]:
            tmp=[]
            for a,b in zip(poly,poly[1:]+poly[:1]):
                ia=d*(a[k]-wall)>=0
                if ia:tmp.append(a)
                if ia!=(d*(b[k]-wall)>=0):
                    t=(wall-a[k])/(b[k]-a[k])
                    tmp.append([x+(y-x)*t for x,y in zip(a,b)])
            if not tmp:return False
            poly=tmp
    return True
for name,x,y,z0,z1 in [('carrier + hardware',34,48,2.5,12.5),('boards + parts',33.03,47.28,12.5,35.1)]:
    hits=[]
    for k,(v,f) in mesh.items():
        if not k.startswith(('body_','hip_','raspi_support','battery_support','bottom_support','back_cover','front_cover','face')):continue
        if any(intersects([v[i] for i in p],[(-x-.5,x+.5),(-y-.5,y+.5),(z0-.5,z1+.5)]) for p in f):hits.append(k)
    print(name,'with 0.5 mm reserve, static triangle intersections:',hits)
    assert not hits
for k in ['body_fl','body_fr','body_bl','body_br']:
    v,f=mesh[k]
    x=9.9872*(1 if k[5]=='f' else -1);y=28.6665*(1 if k[6]=='l' else -1)
    # Measure the through region between the hex and head recesses.
    pts=[(a,b) for a,b,c in v if abs(c+8.426)<.01 and math.hypot(a-x,b-y)<2.2]
    assert len(pts)>=24
    print(k,'axis',x,y,'min bore vertex radius',round(min(math.hypot(a-x,b-y) for a,b in pts),3))
print('Not modelled: real servos, plugs and cables, electronics beyond the height budget, battery, seated lids, loads or tolerance stack.')
