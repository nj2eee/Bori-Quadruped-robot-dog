"""Check leg PCB via placement and local return paths.
Run after saving refilled zones in KiCad 10. No electrical rating is implied.
"""
from collections import deque
from pathlib import Path
import math
import re

root = Path(__file__).resolve().parent
board = (root / 'BORI.kicad_pcb').read_text()


def blocks(text, kind):
    return re.findall(r'^\t\(' + kind + r'\b.*?^\t\)', text, re.S | re.M)


def require(condition, issue):
    if not condition:
        raise RuntimeError(issue)


def pair(s, name):
    m = re.search(r'\(' + name + r' ([\d.-]+) ([\d.-]+)', s)
    return float(m[1]), float(m[2])


require(len(blocks(board, 'footprint')) == 16, 'Component count')
require(board.count('(type "copper")') == 2 and board.count('(thickness 0.07)') == 2
        and not re.search(r'"In\d+.Cu"', board), 'Stackup')
print('PASS  16 footprints, two 70 um copper layers,',len(blocks(board,'via')), 'vias')

# Check open drill proximity to exposed component pads, including same-net pads.
pads, drills, points = [], [], {}
for fp in blocks(board, 'footprint'):
    x, y = pair(fp, 'at')
    ref = re.search(r'\(property "Reference" "(.*?)"', fp)[1]
    for pad in re.findall(r'\n\t\t\(pad .*?\n\t\t\)', fp, re.S):
        dx, dy = pair(pad, 'at')
        w, h = pair(pad, 'size')
        p = x + dx, y + dy
        pads.append((*p, w/2, h/2))
        points[ref, int(pad.split('"')[1])] = p
        hole = re.search(r'\(drill ([.\d]+)', pad)
        if hole:
            drills.append((*p, float(hole[1])/2))
for via in blocks(board, 'via'):
    x, y = pair(via, 'at')
    drills.append((x, y, .15))
    for u, v, w, h in pads:
        require(math.hypot(max(0,abs(x-u)-w),max(0,abs(y-v)-h)) > .15,
                f'Via overlaps pad at {x},{y}')
print('PASS  No via drill overlaps a component pad')

# Rasterize the actual bottom GND fill by even-odd scanline intersections.
# Ignore other layers and subtract every via and through-hole bore. Check
# continuity inside each branch alone so a return via another leg cannot pass.
z, = [z for z in blocks(board, 'zone') if '(layer "B.Cu")' in z and '(net "GND")' in z]
polygons = []
for piece in z.split('(filled_polygon')[1:]:
    poly = [(float(x),float(y)) for x,y in re.findall(r'\(xy ([.\d]+) ([.\d]+)\)',piece)]
    polygons.extend(zip(poly,poly[1:]+poly[:1]))
for base in (10,):
    x0,y0 = points[f'J{base}',2]
    scale = 20
    xmax,ymax = 14*scale,23*scale
    edges = [(x,y,u,v) for (x,y),(u,v) in polygons if max(y,v)>=y0-2 and min(y,v)<=y0+21]
    copper = set()
    for j in range(ymax):
        b = y0-2+(j+.5)/scale
        cuts = sorted(x+(b-y)*(u-x)/(v-y) for x,y,u,v in edges if (y>b)!=(v>b))
        for left,right in zip(cuts[::2],cuts[1::2]):
            lo = max(0,math.ceil((left-x0+2)*scale-.5))
            hi = min(xmax,math.ceil((right-x0+2)*scale-.5))
            copper.update((i,j) for i in range(lo,hi))
        for x,y,r in drills:
            if abs(b-y)<r:
                d = math.sqrt(r*r-(b-y)**2)
                for i in range(math.floor((x-d-x0+2)*scale),math.ceil((x+d-x0+2)*scale)):
                    copper.discard((i,j))
    def sample(x,y):
        return round((x-x0+2)*scale),round((y-y0+2)*scale)
    start = sample(x0+1.4,y0)
    require(start in copper, f'J{base} return pad')
    seen = {start}
    q = deque(seen)
    while q:
        i,j = q.popleft()
        for p in ((i-1,j),(i+1,j),(i,j-1),(i,j+1)):
            if p in copper and p not in seen:
                seen.add(p)
                q.append(p)
    for n in (base+1,base+2,base+3):
        x,y = points[f'J{n}',3]
        require(sample(x,y+.65) in seen,f'J{n} local ground connection')
    print(f'PASS  J{base} return reaches J{base+1}–J{base+3} in local bottom fill (0.05 mm grid)')
