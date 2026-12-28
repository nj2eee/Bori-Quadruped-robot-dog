"""Run with Python 3 and KiCad 10. Re-check the pin schedules and cable fanout."""
import csv, pathlib, re, os, shutil, subprocess, tempfile, xml.etree.ElementTree as ET
root=pathlib.Path(__file__).resolve().parent
cli=os.environ.get('KICAD_CLI') or shutil.which('kicad-cli') or '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli'
def check(ok,why):
    if not ok:raise ValueError(why)
def read(f):
    with f.open() as s:return list(csv.reader(s))[1:]
def run(*args):subprocess.run([cli,*args],check=True,stdout=subprocess.DEVNULL)
def netlist(folder,out):
    run('sch','export','netlist','--format','kicadxml','-o',out,folder/'BORI.kicad_sch')
    return {(i.get('ref'),int(i.get('pin'))):n.get('name') for n in ET.parse(out).findall('./nets/net') for i in n.findall('node')}
tables={}
with tempfile.TemporaryDirectory() as tmp:
    t=pathlib.Path(tmp)
    for name in ['central','leg']:
        p=root/name
        run('sch','erc','--severity-all','--exit-code-violations','-o',t/'erc',p/'BORI.kicad_sch')
        if name=='leg':
            run('pcb','drc','--refill-zones','--all-track-errors','--schematic-parity','--severity-all','--exit-code-violations','-o',t/'drc',p/'BORI.kicad_pcb')
        data=netlist(p,t/'net.xml')
        table={(r,int(i)):n for r,_,i,n,x,y in read(p/'pins.csv')}
        if name=='central':
            check(data['U1',15].startswith('unconnected-'),'VIN must be open')
            data['U1',15]=''
        check(data==table,str(set(data.items())^set(table.items())))
        tables[name]=data
        print('PASS',name,len(data),'pins match KiCad netlist. ERC clean.' if name=='central' else 'pins match KiCad netlist. ERC, DRC and parity clean.')
    orig=root.parent/'bori_pwm_rev_b'
    if orig.is_dir():
        old=netlist(orig,t/'old.xml')
    else:old=None
c=tables['central'];l=tables['leg']
def pin(n):return c['U1',n+2 if n<=12 else 41-n]
def row(d,r):return [d[k] for k in sorted(d) if k[0]==r]
sketch=root.parents[1]/'firmware/bori_body/bori_body.ino'
if not sketch.exists():sketch=root/'review/bori_body.ino.txt'
fw=sketch.read_text()
def array(name):return list(map(int,re.search(name+r'\[.*?\]\s*=\s*\{([^}]+)',fw)[1].split(',')))
servos=array('kServoPins');feet=array('kFootPins')
check(pin(int(re.search(r'kServoPowerPin\s*=\s*(\d+)',fw)[1]))=='ARM','arm')
check(row(c,'J1')==['ARM','LOOP'] and row(c,'R1')==['LOOP','RUN_OK'],'stop chain')
check(row(l,'J15')==['PWM1','PWM2','PWM3','RUN_OK','GND'],'J15')
check(row(l,'F10')==['L_FEED','L_IN'] and row(l,'J10')==['L_FEED','GND'],'feed')
for i in range(3):
    n=['L_HIP1','L_HIP2','L_KNEE'][i]
    check(row(l,'R'+str(12+i))==['PWM'+str(i+1),n] and row(l,'J'+str(11+i))==[n,'L_6V','GND'],'servo')
for i,leg in enumerate(['FL','FR','BL','BR']):
    connector='J'+str(101+i)
    cable=row(c,connector)
    check(cable==[pin(n) for n in servos[3*i:3*i+3]]+['RUN_OK','GND'],leg)
    check(row(c,'J'+str(i*10+14))==['GND','3V3',pin(feet[i])],leg+' hall')
    print('PASS',leg,connector,'to J15 pins 1–5:',*cable,'Hall D'+str(feet[i]))
if old:
    assembled={(r,i):n for (r,i),n in c.items() if r not in ('J101','J102','J103','J104')}
    old['U1',15]=''
    for g,leg in enumerate(['FL','FR','BL','BR']):
        for (r,i),n in l.items():
            if r=='J15':continue
            n=n.replace('L_',leg+'_') if n.startswith('L_') else n
            if n.startswith('PWM'):n=c['J'+str(101+g),int(n[-1])]
            assembled[r[0]+str(int(r[1:])+10*g),i]=n
    check(assembled==old,str(set(assembled.items())^set(old.items())))
    print('PASS complete Rev B pin-equivalence after joining four leg cables,',len(old),'pins')
else:print('SKIP original schematic comparison outside source tree')
pos={(r,int(i)):(int(x),int(y)) for r,_,i,n,x,y in read(root/'central/pins.csv')}
check(len(pos)==len(set(pos.values())),'double booked grid hole')
for x,y in pos.values():
    check(1<=x<=14 and 1<=y<=26 and (x,y) not in [(2,2),(13,25)],'mount or boundary')
links=read(root/'central/wires.csv')
seen={p:{p} for p in pos}
for tag,n,a,aa,b,bb,length in links:
    def key(s):
        r,i=s.split('.')
        return r,int(i)
    a,b=key(a),key(b)
    for k,grid in ((a,aa),(b,bb)):
        x,y=pos[k]
        check(grid==chr(64+x)+str(y) and n==c[k] and n,tag)
    pool=seen[a]|seen[b]
    for p in pool:seen[p]=pool
for p,n in c.items():check(seen[p]=={k for k,v in c.items() if v==n},n)
print('PASS central isolated grid, both mounting positions and',len(links),'point-to-point links')
