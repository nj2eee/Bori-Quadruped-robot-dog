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
        run('pcb','drc','--refill-zones','--all-track-errors','--schematic-parity','--severity-all','--exit-code-violations','-o',t/'drc',p/'BORI.kicad_pcb')
        data=netlist(p,t/'net.xml')
        table={(r,int(i)):n for r,_,i,n,x,y in read(p/'pins.csv')}
        if name=='central':
            for i in [*range(6,14),15]:
                check(data['U1',i].startswith('unconnected-'),str(i))
                data['U1',i]=''
        check(data==table,str(set(data.items())^set(table.items())))
        tables[name]=data
        print('PASS',name,len(data),'pins match KiCad netlist. ERC, DRC and parity clean.')

c,l=tables['central'],tables['leg']
for r,nets in [('U1',['GND','RX1','TX1','DIR','RUN_OK']+['']*8+['BUZZ','','GND','3V3','HALL_FL','HALL_FR','HALL_BL','HALL_BR','SCL','SDA','TX4','RX4','ALERT','ARM','FAULT']),
               ('U3',['DIR','DATA','TX_BUF','GND','TX1','RX1','DIR','3V3']),
               ('R61',['TX_BUF','DATA']),('J1',['ARM','LOOP']),('R1',['LOOP','RUN_OK']),
               ('J2',['GND','3V3','SDA','SCL'])]:
    for i,n in enumerate(nets,1):check(c[r,i]==n,(r,i,n))
for j in range(101,105):
    for i,n in enumerate(['DATA']*3+['RUN_OK','GND'],1):check(c['J'+str(j),i]==n,(j,i))
for i,n in enumerate(['BUS1','BUS2','BUS3','RUN_OK','GND'],1):check(l['J15',i]==n,i)
for i,key in enumerate(['L_HIP1','L_HIP2','L_KNEE']):
    check(l['R'+str(12+i),1]=='BUS'+str(i+1) and l['R'+str(12+i),2]==key,key)
    check([l['J'+str(11+i),j] for j in (1,2,3)]==[key,'L_12V','GND'], key)
print('PASS U1, U3, IMU, gate and bus fanout')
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
for p,n in c.items():
    if n:check(seen[p]=={k for k,v in c.items() if v==n},n)
print('PASS central isolated grid, both mounting positions and',len(links),'point-to-point links')
