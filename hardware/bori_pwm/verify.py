#!/usr/bin/env python3
"""Cross-check the exported schematic against the body sketch and PCB."""
import os
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(__file__).resolve().parent
cli = os.environ.get('KICAD_CLI') or shutil.which('kicad-cli') or '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli'
sketch = (root.parents[1]/'firmware/bori_body/bori_body.ino').read_text()


def run(*args):
    subprocess.run([cli, *args], cwd=root, check=True)


def array(name):
    block = re.search(name+r'\[.*?\]\s*=\s*\{([^}]+)\}', sketch)[1]
    return [int(pin) for pin in block.split(',')]


def check(ref, *nets):
    actual = [connections.get((ref, i+1)) for i in range(len(nets))]
    if actual != list(nets):
        raise ValueError(f'{ref}: expected {nets}, found {actual}')


with tempfile.TemporaryDirectory() as temp:
    path = Path(temp)
    run('sch', 'erc', '--exit-code-violations', '-o', path/'erc.txt', 'BORI.kicad_sch')
    run('pcb', 'drc', '--refill-zones', '--all-track-errors', '--schematic-parity',
        '--exit-code-violations', '-o', path/'drc.txt', 'BORI.kicad_pcb')
    run('sch', 'export', 'netlist', '--format', 'kicadxml', '-o', path/'net.xml', 'BORI.kicad_sch')
    xml = ET.parse(path/'net.xml')

connections = {(node.get('ref'),int(node.get('pin'))):net.get('name')
               for net in xml.findall('./nets/net') for node in net.findall('node')}
# PJRC 4.0 top side, USB up. U1 sockets numbered top-down, left then right.
def gpio(n):
    return connections['U1',n+2 if n<=12 else 41-n]


pwm, feet = array('kServoPins'), array('kFootPins')
if len(set(pwm+feet)) != 16 or len(pwm)!=12 or len(feet)!=4:
    raise ValueError('Unexpected PWM or Hall pin allocation')
for g,leg in enumerate(['FL','FR','BL','BR']):
    k = (g+1)*10
    for j,joint in enumerate(['HIP1','HIP2','KNEE']):
        target = leg+'_'+joint
        check('R'+str(k+2+j), gpio(pwm[3*g+j]), target)
        check('J'+str(k+1+j),target,leg+'_6V','GND')
    check('J'+str(k+4),'GND','3V3',gpio(feet[g]))
    check('J'+str(k),leg+'_FEED','GND')
    check('F'+str(k),leg+'_FEED',leg+'_IN')
    for i,d in enumerate(['_IN','_6V']):
        check('Q'+str(k+i), *([leg+'_SOURCE']*3+[leg+'_GATE']+[leg+d]*4))
    check('R'+str(k),leg+'_SOURCE',leg+'_GATE')
    check('R'+str(k+1),'RUN_OK','GND')
    check('Q'+str(k+2),'RUN_OK','GND',leg+'_GATE')
    for ref in ['C','D']:
        check(ref+str(k),leg+'_6V','GND')
arm = int(re.search(r'kServoPowerPin\s*=\s*(\d+)',sketch)[1])
check('J1',gpio(arm),'LOOP')
check('R1','LOOP','RUN_OK')
check('R2',gpio(arm),'GND')
check('J2','GND','3V3',gpio(18),gpio(19))
check('J3','GND','3V3',gpio(18),gpio(19))
check('J4','GND','3V3',gpio(17),gpio(16))
check('J5','GND','3V3',gpio(15),gpio(13))
check('J6','KELVIN_P','KELVIN_N')
check('Q1',gpio(12),'GND','BZ_K')
check('U2','GND','GND',gpio(15),gpio(18),gpio(19),'3V3','GND','SHUNT_N','SHUNT_N','SHUNT_P')
check('R6','SHUNT_P','KELVIN_P')
check('R7','SHUNT_N','KELVIN_N')
print('PASS: firmware PWM and Hall map, four switch paths, enable loop, expansion and monitor nets')
