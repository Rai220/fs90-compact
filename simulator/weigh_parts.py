"""Estimated installed PLA mass from positive deposition moves inside tagged objects."""
import json
import math
import re
import xml.etree.ElementTree as ET
import zipfile
from collections import Counter
from pathlib import Path

checks = Path(__file__).resolve().parents[1] / 'checks'
with zipfile.ZipFile(checks / 'FS90_Compact_P1S.gcode.3mf') as project:
    plate = ET.fromstring(project.read('Metadata/slice_info.config')).find('plate')
    names = {obj.get('identify_id'): obj.get('name') for obj in plate.findall('object')}
    lines = project.read('Metadata/plate_1.gcode').decode().splitlines()

def setting(key):
    return float(next(s.split(' = ')[1] for s in lines if s.startswith('; '+key+' = ')))

grams_per_mm = math.pi*(setting('filament_diameter')/2)**2*setting('filament_density')/1000
extrusion = Counter()
active = None
relative = False
for line in lines:
    if line.startswith('; start printing object,'):
        active = names[line.split()[-1]]
    elif line.startswith('; stop printing object,'):
        active = None
    command = line.partition(';')[0].strip()
    if command in ('M82','M83'):
        relative = command == 'M83'
    if active and re.match(r'G[123] ', command) and (' X' in command or ' Y' in command):
        e = re.search(r' E([\d.]+)', command)
        if e:
            assert relative
            extrusion[active] += float(e[1])*grams_per_mm
assert len(extrusion) == 9
bill = {'printed_PLA': [sum(extrusion.values())]*2, 'FS90_FB_eight_with_original_leads': [104,104], 'BETAFPV_2S_300': [18.4,18.4],
        'Pololu_D24V50F5': [3,3], 'ESP32_DevKitC_estimate':[8,12], 'perfboard_estimate':[8,11],
        'sockets_dividers_bus_capacitors_estimate':[4,8], 'screws_horns_ties_straps_foam_estimate':[8,14],
        'extra_wiring_XT30_switch_estimate':[4,10], 'optional_ToF_IMU_estimate':[0,4]}
out = {'grams_per_part': dict(extrusion), 'mass_budget_g': bill, 'total_range_g': [sum(v[i] for v in bill.values()) for i in range(2)],
       'nominal_simulation_g':220, 'physically_weighed':False}
(checks/'mass_budget.json').write_text(json.dumps(out,indent=2)+'\n')
print(out)
