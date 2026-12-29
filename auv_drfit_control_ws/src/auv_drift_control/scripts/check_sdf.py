#!/usr/bin/env python3
"""Report the actual model file and optionally write an explicit candidate copy."""
import argparse, hashlib, pathlib, xml.etree.ElementTree as ET
p=argparse.ArgumentParser(); p.add_argument('sdf',type=pathlib.Path); p.add_argument('--candidate',type=pathlib.Path,help='write a separate copy with vertical fin forward +X'); a=p.parse_args()
raw=a.sdf.read_bytes(); root=ET.fromstring(raw); print('SHA256:',hashlib.sha256(raw).hexdigest())
fin=[el for el in root.iter('plugin') if el.findtext('link_name')=='vertical_fins' and el.find('forward') is not None]
if len(fin)!=1: raise SystemExit('Expected exactly one vertical-fin lift/drag plugin')
el=fin[0]; print('Vertical fin forward:',el.findtext('forward')); print('Vertical fin upward:',el.findtext('upward'))
for j in root.iter('joint'):
 if j.get('name')=='vertical_fins_joint': print('Yaw joint axis:',j.findtext('axis/xyz'),'limits:',j.findtext('axis/limit/lower'),j.findtext('axis/limit/upper'))
if a.candidate:
 if a.candidate.resolve()==a.sdf.resolve() or a.candidate.exists(): raise SystemExit('Refusing overwrite')
 if el.findtext('forward').split()!=['-1','0','0']: raise SystemExit('Not the expected -X setting; inspect manually')
 # preserve all bytes except the specific forward element, including comments.
 import re
 pattern=rb'(<forward>\s*)-1\s+0\s+0(\s*</forward>)'
 changed,n=re.subn(pattern,rb'\g<1>1 0 0\g<2>',raw)
 if n!=1: raise SystemExit('Expected exactly one -X forward element')
 a.candidate.write_bytes(changed); print('Candidate only; verify active model, reset, recalibrate. SHA256:',hashlib.sha256(changed).hexdigest())
