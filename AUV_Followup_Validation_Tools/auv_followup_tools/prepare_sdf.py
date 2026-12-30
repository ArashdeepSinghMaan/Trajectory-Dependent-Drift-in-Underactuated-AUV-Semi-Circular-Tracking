#!/usr/bin/env python3
"""Edit only spawn pose or add a measurement plugin; preserve original file bytes."""
import argparse, hashlib, math, re, shutil
from pathlib import Path
import xml.etree.ElementTree as ET

def require(ok, msg):
    if not ok: raise SystemExit(msg)

def digest(b): return hashlib.sha256(b).hexdigest()
def save(p,b):
    ET.fromstring(b)
    p.write_bytes(b)
    print(f'{p}\nSHA256: {digest(b)}')

def backup(p,suffix):
    bak=p.with_name(p.name+suffix)
    if not bak.exists(): shutil.copy2(p,bak)
    return bak

def target_include(b):
    root=ET.fromstring(b)
    inc=[i for w in root.findall('world') for i in w.findall('include') if i.findtext('name')=='my_lrauv_modified']
    require(len(inc)==1,'Expected exactly one direct include named my_lrauv_modified; inspect active world.')
    pose=inc[0].find('pose')
    require(pose is not None and not pose.attrib,'Expected plain include pose in world frame.')
    vals=list(map(float,pose.text.split())); require(len(vals)==6 and all(map(math.isfinite,vals)),'Expected six finite pose values.')
    return inc[0],vals

a=argparse.ArgumentParser(); a.add_argument('action',choices=['pose','restore-world','enable-fin','restore-fin']); a.add_argument('file'); a.add_argument('offset',nargs='?',type=float); a.add_argument('yaw_deg',nargs='?',type=float); args=a.parse_args(); p=Path(args.file).expanduser().resolve(strict=True)
wsuffix='.before_followup_pose'; fsuffix='.before_fin_feedback'
if args.action.startswith('restore'):
    bak=p.with_name(p.name+(wsuffix if args.action=='restore-world' else fsuffix)); require(bak.is_file(),f'Backup not found: {bak}')
    save(p,bak.read_bytes()); raise SystemExit(0)
if args.action=='pose':
    require(args.offset in (-.1,0.,.1) and args.yaw_deg in (-1.,0.,1.) and (args.offset==0 or args.yaw_deg==0),'Use one perturbation at a time: y = -0.1/0/0.1 m, yaw = -1/0/1 deg.')
    current=p.read_bytes(); _,v=target_include(current)
    bak=p.with_name(p.name+wsuffix); base=bak.read_bytes() if bak.exists() else current
    inc,vals=target_include(base)
    require(max(abs(vals[i]) for i in [0,1,3,4,5])<1e-8,'Nominal backup must start at x=y=roll=pitch=yaw=0; check correct world.')
    require(abs(v[0])<1e-8 and abs(v[2]-vals[2])<1e-8 and abs(v[3])+abs(v[4])<1e-8,'Current world has unexpected pose; stop and inspect.')
    blocks=[m for m in re.finditer(rb'<include\b[^>]*>.*?</include\s*>',base,re.S) if re.search(rb'<name>\s*my_lrauv_modified\s*</name>',m.group())]
    require(len(blocks)==1,'Cannot uniquely locate include bytes; no write performed.')
    m=blocks[0]; pose=f'0 {args.offset:.12g} {vals[2]:.12g} 0 0 {math.radians(args.yaw_deg):.15g}'.encode()
    block,n=re.subn(rb'(<pose>)[^<]*(</pose>)',lambda q:q[1]+pose+q[2],m.group()); require(n==1,'Cannot uniquely replace pose.')
    new=base[:m.start()]+block+base[m.end():]; _,vv=target_include(new)
    require(abs(vv[1]-args.offset)<1e-10 and abs(vv[5]-math.radians(args.yaw_deg))<1e-10,'Pose verification failed.')
    backup(p,wsuffix); save(p,new); print('Spawn:',pose.decode(),'URI:',inc.findtext('uri')); print('Reference remains x=0, y=0, yaw=0 in controller.'); raise SystemExit(0)
# Feedback sensor only, no changes to forces or controllers.
b=p.read_bytes(); root=ET.fromstring(b); models=root.findall('model'); require(len(models)==1,'Expected one top-level model.')
m=models[0]; require(m.find("joint[@name='vertical_fins_joint']") is not None,'Vertical joint missing.')
fins=[f for f in m.findall('plugin') if f.findtext('link_name')=='vertical_fins' and f.find('forward') is not None]
require(len(fins)==1 and list(map(float,fins[0].findtext('forward').split()))==[1.,0.,0.],'Corrected vertical fin vector +X required.')
require(not any('JointStatePublisher' in f.get('name','') or 'joint-state-publisher' in f.get('filename','') for f in m.findall('plugin')),'Existing joint-state plugin detected; use existing topic or inspect before editing.')
ends=list(re.finditer(rb'</model\s*>',b)); require(len(ends)==1,'Expected single model closing tag.')
newline=b'\r\n' if b'\r\n' in b else b'\n'; plugin=newline.join([b'    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">',b'      <joint_name>vertical_fins_joint</joint_name>',b'      <topic>/auv_drift/fin_joint_state</topic>',b'    </plugin>',b'  ']); i=ends[0].start(); new=b[:i]+plugin+b[i:]; backup(p,fsuffix); save(p,new)
