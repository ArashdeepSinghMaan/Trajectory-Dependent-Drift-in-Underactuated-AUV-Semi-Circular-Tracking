#!/usr/bin/env python3
"""Reconstruct and verify the logged model variants using the original user model archive.
Usage: python3 verify_model_provenance.py dynamics_matrix.zip
"""
import hashlib, re, sys, difflib, xml.etree.ElementTree as E
from zipfile import ZipFile
with ZipFile(sys.argv[1]) as f:
    b=f.read('dynamics_matrix/models/my_lrauv_modified/model.sdf')
digest=lambda b:hashlib.sha256(b).hexdigest()
assert digest(b)=='45a74f038e0b6f74419004a22f96c13151799db6a6a4fab5eb7dae3b985990bb'
corrected,n=re.subn(rb'(<forward>\s*)-1\s+0\s+0(\s*</forward>)',rb'\g<1>1 0 0\g<2>',b)
assert n==1 and digest(corrected)=='49f9764551efae500cc38c92b33b9bccd4fe74233d71fd7f7ae04fef9bc7333f'
newline=b'\r\n' if b'\r\n' in corrected else b'\n'
plugin=newline.join([b'    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">',b'      <joint_name>vertical_fins_joint</joint_name>',b'      <topic>/auv_drift/fin_joint_state</topic>',b'    </plugin>',b'  '])
ends=list(re.finditer(rb'</model\s*>',corrected)); assert len(ends)==1
i=ends[0].start(); feedback=corrected[:i]+plugin+corrected[i:]
E.fromstring(feedback)
assert digest(feedback)=='9d2b81c2221edc1839a73d6e6e228d6f7a2e4a3bd1efcca62b012a6f700be261'
print('Original user-uploaded dynamics_matrix.zip model SHA256:',digest(b))
print('Corrected +X model SHA256:',digest(corrected))
print('Reconstructed with sensor-only JointStatePublisher plugin SHA256:',digest(feedback))
print('Both reconstructed hashes exactly match the hashes recorded in the two test cohorts. Difference follows; this establishes the file-byte difference, not independent evidence of the active Gazebo resource path.')
print(''.join(difflib.unified_diff(corrected.decode().splitlines(True),feedback.decode().splitlines(True),fromfile='corrected_model.sdf',tofile='model_with_joint_state_plugin.sdf')))
