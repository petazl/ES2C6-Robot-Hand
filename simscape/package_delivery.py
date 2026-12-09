"""Package reviewed deliverables, excluding provisional files and local preferences."""
from pathlib import Path
import zipfile
import hashlib
import json
import ast
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parent
files=[root/'START_HERE.md',root/'start_arm.m',root/'arm_controller.m',root/'Open Arm Controller.cmd']
for folder in ['source_input','cad/reconstructed','cad/fusion360/MeasuredArm','verification/firmware']:
    files.extend(p for p in (root/folder).rglob('*') if p.is_file())
files.extend(root/p for p in [
    'cad/rebuild_geometry.py','cad/export_groups.py',
    'simscape/ES2C6_measured.urdf','simscape/build_measured_arm.m',
    'simscape/verify_measured_arm.m','simscape/add_payload.m',
    'simscape/es2c6_controller_block.m','simscape/es2c6_firmware_control.m',
    'simscape/es2c6_inputs.m','simscape/run_es2c6_virtual_test.m',
    'simscape/generated/ES2C6_Controlled.slx',
    'simscape/generated/ES2C6_Live.slx','simscape/arm_live_io.m',
    'simscape/build_live_arm.m','simscape/es2c6_live_block.m',
    'simscape/generated/simulation_results.mat',
    'verification/schematic.xml','verification/verify_firmware_replay.m'])
for p in files:
    assert p.is_file(),p
    if p.suffix=='.py': ast.parse(p.read_text())
    if p.suffix=='.urdf': ET.parse(p)
    if p.suffix in ['.json','.manifest']: json.loads(p.read_text())
manifest={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
destination=root.parent/'ES2C6_Arm_Delivery.zip'
with zipfile.ZipFile(destination,'w',compression=zipfile.ZIP_DEFLATED) as z:
    for p in files: z.write(p,'arm_reconstruction/'+str(p.relative_to(root)))
    z.writestr('arm_reconstruction/SHA256.json',json.dumps(manifest,indent=2))
with zipfile.ZipFile(destination) as z: assert z.testzip() is None
print(destination, destination.stat().st_size, 'bytes;',len(files),'files verified')
