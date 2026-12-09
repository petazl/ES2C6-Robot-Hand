"""Export analytic B-reps in world coordinates, preserving individual solids."""
from rebuild_geometry import *
import xml.etree.ElementTree as ET

GROUPS = {g: [] for g in ('base','yaw','upper','fore','tool')}
for part in parts:
    i = part[0]
    g = ('yaw' if i in [569,571,572,577,580,583,590] or 608 <= i <= 620 or 647 <= i <= 650 else
         'upper' if i in [578,581,584,586] or 621 <= i <= 633 else
         'fore' if i in [579,582,585,587] or 634 <= i <= 646 else
         'tool' if i in [588,591,592,675] else 'base')
    GROUPS[g].append(part)

def export(name, selected):
    records = {}
    def add(value):
        n = len(records)+1
        records[n] = value
        return n
    solids = []
    for part in selected:
        occ, path, transform, bodies, rep = part
        old = sorted(closure(bodies))
        mapping = {n: len(records)+k+1 for k,n in enumerate(old)}
        for n in old:
            value = E[n]
            if value.startswith(('CARTESIAN_POINT(', 'DIRECTION(')):
                v = vector(n)
                if len(v) == 3:
                    v = world(v,transform) if value.startswith('CARTESIAN') else transform[:3,:3] @ v
                    value = value.split(',(',1)[0]+',('+','.join(format(float(x),'.15g') for x in v)+'))'
            # Replace references outside STEP strings only.
            chunks = re.split(r"('(?:''|[^'])*')", value)
            for k in range(0,len(chunks),2):
                chunks[k] = re.sub(r'#(\d+)',lambda m:'#'+str(mapping[int(m[1])]),chunks[k])
            records[mapping[n]] = ''.join(chunks)
        for b in bodies:
            mapped = mapping[b]
            records[mapped] = re.sub(r"^MANIFOLD_SOLID_BREP\('[^']*'", 
                "MANIFOLD_SOLID_BREP('"+'/'.join(path).replace("'","''")+"_"+str(b)+"'", records[mapped])
            solids.append(mapped)
    length=add('(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))')
    angle=add('(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))')
    solidangle=add('(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())')
    ctx=add(f"(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidangle})) REPRESENTATION_CONTEXT('','3D'))")
    app=add("APPLICATION_CONTEXT('automotive design')")
    pc=add(f"PRODUCT_CONTEXT('',#{app},'mechanical')")
    product=add(f"PRODUCT('{name}','{name}',$,(#{pc}))")
    formation=add(f"PRODUCT_DEFINITION_FORMATION('','',#{product})")
    dc=add(f"PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')")
    definition=add(f"PRODUCT_DEFINITION('','',#{formation},#{dc})")
    shape=add(f"PRODUCT_DEFINITION_SHAPE('','',#{definition})")
    representation=add("ADVANCED_BREP_SHAPE_REPRESENTATION('',("+','.join('#'+str(i) for i in solids)+f"),#{ctx})")
    add(f"SHAPE_DEFINITION_REPRESENTATION(#{shape},#{representation})")
    header=src.split('DATA;')[0]
    (OUT/(name+'.step')).write_text(header+'DATA;\n'+'\n'.join(f'#{i}={v};' for i,v in records.items())+'\nENDSEC;\nEND-ISO-10303-21;\n',encoding='latin1')
    assert set(r for v in records.values() for r in ids(v)) <= records.keys()
    return len(solids)

OUT.mkdir(exist_ok=True)
joints=[]
origins=[[104.95,53.65,132.59],[71.95,53.65,186.09],[71.95,60.31680711,265.81172654],[71.95,.55,318.99]]
names=['J0_base_yaw','J1_shoulder','J2_elbow','J3_wrist_tilt']
groups=list(GROUPS)
for k in range(4):
    joints.append(dict(name=names[k],parent=groups[k],child=groups[k+1],
        origin_mm=origins[k],axis_world=[0,0,1] if k==0 else [1,0,0],
        limits_deg=None if k==0 else [[-70,60],[-60,70],[-70,70]][k-1],
        zero='STEP pose assumed to correspond to servo command 90 degrees'))
report=dict(units='mm',joints=joints,groups={},empty_products=empty,
    assumptions=['Fasteners grouped by their associated servo housing and mounting location.',
    'Bearing balls fixed to base as a rigid-body simplification.',
    'Servo horn zero offsets and positive direction require bench calibration.',
    'Actual gripper absent. Gripper mass and mount position require confirmation.'])
for name, selected in GROUPS.items():
    report['groups'][name]=dict(solids=export(name,selected),occurrences=[{'id':p[0],'path':'/'.join(p[1])} for p in selected])
report['total_solids']=export('Arm_reconstructed_geometry',parts)
(OUT/'assembly.json').write_text(json.dumps(report,indent=2))
print(json.dumps({g:report['groups'][g]['solids'] for g in groups}))
print('Total solids', report['total_solids'])

# Joint frames retain the STEP world orientation, displaced to measured pivots.
robot=ET.Element('robot',name='ES2C6')
frameorigins=[np.zeros(3)]+[np.array(x)/1000 for x in origins]
for k,name in enumerate(groups):
    link=ET.SubElement(robot,'link',name=name)
    inertial=ET.SubElement(link,'inertial')
    ET.SubElement(inertial,'mass',value=str([1,.15,.15,.15,.10][k]))
    ET.SubElement(inertial,'inertia',ixx='.0002',iyy='.0002',izz='.0002',ixy='0',ixz='0',iyz='0')
    visual=ET.SubElement(link,'visual')
    ET.SubElement(visual,'origin',xyz=' '.join(map(str,-frameorigins[k])),rpy='0 0 0')
    geo=ET.SubElement(visual,'geometry')
    ET.SubElement(geo,'mesh',filename=f'../../cad/reconstructed/{name}.step',scale='.001 .001 .001')
for k,j in enumerate(joints):
    elem=ET.SubElement(robot,'joint',name=j['name'],type='continuous' if k==0 else 'revolute')
    ET.SubElement(elem,'parent',link=j['parent']); ET.SubElement(elem,'child',link=j['child'])
    ET.SubElement(elem,'origin',xyz=' '.join(map(str,frameorigins[k+1]-frameorigins[k])),rpy='0 0 0')
    ET.SubElement(elem,'axis',xyz=' '.join(map(str,j['axis_world'])))
    if k:
        # Simulation uses firmware bench commands; CAD travel stays provisional.
        ET.SubElement(elem,'limit',lower=str(-np.pi/2),upper=str(np.pi/2),effort='1',velocity=str(np.pi/4))
ET.indent(robot)
ET.ElementTree(robot).write(HERE.parent/'simscape'/'ES2C6_measured.urdf',encoding='utf-8',xml_declaration=True)
