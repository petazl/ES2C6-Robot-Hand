"""Fusion script using measured axes and five groups of original B-reps."""
import adsk.core, adsk.fusion
import json, math, os, traceback, datetime

def run(context):
    app=adsk.core.Application.get()
    ui=app.userInterface
    directory=os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
    output=os.path.join(directory,'fusion_output',datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    os.makedirs(output)
    try:
        with open(os.path.join(directory,'reconstructed','assembly.json')) as f:
            manifest=json.load(f)
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design=adsk.fusion.Design.cast(app.activeProduct)
        design.designType=adsk.fusion.DesignTypes.DirectDesignType
        root=design.rootComponent
        groups={}
        for name in manifest['groups']:
            occ=root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            occ.component.name=name
            options=app.importManager.createSTEPImportOptions(os.path.join(directory,'reconstructed',name+'.step'))
            if not app.importManager.importToTarget(options,occ.component):
                raise RuntimeError('Import failed '+name)
            collection=adsk.core.ObjectCollection.create()
            for child in occ.component.allOccurrences:
                collection.add(child)
            if collection.count>1:
                occ.component.rigidGroups.add(collection,True)
            groups[name]=occ
        groups['base'].isGroundToParent=True
        datum=root.sketches.add(root.xYConstructionPlane)
        datum.name='Measured joint axes'
        for spec in manifest['joints']:
            p=[x/10 for x in spec['origin_mm']]
            a=spec['axis_world']
            start=datum.sketchPoints.add(adsk.core.Point3D.create(*p))
            end=datum.sketchPoints.add(adsk.core.Point3D.create(*[p[i]+a[i] for i in range(3)]))
            line=datum.sketchCurves.sketchLines.addByTwoPoints(start,end)
            geometry=adsk.fusion.JointGeometry.createByPoint(start)
            joint_input=root.asBuiltJoints.createInput(groups[spec['parent']],groups[spec['child']],geometry)
            joint_input.setAsRevoluteJointMotion(adsk.fusion.JointDirections.CustomJointDirection,line)
            joint=root.asBuiltJoints.add(joint_input)
            joint.name=spec['name']
            if spec['limits_deg']:
                limits=joint.jointMotion.rotationLimits
                limits.minimumValue=math.radians(spec['limits_deg'][0])
                limits.maximumValue=math.radians(spec['limits_deg'][1])
                limits.isMinimumValueEnabled=True
                limits.isMaximumValueEnabled=True
        datum.isVisible=False
        manager=design.exportManager
        assert manager.execute(manager.createFusionArchiveExportOptions(os.path.join(output,'ES2C6_Articulated.f3d'),root))
        assert manager.execute(manager.createSTEPExportOptions(os.path.join(output,'ES2C6_geometry.step'),root))
        ui.messageBox('Created four joints. Review direction and zero offsets. Files saved to '+output)
    except Exception:
        with open(os.path.join(output,'error.txt'),'w') as f:
            f.write(traceback.format_exc())
        ui.messageBox(traceback.format_exc())
