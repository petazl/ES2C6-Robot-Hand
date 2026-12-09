"""Rebuild the supplied STEP as a native Fusion 360 assembly with four joints.

Run from Fusion 360 > Utilities > Scripts and Add-Ins after keeping this script
in the delivered arm_reconstruction/cad/fusion360 folder. The script imports the
unchanged AP214 STEP, adds as-built joints without moving the current assembly,
and exports both a native Fusion archive (.f3d) and a STEP snapshot.

It intentionally stops before a low-confidence joint is made. A STEP has shape
and occurrence data but not Fusion mates, so creating a plausible but wrong pivot
would be worse than asking for a quick review in Fusion.
"""

import adsk.core
import adsk.fusion
import json
import math
import os
import traceback


SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
PACKAGE_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
CAD_DIR = os.path.join(PACKAGE_DIR, "cad")
INPUT_STEP = os.path.join(CAD_DIR, "Arm_Assembly_FEA.step")
OUTPUT_DIR = os.path.join(CAD_DIR, "fusion_output")
REPORT_PATH = os.path.join(OUTPUT_DIR, "rebuild_report.json")
F3D_PATH = os.path.join(OUTPUT_DIR, "ES2C6_Arm_Articulated.f3d")
STEP_PATH = os.path.join(OUTPUT_DIR, "ES2C6_Arm_Articulated_geometry.step")

# The names come from the verified AP214 product-occurrence hierarchy. Limits
# are firmware command limits, not independently measured hard-stop limits.
JOINT_SPECS = (
    {
        "id": "J0_base_yaw",
        "parent": "Yaw_Stator:1",
        "child": "Yaw_Rotor:1",
        "limits_deg": None,
        "confidence": "medium",
    },
    {
        "id": "J1_shoulder",
        "parent": "B1_Bracket_J1:1",
        "child": "B2_Link1:1",
        "limits_deg": (20.0, 150.0),
        "confidence": "medium",
    },
    {
        "id": "J2_elbow",
        "parent": "B2_Link1:1",
        "child": "B3_Link2:1",
        "limits_deg": (30.0, 160.0),
        "confidence": "medium",
    },
    {
        "id": "J3_wrist_tilt",
        "parent": "B3_Link2:1",
        "child": "B4_Wrist_Mount NEW:1",
        "limits_deg": (20.0, 160.0),
        "confidence": "medium",
    },
)

# Maximum separation of two candidate cylindrical axes. Fusion's API uses cm,
# so 0.03 is 0.3 mm. A joint will not be created if the best pair is farther
# apart; edit this only after inspecting the face-pair report.
MAX_AXIS_SEPARATION_CM = 0.03


def _normalise(name):
    return name.strip().lower()


def _point_data(point):
    return [round(point.x, 7), round(point.y, 7), round(point.z, 7)]


def _vector_data(vector):
    return [round(vector.x, 7), round(vector.y, 7), round(vector.z, 7)]


def _find_occurrence(root, expected_name):
    expected = _normalise(expected_name)
    matches = []
    for index in range(root.allOccurrences.count):
        occurrence = root.allOccurrences.item(index)
        if _normalise(occurrence.name) == expected:
            matches.append(occurrence)
    if len(matches) != 1:
        found = [root.allOccurrences.item(i).name for i in range(root.allOccurrences.count)]
        raise RuntimeError(
            "Expected exactly one occurrence named {!r}; found {}. Available names: {}"
            .format(expected_name, len(matches), ", ".join(found))
        )
    return matches[0]


def _proxy_point(point, occurrence, entity):
    """Return a point in root coordinates, avoiding a second proxy transform."""
    try:
        if entity.assemblyContext:
            return point.copy()
    except AttributeError:
        pass
    world = point.copy()
    world.transformBy(occurrence.transform2)
    return world


def _proxy_vector(vector, occurrence, entity):
    try:
        if entity.assemblyContext:
            result = vector.copy()
        else:
            result = vector.copy()
            result.transformBy(occurrence.transform2)
    except AttributeError:
        result = vector.copy()
        result.transformBy(occurrence.transform2)
    result.normalize()
    return result


def _cylindrical_faces(occurrence):
    """Collect faces that can supply a robust revolute-joint axis."""
    candidates = []
    try:
        bodies = occurrence.bRepBodies
    except AttributeError:
        bodies = occurrence.component.bRepBodies

    for body_index in range(bodies.count):
        body = bodies.item(body_index)
        for face_index in range(body.faces.count):
            face = body.faces.item(face_index)
            cylinder = adsk.core.Cylinder.cast(face.geometry)
            if not cylinder:
                continue
            origin = _proxy_point(cylinder.origin, occurrence, face)
            axis = _proxy_vector(cylinder.axis, occurrence, face)
            candidates.append({
                "face": face,
                "body_index": body_index,
                "face_index": face_index,
                "origin": origin,
                "axis": axis,
                "radius": cylinder.radius,
                "area": face.area,
            })
    return candidates


def _axis_line_distance(first, second):
    """Distance between parallel candidate centre lines in Fusion internal cm."""
    delta = first["origin"].vectorTo(second["origin"])
    cross = delta.crossProduct(first["axis"])
    return cross.length


def _score_face_pair(first, second):
    alignment = abs(first["axis"].dotProduct(second["axis"]))
    if alignment < 0.995:
        return None
    line_distance = _axis_line_distance(first, second)
    radius_delta = abs(first["radius"] - second["radius"])
    # Prefer true coaxial equal-radius faces. Area is only a stable tie-breaker.
    score = line_distance + radius_delta * 0.25 - min(first["area"], second["area"]) * 1e-6
    return score, line_distance, alignment, radius_delta


def _best_mating_cylinder_pair(parent, child):
    parent_faces = _cylindrical_faces(parent)
    child_faces = _cylindrical_faces(child)
    scored = []
    for first in parent_faces:
        for second in child_faces:
            score = _score_face_pair(first, second)
            if score:
                scored.append((score, first, second))
    if not scored:
        raise RuntimeError("No near-parallel cylindrical faces were found.")
    scored.sort(key=lambda item: item[0][0])
    return scored[0], scored[:10]


def _candidate_record(candidate):
    score, first, second = candidate
    return {
        "score": score[0],
        "axis_separation_cm": score[1],
        "axis_alignment_abs_dot": score[2],
        "radius_delta_cm": score[3],
        "parent_body_index": first["body_index"],
        "parent_face_index": first["face_index"],
        "child_body_index": second["body_index"],
        "child_face_index": second["face_index"],
        "axis_origin_cm": _point_data(first["origin"]),
        "axis_direction": _vector_data(first["axis"]),
        "parent_cylinder_radius_cm": first["radius"],
        "child_cylinder_radius_cm": second["radius"],
    }


def _make_revolute_joint(root, spec, best):
    score, parent_face, _child_face = best
    if score[1] > MAX_AXIS_SEPARATION_CM:
        raise RuntimeError(
            "Best cylindrical-axis separation is {:.4f} cm, above the {:.4f} cm safety threshold."
            .format(score[1], MAX_AXIS_SEPARATION_CM)
        )

    parent = _find_occurrence(root, spec["parent"])
    child = _find_occurrence(root, spec["child"])
    geometry = adsk.fusion.JointGeometry.createByCylinderOrConeFace(
        parent_face["face"],
        adsk.fusion.JointQuadrantAngleTypes.MiddleJointQuadrantAngleType,
        adsk.fusion.JointKeyPointTypes.MiddleKeyPoint,
    )
    if not geometry:
        raise RuntimeError("Fusion could not construct joint geometry from selected cylinder face.")

    joint_input = root.asBuiltJoints.createInput(parent, child, geometry)
    joint_input.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    joint = root.asBuiltJoints.add(joint_input)
    if not joint:
        raise RuntimeError("Fusion did not create the as-built joint.")
    joint.name = spec["id"]

    if spec["limits_deg"] is not None:
        motion = adsk.fusion.RevoluteJointMotion.cast(joint.jointMotion)
        limits = motion.rotationLimits
        limits.isMinimumValueEnabled = True
        limits.minimumValue = math.radians(spec["limits_deg"][0])
        limits.isMaximumValueEnabled = True
        limits.maximumValue = math.radians(spec["limits_deg"][1])
    return joint


def _export_outputs(design, root):
    export_manager = design.exportManager
    f3d_options = export_manager.createFusionArchiveExportOptions(F3D_PATH, root)
    step_options = export_manager.createSTEPExportOptions(STEP_PATH, root)
    if not export_manager.execute(f3d_options):
        raise RuntimeError("Fusion Archive export failed.")
    if not export_manager.execute(step_options):
        raise RuntimeError("STEP export failed.")


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    report = {
        "input_step": INPUT_STEP,
        "result": "failed",
        "joints": [],
        "warnings": [
            "Generated limits are firmware command limits, not certified mechanical hard stops.",
            "The gripper is intentionally excluded: its STEP assembly has no recoverable jaw mate or stroke calibration.",
            "Inspect each created joint with Preview Motion before using the result for FEA or dynamics."
        ],
    }
    try:
        if not os.path.isfile(INPUT_STEP):
            raise RuntimeError("Missing input STEP: {}".format(INPUT_STEP))
        os.makedirs(OUTPUT_DIR, exist_ok=True)

        import_options = app.importManager.createSTEPImportOptions(INPUT_STEP)
        import_options.isViewFit = True
        if not app.importManager.importToNewDocument(import_options):
            raise RuntimeError("Fusion could not import the supplied STEP.")

        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            raise RuntimeError("The imported document is not an active Fusion design.")
        root = design.rootComponent

        # Hold the stator in place. The command is a no-op if Fusion imported it
        # as already grounded.
        stator = _find_occurrence(root, "Yaw_Stator:1")
        stator.isGroundToParent = True

        for spec in JOINT_SPECS:
            parent = _find_occurrence(root, spec["parent"])
            child = _find_occurrence(root, spec["child"])
            best, shortlist = _best_mating_cylinder_pair(parent, child)
            joint_record = {
                "id": spec["id"],
                "parent": parent.name,
                "child": child.name,
                "limits_deg": spec["limits_deg"],
                "selected_candidate": _candidate_record((best[0], best[1], best[2])),
                "alternatives": [_candidate_record(item) for item in shortlist],
            }
            _make_revolute_joint(root, spec, best)
            joint_record["created"] = True
            report["joints"].append(joint_record)

        _export_outputs(design, root)
        report["result"] = "success"
        report["outputs"] = {"f3d": F3D_PATH, "step": STEP_PATH}
        ui.messageBox(
            "Created J0-J3 and exported the native F3D plus STEP.\n"
            "Review Preview Motion and the rebuild report before FEA."
        )
    except Exception as exc:
        report["error"] = str(exc)
        report["traceback"] = traceback.format_exc()
        ui.messageBox(
            "No trustworthy completed rebuild was exported.\n\n{}\n\n"
            "Read fusion_output/rebuild_report.json, inspect the named components, "
            "then rerun after correcting the ambiguous pivot face."
            .format(exc)
        )
    finally:
        os.makedirs(OUTPUT_DIR, exist_ok=True)
        with open(REPORT_PATH, "w", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2)

