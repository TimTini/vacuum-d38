"""Native Fusion add-in for the D38 vacuum adapters.

Each command creates its own parametric document, keeps every section sketch
fully constrained, builds a hollow one-body part from consecutive lofts, and
exports the resulting F3D and STL into the project exports folder.
"""
from pathlib import Path
import traceback

import adsk.core as core
import adsk.fusion as fusion


PANEL_ID = "SolidScriptsAddinsPanel"
BUILD_EVENT_ID = "VacuumD38_Build"
OUTPUT_DIR = Path(__file__).resolve().parents[2] / "exports"

MACHINE_ID = "VacuumD38_CreateMachineAdapter"
NOZZLE_ID = "VacuumD38_CreateCreviceNozzle"

P = core.Point3D.create
V = core.ValueInput.createByString
NEW = fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = fusion.FeatureOperations.JoinFeatureOperation
CUT = fusion.FeatureOperations.CutFeatureOperation

_created_handlers = []
_build_handler = None
_build_event = None


def _add_parameters(design, parameters):
    for name, expression, description in parameters:
        design.userParameters.add(name, V(expression), "mm", description)


def _offset_plane(component, expression, name):
    if expression == "0 mm":
        return component.xYConstructionPlane
    data = component.constructionPlanes.createInput()
    if not data.setByOffset(component.xYConstructionPlane, V(expression)):
        raise RuntimeError("Cannot create section plane: " + name)
    plane = component.constructionPlanes.add(data)
    plane.name = name
    plane.isLightBulbOn = False
    return plane


def _dimension_point(x, y, scale=1.0):
    return P(x + scale, y + scale, 0)


def _circle_sketch(component, plane, name, diameter_expression):
    sketch = component.sketches.add(plane)
    sketch.name = name
    circle = sketch.sketchCurves.sketchCircles.addByCenterRadius(P(0, 0, 0), 1.0)
    sketch.geometricConstraints.addCoincident(circle.centerSketchPoint, sketch.originPoint)
    dimension = sketch.sketchDimensions.addDiameterDimension(
        circle, _dimension_point(1.0, 0.0)
    )
    dimension.parameter.expression = diameter_expression
    if sketch.profiles.count != 1 or not sketch.isFullyConstrained:
        raise RuntimeError(
            f"{name}: expected one fully constrained circular profile; "
            f"profiles={sketch.profiles.count}, constrained={sketch.isFullyConstrained}"
        )
    return sketch


def _rectangle_sketch(component, plane, name, width, height):
    sketch = component.sketches.add(plane)
    sketch.name = name
    lines = sketch.sketchCurves.sketchLines
    bottom = lines.addByTwoPoints(P(-1.5, -0.7, 0), P(1.5, -0.7, 0))
    right = lines.addByTwoPoints(bottom.endSketchPoint, P(1.5, 0.7, 0))
    top = lines.addByTwoPoints(right.endSketchPoint, P(-1.5, 0.7, 0))
    left = lines.addByTwoPoints(top.endSketchPoint, bottom.startSketchPoint)
    constraints = sketch.geometricConstraints
    for line in (bottom, top):
        constraints.addHorizontal(line)
    for line in (left, right):
        constraints.addVertical(line)
    horizontal = fusion.DimensionOrientations.HorizontalDimensionOrientation
    vertical = fusion.DimensionOrientations.VerticalDimensionOrientation
    for first, second, orientation, expression in (
        (sketch.originPoint, bottom.startSketchPoint, horizontal, f"({width}) / 2"),
        (sketch.originPoint, bottom.startSketchPoint, vertical, f"({height}) / 2"),
        (bottom.startSketchPoint, bottom.endSketchPoint, horizontal, width),
        (right.startSketchPoint, right.endSketchPoint, vertical, height),
    ):
        dim = sketch.sketchDimensions.addDistanceDimension(first, second, orientation, P(2, 2, 0))
        dim.parameter.expression = expression
    if sketch.profiles.count != 1 or not sketch.isFullyConstrained:
        raise RuntimeError(f"{name}: expected one fully constrained rectangular profile")
    return sketch


def _profile_sketch(component, plane, name, shape, major, minor=None):
    if shape == "circle":
        return _circle_sketch(component, plane, name, major)
    return _rectangle_sketch(component, plane, name, major, minor)


def _make_sections(component, sections, prefix, inner=False):
    result = []
    for index, section in enumerate(sections, 1):
        plane = _offset_plane(component, section["z"], f"{prefix} plane {index:02d}")
        if inner:
            shape, major, minor = section["inner"]
            name = f"{prefix} inner section {index:02d}"
        else:
            shape, major, minor = section["outer"]
            name = f"{prefix} outer section {index:02d}"
        result.append(_profile_sketch(component, plane, name, shape, major, minor))
    return result


def _loft_pair(component, first, second, operation, name, body=None):
    data = component.features.loftFeatures.createInput(operation)
    data.loftSections.add(first.profiles.item(0))
    data.loftSections.add(second.profiles.item(0))
    data.isSolid = True
    if operation == CUT:
        if body is None:
            raise RuntimeError("A target body is required for an inner loft cut")
        data.participantBodies = [body]
    feature = component.features.loftFeatures.add(data)
    feature.name = name
    if feature.healthState != fusion.FeatureHealthStates.HealthyFeatureHealthState:
        raise RuntimeError(name + ": " + feature.errorOrWarningMessage)
    return feature


def _build_hollow_lofts(design, sections, label):
    component = design.rootComponent
    outer = _make_sections(component, sections, label, inner=False)
    inner = _make_sections(component, sections, label, inner=True)
    body = None
    for index in range(len(sections) - 1):
        operation = NEW if index == 0 else JOIN
        feature = _loft_pair(
            component, outer[index], outer[index + 1], operation,
            f"{label} outer ruled loft {index + 1:02d}"
        )
        if body is None:
            body = feature.bodies.item(0)
    for index in range(len(sections) - 1):
        _loft_pair(
            component, inner[index], inner[index + 1], CUT,
            f"{label} inner ruled cut {index + 1:02d}", body
        )
    for sketch in outer + inner:
        sketch.isVisible = False
    body.name = label + " (one solid hollow body)"
    return body


def _machine_parameters():
    return (
        ("HoseSpigot", "38 mm", "Adjustable smooth male spigot OD for the separate printed TPU95A cuff"),
        ("HoseSpigotLength", "30 mm", "Smooth male hose engagement length"),
        ("Wall", "2 mm", "Nominal printed wall thickness"),
        ("HoseSpigotBore", "HoseSpigot - 2 * Wall", "Clear bore at the hose spigot"),
        ("MachineAdapterOD", "35 mm", "Machine-side adapter outside diameter"),
        ("MachineLeadStartOD", "33 mm", "Outside diameter of the insertion tip"),
        ("MachineLeadBore", "MachineLeadStartOD - 2 * Wall", "Bore at the start of the tapered machine lead"),
        ("MachineAdapterBore", "MachineAdapterOD - 2 * Wall", "Bore after the 15 mm tapered lead"),
        ("MachineLeadLength", "15 mm", "Tapered lead length"),
        ("MachineAdapterLength", "45 mm", "Shoulder-to-lead transition length"),
    )


def _build_machine_adapter(design):
    _add_parameters(design, _machine_parameters())
    sections = [
        {"z": "0 mm", "outer": ("circle", "HoseSpigot", None),
         "inner": ("circle", "HoseSpigotBore", None)},
        {"z": "HoseSpigotLength", "outer": ("circle", "HoseSpigot", None),
         "inner": ("circle", "HoseSpigotBore", None)},
        {"z": "HoseSpigotLength + MachineAdapterLength", "outer": ("circle", "MachineAdapterOD", None),
         "inner": ("circle", "MachineAdapterBore", None)},
        {"z": "HoseSpigotLength + MachineAdapterLength + MachineLeadLength",
         "outer": ("circle", "MachineLeadStartOD", None),
         "inner": ("circle", "MachineLeadBore", None)},
    ]
    return _build_hollow_lofts(design, sections, "Machine adapter D38")


def _build_crevice_nozzle(design):
    _add_parameters(design, (
        ("HoseSpigot", "38 mm", "Smooth male spigot OD for the printed TPU95A cuff"),
        ("HoseSpigotLength", "30 mm", "Hose engagement length"),
        ("Wall", "2 mm", "Nominal wall thickness"),
        ("HoseSpigotBore", "HoseSpigot - 2 * Wall", "Clear bore at the hose spigot"),
        ("CollarLength", "8 mm", "Exposed round collar behind the hose socket"),
        ("CollarOD", "HoseSpigot + 4 mm", "Collar outside diameter above the spigot"),
        ("ShoulderLength", "42 mm", "Length of the round-to-flat shoulder"),
        ("NozzleLength", "170 mm", "Overall length after the hose spigot"),
        ("BladeWidth", "32 mm", "Outside blade width at the shoulder"),
        ("BladeThickness", "16 mm", "Outside blade thickness at the shoulder"),
        ("TipWidth", "25 mm", "Outside tip width"),
        ("TipThickness", "12 mm", "Outside tip thickness"),
    ))
    sections = [
        {"z": "0 mm", "outer": ("circle", "HoseSpigot", None),
         "inner": ("circle", "HoseSpigotBore", None)},
        {"z": "HoseSpigotLength", "outer": ("circle", "HoseSpigot", None),
         "inner": ("circle", "HoseSpigotBore", None)},
        {"z": "HoseSpigotLength + CollarLength", "outer": ("circle", "CollarOD", None),
         "inner": ("circle", "CollarOD - 2 * Wall", None)},
        {"z": "HoseSpigotLength + CollarLength + ShoulderLength",
         "outer": ("rectangle", "BladeWidth", "BladeThickness"),
         "inner": ("rectangle", "BladeWidth - 2 * Wall", "BladeThickness - 2 * Wall")},
        {"z": "HoseSpigotLength + NozzleLength",
         "outer": ("rectangle", "TipWidth", "TipThickness"),
         "inner": ("rectangle", "TipWidth - 2 * Wall", "TipThickness - 2 * Wall")},
    ]
    return _build_hollow_lofts(design, sections, "Crevice nozzle D38")


def _audit(design, body, label, expected_length_expression):
    if not design.computeAll():
        raise RuntimeError(label + ": Fusion recompute failed")
    problems = []
    sketches = []
    for component in design.allComponents:
        for sketch in component.sketches:
            sketches.append(f"{component.name}/{sketch.name}")
            if not sketch.isFullyConstrained:
                problems.append("Unconstrained sketch: " + sketches[-1])
        for feature in component.features:
            if feature.healthState != fusion.FeatureHealthStates.HealthyFeatureHealthState:
                problems.append(feature.name + ": " + feature.errorOrWarningMessage)
    root = design.rootComponent
    solids = [item for item in root.bRepBodies if item.isSolid]
    if len(solids) != 1 or solids[0] != body:
        problems.append(f"Expected one solid body, found {len(solids)}")
    if body.volume <= 0:
        problems.append("Body volume is not positive")
    if problems:
        raise RuntimeError(label + " audit failed:\n" + "\n".join(problems))
    bounds = body.boundingBox
    expected_length = design.unitsManager.evaluateExpression(expected_length_expression, "mm")
    actual_length = bounds.maxPoint.z - bounds.minPoint.z
    if abs(actual_length - expected_length) > 0.001:
        raise RuntimeError(
            f"{label}: length {actual_length * 10:.3f} mm != "
            f"{expected_length * 10:.3f} mm"
        )
    return {
        "label": label,
        "body_count": len(solids),
        "sketch_count": len(sketches),
        "unconstrained": [],
        "bounds_mm": [
            round(bounds.minPoint.x * 10, 3), round(bounds.minPoint.y * 10, 3),
            round(bounds.minPoint.z * 10, 3), round(bounds.maxPoint.x * 10, 3),
            round(bounds.maxPoint.y * 10, 3), round(bounds.maxPoint.z * 10, 3),
        ],
        "volume_mm3": round(body.volume * 1000, 3),
    }


def _export(design, body, stem):
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    archive_path = OUTPUT_DIR / (stem + ".f3d")
    stl_path = OUTPUT_DIR / (stem + ".stl")
    manager = design.exportManager
    if not manager.execute(manager.createFusionArchiveExportOptions(str(archive_path))):
        raise RuntimeError("F3D export failed: " + str(archive_path))
    stl = manager.createSTLExportOptions(body, str(stl_path))
    stl.meshRefinement = fusion.MeshRefinementSettings.MeshRefinementHigh
    if not manager.execute(stl):
        raise RuntimeError("STL export failed: " + str(stl_path))
    return archive_path, stl_path


def _create_document(command_id):
    title, _, builder, audit_length, stem = COMMANDS[command_id]
    app = core.Application.get()
    document = app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
    try:
        document.name = title
        design = fusion.Design.cast(document.products.itemByProductType("DesignProductType"))
        if not design:
            raise RuntimeError("New document has no Fusion design")
        design.designType = fusion.DesignTypes.ParametricDesignType
        body = builder(design)
        audit = _audit(design, body, title, audit_length)
        f3d, stl = _export(design, body, stem)
        app.activeViewport.fit()
        message = (
            f"{title}\n"
            f"1 solid hollow body; {audit['sketch_count']} fully constrained sketches.\n"
            f"Bounds mm: {audit['bounds_mm']}\n"
            f"F3D: {f3d}\nSTL: {stl}"
        )
        app.log(message)
        return document
    except Exception:
        document.close(False)
        raise


COMMANDS = {
    MACHINE_ID: (
        "Vacuum D38 - Machine Adapter",
        "Build the printed D38 machine adapter with a 33-to-35 mm final lead",
        _build_machine_adapter, "HoseSpigotLength + MachineLeadLength + MachineAdapterLength",
        "VacuumD38-machine-adapter",
    ),
    NOZZLE_ID: (
        "Vacuum D38 - Crevice Nozzle",
        "Build the printed D38 crevice nozzle with an flat rectangular tip",
        _build_crevice_nozzle, "HoseSpigotLength + NozzleLength",
        "VacuumD38-crevice-nozzle",
    ),
}


class _BuildEventHandler(core.CustomEventHandler):
    def notify(self, args):
        try:
            _create_document(args.additionalInfo)
        except Exception:
            core.Application.get().log("VacuumD38 build failed:\n" + traceback.format_exc())


class _QueueBuild(core.CommandEventHandler):
    def __init__(self, command_id):
        super().__init__()
        self.command_id = command_id

    def notify(self, args):
        app = core.Application.get()
        if not app.fireCustomEvent(BUILD_EVENT_ID, self.command_id):
            raise RuntimeError("Could not queue VacuumD38 build event")


class _AttachCommand(core.CommandCreatedEventHandler):
    def __init__(self, command_id):
        super().__init__()
        self.execute_handler = _QueueBuild(command_id)

    def notify(self, args):
        command = core.CommandCreatedEventArgs.cast(args).command
        if not command.execute.add(self.execute_handler):
            raise RuntimeError("Could not attach VacuumD38 execute handler")


def run(context):
    global _build_event, _build_handler
    if _build_event is not None:
        return
    app = core.Application.get()
    ui = app.userInterface
    panel = ui.allToolbarPanels.itemById(PANEL_ID)
    if panel is None:
        raise RuntimeError("Fusion Utilities > Add-Ins panel is unavailable")
    _build_event = app.registerCustomEvent(BUILD_EVENT_ID)
    if not _build_event:
        raise RuntimeError("Could not register VacuumD38 build event")
    try:
        _build_handler = _BuildEventHandler()
        if not _build_event.add(_build_handler):
            raise RuntimeError("Could not attach VacuumD38 build event")
        for command_id, (name, description, _, _, _) in COMMANDS.items():
            definition = ui.commandDefinitions.addButtonDefinition(command_id, name, description)
            handler = _AttachCommand(command_id)
            _created_handlers.append(handler)
            if not definition.commandCreated.add(handler):
                raise RuntimeError("Could not register " + name)
            if not panel.controls.addCommand(definition):
                raise RuntimeError("Could not add " + name + " to " + PANEL_ID)
    except Exception:
        stop(context)
        raise


def stop(context):
    global _build_event, _build_handler
    app = core.Application.get()
    ui = app.userInterface
    panel = ui.allToolbarPanels.itemById(PANEL_ID)
    for command_id in COMMANDS:
        control = panel.controls.itemById(command_id) if panel else None
        if control:
            control.deleteMe()
        definition = ui.commandDefinitions.itemById(command_id)
        if definition:
            definition.deleteMe()
    if _build_event:
        app.unregisterCustomEvent(BUILD_EVENT_ID)
    _created_handlers.clear()
    _build_event = None
    _build_handler = None
