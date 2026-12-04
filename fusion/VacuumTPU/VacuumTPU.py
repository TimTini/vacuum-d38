"""Native, smooth TPU95A D38 hose cuff and a short fit coupon.

The section is rotationally symmetric and deliberately contains no helix or
pitch assumption.  The hose is clamped between a smooth inner insert and a
tapered outer skirt; the two continuous inward lips and the end seat do not
open a leak path through slots.
"""
import json
import traceback
from pathlib import Path

import adsk.core as core
import adsk.fusion as fusion


HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent.parent
EXPORTS = PROJECT / "exports"
WORK = PROJECT / "work"
LOG = WORK / "VacuumTPU.log"
PANEL_ID = "SolidScriptsAddinsPanel"
EVENT_ID = "V_VacuumTPU_BuildEvent"
BUILD_ID = "V_VacuumTPU_BuildCuff"
COUPON_ID = "V_VacuumTPU_BuildFitCoupon"
COMMANDS = {
    BUILD_ID: ("Build TPU95A D38 Cuff", "Build and export the adjustable D38 cuff", False),
    COUPON_ID: ("Build TPU95A D38 Fit Coupon", "Build and export the short fit coupon", True),
}
_event = None
_event_handler = None
_created_handlers = []


def _value(expression):
    return core.ValueInput.createByString(expression)


def _log(message):
    WORK.mkdir(parents=True, exist_ok=True)
    with LOG.open("a", encoding="utf-8") as stream:
        stream.write(message.rstrip() + "\n")


def _mm(design, expression):
    return design.unitsManager.evaluateExpression(expression, "mm") * 10.0


def _parameters(design, coupon):
    rows = [
        ("HoseID", "35 mm", "Measured approximate clear hose bore"),
        ("HoseOD", "38 mm", "Measured approximate diameter over corrugation peaks"),
        ("SocketID", "37.5 mm", "Compliant socket for the rigid 38 mm spigot"),
        ("SocketLength", "6 mm" if coupon else "20 mm", "Depth of rigid spigot socket"),
        ("Engagement", "24 mm", "Hose insertion depth"),
        ("Wall", "2.2 mm", "Nominal socket, skirt and inner tube wall"),
        ("SkirtLead", "0.6 mm", "Radial clearance over hose crests at the mouth"),
        ("SkirtPress", "0.2 mm", "Radial squeeze over hose crests at the seat"),
        ("CoreLead", "0.45 mm", "Radial clearance inside the hose at the mouth"),
        ("CorePress", "0.15 mm", "Radial squeeze inside the hose at the seat"),
        ("SeatZ", "SocketLength + 6 mm", "Axial position of the hose end seat"),
        ("SkirtMouthR", "HoseOD / 2 + SkirtLead", "Skirt radius at the mouth"),
        ("SkirtSeatR", "HoseOD / 2 - SkirtPress", "Skirt radius at the seat"),
        ("CoreMouthR", "HoseID / 2 - CoreLead", "Core radius at the mouth"),
        ("CoreSeatR", "HoseID / 2 + CorePress", "Core radius at the seat"),
        ("FlowR", "HoseID / 2 - Wall + 0.1 mm", "Clear bore through the core"),
    ]
    for name, expression, comment in rows:
        design.userParameters.add(name, _value(expression), "mm", comment)


def _point(x_mm, y_mm):
    return core.Point3D.create(x_mm / 10.0, -y_mm / 10.0, 0)


def _dimension_point(sketch, point, x_expression, y_expression):
    """Anchor a sketch point to the origin with driving dimensions."""
    dims = sketch.sketchDimensions
    constraints = sketch.geometricConstraints
    origin = sketch.originPoint
    xy = point.geometry
    text = core.Point3D.create(xy.x + 0.7, xy.y + 0.7, 0)
    if abs(xy.x) < 1e-8:
        constraints.addVerticalPoints(origin, point)
    else:
        dim = dims.addDistanceDimension(origin, point,
            fusion.DimensionOrientations.HorizontalDimensionOrientation, text)
        dim.parameter.expression = x_expression
    if abs(xy.y) < 1e-8:
        constraints.addHorizontalPoints(origin, point)
    else:
        dim = dims.addDistanceDimension(origin, point,
            fusion.DimensionOrientations.VerticalDimensionOrientation, text)
        dim.parameter.expression = y_expression


def _build(design, coupon):
    _parameters(design, coupon)
    comp = design.rootComponent
    sk = comp.sketches.add(comp.xZConstructionPlane)
    sk.name = "Axial section - socket, face seal and hose pocket"
    r = "SocketID / 2"
    rim = "SeatZ + Engagement"
    vertices = [
        (r + " + 0.5 mm", "0 mm"),
        (r + " + Wall", "0 mm"),
        (r + " + Wall", "SocketLength - 2 mm"),
        ("SkirtSeatR + Wall", "SeatZ"),
        ("SkirtMouthR + Wall", rim),
        ("SkirtMouthR", rim),
        ("SkirtSeatR", "SeatZ"),
        ("(SkirtSeatR + CoreSeatR) / 2 + 0.4 mm", "SeatZ"),
        ("(SkirtSeatR + CoreSeatR) / 2", "SeatZ + 0.6 mm"),
        ("(SkirtSeatR + CoreSeatR) / 2 - 0.4 mm", "SeatZ"),
        ("CoreSeatR", "SeatZ"),
        ("CoreMouthR", rim),
        ("FlowR", rim),
        ("FlowR", "SocketLength + 4.8 mm"),
        (r, "SocketLength"),
        (r, "1 mm"),
    ]
    coords=[_point(_mm(design,x),_mm(design,y)) for x,y in vertices]
    lines=sk.sketchCurves.sketchLines
    chain=[lines.addByTwoPoints(coords[0],coords[1])]
    for pt in coords[2:]:
        chain.append(lines.addByTwoPoints(chain[-1].endSketchPoint,pt))
    chain.append(lines.addByTwoPoints(chain[-1].endSketchPoint,chain[0].startSketchPoint))
    for line,(x,y) in zip(chain,vertices):
        _dimension_point(sk,line.startSketchPoint,x,y)
    if not sk.isFullyConstrained or sk.profiles.count != 1:
        raise RuntimeError("Expected one fully constrained section")
    rev=comp.features.revolveFeatures
    data=rev.createInput(sk.profiles.item(0),comp.zConstructionAxis,
                         fusion.FeatureOperations.NewBodyFeatureOperation)
    data.setAngleExtent(False,_value("360 deg"))
    feature=rev.add(data)
    feature.name="Revolve TPU cuff section"
    sk.isVisible=False
    body=feature.bodies.item(0)
    body.name="TPU 95A fit coupon" if coupon else "TPU 95A cuff"
    return body


def _check_and_export(app, document, design, coupon):
    if not design.computeAll():
        raise RuntimeError("Fusion recompute failed")
    sketches = []
    unhealthy = []
    solids = []
    for component in design.allComponents:
        for sketch in component.sketches:
            sketches.append(component.name + "/" + sketch.name)
            if not sketch.isFullyConstrained:
                raise RuntimeError("Unconstrained sketch: " + sketches[-1])
        for feature in component.features:
            if feature.healthState != fusion.FeatureHealthStates.HealthyFeatureHealthState:
                unhealthy.append(feature.name + ": " + feature.errorOrWarningMessage)
        for body in component.bRepBodies:
            if body.isSolid:
                solids.append(body)
    if unhealthy:
        raise RuntimeError("Unhealthy features: " + repr(unhealthy))
    if len(solids) != 1:
        raise RuntimeError("Expected one solid body, got %d" % len(solids))
    body = solids[0]
    box = body.preciseBoundingBox
    extents = [(getattr(box.maxPoint, axis) - getattr(box.minPoint, axis)) * 10.0 for axis in "xyz"]
    if min(extents) <= 0:
        raise RuntimeError("Invalid body bounds: " + repr(extents))
    EXPORTS.mkdir(parents=True, exist_ok=True)
    stem = "VacuumTPU_FitCoupon" if coupon else "VacuumTPU_Cuff"
    manager = design.exportManager
    f3d = EXPORTS / (stem + ".f3d")
    stl = EXPORTS / (stem + ".stl")
    if not manager.execute(manager.createFusionArchiveExportOptions(str(f3d))):
        raise RuntimeError("F3D export failed")
    stl_options = manager.createSTLExportOptions(body, str(stl))
    stl_options.meshRefinement = fusion.MeshRefinementSettings.MeshRefinementHigh
    if not manager.execute(stl_options):
        raise RuntimeError("STL export failed")
    report = {
        "status": "passed", "coupon": coupon, "sketch_count": len(sketches),
        "unconstrained": [], "unhealthy": [], "solid_count": 1,
        "bounds_mm": [round(x, 3) for x in extents],
        "volume_mm3": round(body.physicalProperties.volume * 1000.0, 3),
        "f3d": str(f3d), "stl": str(stl),
    }
    _log(json.dumps(report, ensure_ascii=False))
    app.activeViewport.fit()
    return report


def build_and_export(coupon):
    app = core.Application.get()
    document = app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
    document.name = "VacuumTPU D38 Fit Coupon" if coupon else "VacuumTPU D38 Cuff"
    try:
        design = fusion.Design.cast(app.activeProduct)
        design.designType = fusion.DesignTypes.ParametricDesignType
        body = _build(design, coupon)
        report = _check_and_export(app, document, design, coupon)
        _log(json.dumps({"event": "build", "body": body.name, **report}, ensure_ascii=False))
    except Exception:
        _log(traceback.format_exc())
        document.close(False)
        raise


class _BuildEvent(core.CustomEventHandler):
    def notify(self, args):
        try:
            build_and_export(args.additionalInfo == COUPON_ID)
        except Exception:
            # Automated runs consume the workspace log; never interrupt them with a modal.
            _log("Build command failed: " + traceback.format_exc())


class _CommandCreated(core.CommandCreatedEventHandler):
    def __init__(self, command_id):
        super().__init__()
        self.command_id = command_id
        self.execute_handler = _CommandExecute(command_id)

    def notify(self, args):
        command = core.CommandCreatedEventArgs.cast(args).command
        if not command.execute.add(self.execute_handler):
            raise RuntimeError("Could not attach command handler")


class _CommandExecute(core.CommandEventHandler):
    def __init__(self, command_id):
        super().__init__()
        self.command_id = command_id

    def notify(self, _args):
        app = core.Application.get()
        if not app.fireCustomEvent(EVENT_ID, self.command_id):
            raise RuntimeError("Could not queue VacuumTPU build")


def run(context):
    global _event, _event_handler
    if _event is not None:
        return
    app = core.Application.get()
    panel = app.userInterface.allToolbarPanels.itemById(PANEL_ID)
    if panel is None:
        raise RuntimeError("Fusion panel unavailable: " + PANEL_ID)
    _event = app.registerCustomEvent(EVENT_ID)
    if not _event:
        raise RuntimeError("Could not register VacuumTPU event")
    _event_handler = _BuildEvent()
    if not _event.add(_event_handler):
        raise RuntimeError("Could not attach VacuumTPU event")
    try:
        for command_id, (name, description, _coupon) in COMMANDS.items():
            definition = app.userInterface.commandDefinitions.addButtonDefinition(
                command_id, name, description)
            handler = _CommandCreated(command_id)
            _created_handlers.append(handler)
            if not definition.commandCreated.add(handler):
                raise RuntimeError("Could not register " + name)
            if not panel.controls.addCommand(definition):
                raise RuntimeError("Could not add " + name)
        _log("VacuumTPU add-in loaded; commands=" + ",".join(COMMANDS))
    except Exception:
        stop(context)
        raise


def stop(context):
    global _event, _event_handler
    app = core.Application.get()
    panel = app.userInterface.allToolbarPanels.itemById(PANEL_ID)
    for command_id in COMMANDS:
        control = panel.controls.itemById(command_id) if panel else None
        if control:
            control.deleteMe()
        definition = app.userInterface.commandDefinitions.itemById(command_id)
        if definition:
            definition.deleteMe()
    if _event:
        app.unregisterCustomEvent(EVENT_ID)
    _event = None
    _event_handler = None
    _created_handlers.clear()
