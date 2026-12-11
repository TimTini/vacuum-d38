"""Build the DX115C working cradle as a native parametric Fusion assembly."""
from pathlib import Path
import traceback

import adsk.core as core
import adsk.fusion as fusion

P = core.Point3D.create
V = core.ValueInput.createByString
ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "exports" / "dx115c-two-saddle"
PANEL_ID = "SolidScriptsAddinsPanel"
EVENT_ID = "DX115C_BuildStandEvent"
PREVIEW_ID = "DX115C_BuildTwoSaddlePreview"
Handlers = []


def _build(design):
    root = design.rootComponent
    params = design.userParameters
    for name, value, description in (
        ("BaseWidth", "160 mm", "Overall support width"),
        ("HalfLength", "175 mm", "Length of each base"),
        ("Deck", "12 mm", "Base thickness"),
        ("KeyClearance", "0.55 mm", "Total clearance at each socket"),
        ("SaddleDepth", "12 mm", "Saddle thickness along the machine axis"),
    ):
        params.add(name, V(value), "mm", description)

    params.add("HandleMeasuredAngle", V("180 deg"), "deg", "Angle covered by the measured handle arc")
    for name, value, description in (
        ("HeadDiameter", "110 mm", "Estimated head diameter at the contact station"),
        ("HandleArc", "140 mm", "Measured arc length at grip"),
        ("GuideClearance", "3.5 mm", "Radial gap from nominal machine to lateral guide"),
        ("HeadSeatR", "HeadDiameter / 2 + GuideClearance", "Front guide radius"),
        ("HandleSeatR", "HandleArc * (1 rad / HandleMeasuredAngle) + GuideClearance", "Rear guide radius"),
        ("FrontBearingHeight", "100 mm", "Front pad top measured from the floor"),
        ("RearBearingHeight", "200 mm", "Rear pad top measured from the floor"),
        ("SeatLip", "7 mm", "Material at each saddle lip"),
        ("SaddleIndexPitch", "20 mm", "Distance between adjacent locating slots"),
        ("OuterRailWidth", "20 mm", "Uniform perimeter width on each base half"),
        ("BaseCornerFillet", "7 mm", "Outside corners of the assembled base"),
        ("BaseRimFillet", "2 mm", "Upper exterior edges of the base"),
        ("BaseWindowFillet", "5 mm", "Corners of the four weight-saving openings"),
        ("SaddleCornerFillet", "1.2 mm", "Outside corners of the upright saddle"),
        ("SaddleWindowFillet", "5 mm", "Inside corners of the upright openings"),
        ("SaddleWindowLip", "1 mm", "Round over upright window openings on both faces"),
        ("DovetailDepth", "8 mm", "Dovetail length across the center seam"),
        ("DovetailPlay", "0.3 mm", "Clearance around the printed mating dovetail"),
    ):
        params.add(name, V(value), "mm", description)

    def cm(expression):
        return design.unitsManager.evaluateExpression(expression, "mm")

    def polygon(comp, name, vertices):
        sketch = comp.sketches.add(comp.xYConstructionPlane)
        sketch.name = name
        points = [P(cm(x), cm(y), 0) for x, y in vertices]
        lines = sketch.sketchCurves.sketchLines
        seeds = [P(p.x + (i+1)*.027, p.y + (i+1)*.039, 0) for i,p in enumerate(points)]
        chain = [lines.addByTwoPoints(seeds[0], seeds[1])]
        for point in seeds[2:]:
            chain.append(lines.addByTwoPoints(chain[-1].endSketchPoint, point))
        chain.append(lines.addByTwoPoints(chain[-1].endSketchPoint, chain[0].startSketchPoint))
        driving = []
        for line, (xe, ye), point in zip(chain, vertices, points):
            loc = line.startSketchPoint
            for expression, coordinate, orientation, alignment in (
                (xe, point.x, fusion.DimensionOrientations.HorizontalDimensionOrientation,
                 sketch.geometricConstraints.addVerticalPoints),
                (ye, point.y, fusion.DimensionOrientations.VerticalDimensionOrientation,
                 sketch.geometricConstraints.addHorizontalPoints),
            ):
                if abs(coordinate) < 1e-8:
                    alignment(sketch.originPoint, loc)
                else:
                    dim = sketch.sketchDimensions.addDistanceDimension(
                        sketch.originPoint, loc, orientation, P(point.x + .4, point.y + .4, 0))
                    driving.append((dim, expression))
        for dim, expression in driving:
            dim.parameter.expression = f"abs({expression})"
        if not sketch.isFullyConstrained or sketch.profiles.count != 1:
            raise RuntimeError(f"{comp.name}/{name}: unconstrained or invalid profile")
        return sketch

    def extrude(comp, name, vertices, depth, operation):
        sk = polygon(comp, name, vertices) if isinstance(vertices, list) else vertices
        ext = comp.features.extrudeFeatures
        data = ext.createInput(sk.profiles.item(0), operation)
        data.setOneSideExtent(fusion.DistanceExtentDefinition.create(V(depth)),
                              fusion.ExtentDirections.PositiveExtentDirection)
        feat = ext.add(data)
        feat.name = name
        sk.isVisible = False
        if feat.healthState != fusion.FeatureHealthStates.HealthyFeatureHealthState:
            raise RuntimeError(name + ": " + feat.errorOrWarningMessage)
        return feat

    def rect(x, y, width, height):
        left, right = f"({x})-({width})/2", f"({x})+({width})/2"
        bottom, top = f"({y})-({height})/2", f"({y})+({height})/2"
        return [(left,bottom),(right,bottom),(right,top),(left,top)]

    def through_edges(body, depth):
        return [edge for edge in body.edges if abs(edge.length-depth) < 1e-7
                and abs(edge.boundingBox.maxPoint.z-edge.boundingBox.minPoint.z-depth) < 1e-7]

    def fillet(comp, name, *groups):
        features = comp.features.filletFeatures
        data = features.createInput()
        for edges, radius, count in groups:
            if len(edges) != count:
                raise RuntimeError(f"{comp.name}/{radius}: expected {count} edges, found {len(edges)}")
            selection = core.ObjectCollection.create()
            for edge in edges:
                selection.add(edge)
            data.edgeSetInputs.addConstantRadiusEdgeSet(selection, V(radius), False)
        feature = features.add(data)
        feature.name = name
        if feature.healthState != fusion.FeatureHealthStates.HealthyFeatureHealthState:
            raise RuntimeError(name + ": " + feature.errorOrWarningMessage)

    def pose(x, y, degrees=0, axis=(0,0,1)):
        import math
        matrix = core.Matrix3D.create()
        matrix.setToRotation(math.radians(degrees), core.Vector3D.create(*axis), P(0,0,0))
        matrix.translation = core.Vector3D.create(x/10,y/10,0)
        return matrix

    new = fusion.FeatureOperations.NewBodyFeatureOperation
    cut = fusion.FeatureOperations.CutFeatureOperation
    base = root.occurrences.addNewComponent(pose(87.5,0)).component
    base.name = "Base half - print twice"
    extrude(base, "Flat base", rect("0 mm","0 mm","HalfLength","BaseWidth"), "Deck", new)
    index_offsets = (
        "-12.5 mm - SaddleIndexPitch",
        "-12.5 mm",
        "-12.5 mm + SaddleIndexPitch",
        "-12.5 mm + 2 * SaddleIndexPitch",
    )
    for offset in index_offsets:
        extrude(base, f"Saddle index {offset.removesuffix(' mm')}", rect(offset,"0 mm",
                "SaddleDepth + KeyClearance","46 mm + KeyClearance"), "Deck", cut)
    # Leave a uniform perimeter and continuous material around the index slots.
    window_edge = "(BaseWidth / 2 - OuterRailWidth)"
    for side in (-1, 1):
        y = f"{side} * (31 mm + {window_edge}) / 2"
        extrude(base, f"Rail window {side}", rect("0 mm", y, "HalfLength - 2 * OuterRailWidth",
                f"{window_edge} - 31 mm"), "Deck", cut)
    end_edge = "(HalfLength / 2 - OuterRailWidth)"
    for side in (-1, 1):
        extrude(base, f"Index end window {side}", rect(
            f"{side} * ({end_edge} + 47.5 mm) / 2", "0 mm",
            f"{end_edge} - 47.5 mm", "46 mm"), "Deck", cut)
    seam = "-HalfLength / 2"
    extrude(base, "Integral male dovetail", [
        (seam+" + 0.8 mm", "51 mm"),
        (seam, "51 mm"),
        (seam+" - DovetailDepth", "48 mm"),
        (seam+" - DovetailDepth", "64 mm"),
        (seam, "61 mm"),
        (seam+" + 0.8 mm", "61 mm"),
    ], "Deck", fusion.FeatureOperations.JoinFeatureOperation)
    extrude(base, "Matching open dovetail slot", [
        (seam+" - 1 mm", "-61 mm - DovetailPlay"),
        (seam, "-61 mm - DovetailPlay"),
        (seam+" + DovetailDepth + DovetailPlay", "-64 mm - DovetailPlay"),
        (seam+" + DovetailDepth + DovetailPlay", "-48 mm + DovetailPlay"),
        (seam, "-51 mm + DovetailPlay"),
        (seam+" - 1 mm", "-51 mm + DovetailPlay"),
    ], "Deck", cut)
    body = base.bRepBodies.item(0)
    half_x, half_y, deck = cm("HalfLength/2"), cm("BaseWidth/2"), cm("Deck")
    corners = []
    windows = []
    window_x = cm("HalfLength/2 - OuterRailWidth")
    window_y = cm(window_edge)
    for edge in through_edges(body, deck):
        point = edge.startVertex.geometry
        x, y = abs(point.x), abs(point.y)
        if abs(point.x-half_x)<1e-7 and abs(y-half_y)<1e-7:
            corners.append(edge)
        if ((abs(x-window_x)<1e-7 and min(abs(y-w) for w in (3.1, window_y))<1e-7)
                or (abs(y-2.3)<1e-7 and min(abs(x-w) for w in (4.75, window_x))<1e-7)):
            windows.append(edge)
    ridges = []
    for edge in body.edges:
        bounds = edge.boundingBox
        lo, hi = bounds.minPoint, bounds.maxPoint
        if abs(lo.z-deck)<1e-7 and abs(hi.z-deck)<1e-7 and (
            (abs(lo.x-half_x)<1e-7 and abs(hi.x-half_x)<1e-7)
            or (abs(hi.y-lo.y)<1e-7 and abs(abs(lo.y)-half_y)<1e-7)
        ):
            ridges.append(edge)
    fillet(base, "Round exterior base edges",
           (corners, "BaseCornerFillet", 2), (ridges, "BaseRimFillet", 3),
           (windows, "BaseWindowFillet", 16))
    base.bRepBodies.item(0).name = "Base half"
    root.occurrences.addExistingComponent(base, pose(-87.5,0,180))

    for x, label, bearing, radius in (
        (-69, "Front head", "FrontBearingHeight", "HeadSeatR"),
        (81, "Rear handle", "RearBearingHeight", "HandleSeatR"),
    ):
        comp = root.occurrences.addNewComponent(pose(x,0,-90,(0,1,0))).component
        comp.name = label + " semicircular saddle"
        # Keep the guide concentric with the nominal machine section sitting on the pad.
        height = f"{bearing} + {radius} - GuideClearance"
        width = f"({radius} + SeatLip)"
        lower_shoulder = f"{bearing} - GuideClearance - 8 mm"
        blank = [
            ("0.6 mm", "-23 mm"), ("Deck", "-23 mm"),
            ("Deck", "-31 mm"), (lower_shoulder, f"-{width}"),
            (height, f"-{width}"), (height, width),
            (lower_shoulder, width), ("Deck", "31 mm"),
            ("Deck", "23 mm"), ("0.6 mm", "23 mm"),
        ]
        extrude(comp, "Open saddle blank", blank, "SaddleDepth", new)
        sketch = comp.sketches.add(comp.xYConstructionPlane)
        sketch.name = label + " circular guide clearance"
        middle = P(cm(height), 0, 0)
        circle = sketch.sketchCurves.sketchCircles.addByCenterRadius(middle, cm(radius))
        center = circle.centerSketchPoint
        sketch.geometricConstraints.addHorizontalPoints(sketch.originPoint, center)
        dims = sketch.sketchDimensions
        offset = dims.addDistanceDimension(sketch.originPoint, center,
            fusion.DimensionOrientations.HorizontalDimensionOrientation, P(middle.x/2, 1, 0))
        offset.parameter.expression = height
        dims.addDiameterDimension(circle, P(middle.x + 2, 2, 0)).parameter.expression = f"2 * {radius}"
        extrude(comp, "Cut half-circle guide", sketch, "SaddleDepth", cut)
        floor_depth = "(GuideClearance + 6 mm)"
        # The fill extends into both sides, so each arc ends at the flat bearing surface.
        extrude(comp, "Continuous flat bearing surface",
                rect(f"{bearing} - {floor_depth}/2", "0 mm", floor_depth, f"2 * {radius}"),
                "SaddleDepth", fusion.FeatureOperations.JoinFeatureOperation)
        bottom, top = "Deck + 16 mm", f"{lower_shoulder} - 6 mm"
        for side in (-1, 1):
            inner = f"{side} * 10 mm"
            vertices = []
            for level in (bottom, top):
                outer = (f"{side} * (23 mm + ({width} - 31 mm) * "
                         f"(({level}) - Deck) / (({lower_shoulder}) - Deck))")
                vertices.extend(((level, inner), (level, outer)))
            vertices[-2:] = reversed(vertices[-2:])
            extrude(comp, f"Upright window {side}", vertices, "SaddleDepth", cut)
        if comp.bRepBodies.count != 1 or not comp.bRepBodies.item(0).isSolid:
            raise RuntimeError(label + " saddle must be one solid")
        depth = cm("SaddleDepth")
        edges = through_edges(comp.bRepBodies.item(0), depth)
        outer = [edge for edge in edges
                 if abs(abs(edge.startVertex.geometry.y)-cm(width))<1e-7]
        inner = [edge for edge in edges
                 if min(abs(edge.startVertex.geometry.x-cm(level)) for level in (bottom, top))<1e-7]
        fillet(comp, "Round saddle silhouette and windows",
               (outer, "SaddleCornerFillet", 4), (inner, "SaddleWindowFillet", 8))
        window_lips = []
        for face in comp.bRepBodies.item(0).faces:
            bounds = face.boundingBox
            lo, hi = bounds.minPoint.z, bounds.maxPoint.z
            if abs(hi-lo)<1e-7 and min(abs(lo), abs(lo-depth))<1e-7:
                window_lips.extend(edge for loop in face.loops if not loop.isOuter for edge in loop.edges)
        fillet(comp, "Round over both sides of saddle windows",
               (window_lips, "SaddleWindowLip", 32))
        comp.bRepBodies.item(0).name = label + " saddle"


    if not design.computeAll():
        raise RuntimeError("Fusion compute failed")
    unlocked = [f"{c.name}/{s.name}" for c in design.allComponents for s in c.sketches
                if not s.isFullyConstrained]
    if unlocked:
        raise RuntimeError("Unconstrained sketches: " + ", ".join(unlocked))
    manager = design.exportManager
    OUTPUT.mkdir(parents=True, exist_ok=True)
    archive = OUTPUT / "DX115C-two-saddle-preview.f3d"
    if not manager.execute(manager.createFusionArchiveExportOptions(str(archive))):
        raise RuntimeError("Fusion preview archive export failed")


class BuildQueued(core.CustomEventHandler):
    def notify(self, args):
        app = core.Application.get()
        document = app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
        try:
            document.name = "DX115C - rounded frame and saddle openings"
            design = fusion.Design.cast(app.activeProduct)
            design.designType = fusion.DesignTypes.ParametricDesignType
            _build(design)
            view = app.activeViewport
            camera = view.camera
            camera.viewOrientation = core.ViewOrientations.IsoTopRightViewOrientation
            camera.isFitView = True
            camera.isSmoothTransition = False
            view.camera = camera
            view.fit()
            app.log("DX115C stand exported")
        except Exception:
            details = traceback.format_exc()
            log_path = ROOT / "work" / "dx115c-stand" / "build-error.txt"
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log_path.write_text(details, encoding="utf-8")
            app.log(details)
            document.close(False)


class Execute(core.CommandEventHandler):
    def __init__(self, command_id):
        super().__init__()
        self.command_id = command_id

    def notify(self, _):
        core.Application.get().fireCustomEvent(EVENT_ID, self.command_id)


class Created(core.CommandCreatedEventHandler):
    def __init__(self, command_id):
        super().__init__()
        self.command_id = command_id

    def notify(self, args):
        handler = Execute(self.command_id)
        Handlers.append(handler)
        args.command.execute.add(handler)


def run(_context):
    app = core.Application.get()
    ui = app.userInterface
    event = app.registerCustomEvent(EVENT_ID)
    builder = BuildQueued()
    event.add(builder)
    definition = ui.commandDefinitions.addButtonDefinition(
        PREVIEW_ID, "Preview DX115C Two Saddles", "Open the four-position DX115C stand in Fusion")
    created = Created(PREVIEW_ID)
    definition.commandCreated.add(created)
    ui.allToolbarPanels.itemById(PANEL_ID).controls.addCommand(definition)
    Handlers.append(created)
    Handlers.extend((event, builder))


def stop(_context):
    app = core.Application.get()
    ui = app.userInterface
    panel = ui.allToolbarPanels.itemById(PANEL_ID)
    button = panel.controls.itemById(PREVIEW_ID)
    if button:
        button.deleteMe()
    definition = ui.commandDefinitions.itemById(PREVIEW_ID)
    if definition:
        definition.deleteMe()
    app.unregisterCustomEvent(EVENT_ID)
    Handlers.clear()
