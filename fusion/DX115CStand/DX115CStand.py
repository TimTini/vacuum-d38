"""Build the DX115C working cradle as a native parametric Fusion assembly."""
from pathlib import Path
import traceback

import adsk.core as core
import adsk.fusion as fusion

P = core.Point3D.create
V = core.ValueInput.createByString
ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "exports" / "dx115c-stand-v3"
PANEL_ID = "SolidScriptsAddinsPanel"
COMMAND_ID = "DX115C_BuildStand"
EVENT_ID = "DX115C_BuildStandEvent"
PREVIEW_ID = "DX115C_BuildTwoSaddlePreview"
Handlers = []


def _build(design, two_saddles=False):
    root = design.rootComponent
    params = design.userParameters
    for name, value, description in (
        ("BaseWidth", "160 mm", "Overall support width"),
        ("HalfLength", "175 mm", "Length of each base"),
        ("Deck", "12 mm" if two_saddles else "8 mm", "Base thickness"),
        ("KeyClearance", "0.55 mm", "Total clearance at each socket"),
        ("SaddleDepth", "12 mm", "Saddle thickness along the machine axis"),
        ("SaddleWidth", "112 mm", "Saddle width across the machine"),
        ("SaddleFloor", "35 mm", "Lowest part of the V above the bench"),
        ("SaddleEdge", "55 mm", "Highest part of the front V"),
        ("StrapThickness", "2 mm", "TPU strap thickness"),
    ):
        params.add(name, V(value), "mm", description)

    if two_saddles:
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
    else:
        params.add("RearRise", V("150 mm"), "mm", "Rear saddle rise above the front saddle")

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
    ) if two_saddles else ("-27.5 mm", "-12.5 mm", "2.5 mm")
    for offset in index_offsets:
        extrude(base, f"Saddle index {offset.removesuffix(' mm')}", rect(offset,"0 mm",
                "SaddleDepth + KeyClearance","46 mm + KeyClearance"), "Deck", cut)
    if two_saddles:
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
    else:
        for side in (-1, 1):
            y = f"{side} * (BaseWidth / 4 + 9 mm)"
            extrude(base, f"Rail window {side}", rect("3 mm", y, "HalfLength - 48 mm",
                    "BaseWidth / 2 - 40 mm"), "Deck", cut)
        extrude(base, "Inner rail window", rect("-58 mm","0 mm","40 mm","90 mm"), "Deck", cut)
        extrude(base, "Outer rail window", rect("HalfLength / 2 - 28 mm","0 mm",
                "30 mm","36 mm"), "Deck", cut)
        extrude(base, "Printed stop socket", rect("30.5 mm","0 mm",
                "SaddleDepth + KeyClearance","46 mm + KeyClearance"), "Deck", cut)
        for side in (-56,56):
            extrude(base, f"Bridge socket {side}", rect("-HalfLength / 2 + 14 mm",f"{side} mm",
                    "10 mm + KeyClearance","14 mm + KeyClearance"), "Deck", cut)
    base.bRepBodies.item(0).name = "Base half"
    root.occurrences.addExistingComponent(base, pose(-87.5,0,180))

    if two_saddles:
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
    else:
        front = root.occurrences.addNewComponent(pose(-69,0,-90,(0,1,0))).component
        front.name = "Adjustable V saddle - front low"
        rear = root.occurrences.addNewComponent(pose(81,0,-90,(0,1,0))).component
        rear.name = "Adjustable V saddle - rear raised and strap anchors"
        for comp, raised in ((front, False), (rear, True)):
            rise = " + RearRise" if raised else ""
            left_hook = [
                ("34 mm" + rise, "-SaddleWidth/2"),
                ("34 mm" + rise, "-SaddleWidth/2 - 9 mm"),
                ("32.25 mm" + rise, "-SaddleWidth/2 - 9 mm"),
                ("32.25 mm" + rise, "-SaddleWidth/2 - 13 mm"),
                ("40.25 mm" + rise, "-SaddleWidth/2 - 13 mm"),
                ("40.25 mm" + rise, "-SaddleWidth/2 - 9 mm"),
                ("38.5 mm" + rise, "-SaddleWidth/2 - 9 mm"),
                ("38.5 mm" + rise, "-SaddleWidth/2"),
            ] if raised else []
            vertices = [
                ("0.6 mm","-23 mm"), ("Deck","-23 mm"), ("Deck","-SaddleWidth/2"),
                *left_hook,
                ("SaddleEdge" + rise,"-SaddleWidth/2"), ("SaddleFloor" + rise,"-6 mm"),
                ("SaddleFloor" + rise,"6 mm"), ("SaddleEdge" + rise,"SaddleWidth/2"),
                *((z, f"-({y})") for z,y in reversed(left_hook)),
                ("Deck","SaddleWidth/2"), ("Deck","23 mm"), ("0.6 mm","23 mm"),
            ]
            extrude(comp, "V saddle and locating tongue", vertices, "SaddleDepth", new)
            comp.bRepBodies.item(0).name = "V saddle rear" if raised else "V saddle front"

        # Two open triangles leave a center post, diagonal webs and two edge rails.
        for side in (-1, 1):
            vertices = [
                ("Deck + 10 mm", f"{side} * 10 mm"),
                ("Deck + 10 mm", f"{side} * (SaddleWidth / 2 - 10 mm)"),
                ("SaddleFloor + RearRise - 16 mm", f"{side} * (SaddleWidth / 2 - 10 mm)"),
            ]
            extrude(rear, f"Diagonal frame window {side}", vertices, "SaddleDepth", cut)

        extrude(rear, "Center truss window", [
            ("Deck + 24 mm", "0 mm"),
            ("SaddleFloor + RearRise - 35 mm", "SaddleWidth / 4"),
            ("SaddleFloor + RearRise - 35 mm", "-SaddleWidth / 4"),
        ], "SaddleDepth", cut)

        stop_comp = root.occurrences.addNewComponent(pose(-112,0,-90,(0,1,0))).component
        stop_comp.name = "Lower stop - check contact against fixed shell"
        stop_profile = [
            ("0.6 mm","-23 mm"), ("Deck","-23 mm"), ("Deck","-53 mm"),
            ("65 mm","-53 mm"), ("65 mm","-27 mm"), ("16 mm","-27 mm"),
            ("16 mm","27 mm"), ("65 mm","27 mm"), ("65 mm","53 mm"),
            ("Deck","53 mm"), ("Deck","23 mm"), ("0.6 mm","23 mm"),
        ]
        extrude(stop_comp, "Open fork and locating tongue", stop_profile, "SaddleDepth", new)
        stop_comp.bRepBodies.item(0).name = "Lower stop"

        strap_occ = root.occurrences.addNewComponent(pose(0,102))
        strap = strap_occ.component
        strap.name = "TPU 95A strap - flat reference, attach after printing"
        extrude(strap, "TPU strap blank", rect("0 mm","0 mm","244 mm","24 mm"), "StrapThickness", new)
        for index, offset in enumerate((-110,40,50,60,70,80,90,100,110)):
            x = f"{offset} mm"
            y = "SaddleDepth / 2 + 0.35 mm"
            # Clip the four slot corners to reduce tear initiation.
            hole = [
                (x+"-2.7 mm",f"-({y})"), (x+"+2.7 mm",f"-({y})"),
                (x+"+3.3 mm",f"-({y})+0.6 mm"), (x+"+3.3 mm",f"({y})-0.6 mm"),
                (x+"+2.7 mm",y), (x+"-2.7 mm",y),
                (x+"-3.3 mm",f"({y})-0.6 mm"), (x+"-3.3 mm",f"-({y})+0.6 mm"),
            ]
            extrude(strap, f"Strap hole {index + 1}", hole, "StrapThickness", cut)
        strap.bRepBodies.item(0).name = "TPU retaining strap"
        strap_occ.isLightBulbOn = False

    if not two_saddles:
        bridge = root.occurrences.addNewComponent(pose(0,63,90,(1,0,0))).component
        bridge.name = "Printed bridge clip - print twice"
        vertices = [
            ("-19 mm","0.6 mm"), ("-9 mm","0.6 mm"), ("-9 mm","Deck"),
            ("9 mm","Deck"), ("9 mm","0.6 mm"), ("19 mm","0.6 mm"),
            ("19 mm","Deck + 5 mm"), ("-19 mm","Deck + 5 mm"),
        ]
        extrude(bridge, "Bridge and two locating tongues", vertices, "14 mm", new)
        bridge.bRepBodies.item(0).name = "Bridge clip"
        root.occurrences.addExistingComponent(bridge, pose(0,-49,90,(1,0,0)))

    if not design.computeAll():
        raise RuntimeError("Fusion compute failed")
    unlocked = [f"{c.name}/{s.name}" for c in design.allComponents for s in c.sketches
                if not s.isFullyConstrained]
    if unlocked:
        raise RuntimeError("Unconstrained sketches: " + ", ".join(unlocked))
    manager = design.exportManager
    if two_saddles:
        output = OUTPUT.parent / "dx115c-two-saddle"
        output.mkdir(parents=True, exist_ok=True)
        archive = output / "DX115C-two-saddle-preview.f3d"
        if not manager.execute(manager.createFusionArchiveExportOptions(str(archive))):
            raise RuntimeError("Fusion preview archive export failed")
        return
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for comp, stem in ((base,"Base-half"),(front,"V-saddle-front"),(rear,"V-saddle-rear"),(bridge,"Bridge-clip"),(strap,"TPU-strap"),(stop_comp,"Lower-stop")):
        body = comp.bRepBodies.item(0)
        if comp.bRepBodies.count != 1 or not body.isSolid:
            raise RuntimeError("Expected one solid: " + comp.name)
        options = manager.createSTLExportOptions(body, str(OUTPUT / (stem + ".stl")))
        options.meshRefinement = fusion.MeshRefinementSettings.MeshRefinementHigh
        if not manager.execute(options):
            raise RuntimeError("STL export failed: " + stem)
    if not manager.execute(manager.createFusionArchiveExportOptions(str(OUTPUT / "DX115C-stand.f3d"))):
        raise RuntimeError("Fusion archive export failed")


class BuildQueued(core.CustomEventHandler):
    def notify(self, args):
        app = core.Application.get()
        two_saddles = args.additionalInfo == PREVIEW_ID
        document = app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
        try:
            document.name = "DX115C - rounded frame and saddle openings" if two_saddles else "DX115C tilted working cradle V3"
            design = fusion.Design.cast(app.activeProduct)
            design.designType = fusion.DesignTypes.ParametricDesignType
            _build(design, two_saddles)
            view = app.activeViewport
            if two_saddles:
                camera = view.camera
                camera.viewOrientation = core.ViewOrientations.IsoTopRightViewOrientation
                camera.isFitView = True
                camera.isSmoothTransition = False
                view.camera = camera
            view.fit()
            app.log("DX115C stand exported")
        except Exception:
            details = traceback.format_exc()
            error_log = ROOT / "work" / "dx115c-stand" / "build-error.txt"
            error_log.parent.mkdir(parents=True, exist_ok=True)
            error_log.write_text(details, encoding="utf-8")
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
    for command_id, title, description in (
        (COMMAND_ID, "Build DX115C Stand", "Create and export the adjustable 45 degree stand"),
        (PREVIEW_ID, "Preview DX115C Two Saddles", "Open the two semicircular saddles in Fusion"),
    ):
        definition = ui.commandDefinitions.addButtonDefinition(command_id, title, description)
        created = Created(command_id)
        definition.commandCreated.add(created)
        ui.allToolbarPanels.itemById(PANEL_ID).controls.addCommand(definition)
        Handlers.append(created)
    Handlers.extend((event, builder))


def stop(_context):
    app = core.Application.get()
    ui = app.userInterface
    panel = ui.allToolbarPanels.itemById(PANEL_ID)
    for command_id in (COMMAND_ID, PREVIEW_ID):
        button = panel.controls.itemById(command_id)
        if button:
            button.deleteMe()
        definition = ui.commandDefinitions.itemById(command_id)
        if definition:
            definition.deleteMe()
    app.unregisterCustomEvent(EVENT_ID)
    Handlers.clear()
