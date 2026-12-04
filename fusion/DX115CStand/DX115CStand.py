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
Handlers = []


def _build(design):
    root = design.rootComponent
    params = design.userParameters
    for name, value, description in (
        ("BaseWidth", "160 mm", "Overall support width"),
        ("HalfLength", "175 mm", "Length of each base"),
        ("Deck", "8 mm", "Base thickness"),
        ("KeyClearance", "0.55 mm", "Total clearance at each socket"),
        ("SaddleDepth", "12 mm", "Saddle thickness along the machine axis"),
        ("SaddleWidth", "112 mm", "Saddle width across the machine"),
        ("SaddleFloor", "35 mm", "Lowest part of the V above the bench"),
        ("SaddleEdge", "55 mm", "Highest part of the front V"),
        ("RearRise", "150 mm", "Rear saddle rise above the front saddle"),
        ("StrapThickness", "2 mm", "TPU strap thickness"),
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
        sk = polygon(comp, name, vertices)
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
    for offset in (-27.5,-12.5,2.5):
        extrude(base, f"Saddle index {offset}", rect(f"{offset} mm","0 mm",
                "SaddleDepth + KeyClearance","46 mm + KeyClearance"), "Deck", cut)
    # Keep continuous crossmembers at the seam, the indexing deck and the outer feet.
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
    def notify(self, _):
        app = core.Application.get()
        document = app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
        try:
            document.name = "DX115C tilted working cradle V3"
            design = fusion.Design.cast(app.activeProduct)
            design.designType = fusion.DesignTypes.ParametricDesignType
            _build(design)
            app.activeViewport.fit()
            app.log("DX115C stand exported")
        except Exception:
            details = traceback.format_exc()
            (ROOT / "work" / "dx115c-stand" / "build-error.txt").write_text(details, encoding="utf-8")
            app.log(details)
            document.close(False)


class Execute(core.CommandEventHandler):
    def notify(self, _):
        core.Application.get().fireCustomEvent(EVENT_ID)


class Created(core.CommandCreatedEventHandler):
    def notify(self, args):
        handler = Execute()
        Handlers.append(handler)
        args.command.execute.add(handler)


def run(_context):
    app = core.Application.get()
    ui = app.userInterface
    event = app.registerCustomEvent(EVENT_ID)
    builder = BuildQueued()
    event.add(builder)
    definition = ui.commandDefinitions.addButtonDefinition(COMMAND_ID, "Build DX115C Stand",
                                                             "Create and export the adjustable stand")
    created = Created()
    definition.commandCreated.add(created)
    ui.allToolbarPanels.itemById(PANEL_ID).controls.addCommand(definition)
    Handlers.extend((event,builder,created))


def stop(_context):
    app = core.Application.get()
    ui = app.userInterface
    button = ui.allToolbarPanels.itemById(PANEL_ID).controls.itemById(COMMAND_ID)
    if button:
        button.deleteMe()
    definition = ui.commandDefinitions.itemById(COMMAND_ID)
    if definition:
        definition.deleteMe()
    app.unregisterCustomEvent(EVENT_ID)
    Handlers.clear()
