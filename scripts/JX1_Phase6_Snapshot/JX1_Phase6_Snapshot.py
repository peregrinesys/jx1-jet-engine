# JX1_Phase6.py -- Autodesk Fusion, non-functional educational presentation.
#
# FIRST RUN: builds one independent presentation snapshot and shows CUTAWAY.
# RERUN: enter FULL, CUTAWAY, INTERNAL, EXPLODED, RESTORE, or REBUILD.
# REBUILD refreshes the snapshot after editing Phases 1-5. No document save.
#
# Source geometry, source appearances, parameters and source transforms are
# never edited. Only the source root-occurrence light bulbs are temporarily
# changed. RESTORE restores their captured pre-Phase-6 visibility.
# All edge refinements operate on independent Phase-6 snapshot bodies.
# One snapshot is reused for all modes; four full geometry copies are NOT made.
#
# Presentation modes are SCRIPT-MANAGED, not Fusion visibility configurations.
# A Fusion named camera view alone does not restore visibility or transforms.
# Manual fallback: expand 08_JX1_Phase6_Presentation, hide all '07_Upper_*'
# components for CUTAWAY, both '07_Upper_*' and '07_Lower_*' for INTERNAL.
# FULL: show both half groups. Run FULL first to reset exploded transforms.
# For EXPLODED, rerun and enter EXPLODED; only snapshot occurrences move.
# Render: switch to Render, set Scene Settings manually, then render in Fusion.
# No physical materials or operating-engine properties are assigned.
#
# API reference: https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/
# fusion_BRepBodies_add.htm; fusion_BaseFeature.htm;
# fusion_FilletEdgeSetInputs_addConstantRadiusEdgeSet.htm;
# fusion_ChamferFeatures_createInput2.htm; EqualDistanceChamferFeature_Sample.htm;
# core_Appearances_add.htm; core_Appearances_addByCopy.htm; core_Appearance.htm;
# fusion_Occurrence_transform2.htm; core_Camera.htm.
# API signatures checked against Autodesk documentation. Actual geometry/kernel
# execution must be validated in Fusion; this script logs optional failures.

import json
import math
import traceback
import adsk.core
import adsk.fusion

GROUP = 'JX1_Phase6'
OWNER = 'JX1_Phase6_snapshot_v1'
ROOT_NAME = '08_JX1_Phase6_Presentation'
ACTION = 'ASK'  # ASK, REBUILD, FULL, CUTAWAY, INTERNAL, EXPLODED, RESTORE
MAX_EDGE_OPERATIONS = 32
TOL = 1e-5
SOURCE_NAMES = ['00_MasterLayout', '01_Inlet', '02_Compressor', '03_MainShaft',
                '04_Combustor', '05_Turbine', '06_Exhaust', '07_OuterCasing']
PALETTE = {
    'casing': ((62, 72, 82), .31),
    'rotor': ((190, 201, 211), .24),
    'stator': ((114, 137, 148), .37),
    'shaft': ((168, 174, 181), .20),
    'combustor': ((153, 124, 95), .38),
    'turbine': ((96, 90, 87), .33),
    'exhaust': ((130, 140, 153), .30),
    'support': ((116, 127, 140), .34),
    'hardware': ((204, 199, 182), .23),
    'accent': ((73, 124, 140), .27),
}
LOG = []
APP = None


def note(text):
    LOG.append(str(text))
    try:
        APP.log('JX1 Phase 6: ' + str(text))
    except Exception:
        pass


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def seq(collection):
    return [collection.item(i) for i in range(collection.count)]


def get_tag(obj, key, default=''):
    a = obj.attributes.itemByName(GROUP, key)
    return a.value if a else default


def put_tag(obj, key, value):
    check(obj.attributes.add(GROUP, key, str(value)) is not None,
          'Could not store Phase 6 metadata: ' + key)


def optional(label, operation):
    try:
        return operation()
    except Exception as exc:
        note('SKIP ' + label + ': ' + str(exc))
        return None


def healthy(feature):
    return (feature is not None and feature.isValid and
            feature.healthState == adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState)


def identity(occ):
    check(not occ.isReferencedComponent, 'Linked source component: ' + occ.component.name)
    m = occ.transform2
    check(all(abs(m.getCell(i, j) - (1 if i == j else 0)) < TOL
              for i in range(4) for j in range(4)),
          'Source placement is not identity: ' + occ.component.name +
          '. This generator expects the original +X-axis assembly.')


def descendants(component, path=''):
    for body in seq(component.bRepBodies):
        if body.isSolid and body.isLightBulbOn:
            yield body, path + '/' + body.name
    for occ in seq(component.occurrences):
        identity(occ)
        # Ignore ancestor light bulbs: a hidden casing half must still be copied.
        yield from descendants(occ.component, path + '/' + occ.component.name)


def new_occ(parent, name):
    occ = parent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    check(occ is not None and occ.isValid, 'Could not create ' + name)
    occ.component.name = name
    return occ


def length_parameter(design, name):
    p = design.userParameters.itemByName(name)
    check(p is not None and p.isValid and p.unit != '', 'Missing length parameter: ' + name)
    check(design.unitsManager.isValidExpression(p.expression, 'mm'),
          'Invalid length expression: ' + name)
    value = p.value  # Fusion's evaluated internal length is centimetres.
    check(math.isfinite(value) and value > 0, 'Invalid length value: ' + name)
    return value


def make_appearance(design, role, fallback):
    name = 'JX1_P6_' + role
    existing = design.appearances.itemByName(name)
    if existing:
        # Reuse without modifying an appearance that might already be in use.
        return existing
    appearance = None
    try:
        appearance = design.appearances.add(
            name, adsk.core.AppearanceSurfaceTypes.MetallicAppearanceSurface)
    except Exception as exc:
        note('Metallic appearance factory unavailable for ' + role + ': ' + str(exc))
        if fallback:
            appearance = design.appearances.addByCopy(fallback, name)
    check(appearance is not None, 'No usable appearance factory/template: ' + role)
    rgb, roughness = PALETTE[role]
    color = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
    try:
        appearance.color = color  # Documented July 2026 API.
    except Exception:
        changed = False
        # Property IDs vary with the actual library asset. Only touch a known
        # primary-color slot when that property actually exists and is writable.
        for property_id in ('metal_f0', 'opaque_albedo', 'generic_diffuse', 'metal_color'):
            prop = appearance.appearanceProperties.itemById(property_id)
            cp = adsk.core.ColorProperty.cast(prop) if prop else None
            if cp and not cp.isReadOnly:
                cp.value = color
                changed = True
                break
        if not changed:
            note('SKIP color tint for ' + role + '; edit JX1_P6_' + role + ' in Appearance.')
    optional(role + ' surface roughness', lambda: setattr(appearance, 'roughness', roughness))
    return appearance


def apply_appearance(body, appearance):
    if not appearance:
        return
    body.appearance = appearance
    # Clear inherited per-face visual differences by applying the same override
    # to the snapshot's faces. No source face is changed.
    for face in seq(body.faces):
        optional('face appearance ' + body.name, lambda f=face: setattr(f, 'appearance', appearance))


def refine_body(body, wall, chamfer=False):
    # Only one carefully selected outer edge per eligible body. No blade edges,
    # tangent chains, full-edge selections, or batches across unrelated solids.
    comp = body.parentComponent
    box = body.boundingBox
    sizes = [box.maxPoint.x-box.minPoint.x, box.maxPoint.y-box.minPoint.y,
             box.maxPoint.z-box.minPoint.z]
    size = min(.025, wall*.08, min(sizes)*.06)  # <= 0.25 mm, in cm.
    if size < .003:
        return False
    candidates = []
    for edge in seq(body.edges):
        if edge.faces.count != 2 or edge.length < size*25:
            continue
        geom = edge.geometry
        circular = adsk.core.Circle3D.cast(geom)
        if not circular:
            circular = adsk.core.Arc3D.cast(geom)
        if circular and abs(circular.normal.x) > .999:
            # Favor the largest-radius axial end edge, never a blade-root edge.
            ex = circular.center.x
            if min(abs(ex-box.minPoint.x), abs(ex-box.maxPoint.x)) < .002:
                candidates.append((circular.radius, edge))
        elif 'strut' in body.name.lower() and adsk.core.Line3D.cast(geom):
            candidates.append((edge.length, edge))
    if not candidates:
        return False
    edge = max(candidates, key=lambda pair: pair[0])[1]
    edges = adsk.core.ObjectCollection.create()
    edges.add(edge)
    collection = comp.features.chamferFeatures if chamfer else comp.features.filletFeatures
    before = collection.count
    try:
        if chamfer:
            data = collection.createInput2()
            data.chamferEdgeSets.addEqualDistanceChamferEdgeSet(
                edges, adsk.core.ValueInput.createByReal(size), False)
        else:
            data = collection.createInput()
            data.edgeSetInputs.addConstantRadiusEdgeSet(
                edges, adsk.core.ValueInput.createByReal(size), False)
        feature = collection.add(data)
        check(healthy(feature), 'Kernel rejected the optional edge refinement.')
        feature.name = 'P6_' + ('Chamfer_' if chamfer else 'Fillet_') + body.name
        check(body.isValid and body.isSolid and body.volume > 0,
              'Edge refinement did not leave a valid solid.')
        return True
    except Exception as exc:
        # Some failed add calls still leave a timeline node. Remove only new
        # nodes in this snapshot component; suppression is a secondary fallback.
        for feature in reversed(seq(collection)[before:]):
            try:
                if not feature.deleteMe():
                    feature.isSuppressed = True
            except Exception as cleanup:
                optional('suppress rejected cosmetic', lambda f=feature: setattr(f, 'isSuppressed', True))
                note('Cosmetic cleanup warning: ' + str(cleanup))
        note('SKIP edge refinement ' + body.name + ': ' + str(exc))
        return False


def bevel_band(comp, name, center, inner, width, thickness, side):
    # A tiny cosmetic reinforcement strip with chamfered corners built into
    # its profile. Half bands respect the existing longitudinal casing split.
    sketch = comp.sketches.add(comp.xYConstructionPlane)
    feature = None
    try:
        sketch.name = 'P6_' + name + '_Profile'
        x0, x1 = center-width/2, center+width/2
        outer = inner+thickness
        bevel = min(width, thickness)*.25
        coords = [(x0, inner), (x1, inner), (x1, outer-bevel),
                  (x1-bevel, outer), (x0+bevel, outer), (x0, outer-bevel)]
        points = [adsk.core.Point3D.create(x, r, 0) for x, r in coords]
        lines = sketch.sketchCurves.sketchLines
        first = lines.addByTwoPoints(points[0], points[1])
        last = first
        for p in points[2:]:
            last = lines.addByTwoPoints(last.endSketchPoint, p)
        lines.addByTwoPoints(last.endSketchPoint, first.startSketchPoint)
        check(sketch.profiles.count == 1, 'Band profile is not closed.')
        revs = comp.features.revolveFeatures
        data = revs.createInput(sketch.profiles.item(0), comp.xConstructionAxis,
                                adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        check(data.setAngleExtent(False, adsk.core.ValueInput.createByString(
            str(180*side) + ' deg')), 'Band revolve extent failed.')
        feature = revs.add(data)
        check(healthy(feature) and feature.bodies.count == 1, 'Band revolve failed.')
        feature.name = 'P6_' + name
        body = feature.bodies.item(0)
        body.name = 'P6_' + name
        sketch.isVisible = False
        return body
    except Exception:
        if feature and feature.isValid:
            optional('remove rejected band', feature.deleteMe)
        if sketch.isValid:
            optional('remove rejected band sketch', sketch.deleteMe)
        raise


def classify(source_name, body, path, bounds):
    text = path.lower()
    box = body.boundingBox
    center = (box.minPoint.x+box.maxPoint.x)/2
    segment = next((i for i in range(5) if center < bounds[i+1]), 4)
    side = 0
    if source_name == '07_OuterCasing':
        if 'upperhalf' in text or 'removable' in text:
            side = 1
        elif 'lowerhalf' in text or 'fixed_lower' in text:
            side = -1
        if side:
            role = ('hardware' if any(s in body.name.lower() for s in ('joint', 'bolt', 'flange'))
                    else 'accent' if 'accesspanel' in body.name.lower() else 'casing')
            key = '07_{}_{}'.format('Upper' if side > 0 else 'Lower',
                                     ['Inlet', 'Compressor', 'Combustor', 'Turbine', 'Exhaust'][segment])
            return key, role, segment, side
        return '08_Supports_Module_' + str(segment+1), 'support', segment, 0
    if source_name == '02_Compressor':
        role = 'stator' if 'stator' in text else 'rotor'
        return '02_Compressor_' + role.title(), role, 1, 0
    mapping = {'01_Inlet': ('01_Inlet', 'rotor', 0),
               '03_MainShaft': ('03_MainShaft', 'shaft', 2),
               '04_Combustor': ('04_Combustor', 'combustor', 2),
               '05_Turbine': ('05_Turbine', 'turbine', 3),
               '06_Exhaust': ('06_Exhaust', 'exhaust', 4)}
    key, role, segment = mapping[source_name]
    return key, role, segment, 0


def collect_sources(sources, bounds):
    groups = {}
    case = sources['07_OuterCasing'].component
    matches = []
    for occ in seq(case.occurrences):
        attr = occ.component.attributes.itemByName('JX1_Phase5', 'owner')
        state = occ.component.attributes.itemByName('JX1_Phase5', 'state')
        if attr and attr.value == 'JX1_Phase5_v1' and state and state.value == 'complete':
            matches.append(occ)
    check(len(matches) == 1, 'Expected one completed, tagged Phase 5 assembly inside 07_OuterCasing.')
    identity(matches[0])
    for name in SOURCE_NAMES[1:]:
        comp = matches[0].component if name == '07_OuterCasing' else sources[name].component
        count = 0
        for body, path in descendants(comp, comp.name):
            key, role, segment, side = classify(name, body, path, bounds)
            groups.setdefault(key, []).append((body, path, role, segment, side))
            count += 1
        # The obsolete Phase 2 inlet sleeve may legitimately be hidden: its
        # detailed replacement already exists in the Phase 5 inlet half shells.
        if name != '01_Inlet':
            check(count > 0, 'No display bodies found in ' + name)
    check(any(k.startswith('07_Upper_') for k in groups) and
          any(k.startswith('07_Lower_') for k in groups), 'Casing halves could not be identified.')
    return groups


def build_snapshot(root, design, sources, bounds, wall, baseline):
    stage = new_occ(root, ROOT_NAME + '_Building')
    try:
        put_tag(stage.component, 'owner', OWNER)
        put_tag(stage.component, 'state', 'building')
        put_tag(stage.component, 'baseline', json.dumps(baseline))
        groups = collect_sources(sources, bounds)
        records = []
        fallback = next(iter(groups.values()))[0][0].appearance
        appearances = {role: optional('appearance '+role,
                       lambda r=role: make_appearance(design, r, fallback)) for role in PALETTE}
        copied = 0
        for key, entries in sorted(groups.items()):
            occ = new_occ(stage.component, key)
            comp = occ.component
            put_tag(comp, 'segment', entries[0][3])
            put_tag(comp, 'side', entries[0][4])
            base = comp.features.baseFeatures.add()
            base.name = 'P6_Snapshot_' + key
            check(base.startEdit(), 'Could not enter base-feature edit: ' + key)
            try:
                for source, path, role, segment, side in entries:
                    # Documented BRepBodies.add accepts a persisted BRepBody
                    # and creates an independent copy with NO source association.
                    new_body = comp.bRepBodies.add(source, base)
                    check(new_body is not None and new_body.isValid, 'Snapshot copy failed: ' + path)
            finally:
                check(base.finishEdit(), 'Could not exit base-feature edit: ' + key)
            check(healthy(base), 'Invalid snapshot base feature: ' + key)
            results = seq(base.bodies)  # Result bodies, not edit-mode source bodies.
            check(len(results) == len(entries), 'Snapshot body count mismatch: ' + key)
            for index, (body, entry) in enumerate(zip(results, entries), 1):
                source, path, role, segment, side = entry
                check(body.isSolid and body.volume > 0, 'Invalid snapshot solid: ' + path)
                check(abs(body.volume-source.volume) <= max(1e-6, source.volume*1e-6),
                      'Snapshot volume mismatch: ' + path)
                body.name = 'P6_{:03d}_{}'.format(index, source.name)
                put_tag(body, 'source', path)
                optional('appearance '+body.name, lambda b=body, r=role: apply_appearance(b, appearances[r]))
                records.append((body, role, path))
                copied += 1
        # Round-robin by subsystem avoids spending the whole budget on the
        # compressor or casing before reaching the turbine/exhaust.
        queues = {}
        for body, role, path in records:
            name = body.name.lower()
            if any(s in name for s in ('blade', 'vane', 'perforation', 'hole', 'accesspanel')):
                continue
            if role in ('casing', 'exhaust', 'shaft') or any(
                    s in name for s in ('disk', 'disc', 'joint', 'flange', 'housing', 'strut', 'collar', 'inlet')):
                queues.setdefault(role, []).append(body)
        attempted = success = 0
        while queues and attempted < MAX_EDGE_OPERATIONS:
            for role in list(queues):
                if attempted >= MAX_EDGE_OPERATIONS:
                    break
                body = queues[role].pop(0)
                if not queues[role]:
                    del queues[role]
                attempted += 1
                result = optional('edge selection '+body.name,
                                  lambda b=body, r=role: refine_body(b, wall, r in ('hardware', 'shaft', 'support')))
                success += bool(result)
        # Four narrow strips only: two split casing bands. Use only constant-
        # radius outer cylindrical faces measured from actual snapshot bodies.
        bands = 0
        for body, role, path in records:
            if role != 'casing' or not any(s in body.name for s in ('Compressor_Shell', 'Combustor_Shell')):
                continue
            try:
                cylinders = []
                for face in seq(body.faces):
                    cylinder = adsk.core.Cylinder.cast(face.geometry)
                    if cylinder and abs(cylinder.axis.x) > .999:
                        cylinders.append((cylinder.radius, face))
                if not cylinders:
                    continue
                radius, face = max(cylinders, key=lambda item: item[0])
                bb = face.boundingBox
                width = min(.16, (bb.maxPoint.x-bb.minPoint.x)*.1)
                if width < .04:
                    continue
                center = (bb.minPoint.x+bb.maxPoint.x)/2
                comp = body.parentComponent
                side = int(get_tag(comp, 'side', '0'))
                if side == 0:
                    continue
                band = bevel_band(comp, 'Reinforcement_' + str(bands+1), center,
                                  radius-.005, width, min(.045, wall*.15), side)
                optional('band appearance', lambda b=band: apply_appearance(b, appearances['accent']))
                bands += 1
            except Exception as exc:
                note('SKIP reinforcement band: ' + str(exc))
        # Optional errors never trigger a rollback of otherwise valid copies.
        optional('final recompute', design.computeAll)
        put_tag(stage.component, 'state', 'complete')
        put_tag(stage.component, 'summary', '{} snapshot bodies; {}/{} edge refinements; {} bands'.format(
            copied, success, attempted, bands))
        put_tag(stage.component, 'log', '\n'.join(LOG)[-20000:])
        return stage
    except Exception:
        try:
            check(stage.deleteMe(), 'Staging cleanup failed.')
        except Exception as exc:
            note('Staging assembly retained for cleanup on rerun: ' + str(exc))
        raise


def set_mode(stage, sources, mode, engine_length, diameter):
    # Transactional visibility/placement update on the presentation copies.
    # No transform assignment ever targets an original occurrence.
    saved = []
    previous_mode = get_tag(stage.component, 'mode', '')
    try:
        def visibility(obj, state):
            saved.append(('visibility', obj, obj.isLightBulbOn))
            obj.isLightBulbOn = state
        if mode == 'RESTORE':
            baseline = json.loads(get_tag(stage.component, 'baseline'))
            visibility(stage, False)
            for name, occ in sources.items():
                visibility(occ, bool(baseline[name]))
        else:
            step = min(engine_length*.055, diameter*.15)
            for occ in seq(stage.component.occurrences):
                segment = int(get_tag(occ.component, 'segment', '2'))
                side = int(get_tag(occ.component, 'side', '0'))
                saved.append(('transform', occ, occ.transform2))
                matrix = adsk.core.Matrix3D.create()
                if mode == 'EXPLODED':
                    dx = 0 if occ.component.name == '03_MainShaft' else (segment-2)*step
                    matrix.translation = adsk.core.Vector3D.create(dx, 0, side*diameter*.28)
                occ.transform2 = matrix
                show = not (side and (mode == 'INTERNAL' or (mode == 'CUTAWAY' and side > 0)))
                visibility(occ, show)
            for occ in sources.values():
                visibility(occ, False)
            visibility(stage, True)
        put_tag(stage.component, 'mode', mode)
        return True
    except Exception as exc:
        for kind, obj, value in reversed(saved):
            try:
                if kind == 'transform':
                    obj.transform2 = value
                else:
                    obj.isLightBulbOn = value
            except Exception as cleanup:
                note('Presentation restore warning: ' + str(cleanup))
        optional('restore mode metadata', lambda: put_tag(stage.component, 'mode', previous_mode))
        note('SKIP requested presentation mode ' + mode + ': ' + str(exc))
        return False


def camera_for_presentation(length, exploded=False):
    viewport = APP.activeViewport
    camera = viewport.camera
    camera.cameraType = adsk.core.CameraTypes.OrthographicCameraType
    camera.target = adsk.core.Point3D.create(length*.5, 0, 0)
    camera.eye = adsk.core.Point3D.create(-length*.12, -length*1.3, length*.95)
    camera.upVector = adsk.core.Vector3D.create(0, 0, 1)
    camera.isSmoothTransition = False
    camera.isFitView = True
    viewport.camera = camera
    viewport.refresh()


def report(ui, stage, mode):
    summary = get_tag(stage.component, 'summary', 'Existing presentation snapshot reused.')
    message = ('Phase 6: ' + summary + '\nCurrent mode: ' + mode +
               '\n\nRerun this script and enter:\n'
               'FULL / CUTAWAY / INTERNAL / EXPLODED\n'
               'RESTORE: show the original Phase 1-5 assembly.\n'
               'REBUILD: refresh the snapshot after source edits.\n\n'
               'These are script-managed states, not saved Fusion visibility configurations.\n'
               'Manual: expand 08_JX1_Phase6_Presentation.\n'
               'CUTAWAY: hide 07_Upper_*; show 07_Lower_*.\n'
               'INTERNAL: hide both 07_Upper_* and 07_Lower_*.\n'
               'FULL: show both. Run FULL first to reset exploded placements.\n\n'
               'Render preparation: switch to Render; choose a studio environment, '
               'neutral background and ground shadows in Scene Settings.\n'
               'For camera bookmarks, right-click Named Views > New Named View '
               'after each state; camera bookmarks do not switch assembly visibility.\n\n'
               'No document save was performed. Source geometry is unchanged.')
    skips = [line for line in LOG if 'SKIP' in line or 'warning' in line]
    if skips:
        message += '\n\nOptional operations skipped: {}.\n'.format(len(skips))
        message += '\n'.join(skips[:5])
        message += '\nFull diagnostic entries: Fusion Text Commands/log and Phase 6 component attributes.'
    ui.messageBox(message, 'JX1 Phase 6')


def run(context):
    global APP, LOG
    APP = adsk.core.Application.get()
    LOG = []
    ui = APP.userInterface
    new_stage = None
    old = None
    committed = False
    baseline_now = {}
    sources = {}
    try:
        design = adsk.fusion.Design.cast(APP.activeProduct)
        check(design is not None, 'Activate the Design workspace for JX1_Master_Design.')
        doc = APP.activeDocument
        check(doc.dataFile and doc.dataFile.name == 'JX1_Master_Design',
              'Activate the saved JX1_Master_Design document.')
        check(design.designType == adsk.fusion.DesignTypes.ParametricDesignType,
              'Capture Design History must be enabled.')
        root = design.rootComponent
        for name in SOURCE_NAMES:
            matches = [o for o in seq(root.occurrences) if o.component.name == name]
            check(len(matches) == 1, 'Expected exactly one root component: ' + name)
            identity(matches[0])
            sources[name] = matches[0]
        baseline_now = {name: bool(occ.isLightBulbOn) for name, occ in sources.items()}
        owned = []
        for occ in seq(root.occurrences):
            if get_tag(occ.component, 'owner') == OWNER:
                check(root.allOccurrencesByComponent(occ.component).count == 1,
                      'A Phase 6 component has multiple instances; preserve/resolve these before rebuilding.')
                if get_tag(occ.component, 'state') == 'building':
                    check(occ.deleteMe(), 'Could not remove an abandoned Phase 6 staging assembly.')
                else:
                    check(get_tag(occ.component, 'state') == 'complete', 'Unknown Phase 6 state.')
                    owned.append(occ)
            elif occ.component.name.startswith(ROOT_NAME):
                raise RuntimeError('An untagged Phase 6 assembly exists; it was preserved. '
                                   'Inspect or rename it before running this generator.')
        check(len(owned) <= 1, 'Multiple completed Phase 6 snapshots found.')
        old = owned[0] if owned else None
        mode = ACTION.strip().upper().replace('JX1_', '')
        if mode == 'ASK':
            if old:
                mode, cancelled = ui.inputBox(
                    'Enter FULL, CUTAWAY, INTERNAL, EXPLODED, RESTORE, or REBUILD.\n'
                    'An empty entry selects CUTAWAY. REBUILD refreshes the snapshot.')
                if cancelled:
                    return
                mode = mode.strip().upper().replace('JX1_', '') or 'CUTAWAY'
            else:
                mode = 'REBUILD'
        check(mode in ('FULL', 'CUTAWAY', 'INTERNAL', 'EXPLODED', 'RESTORE', 'REBUILD'),
              'Unknown presentation mode: ' + mode)
        if mode == 'RESTORE' and not old:
            ui.messageBox('No Phase 6 presentation exists. Original assembly was left unchanged.')
            return
        length = length_parameter(design, 'engineLength')
        diameter = length_parameter(design, 'maxDiameter')
        wall = length_parameter(design, 'casingThickness')
        if old and mode != 'REBUILD':
            set_mode(old, sources, mode, length, diameter)
            if mode != 'RESTORE':
                optional('presentation camera', lambda: camera_for_presentation(length, mode == 'EXPLODED'))
            report(ui, old, get_tag(old.component, 'mode', 'unchanged'))
            return
        lengths = [length_parameter(design, n) for n in
                   ('inletLength', 'compressorLength', 'combustorLength', 'turbineLength', 'exhaustLength')]
        check(abs(sum(lengths)-length) < .001, 'Section lengths must sum to engineLength.')
        shaft_bodies = list(descendants(sources['03_MainShaft'].component))
        check(shaft_bodies, 'Main shaft geometry is missing or hidden at body level.')
        shaft = max((b for b, _ in shaft_bodies),
                    key=lambda b: b.boundingBox.maxPoint.x-b.boundingBox.minPoint.x)
        sb = shaft.boundingBox
        sr = length_parameter(design, 'shaftDiameter')/2
        check(sb.maxPoint.x-sb.minPoint.x > length*.6 and
              abs(sb.minPoint.y+sr) < .01 and abs(sb.maxPoint.y-sr) < .01 and
              abs(sb.minPoint.z+sr) < .01 and abs(sb.maxPoint.z-sr) < .01,
              'Expected the original shaft centered on the +X engine axis.')
        bounds = [0]
        for value in lengths:
            bounds.append(bounds[-1]+value)
        baseline = json.loads(get_tag(old.component, 'baseline')) if old else baseline_now
        new_stage = build_snapshot(root, design, sources, bounds, wall, baseline)
        new_stage.component.name = ROOT_NAME
        target_mode = 'CUTAWAY' if mode == 'REBUILD' else mode
        changed = set_mode(new_stage, sources, target_mode, length, diameter)
        if not changed:
            # Leave a successfully built snapshot hidden rather than failing
            # the entire phase over an optional placement/visibility operation.
            new_stage.isLightBulbOn = False
            if old:
                check(new_stage.deleteMe(), 'Could not remove unused new snapshot.')
                new_stage = None
                report(ui, old, get_tag(old.component, 'mode', 'unchanged'))
                return
            put_tag(new_stage.component, 'mode', 'HIDDEN_MANUAL_SETUP')
        if old:
            check(old.deleteMe(), 'Could not replace the previous owned Phase 6 snapshot.')
        committed = True
        optional('presentation camera', lambda: camera_for_presentation(length, target_mode == 'EXPLODED'))
        optional('store diagnostics', lambda: put_tag(new_stage.component, 'log', '\n'.join(LOG)[-20000:]))
        report(ui, new_stage, get_tag(new_stage.component, 'mode', target_mode))
    except Exception:
        details = traceback.format_exc()
        if not committed:
            if new_stage and new_stage.isValid:
                optional('rollback snapshot', new_stage.deleteMe)
            for name, state in baseline_now.items():
                optional('restore source light bulb ' + name,
                         lambda n=name, s=state: setattr(sources[n], 'isLightBulbOn', s))
        note(details)
        ui.messageBox('Phase 6 stopped. Source geometry was not modified.\n\n' + details +
                      '\n\n' + '\n'.join(LOG[-6:]), 'JX1 Phase 6')
