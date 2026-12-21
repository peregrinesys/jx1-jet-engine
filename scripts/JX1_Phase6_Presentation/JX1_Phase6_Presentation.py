# JX1_Phase6.py -- presentation-state repair for an EXISTING Phase 6 snapshot.
#
# Run and enter CUTAWAY (or leave the input empty) to reveal the completed model.
# Modes: FULL, CUTAWAY, INTERNAL, EXPLODED, RESTORE.
# This repair entry point NEVER calls the original geometry-generation helpers.
# REBUILD is intentionally disabled. No bodies, features, bands, appearances,
# parameters or source transforms are created, replaced or deleted on rerun.
# Original construction helpers below are retained unchanged for completeness;
# they are not reachable from run(), set_mode(), or the presentation helpers.
#
# CUTAWAY/INTERNAL normally change visibility only. When returning from an
# exploded position they first restore the recorded assembled matrices, then
# change visibility. Only EXPLODED introduces displacement from assembly.
# Nested occurrences are proxied through the root-level presentation occurrence.
# All batch transforms use ROOT.transformOccurrences with ROOT-context proxies.
# Rollback uses the same proxies, never native nested occurrence setters.
#
# Original Phase 6 used identity placements for every snapshot child. Migration
# records that known assembled placement; it does NOT capture an exploded pose
# as the baseline. Matrices are stored before the first possible displacement.
# Changing parameters does not regenerate the successful presentation snapshot.
# No automatic save, physical material assignment or engine-design calculations.
#
# Verified Autodesk API references:
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_Component_transformOccurrences.htm
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_Occurrence_createForAssemblyContext.htm
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_Occurrence_transform2.htm
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/core_Matrix3D_asArray.htm
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/core_Matrix3D_setWithArray.htm
# The Fusion kernel/application cannot be run by the external syntax/mock tests.

import json
import math
import traceback
import adsk.core
import adsk.fusion

GROUP = 'JX1_Phase6'
OWNER = 'JX1_Phase6_snapshot_v1'
ROOT_NAME = '08_JX1_Phase6_Presentation'
ACTION = 'ASK'  # ASK, FULL, CUTAWAY, INTERNAL, EXPLODED, RESTORE. No rebuild.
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


def matrix_from_array(values):
    check(isinstance(values, list) and len(values) == 16 and
          all(isinstance(x, (int, float)) and math.isfinite(x) for x in values),
          'Invalid stored presentation matrix.')
    matrix = adsk.core.Matrix3D.create()
    check(matrix.setWithArray(values), 'Could not reconstruct presentation matrix.')
    return matrix


def matrix_equal(a, b):
    return all(abs(x-y) < 1e-8 for x, y in zip(a.asArray(), b.asArray()))


def root_proxies(root, stage):
    # stage is obtained directly from root.occurrences in run(). Its direct
    # children are native nested occurrences, and MUST NOT receive transform
    # overrides. Their proxies below are in the ROOT assembly context.
    check(stage.assemblyContext is None, 'Presentation container is not root-level.')
    children = seq(stage.component.occurrences)
    check(children, 'The completed presentation has no assembly children.')
    result = []
    names = set()
    for child in children:
        native = child.nativeObject or child
        key = native.component.name
        check(key not in names, 'Duplicate presentation child name: ' + key)
        names.add(key)
        check(root.allOccurrencesByComponent(native.component).count == 1,
              'Presentation child has multiple instances: ' + key)
        proxy = native.createForAssemblyContext(stage)
        check(proxy is not None and proxy.isValid and proxy.assemblyContext is not None,
              'Could not create root-context proxy: ' + key)
        result.append((key, native, proxy))
    return result


def assembled_matrices(stage, entries):
    raw = get_tag(stage.component, 'assembled_root_matrices_v2')
    if raw:
        stored = json.loads(raw)
        check(matrix_equal(stage.transform2, matrix_from_array(stored['container'])),
              'The presentation container was moved after baseline capture. '
              'Restore its original placement before changing presentation modes.')
        check(set(stored['children']) == {key for key, _, _ in entries},
              'Presentation child names changed; baseline was preserved for inspection.')
    else:
        check(get_tag(stage.component, 'owner') == OWNER,
              'Cannot determine assembled positions for an unknown snapshot generator.')
        # This specific generator added all children at identity, while their
        # bodies already contain the assembled +X geometry coordinates. Thus
        # each original root-context child matrix equals its container matrix.
        # This also repairs an old, partly applied exploded-state attempt.
        container = list(stage.transform2.asArray())
        stored = {'container': container,
                  'children': {key: list(container) for key, _, _ in entries}}
        put_tag(stage.component, 'assembled_root_matrices_v2', json.dumps(stored))
        note('Recorded original assembled matrices from the known snapshot layout.')
    return {key: matrix_from_array(stored['children'][key]) for key, _, _ in entries}


def apply_root_targets(root, proxies, targets):
    # Absolute target matrices, never increments. Repeated requests do nothing
    # if the occurrences are already at their desired positions.
    changed = [(p, target) for p, target in zip(proxies, targets)
               if not matrix_equal(p.transform2, target)]
    if not changed:
        return
    moved = [p for p, _ in changed]
    desired = [target for _, target in changed]
    before = [matrix_from_array(list(p.transform2.asArray())) for p in moved]
    try:
        check(root.transformOccurrences(moved, desired, False),
              'Fusion rejected the root-context presentation transform.')
        check(all(matrix_equal(p.transform2, target) for p, target in changed),
              'Fusion did not reach every requested presentation placement.')
    except Exception:
        # A failed batch may have moved a subset. Roll it back before reporting
        # failure. Every fallback setter is on a ROOT-context proxy as well.
        try:
            check(root.transformOccurrences(moved, before, False), 'Batch rollback rejected.')
            check(all(matrix_equal(p.transform2, m) for p, m in zip(moved, before)),
                  'Batch rollback did not restore every placement.')
        except Exception as rollback_error:
            note('Batch restore warning: ' + str(rollback_error))
            for proxy, original in zip(moved, before):
                try:
                    if not matrix_equal(proxy.transform2, original):
                        proxy.transform2 = original
                    check(matrix_equal(proxy.transform2, original), 'Proxy rollback mismatch.')
                except Exception as exc:
                    note('MANUAL RECOVERY REQUIRED for ' + proxy.component.name + ': ' + str(exc))
        raise


def set_mode(stage, sources, mode, engine_length, diameter):
    root = adsk.fusion.Design.cast(APP.activeProduct).rootComponent
    saved_visibility = []
    proxies = []
    before = []
    transform_completed = False
    previous_mode = get_tag(stage.component, 'mode', '')
    try:
        def visibility(obj, state):
            if obj.isLightBulbOn != state:
                saved_visibility.append((obj, obj.isLightBulbOn))
                obj.isLightBulbOn = state
        if mode == 'RESTORE':
            baseline = json.loads(get_tag(stage.component, 'baseline'))
            check(all(name in baseline for name in sources),
                  'Original source-visibility baseline is incomplete.')
            visibility(stage, False)
            for name, occurrence in sources.items():
                visibility(occurrence, bool(baseline[name]))
        else:
            entries = root_proxies(root, stage)
            assembled = assembled_matrices(stage, entries)
            proxies = [proxy for _, _, proxy in entries]
            before = [matrix_from_array(list(p.transform2.asArray())) for p in proxies]
            targets = []
            step = min(engine_length*.055, diameter*.15)
            for key, native, proxy in entries:
                target = matrix_from_array(list(assembled[key].asArray()))
                if mode == 'EXPLODED':
                    segment = int(get_tag(native.component, 'segment', '2'))
                    side = int(get_tag(native.component, 'side', '0'))
                    check(0 <= segment <= 4 and side in (-1, 0, 1),
                          'Invalid presentation layout metadata: ' + key)
                    dx = 0 if key == '03_MainShaft' else (segment-2)*step
                    offset = target.translation
                    target.translation = adsk.core.Vector3D.create(
                        offset.x+dx, offset.y, offset.z+side*diameter*.28)
                targets.append(target)
            # NO transform call for an already assembled FULL/CUTAWAY/INTERNAL.
            # Returning from EXPLODED only restores the saved assembled targets;
            # it does not create a new cutaway/internal displacement.
            apply_root_targets(root, proxies, targets)
            transform_completed = True
            for key, native, proxy in entries:
                upper = key.startswith('07_Upper_')
                lower = key.startswith('07_Lower_')
                show = not ((mode == 'CUTAWAY' and upper) or
                            (mode == 'INTERNAL' and (upper or lower)))
                visibility(native, show)
            for occurrence in sources.values():
                visibility(occurrence, False)
            visibility(stage, True)
        put_tag(stage.component, 'mode', mode)
        return True
    except Exception as exc:
        for obj, state in reversed(saved_visibility):
            optional('restore presentation visibility', lambda o=obj, s=state: setattr(o, 'isLightBulbOn', s))
        if transform_completed:
            optional('restore previous presentation placement',
                     lambda: apply_root_targets(root, proxies, before))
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


def report(ui, stage, requested, success, engine_length, diameter):
    summary = get_tag(stage.component, 'summary', 'Existing Phase 6 snapshot reused.')
    current = get_tag(stage.component, 'mode', 'unchanged')
    message = ('Phase 6 geometry REUSED: ' + summary +
               '\nCurrent mode: ' + current +
               '\nRequested mode: ' + requested + (' -- applied' if success else ' -- skipped') +
               '\n\nNo geometry, refinements, bands or appearances were rebuilt or deleted.\n'
               'Rerun: FULL / CUTAWAY / INTERNAL / EXPLODED / RESTORE.\n'
               'Blank input = CUTAWAY. REBUILD is disabled in this repair version.\n\n'
               'Manual visibility fallback (from assembled positions):\n'
               '1. Hide root components 00_MasterLayout through 07_OuterCasing.\n'
               '2. Show 08_JX1_Phase6_Presentation and all its children.\n'
               '3. CUTAWAY: hide only 07_Upper_*; leave 07_Lower_* and internals visible.\n'
               '4. INTERNAL: hide both 07_Upper_* and 07_Lower_*.\n'
               '5. FULL: show both halves.\n\n'
               'If automatic EXPLODED is unavailable: first run FULL successfully, '
               'then switch to Animation, create a storyboard, and use Transform Components '
               'on Phase 6 children ONLY. Keep the main shaft stationary. '
               'Use the storyboard start to recover the assembled presentation.\n')
    step_mm = min(engine_length*.055, diameter*.15)*10
    lift_mm = diameter*.28*10
    message += ('Suggested manual X displacements (mm): inlet {0:.2f}, compressor {1:.2f}, '
                'combustor 0, turbine {2:.2f}, exhaust {3:.2f}. '
                'Move each casing section by its matching module X offset; '
                'upper halves +{4:.2f} mm Z, lower halves -{4:.2f} mm Z.\n'
                'If FULL cannot restore an existing manual/exploded pose, do not add further '
                'offsets; use Undo for the manual moves or restore the storyboard start.\n\n'
                'No automatic save. Named camera views do not store these visibility states.').format(
                    -2*step_mm, -step_mm, step_mm, 2*step_mm, lift_mm)
    if LOG:
        message += '\n\nDiagnostics:\n' + '\n'.join(LOG[-7:])
    ui.messageBox(message, 'JX1 Phase 6 -- presentation repair')


def run(context):
    # REPAIR-ONLY ENTRY POINT. No generation helpers, cleanup deletions,
    # appearance copying, parameter creation or feature operations are called.
    global APP, LOG
    APP = adsk.core.Application.get()
    LOG = []
    ui = APP.userInterface
    try:
        design = adsk.fusion.Design.cast(APP.activeProduct)
        check(design is not None, 'Activate Design for JX1_Master_Design.')
        doc = APP.activeDocument
        check(doc.dataFile and doc.dataFile.name == 'JX1_Master_Design',
              'Activate the saved JX1_Master_Design document.')
        root = design.rootComponent
        sources = {}
        for name in SOURCE_NAMES:
            matches = [o for o in seq(root.occurrences) if o.component.name == name]
            check(len(matches) == 1, 'Expected one original root component: ' + name)
            sources[name] = matches[0]
        completed = [o for o in seq(root.occurrences)
                     if get_tag(o.component, 'owner') == OWNER and
                     get_tag(o.component, 'state') == 'complete']
        check(len(completed) == 1,
              'Expected exactly one completed Phase 6 snapshot. '
              'Nothing was created, cleaned up, deleted or rebuilt.')
        stage = completed[0]
        check(root.allOccurrencesByComponent(stage.component).count == 1,
              'Phase 6 has multiple instances; no instances were modified.')
        mode = ACTION.strip().upper().replace('JX1_', '')
        if mode == 'ASK':
            mode, cancelled = ui.inputBox(
                'Existing Phase 6 geometry will be reused.\n'
                'Enter FULL, CUTAWAY, INTERNAL, EXPLODED or RESTORE.\n'
                'Leave empty for CUTAWAY. Geometry rebuilding is disabled.')
            if cancelled:
                return
            mode = mode.strip().upper().replace('JX1_', '') or 'CUTAWAY'
        if mode == 'REBUILD':
            ui.messageBox('REBUILD is disabled. The completed Phase 6 geometry was preserved.\n'
                          'Run again and choose CUTAWAY or FULL.', 'JX1 Phase 6')
            return
        check(mode in ('FULL', 'CUTAWAY', 'INTERNAL', 'EXPLODED', 'RESTORE'),
              'Unknown presentation mode: ' + mode)
        length = length_parameter(design, 'engineLength')
        diameter = length_parameter(design, 'maxDiameter')
        success = set_mode(stage, sources, mode, length, diameter)
        if success and mode != 'RESTORE':
            optional('presentation camera', lambda: camera_for_presentation(length, mode == 'EXPLODED'))
        optional('store presentation diagnostics',
                 lambda: put_tag(stage.component, 'presentation_repair_log', '\n'.join(LOG)[-20000:]))
        report(ui, stage, mode, success, length, diameter)
    except Exception:
        details = traceback.format_exc()
        note(details)
        ui.messageBox('Presentation repair skipped. No geometry was generated, deleted or rebuilt.\n\n'
                      + details, 'JX1 Phase 6 -- presentation repair')
