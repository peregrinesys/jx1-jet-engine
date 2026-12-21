# JX1_Phase5.py
# Autodesk Fusion script: non-functional educational mechanical detailing.
# Run from Utilities > Scripts and Add-Ins in the existing saved design.
#
# Coordinate convention: engine axis +X, inlet at X=0, millimetre parameters.
# Fusion geometry uses centimetres internally. Preflight checks this convention.
# Profiles use evaluated coordinates WITHOUT driving sketch dimensions.
# Change parameters, then RERUN to regenerate coordinate-based profiles and
# clearances. This is a parameter-driven generator, not a fully constrained
# automatically updating assembly. New features remain editable in the timeline.
#
# Visibility: hide 02_Removable_UpperHalf to expose the internals. Original
# casing bodies are hidden, never deleted. Original inlet sleeves are hidden
# only when their bounding box matches the original full-length inlet sleeve.
# No document save, operating calculations, threads, or engineered bearings.
#
# API references (Autodesk current Python reference):
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_RevolveFeatureInput_setAngleExtent.htm
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_ConstructionPlaneInput_setByOffset.htm
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_ExtrudeFeatureInput_setOneSideExtent.htm
# https://help.autodesk.com/cloudhelp/ENU/Fusion-360-API/files/fusion_CircularPatternFeatureInput.htm
# This file cannot test the user's Fusion document outside Fusion itself.

import math
import traceback
import adsk.core
import adsk.fusion


GROUP = 'JX1_Phase5'
OWNER = 'JX1_Phase5_v1'
NAME = 'JX1_Phase5'
EPS = 1.0e-6
STAGE = 'Preflight'
FEATURES = []


def require(condition, message):
    if not condition:
        raise RuntimeError('{}: {}'.format(STAGE, message))


def vi(expression):
    return adsk.core.ValueInput.createByString(expression)


def cm(value):
    return vi('{:.12g} cm'.format(value))


def point(x, y, z=0):
    return adsk.core.Point3D.create(x, y, z)


def items(collection):
    return [collection.item(i) for i in range(collection.count)]


def attribute(component, key):
    a = component.attributes.itemByName(GROUP, key)
    return a.value if a else ''


def tag(component, key, value):
    require(component.attributes.add(GROUP, key, value) is not None,
            'Could not write ownership metadata.')


def identity(occurrence):
    require(not occurrence.isReferencedComponent,
            'Linked components must be made local before running this script.')
    matrix = occurrence.transform2
    require(all(abs(matrix.getCell(r, c) - (1.0 if r == c else 0.0)) < EPS
                for r in range(4) for c in range(4)),
            'Expected identity placement: ' + occurrence.component.name)


def bodies(component):
    result = items(component.bRepBodies)
    for occurrence in items(component.occurrences):
        identity(occurrence)
        result.extend(bodies(occurrence.component))
    return result


def subcomponent(parent, name):
    occurrence = parent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    require(occurrence and occurrence.isValid, 'Component creation failed: ' + name)
    occurrence.component.name = name
    return occurrence


def healthy(obj, name):
    require(obj is not None and obj.isValid, 'Invalid object: ' + name)
    require(obj.healthState == adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState,
            name + ': ' + obj.errorOrWarningMessage)


def finish(feature, name):
    healthy(feature, name)
    feature.name = 'P5_' + name
    FEATURES.append(feature)
    require(feature.bodies.count == 1, name + ' did not produce one body.')
    body = feature.bodies.item(0)
    require(body.isSolid and body.volume > EPS, name + ' is not a valid solid.')
    body.name = 'P5_' + name
    return body


def polygon(sketch, coordinates):
    # Reuse endpoint objects to close the wire. No dimensions, projections,
    # fixed constraints, or duplicated coincidence constraints are added.
    pts = [sketch.modelToSketchSpace(point(*p)) for p in coordinates]
    require(all(abs(p.z) < EPS for p in pts), 'Profile points are not coplanar.')
    lines = sketch.sketchCurves.sketchLines
    first = lines.addByTwoPoints(pts[0], pts[1])
    previous = first
    for p in pts[2:]:
        previous = lines.addByTwoPoints(previous.endSketchPoint, p)
    lines.addByTwoPoints(previous.endSketchPoint, first.startSketchPoint)
    require(sketch.profiles.count == 1, 'Expected one closed sketch profile.')
    return sketch.profiles.item(0)


def revolve(component, name, xr, angle=360, panel_side=0):
    # xr contains axial coordinate/radius pairs. Panels lie initially on XZ;
    # symmetric 12-degree revolutions put a 24-degree panel on each outer half.
    plane = component.xZConstructionPlane if panel_side else component.xYConstructionPlane
    sketch = component.sketches.add(plane)
    require(sketch and sketch.isValid, 'Sketch creation failed.')
    sketch.name = 'P5_' + name + '_Profile'
    coords = ([(x, 0, panel_side * r) for x, r in xr] if panel_side
              else [(x, r, 0) for x, r in xr])
    profile = polygon(sketch, coords)
    features = component.features.revolveFeatures
    data = features.createInput(profile, component.xConstructionAxis,
                               adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    require(data is not None, 'Revolve input creation failed.')
    require(data.setAngleExtent(bool(panel_side), vi('{} deg'.format(angle))),
            'Revolve extent failed.')
    body = finish(features.add(data), name)
    sketch.isVisible = False
    return body


def ring(component, name, x0, x1, inner, outer, angle=360):
    require(x1 - x0 > EPS and outer > inner > 0, 'Invalid ring: ' + name)
    return revolve(component, name,
                   [(x0, inner), (x1, inner), (x1, outer), (x0, outer)], angle)


def axial_sketch(component, name, x):
    planes = component.constructionPlanes
    data = planes.createInput()
    require(data.setByOffset(component.yZConstructionPlane, cm(x)),
            'Offset plane input failed.')
    plane = planes.add(data)
    healthy(plane, name + '_Plane')
    plane.name = 'P5_' + name + '_Plane'
    plane.isLightBulbOn = False
    sketch = component.sketches.add(plane)
    require(sketch and sketch.isValid, 'Axial sketch creation failed.')
    sketch.name = 'P5_' + name + '_Profile'
    origin = sketch.sketchToModelSpace(point(0, 0, 0))
    require(abs(origin.x - x) < EPS, 'Unexpected YZ plane offset direction.')
    return sketch


def extrude(component, name, sketch, depth):
    require(depth > EPS and sketch.profiles.count == 1, 'Invalid extrusion profile.')
    a = sketch.sketchToModelSpace(point(0, 0, 0))
    b = sketch.sketchToModelSpace(point(0, 0, 1))
    require(abs(abs(b.x - a.x) - 1) < EPS, 'Unexpected axial sketch normal.')
    direction = (adsk.fusion.ExtentDirections.PositiveExtentDirection if b.x > a.x
                 else adsk.fusion.ExtentDirections.NegativeExtentDirection)
    features = component.features.extrudeFeatures
    data = features.createInput(sketch.profiles.item(0),
                               adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    extent = adsk.fusion.DistanceExtentDefinition.create(cm(depth))
    require(extent and data.setOneSideExtent(extent, direction),
            'Extrusion extent failed.')
    body = finish(features.add(data), name)
    sketch.isVisible = False
    return body


def pattern(component, name, seed, count, angle=360):
    require(count >= 2, 'Pattern needs at least two instances.')
    before = component.bRepBodies.count
    collection = adsk.core.ObjectCollection.create()
    collection.add(seed)
    features = component.features.circularPatternFeatures
    data = features.createInput(collection, component.xConstructionAxis)
    data.quantity = adsk.core.ValueInput.createByReal(count)
    data.totalAngle = vi('{:.12g} deg'.format(angle))
    data.isSymmetric = False
    result = features.add(data)
    healthy(result, name)
    result.name = 'P5_' + name
    FEATURES.append(result)
    require(component.bRepBodies.count == before + count - 1,
            name + ': unexpected pattern body count.')
    return result


def run(context):
    global STAGE, FEATURES
    app = adsk.core.Application.get()
    ui = app.userInterface
    stage_occ = None
    created_parameters = []
    visibility = []
    committed = False
    FEATURES = []
    STAGE = 'Preflight'
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        require(design is not None, 'Activate the JX1_Master_Design design.')
        require(design.designType == adsk.fusion.DesignTypes.ParametricDesignType,
                'The existing design must have Capture Design History enabled.')
        doc = app.activeDocument
        require(doc.dataFile and doc.dataFile.name == 'JX1_Master_Design',
                'Activate the saved JX1_Master_Design document.')
        root = design.rootComponent
        names = ['00_MasterLayout', '01_Inlet', '02_Compressor', '03_MainShaft',
                 '04_Combustor', '05_Turbine', '06_Exhaust', '07_OuterCasing']
        existing = {}
        for name in names:
            matches = [o for o in items(root.occurrences) if o.component.name == name]
            require(len(matches) == 1, 'Expected exactly one root component: ' + name)
            identity(matches[0])
            require(root.allOccurrencesByComponent(matches[0].component).count == 1,
                    'A reused component has multiple instances: ' + name)
            existing[name] = matches[0]
        case = existing['07_OuterCasing'].component
        params = design.userParameters

        def value(name, unit='mm'):
            # Read Fusion's already evaluated value. Length values are in cm;
            # a unitless parameter's value remains an ordinary scalar.
            p = params.itemByName(name)
            require(p is not None and p.isValid, 'Missing user parameter: ' + name)
            if unit == '':
                require(p.unit == '', 'Expected a unitless count parameter: ' + name)
            else:
                require(p.unit != '', 'Expected a length parameter: ' + name)
                expression = p.expression
                require(design.unitsManager.isValidExpression(expression, unit),
                        'Invalid expression/units for {}: {}'.format(name, expression))
            result = p.value
            require(math.isfinite(result) and result > 0, 'Invalid value: ' + name)
            return result

        lengths = [value(n) for n in ('inletLength', 'compressorLength',
                   'combustorLength', 'turbineLength', 'exhaustLength')]
        length = value('engineLength')
        radius = value('maxDiameter') / 2
        shaft_r = value('shaftDiameter') / 2
        wall = value('casingThickness')
        require(abs(sum(lengths) - length) < 0.001,
                'Section lengths must add up to engineLength within 0.01 mm.')
        require(0 < wall < radius / 10 and shaft_r < radius / 4,
                'Unsupported visual proportions.')
        boundaries = [0]
        for n in lengths:
            boundaries.append(boundaries[-1] + n)

        def add(name, expression, unit, comment):
            # Argument order is explicit at EVERY call site below. Validate
            # the proposed expression, never the name of a new parameter.
            # Existing parameters keep their expression, value and comment.
            p = params.itemByName(name)
            if p is None:
                require(design.allParameters.itemByName(name) is None,
                        'A model parameter already uses ' + name)
                require(design.unitsManager.isValidExpression(expression, unit),
                        'Invalid default expression for {}: {!r}, units={!r}'.format(
                            name, expression, unit))
                value_input = adsk.core.ValueInput.createByString(expression)
                p = params.add(name, value_input, unit, comment)
                require(p and p.isValid, 'Parameter creation failed: ' + name)
                created_parameters.append(p)
            return value(name, unit)

        note = 'Phase 5 visual CAD only; rerun script after editing.'
        fw = add('p5_flangeWidth', '6 mm', 'mm', note)
        ft = add('p5_flangeThickness', '4 mm', 'mm', note)
        ns_raw = add('p5_supportStrutCount', '4', '', note)
        sw = add('p5_supportStrutWidth', '3 mm', 'mm', note)
        frame_depth = add('p5_supportFrameDepth', '4 mm', 'mm', note)
        housing_length = add('p5_bearingHousingLength', '8 mm', 'mm', note)
        housing_r = add('p5_bearingHousingDiameter', 'shaftDiameter + 22 mm', 'mm', note) / 2
        panel_depth = add('p5_casingPanelDepth', '0.6 mm', 'mm', note)
        nb_raw = add('p5_cosmeticBoltCount', '8', '', note)
        seam = add('p5_casingSeamWidth', '0.6 mm', 'mm', note)
        bulge = add('p5_casingBulge', '4 mm', 'mm', note)
        gap = add('p5_visualClearance', '0.5 mm', 'mm', note)
        # Validate counts without rounding a fractional input into acceptance.
        # Convert to int only when the repetition layout consumes the count.
        require(ns_raw in (3.0, 4.0), 'Use 3 or 4 support struts.')
        require(nb_raw in (6.0, 8.0, 10.0, 12.0),
                'Use 6, 8, 10, or 12 cosmetic bolts per full flange.')
        require(seam < fw / 3 and fw < min(lengths) / 4,
                'Flange/seam dimensions are too large.')
        require(0 < ft < radius / 8 and 0 < bulge < radius / 8,
                'Flange projection or casing bulge is too large.')
        require(panel_depth < wall / 2 and frame_depth <= housing_length,
                'Panel depth or support frame depth is too large.')
        require(shaft_r + 4*gap < housing_r < radius/3,
                'Bearing-like housing needs clearance around the shaft.')
        require(sw < housing_r/2 and housing_length < min(lengths)/3,
                'Support width or housing length is too large.')

        shaft_bodies = bodies(existing['03_MainShaft'].component)
        require(shaft_bodies, 'Main shaft geometry is missing.')
        shaft = max(shaft_bodies, key=lambda b: b.boundingBox.maxPoint.x-b.boundingBox.minPoint.x)
        sb = shaft.boundingBox
        require(sb.maxPoint.x - sb.minPoint.x > length*0.6 and
                abs(sb.minPoint.y + shaft_r) < 0.01 and
                abs(sb.maxPoint.y - shaft_r) < 0.01 and
                abs(sb.minPoint.z + shaft_r) < 0.01 and
                abs(sb.maxPoint.z - shaft_r) < 0.01,
                'Expected a shaft centered on +X with the existing shaftDiameter.')
        compressor = bodies(existing['02_Compressor'].component)
        turbine = bodies(existing['05_Turbine'].component)
        exhaust = bodies(existing['06_Exhaust'].component)
        require(compressor and turbine and exhaust, 'Required Phase 3/4 bodies are missing.')
        front = lengths[0] * 0.78
        turbine_end = max(b.boundingBox.maxPoint.x for b in turbine)
        exhaust_start = min(b.boundingBox.minPoint.x for b in exhaust)
        rear = (turbine_end + exhaust_start) / 2
        require(exhaust_start - turbine_end > housing_length + 2*gap,
                'No clear rear-frame interval between turbine and exhaust. '
                'Reduce p5_bearingHousingLength and p5_supportFrameDepth.')
        require(front + housing_length/2 + gap < min(b.boundingBox.minPoint.x for b in compressor),
                'Front housing would reach the compressor.')
        require(front-housing_length/2 > sb.minPoint.x and
                rear+housing_length/2 < sb.maxPoint.x,
                'The bearing-like housings must lie along the existing shaft.')
        require(boundaries[3] < rear < boundaries[4] + gap,
                'Rear-frame position is outside the expected turbine exit region.')

        # Delete only this script's abandoned staging roots. Keep a completed
        # previous generation until every new solid and feature validates.
        old = []
        for o in items(case.occurrences):
            if attribute(o.component, 'owner') == OWNER:
                require(root.allOccurrencesByComponent(o.component).count == 1,
                        'Phase 5 has copied instances; resolve these before rebuilding.')
                if attribute(o.component, 'state') == 'building':
                    require(o.deleteMe(), 'Could not remove an abandoned Phase 5 attempt.')
                elif attribute(o.component, 'state') == 'complete':
                    old.append(o)
                else:
                    raise RuntimeError('Unrecognized Phase 5 state; preserved for inspection.')
            else:
                require(not o.component.name.startswith(NAME),
                        'An untagged Phase 5 component exists. Ownership cannot be proven; '
                        'it has been preserved. Rename or inspect it before rerunning.')
        require(len(old) <= 1, 'Multiple completed Phase 5 generations were found.')
        legacy_casing = items(case.bRepBodies)
        for o in items(case.occurrences):
            if attribute(o.component, 'owner') != OWNER:
                identity(o)
                legacy_casing.extend(bodies(o.component))

        STAGE = 'Creating isolated Phase 5 staging assembly'
        stage_occ = subcomponent(case, NAME + '_Building')
        tag(stage_occ.component, 'owner', OWNER)
        tag(stage_occ.component, 'state', 'building')
        lower = subcomponent(stage_occ.component, '01_Fixed_LowerHalf').component
        upper = subcomponent(stage_occ.component, '02_Removable_UpperHalf').component
        support = subcomponent(stage_occ.component, '03_Visual_Supports_and_Housings').component
        trim = subcomponent(stage_occ.component, '04_Internal_Transition_Rings').component

        # Radii remain outside the original nominal inner casing radius.
        # Adjacent section endpoints share radii; small seams sit under flanges.
        r0, r1, r2, r3, r4 = radius, radius+bulge*.25, radius+bulge*.6, radius+bulge*.6, radius
        exit_parameter = params.itemByName('exhaustExitDiameter')
        exit_r = value('exhaustExitDiameter')/2 if exit_parameter else radius*.58
        nozzle_parameter = params.itemByName('nozzleLength')
        nozzle_length = value('nozzleLength') if nozzle_parameter else lengths[4]*.7
        require(0 < nozzle_length < lengths[4] and shaft_r+wall < exit_r < radius,
                'Unsupported exhaust/nozzle proportions.')
        exit_outer = exit_r + wall + 2*gap
        nozzle_start = length-nozzle_length
        # Exhaust casing starts tapering slightly later, providing visual clearance.
        paths = [
            [(0, r0), (boundaries[1], r1)],
            [(boundaries[1], r1), (boundaries[1]+lengths[1]*.2, radius+bulge*.55),
             (boundaries[2]-lengths[1]*.2, radius+bulge*.55), (boundaries[2], r2)],
            [(boundaries[2], r2), (boundaries[2]+lengths[2]*.2, radius+bulge),
             (boundaries[3]-lengths[2]*.2, radius+bulge), (boundaries[3], r3)],
            [(boundaries[3], r3), (boundaries[3]+lengths[3]*.2, radius+bulge*.3),
             (boundaries[4]-lengths[3]*.2, radius+bulge*.3), (boundaries[4], r4)],
            [(boundaries[4], r4), (nozzle_start, r4), (length, exit_outer)]
        ]
        labels = ['Inlet', 'Compressor', 'Combustor', 'Turbine', 'Exhaust']

        def radius_at(path, x):
            for (xa, ra), (xb, rb) in zip(path, path[1:]):
                if xa-EPS <= x <= xb+EPS:
                    return ra + (rb-ra)*(x-xa)/(xb-xa)
            raise RuntimeError('Axial point outside casing path.')

        def casing_radius(x):
            for path in paths:
                if path[0][0]-EPS <= x <= path[-1][0]+EPS:
                    return radius_at(path, x)
            raise RuntimeError('Support lies outside casing.')

        for component, side in ((lower, -1), (upper, 1)):
            for index, (label, path) in enumerate(zip(labels, paths)):
                STAGE = label + ' casing half'
                start = path[0][0] + (seam/2 if index else 0)
                end = path[-1][0] - (seam/2 if index < 4 else 0)
                edge = [(start, radius_at(path, start))]
                edge += [(x, r) for x, r in path[1:-1] if start < x < end]
                edge += [(end, radius_at(path, end))]
                profile = edge + [(x, r-wall) for x, r in reversed(edge)]
                revolve(component, label+'_Shell', profile, 180*side)

            for i, flange_r in enumerate((r1, r2, r3, r4), 1):
                STAGE = 'Joint flange ' + str(i)
                x = boundaries[i]
                ring(component, 'Joint_{}'.format(i), x-fw/2, x+fw/2,
                     flange_r-wall*.4, flange_r+ft, 180*side)
                if i in (1, 3):
                    # One half pattern never crosses the longitudinal split.
                    # A pitch/2 offset leaves half a pitch at each split edge.
                    nb = int(nb_raw)
                    bolt_r = ft*.28
                    bolt_orbit = flange_r+ft*.55
                    pitch = 2*math.pi/nb
                    require(2*math.asin(bolt_r/bolt_orbit) < pitch*.5,
                            'Bolt heads would overlap the split or adjacent heads.')
                    theta = side*pitch/2
                    bolt_x = x + fw/2 - gap*.15
                    sketch = axial_sketch(component, 'Bolt_{}'.format(i), bolt_x)
                    center = sketch.modelToSketchSpace(point(
                        bolt_x, bolt_orbit*math.cos(theta), bolt_orbit*math.sin(theta)))
                    sketch.sketchCurves.sketchCircles.addByCenterRadius(center, bolt_r)
                    body = extrude(component, 'Bolt_{}_Seed'.format(i), sketch, ft*.45)
                    pattern(component, 'Bolt_{}_HalfPattern'.format(i), body, nb//2,
                            side*(180-360/nb))

            for i in (1, 2, 3):
                STAGE = 'Shallow access panel ' + labels[i]
                path = paths[i]
                center_x = (boundaries[i]+boundaries[i+1])/2
                half_width = lengths[i]*.12
                panel_r = radius_at(path, center_x)
                revolve(component, labels[i]+'_AccessPanel',
                        [(center_x-half_width, panel_r-panel_depth*.15),
                         (center_x+half_width, panel_r-panel_depth*.15),
                         (center_x+half_width, panel_r+panel_depth),
                         (center_x-half_width, panel_r+panel_depth)],
                        angle=12, panel_side=side)

        for label, center in (('Front', front), ('Rear', rear)):
            STAGE = label + ' support and bearing-like housing'
            comp = subcomponent(support, label+'_Visual_Frame').component
            x0, x1 = center-housing_length/2, center+housing_length/2
            collar_inner = shaft_r+gap*.2
            collar_outer = shaft_r+(housing_r-shaft_r)*.30
            housing_inner = shaft_r+(housing_r-shaft_r)*.55
            ring(comp, label+'_InnerCollar', x0, x1, collar_inner, collar_outer)
            ring(comp, label+'_OuterHousing', x0, x1, housing_inner, housing_r)
            retaining_depth = min(housing_length*.15, gap*2)
            # These caps visually bridge the two race-like rings; no balls,
            # races, lubrication channels or bearing engineering is modeled.
            for k, start in enumerate((x0, x1-retaining_depth)):
                ring(comp, label+'_Retainer_'+str(k+1), start, start+retaining_depth,
                     collar_inner, housing_r+gap*.4)
            start = center-frame_depth/2
            end = center+frame_depth/2
            frame_outer = min(casing_radius(start), casing_radius(end))-wall+gap*.2
            frame_inner = frame_outer-wall*.6
            ring(comp, label+'_FrameRim', start, end, frame_inner, frame_outer)
            sketch = axial_sketch(comp, label+'_Strut', start)
            polygon(sketch, [(start, housing_r-gap*.25, -sw/2),
                             (start, frame_inner+gap*.25, -sw/2),
                             (start, frame_inner+gap*.25, sw/2),
                             (start, housing_r-gap*.25, sw/2)])
            seed = extrude(comp, label+'_Strut_Seed', sketch, frame_depth)
            pattern(comp, label+'_Strut_Pattern', seed, int(ns_raw))

        STAGE = 'Internal transition rings and shaft spacers'
        # Place transition bands in measured free axial intervals, not through
        # existing rotor/stator rows. Existing bodies are never cut or joined.
        combustor_bodies = bodies(existing['04_Combustor'].component)
        require(combustor_bodies, 'Combustor geometry is missing.')
        comp_end = max(b.boundingBox.maxPoint.x for b in compressor)
        comb_start = min(b.boundingBox.minPoint.x for b in combustor_bodies)
        require(comb_start-comp_end > 2*gap, 'No compressor-to-combustor trim interval.')
        for label, left, right in (('Compressor_Combustor', comp_end, comb_start),
                                   ('Turbine_Exhaust', turbine_end, exhaust_start)):
            band_width = min(fw*.35, (right-left-2*gap)*.25)
            # Place rear trim after the rear bearing housing, when space allows.
            if label == 'Turbine_Exhaust':
                left = rear+housing_length/2
                require(right-left > gap, 'No rear transition-ring clearance.')
                band_width = min(band_width, (right-left)*.4)
            center = (left+right)/2
            outer = min(casing_radius(center-band_width/2),
                        casing_radius(center+band_width/2))-wall+gap*.2
            ring(trim, label+'_Transition', center-band_width/2, center+band_width/2,
                 outer-wall, outer)
            # Small collar stays close to the shaft and away from blade roots.
            if sb.minPoint.x < center-band_width/2 and center+band_width/2 < sb.maxPoint.x:
                ring(trim, label+'_ShaftSpacer', center-band_width/2, center+band_width/2,
                     shaft_r+gap*.2, shaft_r+gap*2)

        STAGE = 'Validation'
        require(design.computeAll(), 'Fusion could not recompute the design.')
        for feature in FEATURES:
            healthy(feature, feature.name)
        built = bodies(stage_occ.component)
        require(built and all(b.isValid and b.isSolid and b.volume > EPS for b in built),
                'Phase 5 contains an invalid or empty solid.')
        # Ensure every external detail belongs to its own hideable half.
        for component, side in ((lower, -1), (upper, 1)):
            for body in items(component.bRepBodies):
                box = body.boundingBox
                require((box.minPoint.z >= -EPS if side > 0 else box.maxPoint.z <= EPS),
                        'Casing detail crossed the longitudinal split: ' + body.name)

        STAGE = 'Commit visibility and replace previous Phase 5'

        def visible(obj, state):
            visibility.append((obj, obj.isLightBulbOn))
            obj.isLightBulbOn = state

        # Hiding is reversible; no Phase 1-4 geometry is deleted or edited.
        for body in legacy_casing:
            visible(body, False)
        # The Phase 2 inlet sleeve would otherwise obscure the inlet cutaway.
        for body in bodies(existing['01_Inlet'].component):
            box = body.boundingBox
            expected = (0, -radius, -radius, lengths[0], radius, radius)
            actual = (box.minPoint.x, box.minPoint.y, box.minPoint.z,
                      box.maxPoint.x, box.maxPoint.y, box.maxPoint.z)
            if all(abs(a-b) < .01 for a, b in zip(actual, expected)):
                visible(body, False)
        visible(existing['07_OuterCasing'], True)
        tag(stage_occ.component, 'state', 'complete')
        stage_occ.component.name = NAME
        # Single destructive operation, last: only the previous owned Phase 5.
        if old:
            require(old[0].deleteMe(), 'Could not remove the previous Phase 5 generation.')
        committed = True
        ui.messageBox('Phase 5 complete: {} new solids.\n\n'
                      'For the cutaway, hide:\n07_OuterCasing > JX1_Phase5 > '
                      '02_Removable_UpperHalf\n\n'
                      'Original casing/inlet sleeves were preserved and hidden where identified.\n'
                      'Rerun after changing parameters to rebuild evaluated profiles.\n'
                      'The document has NOT been saved.'.format(len(built)), 'JX1 Phase 5')

    except Exception:
        details = traceback.format_exc()
        cleanup_errors = []
        if not committed:
            for obj, state in reversed(visibility):
                try:
                    if obj.isValid:
                        obj.isLightBulbOn = state
                except Exception as exc:
                    cleanup_errors.append('Visibility restore: ' + str(exc))
            if stage_occ is not None:
                try:
                    if stage_occ.isValid:
                        # Keep failed cleanup discoverable as an abandoned attempt.
                        tag(stage_occ.component, 'state', 'building')
                        if not stage_occ.deleteMe():
                            cleanup_errors.append('New Phase 5 staging assembly could not be removed.')
                except Exception as exc:
                    cleanup_errors.append('Staging cleanup: ' + str(exc))
            for p in reversed(created_parameters):
                try:
                    if p.isValid and not p.deleteMe():
                        cleanup_errors.append('New parameter retained: ' + p.name)
                except Exception as exc:
                    cleanup_errors.append('Parameter cleanup: ' + str(exc))
        message = 'Stage: {}\n\n{}'.format(STAGE, details)
        if cleanup_errors:
            message += '\nCleanup requires inspection:\n' + '\n'.join(cleanup_errors)
        elif not committed:
            message += '\nNew staging geometry was rolled back; existing geometry was preserved.'
        ui.messageBox(message, 'JX1 Phase 5 error')
