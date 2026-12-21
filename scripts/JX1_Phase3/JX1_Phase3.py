# -*- coding: utf-8 -*-
"""
JX1_Phase3.py — Educational four-stage compressor
Run inside Autodesk Fusion using Scripts and Add-Ins.

REQUIRES
    The active, parametric JX1_Master_Design with Phase 1 and Phase 2 complete.
    Engine axis: +X. Existing components remain at their original placements.

CREATES INSIDE 02_Compressor
    JX1_Phase3
        Rotor_01 ... Rotor_04: annular disk + circular pattern of curved blades
        Stator_01 ... Stator_03: outer support ring + patterned curved vanes

PARAMETRIC BEHAVIOR
    Plane offsets, ring/disk diameters, axial thicknesses, and pattern quantities
    use parameter expressions.
    Curved blade outlines are CAD-only arc constructions sampled from current
    parameter values. Rerun after changing dimensions to regenerate these
    outlines and recheck clearances. They are not aerodynamic blade profiles.

SAFE REBUILD
    Builds a replacement subtree first and validates it before deleting the old
    script-owned Phase 3 subtree. On failure, removes only the replacement and
    newly created, unused Phase 3 parameters.
    Everything inside the script-owned JX1_Phase3 subtree is regenerable.
    Do not attach downstream features to this subtree: rebuild replaces it.
    Foreign geometry and all Phase 1/2 geometry are preserved.

API REFERENCES CHECKED
    Autodesk Fusion API reference: ConstructionPlaneInput.setByOffset,
    SketchArcs.addByThreePoints, SketchCurve.isFixed,
    CircularPatternFeatures.createInput/add, CircularPatternFeatureInput,
    ExtrudeFeatureInput.setOneSideExtent, Occurrence.deleteMe.
    No construction-plane definition casts are used.

No operational calculations, automatic saving, or casing visibility changes.
Fusion execution must be verified on the user's machine.
"""

import math
import traceback

import adsk.core
import adsk.fusion


TITLE = "JX1 — Phase 3"
GROUP = "JX1_Phase3"
OWNER_KEY = "owner"
OWNER_VALUE = "JX1_Phase3_v1"
ASSEMBLY_NAME = "JX1_Phase3"
BUILD_NAME = "JX1_Phase3_BUILDING"

BASE_NAMES = (
    "engineLength", "maxDiameter", "shaftDiameter", "casingThickness",
    "inletLength", "compressorLength", "combustorLength",
    "turbineLength", "exhaustLength",
)

# Existing values are preserved. These are visual CAD dimensions only.
PARAMETERS = (
    ("p3_stagePitch", "compressorLength / 4", "mm",
     "Axial spacing of the four rotor rows"),
    ("p3_diskThickness", "compressorLength / 30", "mm",
     "Rotor disk axial thickness"),
    ("p3_bladeDepth", "compressorLength / 18", "mm",
     "Blade extrusion depth; also used for stator ring depth"),
    ("p3_bladeHeight", "maxDiameter * 0.14", "mm",
     "Visual rotor blade radial span; rerun after changing"),
    ("p3_bladeWidth", "maxDiameter / 60", "mm",
     "Visual curved-strip width; rerun after changing"),
    ("p3_bladeBend", "maxDiameter * 0.025", "mm",
     "Visual curved-strip bend; rerun after changing"),
    ("p3_firstDiskDiameter", "maxDiameter * 0.56", "mm",
     "First rotor disk outside diameter"),
    ("p3_diskDiameterStep", "maxDiameter * 0.035", "mm",
     "Diameter reduction at each successive rotor"),
    ("p3_shaftGap", "1 mm", "mm",
     "Radial display clearance between shaft and disk bore"),
    ("p3_caseGap", "2 mm", "mm",
     "Radial display clearance inside the casing"),
    ("p3_statorRingThickness", "casingThickness", "mm",
     "Radial thickness of stator support rings"),
    ("p3_rootOverlap", "0.8 mm", "mm",
     "Visual overlap of separate blade and support bodies"),
    ("p3_rotorBladeCount", "12", "",
     "Rotor circular-pattern quantity; integer from 6 to 20"),
    ("p3_statorBladeCount", "10", "",
     "Stator circular-pattern quantity; integer from 6 to 20"),
)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def valid(obj, label):
    require(obj is not None, label + ": API returned None.")
    require(obj.isValid, label + ": invalid API object.")
    return obj


def healthy(obj, label):
    valid(obj, label)
    if hasattr(obj, "healthState"):
        require(
            obj.healthState
            == adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState,
            label + ": " + obj.errorOrWarningMessage,
        )


def value(text):
    return adsk.core.ValueInput.createByString(text)


def point(x, y, z=0):
    return adsk.core.Point3D.create(x, y, z)


def items(collection):
    return [collection.item(i) for i in range(collection.count)]


def unique_named(collection, name):
    matches = [obj for obj in items(collection) if obj.name == name]
    require(len(matches) == 1, "Expected exactly one '{}'.".format(name))
    return valid(matches[0], name)


def identity_placement(occurrence):
    matrix = occurrence.transform2
    for row in range(4):
        for column in range(4):
            require(
                math.isclose(
                    matrix.getCell(row, column),
                    1.0 if row == column else 0.0,
                    rel_tol=0, abs_tol=1e-8,
                ),
                occurrence.component.name
                + " has been moved/rotated. Restore its Phase 1 placement.",
            )


def existing_component(root, name):
    matches = [
        occurrence for occurrence in items(root.occurrences)
        if occurrence.component.name == name
    ]
    require(len(matches) == 1, "Expected one root component: " + name)
    occurrence = valid(matches[0], name)
    require(not occurrence.isReferencedComponent, name + " must be local.")
    identity_placement(occurrence)
    return valid(occurrence.component, name)


def owned(component):
    attribute = component.attributes.itemByName(GROUP, OWNER_KEY)
    return attribute is not None and attribute.value == OWNER_VALUE


class Builder:
    def __init__(self, design, app):
        self.design = design
        self.app = app
        self.stage = "Preflight"
        self.checks = []
        self.rows = []
        self.new_parameters = []

    def cm(self, text):
        manager = self.design.unitsManager
        require(
            manager.isValidExpression(text, "mm"),
            "Invalid length expression: " + text,
        )
        result = manager.evaluateExpression(text, "mm")
        require(math.isfinite(result), "Non-finite expression: " + text)
        return result

    def count(self, name):
        number = self.design.userParameters.itemByName(name).value
        require(
            math.isfinite(number)
            and abs(number - round(number)) < 1e-8
            and 6 <= number <= 20,
            name + " must be an integer from 6 to 20.",
        )
        return int(round(number))

    def track(self, obj, label):
        valid(obj, label)
        self.checks.append((obj, label))
        return obj

    def log(self, text):
        self.app.log("[JX1 Phase 3] " + text)

    def add_parameters(self):
        for name in BASE_NAMES:
            parameter = valid(
                self.design.userParameters.itemByName(name), name
            )
            require(self.cm(name) > 0, name + " must be positive.")
            require(math.isfinite(parameter.value), name + " is not finite.")

        for name, default, unit, comment in PARAMETERS:
            parameter = self.design.userParameters.itemByName(name)
            if parameter is None:
                require(
                    self.design.allParameters.itemByName(name) is None,
                    "A model parameter already uses the name " + name,
                )
                parameter = valid(
                    self.design.userParameters.add(
                        name, value(default), unit, "CAD ONLY. " + comment
                    ),
                    name,
                )
                self.new_parameters.append(parameter)
            else:
                valid(parameter, name)

            if unit:
                require(self.cm(name) > 0, name + " must be positive.")
            else:
                require(parameter.unit == "", name + " must be unitless.")
                self.count(name)

    def preflight_dimensions(self):
        self.stage = "Dimension and clearance preflight"
        length = self.cm("compressorLength")
        pitch = self.cm("p3_stagePitch")
        depth = self.cm("p3_bladeDepth")
        disk_thickness = self.cm("p3_diskThickness")
        require(
            depth >= disk_thickness,
            "p3_bladeDepth must be at least p3_diskThickness.",
        )
        require(
            depth < pitch * 0.40,
            "Reduce p3_bladeDepth or increase p3_stagePitch.",
        )
        require(
            3.5 * pitch + depth / 2 < length,
            "Four rotor rows do not fit inside compressorLength.",
        )
        require(
            self.cm("inletLength + compressorLength") < self.cm("engineLength"),
            "The compressor region exceeds engineLength.",
        )

        bore_radius = self.cm("shaftDiameter / 2 + p3_shaftGap")
        ring_inner = self.cm(
            "maxDiameter / 2 - casingThickness - p3_caseGap "
            "- p3_statorRingThickness"
        )
        ring_outer = self.cm(
            "maxDiameter / 2 - casingThickness - p3_caseGap"
        )
        require(ring_inner > bore_radius, "Stator ring is too thick.")
        require(
            self.cm("p3_rootOverlap") < self.cm("p3_statorRingThickness") / 2,
            "p3_rootOverlap must be less than half the stator ring thickness.",
        )

        width = self.cm("p3_bladeWidth")
        bend = self.cm("p3_bladeBend")
        height = self.cm("p3_bladeHeight")
        overlap = self.cm("p3_rootOverlap")

        for stage in range(4):
            radius = self.cm(self.disk_expression(stage)) / 2
            require(
                radius - overlap > bore_radius + width,
                "Rotor disk/root is too close to the shaft.",
            )
            require(
                math.hypot(radius + height, bend + width / 2)
                < ring_inner,
                "Rotor blade envelope exceeds stator-ring/casing clearance.",
            )
            require(bend < height / 2, "Reduce p3_bladeBend.")
            require(width < height / 3, "Reduce p3_bladeWidth.")

        require(ring_outer > ring_inner > 0, "Invalid stator ring dimensions.")

    @staticmethod
    def disk_expression(index):
        return "p3_firstDiskDiameter - {} * p3_diskDiameterStep".format(index)

    def new_component(self, parent, name):
        occurrence = self.track(
            parent.occurrences.addNewComponent(adsk.core.Matrix3D.create()),
            name + " occurrence",
        )
        component = self.track(occurrence.component, name)
        component.name = name
        return component

    def plane(self, component, name, x_expression):
        planes = component.constructionPlanes
        plane_input = planes.createInput()
        require(plane_input is not None, name + ": no plane input.")
        require(
            plane_input.setByOffset(
                component.yZConstructionPlane, value(x_expression)
            ),
            name + ": setByOffset failed.",
        )
        plane = self.track(planes.add(plane_input), name)
        plane.name = name
        healthy(plane, name)
        return plane

    def sketch(self, component, name, x_expression):
        plane = self.plane(component, name + "_Plane", x_expression)
        sketch = self.track(component.sketches.add(plane), name)
        sketch.name = name
        sketch.isVisible = False
        plane.isLightBulbOn = False
        return sketch

    def circle(self, sketch, diameter_expression, index):
        radius = self.cm(diameter_expression) / 2
        circle = self.track(
            sketch.sketchCurves.sketchCircles.addByCenterRadius(
                point(0, 0), radius
            ),
            sketch.name + " circle",
        )
        if not circle.centerSketchPoint.isFullyConstrained:
            self.track(
                sketch.geometricConstraints.addCoincident(
                    circle.centerSketchPoint, sketch.originPoint
                ),
                sketch.name + " center constraint",
            )
        dimension = self.track(
            sketch.sketchDimensions.addDiameterDimension(
                circle, point(radius * 1.25, radius * (0.5 + index))
            ),
            sketch.name + " diameter dimension",
        )
        dimension.parameter.expression = diameter_expression

    def extrude(self, component, sketch, profile, depth_expression, name):
        origin = sketch.sketchToModelSpace(point(0, 0))
        normal_point = sketch.sketchToModelSpace(point(0, 0, 1))
        dx = normal_point.x - origin.x
        require(
            abs(dx) > 0.999
            and abs(normal_point.y - origin.y) < 1e-8
            and abs(normal_point.z - origin.z) < 1e-8,
            name + ": sketch is not perpendicular to +X.",
        )
        direction = (
            adsk.fusion.ExtentDirections.PositiveExtentDirection
            if dx > 0 else adsk.fusion.ExtentDirections.NegativeExtentDirection
        )
        features = component.features.extrudeFeatures
        feature_input = features.createInput(
            profile, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        )
        require(feature_input is not None, name + ": no extrusion input.")
        extent = adsk.fusion.DistanceExtentDefinition.create(
            value(depth_expression)
        )
        require(extent is not None, name + ": no distance extent.")
        require(
            feature_input.setOneSideExtent(extent, direction),
            name + ": setOneSideExtent failed.",
        )
        feature = self.track(features.add(feature_input), name)
        feature.name = name
        healthy(feature, name)
        require(feature.bodies.count == 1, name + ": expected one solid.")
        body = self.track(feature.bodies.item(0), name + " body")
        body.name = name + "_Body"
        require(body.isSolid and body.volume > 0, name + ": invalid solid.")
        sketch.isVisible = False
        return body

    def ring(self, component, name, x, outer, inner, thickness):
        sketch = self.sketch(component, name + "_Profile", x)
        self.circle(sketch, outer, 0)
        self.circle(sketch, inner, 1)
        require(sketch.isFullyConstrained, name + ": unconstrained ring sketch.")
        profiles = [
            p for p in items(sketch.profiles) if p.profileLoops.count == 2
        ]
        require(len(profiles) == 1, name + ": annular profile not found.")
        return self.extrude(
            component, sketch, profiles[0], thickness, name + "_Extrude"
        )

    def curved_seed(self, component, name, x, r0, r1, handedness):
        """
        Two translated circular arcs form a curved strip, closed at both ends.
        This is a visual blade symbol, not an airfoil.
        Arc coordinates are regenerated on each script run.
        """
        width = self.cm("p3_bladeWidth")
        bend = self.cm("p3_bladeBend") * handedness
        span = r1 - r0
        require(span > 3 * width, name + ": blade span is too short.")
        require(abs(bend) < span / 2, name + ": excessive visual bend.")

        sketch = self.sketch(component, name + "_Profile", x)
        arcs = sketch.sketchCurves.sketchArcs
        half_width = width / 2
        mid_radius = (r0 + r1) / 2

        lower = self.track(
            arcs.addByThreePoints(
                point(r0, -half_width),
                point(mid_radius, 0.25 * bend - half_width),
                point(r1, bend - half_width),
            ),
            name + " lower arc",
        )
        upper = self.track(
            arcs.addByThreePoints(
                point(r0, half_width),
                point(mid_radius, 0.25 * bend + half_width),
                point(r1, bend + half_width),
            ),
            name + " upper arc",
        )

        # Fusion stores arcs counterclockwise; returned endpoint order can flip.
        def radial_endpoints(arc):
            endpoints = (arc.startSketchPoint, arc.endSketchPoint)
            return sorted(endpoints, key=lambda p: p.geometry.x)

        lower_root, lower_tip = radial_endpoints(lower)
        upper_root, upper_tip = radial_endpoints(upper)

        # Lock the sampled outline; extrusion and pattern remain parametric.
        lower.isFixed = True
        upper.isFixed = True
        lines = sketch.sketchCurves.sketchLines
        self.track(
            lines.addByTwoPoints(lower_root, upper_root), name + " root edge"
        )
        self.track(
            lines.addByTwoPoints(lower_tip, upper_tip), name + " tip edge"
        )
        require(sketch.profiles.count == 1, name + ": blade profile is not closed.")

        body = self.extrude(
            component, sketch, sketch.profiles.item(0),
            "p3_bladeDepth", name + "_Extrude",
        )

        # Conservative radial limits from the actual seed's bounding rectangle.
        bounds = body.boundingBox
        ay = max(abs(bounds.minPoint.y), abs(bounds.maxPoint.y))
        az = max(abs(bounds.minPoint.z), abs(bounds.maxPoint.z))
        max_radius = math.hypot(ay, az)
        dy = max(bounds.minPoint.y, -bounds.maxPoint.y, 0.0)
        dz = max(bounds.minPoint.z, -bounds.maxPoint.z, 0.0)
        min_radius = math.hypot(dy, dz)

        require(
            max_radius < self.cm(
                "maxDiameter / 2 - casingThickness - p3_caseGap / 2"
            ),
            name + ": blade is too close to the casing.",
        )
        require(
            min_radius > self.cm("shaftDiameter / 2 + p3_shaftGap"),
            name + ": blade is too close to the shaft.",
        )
        return body, min_radius, max_radius

    def pattern(self, component, seed, quantity_name, name, min_radius):
        quantity = self.count(quantity_name)

        # A conservative angular envelope prevents adjacent visual strips
        # from colliding for the accepted parameter range.
        angular_width = 2 * math.atan2(
            self.cm("p3_bladeBend + p3_bladeWidth"), min_radius
        )
        require(
            angular_width < 2 * math.pi / quantity,
            name + ": blades may overlap; reduce count, width, or bend.",
        )

        collection = adsk.core.ObjectCollection.create()
        require(collection.add(seed), name + ": could not collect seed body.")
        patterns = component.features.circularPatternFeatures
        pattern_input = patterns.createInput(
            collection, component.xConstructionAxis
        )
        require(pattern_input is not None, name + ": no pattern input.")
        pattern_input.quantity = value(quantity_name)
        pattern_input.totalAngle = value("360 deg")
        pattern_input.isSymmetric = False

        pattern = self.track(patterns.add(pattern_input), name)
        pattern.name = name
        healthy(pattern, name)

        # One support body plus the seed and its patterned copies.
        require(
            component.bRepBodies.count == quantity + 1,
            name + ": unexpected body count.",
        )
        return quantity + 1

    def rotor(self, parent, index):
        name = "Rotor_{:02d}".format(index + 1)
        self.stage = name
        component = self.new_component(parent, name)
        center = "inletLength + {} * p3_stagePitch".format(index + 0.5)
        disk_x = "(" + center + ") - p3_diskThickness / 2"
        blade_x = "(" + center + ") - p3_bladeDepth / 2"
        diameter = self.disk_expression(index)

        self.ring(
            component, name + "_Disk", disk_x, diameter,
            "shaftDiameter + 2 * p3_shaftGap", "p3_diskThickness",
        )
        radius = self.cm(diameter) / 2
        seed, minimum, maximum = self.curved_seed(
            component, name + "_Blade", blade_x,
            radius - self.cm("p3_rootOverlap"),
            radius + self.cm("p3_bladeHeight"), 1,
        )
        count = self.pattern(
            component, seed, "p3_rotorBladeCount", name + "_CircularPattern",
            minimum,
        )
        self.rows.append((component, count, blade_x, maximum))
        self.log(name + " complete")

    def stator(self, parent, index):
        name = "Stator_{:02d}".format(index + 1)
        self.stage = name
        component = self.new_component(parent, name)
        center = "inletLength + {} * p3_stagePitch".format(index + 1)
        x = "(" + center + ") - p3_bladeDepth / 2"
        outer = "maxDiameter - 2 * casingThickness - 2 * p3_caseGap"
        inner = "(" + outer + ") - 2 * p3_statorRingThickness"

        self.ring(
            component, name + "_SupportRing", x, outer, inner, "p3_bladeDepth"
        )
        r0 = (
            self.cm(self.disk_expression(index + 1)) / 2
            + self.cm("p3_bladeHeight") * 0.25
        )
        r1 = self.cm(inner) / 2 + self.cm("p3_rootOverlap")
        seed, minimum, maximum = self.curved_seed(
            component, name + "_Vane", x, r0, r1, -1
        )
        count = self.pattern(
            component, seed, "p3_statorBladeCount", name + "_CircularPattern",
            minimum,
        )
        self.rows.append((component, count, x, maximum))
        self.log(name + " complete")

    def validate(self):
        self.stage = "Complete compressor validation"
        require(self.design.computeAll(), "Fusion could not recompute the design.")
        for obj, label in self.checks:
            healthy(obj, label)
        require(len(self.rows) == 7, "Expected four rotors and three stators.")

        region_start = self.cm("inletLength")
        region_end = self.cm("inletLength + compressorLength")
        total = 0

        for component, expected_count, x_expression, _ in self.rows:
            require(
                component.bRepBodies.count == expected_count,
                component.name + ": body count mismatch.",
            )
            x = self.cm(x_expression)
            end = x + self.cm("p3_bladeDepth")
            require(
                region_start < x < end < region_end,
                component.name + ": row exceeds the compressor region.",
            )
            for body in items(component.bRepBodies):
                valid(body, component.name + " body")
                require(
                    body.isSolid and body.volume > 0,
                    component.name + ": invalid solid.",
                )
                bounds = body.boundingBox
                require(
                    bounds.minPoint.x >= x - 1e-5
                    and bounds.maxPoint.x <= end + 1e-5,
                    component.name + ": incorrect axial placement.",
                )
                total += 1
        return total


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    builder = None
    replacement = None
    committed = False
    cleanup_notes = []

    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        require(design is not None, "Open JX1_Master_Design in the Design workspace.")
        require(
            design.designType == adsk.fusion.DesignTypes.ParametricDesignType,
            "A parametric design with Capture Design History is required.",
        )
        root = valid(design.rootComponent, "Root component")
        builder = Builder(design, app)

        compressor = existing_component(root, "02_Compressor")
        shaft = existing_component(root, "03_MainShaft")
        casing = existing_component(root, "07_OuterCasing")

        # Ensure expected Phase 2 solids exist, without changing them.
        unique_named(shaft.bRepBodies, "JX1_P2_Shaft_Body")
        unique_named(casing.bRepBodies, "JX1_P2_Casing_Body")

        old = []
        for occurrence in items(compressor.occurrences):
            component = occurrence.component
            if owned(component):
                old.append(occurrence)
            elif component.name in (ASSEMBLY_NAME, BUILD_NAME):
                raise RuntimeError(
                    "An unowned component uses the Phase 3 assembly name. "
                    "It will not be deleted or overwritten."
                )
        require(
            len(old) <= 1,
            "Multiple script-owned Phase 3 subtrees exist. Inspect them first.",
        )
        if old:
            require(
                not old[0].isReferencedComponent,
                "The previous Phase 3 subtree must be local.",
            )
            require(
                root.allOccurrencesByComponent(old[0].component).count == 1,
                "The previous Phase 3 subtree has additional instances. "
                "Resolve them before rebuilding.",
            )

        builder.add_parameters()
        builder.preflight_dimensions()

        # Check Phase 2's current geometry against the existing parameters.
        shaft_body = unique_named(shaft.bRepBodies, "JX1_P2_Shaft_Body")
        shaft_bounds = shaft_body.boundingBox
        shaft_radius = builder.cm("shaftDiameter / 2")
        for measured, expected in (
            (shaft_bounds.minPoint.y, -shaft_radius),
            (shaft_bounds.maxPoint.y, shaft_radius),
            (shaft_bounds.minPoint.z, -shaft_radius),
            (shaft_bounds.maxPoint.z, shaft_radius),
        ):
            require(
                math.isclose(measured, expected, abs_tol=1e-5, rel_tol=1e-6),
                "The existing shaft no longer matches shaftDiameter/engine axis.",
            )

        case_body = unique_named(casing.bRepBodies, "JX1_P2_Casing_Body")
        case_radius = builder.cm("maxDiameter / 2")
        case_inner = case_radius - builder.cm("casingThickness")
        expected_volume = (
            math.pi * (case_radius ** 2 - case_inner ** 2)
            * builder.cm("engineLength - inletLength")
        )
        require(
            case_body.isSolid
            and math.isclose(
                case_body.volume, expected_volume, rel_tol=1e-5, abs_tol=1e-5
            ),
            "The existing casing no longer matches the Phase 2 parameter geometry.",
        )

        builder.stage = "Create replacement subtree"
        replacement = valid(
            compressor.occurrences.addNewComponent(adsk.core.Matrix3D.create()),
            "Replacement occurrence",
        )
        assembly = valid(replacement.component, "Replacement component")
        assembly.name = BUILD_NAME
        valid(
            assembly.attributes.add(GROUP, OWNER_KEY, OWNER_VALUE),
            "Phase 3 ownership marker",
        )
        valid(
            assembly.attributes.add(GROUP, "state", "building"),
            "Phase 3 build marker",
        )

        for index in range(4):
            builder.rotor(assembly, index)
            if index < 3:
                builder.stator(assembly, index)

        total_bodies = builder.validate()
        require(
            assembly.occurrences.count == 7,
            "Unexpected number of compressor row components.",
        )

        # Prepare the new subtree completely before touching the previous one.
        builder.stage = "Commit replacement"
        valid(
            assembly.attributes.add(GROUP, "state", "complete"),
            "Phase 3 completion marker",
        )
        assembly.name = ASSEMBLY_NAME

        # Last geometry-changing operation: delete only the previous owned tree.
        # If this fails, exception handling removes the new replacement.
        if old:
            require(
                old[0].deleteMe(),
                "Could not remove the previous Phase 3 subtree.",
            )
        committed = True

        ui.messageBox(
            "Phase 3 complete.\n\n"
            "4 rotor disks and patterned curved-blade rows\n"
            "3 stator support rings and patterned vane rows\n"
            "{} total solid bodies\n\n"
            "Geometry is inside 02_Compressor > JX1_Phase3.\n"
            "Hide 07_OuterCasing to inspect the compressor.\n\n"
            "Edit p3_* parameters, then rerun to refresh the curved outlines "
            "and validate clearances.\n"
            "Phase 1/2 geometry and visibility were preserved.\n"
            "Use Cmd+S to save.".format(total_bodies),
            TITLE,
        )

    except Exception:
        error = traceback.format_exc()

        if not committed:
            replacement_removed = replacement is None
            if replacement is not None:
                try:
                    replacement_removed = (
                        not replacement.isValid or replacement.deleteMe()
                    )
                    if not replacement_removed:
                        cleanup_notes.append(
                            "Replacement subtree could not be removed. "
                            "Inspect JX1_Phase3_BUILDING/JX1_Phase3 before retrying."
                        )
                except Exception as cleanup_error:
                    cleanup_notes.append(
                        "Replacement cleanup: " + str(cleanup_error)
                    )

            # Remove only parameters introduced by this failed attempt.
            # Existing parameters are never reset or deleted.
            if builder is not None and replacement_removed:
                for parameter in reversed(builder.new_parameters):
                    try:
                        if parameter.isValid and not parameter.deleteMe():
                            cleanup_notes.append(
                                "A newly created Phase 3 parameter remains in use."
                            )
                    except Exception as cleanup_error:
                        cleanup_notes.append(
                            "Parameter cleanup: " + str(cleanup_error)
                        )

        stage = builder.stage if builder else "Active design validation"
        message = (
            "Phase 3 stopped.\n\nStage: {}\n\n{}\n"
            "No automatic save was performed."
        ).format(stage, error)
        if committed:
            message += "\nThe new Phase 3 geometry was already committed."
        elif not cleanup_notes:
            message += (
                "\nThe replacement was rolled back; the previous Phase 3 "
                "subtree, if present, was retained."
            )
        if cleanup_notes:
            message += "\n\nCleanup notes:\n" + "\n".join(cleanup_notes)

        ui.messageBox(message, TITLE + " — Error")