# -*- coding: utf-8 -*-
"""
JX1_Phase4.py — conservative visual turbine layout

Run inside Autodesk Fusion using Scripts and Add-Ins.
Uses the active parametric JX1_Master_Design. Engine axis: +X.

Creates geometry only inside:
    04_Combustor
    05_Turbine
    06_Exhaust

Preserves Phase 1–3 geometry and existing parameter values.

TURBINE FIX
    Blades are simple tapered, mildly swept quadrilateral prisms.
    Each blade is constructed inside a conservative angular sector.
    Width and sweep are automatically limited for the CURRENT blade count,
    including existing values such as 14.
    The geometric separation check remains enabled.
    These are visual CAD shapes, not aerodynamic profiles.

PARAMETERS
    New designs default to 10 rotor blades and 10 guide vanes.
    Existing parameter values are not overwritten.
    Sketch coordinates are evaluated from parameters when this script runs.
    Offset planes, extrusion depths, and pattern quantities use expressions.
    Rerun after changing dimensions or blade counts to rebuild and validate.

SAFE REBUILD
    Removes only ownership-marked, incomplete Phase 4 subassemblies.
    Completed sections remain until replacements have been validated.
    Commits each section separately; rollback removes uncommitted replacements.
    Never deletes Phase 1–3 geometry or pre-existing parameters.
    Generated subassemblies are replaceable: avoid downstream references to them.

No driving sketch dimensions, fixed sketches, or construction-plane casts.
Documented Autodesk Fusion API methods are used.
Angular separation is guaranteed by construction for accepted dimensions;
Fusion kernel/runtime success cannot be guaranteed without execution.

Educational, non-functional CAD only. No automatic save.
"""

import math
import traceback

import adsk.core
import adsk.fusion


TITLE = "JX1 — Phase 4"
GROUP = "JX1_Phase4"
OWNER = "JX1_Phase4_v1"

SECTIONS = (
    ("04_Combustor", "JX1_Phase4_Combustor"),
    ("05_Turbine", "JX1_Phase4_Turbine"),
    ("06_Exhaust", "JX1_Phase4_Exhaust"),
)

BASE_PARAMETERS = (
    "engineLength", "maxDiameter", "shaftDiameter", "casingThickness",
    "inletLength", "compressorLength", "combustorLength",
    "turbineLength", "exhaustLength",
)

PARAMETERS = (
    ("p4_caseGap", "3 mm", "mm", "Radial visual clearance inside casing"),
    ("p4_shaftGap", "1.5 mm", "mm", "Radial shaft clearance"),
    ("p4_axialGap", "2 mm", "mm", "Axial section clearance"),
    ("combustorShellThickness", "2 mm", "mm", "Combustor wall thickness"),
    ("combustorInnerRadius", "maxDiameter * 0.16", "mm", "Inner liner bore radius"),
    ("combustorHoleDiameter", "maxDiameter / 50", "mm", "Visual hole diameter"),
    ("combustorHoleCount", "12", "", "Holes per circular row"),
    ("turbineDiskThickness", "turbineLength * 0.12", "mm", "Visual disk thickness"),
    ("turbineBladeCount", "10", "", "Visual rotor quantity; existing values retained"),
    ("turbineBladeHeight", "maxDiameter * 0.20", "mm", "Visual radial blade span"),
    ("p4_turbineDiskDiameter", "maxDiameter * 0.48", "mm", "Visual disk diameter"),
    ("p4_turbineBladeDepth", "turbineLength * 0.22", "mm", "Blade axial depth"),
    ("p4_turbineBladeWidth", "maxDiameter * 0.018", "mm",
     "Requested blade width; automatically limited for separation"),
    ("p4_turbineBladeBend", "maxDiameter * 0.008", "mm",
     "Requested visual sweep; automatically limited for separation"),
    ("p4_guideVaneCount", "10", "", "Visual guide-vane quantity"),
    ("p4_supportThickness", "casingThickness * 0.8", "mm", "Guide ring thickness"),
    ("p4_rootOverlap", "0.6 mm", "mm", "Visual blade/support overlap"),
    ("exhaustExitDiameter", "maxDiameter * 0.58", "mm", "Visual exit diameter"),
    ("nozzleLength", "exhaustLength * 0.70", "mm", "Rear taper length"),
    ("p4_exhaustWall", "casingThickness", "mm", "Exhaust radial wall thickness"),
)

COMB_START = "inletLength + compressorLength"
TURB_START = "inletLength + compressorLength + combustorLength"
EXH_START = (
    "inletLength + compressorLength + combustorLength + turbineLength"
)
OUTER_R = "maxDiameter / 2 - casingThickness - p4_caseGap"
SHAFT_CLEAR_R = "shaftDiameter / 2 + p4_shaftGap"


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


def vi(expression):
    return adsk.core.ValueInput.createByString(expression)


def pt(x, y, z=0.0):
    return adsk.core.Point3D.create(x, y, z)


def items(collection):
    return [collection.item(i) for i in range(collection.count)]


def owned(component):
    attribute = component.attributes.itemByName(GROUP, "owner")
    return attribute is not None and attribute.value == OWNER


def existing_component(root, name):
    matches = [
        occurrence for occurrence in items(root.occurrences)
        if occurrence.component.name == name
    ]
    require(len(matches) == 1, "Expected one existing root component: " + name)
    occurrence = valid(matches[0], name)
    require(not occurrence.isReferencedComponent, name + " must be local.")

    matrix = occurrence.transform2
    for row in range(4):
        for column in range(4):
            require(
                math.isclose(
                    matrix.getCell(row, column),
                    1.0 if row == column else 0.0,
                    rel_tol=0.0, abs_tol=1e-8,
                ),
                name + " has moved/rotated. Restore its Phase 1 placement.",
            )
    return valid(occurrence.component, name)


class Builder:
    def __init__(self, app, design):
        self.app = app
        self.design = design
        self.stage = "Preflight"
        self.created_parameters = []
        self.objects = []
        self.body_records = []
        self.expected_counts = []
        self.blade_notes = []

    def cm(self, expression):
        """Fusion length values are returned in internal centimeters."""
        manager = self.design.unitsManager
        require(
            manager.isValidExpression(expression, "mm"),
            "Invalid length expression: " + expression,
        )
        number = manager.evaluateExpression(expression, "mm")
        require(math.isfinite(number), "Non-finite expression: " + expression)
        return number

    def count(self, name):
        parameter = valid(self.design.userParameters.itemByName(name), name)
        number = parameter.value
        require(
            parameter.unit == ""
            and math.isfinite(number)
            and abs(number - round(number)) < 1e-8
            and 6 <= number <= 20,
            name + " must be a unitless integer from 6 to 20.",
        )
        return int(round(number))

    def track(self, obj, label):
        valid(obj, label)
        self.objects.append((obj, label))
        return obj

    def log(self, message):
        self.app.log("[JX1 Phase 4] " + message)

    def parameters(self):
        for name in BASE_PARAMETERS:
            valid(self.design.userParameters.itemByName(name), name)
            require(self.cm(name) > 0, name + " must be positive.")

        for name, default, unit, comment in PARAMETERS:
            parameter = self.design.userParameters.itemByName(name)
            if parameter is None:
                require(
                    self.design.allParameters.itemByName(name) is None,
                    "A model parameter already uses " + name,
                )
                parameter = valid(
                    self.design.userParameters.add(
                        name, vi(default), unit, "VISUAL CAD ONLY. " + comment
                    ),
                    name,
                )
                self.created_parameters.append(parameter)

            valid(parameter, name)
            if unit:
                number = self.cm(name)
                require(
                    number >= 0 if name == "p4_turbineBladeBend" else number > 0,
                    name + ": invalid value.",
                )
            else:
                self.count(name)

    def blade_polygon(self, r0, r1, handedness, count_name):
        """
        Convex tapered blade contained in a narrow sector about local +X.

        Every point has radial coordinate >= r0 and |tangential coordinate|
        <= budget. Therefore its angle is bounded by atan(budget / r0).
        budget <= r0*tan(0.28*pitch), so neighboring copies have at least
        0.44*pitch angular clearance. The convex polygon and its straight
        axial extrusion remain inside that sector.
        """
        count = self.count(count_name)
        pitch = 2 * math.pi / count
        radial_limit = self.cm(OUTER_R)

        require(
            self.cm(SHAFT_CLEAR_R) < r0 < r1 < radial_limit,
            count_name + ": invalid radial span or casing clearance.",
        )

        angular_budget = r0 * math.tan(0.28 * pitch)
        radial_budget = 0.80 * math.sqrt(radial_limit ** 2 - r1 ** 2)
        budget = min(angular_budget, radial_budget)

        root_half = min(
            self.cm("p4_turbineBladeWidth") / 2,
            0.40 * budget,
            0.15 * (r1 - r0),
        )
        tip_half = 0.65 * root_half
        sweep = handedness * 0.75 * min(
            self.cm("p4_turbineBladeBend"),
            max(0.0, budget - tip_half),
        )

        require(
            root_half > 1e-4 and r1 - r0 > 1e-3,
            "Blade geometry is too small for reliable modeling.",
        )

        vertices = (
            (r0, -root_half),
            (r1, sweep - tip_half),
            (r1, sweep + tip_half),
            (r0, root_half),
        )

        # Verify strict convexity: no crossing or degenerate blade edges.
        cross_products = []
        for index in range(4):
            a = vertices[index]
            b = vertices[(index + 1) % 4]
            c = vertices[(index + 2) % 4]
            cross_products.append(
                (b[0] - a[0]) * (c[1] - b[1])
                - (b[1] - a[1]) * (c[0] - b[0])
            )
        require(
            all(number > 1e-10 for number in cross_products),
            "Blade polygon is not strictly convex.",
        )

        sector_half_angle = math.atan2(
            max(abs(y) for _, y in vertices), r0
        )
        angular_gap = pitch - 2 * sector_half_angle
        require(
            angular_gap >= 0.44 * pitch - 1e-10,
            "Constructed blade does not satisfy its angular separation budget.",
        )
        require(
            max(math.hypot(x, y) for x, y in vertices) < radial_limit,
            "Constructed blade exceeds its radial envelope.",
        )

        note = (
            "{}: {} blades; root width {:.2f} mm; sweep {:.2f} mm; "
            "guaranteed angular gap >= {:.2f} deg"
        ).format(
            count_name, count, root_half * 20, abs(sweep) * 10,
            math.degrees(angular_gap),
        )
        return vertices, note

    def preflight(self):
        self.stage = "Dimension and clearance checks"
        total = self.cm(
            "inletLength + compressorLength + combustorLength "
            "+ turbineLength + exhaustLength"
        )
        require(
            math.isclose(
                total, self.cm("engineLength"), rel_tol=1e-7, abs_tol=1e-5
            ),
            "The five section lengths must sum to engineLength.",
        )

        gap = self.cm("p4_axialGap")
        outer = self.cm(OUTER_R)
        bore = self.cm(SHAFT_CLEAR_R)
        wall = self.cm("combustorShellThickness")
        inner = self.cm("combustorInnerRadius")
        shell_radius = outer - self.cm("1 mm")
        combustor_length = self.cm("combustorLength")

        require(
            inner > bore + wall and inner + 4 * wall < shell_radius,
            "Combustor walls leave insufficient clearance.",
        )
        require(
            0.92 * shell_radius - wall > inner + wall,
            "Combustor dome is too narrow.",
        )
        require(
            gap < min(
                combustor_length, self.cm("turbineLength"),
                self.cm("exhaustLength")
            ) * 0.08,
            "p4_axialGap is too large.",
        )
        require(
            gap + wall < combustor_length * 0.18,
            "Combustor dome thickness exceeds its axial space.",
        )

        hole_diameter = self.cm("combustorHoleDiameter")
        require(
            hole_diameter < min(
                combustor_length * 0.08,
                (combustor_length * 0.82 - gap) * 0.12,
            ),
            "Combustor perforations are too large.",
        )
        require(
            2 * hole_diameter
            < 2 * math.pi * (shell_radius - wall)
            / self.count("combustorHoleCount"),
            "Combustor perforations are too close circumferentially.",
        )

        depth = self.cm("p4_turbineBladeDepth")
        disk_radius = self.cm("p4_turbineDiskDiameter") / 2
        height = self.cm("turbineBladeHeight")
        overlap = self.cm("p4_rootOverlap")
        support = self.cm("p4_supportThickness")

        require(
            self.cm("turbineDiskThickness") <= depth
            < self.cm("turbineLength") * 0.30,
            "Require disk thickness <= blade depth < 0.30 * turbineLength.",
        )
        require(
            0 < overlap < min(support / 2, height / 8),
            "p4_rootOverlap is too large.",
        )
        require(
            disk_radius + height < outer - support,
            "Reduce turbineBladeHeight or disk diameter for casing clearance.",
        )
        self.blade_polygon(
            disk_radius - overlap, disk_radius + height, -1,
            "turbineBladeCount",
        )
        self.blade_polygon(
            disk_radius + height * 0.25, outer - support + overlap, 1,
            "p4_guideVaneCount",
        )

        exit_radius = self.cm("exhaustExitDiameter") / 2
        exhaust_wall = self.cm("p4_exhaustWall")
        require(
            self.cm("exhaustLength") * 0.25 < self.cm("nozzleLength")
            < self.cm("exhaustLength") * 0.85,
            "nozzleLength must be between 25% and 85% of exhaustLength.",
        )
        require(
            bore + exhaust_wall < self.cm("maxDiameter * 0.085")
            < self.cm("maxDiameter * 0.15")
            < exit_radius - exhaust_wall < outer - exhaust_wall,
            "Nozzle/fairing dimensions leave insufficient clearance.",
        )

    def component(self, parent, name):
        occurrence = self.track(
            parent.occurrences.addNewComponent(adsk.core.Matrix3D.create()),
            name + " occurrence",
        )
        component = self.track(occurrence.component, name)
        component.name = name
        return component

    def sketch_xy(self, component, name):
        sketch = self.track(
            component.sketches.add(component.xYConstructionPlane), name
        )
        sketch.name = name
        return sketch

    def sketch_yz(self, component, name, x_expression):
        planes = component.constructionPlanes
        plane_input = planes.createInput()
        require(plane_input is not None, name + ": missing plane input.")
        require(
            plane_input.setByOffset(
                component.yZConstructionPlane, vi(x_expression)
            ),
            name + ": setByOffset failed.",
        )
        plane = self.track(planes.add(plane_input), name + "_Plane")
        plane.name = name + "_Plane"
        sketch = self.track(component.sketches.add(plane), name)
        sketch.name = name
        plane.isLightBulbOn = False
        return sketch

    def polygon(self, sketch, coordinates, name):
        require(len(coordinates) >= 3, name + ": too few vertices.")
        for index, (x, y) in enumerate(coordinates):
            nx, ny = coordinates[(index + 1) % len(coordinates)]
            require(
                math.isfinite(x) and math.isfinite(y)
                and math.hypot(nx - x, ny - y) > 1e-6,
                name + ": invalid or duplicate vertex.",
            )

        lines = sketch.sketchCurves.sketchLines
        first = self.track(
            lines.addByTwoPoints(pt(*coordinates[0]), pt(*coordinates[1])),
            name + " first edge",
        )
        end = first.endSketchPoint
        for coordinate in coordinates[2:]:
            line = self.track(
                lines.addByTwoPoints(end, pt(*coordinate)),
                name + " edge",
            )
            end = line.endSketchPoint
        self.track(
            lines.addByTwoPoints(end, first.startSketchPoint),
            name + " closing edge",
        )
        require(sketch.profiles.count == 1, name + ": expected one closed profile.")
        return valid(sketch.profiles.item(0), name + " profile")

    def revolve(self, component, name, vertices, x0, x1, radius):
        self.stage = name
        coordinates = [(self.cm(x), self.cm(r)) for x, r in vertices]
        require(
            all(x > 0 and r > 0 for x, r in coordinates),
            name + ": revolve coordinates must be positive.",
        )
        sketch = self.sketch_xy(component, name + "_Profile")
        profile = self.polygon(sketch, coordinates, name)
        features = component.features.revolveFeatures
        feature_input = features.createInput(
            profile, component.xConstructionAxis,
            adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
        )
        require(feature_input is not None, name + ": missing revolve input.")
        require(
            feature_input.setAngleExtent(False, vi("360 deg")),
            name + ": revolve setup failed.",
        )
        feature = self.track(features.add(feature_input), name)
        feature.name = name
        healthy(feature, name)
        require(feature.bodies.count == 1, name + ": expected one solid.")
        body = self.track(feature.bodies.item(0), name + " body")
        body.name = name + "_Body"
        require(body.isSolid and body.volume > 0, name + ": invalid solid.")
        sketch.isVisible = False
        self.body_records.append(
            (body, self.cm(x0), self.cm(x1), self.cm(radius))
        )
        return body

    def tube(self, component, name, x0, x1, outer, inner):
        require(
            self.cm(x1) > self.cm(x0)
            and self.cm(outer) > self.cm(inner)
            >= self.cm(SHAFT_CLEAR_R) - 1e-8,
            name + ": invalid tube dimensions.",
        )
        return self.revolve(
            component, name,
            [(x0, inner), (x0, outer), (x1, outer), (x1, inner)],
            x0, x1, outer,
        )

    def extrude(self, component, sketch, profiles, depth, name,
                direction, participants=None):
        operation = (
            adsk.fusion.FeatureOperations.CutFeatureOperation
            if participants is not None
            else adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        )
        features = component.features.extrudeFeatures
        feature_input = features.createInput(profiles, operation)
        require(feature_input is not None, name + ": missing extrusion input.")
        extent = adsk.fusion.DistanceExtentDefinition.create(vi(depth))
        require(extent is not None, name + ": missing extent.")
        require(
            feature_input.setOneSideExtent(extent, direction),
            name + ": extent setup failed.",
        )
        if participants is not None:
            feature_input.participantBodies = participants

        feature = self.track(features.add(feature_input), name)
        feature.name = name
        healthy(feature, name)
        sketch.isVisible = False
        return feature

    def pattern(self, component, entity, count_name, name, feature_pattern=False):
        self.count(count_name)
        entities = adsk.core.ObjectCollection.create()
        require(entities.add(entity), name + ": could not collect seed.")
        features = component.features.circularPatternFeatures
        feature_input = features.createInput(entities, component.xConstructionAxis)
        require(feature_input is not None, name + ": missing pattern input.")
        feature_input.quantity = vi(count_name)
        feature_input.totalAngle = vi("360 deg")
        feature_input.isSymmetric = False
        if feature_pattern:
            feature_input.patternComputeOption = (
                adsk.fusion.PatternComputeOptions.IdenticalPatternCompute
            )
        feature = self.track(features.add(feature_input), name)
        feature.name = name
        healthy(feature, name)
        return feature

    def perforate(self, component, body, x0, x1):
        self.stage = "Combustor visual perforations"
        sketch = self.sketch_xy(component, "Visual_Perforations")
        start, end = self.cm(x0), self.cm(x1)
        radius = self.cm("combustorHoleDiameter") / 2

        for fraction in (0.25, 0.50, 0.75):
            self.track(
                sketch.sketchCurves.sketchCircles.addByCenterRadius(
                    pt(start + fraction * (end - start), 0), radius
                ),
                "Perforation circle",
            )
        require(sketch.profiles.count == 3, "Expected three perforation profiles.")
        profiles = adsk.core.ObjectCollection.create()
        for profile in items(sketch.profiles):
            require(profiles.add(profile), "Could not collect hole profile.")

        before = body.volume
        cut = self.extrude(
            component, sketch, profiles, "maxDiameter", "Perforation_SeedCut",
            adsk.fusion.ExtentDirections.PositiveExtentDirection,
            participants=[body],
        )
        self.pattern(
            component, cut, "combustorHoleCount",
            "Perforation_CircularPattern", feature_pattern=True,
        )
        require(
            component.bRepBodies.count == 1
            and body.isSolid and 0 < body.volume < before,
            "Perforation pattern did not preserve one perforated shell.",
        )

    def visual_blades(self, component, name, x_expression,
                      r0, r1, handedness, count_name):
        self.stage = name
        coordinates, note = self.blade_polygon(
            r0, r1, handedness, count_name
        )
        sketch = self.sketch_yz(component, name + "_Profile", x_expression)
        profile = self.polygon(sketch, coordinates, name)

        origin = sketch.sketchToModelSpace(pt(0, 0))
        normal = sketch.sketchToModelSpace(pt(0, 0, 1))
        dx = normal.x - origin.x
        require(
            abs(dx) > 0.999
            and abs(normal.y - origin.y) < 1e-8
            and abs(normal.z - origin.z) < 1e-8
            and abs(origin.y) < 1e-8
            and abs(origin.z) < 1e-8
            and math.isclose(
                origin.x, self.cm(x_expression), rel_tol=1e-7, abs_tol=1e-5
            ),
            name + ": invalid axis or offset-plane placement.",
        )
        direction = (
            adsk.fusion.ExtentDirections.PositiveExtentDirection
            if dx > 0 else adsk.fusion.ExtentDirections.NegativeExtentDirection
        )
        feature = self.extrude(
            component, sketch, profile, "p4_turbineBladeDepth",
            name + "_Seed", direction,
        )
        require(feature.bodies.count == 1, name + ": expected one seed body.")
        seed = self.track(feature.bodies.item(0), name + " seed")
        seed.name = name + "_SeedBody"

        # Verify the seed solid volume agrees with the simple polygon prism.
        area = abs(sum(
            coordinates[i][0] * coordinates[(i + 1) % 4][1]
            - coordinates[(i + 1) % 4][0] * coordinates[i][1]
            for i in range(4)
        )) / 2
        require(
            seed.isSolid and math.isclose(
                seed.volume, area * self.cm("p4_turbineBladeDepth"),
                rel_tol=1e-5, abs_tol=1e-7,
            ),
            name + ": unexpected seed geometry.",
        )

        self.pattern(component, seed, count_name, name + "_CircularPattern")
        quantity = self.count(count_name)
        require(
            component.bRepBodies.count == quantity + 1,
            name + ": expected one support and all patterned blades.",
        )
        x0 = self.cm(x_expression)
        x1 = x0 + self.cm("p4_turbineBladeDepth")
        for body in items(component.bRepBodies):
            self.body_records.append((body, x0, x1, self.cm(OUTER_R)))
        self.expected_counts.append((component, quantity + 1))
        self.blade_notes.append(note)
        self.log(note)

    def combustor(self, assembly):
        x0 = "(" + COMB_START + ") + p4_axialGap"
        dome_end = "(" + COMB_START + ") + combustorLength * 0.18"
        x1 = "(" + TURB_START + ") - p4_axialGap"
        radius = "(" + OUTER_R + ") - 1 mm"
        front_radius = "(" + radius + ") * 0.92"

        outer = self.component(assembly, "OuterShell_Perforated")
        shell = self.tube(
            outer, "Combustor_OuterShell", dome_end, x1,
            radius, "(" + radius + ") - combustorShellThickness",
        )
        self.perforate(outer, shell, dome_end, x1)
        self.expected_counts.append((outer, 1))

        inner = self.component(assembly, "Annular_InnerLiner")
        self.tube(
            inner, "Combustor_InnerLiner", dome_end, x1,
            "combustorInnerRadius + combustorShellThickness",
            "combustorInnerRadius",
        )
        self.expected_counts.append((inner, 1))

        dome = self.component(assembly, "Front_DomeTransition")
        front_back = "(" + x0 + ") + combustorShellThickness"
        self.revolve(
            dome, "Combustor_Dome",
            [
                (x0, "combustorInnerRadius"),
                (x0, front_radius),
                (dome_end, radius),
                (dome_end, "(" + radius + ") - combustorShellThickness"),
                (front_back, "(" + front_radius + ") - combustorShellThickness"),
                (front_back, "combustorInnerRadius"),
            ],
            x0, dome_end, radius,
        )
        self.expected_counts.append((dome, 1))

        rear = self.component(assembly, "Rear_TransitionLip")
        self.tube(
            rear, "Combustor_RearLip",
            "(" + x1 + ") - combustorShellThickness * 2", x1,
            "(" + radius + ") - combustorShellThickness",
            "(" + radius + ") - combustorShellThickness * 3",
        )
        self.expected_counts.append((rear, 1))

    def turbine(self, assembly):
        guide = self.component(assembly, "GuideVane_Row")
        guide_x = (
            "(" + TURB_START + ") + turbineLength * 0.24 "
            "- p4_turbineBladeDepth / 2"
        )
        ring_inner = "(" + OUTER_R + ") - p4_supportThickness"
        self.tube(
            guide, "GuideVane_SupportRing",
            guide_x, "(" + guide_x + ") + p4_turbineBladeDepth",
            OUTER_R, ring_inner,
        )

        disk_radius = self.cm("p4_turbineDiskDiameter") / 2
        self.visual_blades(
            guide, "GuideVanes", guide_x,
            disk_radius + self.cm("turbineBladeHeight") * 0.25,
            self.cm(ring_inner) + self.cm("p4_rootOverlap"),
            1, "p4_guideVaneCount",
        )

        rotor = self.component(assembly, "Turbine_Rotor")
        center = "(" + TURB_START + ") + turbineLength * 0.68"
        self.tube(
            rotor, "Turbine_Disk",
            "(" + center + ") - turbineDiskThickness / 2",
            "(" + center + ") + turbineDiskThickness / 2",
            "p4_turbineDiskDiameter / 2", SHAFT_CLEAR_R,
        )
        self.visual_blades(
            rotor, "Turbine_Blades",
            "(" + center + ") - p4_turbineBladeDepth / 2",
            disk_radius - self.cm("p4_rootOverlap"),
            disk_radius + self.cm("turbineBladeHeight"),
            -1, "turbineBladeCount",
        )

    def exhaust(self, assembly):
        start = "(" + EXH_START + ") + p4_axialGap"
        taper_start = "engineLength - nozzleLength"
        end = "engineLength"
        exit_radius = "exhaustExitDiameter / 2"

        duct = self.component(assembly, "Exhaust_Duct")
        self.tube(
            duct, "Exhaust_Duct", start, taper_start,
            OUTER_R, "(" + OUTER_R + ") - p4_exhaustWall",
        )
        self.expected_counts.append((duct, 1))

        nozzle = self.component(assembly, "Tapered_Nozzle")
        self.revolve(
            nozzle, "Nozzle_Shell",
            [
                (taper_start, "(" + OUTER_R + ") - p4_exhaustWall"),
                (taper_start, OUTER_R),
                (end, exit_radius),
                (end, "(" + exit_radius + ") - p4_exhaustWall"),
            ],
            taper_start, end, OUTER_R,
        )
        self.expected_counts.append((nozzle, 1))

        fairing = self.component(assembly, "Hollow_InnerFairing")
        self.revolve(
            fairing, "Inner_Fairing",
            [
                (start, SHAFT_CLEAR_R),
                (start, "maxDiameter * 0.15"),
                (end, "maxDiameter * 0.085"),
                (end, SHAFT_CLEAR_R),
            ],
            start, end, "maxDiameter * 0.15",
        )
        self.expected_counts.append((fairing, 1))

    def validate(self):
        self.stage = "Final geometry validation"
        require(self.design.computeAll(), "Fusion could not recompute the design.")

        for obj, label in self.objects:
            healthy(obj, label)
        for component, expected in self.expected_counts:
            require(
                component.bRepBodies.count == expected,
                component.name + ": unexpected body count.",
            )
        for body, x0, x1, radius in self.body_records:
            valid(body, "Generated body")
            require(body.isSolid and body.volume > 0, body.name + ": invalid solid.")
            bounds = body.boundingBox
            require(
                bounds.minPoint.x >= x0 - 1e-5
                and bounds.maxPoint.x <= x1 + 1e-5,
                body.name + ": axial placement validation failed.",
            )
            require(
                all(abs(coordinate) <= radius + 1e-5 for coordinate in (
                    bounds.minPoint.y, bounds.maxPoint.y,
                    bounds.minPoint.z, bounds.maxPoint.z,
                )),
                body.name + ": radial envelope validation failed.",
            )


def inspect_old_sections(root, targets):
    complete = {}
    incomplete = []

    for component_name, assembly_name in SECTIONS:
        completed_matches = []
        for occurrence in items(targets[component_name].occurrences):
            component = occurrence.component
            if not owned(component):
                require(
                    component.name not in (
                        assembly_name, assembly_name + "_BUILDING"
                    ),
                    "Unowned geometry uses reserved name "
                    + component.name + "; it will not be removed.",
                )
                continue

            require(
                not occurrence.isReferencedComponent
                and root.allOccurrencesByComponent(component).count == 1,
                component.name + ": external/additional instances prevent rebuild.",
            )
            state = component.attributes.itemByName(GROUP, "state")
            state_value = state.value if state is not None else "building"
            require(
                state_value in ("building", "complete"),
                component.name + ": unknown Phase 4 build state.",
            )
            if state_value == "complete":
                completed_matches.append(occurrence)
            else:
                incomplete.append(occurrence)

        require(
            len(completed_matches) <= 1,
            component_name + ": multiple completed Phase 4 subtrees exist.",
        )
        complete[component_name] = (
            completed_matches[0] if completed_matches else None
        )

    return complete, incomplete


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    builder = None
    replacements = []
    committed = []
    cleanup_notes = []
    removed_incomplete = 0

    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        require(design is not None, "Open JX1_Master_Design in the Design workspace.")
        require(
            design.designType == adsk.fusion.DesignTypes.ParametricDesignType,
            "A parametric design with Capture Design History is required.",
        )
        root = valid(design.rootComponent, "Root component")
        builder = Builder(app, design)

        targets = {
            component_name: existing_component(root, component_name)
            for component_name, _ in SECTIONS
        }
        old_sections, incomplete = inspect_old_sections(root, targets)

        builder.parameters()
        builder.preflight()

        builder.stage = "Remove incomplete Phase 4 attempts"
        for occurrence in reversed(incomplete):
            name = occurrence.component.name
            require(occurrence.deleteMe(), "Could not remove incomplete " + name)
            removed_incomplete += 1

        # Completed old sections are retained throughout replacement construction.
        for component_name, assembly_name in SECTIONS:
            builder.stage = "Create " + assembly_name
            occurrence = valid(
                targets[component_name].occurrences.addNewComponent(
                    adsk.core.Matrix3D.create()
                ),
                assembly_name + " replacement",
            )
            record = {
                "name": assembly_name,
                "occurrence": occurrence,
                "old": old_sections[component_name],
                "committed": False,
            }
            replacements.append(record)
            assembly = valid(occurrence.component, assembly_name)

            valid(
                assembly.attributes.add(GROUP, "owner", OWNER),
                "Ownership marker",
            )
            valid(
                assembly.attributes.add(GROUP, "state", "building"),
                "Build-state marker",
            )
            assembly.name = assembly_name + "_BUILDING"

            if component_name == "04_Combustor":
                builder.combustor(assembly)
            elif component_name == "05_Turbine":
                builder.turbine(assembly)
            else:
                builder.exhaust(assembly)

        builder.validate()

        # Independent per-section commits preserve completed work on later failure.
        for record in replacements:
            builder.stage = "Commit " + record["name"]
            assembly = record["occurrence"].component
            assembly.name = record["name"]

            if record["old"] is not None:
                require(
                    record["old"].deleteMe(),
                    "Could not remove old " + record["name"],
                )

            # Mark committed immediately after replacement becomes authoritative.
            record["committed"] = True
            committed.append(record["name"])
            valid(
                assembly.attributes.add(GROUP, "state", "complete"),
                "Completion marker",
            )

        ui.messageBox(
            "Phase 4 complete.\n\n"
            "Combustor: annular walls, dome and patterned perforations.\n"
            "Turbine: separated tapered rotor blades and guide vanes.\n"
            "Exhaust: duct, tapered nozzle and hollow inner fairing.\n\n"
            + "\n".join(builder.blade_notes)
            + "\n\nExisting parameter values were preserved; effective blade "
              "width/sweep were limited where necessary.\n"
              "Phase 1–3 geometry and visibility were preserved.\n\n"
              "Hide 07_OuterCasing to inspect the model.\n"
              "Rerun after changing dimensions or blade counts.\n"
              "Use Cmd+S to save.",
            TITLE,
        )

    except Exception:
        error = traceback.format_exc()

        for record in reversed(replacements):
            if record["committed"]:
                continue
            occurrence = record["occurrence"]
            try:
                if occurrence.isValid and not occurrence.deleteMe():
                    cleanup_notes.append(
                        "Could not remove replacement " + record["name"]
                    )
            except Exception as cleanup_error:
                cleanup_notes.append(
                    record["name"] + " cleanup: " + str(cleanup_error)
                )

        if builder is not None and not committed and not cleanup_notes:
            for parameter in reversed(builder.created_parameters):
                try:
                    if parameter.isValid and not parameter.deleteMe():
                        cleanup_notes.append(
                            "A newly created Phase 4 parameter remains in use."
                        )
                except Exception as cleanup_error:
                    cleanup_notes.append(
                        "Parameter cleanup: " + str(cleanup_error)
                    )

        stage = builder.stage if builder else "Active design validation"
        message = "Phase 4 stopped.\n\nStage: {}\n\n{}".format(stage, error)

        if committed:
            message += (
                "\nAlready committed and retained:\n"
                + "\n".join(committed)
                + "\nUncommitted sections retain their previous completed versions."
            )
        elif not cleanup_notes:
            message += (
                "\nNew replacements were rolled back.\n"
                "Previous completed Phase 4 sections, if present, were retained."
            )

        if removed_incomplete:
            message += (
                "\nPreviously incomplete, marked Phase 4 subtrees removed: "
                + str(removed_incomplete)
            )
        if cleanup_notes:
            message += "\n\nCleanup notes:\n" + "\n".join(cleanup_notes)

        message += "\n\nPhase 1–3 were not edited. No automatic save was performed."
        ui.messageBox(message, TITLE + " — Error")