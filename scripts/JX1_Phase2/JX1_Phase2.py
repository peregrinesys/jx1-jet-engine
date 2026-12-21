# -*- coding: utf-8 -*-
"""
JX1_Phase2.py
Run inside Autodesk Fusion using Scripts and Add-Ins.

Uses the active JX1_Master_Design and existing Phase 1 components/parameters.
Engine axis: +X.

Geometry:
    Main shaft:   X = 0.05 * engineLength ... 0.95 * engineLength
    Inlet sleeve: X = 0 ... inletLength
    Outer casing:X = inletLength ... engineLength

All geometry is parametric. No operational/performance geometry is created.
The script does not automatically save the design.

Construction planes:
    Created with createInput(), setByOffset(), and add().
    Validated using object validity, feature health, and resulting body bounds.
    No construction-plane definition cast is used.

Reruns:
    Completed parts are validated and reused.
    Incomplete/unmanaged geometry is not duplicated or overwritten.
    On creation failure, only objects created by that part's current attempt
    are removed in reverse order. Previously completed parts are preserved.
"""

import math
import traceback

import adsk.core
import adsk.fusion


GROUP = "JX1_Phase2"
STATE_KEY = "geometryState"
COMPLETE = "complete_v1"
BUILDING = "building_v1"

REQUIRED_PARAMETERS = (
    "engineLength",
    "maxDiameter",
    "shaftDiameter",
    "casingThickness",
    "inletLength",
    "compressorLength",
    "combustorLength",
    "turbineLength",
    "exhaustLength",
)

PARTS = (
    {
        "component": "03_MainShaft",
        "prefix": "JX1_P2_Shaft",
        "outer": "shaftDiameter",
        "inner": None,
        "start": "engineLength * 0.05",
        "length": "engineLength * 0.90",
    },
    {
        "component": "01_Inlet",
        "prefix": "JX1_P2_Inlet",
        "outer": "maxDiameter",
        "inner": "maxDiameter - 2 * casingThickness",
        "start": None,
        "length": "inletLength",
    },
    {
        "component": "07_OuterCasing",
        "prefix": "JX1_P2_Casing",
        "outer": "maxDiameter",
        "inner": "maxDiameter - 2 * casingThickness",
        "start": "inletLength",
        "length": "engineLength - inletLength",
    },
)


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def valid(obj, label):
    require(obj is not None, "{}: API returned None.".format(label))
    require(obj.isValid, "{}: invalid API object.".format(label))
    return obj


def healthy(obj, label):
    valid(obj, label)
    if hasattr(obj, "healthState"):
        require(
            obj.healthState
            == adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState,
            "{}: {}".format(label, obj.errorOrWarningMessage),
        )


def expression(text):
    return adsk.core.ValueInput.createByString(text)


def normalize(text):
    return "".join(text.split())


def named_items(collection, name):
    return [
        collection.item(i)
        for i in range(collection.count)
        if collection.item(i).name == name
    ]


def unique_item(collection, name):
    matches = named_items(collection, name)
    require(len(matches) == 1, "Expected exactly one '{}'.".format(name))
    return valid(matches[0], name)


def evaluate(design, text):
    """Evaluate a length expression; returned values are internal centimeters."""
    manager = design.unitsManager
    require(
        manager.isValidExpression(text, "mm"),
        "Invalid length expression: {}".format(text),
    )
    result = manager.evaluateExpression(text, "mm")
    require(math.isfinite(result), "Non-finite value: {}".format(text))
    return result


def find_component(root, name):
    matches = [
        root.occurrences.item(i)
        for i in range(root.occurrences.count)
        if root.occurrences.item(i).component.name == name
    ]
    require(
        len(matches) == 1,
        "Expected one existing root-level component named '{}'; found {}."
        .format(name, len(matches)),
    )

    occurrence = valid(matches[0], name + " occurrence")
    require(
        not occurrence.isReferencedComponent,
        "'{}' must be a local, editable component.".format(name),
    )

    # Phase 1 created these components at the root origin.
    # Reject moved components rather than silently using a different axis.
    transform = occurrence.transform2
    for row in range(4):
        for column in range(4):
            expected = 1.0 if row == column else 0.0
            require(
                math.isclose(
                    transform.getCell(row, column),
                    expected,
                    rel_tol=0.0,
                    abs_tol=1e-8,
                ),
                "'{}' has been moved or rotated relative to the root. "
                "Restore its Phase 1 placement before running.".format(name),
            )

    return valid(occurrence.component, name)


def add_circle(sketch, design, diameter_expression, index):
    radius = evaluate(design, diameter_expression) / 2.0
    circle = valid(
        sketch.sketchCurves.sketchCircles.addByCenterRadius(
            adsk.core.Point3D.create(0, 0, 0), radius
        ),
        "Profile circle",
    )

    # Avoid adding a redundant center constraint when Fusion already applied it.
    if not circle.centerSketchPoint.isFullyConstrained:
        valid(
            sketch.geometricConstraints.addCoincident(
                circle.centerSketchPoint, sketch.originPoint
            ),
            "Circle center constraint",
        )

    dimension = valid(
        sketch.sketchDimensions.addDiameterDimension(
            circle,
            adsk.core.Point3D.create(
                radius * 1.3, radius * (0.5 + index), 0
            ),
        ),
        "Diameter dimension",
    )
    dimension.parameter.expression = diameter_expression
    return circle


def validate_part(component, part, design):
    prefix = part["prefix"]

    sketch = unique_item(component.sketches, prefix + "_Profile")
    feature = unique_item(
        component.features.extrudeFeatures, prefix + "_Extrude"
    )
    healthy(sketch, sketch.name)
    healthy(feature, feature.name)

    if part["start"] is not None:
        plane = unique_item(
            component.constructionPlanes, prefix + "_Plane"
        )
        healthy(plane, plane.name)

        # Intentionally do not inspect or cast plane.definition.
        # setByOffset() establishes the parameter-driven offset during creation.
        # The resulting sketch/body placement is verified geometrically below.

    expected_dimensions = [part["outer"]]
    if part["inner"] is not None:
        expected_dimensions.append(part["inner"])

    require(
        sketch.isFullyConstrained,
        prefix + ": sketch is not fully constrained.",
    )
    require(
        sketch.sketchCurves.count == len(expected_dimensions)
        and sketch.sketchCurves.sketchCircles.count == len(expected_dimensions),
        prefix + ": profile geometry has changed.",
    )
    require(
        sketch.sketchDimensions.count == len(expected_dimensions),
        prefix + ": unexpected sketch dimension count.",
    )

    actual_expressions = sorted(
        normalize(sketch.sketchDimensions.item(i).parameter.expression)
        for i in range(sketch.sketchDimensions.count)
    )
    require(
        actual_expressions == sorted(map(normalize, expected_dimensions)),
        prefix + ": diameter parameter expressions have changed.",
    )

    extent = adsk.fusion.DistanceExtentDefinition.cast(feature.extentOne)
    require(extent is not None, prefix + ": distance extrusion required.")
    require(
        normalize(extent.distance.expression) == normalize(part["length"]),
        prefix + ": extrusion parameter expression has changed.",
    )
    require(feature.bodies.count == 1, prefix + ": expected one feature body.")

    body = valid(feature.bodies.item(0), prefix + " body")
    require(
        body.name == prefix + "_Body",
        prefix + ": managed body was renamed.",
    )
    require(body.isSolid, prefix + ": resulting body is not solid.")

    outer_radius = evaluate(design, part["outer"]) / 2.0
    inner_radius = (
        evaluate(design, part["inner"]) / 2.0
        if part["inner"] is not None else 0.0
    )
    start = evaluate(design, part["start"]) if part["start"] else 0.0
    length = evaluate(design, part["length"])

    # Verify the sketch's actual location without inspecting plane definitions.
    sketch_origin = sketch.sketchToModelSpace(
        adsk.core.Point3D.create(0, 0, 0)
    )
    for actual, expected in (
        (sketch_origin.x, start),
        (sketch_origin.y, 0.0),
        (sketch_origin.z, 0.0),
    ):
        require(
            math.isclose(actual, expected, rel_tol=1e-6, abs_tol=1e-5),
            prefix + ": sketch support position does not match the expected offset.",
        )

    expected_volume = math.pi * (
        outer_radius ** 2 - inner_radius ** 2
    ) * length
    require(
        math.isclose(
            body.volume, expected_volume, rel_tol=1e-5, abs_tol=1e-6
        ),
        prefix + ": volume differs from the expected parametric geometry.",
    )

    # Verify +X extent and centering on the engine axis.
    bounds = body.boundingBox
    checks = (
        (bounds.minPoint.x, start),
        (bounds.maxPoint.x, start + length),
        (bounds.minPoint.y, -outer_radius),
        (bounds.maxPoint.y, outer_radius),
        (bounds.minPoint.z, -outer_radius),
        (bounds.maxPoint.z, outer_radius),
    )
    for actual, expected in checks:
        require(
            math.isclose(actual, expected, rel_tol=1e-6, abs_tol=1e-5),
            prefix + ": body position or dimensions do not match the engine axis.",
        )

    return body


def build_part(component, part, design):
    """Build one part and roll back only this attempt if creation fails."""
    prefix = part["prefix"]
    created = []
    marker = valid(
        component.attributes.add(GROUP, STATE_KEY, BUILDING),
        prefix + " build marker",
    )

    try:
        support = valid(
            component.yZConstructionPlane, prefix + " base YZ plane"
        )

        if part["start"] is not None:
            # Supported Fusion offset-plane creation pattern.
            # YZ is used because the project's engine axis is +X.
            planes = component.constructionPlanes
            plane_input = planes.createInput()
            require(plane_input is not None, prefix + ": plane input failed.")

            offset = expression(part["start"])
            require(
                plane_input.setByOffset(support, offset),
                prefix + ": offset plane setup failed.",
            )

            support = valid(planes.add(plane_input), prefix + " offset plane")
            created.append(support)
            support.name = prefix + "_Plane"
            healthy(support, support.name)

        sketch = valid(component.sketches.add(support), prefix + " sketch")
        created.append(sketch)
        sketch.name = prefix + "_Profile"

        add_circle(sketch, design, part["outer"], 0)
        if part["inner"] is not None:
            add_circle(sketch, design, part["inner"], 1)

        require(design.computeAll(), prefix + ": sketch computation failed.")
        healthy(sketch, sketch.name)
        require(
            sketch.isFullyConstrained,
            prefix + ": profile is underconstrained.",
        )

        is_ring = part["inner"] is not None
        require(
            sketch.profiles.count == (2 if is_ring else 1),
            prefix + ": unexpected profile count.",
        )

        # Select the annulus by loop count, not by profile index.
        candidates = [
            sketch.profiles.item(i)
            for i in range(sketch.profiles.count)
            if sketch.profiles.item(i).profileLoops.count
            == (2 if is_ring else 1)
        ]
        require(
            len(candidates) == 1,
            prefix + ": ambiguous extrusion profile.",
        )

        feature_input = component.features.extrudeFeatures.createInput(
            candidates[0],
            adsk.fusion.FeatureOperations.NewBodyFeatureOperation,
        )
        require(
            feature_input is not None,
            prefix + ": extrusion input failed.",
        )

        distance = adsk.fusion.DistanceExtentDefinition.create(
            expression(part["length"])
        )
        require(distance is not None, prefix + ": extrusion distance failed.")

        # Determine the extrusion direction from the actual sketch orientation.
        origin = sketch.sketchToModelSpace(
            adsk.core.Point3D.create(0, 0, 0)
        )
        normal_point = sketch.sketchToModelSpace(
            adsk.core.Point3D.create(0, 0, 1)
        )
        normal = origin.vectorTo(normal_point)
        require(
            abs(normal.x) > 0.999
            and abs(normal.y) < 1e-8
            and abs(normal.z) < 1e-8,
            prefix + ": sketch plane is not normal to the engine axis.",
        )

        direction = (
            adsk.fusion.ExtentDirections.PositiveExtentDirection
            if normal.x > 0
            else adsk.fusion.ExtentDirections.NegativeExtentDirection
        )
        require(
            feature_input.setOneSideExtent(distance, direction),
            prefix + ": extrusion extent setup failed.",
        )

        feature = valid(
            component.features.extrudeFeatures.add(feature_input),
            prefix + " extrusion",
        )
        created.append(feature)
        feature.name = prefix + "_Extrude"

        require(
            feature.bodies.count == 1,
            prefix + ": expected one new body.",
        )
        feature.bodies.item(0).name = prefix + "_Body"

        require(design.computeAll(), prefix + ": final computation failed.")
        validate_part(component, part, design)

        sketch.isVisible = False
        if part["start"] is not None:
            support.isLightBulbOn = False

        marker.value = COMPLETE

    except Exception:
        original_error = traceback.format_exc()
        cleanup_errors = []

        # Delete extrusion first, then sketch, then the optional offset plane.
        # Never delete pre-existing geometry or Phase 1 objects.
        for obj in reversed(created):
            try:
                if obj.isValid and not obj.deleteMe():
                    cleanup_errors.append("An object could not be removed.")
            except Exception as cleanup_error:
                cleanup_errors.append(str(cleanup_error))

        # Keep the incomplete marker if any geometry could not be removed.
        if not cleanup_errors:
            try:
                if marker.isValid and not marker.deleteMe():
                    cleanup_errors.append("Build marker could not be removed.")
            except Exception as cleanup_error:
                cleanup_errors.append(str(cleanup_error))

        if cleanup_errors:
            cleanup_message = (
                "\nCleanup was incomplete. Inspect this component before retrying:\n"
                + "\n".join(cleanup_errors)
            )
        else:
            cleanup_message = (
                "\nThis part's newly created geometry was removed safely."
            )

        raise RuntimeError(original_error + cleanup_message)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    stage = "Active design validation"

    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        require(
            design is not None,
            "Open JX1_Master_Design in the Design workspace.",
        )
        valid(design, "Active design")
        require(
            design.designType
            == adsk.fusion.DesignTypes.ParametricDesignType,
            "Phase 2 requires a parametric design with "
            "Capture Design History enabled.",
        )
        root = valid(design.rootComponent, "Root component")

        stage = "Existing parameter validation"
        for name in REQUIRED_PARAMETERS:
            parameter = valid(design.userParameters.itemByName(name), name)
            require(
                design.unitsManager.isValidExpression(name, "mm"),
                "'{}' must be a length parameter.".format(name),
            )
            require(
                math.isfinite(parameter.value) and parameter.value > 0,
                "'{}' must be finite and positive.".format(name),
            )

        require(
            evaluate(design, "inletLength")
            < evaluate(design, "engineLength"),
            "inletLength must be smaller than engineLength.",
        )
        require(
            evaluate(design, "maxDiameter - 2 * casingThickness")
            > evaluate(design, "shaftDiameter"),
            "The inlet/casing inside diameter must be larger than shaftDiameter.",
        )

        stage = "Component and rerun preflight"
        components = {}
        completed = {}

        require(
            design.computeAll(),
            "The active design could not be recomputed.",
        )

        # Preflight every target before creating any geometry.
        for part in PARTS:
            component = find_component(root, part["component"])
            components[part["component"]] = component

            marker = component.attributes.itemByName(GROUP, STATE_KEY)
            completed[part["component"]] = marker is not None

            if marker is not None:
                require(
                    marker.value == COMPLETE,
                    "'{}' contains an incomplete or unsupported Phase 2 build. "
                    "Inspect it before retrying; no duplicate geometry was created."
                    .format(part["component"]),
                )
                validate_part(component, part, design)
            else:
                prefix = part["prefix"]
                for collection, name in (
                    (component.sketches, prefix + "_Profile"),
                    (component.constructionPlanes, prefix + "_Plane"),
                    (
                        component.features.extrudeFeatures,
                        prefix + "_Extrude",
                    ),
                    (component.bRepBodies, prefix + "_Body"),
                ):
                    require(
                        not named_items(collection, name),
                        "'{}' already exists without its Phase 2 ownership "
                        "marker. It will not be overwritten.".format(name),
                    )

                require(
                    component.bRepBodies.count == 0,
                    "'{}' already contains unmanaged bodies. Creation stopped "
                    "to avoid overlapping or duplicate geometry."
                    .format(part["component"]),
                )

        created_count = 0
        reused_count = 0

        for part in PARTS:
            stage = part["component"]
            component = components[part["component"]]

            if completed[part["component"]]:
                reused_count += 1
            else:
                build_part(component, part, design)
                created_count += 1

        stage = "Final validation"
        require(design.computeAll(), "Final design computation failed.")

        for part in PARTS:
            validate_part(components[part["component"]], part, design)

        app.activeViewport.refresh()
        ui.messageBox(
            "JX1 Phase 2 complete.\n\n"
            "Created: {} part(s)\n"
            "Reused and validated: {} part(s)\n\n"
            "Main shaft, inlet sleeve, and outer casing are parameter-driven.\n"
            "Engine axis: +X.\n"
            "Existing Phase 1 components and parameters were preserved.\n\n"
            "The design has not been saved automatically. Use Cmd+S to save."
            .format(created_count, reused_count),
            "JX1 — Phase 2",
        )

    except Exception:
        ui.messageBox(
            "Phase 2 stopped.\n\n"
            "Stage: {}\n\n{}\n"
            "Previously completed parts are retained. "
            "No automatic save was performed."
            .format(stage, traceback.format_exc()),
            "JX1 — Phase 2 Error",
        )