# -*- coding: utf-8 -*-
"""
JX1 — Phase 1
Autodesk Fusion içinde Scripts and Add-Ins üzerinden çalıştırılır.

Aktif tasarımı kullanır; yeni belge açmaz ve otomatik kayıt yapmaz.
Motor ekseni +X yönündedir.
Reference envelope, XY düzleminde uzunluk × çap boyutlarında
bir construction rectangle'dır; katı gövde oluşturulmaz.

Mevcut user parameter değerleri korunur.
Yeniden çalıştırmada mevcut component'ler ve tamamlanmış layout kullanılır.
"""

import traceback

import adsk.core
import adsk.fusion


COMPONENT_NAMES = (
    "00_MasterLayout",
    "01_Inlet",
    "02_Compressor",
    "03_MainShaft",
    "04_Combustor",
    "05_Turbine",
    "06_Exhaust",
    "07_OuterCasing",
)

PARAMETERS = (
    ("engineLength", "450 mm", "Toplam referans uzunluğu"),
    ("maxDiameter", "180 mm", "Maksimum referans çapı"),
    ("shaftDiameter", "20 mm", "Referans mil çapı"),
    ("casingThickness", "3 mm", "Referans gövde kalınlığı"),
    ("inletLength", "60 mm", "Giriş bölümü referans uzunluğu"),
    ("compressorLength", "150 mm", "Kompresör bölümü referans uzunluğu"),
    ("combustorLength", "90 mm", "Yanma odası bölümü referans uzunluğu"),
    ("turbineLength", "55 mm", "Türbin bölümü referans uzunluğu"),
    ("exhaustLength", "95 mm", "Çıkış bölümü referans uzunluğu"),
)

LAYOUT_NAME = "JX1_Phase1_ReferenceLayout"
ATTRIBUTE_GROUP = "JX1_Phase1"
OWNER_KEY = "layoutOwner"
OWNER_VALUE = "reference_layout_v1"
STATE_KEY = "buildState"


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def checked(obj, label):
    require(obj is not None, "{} oluşturulamadı.".format(label))
    require(obj.isValid, "{} geçerli değil.".format(label))
    return obj


def check_health(obj, label):
    checked(obj, label)
    if hasattr(obj, "healthState"):
        require(
            obj.healthState
            == adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState,
            "{}: {}".format(label, obj.errorOrWarningMessage),
        )


def named_occurrences(root, name):
    return [
        root.occurrences.item(i)
        for i in range(root.occurrences.count)
        if root.occurrences.item(i).component.name == name
    ]


def named_sketches(component, name):
    return [
        component.sketches.item(i)
        for i in range(component.sketches.count)
        if component.sketches.item(i).name == name
    ]


def validate_layout(sketch):
    check_health(sketch, "Master layout")
    require(sketch.isFullyConstrained, "Master layout tam kısıtlı değil.")
    require(
        sketch.sketchCurves.count == 5,
        "Master layout değişmiş: bir eksen ve dört envelope çizgisi bekleniyor.",
    )
    for i in range(sketch.sketchCurves.sketchLines.count):
        line = checked(sketch.sketchCurves.sketchLines.item(i), "Layout çizgisi")
        require(line.isConstruction, "Layout çizgileri construction olmalıdır.")

    require(
        sketch.sketchDimensions.count == 3,
        "Master layout değişmiş: üç parametrik ölçü bekleniyor.",
    )
    expressions = sorted(
        sketch.sketchDimensions.item(i).parameter.expression.strip()
        for i in range(sketch.sketchDimensions.count)
    )
    require(
        expressions == ["engineLength", "engineLength", "maxDiameter"],
        "Master layout ölçülerinin parameter bağlantıları değişmiş.",
    )


def create_layout(component, design):
    sketch = checked(
        component.sketches.add(component.xYConstructionPlane),
        "Master layout eskizi",
    )
    sketch.name = LAYOUT_NAME

    # Sahiplik işareti yalnızca bu scriptin oluşturduğu eskize eklenir.
    checked(
        sketch.attributes.add(ATTRIBUTE_GROUP, OWNER_KEY, OWNER_VALUE),
        "Layout sahiplik işareti",
    )
    checked(
        sketch.attributes.add(ATTRIBUTE_GROUP, STATE_KEY, "building"),
        "Layout durum işareti",
    )

    # Fusion API uzunlukları dahili olarak santimetre cinsinden döndürür.
    length = design.userParameters.itemByName("engineLength").value
    diameter = design.userParameters.itemByName("maxDiameter").value
    half_diameter = diameter / 2.0

    point = adsk.core.Point3D.create
    lines = sketch.sketchCurves.sketchLines
    constraints = sketch.geometricConstraints
    dimensions = sketch.sketchDimensions

    # Eksen: başlangıcı eskiz orijininde, yönü +X.
    axis = checked(
        lines.addByTwoPoints(sketch.originPoint, point(length, 0, 0)),
        "Motor ekseni",
    )
    axis.isConstruction = True
    checked(constraints.addHorizontal(axis), "Eksen yataylık kısıtı")

    axis_dimension = checked(
        dimensions.addDistanceDimension(
            axis.startSketchPoint,
            axis.endSketchPoint,
            adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
            point(length / 2.0, -diameter * 0.75, 0),
        ),
        "Eksen uzunluk ölçüsü",
    )
    axis_dimension.parameter.expression = "engineLength"

    # Envelope: X = 0...engineLength, Y = ±maxDiameter/2.
    # Ortak SketchPoint kullanımı köşelerin birbirine bağlı kalmasını sağlar.
    bottom = checked(
        lines.addByTwoPoints(
            point(0, -half_diameter, 0),
            point(length, -half_diameter, 0),
        ),
        "Envelope alt çizgisi",
    )
    right = checked(
        lines.addByTwoPoints(
            bottom.endSketchPoint, point(length, half_diameter, 0)
        ),
        "Envelope sağ çizgisi",
    )
    top = checked(
        lines.addByTwoPoints(
            right.endSketchPoint, point(0, half_diameter, 0)
        ),
        "Envelope üst çizgisi",
    )
    left = checked(
        lines.addByTwoPoints(top.endSketchPoint, bottom.startSketchPoint),
        "Envelope sol çizgisi",
    )

    for line in (bottom, right, top, left):
        line.isConstruction = True

    for line in (bottom, top):
        checked(constraints.addHorizontal(line), "Envelope yataylık kısıtı")
    for line in (left, right):
        checked(constraints.addVertical(line), "Envelope dikeylik kısıtı")

    # Sol kenarın orta noktası orijinde: envelope eksene göre merkezlenir.
    checked(
        constraints.addMidPoint(sketch.originPoint, left),
        "Envelope merkezleme kısıtı",
    )

    width_dimension = checked(
        dimensions.addDistanceDimension(
            bottom.startSketchPoint,
            bottom.endSketchPoint,
            adsk.fusion.DimensionOrientations.HorizontalDimensionOrientation,
            point(length / 2.0, -diameter, 0),
        ),
        "Envelope uzunluk ölçüsü",
    )
    width_dimension.parameter.expression = "engineLength"

    height_dimension = checked(
        dimensions.addDistanceDimension(
            left.startSketchPoint,
            left.endSketchPoint,
            adsk.fusion.DimensionOrientations.VerticalDimensionOrientation,
            point(-diameter * 0.3, 0, 0),
        ),
        "Envelope çap ölçüsü",
    )
    height_dimension.parameter.expression = "maxDiameter"

    require(design.computeAll(), "Layout yeniden hesaplanamadı.")
    validate_layout(sketch)
    checked(
        sketch.attributes.add(ATTRIBUTE_GROUP, STATE_KEY, "complete"),
        "Layout tamamlanma işareti",
    )
    return sketch


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    stage = "Aktif tasarım kontrolü"

    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        require(design is not None, "Önce JX1_Master_Design tasarımını açın.")
        checked(design, "Aktif tasarım")
        require(
            design.designType == adsk.fusion.DesignTypes.ParametricDesignType,
            "Parametrik tasarım gerekli. Capture Design History seçeneğini "
            "etkinleştirip scripti yeniden çalıştırın.",
        )
        root = checked(design.rootComponent, "Kök component")

        # Ön kontrol: belirsiz isimleri veya kullanıcıya ait eskizi değiştirme.
        stage = "İsim çakışması kontrolü"
        existing_components = {}
        for name in COMPONENT_NAMES:
            matches = named_occurrences(root, name)
            require(
                len(matches) <= 1,
                "Kökte birden fazla '{}' component'i var.".format(name),
            )
            if matches:
                existing_components[name] = checked(
                    matches[0].component, name
                )

        for name, _, _ in PARAMETERS:
            existing = design.userParameters.itemByName(name)
            if existing is None:
                require(
                    design.allParameters.itemByName(name) is None,
                    "'{}' adı başka bir model parametresi tarafından "
                    "kullanılıyor.".format(name),
                )
            else:
                checked(existing, name)
                require(existing.value > 0, "'{}' pozitif olmalıdır.".format(name))
                require(
                    design.unitsManager.isValidExpression(name, "mm"),
                    "'{}' bir uzunluk parametresi olmalıdır.".format(name),
                )

        existing_layout = None
        if "00_MasterLayout" in existing_components:
            matches = named_sketches(
                existing_components["00_MasterLayout"], LAYOUT_NAME
            )
            require(len(matches) <= 1, "Birden fazla master layout eskizi var.")
            if matches:
                existing_layout = matches[0]
                owner = existing_layout.attributes.itemByName(
                    ATTRIBUTE_GROUP, OWNER_KEY
                )
                require(
                    owner is not None and owner.value == OWNER_VALUE,
                    "Aynı isimli eskiz bu script tarafından oluşturulmamış. "
                    "Mevcut eskiz korunarak işlem durduruldu.",
                )

        stage = "User parameter oluşturma"
        for name, expression, comment in PARAMETERS:
            if design.userParameters.itemByName(name) is None:
                checked(
                    design.userParameters.add(
                        name,
                        adsk.core.ValueInput.createByString(expression),
                        "mm",
                        "Eğitim amaçlı CAD referansı. " + comment,
                    ),
                    name,
                )

        stage = "Component ağacı oluşturma"
        components = dict(existing_components)
        for name in COMPONENT_NAMES:
            if name not in components:
                occurrence = checked(
                    root.occurrences.addNewComponent(adsk.core.Matrix3D.create()),
                    name + " occurrence",
                )
                component = checked(occurrence.component, name)
                component.name = name
                components[name] = component

            require(
                len(named_occurrences(root, name)) == 1,
                "'{}' component doğrulaması başarısız.".format(name),
            )

        stage = "Master layout oluşturma"
        if existing_layout is not None:
            state = existing_layout.attributes.itemByName(
                ATTRIBUTE_GROUP, STATE_KEY
            )
            if state is None or state.value != "complete":
                # Önceki başarısız çalışmadan kalan, scriptin kendi eskizi.
                require(
                    existing_layout.deleteMe(),
                    "Yarım kalan layout kaldırılamadı.",
                )
                existing_layout = None

        if existing_layout is None:
            existing_layout = create_layout(components["00_MasterLayout"], design)

        stage = "Son doğrulama"
        require(design.computeAll(), "Tasarım yeniden hesaplanamadı.")
        validate_layout(existing_layout)

        for name in COMPONENT_NAMES:
            checked(components[name], name)
        for name, _, _ in PARAMETERS:
            checked(design.userParameters.itemByName(name), name)

        existing_layout.isVisible = True
        app.activeViewport.refresh()

        ui.messageBox(
            "JX1 Phase 1 tamamlandı.\n\n"
            "• 8 component doğrulandı.\n"
            "• 9 user parameter doğrulandı.\n"
            "• +X motor ekseni ve parametrik reference envelope hazır.\n"
            "• Mevcut parametre değerleri korundu.\n\n"
            "Yalnızca referans CAD geometrisi oluşturuldu.\n"
            "Değişiklikleri kaydetmek için Cmd+S kullanın.",
            "JX1 — Phase 1",
        )

    except Exception:
        ui.messageBox(
            "Phase 1 durduruldu.\n\n"
            "Aşama: {}\n\n{}\n"
            "Tamamlanan işlemler tasarımda kalmış olabilir. "
            "Script otomatik kayıt yapmadı.".format(
                stage, traceback.format_exc()
            ),
            "JX1 — Phase 1 Hatası",
        )