# JX1 — Parametric Axial Turbojet Engine (Autodesk Fusion API)

> A modular, 6-phase parametric CAD generator for an educational axial-flow jet engine assembly, built with the Autodesk Fusion Python API by **Peregrine Systems**.

<p align="center">
  <img src="docs/images/jx1-cutaway-render.png" alt="JX1 Parametric Axial Turbojet Engine — Cutaway Render" width="100%" />
</p>
<p align="center">
  <em>JX1 Phase 6 Cutaway Render — 4-stage axial compressor, annular combustor liner, turbine stage, exhaust nozzle, and split outer casing.</em>
</p>

---

## Overview

**JX1** programmatically constructs a complete, layered turbojet engine assembly inside Autodesk Fusion from scratch. Every phase validates prerequisite geometry, preserves user-edited parameters, tags its own components for safe rollback/rebuild, and leaves the active document unsaved so you remain in full control.

- **Coordinate Convention:** Engine axis along **`+X`**, inlet at **`X = 0`**
- **Default Envelope:** `450 mm` length × `180 mm` max outer diameter
- **Architecture:** 8 root sub-assemblies (`00_MasterLayout` through `07_OuterCasing`) plus an independent presentation snapshot (`08_JX1_Phase6_Presentation`)

> [!NOTE]
> JX1 is an **educational / conceptual parametric CAD model** designed for architectural layout, cutaway visualization, and CAD automation workflows. Blade profiles, clearances, and bearing-style housings are visual CAD constructions and are **not** aerodynamically or structurally rated for operational engine use.

---

## Build Pipeline (6 Phases)

Run the scripts sequentially inside a saved parametric Autodesk Fusion design named **`JX1_Master_Design`**:

| Phase | Script | Target Component(s) | What It Builds |
| :--- | :--- | :--- | :--- |
| **Phase 1** | `scripts/JX1_Phase1` | `00_MasterLayout` … `07_OuterCasing` | Root component hierarchy, 9 core user parameters, and fully constrained XY reference envelope sketch |
| **Phase 2** | `scripts/JX1_Phase2` | `01_Inlet`, `03_MainShaft`, `07_OuterCasing` | Parametric main shaft, inlet sleeve, and baseline outer casing shell |
| **Phase 3** | `scripts/JX1_Phase3` | `02_Compressor` | 4-stage axial compressor (`Rotor_01`–`Rotor_04` with disks & curved blades, `Stator_01`–`Stator_03` with outer rings & vanes) |
| **Phase 4** | `scripts/JX1_Phase4` | `04_Combustor`, `05_Turbine`, `06_Exhaust` | Annular combustor liner with circular hole arrays, swept/tapered turbine rotor & guide vanes, and converging exhaust nozzle |
| **Phase 5** | `scripts/JX1_Phase5` | `07_OuterCasing/JX1_Phase5` | Split lower/upper outer casing halves (`02_Removable_UpperHalf`), stepped casing profile, bolted joint flanges, recessed access panels, front/rear strutted support frames, and internal transition rings |
| **Phase 6a** | `scripts/JX1_Phase6_Snapshot` | `08_JX1_Phase6_Presentation` | Independent presentation snapshot with custom appearance palette, edge refinements, orthographic camera, and `REBUILD` support |
| **Phase 6b** | `scripts/JX1_Phase6_Presentation` | `08_JX1_Phase6_Presentation` | Non-destructive presentation mode controller (`FULL`, `CUTAWAY`, `INTERNAL`, `EXPLODED`, `RESTORE`) with `REBUILD` disabled |

---

## Core Parametric Dimensions

All section lengths sum to `engineLength` (`60 + 150 + 90 + 55 + 95 = 450 mm`). Subsequent phases add section-specific parameters (`p3_*`, `p4_*`, `p5_*`) while preserving any values you customize.

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `engineLength` | `450 mm` | Total axial engine reference length |
| `maxDiameter` | `180 mm` | Maximum outer reference diameter |
| `shaftDiameter` | `20 mm` | Main shaft diameter |
| `casingThickness` | `3 mm` | Nominal outer casing wall thickness |
| `inletLength` | `60 mm` | Inlet section axial length |
| `compressorLength` | `150 mm` | 4-stage compressor section length |
| `combustorLength` | `90 mm` | Combustor section length |
| `turbineLength` | `55 mm` | Turbine section length |
| `exhaustLength` | `95 mm` | Exhaust nozzle section length |

---

## Installation & Usage in Autodesk Fusion

### 1. Copy the Scripts into Fusion's Scripts Directory

Clone this repository and copy the folders inside `scripts/` to your Autodesk Fusion local scripts folder:

- **macOS:**
  ```
  ~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/Scripts/
  ```
- **Windows:**
  ```
  %APPDATA%\Autodesk\Autodesk Fusion 360\API\Scripts\
  ```

Alternatively, register each script directly in Fusion via **Utilities → Scripts and Add-Ins (`Shift + S`) → Scripts → `+` (Add from my computer)**.

### 2. Create & Save the Master Design

1. Open Autodesk Fusion and create a new **Parametric** design (*Capture Design History* enabled).
2. Save the document with the exact name **`JX1_Master_Design`** (required by Phases 2–6 preflight checks).

### 3. Run Phases 1 → 6 in Order

1. Open **Utilities → Scripts and Add-Ins** (`Shift + S`).
2. Run `JX1_Phase1` through `JX1_Phase5` sequentially.
3. Run `JX1_Phase6_Snapshot` to generate the presentation snapshot (`08_JX1_Phase6_Presentation`).
4. Use `JX1_Phase6_Presentation` anytime afterward to switch showcase modes without rebuilding geometry:
   - **`FULL`** — Full assembled outer casing + internals
   - **`CUTAWAY`** *(default)* — Hides upper casing halves (`07_Upper_*`) to expose internal stages
   - **`INTERNAL`** — Hides both upper and lower casing halves
   - **`EXPLODED`** — Axially separates engine modules and lifts casing halves along `±Z`
   - **`RESTORE`** — Hides the presentation snapshot and restores original Phase 1–5 visibility

> [!TIP]
> After modifying user parameters in Fusion (`Modify → Change Parameters`), re-run the affected phases (`Phase 3`, `Phase 4`, `Phase 5`) to regenerate coordinate-sampled blade profiles and clearances, then run `JX1_Phase6_Snapshot` with `REBUILD` to refresh the presentation snapshot.

---

## Repository Structure

```text
jx1-jet-engine/
├── README.md
├── LICENSE
├── .gitignore
├── docs/
│   └── images/
│       └── jx1-cutaway-render.png
└── scripts/
    ├── JX1_Phase1/
    │   ├── JX1_Phase1.py
    │   └── JX1_Phase1.manifest
    ├── JX1_Phase2/
    │   ├── JX1_Phase2.py
    │   └── JX1_Phase2.manifest
    ├── JX1_Phase3/
    │   ├── JX1_Phase3.py
    │   └── JX1_Phase3.manifest
    ├── JX1_Phase4/
    │   ├── JX1_Phase4.py
    │   └── JX1_Phase4.manifest
    ├── JX1_Phase5/
    │   ├── JX1_Phase5.py
    │   └── JX1_Phase5.manifest
    ├── JX1_Phase6_Snapshot/
    │   ├── JX1_Phase6_Snapshot.py
    │   └── JX1_Phase6_Snapshot.manifest
    └── JX1_Phase6_Presentation/
        ├── JX1_Phase6_Presentation.py
        └── JX1_Phase6_Presentation.manifest
```

---

## License

This project is released under the [MIT License](LICENSE).

---

*Developed by [Peregrine Systems](https://github.com/peregrinesys).*
