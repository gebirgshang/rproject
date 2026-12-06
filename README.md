# RC-00 v2 · Reductor cilindric cu o treaptă

Single-stage helical gear reducer, version 2: the assembly drawing and an LOD 400 3D model rebuilt from the
project calculation (Organe de Mașini).

**[Open the 3D viewer](viewer/)** — orbit, explode, section with hatching, run the gears, bill of materials,
dimensions, renders gallery. Single HTML file with the model embedded; three.js loads from a CDN, so it needs internet.

![Isometric](v2/renders/01_izometric.png)

## Design data

| | |
|---|---|
| Power, speeds | P = 11 kW, n1 = 458 rpm, n2 = 145 rpm |
| Torques | T1 = 229,2 N·m, T2 = 721,35 N·m |
| Ratio | u = 3,15 (real z2/z1 = 70/22 = 3,18) |
| Centre distance | aw = 140 mm |
| Gearing | mn = 3 mm, z1/z2 = 22/70, β = 10°, xn1 = +0,24, xn2 = −0,2842 |
| Face widths | b1 = 44 mm, b2 = 42 mm |
| Diameters | d 67,02 / 213,24 · da 74,46 / 217,54 · df 60,96 / 204,04 mm |
| Bearings | 30206 / 30208, X mounting |
| Material | 18CrNi20 / 17MnCr10 case-hardened gears, Fc 200 housing |

Shafts, bearings, caps, seals and keys follow the original assembly drawing. The housing is resized
around the aw = 140 gear pair (10 mm tip clearance to the walls, Ø122 / Ø152 bearing caps, 8 × M12 joint bolts).
The mesh of the profile-shifted gears was checked numerically over a full pitch: no interference.

## Contents

| Path | What |
|---|---|
| [viewer/index.html](viewer/index.html) | three.js viewer (v2) |
| [v2/v2_robert.dwg](v2/v2_robert.dwg) | assembly drawing, A0, 1:1 — front elevation + plan section, hatches, dimensions |
| [v2/model/](v2/model/) | `reductor_RC-00_v2.glb` (Draco), `_nodraco.glb`, `.blend` |
| [v2/renders/](v2/renders/) | 10 Blender Cycles renders (iso, perspective, interior, exploded, ortho views, grille detail) |
| [v2/projectroberts.pdf](v2/projectroberts.pdf), `v2/*.jpeg` | source calculation |
| [src/](src/) | build scripts |

## Rebuild

```powershell
# 3D model + renders (Blender 5.x)
blender -b --factory-startup --python src/build_reductor.py -- v2 --v2 --render
# drawing: views generated from the same parameters, drawn by the AutoCAD core console
powershell -ExecutionPolicy Bypass -File src/build_v2_dwg.ps1
# viewer
python src/build_viewer.py
```

All dimensions come from one parameter file, [src/design.py](src/design.py), so the drawing and the model stay in step.
