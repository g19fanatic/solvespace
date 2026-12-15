# Chamfer & Fillet Subsystem

> **Purpose**: Deep-dive reference for the `CHAMFER` (`5400`) and `FILLET` (`5401`) group types —
> solid-modeling operations that bevel or round edges between planar faces using exact swept
> NURBS Boolean cutter/bead volumes. **Status**: Feature complete (`582 OK / 0 NG`, 18/18 visual
> matrix PASS).
>
> **Cross-references**: [architecture.md](../architecture.md) | [sketch.md](sketch.md) |
> [../code-patterns.md](../code-patterns.md) | [../context-strategy.md](../context-strategy.md)

---

## Overview

Chamfer and fillet are implemented as two `Group::Type` values (`CHAMFER = 5400`, `FILLET = 5401`)
that operate on `SShell` NURBS solid geometry. Leveraging SolveSpace's exact NURBS shell Boolean
engine (including tangent-surface intersection improvements from upstream `solvespace/solvespace`),
both operations share a unified **Exact NURBS Boolean Cutter/Bead Engine** in `src/srf/chamfer.cpp`
(~818 lines).

**Source file**: `src/srf/chamfer.cpp`  
**Core methods**: `SShell::MakeFromChamferOf()`, `SShell::MakeFromFilletOf()` (both delegating to
`BuildEdgeBevelViaBoolean()`)

---

## Architecture: Exact Swept NURBS Boolean Engine

Rather than fragile manual trim-loop splicing across arbitrary corner topologies, each chamfer or
fillet constructs an exact closed NURBS swept tool shell along the target edge and combines it
with the source shell via SolveSpace's exact NURBS Boolean engine:

1. **Face & Edge Resolution**:
   - Locate `surf1` (`predef.entityB`) and `surf2` (`predef.entityC`) in `src` (planar faces).
   - Find the shared `SCurve` between them (also supporting single-edge `predef.entityB`
     selection mode where adjacent faces are resolved automatically).
   - Extract edge endpoints `V1`, `V2`, edge tangent `t`, outward normals `n1`, `n2`, and exact
     inward face tangents `d1`, `d2`.
2. **Convexity & Arbitrary Dihedral Angle Geometry**:
   - Classify the edge via `d1.Dot(n2)`:
     - `d1.Dot(n2) < 0` → **Convex edge** (subtract a closed cutter volume via `MakeFromDifferenceOf`).
     - `d1.Dot(n2) > 0` → **Concave edge** (add a closed bead volume via `MakeFromUnionOf`).
   - Compute exact dihedral half-angle `halfAngle = acos(clamp(d1.Dot(d2), -1, 1)) / 2`:
     - Chamfer setback along each face: `dist` (or exact `r / tan(halfAngle)` for fillet).
     - Rational quadratic NURBS fillet arc weight: `arcWeight = sin(halfAngle)` (exact circular arc
       for any dihedral angle, e.g., 90° box corners and 120° hexagonal prisms).
3. **Blocking-Wall-Aware Overhang**:
   - For convex edges, extend the cutter slightly past free endpoints (`V1`/`V2`) so end-caps
     intersect cleanly without coplanar grazing; clamp overhang to `0` at endpoints bounded by
     internal concave blocking walls (e.g., `DIFF` cutouts or stepped L-brackets).
   - Push the two non-cutting outer cutter walls strictly outside the solid so Boolean faces are
     never coplanar with `surf1`/`surf2`.
   - For concave edges, build a flush additive bead whose walls sit flush on `surf1`/`surf2` and
     whose end-caps match the source solid's end faces.
4. **Exact NURBS Shell Boolean**:
   - Convex: `MakeFromDifferenceOf(src, &toolShell)`
   - Concave: `MakeFromUnionOf(src, &toolShell)`
   - Tag the newly created chamfer/fillet NURBS surface with `g->Remap(Entity::NO_ENTITY, REMAP_CHAMFER_FACE / REMAP_FILLET_FACE)` and group color.
5. **Post-Boolean B-Rep Hygiene (`Step 8`)**:
   - **8a**: Remove orphan `SCurve`s not referenced by any surviving surface trim.
   - **8b**: Reconcile `surfA`/`surfB` pointers off zero-trim phantom surfaces and delete unreferenced
     phantom surfaces (`trim.n == 0`).
   - **8c**: Truncate `SCurve::pts` to active trim spans and deduplicate geometrically identical
     intersection curves (including reversed 2-point straight curves).
   - **8d**: Refit planar chamfer `ctrl` grids to their trimmed bounds for clean triangulation and
     STEP export.
   - **8e**: Tag concave bead end-caps with coplanar source face handles and colors.

This single unified algorithm handles:
- Single edges (convex & concave, chamfer & fillet)
- All 2-edge corner combinations (`CC`, `CF`, `FC`, `FF`, fork/non-fork, asymmetric radii/distances)
- All 3-edge corners (`CCC`, `CCF`, `CFC`, `CFF`, `FCC`, `FCF`, `FFC`, `FFF`, all 117 permutations)
- Closed 4-edge chained top loops (`C-F-C-F`, etc.)
- Boolean `DIFF` cutouts / through-holes
- Arbitrary dihedral angles (e.g., 120° hexagonal prism)
- Zero `FLAG_FLIP_DISPLAY_NORMAL` workarounds required

---

## Group Integration & Entity/Wireframe Sync

- **ASSEMBLE-skip (`src/groupmesh.cpp`)**: `CHAMFER` and `FILLET` groups produce a complete
  replacement solid in `thisShell`, so `GenerateShellAndMesh()` copies `thisShell` directly into
  `runningShell` instead of assembling it onto `prevShell`.
- **Post-Boolean Vertex Sync (`syncGroupPts` in `src/groupmesh.cpp`)**: After the shell Boolean
  completes, `POINT_N_COPY` endpoints of generated chamfer/fillet edge entities are snapped to the
  actual trimmed corner vertices on `thisShell` (preferring points along the original contact lines),
  and chamfer cap `LINE_SEGMENT`s are hidden when the intersection curve is non-linear (e.g., an
  elliptical fillet-chamfer intersection in `FC`/`CF` corners).
- **Ancestor Edge Suppression (`src/group.cpp`)**: Edge-based `CHAMFER` and `FILLET` groups hide
  the consumed sharp edge (`predef.entityB`) and its consumed endpoints so stale wireframe lines do
  not bisect the new bevel/fillet surface.
- **UI & File Format**:
  - `Group::Type::CHAMFER = 5400`, `Group::Type::FILLET = 5401` (`src/sketch.h`)
  - `REMAP_CHAMFER_FACE = 1011`, `REMAP_FILLET_FACE = 1012` (`src/sketch.h`)
  - `Command::GROUP_CHAMFER`, `Command::GROUP_FILLET`, `Edit::CHAMFER_OFFSET`,
    `Edit::FILLET_RADIUS` (`src/ui.h`, `src/group.cpp`, `src/textscreens.cpp`)

---

## Test Suite & Headless VLM Verification Harness

### Unit & Integration Tests (`test/group/chamfer/`)

285 `TEST_CASE`s across 14 modular test files (`582 OK / 0 NG` across the full `solvespace-testsuite`):

| File | Tests | Coverage |
|------|-------|----------|
| `test_basic.cpp` | 17 | Basic chamfer/fillet, mesh, edge cases, face order invariance |
| `test_geometry.cpp` | 9 | Watertightness, curve counts, setback distances |
| `test_geom_verify.cpp` | 7 | Analytic geometric verification |
| `test_surface.cpp` | 5 | NURBS surface validity and face remapping |
| `test_entity.cpp` | 16 | Generated entity handles, hiding, edge selection |
| `test_cap.cpp` | 7 | End-cap normals, backface checks, DIFF through-hole endcaps |
| `test_adjacent.cpp` | 9 | Adjacent face interactions |
| `test_chained.cpp` | 16 | Chained operations, origin-line regressions, `.slvs` fixtures |
| `test_diff.cpp` | 12 | Chamfers/fillets on `DIFF` boolean cutouts |
| `test_doubleop.cpp` | 33 | 2-edge corners (`CC`, `CF`, `FC`, `FF`, fork, asymmetric) |
| `test_endcap.cpp` | 21 | End-cap geometry & normal orientation |
| `test_displaymesh.cpp` | 10 | Display mesh shading & watertightness |
| `test_tripleop.cpp` | 117 | All 3-edge corner combinations (`CCC` through `FFF`) |
| `test_vertex_limit.cpp` | 6 | 3-edge corner topology & watertightness |

### Headless Visual & Geometric Verification (`tools/chamfer_verify/`)

- `tools/chamfer_verify/chamfer_verify.cpp` (CMake target `chamfer-verify`)
- `tools/chamfer_verify/make_sheets.py`
- `tools/chamfer_verify/run_verify.sh`

Renders 18 scenarios (single chamfer/fillet, `CC`/`CF`/`FC`/`FF` double-op corners, asymmetric
corners, `CCC`/`FFF`/`CCF` 3-edge corners, 4-edge chained loop, `DIFF` cutout, concave
fillet/chamfer, 120° hex prism, and `chaining_test.slvs`) into 6-panel contact sheets (`iso_a`,
`iso_b`, `closeup_a`, `closeup_b`, color-coded `diag_norm`, and `diag_wire` defect overlay),
verifies STL + STEP export, and outputs `score.json` + `overview_grid.png`.

Run:
```bash
./tools/chamfer_verify/run_verify.sh /tmp/chamfer_verify_out
```

---

## Build & Test Commands

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DENABLE_TESTS=ON -DENABLE_CLI=ON
cmake --build build -j$(nproc)
./build/bin/solvespace-testsuite
ctest --test-dir build --output-on-failure
```
