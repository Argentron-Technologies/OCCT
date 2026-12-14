# MechFaber patches on OCCT

This branch is the OCCT that MechFaber ships: the upstream `V8_0_2` release plus the
commits listed here. Each one is meant to go upstream, and each is dropped here once an
upstream release contains it.

Every fix below was validated by the differential kernel harness (799 adversarial cases
with closed-form volumes): on this set, 791 exact, 8 clean refusals, 0 wrong answers,
0 crashes, against 647 / 48 refused / 96 wrong / 8 crashes on plain `V8_0_2`.

## MechFaber-only

| Commit subject | Why | Upstream |
|---|---|---|
| Modeling Algorithms - Export BRepExtrema_OverlapTool's constructors, LoadTriangleSets and Perform | Public class whose members lack `Standard_EXPORT`; unusable outside OCCT | not filed |
| Data Exchange - Set the Draco mesh point count in RWGltf_CafWriter | Draco compression levels 0-3 and 10 crash (access violation) | not filed |

## Offset and thick solid (TKOffset), cherry-picked from `IR` branches

| Commit subject | Why |
|---|---|
| Offset of fillets meeting at mitres | Shells of boxes rounded on some edges failed or were wrong |
| Offset algorithm reused keeps its last run | A reused `BRepOffset_MakeOffset` carried state from its previous run |
| Face offsets across tangent edges of curved faces | Per-face offsets across tangent edges |
| Thick solid with removed faces tangent to rounds | Inward shell opening next to rounded edges: wrong volume, removed face left behind |
| Thick solid outwards with removed faces tangent to rounds | The same, outwards |
| Face offsets that cannot be honoured are refused | Returns NotDone instead of a wrong solid |
| Find the degenerated pole of a located face in the offset input check | Shelling a moved sphere failed with `BadNormalsOnGeometry` (replaces the earlier MechFaber patch of the same name) |
| Extend or trim the offset at an apex by its geometry, not the offset sign; Offset of an apex meets the axis exactly; Offset meridian of an apex extension built as a circle or a line; Tests - bug8842_4 | Inward shells of revolved profiles with an apex (replace the earlier MechFaber apex patch) |
| Offset of rounds collapsing onto their axis | Fillet radius within ~1e-3 of the wall: invalid shell or `Standard_ConstructionError`; now exact, or refused within 2*tol |
| Offset by intersection of rounds collapsing onto their axis | The same with the Intersection join: `Standard_NoSuchObject` now a refusal |

## Mass properties (TKTopAlgo)

The three `BRepGProp_Gauss` commits are HAND PORTS of `IR` commits `ff5a96a1a`, `d7165b9ec`
and `c9a3a3494` onto 8.0.2's file (IR rewrote the header and uses newer NCollection APIs).
The header and every exported signature are unchanged. Default `VolumeProperties` integrated
B-spline faces across their knots: errors up to 0.86% (non-uniformly scaled cylinder),
0.06% (smooth loft); now within 2e-8 of the adaptive rule.

## Shape healing, STEP and curves

| Commit subject | Why |
|---|---|
| Shape Healing - Cavity touching its solid at its vertices | A STEP solid with a void touching the outer shell read as 2 solids |
| Shape Healing - Apex of a surface of revolution inside its parameter range | STEP round trip of revolved shells with an apex changed the volume |
| Data Exchange - STEP writing of the angles trimming a rectangular trimmed surface | Same family, writer side |
| Modeling Data - Concatenation of curves closing each other keeps their order | `UnifySameDomain` turned the common of two equal spheres into an invalid whole sphere |
| Modeling Algorithms - UnifySameDomain: faces covering a whole torus | `UnifySameDomain` left a torus face with no wires; STEP wrote nothing |

## Fillets (TKFillet, TKGeomAlgo, TKBool), ported from an `IR` fix

| Commit subject | Why |
|---|---|
| Modeling Algorithms - Plate surface with curves that do not project: no surface, no crash | A one-edge fillet ending in a corner whose plate curves do not project on any initial surface crashed the process (access violation in `GeomPlate_MakeApprox`); it now fails as not done. Same guard in `BRepFill_Filling`. The fillet itself still is not built there. |

Known OCCT bugs not fixed here yet:
- Thick solid, Intersection join, a round whose offset radius is about 1e-3 (fillet r = 2.499,
  wall 2.5, top open): returns an INVALID shell. The Arc join (the default) is exact.
- A fillet radius exactly equal to the wall thickness is refused, not built.

## Keeping it current

- Pull requests target upstream `IR`, per `.github/CONTRIBUTING.md`. A fix is
  developed there first, then cherry-picked here with `git cherry-pick -x`.
- On each upstream release (`V8_0_3`, ...), make a branch from the new tag and
  cherry-pick the commits above that the release does not already contain. Keep this
  table in step, and keep the old branch for the builds that used it.
- On a cherry-pick from `IR`, the GTest files conflict: `IR` has tests the release
  doesn't. Keep the release's file, add only the commit's new tests and the headers
  they need.
- MechFaber pins the exact commit as the `Desktop/native/OCCT` submodule; the
  OpenCascade.NET build in `Desktop/native/OpenCascade.NET` builds from it, and the
  desktop's Python runtime ships the same build's libraries inside its OCP wheel.
