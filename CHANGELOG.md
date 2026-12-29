# Downpart releases

## 0.1.0

Initial public release of Downpart — a deterministic Rust STEP-to-Partdown 2 converter built on `quiddity 0.7.4`.

### Planners & feature coverage

- **Turned & prismatic core**: converts turned shafts/bores/grooves, prismatic plates/brackets/blocks with holes (`row`, `grid`, `ring`), counterbores, countersinks, drill points, fillets, chamfers, rounded/domed boxes, folded sheet metal, spline outlines, angled parts (squared with `.asm`), and multi-solid assemblies.
- **Bent tubes**: plans and emits 3D straight-and-bend solid rods and hollow pipes (`tube(along: ..., d: ..., bend: ..., wall: ...)`) standalone and combined with prismatic fittings ([#7](https://github.com/pzfreo/downpart/pull/7), [#18](https://github.com/pzfreo/downpart/pull/18)).
- **Stacked planar lofts & multi-axis trims**: recovers stacked planar polygonal lofts (`loft(...)`) and multi-axis orthographic polygon trims (`cut(..., outside: true)`) ([#10](https://github.com/pzfreo/downpart/pull/10), [#15](https://github.com/pzfreo/downpart/pull/15)).
- **Revolved stock & hollow prisms**: supports revolved stock with prismatic cuts/bosses, stepped cylinder+cone and hollow-ring revolved features, hollow prisms (`Prism::voids`) for annular bosses and groove cuts, cone bosses, and cutaway V-wedges ([#12](https://github.com/pzfreo/downpart/pull/12), [#16](https://github.com/pzfreo/downpart/pull/16), [#17](https://github.com/pzfreo/downpart/pull/17)).
- **Perpendicular side extrudes & edge handling**: recovers perpendicular-axis side extrudes, cap bosses, disconnected side-feature islands, rim-piercing and post-edge bosses, planar slope cuts across curved walls, cap-checked concave fillets, and guards against tangent multi-radius edge conflicts, untreated tangent edge chaining, and thin-wall cut loosening ([#4](https://github.com/pzfreo/downpart/pull/4), [#6](https://github.com/pzfreo/downpart/pull/6), [#9](https://github.com/pzfreo/downpart/pull/9), [#11](https://github.com/pzfreo/downpart/pull/11), [#13](https://github.com/pzfreo/downpart/pull/13), [#14](https://github.com/pzfreo/downpart/pull/14), [#19](https://github.com/pzfreo/downpart/pull/19), [#20](https://github.com/pzfreo/downpart/pull/20)).
- **Fast mesh rejection**: lazily initializes checkers and uprights and fast-rejects dense triangulated meshes as non-feature B-reps ([#5](https://github.com/pzfreo/downpart/pull/5)).

### Output readability & idiomatic Partdown

- **Named shapes**: recognizes native `ellipse(...)`, regular polygons `ngon(...)`, rotated rectangles `rect(..., turn: ...)`, and periodic radial outlines `circle(...) ± spin(...)` ([#8](https://github.com/pzfreo/downpart/pull/8), [#23](https://github.com/pzfreo/downpart/pull/23), [#24](https://github.com/pzfreo/downpart/pull/24)).
- **Pattern folding & axial slab de-slicing**: folds congruent translated/rotated extrudes and cuts into `repeat(...)` and `spin(...)`, and factors overlapping axial slabs into a continuous base prism plus small additive tabs or subtractive notch cuts ([#22](https://github.com/pzfreo/downpart/pull/22), [#25](https://github.com/pzfreo/downpart/pull/25)).
- **Clean formatting & precision**: prunes unused `let` bindings, wraps long paths/polygons/edge calls, emits `row(...)` for collinear holes, snaps buried cut/boss ends to clean coordinates, snaps `edges(near:)` points onto emitted geometry and spline knots, and uses uniform precision in curved paths ([#2](https://github.com/pzfreo/downpart/pull/2), [#3](https://github.com/pzfreo/downpart/pull/3), [#21](https://github.com/pzfreo/downpart/pull/21)).

### Verification

- Added local `--partup` / `PARTUP_CLI` geometric round-trip verification (`partup diff --json`) and `tools/partup_corpus.py` benchmark harness ([#1](https://github.com/pzfreo/downpart/pull/1)).
- Verified across four open corpora (568 unique converted parts across 601 corpus runs: 567 `rt_match`, 0 geometric diffs; 1 180-solid assembly hits PartUp's assembly size limit).
