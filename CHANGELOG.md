# Downpart releases

## 0.1.3

More parts convert, and some files that came out wrong without a warning are now refused. Of the same 869 real
STEP files, 523 now convert whole, up from 491. Every newly converted one that PartUp can rebuild matches.

- **Copies of a shape are no longer left out.** A STEP file can place a copy with `MAPPED_ITEM`, which isn't read yet, and the copy went missing without a word. Such a file is now refused, unless the copy is its only solid and isn't moved.
- **Files with several length units** are read in one of them, so a 4 mm pin could come out at 4 inches. A solid in another unit is now refused, and so is an offset in one.
- **Rounds and bevels on parts that run in several directions**, or that slots and other edges cut short, are taken off before the part is planned and put back as `fillet` and `chamfer`.
- **Tilted walls beside an inside corner**, and hollow corners where two of them meet, are cut on a frame of their own or as `cut(loft: [...])`.
- Both halves of an edge that a very narrow slit parts get their round or bevel. Only one did.
- The check along lines looks a second time at rings, tubes, rounded boxes and edges at an angle.
- `DOWNPART_WHY=1` prints why each way of planning a part was refused.

## 0.1.2

More parts convert, and a typical file takes about a fifth less work. Of 869 more real STEP files, 491 now
convert whole, up from 402. Every newly converted one that PartUp can read and rebuild matches.

- **Parts whose regions run along different axes**, such as connectors with bent leads and brackets, are split at their own faces into extrudes along each axis when nothing else explains them. Flats where bevels meet at a corner are cut on a frame of their own. The result can be many pieces, so it is harder to edit than other plans.
- **Moulded bodies with one ball rolled round every corner** become two drafted halves with one fillet each, trimmed by the upright band between them.
- **Bent leads that end in a turned body or tip** convert.
- **A bore with a round at its mouth or step** is cut, and the holes beside it are still drilled.
- **Shapes that come to a point**, such as ogives, lenses and crowned ends, convert when they are cut by slots, flats and holes.
- An uneven chamfer round a bore names the floor that it is measured on.
- Three crashes are fixed: on a curve that shrinks to a point, on an empty outline and on a very low wall.
- **Large files take less time.** While it looks for a plan, Downpart asks again only at the points that a new or longer cut can change, and finds sooner which extrudes and cuts a point is in. The checks, and what is written, are the same as before.
- **A shape that a large file has several times is planned once.** Every face, edge and corner of a copy must be where the first one's is, to a millionth of a millimetre. Each copy still has a part of its own, and the `.asm` holds it in place.
- **Uneven chamfers on several bodies** are written as a chamfer for each face that they are measured from. PartUp couldn't read them as one.

## 0.1.1

More parts convert, and the check that every plan must pass is stronger. Of 197 real STEP files from
12 open projects, 152 now convert whole, up from 134. Every one that PartUp can rebuild matches.

### New shapes

- **Modelled threads**: a groove swept along a helix, outside or in a hole, right- or left-handed, with or without a run-out, is written as `cut(..., along: helix(...))`.
- **Mouldings**: one section carried round square, mitred corners becomes `sweep(..., along: [...])`, with its pads, notches and holes.
- **Draft**: bodies, bosses and pockets whose walls all lean at one angle become `extrude(..., draft: ANGLE)` and `cut(..., draft: ANGLE)`, with the round or even chamfer where they end, even where a cut or a rib has taken a corner.
- **Tapered cuts**: a flat-sided cut whose sides lean and meet in mitres, such as a chamfer that stops short of its edge's ends or a drafted pocket, becomes `cut(loft: [...])`.
- **Slopes and flats that are square to no axis** are cut on a frame of their own.
- Planes, cylinders, circles and the like that a file stores as splines are read as what they are.
- A channel that joins two openings, with no wall of its own at either end, is closed straight across.
- A window that reaches down into the rounds at the foot of a wall is cut after them, and so is a pocket that reaches into a rounded rim.
- Partial-arc rims, grooves, open cylinder cuts and side ribs convert in more places ([#27](https://github.com/pzfreo/downpart/pull/27)).

### A stronger check

- Plans are checked along lines beside every face and edge as well as at points, so a feature too small for the points can't be lost.
- An outline that crosses or touches itself is refused.
- Some parts that 0.1.0 converted are refused now. Many of those had come out wrong, but a few were right.
- A part with many rounded edges can take several times as long as before to check.

### Wrong shapes fixed

- A chamfer or round on an edge that a channel, notch or gap crosses could run on into places that the original leaves sharp.
- A small notch in the corner of a chamfered end had its own edges chamfered too.

### Smaller changes

- A through hole that is countersunk where it comes out is drilled from that end.
- A bevel round a curved opening is measured evenly, and an uneven chamfer on a side of the body names its face.
- A block's edges are treated before a boss is put on it.
- Hole depths, and the angles of countersinks and drill points, are those of the file and not rounded to 0.01.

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
