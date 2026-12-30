# Downpart

**STEP to Partdown.** Turns STEP files into editable Partdown files: the CAD language of
Claude's 3D Builds. It is written in Rust, and the same input always gives the same output. No
language model, Python or CAD kernel is involved.

Downpart is an independent project, not affiliated with Anthropic.

## Install & usage

Download a prebuilt binary from [GitHub Releases](https://github.com/pzfreo/downpart/releases),
or build from source (requires Rust 1.97+):

```sh
cargo install --path .
downpart screw.step           # writes screw.part
downpart -d out parts/*.step  # many at once
downpart -o - plate.step      # print to stdout
```

[Quiddity](https://github.com/pzfreo/quiddity) reads the STEP file and finds the features. This
tool plans how to draw them, checks the plan, and writes it.

```text
STEP ──► recognised ──► plan ──► check ──► emit ──► Partdown
         (quiddity)     typed sizes        named steps and params
```

### Example output

Running `downpart -o - tests/fixtures/plate.step` produces:

```partdown
partdown 2
part "Plate" {
  // Converted from plate.step by downpart 0.1.1, from features found by quiddity 0.7.4.

  param base_x: length = 80 "Base size along x"
  param base_y: length = 50 "Base size along y"
  param base_corner: length = 6 "Base corner radius"
  param base_z: length = 10 "Base thickness"
  param slot_width: length = 6 "Slot width"
  param pocket_x: length = 20 "Pocket size along x"
  param pocket_y: length = 8 "Pocket size along y"
  param pocket_z: length = 3 "Pocket depth"
  param chamfers_size: length = 1 "Chamfers size"
  param holes_d: length = 5.5 "Holes diameter"
  param holes_across_step: length = 60 "Holes across spacing"
  param holes_up_step: length = 32 "Holes up spacing"
  param holes_cbore_d: length = 9.5 "Holes counterbore diameter"
  param holes_cbore_depth: length = 4 "Holes counterbore depth"

  let base_lo = 0
  let base_hi = base_lo + base_z
  sketch base_plan on xy(base_lo) { outline = rect(base_x, base_y, corner: base_corner) }
  base = extrude(base_plan, base_z)

  sketch slot_plan on xy(base_hi) { outline = slot(from: [-9, 0], to: [9, 0], width: slot_width) }
  slot = cut(slot_plan)

  sketch pocket_plan on xy(base_hi) { outline = rect(pocket_x, pocket_y, center: [0, 15]) }
  pocket = cut(pocket_plan, depth: pocket_z)

  chamfers = chamfer(edges(base.end, base.sides), chamfers_size)

  holes = hole(base.end, at: grid(center: [0, 0], count: [2, 2], step: [holes_across_step, holes_up_step]), d: holes_d, counterbore_d: holes_cbore_d, counterbore_depth: holes_cbore_depth)
}
```

## What it converts

**Turned parts**, anywhere in the file: stepped bars, bores from either end, chamfers and rounds.
Tapers, spheres, cones and round grooves are drawn as one outline turned round the axis, and
stepped or hollow revolved stock can carry prismatic cuts, bosses and holes.

**Prismatic parts** along x, y or z: plates, brackets, extrusions, blocks, and bars with flats,
slots and keyways cut into them.

- Outlines that stay the same along the axis become extrudes and cuts (including hollow prisms
  with inner voids), and are recognized as `rect` (axis-aligned or rotated), `circle`, `slot`,
  `ellipse`, `ngon`, or periodic radial patterns (`circle ± spin(...)`) where they fit.
- Overlapping axial slabs are factored into a continuous base prism plus small additive tabs or
  subtractive notch cuts, and congruent extrudes or cuts fold into `repeat(...)` and `spin(...)`
  patterns.
- Holes in any direction are drilled, with their counterbores, countersinks and drill points.
  Equal holes on one face share a line, as a `row`, `grid`, or `ring` where they form one.
- Chamfers and rounds on the edges of a face are features too.
- A box can have all its edges rounded, a curved side, a domed end, or multi-axis orthographic
  polygon trims (`cut(..., outside: true)`), even where they leave none of the box's own faces.
- Channels with rounded corners may cross under a plate, or on top of it.
- Openings, raised keys, hollow bosses and perpendicular extrudes on other sides are cut and
  extruded from those sides.
- Bodies, bosses and pockets with draft are extruded or cut with it (`draft: 1`), and the round or even
  chamfer where they end is a feature. All the walls of each must lean at one angle.
- Small moulded bodies with one ball rolled round their corners are two such halves with one fillet each,
  and the upright band between them trims both.
- A part whose regions run along different axes, such as a connector with bent leads, is split into
  extrudes along each of them when nothing else explains it. This is written as many pieces, so it
  is harder to edit than the other plans.
- Stacked planar polygonal lofts, flat-sided tapered cuts, ball pockets, balls on stems, and sloping ribs are recovered.

**Bent tubes**: solid rods and hollow pipes following 3D straight-and-bend centerlines become
`tube(along: ..., d: ..., bend: ..., wall: ...)`, either standalone or combined with prismatic
fittings, or with the turned body or tip that their ends run into.

**Mouldings**: one section carried round square, mitred corners, as in a picture frame or a
housing whose walls have rounds or slopes, becomes `sweep(SKETCH, along: [...])`. Its pads, notches and
holes are features of their own.

**A part that lies at an angle** is drawn square to the axes, so that it can be edited, with an
`.asm` that puts it back where it was. The corners of nuts and the tips of sprocket teeth are
trimmed to a turned shape.

**A slope or a flat that is square to no axis** is cut on a frame of its own. Where one took a whole
side off, the part is drawn with that side and the slope is cut last.

**Folded sheet metal** becomes flat panels and the bends between them, at any angle.
It has one thickness, and the bends follow when a panel moves.

[`docs/partdown.md`](docs/partdown.md) describes the Partdown that it writes, with examples to build.

**Files of several solids** give a part for each, and a `.asm` that holds them in place.

## Coverage & round-trip verification

Downpart refuses anything that it would get wrong, and says why. Across four open PartUp
round-trip corpora (compiled to STEP by [PartUp](https://github.com/pzfreo/partup), converted back
to Partdown by Downpart, recompiled and geometrically compared via `partup diff --json`):

| Corpus | Converted | Round-trip match | Geometric diffs |
|---|---:|---:|---:|
| PartUp reference & examples | 113 / 128 (88.3%) | 113 / 113 (100.0%) | 0 |
| Public open-source Partdown designs (150-part sample) | 138 / 149 (92.6%) | 138 / 138 (100.0%) | 0 |
| Kelva BMS full repository | 105 / 114 (92.1%) | 105 / 105 (100.0%) | 0 |
| `partdown-conformance` (1 per family) | 252 / 349 (72.2%) | 252 / 252 (100.0%) | 0 |

On 58 real STEP files (gramil, and the NIST, FreeCAD, text-to-cad and build123d parts in
[dw-examples](https://github.com/pzfreo/dw-examples)), 46 converted whole with 0.1.0. On 197 files from 12
other MIT and Apache-2.0 projects on GitHub, 152 convert whole. PartUp can rebuild all but one of
those 152, and each one that it rebuilds matches.

What stops the rest is mostly:

- rounds and drafts where several directions meet, as on a casting
- free-form faces, and threads that something else cuts across or that fade out in other ways than
  a tool drawing away
- dense triangulated meshes (rejected immediately as non-feature B-reps)
- general curved lofts and sweeps

## How it is checked

1. **Always:** a turned plan is redrawn as an outline and compared with the original's, to 0.001 mm.
   A prismatic plan is asked whether it has material at several thousand points, close to both sides
   of every face and all through the part, and must agree with the original at each. Then lines are
   run through and beside every face and edge of both, and must meet material over the same
   stretches. A difference has to be more than 0.0001 mm deep to count. Beside a free-form wall,
   which the plan follows with short lines, it has to be more than 0.0002 mm on a small part and up
   to 0.004 mm on one over 130 mm. There are only so many lines, so this is a close check and not a
   proof. The few points beside a corner where two treated edges meet are left out. A plan with an
   outline that crosses or touches itself is refused.
2. **Optionally:** [PartUp](https://github.com/pzfreo/partup), an independent local Partdown
   compiler, builds the file and compares it with the STEP via `partup diff --json`, with no
   proprietary files needed.
3. **Optionally:** ShapeKit, the kernel in 3D Builds, builds the file and compares it with the
   STEP. It also changes each param a little and checks that the part still builds.

```sh
downpart --partup path/to/partup screw.step
PARTUP_CLI=path/to/partup cargo test --release
python3 tools/partup_corpus.py --source reference
python3 tools/partup_corpus.py --source public-audit --limit 150
python3 tools/partup_corpus.py --source conformance --sample-per-family 1

downpart --shapekit path/to/artifact-type/cli.mjs screw.step
SHAPEKIT_CLI=path/to/artifact-type/cli.mjs cargo test --release
```

The third needs Node 22 and your own copy of 3D Builds' files. **They are Anthropic's, and are
not part of this project: don't add them to it.** Their command has no stable interface, so a
release may break this check. It isn't run on assemblies.

The first can't see a mistake in the text that is written, so run `--partup` or `--shapekit` after
changing the emitter.

## Limits

- Names are by position or shape (`step_3_d`, `slot_width`), because a STEP file doesn't say what
  a part is for.
- Only named shapes have params. The corners of any other outline are plain numbers, as are the
  places of holes and cuts, so they don't move when a size changes.
- An outline with a curve in it, turned round an axis, has no params.
- A spline is written through a few points of the original's curve, to 0.001 mm. Where it bends
  sharply, a round along it may be out by a few hundredths.
- A plain cylinder may have been a thread. STEP files often leave threads out.
- Materials, colors and tolerances aren't carried over.
- Partdown has no public specification. This writes `partdown 2`, as of December 2026.

## Layout

| File | |
|---|---|
| `recognised.rs` | what is read from quiddity's document |
| `plain.rs` | planes, cylinders, circles and the like that a file stores as splines |
| `lean.rs`, `deep.rs` | sides that a leaning flat or a full-depth round left no wall of |
| `upright.rs` | orienting angled parts square to the axes |
| `profile.rs` | the half outline of a turned part |
| `solid.rs` | the faces along an axis, unrolled and sliced |
| `flat.rs` | flat outlines of lines, arcs, named primitives, and radial patterns |
| `curve.rs` | outlines that are splines |
| `plan.rs` | the plan for a turned part, and the choice between plans |
| `block/` | the plan for a prismatic part, slab factoring, and the check at points and along lines, a file for each job |
| `boxed.rs` | rounded boxes, domes, curved sides, and orthographic trims |
| `loft.rs` | stacked planar polygonal lofts |
| `draft.rs` | bodies, bosses and pockets whose walls lean at one angle |
| `tube.rs` | bent solid and hollow 3D tubes |
| `moulding.rs` | sections carried round mitred corners |
| `thread.rs` | modelled threads, taken off before the rest is planned and cut again at the end |
| `turned.rs` | revolved stock and turned features inside prismatic parts |
| `sheet.rs` | folded sheet-metal panels and bends |
| `emit.rs`, `emit_block/`, `emit_sheet.rs`, `emit_thread.rs` | the plans as Partdown |
| `partup.rs`, `shapekit.rs` | the optional outside checks |

The plans hold typed sizes and no source text (`--plan` saves them as JSON), so another output
language would need only its own `emit`.

Apache-2.0, except the test parts from gramil, which are under the Open Community License. See [`tests/fixtures`](tests/fixtures/README.md).
