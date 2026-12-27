# Downpart

**STEP to Partdown.** Turns STEP files into editable Partdown files: the CAD language of
Claude's 3D Builds. It is written in Rust, and the same input always gives the same output. No
language model, Python or CAD kernel is involved.

Downpart is an independent project, not affiliated with Anthropic.

```sh
cargo install --path .
downpart screw.step           # writes screw.part
downpart -d out parts/*.step  # many at once
```

[Quiddity](https://github.com/pzfreo/quiddity) reads the STEP file and finds the features. This
tool plans how to draw them, checks the plan, and writes it.

```text
STEP ──► recognised ──► plan ──► check ──► emit ──► Partdown
         (quiddity)     typed sizes        named steps and params
```

## What it converts

**Turned parts**, anywhere in the file: stepped bars, bores from either end, chamfers and rounds.
Tapers, spheres and round grooves are drawn as one outline turned round the axis.

**Prismatic parts** along x, y or z: plates, brackets, extrusions, blocks, and bars with flats,
slots and keyways cut into them.

- Outlines that stay the same along the axis become extrudes and cuts, and are named as a
  `rect`, `circle` or `slot` where they are one.
- Holes in any direction are drilled, with their counterbores, countersinks and drill points.
  Equal holes on one face share a line, as a `grid` or a `ring` where they form one.
- Chamfers and rounds on the edges of a face are features too.
- A box can have all its edges rounded, a curved side and a domed end, even where they leave
  none of the box's own faces.
- Channels with rounded corners may cross under a plate, or on top of it.
- Openings, raised keys and bosses on other sides are cut and extruded from those sides.
- Ball pockets, and balls on stems, are turned about their own axes. Sloping ribs are cut.

**A part that lies at an angle** is drawn square to the axes, so that it can be edited, with an
`.asm` that puts it back where it was. The corners of nuts and the tips of sprocket teeth are
trimmed to a turned shape.

**Folded sheet metal** becomes flat panels and the bends between them, at any angle.
It has one thickness, and the bends follow when a panel moves.

[`docs/partdown.md`](docs/partdown.md) describes the Partdown that it writes, with examples to build.

**Files of several solids** give a part for each, and a `.asm` that holds them in place.

It refuses anything that it would get wrong, and says why. On 58 real files (gramil, and the
NIST, FreeCAD, text-to-cad and build123d parts in
[dw-examples](https://github.com/pzfreo/dw-examples)), 46 convert whole. Seven of the 15
NIST test parts do so far. On 197 files from 12
other MIT and Apache-2.0 projects on GitHub, 130 converted whole at first sight, and 134 do now.
Many of those are simple test shapes. Every part of one solid that is
converted, from either set, matches in ShapeKit.

What stops the rest is mostly:

- rounds and drafts where several directions meet, as on a casting
- free-form faces and modelled threads
- drafted or lofted sides

[brep-conformance](https://github.com/springcraft-ai/brep-conformance) is harder, since it is made
to try geometry kernels. Of the 4,324 solids that springrep 2.6.1 makes for its version 3.1.1, 3,195
(74%) convert. Of 200 of those picked at random, 197 match in ShapeKit, one has a round that
ShapeKit can't build, and two are of several solids, which that check doesn't take.

## How it is checked

1. **Always:** a turned plan is redrawn as an outline and compared with the original's, to 0.001 mm.
   A prismatic plan is asked whether it has material at several thousand points, close to both sides
   of every face and all through the part, and must agree with the original at each. The few points
   beside a corner where two treated edges meet are left out.
2. **Optionally:** ShapeKit, the kernel in 3D Builds, builds the file and compares it with the
   STEP. It also changes each param a little and checks that the part still builds.
3. **Optionally:** [PartUp](https://github.com/pzfreo/partup), an independent local Partdown
   compiler, builds the file and compares it with the STEP via `partup diff --json`, with no
   proprietary files needed.

```sh
downpart --shapekit path/to/artifact-type/cli.mjs screw.step
SHAPEKIT_CLI=path/to/artifact-type/cli.mjs cargo test --release

downpart --partup path/to/partup screw.step
PARTUP_CLI=path/to/partup cargo test --release
python3 tools/partup_corpus.py --source reference
python3 tools/partup_corpus.py --source public-audit --limit 150
python3 tools/partup_corpus.py --source conformance --sample-per-family 1
```

The second needs Node 22 and your own copy of 3D Builds' files. **They are Anthropic's, and are
not part of this project: don't add them to it.** Their command has no stable interface, so a
release may break this check. It isn't run on assemblies.

The first can't see a mistake in the text that is written, so run the second after changing that.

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
| `profile.rs` | the half outline of a turned part |
| `solid.rs` | the faces along an axis, unrolled and sliced |
| `flat.rs` | flat outlines of lines and arcs |
| `curve.rs` | outlines that are splines |
| `plan.rs` | the plan for a turned part, and the choice between plans |
| `block.rs` | the plan for a prismatic part, and its check |
| `emit.rs`, `emit_block.rs` | the plans as Partdown |
| `shapekit.rs`, `partup.rs` | the optional outside checks |

The plans hold typed sizes and no source text (`--plan` saves them as JSON), so another output
language would need only its own `emit`.

Apache-2.0, except the test parts from gramil, which are under the Open Community License. See [`tests/fixtures`](tests/fixtures/README.md).
