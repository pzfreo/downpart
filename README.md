# Downpart

**STEP to Partdown.** Turns a STEP file of a turned part into an editable Partdown file: the
CAD language of Claude's 3D Builds. It is written in Rust, and the same input always gives the
same output. No language model, Python or CAD kernel is involved.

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

Parts that are turned about one axis, anywhere in the file:

- stepped bars, with a groove's two sides sharing one diameter
- bores from either end: through, blind, counterbored, countersunk or with a drilled tip
- chamfers, uneven chamfers, and rounds on the edges and in the corners of steps

Each gets a named feature and a `param` for every size. Other turned shapes, such as tapers,
spheres, round grooves, face grooves and parts on a tilted axis, are drawn as one outline
turned round the axis. That keeps the exact shape, but:

- an outline of straight lines has params for its diameters and lengths, named by number
- **an outline with a curve in it has no params**

`--style features` refuses instead of falling back, and `--style outline` always draws the outline.

It refuses anything that it would get wrong, and says why: cross holes, off-centre holes,
machined flats, sealed hollows, several solids, and parts that aren't turned.

## How it is checked

1. **Always:** a feature plan is redrawn as an outline and compared with the original's. If any
   radius differs by over 0.001 mm, the plan is dropped for an outline.
2. **Optionally:** ShapeKit, the kernel in 3D Builds, builds the file and compares it with the
   STEP. It also changes each param a little and checks that the part still builds.

```sh
downpart --shapekit path/to/artifact-type/cli.mjs screw.step
SHAPEKIT_CLI=path/to/artifact-type/cli.mjs cargo test --release
```

The second needs Node 22 and your own copy of 3D Builds' files. **They are Anthropic's, and are
not part of this project: don't add them to it.** Their command has no stable interface, so a
release may break this check.

The first can't see a mistake in the text that `emit` writes, so run the second after changing it.

## Limits

- Names are by position (`step_3_d`), because a STEP file doesn't say what a part is for.
- A plain cylinder may have been a thread. STEP files often leave threads out.
- Materials, colors and tolerances aren't carried over.
- Partdown has no public specification. This writes `partdown 2`, as of December 2026.

## Layout

| File | |
|---|---|
| `recognised.rs` | what is read from quiddity's document |
| `profile.rs` | the half outline: joining it up, and measuring one against another |
| `plan.rs` | typed features or an outline, with no source text; `--plan` saves it as JSON |
| `emit.rs` | the plan as Partdown |
| `shapekit.rs` | the optional outside check |

Another output language would need only another `emit.rs`.

Apache-2.0, except one test part, `tests/fixtures/thumbwheel_screw.step`, which is under the Open
Community License. See [`tests/fixtures`](tests/fixtures/README.md).
