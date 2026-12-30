# Partdown syntax

A reference for the Partdown that downpart writes, and enough around it to edit the result by hand.

Partdown is the text format of Anthropic's 3D Builds. **This is an unofficial description**, written
from files that build and from what they build into. It covers part of the language. Where it and
3D Builds disagree, 3D Builds is right.

**How to read it.** Every entry has the same fields: *form*, *arguments*, *example* and *notes*. A `✔`
in the title means that downpart writes it. Without one, it's here because it helps when editing.
Each example is a whole file, and the line under it says what ShapeKit builds from it. The tests
check both (see [Keeping this true](#keeping-this-true)).

| | |
|---|---|
| [1. Files](#1-files) | header, comments, names |
| [2. Values](#2-values) | numbers, points, `param`, `let` |
| [3. Sketches](#3-sketches) | planes, `rect`, `circle`, `slot`, `polygon`, `path` |
| [4. Features](#4-features) | `extrude`, `cut`, `revolve`, `loft`, `tube`, `sweep`, `hole`, `fillet`, `chamfer` |
| [5. References](#5-references) | faces, edges, frames |
| [6. Patterns](#6-patterns) | `grid`, `ring`, `row` |
| [7. Assemblies](#7-assemblies) | `use`, `joint` |
| [8. Grammar](#8-grammar) | EBNF |
| [9. Pitfalls](#9-pitfalls) | what most often goes wrong |

## 1. Files

### Part file ✔

- **Form:** `partdown 2`, then `part "Title" { … }`, in a file named `NAME.part`.
- **Notes:**
  - One statement on a line. A statement may run on over several lines inside brackets.
  - `//` starts a comment.
  - Statements run from top to bottom, and each feature changes the solid that is there so far.
  - A name is lower-case letters, digits and underscores. It's defined once, above its first use.

```partdown block.part
partdown 2
part "Smallest useful part" {
  param width: length = 40 "Width"

  sketch plan on xy(0) { outline = rect(width, 20) }
  body = extrude(plan, 10)
}
```
<!-- builds: 1 body, 8000 mm3 -->
Builds 1 body of 8000 mm³.

## 2. Values

| Kind | Written | Notes |
|---|---|---|
| Length | `12.5` | in mm, with no unit |
| Angle | `30 deg` | the unit is required, except as the value of a `param`, whose kind says it |
| Whole number | `4` | for counts |
| Point | `[x, y]` or `[x, y, z]` | two numbers on a sketch or a face, three in the part |
| Formula | `width / 2 - 3` | `+ - * / ( )`, `pi`, and functions such as `sqrt`, `sin`, `min`, `max` |

### `param` ✔

- **Form:** `param NAME: KIND = VALUE [in LOW..HIGH] ["Label"]`
- **Arguments:** `KIND` is `length`, `angle`, `count`, `ratio` or another kind of quantity. The range and
  the label may be left out.
- **Notes:** a param is what a user is meant to change. downpart gives no ranges, since a STEP file has none.

### `let` ✔

- **Form:** `let NAME = FORMULA`
- **Notes:** for anything that follows from params. downpart uses it for the height where each feature
  ends, so that whatever stands on it moves with it.

```partdown values.part
partdown 2
part "Params and formulas" {
  param width: length = 40 in 20..80 "Width"
  param thickness: length = 6 "Thickness"
  param slope: angle = 45 "Slope of the wedge"

  let half = width / 2
  let rise = half * tan(slope)
  sketch side on xz(0) { wedge = polygon([[0, 0], [half, 0], [half, rise]]) }
  body = extrude(side, thickness)
}
```
<!-- builds: 1 body, 1200 mm3 -->
Builds 1 body of 1200 mm³.

## 3. Sketches

### `sketch` ✔

- **Form:** `sketch NAME on PLANE { SHAPE_NAME = SHAPE }`
- **Arguments:** `PLANE` is one of the planes below, a flat face such as `body.top`, or a frame.
- **Notes:** a sketch may have several shapes. `a + b` joins two, `a - b` cuts one from the other, and
  `a & b` keeps their overlap.

| Plane | x runs along | y runs along | An extrude goes toward | It lies at |
|---|---|---|---|---|
| `xy(d)` | +X | +Y | +Z | z = d |
| `xz(d)` | +X | +Z | **−Y** | **y = −d** |
| `yz(d)` | +Y | +Z | +X | x = d |

`xz` is the odd one. Its distance and its direction are both the reverse of the Y axis.

### Shapes ✔

| Form | Named arguments |
|---|---|
| `rect(WIDTH, HEIGHT)` | `center:`, `turn:`, `corner:` a radius |
| `circle(d: D)` or `circle(r: R)` | `center:` |
| `ellipse(WIDTH, HEIGHT)` | `center:` (full diameters along the sketch's axes) |
| `ngon(N, across: W)` | `center:`, `turn:`, `corner:` a radius (`across:` is twice the apothem) |
| `turn(SHAPE, ANGLE)` | rotates a sketch shape about the sketch origin |
| `move(SHAPE, by: [DX, DY])` | shifts a sketch shape in the sketch plane |
| `repeat(SHAPE, at: PATTERN)` | copies a sketch shape at each point of a pattern (`row`, `grid`, `ring`, or list) |
| `spin(SHAPE, count: N)` | copies a sketch shape evenly `N` times around the sketch origin |
| `slot(from: P, to: P, width: W)` | the ends are round, and `from` and `to` are their centres |
| `polygon([P, P, P, …])` | `corner:` |
| `path(START, PIECE, PIECE, …)` | closes by itself |
| `spline([P, P, P, …])` | a smooth closed curve through 3 to 256 points; don't repeat the first |

Pieces of a `path`:

| Piece | Goes to `P` |
|---|---|
| `line(P)` | straight |
| `arc(P, center: C, way: ccw)` | round `C`, counterclockwise, or `cw` for clockwise |
| `arc(P, radius: R, way: ccw)` | by the shorter arc of that radius |
| `arc(P, through: Q)` | by way of `Q` |
| `spline([P, P, …])` | smoothly through each point, to the last |

downpart always writes `center:`, which has only one reading.

Space a spline's points evenly where you can. The curve wavers slightly where long gaps meet
short ones, too little to see, but enough to spoil a round along its edge.

```partdown shapes.part
partdown 2
part "One of each shape" {
  sketch plate_plan on xy(0) { outline = rect(100, 40, center: [50, 0], corner: 5) }
  plate = extrude(plate_plan, 4)

  sketch round_plan on xy(4) { outline = circle(d: 10, center: [15, 0]) }
  round_post = extrude(round_plan, 6)

  sketch slot_plan on xy(4) { outline = slot(from: [35, -8], to: [35, 8], width: 8) }
  slot_post = extrude(slot_plan, 6)

  sketch triangle_plan on xy(4) { outline = polygon([[50, -10], [65, -10], [50, 10]]) }
  triangle_post = extrude(triangle_plan, 6)

  sketch arch_plan on xy(4) { outline = path([75, -10], line([91, -10]), line([91, 2]), arc([75, 2], center: [83, 2], way: ccw)) }
  arch_post = extrude(arch_plan, 6)

  sketch egg_plan on xy(4) { outline = spline([[30, 12], [25, 17], [20, 12], [25, 5]]) }
  egg_post = extrude(egg_plan, 6)
}
```
<!-- builds: 1 body, 20660 mm3 -->
Builds 1 body of 20660 mm³.

```partdown ellipses.part
partdown 2
part "Ellipses" {
  sketch base_plan on xy(0) { outline = ellipse(30, 18) }
  base = extrude(base_plan, 4)

  sketch boss_plan on xy(4) { outline = move(turn(ellipse(16, 8), 30 deg), by: [4, -2]) }
  boss = extrude(boss_plan, 6)
}
```
<!-- builds: 1 body, 2300 mm3 -->
Builds 1 body of 2300 mm³.

```partdown repeated.part
partdown 2
part "Repeated shapes" {
  sketch base_plan on xy(0) { outline = circle(d: 60) }
  base = extrude(base_plan, 6)

  sketch bosses_plan on xy(6) { outline = repeat(circle(d: 6), at: row(from: [-10, 0], to: [10, 0], count: 3)) }
  bosses = extrude(bosses_plan, 4)

  sketch slots_plan on xy(6) { outline = spin(rect(8, 4, center: [22, 0]), count: 6) }
  slots = cut(slots_plan, depth: 2)
}
```
<!-- builds: 1 body, 16920 mm3 -->
Builds 1 body of 16920 mm³.

```partdown ngons.part
partdown 2
part "Regular polygons and angled rectangles" {
  sketch hex_plan on xy(0) { outline = ngon(6, across: 20, turn: 30 deg, corner: 1) }
  hex = extrude(hex_plan, 6)

  sketch pent_plan on xy(6) { outline = ngon(5, across: 12) }
  pent = extrude(pent_plan, 3)

  sketch tab_plan on xy(9) { outline = rect(14, 6, turn: 30 deg, corner: 1) }
  tab = extrude(tab_plan, 4)
}
```
<!-- builds: 1 body, 2801 mm3 -->
Builds 1 body of 2801 mm³.

```partdown radial.part
partdown 2
part "Radial fins and scallops" {
  sketch finned_plan on xy(0) {
    outline = circle(d: 40) + spin(rect(8, 3, center: [22, 0]), count: 12) - (circle(d: 16) - spin(turn(rect(4, 2, center: [8, 0]), 15 deg), count: 6))
  }
  finned = extrude(finned_plan, 6)

  sketch scalloped_plan on xy(6) { outline = move(circle(d: 26) - spin(circle(d: 6, center: [13, 0]), count: 8), by: [2, 0]) }
  scalloped = extrude(scalloped_plan, 4)
}
```
<!-- builds: 1 body, 9470 mm3 -->
Builds 1 body of 9470 mm³.

## 4. Features

### `extrude` ✔

- **Form:** `NAME = extrude(SKETCH, HEIGHT)`
- **Arguments:** `down: true` goes the other way. `both: true` puts half on each side.
  `draft: 2 deg` leans every wall inwards by that angle, away from the sketch.
- **Notes:** it adds material. Whatever overlaps or touches becomes one solid.

### `cut` ✔

- **Form:** `NAME = cut(SKETCH, depth: DEPTH)`
- **Arguments:**
  - without `depth:`, it goes all the way through, and to both sides of a plane;
  - `axis: x` or `axis: y` turns the sketch about that line, as `revolve` does, and removes that;
  - `draft: 2 deg` leans every wall inwards by that angle, away from the sketch;
  - `outside: true` keeps what is inside the shape and removes the rest.
- **Tapered:** `cut(loft: [SKETCH_1, SKETCH_2])` takes away what a `loft` of the two sketches would make.
- **Notes:** with `depth:`, it goes **the opposite way to an extrude**. From `xy(10)` it goes down.

```partdown cuts.part
partdown 2
part "A pocket, a channel and a rounded end" {
  param size_z: length = 20 "Thickness"

  sketch plan on xy(0) { outline = rect(60, 30) }
  body = extrude(plan, size_z)

  // Down from the top, for part of the way.
  sketch pocket_plan on xy(size_z) { outline = rect(20, 10, center: [-15, 0]) }
  pocket = cut(pocket_plan, depth: 5)

  // Along y, all the way.
  sketch channel_plan on xz(0) { outline = rect(10, 6, center: [10, 0]) }
  channel = cut(channel_plan)

  // Only what is inside this circle stays.
  sketch end_plan on xy(0) { outline = circle(d: 100, center: [-20, 0]) }
  end = cut(end_plan, outside: true)
}
```
<!-- builds: 1 body, 33644 mm3 -->
Builds 1 body of 33644 mm³.

```partdown drafted.part
partdown 2
part "A moulded tray" {
  param draft: angle = 2 "Draft"

  // Both sketches are at the open end, where the walls are furthest apart.
  sketch body_plan on xy(0) { outline = rect(60, 40, corner: 8) }
  body = extrude(body_plan, 12, draft: draft)
  body_rounds = fillet(edges(body.end, body.sides), 2)

  sketch room_plan on xy(0) { outline = rect(54, 34, corner: 5) }
  room = cut(room_plan, depth: 9, down: true, draft: draft)
}
```
<!-- builds: 1 body, 11436 mm3 -->
Builds 1 body of 11436 mm³.

### Cutting a thread ✔

- **Form:** `NAME = cut(SKETCH, along: helix(pitch: P, turns: N, about: FRAME))`
- **`about:`** a frame on the thread's axis. The groove moves along its z as it turns.
- **`turns:`** may be part of one.
- **`hand: left`** makes a left-handed thread.

The sketch is the groove's profile, on a plane through the axis. A second cut of half a turn, about
a frame a little to one side, is where the groove runs out. This entry has no example, since it was
only tried in PartUp and not in 3D Builds.

### Trimming to a dome ✔

- **Form:** `NAME = cut(HALF, axis: y, outside: true)`
- **Arguments:** `HALF` is half of the outline to keep, on one side of the axis. `at: N` moves the axis
  sideways, to N on the sketch.
- **Notes:** the outline must reach round everything that is to stay, so take it past the part's far end.

```partdown dome.part
partdown 2
part "A block with a domed top" {
  param dome_r: length = 30 "Dome radius"
  let top = 40

  sketch plan on xy(0) { outline = rect(14, 12) }
  body = extrude(plan, top)

  sketch dome_half on xz(0) {
    outline = path([0, -1], line([dome_r, -1]), line([dome_r, top - dome_r]), arc([0, top], center: [0, top - dome_r], way: ccw))
  }
  dome = cut(dome_half, axis: y, outside: true)
}
```
<!-- builds: 1 body, 6640 mm3 -->
Builds 1 body of 6640 mm³.

### `revolve` ✔

- **Form:** `NAME = revolve(SKETCH, axis: y)`
- **Arguments:** `axis: x` or `axis: y` is the sketch's own axis. `at: N` moves it sideways.
  `angle: 90 deg` turns only that far.
- **Notes:** the whole shape must be on one side of the axis. It may touch it.

```partdown turned.part
partdown 2
part "A turned taper" {
  sketch half on xz(0) { outline = polygon([[0, 0], [10, 0], [6, 30], [0, 30]]) }
  body = revolve(half, axis: y)
}
```
<!-- builds: 1 body, 6158 mm3 -->
Builds 1 body of 6158 mm³.

### `loft` ✔

- **Form:** `NAME = loft([SKETCH_1, SKETCH_2, …])`
- **Arguments:** two or more sketches on parallel planes, joined in order by straight ruled sides.
- **Notes:** each consecutive pair of sketches is blended from one outline to the next.

```partdown lofted.part
partdown 2
part "A tapered frustum" {
  sketch base_plan on xy(0) { outline = polygon([[-10, -10], [10, -10], [10, 10], [-10, 10]]) }
  sketch top_plan on xy(15) { outline = polygon([[-5, -5], [5, -5], [5, 5], [-5, 5]]) }
  body = loft([base_plan, top_plan])
}
```
<!-- builds: 1 body, 3500 mm3 -->
Builds 1 body of 3500 mm³.

### `tube` ✔

- **Form:** `NAME = tube(along: [P, P, …], d: D, bend: R)`
- **Arguments:** `along:` is a list of 3D points `[x, y, z]`, `d:` is the outer diameter, `bend:` is the
  centreline bend radius at each corner, and optional `wall:` makes a hollow tube of that wall thickness.

```partdown tube.part
partdown 2
part "A bent rod" {
  param tube_d: length = 6 "Tube diameter"
  param tube_bend: length = 5 "Tube bend radius"

  body = tube(along: [[0, 0, 0], [20, 0, 0], [20, 15, 0]], d: tube_d, bend: tube_bend)
}
```
<!-- builds: 1 body, 929 mm3 -->
Builds 1 body of 929 mm³.

### `sweep` ✔

- **Form:** `NAME = sweep(SKETCH, along: [P, P, …])`
- **Arguments:** `along:` is a list of 3D points `[x, y, z]`. The path starts on the sketch's plane,
  square to it, and the sketch keeps its place beside the path. Corners are sharp mitres. For a closed
  ring, start and end at one point partway along a side.

```partdown sweep.part
partdown 2
part "A frame" {
  sketch section on yz(20) { outline = polygon([[0, 0], [4, 0], [4, 1], [1, 3], [0, 3]]) }
  body = sweep(section, along: [[20, 0, 0], [40, 0, 0], [40, 30, 0], [0, 30, 0], [0, 0, 0], [20, 0, 0]])
}
```
<!-- builds: 1 body, 1140 mm3 -->
Builds 1 body of 1140 mm³.

### `hole` ✔

- **Form:** `NAME = hole(FACE_OR_FRAME, at: POINTS, d: D)`
- **Arguments:**

| Argument | Meaning |
|---|---|
| `at:` | one point, a list of points, or a [pattern](#6-patterns) |
| `d:` | the diameter |
| `depth:` | measured from the face, and all the way through without it |
| `point: 118 deg` | a drill's tip, beyond `depth:`. Without it the floor is flat |
| `counterbore_d:`, `counterbore_depth:` | a wider start with a flat floor |
| `countersink_d:`, `countersink_angle:` | a conical start, of 90° unless said |
| `thread: "M4"` | instead of `d:`, the drill size for that thread. downpart doesn't write it, since STEP rarely says |

- **Notes:** a hole's `depth:` includes its counterbore. On a round or sloping side, drill from a
  [frame](#frames-).

```partdown holes.part
partdown 2
part "Holes" {
  sketch plan on xy(0) { outline = rect(60, 40) }
  body = extrude(plan, 20)

  bolt = hole(body.end, at: [-20, 0], d: 5, counterbore_d: 9, counterbore_depth: 5)
  screw = hole(body.end, at: [0, 0], d: 4, countersink_d: 8, countersink_angle: 90 deg)
  drilled = hole(body.end, at: [20, 0], d: 6, depth: 12, point: 118 deg)
}
```
<!-- builds: 1 body, 46746 mm3 -->
Builds 1 body of 46746 mm³.

### `fillet` and `chamfer` ✔

- **Form:** `NAME = fillet(EDGES, RADIUS)`, `NAME = chamfer(EDGES, SIZE)`
- **Arguments:** `chamfer(EDGES, [A, B], along: FACE)` has two sizes, with `A` measured on `FACE`.
  A face with no name, such as one side of a body, is `body.near([x, y, z])`, the one nearest that point.
- **Notes:** both carry on along edges that continue smoothly, so naming one edge of a rounded outline
  treats its whole rim. Write them after the features whose edges they treat, and before any cut that
  would interrupt those edges.

```partdown edges.part
partdown 2
part "Rounded and bevelled" {
  sketch plan on xy(0) { outline = rect(40, 30) }
  body = extrude(plan, 20)
  soft = fillet(edges(body.end, body.sides), 2)
  foot = chamfer(edges(body.start, body.sides), [1, 2], along: body.start)
}
```
<!-- builds: 1 body, 23746 mm3 -->
Builds 1 body of 23746 mm³.

## 5. References

### Faces ✔

- **Form:** `FEATURE.FACE`

| Of | Faces |
|---|---|
| `extrude`, `revolve` | `start`, `end`, `sides` |
| `cut` | `floor`, `walls` |
| `hole` | `wall`, `floor` |
| any | `top`, `bottom`, `left`, `right`, `front`, `back`, by the way that they face |

- **Notes:** `start` is on the sketch's plane and `end` at the far side. These hold when sizes change, so
  downpart prefers them. `a.top + b.top` is both faces. A feature's bare name is all of its faces.

A face has its own x and y, for the points of a hole or a sketch. `[0, 0]` is the part's origin, moved
straight onto the face.

| | `top` | `bottom` | `front` | `back` | `right` | `left` |
|---|---|---|---|---|---|---|
| Faces | +Z | −Z | −Y | +Y | +X | −X |
| x | +X | +X | +X | **−X** | +Y | **−Y** |
| y | +Y | **−Y** | +Z | +Z | +Z | +Z |

### Edges ✔

| Form | Picks |
|---|---|
| `edges(FACES, FACES)` | every edge between the first and the second |
| `edges(FACES)` | every edge of those faces |
| `edges(near: [x, y, z])` | the line or arc through that point |
| `edges(…) + edges(…)` | both |

- **Notes:** `near:` is downpart's last resort, for an edge that no pair of faces picks out. It's a place
  in space, so the edge may be lost when sizes change.

### Frames ✔

- **Form:** `frame NAME = place(origin: [x, y, z], z: [x, y, z], x: [x, y, z])`
- **Notes:** a point with directions. A hole on a frame is drilled **against** the frame's z, so z points
  out of the part. A sketch on a frame extrudes **along** the frame's z, so a leaning plate is a
  sketch on a leaning frame. A cut goes **against** it, as a hole does, so the frame of a cut with a
  depth is on the side that the cut starts from.

```partdown frames.part
partdown 2
part "A cross hole in a round bar" {
  sketch plan on xy(0) { outline = circle(d: 20) }
  bar = extrude(plan, 50)

  frame side = place(origin: [10, 0, 25], z: [1, 0, 0], x: [0, 1, 0])
  cross_hole = hole(side, at: [0, 0], d: 6)
}
```
<!-- builds: 1 body, 15149 mm3 -->
Builds 1 body of 15149 mm³.

## 6. Patterns

Each is a list of points, for `at:`.

| Form | Points |
|---|---|
| `grid(center: P, count: [NX, NY], step: [DX, DY])` ✔ | in rows and columns |
| `ring(center: P, d: D, count: N, start: ANGLE)` ✔ | on a circle, from that angle |
| `row(from: P, to: P, count: N)` ✔ | along a line, with both ends |
| `[P, P, …]` ✔ | as listed |

```partdown patterns.part
partdown 2
part "Patterns" {
  sketch plan on xy(0) { outline = circle(d: 80) }
  body = extrude(plan, 5)

  bolts = hole(body.end, at: ring(center: [0, 0], d: 64, count: 6, start: 30 deg), d: 5)
  vents = hole(body.end, at: grid(center: [0, 0], count: [3, 2], step: [12, 10]), d: 4)
}
```
<!-- builds: 1 body, 24167 mm3 -->
Builds 1 body of 24167 mm³.

## 7. Assemblies

### Assembly file ✔

- **Form:** `partdown 2`, then `assembly "Title" { … }`, in a file named `NAME.asm`.
- **Notes:** downpart writes one for a STEP file of several solids, with a `.part` for each.

### `use` ✔

- **Form:** `use NAME = part("FILE.part")`
- **Notes:** `part("FILE.part", width: 50)` changes a param for that use.

### `joint` ✔

- **Form:** `joint NAME = fixed(A.FRAME, B.FRAME, same_way: true)`
- **Arguments:** the two frames are brought together. **Without `same_way: true`, their z axes point at
  each other**, as two faces do that touch. `world` stands for the assembly's own frame.
- **Notes:** `revolute`, `prismatic` and others move, and take `limit:` and `at:`. downpart writes only
  `fixed`, as STEP says where parts are and not how they move.

```partdown foot.part
partdown 2
part "Foot" {
  sketch plan on xy(0) { outline = circle(d: 40) }
  body = extrude(plan, 10)
  frame seat = place(origin: [0, 0, 0], z: [0, 0, 1])
  frame socket = place(origin: [0, 0, 10], z: [0, 0, 1])
}
```
<!-- builds: 1 body, 12566 mm3 -->
```partdown post.part
partdown 2
part "Post" {
  sketch plan on xy(0) { outline = circle(d: 10) }
  body = extrude(plan, 50)
  frame seat = place(origin: [0, 0, 0], z: [0, 0, 1])
}
```
<!-- builds: 1 body, 3927 mm3 -->
```partdown stand.asm
partdown 2
assembly "Stand" {
  use foot = part("foot.part")
  use post = part("post.part")

  joint hold_foot = fixed(world, foot.seat, same_way: true)
  joint hold_post = fixed(foot.socket, post.seat, same_way: true)
}
```
<!-- builds: 2 bodies, 16493 mm3 -->
Builds 2 bodies, with the post standing on the foot.

## 8. Grammar

EBNF for what is described above. It's narrower than the language, and a parser for files from
elsewhere must expect more. Line ends separate statements, except inside brackets.

```ebnf
file       = "partdown" "2" ( part | assembly ) ;
part       = "part" string "{" { param | let | sketch | frame | feature } "}" ;
assembly   = "assembly" string "{" { use | joint } "}" ;

param      = "param" name ":" kind "=" formula [ "in" formula ".." formula ] [ string ] ;
let        = "let" name "=" value ;
sketch     = "sketch" name "on" place "{" { name "=" shapes } "}" ;
frame      = "frame" name "=" call ;
feature    = name "=" call ;
use        = "use" name "=" call ;
joint      = "joint" name "=" call ;

shapes     = shape { ( "+" | "-" | "&" ) shape } ;
shape      = call | name | "(" shapes ")" ;
place      = plane [ "(" formula ")" ] | reference ;
plane      = "xy" | "xz" | "yz" ;

call       = name "(" [ argument { "," argument } ] ")" ;
argument   = [ name ":" ] value ;
value      = formula | list | string | call | reference | "true" | "false" ;
list       = "[" value { "," value } "]" ;
reference  = name { "." name } { "+" ( reference | call ) } ;

formula    = term { ( "+" | "-" ) term } ;
term       = factor { ( "*" | "/" ) factor } ;
factor     = [ "-" ] ( number [ unit ] | name | call | "(" formula ")" ) ;
unit       = "deg" | "mm" | name ;

name       = ( "a".."z" | "_" ) { "a".."z" | "0".."9" | "_" } ;
kind       = name ;
number     = digit { digit } [ "." digit { digit } ] ;
string     = '"' { character } '"' ;
comment    = "//" { character } ;
```

## 9. Pitfalls

| What goes wrong | Why |
|---|---|
| A feature on `xz` is mirrored in Y | `xz(d)` is at y = −d, and extrudes toward −Y |
| A `cut` with a depth misses the part | it goes the opposite way to an `extrude` from the same plane |
| Holes on `back` or `left` are mirrored | x runs backward on those faces, and y does on `bottom` |
| A fillet reaches further than its edge | it carries on along smooth edges |
| An assembled part is upside down | a joint puts z axes face to face without `same_way: true` |
| A treated edge vanishes after an edit | it was picked with `near:`, by its place |

## Keeping this true

`tests/partdown_doc.rs` reads this file. It always checks that each example is well formed, and that
every construct in downpart's own output is mentioned here. With your own copy of 3D Builds it also
builds each example and compares it with the comment below it:

```sh
SHAPEKIT_CLI=path/to/artifact-type/cli.mjs cargo test --test partdown_doc
```

To add an entry, copy the fields of one that is here, and give its example a `builds:` comment.
