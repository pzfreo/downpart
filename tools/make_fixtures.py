"""Rebuild the generated STEP fixtures: `python tools/make_fixtures.py` with build123d installed.

The tests only read the STEP files, so neither they nor the converter need Python.
"""
from build123d import *
import math
import re

OUT = "tests/fixtures/"
LOW = (Align.CENTER, Align.CENTER, Align.MIN)


def cyl(d, lo, hi):
    return Pos(0, 0, lo) * Cylinder(d / 2, hi - lo, align=LOW)


def along(shape, axis, offset):
    turn = {"x": Rot(0, 90, 0), "y": Rot(-90, 0, 0), "z": Rot(0, 0, 0)}[axis]
    return Pos(*offset) * turn * shape


def save(shape, name):
    export_step(shape if isinstance(shape, Part) else Part() + shape, f"{OUT}{name}.step")


def rims(shape):
    return shape.edges().filter_by(GeomType.CIRCLE).sort_by(Axis.Z)


bar = cyl(20, 0, 5) + cyl(12, 5, 18) + cyl(8, 18, 30)
save(along(bar, "y", (7, -3, 11)), "steps_y_offset")
save(along(bar, "x", (-40, 6, -9)), "steps_x_offset")
bush = cyl(16, 0, 12) + cyl(24, 12, 16) - cyl(6, 0, 16) - cyl(10, 12, 16)
save(along(bush, "y", (5, 5, 5)), "bush_cbore_y")
save(along(cyl(18, 0, 10) - cyl(5, 4, 10), "y", (1, 2, 3)), "blind_from_top_y")
disc = cyl(20, 0, 10)
save(chamfer(rims(disc)[-1], 1.0, 2.0), "uneven_chamfer")
save(cyl(20, 0, 6) - cyl(4, 0, 6) - Pos(0, 0, 4) * Cone(2, 4, 2, align=LOW), "countersunk")
tip = 2.5 / math.tan(math.radians(59))
save(cyl(14, 0, 20) - cyl(5, 8, 20) - Pos(0, 0, 8 - tip) * Cone(0.0001, 2.5, tip, align=LOW), "drill_point")
save(cyl(10, 20, 30) + Cone(8, 5, 20, align=LOW), "taper")
peg = cyl(9.5, 0, 12) + cyl(6, 12, 14) + cyl(10, 14, 22)
save(fillet(rims(peg)[-1], 2), "grooved_peg")
save(cyl(20, 0, 10) - (cyl(16, 6, 10) - cyl(8, 6, 10)), "face_groove")
save(cyl(20, 0, 20) - cyl(5, 0, 7) - cyl(8, 12, 20), "two_blind_bores")

save(cyl(20, 0, 8) - Pos(6, 0, 0) * Cylinder(1.5, 40), "offcentre_hole")
save(cyl(12, 0, 20) - Pos(0, 11, 15) * Box(20, 12, 10), "flat")

# A plate with a pattern of counterbored holes, a slot, a blind pocket and a treated rim.
plate = fillet(Box(80, 50, 10, align=LOW).edges().filter_by(Axis.Z), 6)
plate = chamfer(plate.faces().sort_by(Axis.Z)[-1].edges(), 1)
for x in (-30, 30):
    for y in (-16, 16):
        plate -= Pos(x, y, 0) * Cylinder(2.75, 40) + Pos(x, y, 6) * Cylinder(4.75, 10, align=LOW)
plate -= extrude(Plane.XY * SlotOverall(24, 6), 40, both=True)
plate -= Pos(0, 15, 7) * Box(20, 8, 10, align=LOW)
save(plate, "plate")
# Openings from three sides, one of them blind and one with a raised key beside it.
angle = Box(40, 30, 6, align=LOW) + Pos(-17, 0, 0) * Box(6, 30, 40, align=LOW)
angle -= Pos(-20, 0, 26) * Rot(0, 90, 0) * Cylinder(4, 40)
angle -= Pos(8, 0, 0) * extrude(Plane.XY * SlotOverall(14, 5), 40, both=True)
angle += Pos(-21, 0, 12) * Box(2, 6, 4)
save(angle, "angle_bracket")
shaft = chamfer(rims(cyl(20, 0, 80))[-1], 1) - Pos(0, 8.5, 30) * Box(6, 6, 24)
save(along(shaft, "x", (0, 0, 0)), "keyed_shaft")
save(Compound([cyl(10, 0, 20), Pos(30, 0, 0) * Box(5, 5, 5)]), "two_solids")

save(cyl(20, 0, 20) - Pos(0, 0, 10) * Cylinder(6, 6), "internal_void")

# A rounded box with a domed end and one side curved all over, so that no flat is left on either.
domed = fillet(Box(14, 12, 40, align=LOW).edges(), 1)
domed &= Pos(0, 0, 10) * Sphere(30) + cyl(60, -1, 10)
domed &= Pos(-1.5, 0, 0) * cyl(17, -1, 41)
domed -= Pos(0, 0, 25) * Rot(0, 90, 0) * Cylinder(2, 40)
save(along(domed, "x", (2, 3, 4)), "domed_block")

# Two channels with rounded corners that cross under a plate, which leaves four feet.
feet = Box(80, 60, 20, align=LOW)
for way in (Box(50, 100, 10, align=LOW), Box(100, 36, 10, align=LOW)):
    long = Axis.Y if way.bounding_box().size.Y == 100 else Axis.X
    feet -= fillet(way.edges().filter_by(long).group_by(Axis.Z)[-1], 3)
save(feet, "crossed_channels")

# A ball pocket, a round-ended bore with a rounded mouth, and a ball on a stem.
balls = Box(60, 50, 40, align=LOW)
balls -= Pos(-15, 4, 40) * Sphere(8) + Pos(14, -6, 28) * Sphere(7) + Pos(14, -6, 28) * Cylinder(7, 12, align=LOW)
mouth = [e for e in rims(balls) if e.arc_center.Z > 39 and e.arc_center.X > 0]
balls = fillet(mouth, 2) + Pos(14, 8, -6) * Sphere(6) + Pos(14, 8, 0) * Cylinder(4, 8)
save(along(balls, "y", (2, 3, 4)), "balls")
# A plate and a wall with their corners clipped and gussets between them, a sloping rib that
# also cuts the rounds beside it, and a screw boss that only partly stands out.
bracket = Box(60, 50, 5, align=LOW) + Pos(-27.5, 0, 0) * Box(5, 50, 40, align=LOW)
for y in (-23, 23):
    gusset = Polyline((-25, 5), (-9, 5), (-25, 25), close=True)
    bracket += Pos(0, y + 2, 0) * extrude(Plane.XZ * make_face(gusset), 4)
bracket -= [Pos(30, y, 0) * Rot(0, 0, 45) * Box(8, 8, 20) for y in (-25, 25)]
bracket -= [Pos(-27, y, 40) * Rot(45, 0, 0) * Box(20, 8, 8) for y in (-25, 25)]
save(bracket, "clipped_bracket")
ribbed = Box(60, 40, 8, align=LOW) + Pos(0, 15, 0) * Box(60, 10, 40, align=LOW)
ribbed += Pos(0, -2, 0) * Box(8, 28, 40, align=LOW)
uprights = ribbed.edges().filter_by(Axis.Z).filter_by(lambda e: abs(e.center().Y - 10) < 0.1 and abs(e.center().X) < 5)
ribbed = fillet(uprights, 3)
wedge = Polyline((-30, 14), (10, 40), (10, 60), (-30, 60), close=True)
ribbed -= extrude(Plane.YZ * make_face(wedge), 8, both=True)
ribbed += Pos(20, 20, 30) * Rot(90, 0, 0) * Cylinder(6, 12, align=LOW)
ribbed += Pos(-20, 15, 40) * Rot(90, 0, 0) * Cylinder(6, 14)
save(ribbed, "ribbed")

# A keyhole, whose round end isn't a hole, two countersunk holes, and a loose surface that
# marks a place and isn't part of the solid.
panel = Box(80, 50, 3, align=LOW) - Pos(20, 0, 0) * (Cylinder(5, 20) + Pos(0, 8, 0) * Box(4, 16, 20) + Pos(0, 16, 0) * Cylinder(2, 20))
for x in (-30, -10):
    panel -= Pos(x, 0, 0) * (Cylinder(2.5, 20) + Pos(0, 0, 2) * Cone(2.5, 3.5, 1, align=LOW))
mark = Pos(-20, 18, 1.5) * Rot(90, 0, 0) * Rectangle(4, 2)
export_step(Compound(children=[Solid(panel.solid().wrapped), Face(mark.face().wrapped)]), f"{OUT}keyhole_panel.step")

# Folded sheet, with bends about two axes and a flange at 45 degrees.
t, r = 2, 3
def ring(sweep, width):
    outer, inner = (Cylinder(q, width, align=(Align.NONE, Align.NONE, Align.MIN), arc_size=sweep) for q in (r + t, r))
    return outer - inner
floor = Box(60, 40, t, align=LOW) - Pos(10, 0, 0) * extrude(Plane.XY * SlotOverall(20, 6), 9)
floor -= Pos(-15, 0, 0) * Cylinder(4, 9)
def flange(sweep, length, width, fillet_by):
    # Along +x from the end of the floor, bent up about the y axis.
    curl = Pos(0, width / 2, r + t) * Rot(90, 0, 0) * Rot(0, 0, -90) * ring(sweep, width)
    leaf = Box(length, width, t, align=(Align.MIN, Align.CENTER, Align.MIN)) - Pos(length / 2, 0, 0) * Cylinder(2, 9)
    leaf = fillet([e for e in leaf.edges().filter_by(Axis.Z) if e.center().X > length - 1], fillet_by)
    return curl + Pos(0, 0, r + t) * Rot(0, -sweep, 0) * Pos(0, 0, -r - t) * leaf
sheet = floor + Pos(30, 0, 0) * flange(90, 20, 40, 4) + Rot(0, 0, 90) * Pos(20, 0, 0) * flange(90, 15, 60, 3)
sheet += Rot(0, 0, 180) * Pos(30, 0, 0) * flange(45, 25, 40, 5)
save(sheet, "folded_sheet")

# Bosses whose round faces go all the way round: one lies across an edge, and one tapers.
bossed = Box(60, 40, 20, align=LOW) + Pos(10, 0, 20) * Rot(0, 90, 0) * Rot(0, 0, 270) * Cylinder(8, 28, align=LOW)
bossed += Pos(-15, 0, 20) * (Cylinder(6, 5, align=LOW) + Pos(0, 0, 5) * Cone(6, 4, 8, align=LOW))
bossed -= Pos(-15, 0, 24) * Cylinder(2, 9, align=LOW)
bossed = fillet(bossed.edges().filter_by(Axis.Z).group_by(Axis.X)[0], 6) - Pos(-15, -14, 0) * Box(12, 5, 50)
bossed -= Pos(-15, 14, 14) * Box(12, 5, 20)
save(bossed, "bosses")

# A hexagonal nut, whose corners are turned off at both ends and which stands on a flange.
hexagon = extrude(Plane.XY * RegularPolygon(10, 6), 8)
trim = Cone(8.7, 11.1, 1.2, align=LOW) + Pos(0, 0, 1.2) * Cylinder(11.1, 5.6, align=LOW) + Pos(0, 0, 6.8) * Cone(11.1, 8.7, 1.2, align=LOW)
save((hexagon & trim) - Cylinder(4, 30), "hex_nut")
# A plate that lies at an angle to all three axes.
leaning = Box(40, 24, 6, align=LOW) - Pos(-10, 5, 0) * Cylinder(3, 20) - Pos(8, 0, 3) * Box(14, 8, 9, align=LOW)
save(Pos(12, -7, 30) * Rot(20, 35, 50) * leaning, "leaning_plate")

# A post with a tapered cavity that a cross hole opens into, and notches that end on its flange.
post = Cylinder(30, 8, align=LOW) + Pos(0, 0, 8) * Cylinder(18, 72, align=LOW)
post -= Pos(0, 0, 20) * Cone(6, 12, 50, align=LOW) + Pos(12, 0, 60) * Rot(0, 90, 0) * Cylinder(2, 20)
for turn in (0, 180):
    notch = Polyline((40, 8), (17, 8), (14.5, 60), (40, 60), close=True)
    post -= Rot(0, 0, 90 + turn) * extrude(Plane.XZ * make_face(notch), 40, both=True)
save(post, "tapered_post")
save(Sphere(10) - Pos(0, 0, 30) * Box(1, 1, 1), "ball")

# A cone that stands on a block without any straight part.
wavy = Box(20, 20, 5, align=LOW) + Pos(0, 0, 5) * Cone(8, 2, 9, align=LOW)
save(wavy, "cone_on_block")
# This must be refused, since its top is free-form.
top = Spline((-10, 5), (-4, 8), (3, 4), (10, 7))
wavy = Polyline((10, 7), (10, 0), (-10, 0), (-10, 5))
wave = extrude(Plane.XZ * make_face(top + wavy), 20) & Rot(0, 0, 30) * Box(16, 16, 40)
save(wave - Pos(0, -10, 6) * Sphere(3), "wavy_block")

# A shell whose outline is one closed spline, with its rims rounded inside and out and a hole
# through its wall.
def bean(inset):
    at = [2 * math.pi * i / 24 for i in range(24)]
    far = [18 - inset + 2 * math.cos(2 * t) + math.sin(t) for t in at]
    return make_face(Spline([(r * math.cos(t), r * math.sin(t)) for r, t in zip(far, at)], periodic=True))


shell = extrude(bean(0), 30)
shell = fillet(shell.edges().group_by(Axis.Z)[-1], 5)
shell -= extrude(bean(3), 26)
shell -= Pos(0, 0, 12) * Rot(-90, 0, 0) * Cylinder(3, 40, align=LOW)
save(shell, "spline_shell")


# A nose that comes to a point, whose side is an arc with its centre beyond the axis, on its own
# and on a shank with a slot in its side.
def as_torus(name, ring, tube):
    """State a nose's side as a torus with a negative ring radius, as some programs do. OCCT
    writes the same surface as an arc turned round an axis."""
    path = f"{OUT}{name}.step"
    with open(path) as f:
        text = f.read()
    turned = re.findall(r"#(\d+) = SURFACE_OF_REVOLUTION\('',#\d+,#(\d+)\);", text)
    ((side, axis),) = turned
    at, along = re.search(rf"#{axis} = AXIS1_PLACEMENT\('',#(\d+),#(\d+)\);", text).groups()
    new = f"#900000 = AXIS2_PLACEMENT_3D('',#{at},#{along},$);\n#{side} = TOROIDAL_SURFACE('',#900000,{-ring:.1f},{tube:.1f});"
    text = re.sub(rf"#{side} = SURFACE_OF_REVOLUTION[^;]*;", new, text)
    with open(path, "w") as f:
        f.write(text)


wide, beyond = 12, 30
tall = math.sqrt((wide + beyond) ** 2 - beyond**2)
half_way = math.asin(tall / (wide + beyond)) / 2
bulge = ((wide + beyond) * math.cos(half_way) - beyond, (wide + beyond) * math.sin(half_way))
side = ThreePointArc((wide, 0), bulge, (0, tall))
nose = revolve(Plane.XZ * make_face(side + Polyline((0, tall), (0, 0), (wide, 0))), axis=Axis.Z)
save(nose, "ogive")
as_torus("ogive", beyond, wide + beyond)
cut = nose + cyl(20, -15, 0) - Pos(0, 8, -8) * Box(8, 10, 6)
save(along(cut, "x", (3, -4, 5)), "ogive_slotted")
as_torus("ogive_slotted", beyond, wide + beyond)
