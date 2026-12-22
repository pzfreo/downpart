"""Rebuild the generated STEP fixtures: `python tools/make_fixtures.py` with build123d installed.

The tests only read the STEP files, so neither they nor the converter need Python.
"""
from build123d import *
import math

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

# These must be refused.
save(cyl(20, 0, 8) - Pos(6, 0, 0) * Cylinder(1.5, 40), "offcentre_hole")
save(Compound([cyl(10, 0, 20), Pos(30, 0, 0) * Box(5, 5, 5)]), "two_solids")
save(cyl(12, 0, 20) - Pos(0, 11, 15) * Box(20, 12, 10), "flat")
save(cyl(20, 0, 20) - Pos(0, 0, 10) * Cylinder(6, 6), "internal_void")
