"""Calibration prints. Print these BEFORE any robot part.

- insert_test: block with 4 × M3 insert holes (§3 geometry) to dial the soldering-iron
  temperature (PLA ≈ 200 °C, PETG ≈ 230 °C) and check the insert sits flush.
- fit_test: pins and holes at 0.1 / 0.2 / 0.3 / 0.4 mm clearance so you know which
  clearance your printer actually produces (the robot assumes 0.2–0.3 mm).
- bearing_test: one 688ZZ seat (Ø16 + CLEARANCE_TIGHT) and the back hub's ribbed stub (Ø7.9 + 3 crush ribs to Ø8.2).
- servo_interface_test: the three servo interfaces side by side, to check on the bench before reprinting the legs:
  a horn-paddle coupon (3 mm, 4 × M3 + the centre hole) to bolt on a horn with the bag's M3 × 6, one real back hub
  (M3 × 4 counterbores, boss/centre-screw pocket, ribbed stub) to bolt on a back disc, and a ring cut like a leg's
  bearing paddle to press the 688ZZ into and then onto the hub's stub.
- servo_fit_test: the leg links' servo housing alone (pocket, back wall with the bus window, screw holes): an
  STS3215 must slide in, the back disc sit in its hole, the 4 M2 holes line up and the plugs go in.
"""

from __future__ import annotations

from build123d import Align, Axis, Box, Cylinder, Location, Part, Rotation

from cad import parameters as P
from cad import stack as K
from cad.part import CoguPart, InsertHole, bearing_seat_cutter, insert_hole_cutter
from cad.parts.back_hub import bearing_stub, build_back_hub
from cad.parts.link import horn_paddle_cutters


def build_insert_test() -> CoguPart:
    size, h = 30.0, 10.0
    block = Box(size, size, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    inserts = []
    for x in (8, -8):
        for y in (8, -8):
            loc = Location((x, y, h)) * Location((0, 0, 0), (180, 0, 0))
            inserts.append(InsertHole(loc))
            block = block - insert_hole_cutter(loc)
    return CoguPart("insert_test", block, print_notes="Flat on the bed. Heat-set 4 inserts, check flushness.",
                    insert_holes=inserts)


def build_fit_test() -> CoguPart:
    clearances = (0.1, 0.2, 0.3, 0.4)
    pitch = 14.0
    length = pitch * len(clearances) + 6
    plate = Box(length, 30, 4, align=(Align.MIN, Align.CENTER, Align.MIN))
    pin_d = 6.0
    for i, c in enumerate(clearances):
        x = 3 + pitch * i + pitch / 2
        # hole at Ø(pin + clearance) in the top row, a pin of Ø pin_d in the bottom row
        plate = plate - Cylinder((pin_d + c) / 2, 10, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(
            Location((x, 7, 2)))
        plate = plate + Cylinder(pin_d / 2, 8, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Location((x, -7, 4)))
        # engrave the clearance as a notch count (i+1 notches) so no text is needed
        for n in range(i + 1):
            plate = plate - Box(1.0, 3.0, 1.0, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(
                Location((x - 3 + n * 2, 13.5, 4)))
    return CoguPart("fit_test", plate,
                    print_notes="Flat on the bed. Pins Ø6, holes Ø6 + 0.1/0.2/0.3/0.4 (notches = tenths). "
                                "The robot assumes 0.2–0.3 mm: the pin must slide into the 0.2 hole by hand.")


def build_bearing_test() -> CoguPart:
    b = P.BEARING_688
    block = Box(40, 22, 8, align=(Align.MIN, Align.CENTER, Align.MIN))
    seat = Cylinder(b.seat_diameter / 2, b.width, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((11, 0, 8)))
    through = Cylinder(4.5, 20, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Location((11, 0, 4)))
    stub = bearing_stub().rotate(Axis.X, 180).moved(Location((30, 0, 8)))   # the back hub's own ribbed pin, tip up
    return CoguPart("bearing_test", block - seat - through + stub,
                    print_notes="Flat on the bed. The 688ZZ must press into the seat by thumb, and onto the "
                                "ribbed stub with a light press (it must not turn on the stub).")


def build_servo_interface_test() -> CoguPart:
    """Side by side, flat on the bed: a horn-paddle coupon (the leg paddles' 3 mm plate and their exact cutters), one
    back hub as printed (disc face down, stub up) and a ring cut like a bearing paddle (Ø16.2 × 5 seat from the top,
    Ø9 through-hole, 1 mm lip, 6 mm thick). The coupon's holes print vertical here; in the legs they are horizontal
    (the paddles stand), so a snug fit here may be a little tighter there."""
    t = P.HORN_PLATE_THICKNESS
    coupon = Cylinder(K.PADDLE_RADIUS, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # horn_paddle_cutters works in a joint frame (Y = axis): build it at the origin and lay it flat (Y -> Z)
    cut = horn_paddle_cutters(K.HORN_PLATE_Y0, K.HORN_PLATE_Y1, 0.0).moved(Location((0, -K.HORN_PLATE_Y0, 0)))
    coupon = coupon - cut.rotate(Axis.X, 90)
    hub = build_back_hub()
    hub_bed = hub.oriented_for_print()
    hb = hub_bed.bounding_box()
    hub_bed = hub_bed.moved(Location((-(hb.min.X + hb.max.X) / 2, -(hb.min.Y + hb.max.Y) / 2, 0)))
    tb = P.BEARING_PLATE_THICKNESS
    ring_r = P.BEARING_688.seat_diameter / 2 + P.WALL_STRUCTURAL
    ring = Cylinder(ring_r, tb, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ring = ring - bearing_seat_cutter(Location((0, 0, tb), (180, 0, 0)))
    x_hub = K.PADDLE_RADIUS + 3.0 + K.HUB_PLATE_RADIUS
    x_ring = x_hub + K.HUB_PLATE_RADIUS + 3.0 + ring_r
    return CoguPart("servo_interface_test", coupon + hub_bed.moved(Location((x_hub, 0, 0)))
                    + ring.moved(Location((x_ring, 0, 0))),
                    print_notes="Flat on the bed, 100 % infill like the hubs. Coupon: on a horn with the bag's M3 × 6 "
                                "(heads outside) over the horn's centre screw. Hub: on a back disc with 4 × "
                                + P.HUB_SCREW_M3X4.name + ". Ring: press the 688ZZ in, then onto the hub's stub "
                                "(light press; the inner ring must not turn on the stub).")


def build_servo_fit_test() -> CoguPart:
    from cad.parts.link import servo_housing
    housing, cutters = servo_housing(bus_window=True)
    return CoguPart("servo_fit_test", housing - cutters,
                    print_notes="Stand on the housing bottom, like the thigh. Slide an STS3215 in: snug, no force; "
                                "the back disc in its hole, the 4 M2 holes over the servo's, both bus plugs in.")


def build_test_prints() -> dict[str, CoguPart]:
    return {p.name: p for p in (build_insert_test(), build_fit_test(), build_bearing_test(), build_servo_interface_test(),
                                   build_servo_fit_test())}
