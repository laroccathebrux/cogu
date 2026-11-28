"""Printed hub bolted to the servo's back (idler) disc with 4 × M3; its stub runs in the 688ZZ.

Joint-local frame (same as cad.stack): origin on the joint axis at the horn-side
case face, +Y towards the horn. The hub lives on the −Y side.
"""

from __future__ import annotations

from build123d import Align, Axis, Box, Cone, Cylinder, Location, Part, Rotation, Vector

from cad import parameters as P
from cad import stack as K
from cad.part import CoguPart

S = P.SERVO


def bearing_stub(length: float = P.BACK_HUB_STUB_LENGTH, bearing: P.Bearing = P.BEARING_688) -> Part:
    """The pin that presses into the 688ZZ bore, along −Z from z=0 (root) to z=−length (tip): a core with axial crush
    ribs (at 45° + k·120°, clear of the screw counterbores at the root), both trimmed by a 45° lead-in at the tip.
    Overlaps the plate by 0.01 at the root."""
    b = bearing
    core = Cylinder(b.stub_core_diameter / 2, length + 0.01, align=(Align.CENTER, Align.CENTER, Align.MAX))
    rib_r = b.stub_rib_diameter / 2
    pin = core
    for i in range(b.stub_ribs):
        rib = Cylinder(b.stub_rib_radius, length + 0.01, align=(Align.CENTER, Align.CENTER, Align.MAX))
        pin = pin + rib.moved(Location((rib_r - b.stub_rib_radius, 0, 0))).rotate(Axis.Z, 45 + 360 * i / b.stub_ribs)
    ch = b.stub_chamfer
    envelope = (Cylinder(rib_r + 0.1, length - ch + 0.02, align=(Align.CENTER, Align.CENTER, Align.MAX))
                + Cone(rib_r - ch, rib_r, ch, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
                    Location((0, 0, -length))))
    return pin & envelope


def screw_seat(screw: P.HubScrew, plate: float) -> tuple[float, float]:
    """(counterbore depth, hub material under the head) for `screw` in a hub plate `plate` mm thick."""
    under = screw.under_head
    depth = plate - under
    assert under >= P.WALL_MIN, f"{screw.name}: {under:.2f} mm under the head"
    assert depth >= screw.head_height, f"{screw.name}: head {screw.head_height} in a {depth:.2f} mm counterbore"
    assert screw.counterbore >= screw.head_diameter + 0.3
    return depth, under


def build_back_hub(extra: float = 0.0, name: str = "back_hub", screw: P.HubScrew = P.HUB_SCREW_M3X4) -> CoguPart:
    """`extra` lengthens the plate (the bearing paddle sits that much further from the servo: hip roll)."""
    plate_t = P.BACK_HUB_PLATE_THICKNESS + extra
    plate = Cylinder(K.HUB_PLATE_RADIUS, plate_t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    stub = bearing_stub()
    hub = plate + stub          # built along +Z: plate z∈[0,4+extra] (z=4+extra on the disc), stub z∈[-5,0]
    # 4 × M3 clearance holes on PCD 14 into the back disc's threads, counterbored from the stub side (z=0 face) so
    # the heads sit flush or below it (the bearing paddle is 0.8 mm away). A Ø6 counterbore at r 7 would leave a
    # 0.1 mm skin at the plate's rim (r 10.1, capped by the hole in the housing's back wall), so each one runs out
    # through the rim as a slot.
    depth, _ = screw_seat(screw, plate_t)
    r = S.horn_hole_pcd / 2
    w = screw.counterbore
    for ang in (0, 90, 180, 270):
        hole = Cylinder(P.M3_HUB_CLEARANCE_HOLE / 2, 2 * plate_t + 10, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        cbore = Cylinder(w / 2, depth + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        slot = Box(K.HUB_PLATE_RADIUS + 1.0 - r, w, depth + 0.5, align=(Align.MIN, Align.CENTER, Align.MIN))
        seat = (hole + (cbore + slot).moved(Location((0, 0, -0.5)))).moved(Location((r, 0, 0)))
        hub = hub - seat.rotate(Axis.Z, ang)
    # disc face: pocket for the disc's Ø9 boss, and under it a narrower one for the head of the disc's (optional)
    # centre screw, as deep as the plate allows (see parameters)
    boss_floor = plate_t - P.BACK_DISC_BOSS_POCKET_DEPTH
    assert boss_floor - depth >= 0.5, "boss pocket too close to the counterbores"
    assert P.BACK_DISC_BOSS_POCKET_D / 2 + 0.5 <= r - P.M3_HUB_CLEARANCE_HOLE / 2
    head_floor = max(boss_floor - P.BACK_DISC_SCREW_POCKET_MAX_DEPTH, P.BACK_DISC_SCREW_POCKET_FLOOR)
    if head_floor < depth:      # the head pocket and the M3 counterbores share a height: keep a wall between them
        assert (r - w / 2) - P.BACK_DISC_SCREW_POCKET_D / 2 >= 0.4
    assert P.BACK_DISC_SCREW_POCKET_D <= P.BEARING_688.stub_core_diameter   # the floor sits over the stub's root
    pocket = Cylinder(P.BACK_DISC_BOSS_POCKET_D / 2, P.BACK_DISC_BOSS_POCKET_DEPTH + 0.5,
                      align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, plate_t + 0.5)))
    pocket = pocket + Cylinder(P.BACK_DISC_SCREW_POCKET_D / 2, boss_floor - head_floor + 0.1,
                               align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, head_floor)))
    head_room = boss_floor - head_floor + 0.3      # above the boss's top (the boss pocket is 0.3 deeper than it)
    hub = hub - pocket
    # orient into the joint frame: local +Z -> +Y (towards the servo), plate top at HUB_PLATE_Y1
    hub = hub.rotate(Axis.X, -90).moved(Location((0, K.HUB_PLATE_Y0 - extra, 0)))
    return CoguPart(
        name=name,
        solid=hub,
        print_rotation=Rotation(-90, 0, 0),   # local +Y (towards the servo) -> −Z: disc face on the bed, stub up
        print_notes=f"Plate face (disc side) on the bed, stub up; the centre pocket is a short bridge. "
                    f"100 % infill recommended (small part). Screws: 4 × {screw.name}. Optional centre screw on "
                    f"the disc: head + washer up to Ø{P.BACK_DISC_SCREW_POCKET_D - 0.5:.1f} × {head_room:.1f}.",
    )


def build_back_hub_roll() -> CoguPart:
    """Hip roll: the U's rear paddle sits ROLL_REAR_PADDLE_SHIFT further back, clear of the servo's bus sockets.
    Its 10 mm plate leaves room for the servo bag's own M3 × 6 under a deep counterbore."""
    return build_back_hub(P.ROLL_REAR_PADDLE_SHIFT, "back_hub_roll", P.HUB_SCREW_FEETECH)
