"""Hip parts: pelvis, yaw link and roll link (U bracket housing the hip-pitch servo).

Frames (one leg, right side; the left leg is mirrored at assembly):
  pelvis frame : origin at the midpoint between the two hip-yaw axes, on the yaw
                 servos' horn-side case face. +Z up, +X forward, +Y left.
  yaw-link frame: origin on the yaw axis at the yaw servo's horn-side face, +Z up.
                 The yaw horn points DOWN (−Z). The roll servo hangs below, shaft
                 along +X (horn at the front).
  roll-link frame: origin on the roll axis at the roll servo's horn-side face,
                 +X along the axis towards the horn (front). The U bracket carries
                 the hip-pitch servo (shaft along Y, horn on +Y).
"""

from __future__ import annotations

from build123d import Align, Axis, Box, Cylinder, Location, Part, Rotation, Vector

from cad import parameters as P
from cad import stack as K
from cad.part import CoguPart, InsertHole, insert_hole_cutter
from cad.parts import sts3215
from cad.parts.link import bearing_paddle_cutter, horn_paddle_cutters, paddle, servo_housing

S = P.SERVO

YAW_PADDLE_RADIUS = S.horn_disc_diameter / 2 + 1.0      # 10.6: must pass inside the pelvis screw heads
PELVIS_THICKNESS = 6.0
PELVIS_RECESS_R = 11.3                                   # recess for the yaw paddle, keeps the heads clear
PELVIS_RECESS_CEILING = -3.9                             # 0.8 mm above the paddle top (−4.7)
YAW_PLATE_Z0, YAW_PLATE_Z1 = -11.5, -8.5                 # plate under the paddle, below the screw heads
YAW_DRIVER_ACCESS_D = 5.0                                # driver holes in the far wall of the roll housing
YAW_CENTRE_POCKET_D = 7.0                                # yaw horn's centre screw head (Ø5 pan)
ROLL_AXIS_X = -K.HOUSING_Y0 / 2                          # 16.5: roll servo horn face, housing centred under the yaw axis
ROLL_AXIS_Z = YAW_PLATE_Z0 - (-K.HOUSING_Z_BOTTOM)       # -24.31: housing top flush with the plate
ROLL_LINK_BEAM_TOP = -((K.HOUSING_X_HALF ** 2 + K.HOUSING_Z_TOP ** 2) ** 0.5 + 1.0)   # -41.7
PITCH_AXIS_Z = ROLL_LINK_BEAM_TOP - K.HOUSING_X_HALF     # beam = pitch housing, centred on its X half-width
PITCH_HOUSING_OPEN = 1.0
# The pitch servo body points FORWARD in the beam, so the thigh is free to swing backwards
# (digitigrade rest pose and crouch); the beam's rear end is flush with the rear paddle.
# The U's rear paddle is pushed back ROLL_REAR_PADDLE_SHIFT, clear of the roll servo's bus sockets. The pitch beam
# stays put (moving it back would leave the front paddle hanging off its open front end, where the servo slides
# in), and the leg does not move.
ROLL_REAR_Y0 = K.BEARING_PLATE_Y0 - P.ROLL_REAR_PADDLE_SHIFT
ROLL_REAR_Y1 = K.BEARING_PLATE_Y1 - P.ROLL_REAR_PADDLE_SHIFT
PITCH_AXIS_X = K.BEARING_PLATE_Y0 - P.CLEARANCE_LOOSE - K.HOUSING_Z_BOTTOM   # -30.84
BEAM_REAR_X = PITCH_AXIS_X + K.HOUSING_Z_BOTTOM                              # -43.65: rear end of the pitch beam
# 2026-11-02, hip pitch to -120° (get-up from the back with no throw, sim/playground README "Estudo do quadril"):
# the rear paddle used to run down to the beam, 12–19 mm behind the pitch axis, and the thigh met it from -95°.
# Now it only rings the bearing, and an OUTBOARD bridge joins it to the front paddle at the roll axis height: outside
# the roll servo housing's sweep (like the beam), outboard of the thigh's bearing plate, and above the thigh's swing.
ROLL_BRIDGE_Y1 = ROLL_LINK_BEAM_TOP - 1.0          # -42.7: inner face, 2 mm outside the roll housing's corner sweep
ROLL_BRIDGE_Y0 = ROLL_BRIDGE_Y1 - P.ROLL_BRIDGE_THICKNESS
ROLL_BRIDGE_Z0, ROLL_BRIDGE_Z1 = -P.ROLL_BRIDGE_HEIGHT, 0.0   # top at the roll axis: low, clear of the drum at full roll
ROLL_REAR_PADDLE_BOTTOM = ROLL_BRIDGE_Z0
# Lateral position of the pitch stack. The leg's fork (horn plate .. bearing plate) is wider
# than HIP_SPACING, so the fork centre is pushed OUTBOARD of the roll/yaw axis until the two
# legs' inner plates are LEG_GAP apart at the midline.
FORK_SPAN = K.HORN_PLATE_Y1 - K.BEARING_PLATE_Y0                                  # 51.05
LEG_LATERAL_OFFSET = max(0.0, (FORK_SPAN + P.LEG_GAP) / 2 - P.HIP_SPACING / 2)     # 10.5 outboard
PITCH_AXIS_Y = -(K.HORN_PLATE_Y1 + K.BEARING_PLATE_Y0) / 2 - LEG_LATERAL_OFFSET    # 17.8 - 10.5 = 7.3


def cover_boss_positions() -> list[tuple[float, float]]:
    """(x, y) of the 4 bosses the hip cover bolts onto (insert tops at z = BOSS_TOP_Z)."""
    return [(bx, by) for bx in (P.PELVIS_BOSS_X, -P.PELVIS_BOSS_X) for by in (P.PELVIS_BOSS_Y, -P.PELVIS_BOSS_Y)]


BOSS_TOP_Z = P.INSERT_M3.hole_depth + 2.0      # 8.5
BOSS_R = P.INSERT_M3.hole_diameter / 2 + P.INSERT_M3.wall_min + 0.3   # 4.6 (Ø9.2)


def build_pelvis() -> CoguPart:
    """Flat plate holding the two yaw servos (bodies up, horns down) with 4 M3 inserts
    on bosses to bolt the hip cover on. Boss positions clear the yaw servo bodies."""
    plate = Box(P.PELVIS_DEPTH, P.PELVIS_WIDTH, PELVIS_THICKNESS, align=(Align.CENTER, Align.CENTER, Align.MAX))
    plate = plate.fillet(6.0, plate.edges().filter_by(Axis.Z))
    # corners trimmed (they would only catch on things)
    plate = plate & Cylinder(P.PELVIS_CORNER_TRIM_R, 40, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(
        Location((P.PELVIS_TRIM_X, 0, 0)))
    boss_h = BOSS_TOP_Z
    boss_r = BOSS_R
    inserts: list[InsertHole] = []
    solid: Part = plate
    cutters: Part | None = None
    for bx in (P.PELVIS_BOSS_X, -P.PELVIS_BOSS_X):
        for by in (P.PELVIS_BOSS_Y, -P.PELVIS_BOSS_Y):
            boss = Cylinder(boss_r, boss_h, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((bx, by, 0)))
            solid = solid + boss
            loc = Location((bx, by, boss_h)) * Location((0, 0, 0), (180, 0, 0))   # insert axis pointing down
            inserts.append(InsertHole(loc))
            c = insert_hole_cutter(loc)
            cutters = c if cutters is None else cutters + c
    for sy in (P.HIP_SPACING / 2, -P.HIP_SPACING / 2):
        # yaw servo: servo frame rotated so +Y (shaft) -> -Z, X (body length) -> +X
        horn_hole = Cylinder(K.HORN_HOLE_D / 2, 20, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Location((0, sy, 0)))
        recess = Cylinder(PELVIS_RECESS_R, PELVIS_THICKNESS + PELVIS_RECESS_CEILING + 0.01,
                          align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, sy, -PELVIS_THICKNESS - 0.01)))
        cutters = cutters + horn_hole + recess
        for loc in sts3215.mount_hole_locations("horn"):
            x_s, _, z_s = loc.position
            # servo X -> pelvis X (body runs backwards from the axis: flip sign so the body is behind), Z -> Y
            hole = Cylinder(P.M2_CLEARANCE_HOLE / 2, 20, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            cutters = cutters + hole.moved(Location((-x_s, sy + z_s, 0)))
    solid = solid - cutters
    masses = [(f"hip_yaw_servo_{i}", S.mass_g, Vector(-((S.x_min + S.x_max) / 2), sy, S.case_height / 2))
              for i, sy in enumerate((P.HIP_SPACING / 2, -P.HIP_SPACING / 2))]
    return CoguPart(
        name="pelvis",
        solid=solid,
        print_rotation=Rotation(0, 0, 0),
        print_notes="Bosses up, flat face on the bed. Heat-set the 4 M3 inserts after printing.",
        insert_holes=inserts,
        attached_masses=masses,
    )


def build_yaw_link() -> CoguPart:
    """Paddle under the yaw horn + plate + housing for the hip-roll servo (shaft along +X)."""
    # horn paddle, horizontal: built as a vertical paddle then laid flat
    pad = Cylinder(YAW_PADDLE_RADIUS, (-K.HORN_PLATE_Y0) - YAW_PLATE_Z1 + 0.01,
                   align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, YAW_PLATE_Z1 - 0.01)))
    plate = Box(2 * K.HOUSING_X_HALF + 2, 2 * K.HOUSING_X_HALF + 2, YAW_PLATE_Z1 - YAW_PLATE_Z0,
                align=(Align.CENTER, Align.CENTER, Align.MIN))
    plate = plate.fillet(4.0, plate.edges().filter_by(Axis.Z)).moved(Location((0, 0, YAW_PLATE_Z0)))
    # roll servo housing: housing frame (Y = shaft, Z = body) -> yaw-link frame (X = shaft, −Z = body).
    # Window over the bus sockets: the plugs stand in the gap to the U's shifted rear paddle.
    housing, cutters = servo_housing(bus_window=True)
    def to_yaw(p: Part) -> Part:
        """housing +Y -> +X (shaft forward), housing +Z -> -Z (body hangs down), housing +X -> +Y."""
        p = p.rotate(Axis.Z, -90)      # +Y -> +X, +X -> -Y
        p = p.rotate(Axis.X, 180)      # +Z -> -Z, -Y -> +Y
        return p.moved(Location((ROLL_AXIS_X, 0, ROLL_AXIS_Z)))
    roll_axis_x = ROLL_AXIS_X
    housing = to_yaw(housing)
    cutters = to_yaw(cutters)
    solid = pad + plate + housing
    # 4 × M3 holes up through housing wall + plate + paddle into the yaw horn (vertical), for the bag's M3 × 6 from
    # below. Under the plate is the roll servo's pocket (its ceiling 2.4 mm below the plate), so each hole is
    # counterbored up from the pocket to 3.0 mm under the horn face (tip flush with the horn's 2.5 mm flange) and the
    # head sits inside the plate, clear of the roll servo. The screws go in with the pocket still EMPTY: a long
    # Phillips reaches them through 4 access holes in the housing's far wall.
    r = S.horn_hole_pcd / 2
    horn_face = -K.HORN_PLATE_Y0
    seat_z = horn_face - (P.HUB_SCREW_FEETECH.shank - P.HORN_THREAD_DEPTH)
    bb = housing.bounding_box()
    pocket_ceiling = YAW_PLATE_Z0 - P.LINK_WALL
    for dx, dy in ((r, 0), (-r, 0), (0, r), (0, -r)):
        hole = Cylinder(P.M3_HUB_CLEARANCE_HOLE / 2, 14, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(
            Location((dx, dy, (horn_face + YAW_PLATE_Z1) / 2)))
        cbore = Cylinder(P.HUB_SCREW_FEETECH.counterbore / 2, seat_z - pocket_ceiling + 1.0,
                         align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((dx, dy, seat_z)))
        access = Cylinder(YAW_DRIVER_ACCESS_D / 2, 3 * P.LINK_WALL, align=(Align.CENTER, Align.CENTER, Align.CENTER)
                          ).moved(Location((dx, dy, bb.min.Z)))
        cutters = cutters + hole + cbore + access
    # pocket in the paddle's top for the head of the yaw horn's centre screw (Ø7 keeps 0.5 mm to the counterbores)
    cutters = cutters + Cylinder(YAW_CENTRE_POCKET_D / 2, P.HORN_CENTRE_POCKET_DEPTH + 0.5,
                                 align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0, 0, horn_face + 0.5)))
    solid = solid - cutters
    servo_com = Vector(roll_axis_x + S.y_back_face / 2, 0, ROLL_AXIS_Z - (S.x_min + S.x_max) / 2)
    return CoguPart(
        name="hip_yaw_link",
        solid=solid,
        print_rotation=Rotation(180, 0, 0),
        print_notes="Upside down: horn-disc face on the bed, housing prints as a tower. Supports under "
                    "the plate ring around the disc (3.8 mm gap).",
        attached_masses=[("hip_roll_servo", S.mass_g, servo_com)],
    )


def build_roll_link() -> CoguPart:
    """U bracket around the roll servo: the horn paddle (front) runs down to the bottom beam, which houses the
    hip-pitch servo (shaft along +Y); the bearing paddle (rear) only rings the 688ZZ and hangs from an outboard
    bridge to the front paddle, so nothing sits behind the pitch axis where the thigh swings back."""
    front = paddle(K.HORN_PLATE_Y0, K.HORN_PLATE_Y1, ROLL_LINK_BEAM_TOP - 2.0, 0.0)
    rear = paddle(ROLL_REAR_Y0, ROLL_REAR_Y1, ROLL_REAR_PADDLE_BOTTOM, 0.0)
    pcut = horn_paddle_cutters(K.HORN_PLATE_Y0, K.HORN_PLATE_Y1, 0.0) + bearing_paddle_cutter(ROLL_REAR_Y1, 0.0)
    # paddles were built with Y as the axis; the roll axis is X: rotate −90° about Z (+Y -> +X)
    front, rear, pcut = (s.rotate(Axis.Z, -90) for s in (front, rear, pcut))

    # pitch housing: housing frame (Y shaft, Z body, X across) -> roll frame (Y shaft, +X body, Z across)
    # window over the pitch servo's bus sockets (they look outboard, at the thigh's bearing paddle)
    housing, cutters = servo_housing(open_top=PITCH_HOUSING_OPEN, bus_window=True)
    housing = housing.rotate(Axis.Y, 90).moved(Location((PITCH_AXIS_X, PITCH_AXIS_Y, PITCH_AXIS_Z)))
    cutters = cutters.rotate(Axis.Y, 90).moved(Location((PITCH_AXIS_X, PITCH_AXIS_Y, PITCH_AXIS_Z)))
    # outboard bridge (-Y on the right leg) from the rear paddle to the front one, with a web into each paddle
    z0, z1 = ROLL_BRIDGE_Z0, ROLL_BRIDGE_Z1
    bridge = Box(K.HORN_PLATE_Y1 - ROLL_REAR_Y0, ROLL_BRIDGE_Y1 - ROLL_BRIDGE_Y0, z1 - z0,
                 align=(Align.MIN, Align.MIN, Align.MIN)).moved(Location((ROLL_REAR_Y0, ROLL_BRIDGE_Y0, z0)))
    bridge = bridge.fillet(2.0, bridge.edges().filter_by(Axis.X))
    for x0, x1 in ((ROLL_REAR_Y0, ROLL_REAR_Y1), (K.HORN_PLATE_Y0, K.HORN_PLATE_Y1)):
        web = Box(x1 - x0, (-K.PADDLE_RADIUS + 2.0) - (ROLL_BRIDGE_Y0 + 1.0), z1 - z0,
                  align=(Align.MIN, Align.MIN, Align.MIN)).moved(Location((x0, ROLL_BRIDGE_Y0 + 1.0, z0)))
        bridge = bridge + web
    solid = front + rear + bridge + housing - (pcut + cutters)
    servo_com = Vector(PITCH_AXIS_X + (S.x_min + S.x_max) / 2, PITCH_AXIS_Y + S.y_back_face / 2, PITCH_AXIS_Z)
    return CoguPart(
        name="hip_roll_link",
        solid=solid,
        print_rotation=Rotation(0, 0, 0),
        print_notes="Beam (pitch housing) flat on the bed, front arm up. Tree supports under the outboard bridge and "
                    "the rear paddle (flat underside 56 mm above the bed) and under the front arm root.",
        attached_masses=[("hip_pitch_servo", S.mass_g, servo_com)],
    )
