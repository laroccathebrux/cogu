"""Cogu — all dimensions in millimetres, masses in grams, angles in degrees.

Single source of truth. Every part, export and design-rule check reads from here.
Values come from docs/decisions/ADR-000-project-brief.md (§3 hardware constitution,
§4 anatomy) and from measuring the Feetech ST3215 STEP model published by Waveshare
(https://www.waveshare.com/wiki/ST3215_Servo, ST3215-3D.zip, drawing SCS215 2022-06-08).
"""

from dataclasses import dataclass

# ---------------------------------------------------------------------------
# Robot anatomy (§4)
# ---------------------------------------------------------------------------
THIGH_LENGTH = 60.0         # hip-pitch axis -> knee axis
SHIN_LENGTH = 60.0          # knee axis -> ankle axis
FOOT_HEIGHT = 26.0          # ground -> ankle axis (brief said 15; the shin housing corner sweeps r≈19.8 mm around the ankle, plus 5 mm sole)
HIP_SPACING = 40.0          # distance between the two hip-yaw axes
LEG_GAP = 10.0              # minimum lateral gap between the two legs' inner fork plates at rest
MASS_TARGET_G = 1200.0

# Digitigrade ("gull-wing" / bird) rest pose: thigh goes BACKWARD and down from the hip,
# the knee sticks out BEHIND the hip, the shin comes forward and down, the ankle sits
# behind the foot centre. Positive pitch = distal end swings forward (see assembly.py).
REST_HIP_PITCH_DEG = -35.0
REST_KNEE_DEG = 70.0
REST_ANKLE_DEG = -35.0

# Joint ranges used by the simulator (absolute, 0 = straight leg). They must stay inside the
# collision-free intervals measured by `uv run python -m cad.check_envelopes` (exact solid
# overlaps, run in CI). Measured on 2026-10-25 (hip_pitch back to -125 since 2026-11-02): hip_pitch -90..+20, knee -30..+95,
# ankle -85..+85, hip_roll beyond ±60, hip_yaw ≈ ±40 (one leg turning, the other straight).
JOINT_RANGES_DEG = {
    # hip_yaw is ASYMMETRIC: the knee sits ~65 mm behind the yaw axis and the legs are only
    # LEG_GAP apart, so turning the knee INBOARD collides with the other leg after ~10°, while
    # turning it outboard is free to ~35°. Given for the RIGHT leg (+ = knee outboard); the
    # assembly mirrors it for the left leg.
    "hip_yaw": (-7.0, 30.0),
    "hip_roll": (-35.0, 35.0),
    # forward limit: thigh housing corners meet the hip-pitch beam. Back: -120 since 2026-11-02 (was -85: the thigh met
    # the roll U's rear paddle from -95; now free to -125 with the leg straight, the foot then meets the drum, and to
    # -135 with the knee bent, where the thigh meets the yaw / roll links). The get-up rises from the back at -120.
    # -130 since 2026-11-03: sitting nearly on the floor (sim/playground/README, "Sentar quase no chão").
    "hip_pitch": (-130.0, 15.0),
    "knee": (0.0, 90.0),          # shin cheeks meet the thigh housing beyond ~95°
    # +82 since 2026-11-03 (was +45; free to +85): the seated pose, toes up towards the shin. Coupled limit: with the
    # knee folded past ~60° an ankle above ~60° brings the foot into the thigh (the seat path never does that).
    "ankle": (-75.0, 82.0),
}

# ---------------------------------------------------------------------------
# Printing constraints (§3) — Bambu Lab A1 Mini, 0.4 mm nozzle
# ---------------------------------------------------------------------------
PRINTER_BED = (180.0, 180.0, 180.0)
MAX_PART_DIMENSION = 160.0
NOZZLE = 0.4
LAYER_HEIGHT = 0.2
WALL_MIN = 1.2              # 3 perimeters × 0.4 mm
WALL_STRUCTURAL = 2.4       # 6 perimeters — around bearings and horns
# Checked on the A1 Mini (PETG, 2026-11-12/13): the 688ZZ presses into the Ø16.2 seat with a little force and stays
# put (bearing_test). The fit_test's small pin (Ø6) is snug at +0.1 and free at +0.3: small holes come out tighter
# than big ones, so its numbers don't carry over to the Ø16 seats. The sliding fits wait for the servo_fit_test.
CLEARANCE_TIGHT = 0.2       # press-ish fits, on the diameter (the 688ZZ seats)
CLEARANCE_LOOSE = 0.3       # sliding fits, per side (servo body in its housing, fork vs servo discs)
MATERIALS = ("PETG", "PLA")
# Exceptions to the PLA/PETG rule, per part (ADR-002, 2026-10-30), only for the phone bubble:
#   ribs in PCTG (a tougher copolyester that prints like PETG on the A1 Mini; silver),
#   ground-contact covers in TPU 95A (impact absorption and grip for getting up; black, replaceable).
MATERIAL_EXCEPTIONS = {"phone_guard_bubble": "PCTG", "phone_guard_tpu": "TPU"}
PCTG_DENSITY_G_CM3 = 1.23
TPU_DENSITY_G_CM3 = 1.21
PETG_DENSITY_G_CM3 = 1.27
INFILL_MASS_FACTOR = 0.55   # printed solid mass ≈ CAD volume × density × this (walls + 25 % infill)

# ---------------------------------------------------------------------------
# Fasteners (§3)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class HeatInsert:
    name: str = "M3 x 5.7 (OD 4.6)"
    thread: str = "M3"
    outer_diameter: float = 4.6
    length: float = 5.7
    hole_diameter: float = 4.0
    hole_depth: float = 6.5
    chamfer: float = 0.5
    wall_min: float = 2.0       # minimum material around the hole


INSERT_M3 = HeatInsert()

M3_SCREW_LENGTHS = (8.0, 12.0, 16.0)   # the ONLY M3 lengths allowed in the BOM
M3_CLEARANCE_HOLE = 3.4
M3_HEAD_DIAMETER = 5.5          # socket head cap
M3_HEAD_HEIGHT = 3.0

# Servo screws: the original Feetech M2 screws (self-tapping into PETG)
M2_PILOT_HOLE = 1.8             # for M2 self-tapping into PETG/PLA
M2_CLEARANCE_HOLE = 2.4
M2_HEAD_DIAMETER = 3.8
M2_HEAD_HEIGHT = 1.6

# Back-disc screws (2026-11-28). The STS3215's back (idler) disc is aluminium with 4 × M3 THREADED through-holes on
# PCD 14 in a 2.1 mm flange (Feetech STS3215 spec A/0, p. 7 "4-M3"); the back hub is bolted to it with M3 machine
# screws, not M2 self-tapping ones. The bag's M3 screw, measured with a caliper (2026-11-28): thread Ø2.9, head
# Ø5.0 × 2.3, shank 5.5 (sold as M3 × 6). Behind the flange is the servo's back cover, which turns relative to the
# disc, so the screw tip may pass the flange by a hair only: the material under the head is
# shank − flange − BACK_DISC_SCREW_TIP, which also gives the full 2.1 mm of thread.
BACK_DISC_THREAD_DEPTH = 2.1    # M3 thread through the back disc's flange (datasheet; the CAD disc is 2.2)
BACK_DISC_SCREW_TIP = 0.1       # how far the screw tip may pass the flange, towards the servo's back cover
M3_HUB_CLEARANCE_HOLE = M3_CLEARANCE_HOLE   # 3.4: the 2.9 thread passes free in PETG
# The disc's Ø9 boss (1.0 mm, spec p. 7) faces OUT, towards the hub (photo 2026-11-28), and every hub has a pocket
# for it. The disc's own centre screw (spec p. 6: "PA3.0X5" self-tapping into the Ø6 idler shaft; on the user's
# servos a Phillips head on a washer, ~Ø5.5 head on a ~Ø6.5 washer estimated from the photo, height NOT measured)
# is OPTIONAL: each servo's bag has one centre screw and it goes on the HORN. Without it the disc still can't leave
# its shaft: the hub is bolted to it, the hub's stub is pressed into the 688ZZ, and the bearing's outer ring sits
# against the paddle's 1 mm lip (at most FORK_CLEARANCE of travel, if the press slips). With it, the head goes in
# a second, narrower pocket under the boss pocket, as deep as the plate allows (1 mm left over the stub's root,
# which backs it): the 4 mm hubs take a head + washer up to Ø6.5 × 2.0 above the boss (a low head; the kit's
# washer screw probably does not fit), the 10 mm roll hub up to Ø6.9 × 3.0.
BACK_DISC_BOSS_POCKET_D = 9.6           # boss Ø9 + 0.6
BACK_DISC_BOSS_POCKET_DEPTH = 1.3       # boss 1.0 + 0.3
BACK_DISC_SCREW_POCKET_D = 7.0          # head/washer pocket (keeps ≥ 0.4 mm to the M3 counterbores)
BACK_DISC_SCREW_POCKET_MAX_DEPTH = 3.0  # below the boss pocket, where the plate allows
BACK_DISC_SCREW_POCKET_FLOOR = 1.0      # plastic left between that pocket and the stub's root


@dataclass(frozen=True)
class HubScrew:
    name: str
    shank: float                # under the head
    head_diameter: float        # largest head allowed
    head_height: float          # tallest head allowed
    counterbore: float          # printed counterbore Ø (head + ~0.6; FDM small holes come out tight)

    @property
    def under_head(self) -> float:
        """Hub material between the head and the back disc, so the tip stops BACK_DISC_SCREW_TIP past the flange."""
        return self.shank - BACK_DISC_THREAD_DEPTH - BACK_DISC_SCREW_TIP


# Horn side: the aluminium horn has the same 4 × M3 on PCD 14 in a 2.5 mm flange (spec p. 7) and is held on the
# 25T spline by an M3 × 6 centre screw (spec p. 6) whose head stands on the horn's outer face. The bag's M3 × 6 goes
# through the 3 mm horn plate (HORN_PLATE_THICKNESS) with its head outside: 5.5 = 3.0 + 2.5, the tip ends flush with
# the flange. Every horn plate has a centre hole that clears that head (and lets a driver reach it).
HORN_THREAD_DEPTH = 2.5
HORN_CENTRE_HOLE_D = 8.0
HORN_CENTRE_POCKET_DEPTH = 3.0   # where the plate is thicker (yaw link): head 2.3 + 0.7
# The bag's own screw: shank 5.5 needs 3.3 mm under the head, more than the 4 mm hub plate can give below a
# counterbore. It fits the roll hub (10 mm plate). The pitch/knee/ankle hubs take a bought M3 × 4 pan or button head
# (ISO 7045 / ISO 7380 / DIN 7985: head ≤ Ø5.7 × 2.2; not a socket cap, 3 mm tall): 1.8 mm under the head.
HUB_SCREW_FEETECH = HubScrew("M3 × 6 do saquinho do servo (cabeça Ø5,0 × 2,3)", shank=5.5, head_diameter=5.0,
                             head_height=2.3, counterbore=5.6)
HUB_SCREW_M3X4 = HubScrew("M3 × 4 cabeça panela ou abaulada (Ø ≤ 5,7, altura ≤ 2,2)", shank=4.0, head_diameter=5.7,
                          head_height=2.2, counterbore=6.0)

# ---------------------------------------------------------------------------
# Bearing 688ZZ (§3) — on the side opposite the servo horn
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Bearing:
    name: str = "688ZZ"
    outer_diameter: float = 16.0
    inner_diameter: float = 8.0
    width: float = 5.0
    seat_diameter: float = 16.0 + CLEARANCE_TIGHT   # printed pocket
    # Printed stub inside the 8 mm bore: a light press, so the inner ring turns with the hub and nothing spins on
    # the plastic. The plain Ø(8 − 0.15) stub slid in freely (user's test fit, 2026-11-28); now a Ø7.9 core with
    # 3 axial crush ribs that reach Ø8.2 and get shaved by the steel ring as it goes on (they forgive the printer's
    # ±0.1 better than a plain Ø8.1 cylinder, and press without splitting the layers). 45° lead-in at the tip.
    stub_core_diameter: float = 7.9
    stub_rib_diameter: float = 8.2                  # over the rib crests (0.2 interference on the bore)
    stub_ribs: int = 3
    stub_rib_radius: float = 0.5                    # each rib is a Ø1 round, ~0.7 mm wide where it meets the core
    stub_chamfer: float = 0.6                       # lead-in at the tip, on the rib crests (0.45 on the core)


BEARING_688 = Bearing()

# ---------------------------------------------------------------------------
# O-rings for foot grip (§3) — nitrile, off the shelf
# ---------------------------------------------------------------------------
ORING_CS = 3.0                  # cross-section
ORING_ID = 25.0                 # inner diameter (25 × 3 mm NBR, very common)
ORING_GROOVE_WIDTH = ORING_CS + 0.2
ORING_GROOVE_DEPTH = 2.0        # ring stands 1 mm proud of the sole
ORINGS_PER_FOOT = 2

# ---------------------------------------------------------------------------
# Feetech STS3215 — measured from ST3215.step (Waveshare). Servo-local frame:
#   origin = output-shaft axis ∩ horn-side case face
#   +Y = shaft axis, pointing out through the horn
#   +X = along the body, from the horn end towards the back end
#   Z  = across the body width
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class ServoSTS3215:
    name: str = "Feetech STS3215"
    mass_g: float = 55.0
    body_length: float = 45.22          # X
    body_width: float = 24.72           # Z
    case_height: float = 28.75          # Y, back case face -> horn-side case face
    shaft_from_horn_end: float = 10.11  # X distance horn-end face -> shaft axis
    corner_radius: float = 2.0
    # horn side (+Y)
    horn_hub_diameter: float = 6.0
    horn_hub_height: float = 2.2        # case face -> underside of the horn disc
    horn_disc_diameter: float = 19.2
    horn_disc_thickness: float = 2.5
    horn_hole_pcd: float = 14.0         # 4 holes at 0/90/180/270° (M3 threads in the horn and the back disc)
    horn_hole_diameter: float = 2.5     # Ø of the horn's tapped M3 holes as modelled (servo model only)
    horn_top_height: float = 4.7        # case face -> top of horn disc (2.2 + 2.5)
    # back side (−Y): idler disc with the same 4-hole pattern
    back_boss_height: float = 1.55      # case face -> mounting bosses on the back cover
    back_disc_diameter: float = 19.2
    back_disc_thickness: float = 2.2
    back_disc_bottom: float = 3.8       # back case face -> underside of back disc (incl. bosses)
    # mounting pilot holes (Ø1.6 in the servo, for M2 self-tapping screws), axis along Y
    mount_hole_diameter: float = 1.6
    mount_hole_z: float = 10.25         # ± across the width (20.5 mm apart)
    mount_holes_x_horn_side: tuple = (8.3, 29.0)    # X from shaft axis, on the horn-side face
    mount_holes_x_back_side: tuple = (8.3, 32.75)   # X from shaft axis, on the back face
    # the two bus sockets (5264, 3 pins) sit side by side across the width on the BACK face; plugs go in along −Y.
    # From a product photo (2026-10-30), ±1–2 mm: to measure on a real servo.
    bus_socket_x: tuple = (11.6, 16.5)            # X from shaft axis
    bus_socket_half_width: float = 10.1           # |Z| reach of the pair
    # overall envelope along Y (from the horn-side case face)
    total_height: float = 28.75 + 3.8 + 4.7  # back disc bottom -> horn disc top = 37.25
    # --- actuator model for the simulator (2026-10-30). A DC motor behind a 1:345 gearbox, driven by the
    # servo's own position loop: torque = stall · clip(PD) − (stall / no-load speed) · ω. MuJoCo builds it from
    # a position actuator (the saturated PD, forcerange = ±stall) plus joint damping (the back-EMF term), so
    # the available torque falls to 0 at the no-load speed. Datasheet values at 7.4 V; the battery sags from
    # 8.4 to ~7.0 V, which scales stall torque and speed together (their ratio, the damping, stays put).
    stall_torque_nm: float = 1.91       # 19.5 kg·cm
    no_load_speed_rad_s: float = 4.72   # 0.222 s / 60°
    gear_friction_nm: float = 0.05      # Coulomb friction at the output (estimate; to be measured)
    armature_kgm2: float = 0.01         # rotor inertia × 345² (estimate; to be measured)
    bearing_damping: float = 0.02       # mechanical viscous friction, N·m·s/rad
    pos_kp: float = 8.0                 # N·m/rad before saturation: full torque at ~14° of error
    pos_kv: float = 0.3                 # the position loop's D term, N·m·s/rad

    @property
    def back_emf_damping(self) -> float:
        return self.stall_torque_nm / self.no_load_speed_rad_s

    @property
    def x_min(self) -> float:
        return -self.shaft_from_horn_end

    @property
    def x_max(self) -> float:
        return self.body_length - self.shaft_from_horn_end

    @property
    def y_back_face(self) -> float:
        return -self.case_height

    @property
    def y_back_disc_bottom(self) -> float:
        return -self.case_height - self.back_disc_bottom


SERVO = ServoSTS3215()

# ---------------------------------------------------------------------------
# Leg link layout (thigh and shin share the same design)
#   - each link houses the servo of its DISTAL joint (knee servo in the thigh,
#     ankle servo in the shin), shaft at the link's lower axis, body pointing up;
#   - the link's upper end is a fork: a horn plate on one side, a 688ZZ plate on the
#     other, straddling the servo of the PROXIMAL joint (housed in the part above).
# ---------------------------------------------------------------------------
LINK_WALL = 2.4                 # wall around the servo pocket
HORN_PLATE_THICKNESS = 3.0      # plate screwed to the servo horn (the bag's M3 × 6, heads outside)
BEARING_PLATE_THICKNESS = 6.0   # plate holding the 688ZZ (5 mm) + 1 mm lip
BACK_HUB_PLATE_THICKNESS = 4.0  # printed hub bolted to the back disc (M3 × 4 heads counterbored 2.2 mm)
BACK_HUB_STUB_LENGTH = 5.0      # ribbed stub that presses into the bearing (BEARING_688.stub_*)
FORK_CLEARANCE = 0.8            # gap between fork plates and servo discs
# The STS3215's two bus sockets are on its BACK face, ~14 mm from the shaft (hardware/wiring). At the hip roll
# the U's rear paddle covers them over the whole range (8.6 mm from the case face), so that paddle sits this much
# further back, on a longer back hub (`back_hub_roll`). The leg stays put: the paddle hangs from the outboard bridge
# below (hip.py). 6 mm is a guess for a 5264 plug plus the cable bend (14.6 mm in all): to revisit once the plug
# is measured.
ROLL_REAR_PADDLE_SHIFT = 6.0
# 2026-11-02: the rear paddle no longer runs down to the pitch beam (the thigh met it from hip pitch -95°); an outboard
# bridge at the roll axis height joins it to the front paddle (hip.py). Section 5 × 16 mm: under a fall-sized load at
# the bearing (10× the leg's weight) ~20 MPa in PETG.
ROLL_BRIDGE_THICKNESS = 5.0
ROLL_BRIDGE_HEIGHT = 16.0

# ---------------------------------------------------------------------------
# Hip (pelvis + yaw link + roll link)
# ---------------------------------------------------------------------------
PELVIS_WIDTH = 85.0            # the 4 body bosses must clear the yaw servo bodies (|y| ≤ 32.4)
PELVIS_DEPTH = 50.0
PELVIS_THICKNESS = 6.0
YAW_LINK_THICKNESS = 4.0

PELVIS_TRIM_X = -5.0            # plate corners trimmed to PELVIS_CORNER_TRIM_R about this vertical axis
PELVIS_CORNER_TRIM_R = 50.0
PELVIS_BOSS_Y = 37.7            # hip-cover screw bosses (Ø9.2) start 0.7 mm outboard of the yaw servo bodies
PELVIS_BOSS_X = 8.0             # close to the yaw axes so the cover's front battery bay is free (x > 13)

# ---------------------------------------------------------------------------
# Foot
# ---------------------------------------------------------------------------
# 2026-11-01: 65 × 52 -> 130 × 67 mm (45 mm more heel, 20 mm more toe, 15 mm wider outwards). The foot study
# (sim/playground/foot_study.py, README "Estudo do pé") widened the tilt the feet alone can catch from 55° to 75°
# face up and 35° to 45° face down, and walking v9 on it holds 37 of 40 pushes (21 on the old foot).
FOOT_LENGTH = 130.0
FOOT_WIDTH = 67.0               # must cover the 51 mm ankle fork (horn plate .. bearing plate)
FOOT_OUTSET = 7.5               # sole centre outboard of the fork centre line: the extra width grows outwards only,
                                # so the inner edges stay 9 mm apart at rest
FOOT_CORNER_RADIUS = 15.0
FOOT_SOLE_THICKNESS = 5.0
ANKLE_X_FROM_HEEL = 67.0        # ankle axis 2 mm ahead of the foot centre (old foot: 22, behind it)
# The foot's contact switches: 6×6×5 mm tactile (bought), button Ø3.43 (measured 2026-11-13), 2 per foot. The body
# sits in a pocket open on the underside of the sole, button down, base against a 1.3 mm ceiling (the ground's push
# goes into the sole, not into glue), legs up through two slots. The button ends `past_orings` beyond the O-rings
# (which stand ORING_CS - ORING_GROOVE_DEPTH = 1 mm proud), so standing presses it (travel ~0.25 mm).
FOOT_SWITCH = dict(body=6.0, body_h=3.5, total_h=5.0, button_d=3.43, leg_pitch=6.5, past_orings=0.3)
FOOT_SWITCHES_PER_FOOT = 2

# ---------------------------------------------------------------------------
# Phone mount (ADR-002). Pelvis frame: origin between the hip-yaw axes on the yaw servos'
# horn face, +Z up, +X forward. Above the pelvis plate (z > 0) nothing of the legs swings,
# so the hip cover and the phone cradle only have to clear the two yaw servo bodies
# (x −35.1 … +10.1, |y| 7.6 … 32.4, z ≤ 28.75; back discs Ø19.2 on the yaw axes up to z 32.55).
# ---------------------------------------------------------------------------
# The phone the robot carries: the first prototype's, an iPhone 15 Pro Max without a case (Apple's
# dimensions; corner radius estimated). Edit to yours: the cradle is generated from these numbers. The
# training env randomises mass and centre of mass over PHONE_ENVELOPE. Was an iPhone 15-class phone
# (147.6 × 71.6 × 8.3 mm, 190 g) until 2026-10-30.
PHONE = dict(height=159.9, width=76.7, thickness=8.25, mass_g=221.0, corner_r=10.0)
PHONE_ENVELOPE = dict(height=(145.0, 165.0), width=(70.0, 78.0), thickness=(7.5, 9.5), mass_g=(165.0, 230.0))
PHONE_X = 12.0                  # phone mid-plane: ahead of the yaw axes, which pulls the CoM over the feet
# rear camera module (robot's left), centre of the main lens and LiDAR from the top / side edge; the 15 Pro Max
# plateau is ~40 mm square and ~4 mm proud (estimates, to be measured on the phone)
PHONE_CAMERA = dict(from_top=25.0, from_left_edge=25.0, bump=(40.0, 40.0, 4.0))
# Hip cover: open-bottom box over the yaw servos, bolted to the 4 pelvis bosses through screw tubes
# (M3 × 8 from the top, heads at the bottom of Ø6.5 counterbores). Holds the battery (front) and the
# "spinal cord" board (rear).
COVER_SHAPE = "round"           # "round": a drum under the bubble (its base ring sits flush on the rim); "box": the first cover
COVER_CENTER_X = -2.0           # drum axis (= the bubble's centre)
COVER_RADIUS = None             # None: the bubble's outer radius at the deck height (53.6 mm for the 150 mm bubble)
COVER_X = (-48.5, 34.0)         # box cover: rear / front outer faces
COVER_TOP_Z = 40.0
COVER_WALL = 2.4
COVER_DECK = 3.0
COVER_CORNER_R = 10.0
COVER_TUBE_WEB = 3.0            # material under the screw head, above the pelvis boss
COVER_CRADLE_INSERTS_X = (-14.0, 0.0)   # 2 M3 inserts on the centre line (between the yaw servos)
COVER_SWITCH = None             # the drum leaves no side spot clear of the screw tubes: switch position to settle in hardware
# COVER_SWITCH = dict(d=12.0, x=-41.0, z=22.0)   # box cover: power switch through the left wall
# Phone cradle: base plate on the cover deck + two C-rails gripping the phone's long edges.
# The phone slides in from the top; the top third stays free for the camera module and buttons.
CRADLE_BASE = 6.0
CRADLE_BASE_X = (-20.0, 22.0)
# The servo driver board rides on a tongue of the cradle base behind the phone, inside the bubble:
CRADLE_TONGUE = dict(x0=-34.0, half_width=33.0)       # base extension behind the cradle (clear of the bubble's base ring)
CRADLE_DRIVER_POSTS = dict(y=29.0, width=6.0, thickness=4.0)   # two posts the board screws onto
CRADLE_RAIL_HEIGHT = 85.0       # above the base
CRADLE_WALL = 2.4
CRADLE_LIP = 3.0                # rail lips overlap the phone faces by this much
CRADLE_CLEARANCE = 0.4
CRADLE_CABLE_SLOT = 16.0        # slot under the phone's USB-C port

# Phone guard (fall protection, under study 2026-10-30). None = no guard (current robot);
# "frame" = printed frame around the phone; "bubble" = egg of printed ribs around the phone.
# `uv run python -m cad.export --guard frame|bubble` builds a variant without changing this default.
PHONE_GUARD = "bubble"          # chosen 2026-10-30 (ADR-002): 150 mm rib bubble
GUARD_FRAME = dict(bar=5.0, depth_beyond_phone=8.0, top_clearance=12.0, side_clearance=0.5)
# 2026-10-30, iPhone 15 Pro Max: radius_z 100 -> 108 (the 160 mm phone pierced the shell); the centre rises with it
# (centre_z = 40 + 0.7 · radius_z) so the base still meets the drum at R 53.6. Min gap phone / camera bump to the
# PCTG and the TPU: 5.7 mm. Ribs: the front opening widened from 60° to 90° (ribs at ±45°): at ±30° the left
# front rib covered ~13 % of the rear camera's view (and the LiDAR next to it). The rear gap (165° / 195°) still
# shows the driver board's OLED.
GUARD_BUBBLE = dict(center_x=-2.0, center_z=115.6, radius_xy=75.0, radius_z=108.0, wall=3.0,
                    rib_width=6.0, rib_azimuths=(45.0, 105.0, 165.0, 195.0, 255.0, 315.0),
                    hoop_z=(115.6,), hoop_height=6.0, base_ring=6.0)
# Bubble ↔ drum twist lock (bayonet, 2026-10-30): the bubble comes off every time the phone goes in or out, so
# no tools. A short skirt hangs from the bubble's base ring over the outside of the drum; L-slots in it catch
# lugs on the drum's wall. Lower the bubble with the slots over the lugs, turn it clockwise (seen from above)
# by `twist_deg`: a detent bump on each slot's lower edge clicks over the lug and keeps it from turning back.
# Angles are azimuths about the drum axis, 0 = forward (+X), counter-clockwise from above.
# Lugs unevenly spaced: the ribs are no longer 120°-symmetric, so the bubble must go on one way only.
GUARD_LOCK = dict(lug_azimuths=(0.0, 110.0, 240.0), lug_arc_deg=9.0, lug_height=3.0, lug_depth=1.5, lug_z=33.0,
                  skirt_bottom_z=30.0, skirt_wall=2.0, clearance=0.3, twist_deg=15.0,
                  detent=0.6, detent_arc_deg=2.0, collar_height=2.5)   # collar: solid ring joining skirt and base ring
# TPU covers on the bubble's ground-contact parts (press-fit "tyres", printed in TPU 95A):
# C-section on each hoop (lips over its top and bottom edges), outer sleeve + top lip on the base ring,
# and a cap over the crown. None to leave them out.
GUARD_TPU = dict(thickness=2.0, lip=1.5, crown_cap=12.0)   # 2.5 mm weighed 50 g

# Print colours (2026-10-30, "option 3"): light printed parts so the black servos read as joints, one coral
# accent on the feet and on the drum's rim (a filament change), silver PCTG bubble, black TPU covers.
# rgba strings for the MJCF; the 3D comparison page uses the same palette.
PALETTE = dict(printed="0.91 0.92 0.93 1", accent="0.88 0.40 0.29 1", servo="0.09 0.09 0.10 1",
               pctg="0.78 0.80 0.82 1", tpu="0.08 0.08 0.09 1", phone="0.07 0.07 0.08 1")
ACCENT_PARTS = ("foot",)        # printed in the accent colour (the drum's rim too, as a colour change)

# Electronics (bought parts). Positions are box centres in the pelvis frame.
# Battery: 2S LiPo standing on its long edge in the drum's front bay, strapped to the deck with velcro.
# What fits (checked in CAD, 2026-10-30): rear face clear of the yaw servos and the front screw tubes, height ≤ 34 mm,
# and the front corners inside the drum's inner wall (R 51.2 about COVER_CENTER_X).
# Bought 2026-10-30: Leão LiPo 2S 7.4 V 1500 mAh, 70 × 30 × 17 mm, 75 g, Deans T plug + JST-XH balance lead.
BATTERY_2S = dict(size=(17.0, 70.0, 30.0), mass_g=75.0)   # x (thickness) × y (length) × z (width, standing)
# No cage since 2026-11-16 (the user's call: the pack sits free in the bay). Two 10 mm velcro straps go round the pack
# (over its top, down its faces, under it) and through two flat belt loops under the deck, which pull it up against
# them; bolted down, it hangs just above the pelvis plate. The pack moved 1.5 mm forward so the rear strap run
# (≈ 1.6 mm) clears the yaw servos (front face x 10.1) by 2.6 mm; its front corners keep 2.9 mm to the drum wall.
BATTERY_STRAP = dict(width=10.0, y=18.0, channel_h=2.2, bar=1.6, post=2.0, length=8.0, clearance=0.5)
BATTERY_POS = (14.3 + 17.0 / 2, 0.0,
               COVER_TOP_Z - COVER_DECK - BATTERY_STRAP["channel_h"] - BATTERY_STRAP["bar"] - 30.0 / 2)   # top on the loops
# Lead slots through the deck at each end of the pack (it goes in either way round): the leads come out of an end
# face and go straight up into the bubble. The biggest plug on them is 11 × 5.5 mm (measured 2026-11-16): the slot is
# 6.5 × 12.5 mm, 0.75 mm round it, long side along Y. It reaches 4 mm past the pack's end (the rest is over the
# pack's top, under the deck); in front of the cradle base (x > 22) and 1.1 mm inside the drum's inner wall.
BATTERY_LEAD_HOLE = dict(x=(22.8, 29.3), y=(26.5, 39.0), r=1.0)
# "Spinal cord" = Waveshare Servo Driver with ESP32 (bought 2026-10-30): ESP32 + ST/SC bus-servo interface (2 ports,
# one per leg) + 0.91" OLED, 6–12 V DC jack 5.5 × 2.1 mm, mounting holes Ø2.75 at 23 × 58 mm (board ≈ 30 × 65 mm).
# It stands on two posts of the cradle, behind the phone, OLED facing backwards (visible between the rear ribs),
# fixed with spare M2 self-tapping servo screws.
SERVO_DRIVER = dict(pcb=(1.6, 65.0, 30.0), components=10.0, holes=(58.0, 23.0), hole_d=2.75, hole_inset=3.5,
                    mass_g=20.0, pcb_front_x=-30.0, z0=48.0)
# 6-axis IMU breakout (ICM-42688-P / BMI270 class), on I2C, inside the drum at the rear: the old spine-board slot.
IMU_BOARD = dict(size=(4.0, 25.0, 20.0), mass_g=3.0)
IMU_POS = (-41.5, 0.0, 19.0)    # also the MJCF `imu` site
# The IMU (BMI270, bought) sticks with double-sided foam tape (it also damps the vibration) on a plate hanging from the
# deck, its board face at IMU_POS x + 1.5: the breakout's size and holes are measured on arrival, the plate takes
# anything up to 25 × 20 mm.
IMU_PLATE = dict(thickness=2.0, width=27.0, z0=8.0)
# The yaw servos' bus sockets face up, 8.2 mm under the drum deck: a window in the deck and in the cradle base over
# each servo's sockets (pelvis frame, servo x 11.6..16.5 from the shaft -> x -16.5..-11.6, y = ±20 ± 10.1).
YAW_PLUG_WINDOW = dict(x=(-18.0, -10.5), y=(8.9, 31.1))
MISC_ELECTRONICS_MASS_G = 20.0  # switch, fuse, cables
