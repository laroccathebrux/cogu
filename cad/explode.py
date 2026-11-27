"""Exploded view of the whole robot: one STL per piece, assembled at q = 0 (straight legs) in the pelvis
frame, plus `explode.json` with each piece's label, colour, group and explode offset (mm).

    uv run python -m cad.explode                     # -> build/explode/
    /Applications/Blender.app/Contents/MacOS/Blender -b -P cad/explode_blender.py   # .blend, GLB, renders

The offsets are hand-tuned for a readable picture, not physics: each kinematic body of a leg moves down and
outwards from the one above it, each servo comes out of its housing on the horn side and its back hub and 688ZZ
bearing come off the other side along the joint axis (the yaw has no bearing: it turns on the horn alone), and the
top stack (drum, battery, IMU, cradle, board, phone, bubble) rises in the order it is assembled.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from build123d import Align, Axis, Location, Part, export_stl

from cad import assembly
from cad import parameters as P

# Portuguese labels (the words of the print pack and the plan)
LABELS = {
    "pelvis": "pelve",
    "hip_yaw_link": "elo do yaw",
    "hip_roll_link": "elo do roll",
    "thigh": "coxa",
    "shin": "canela",
    "foot": "pé",
    "back_hub": "back hub",
    "back_hub_roll": "back hub do roll",
    "hip_cover": "tambor",
    "phone_cradle": "berço do celular",
    "yaw_servo": "servo do yaw",
    "roll_servo": "servo do roll",
    "pitch_servo": "servo do pitch",
    "knee_servo": "servo do joelho",
    "ankle_servo": "servo do tornozelo",
    "phone": "iPhone",
    "phone_camera": "câmeras do iPhone",
    "battery_2s": "bateria 2S (velcro)",
    "imu_board": "IMU BMI270",
    "servo_driver": "placa Waveshare (ESP32)",
    "bubble_lower": "bolha, metade de baixo (PCTG)",
    "bubble_upper": "bolha, metade de cima (PCTG)",
    "hoop_tyre": "capa do aro (TPU)",
    "base_sleeve": "capa da base (TPU)",
    "crown_cap": "capa da coroa (TPU)",
}
SIDE = {"L": "esquerdo", "R": "direito"}
SIDE_F = {"L": "esquerda", "R": "direita"}     # coxa, canela
FEMININE = ("thigh", "shin")
SERVO_ID = {"yaw": (1, 11), "roll": (2, 12), "pitch": (3, 13), "knee": (4, 14), "ankle": (5, 15)}

# colours (sRGB 0..1)
C_PRINTED, C_ACCENT, C_SERVO = (0.91, 0.92, 0.93), (0.88, 0.40, 0.29), (0.12, 0.12, 0.13)
C_HUB, C_PCTG, C_TPU = (0.98, 0.78, 0.30), (0.72, 0.84, 0.92), (0.15, 0.15, 0.16)
C_BEARING = (0.62, 0.64, 0.68)
C_PHONE, C_BATTERY, C_IMU, C_BOARD = (0.20, 0.20, 0.24), (0.20, 0.35, 0.80), (0.15, 0.60, 0.30), (0.10, 0.30, 0.20)

# explode offsets (mm), per kinematic body (cumulative down the leg) and per item inside it
LEG_STEP = {            # added to the parent's offset; y is multiplied by the side (+1 left)
    "hip_yaw": (0, 75, -30),
    "hip_roll": (0, 25, -45),
    "thigh": (0, 30, -55),
    "shin": (0, 0, -75),
    "foot": (0, 0, -75),
}
TOP = {                 # top stack, in assembly order
    "yaw_servo": (0, 0, 0),
    "battery_2s": (60, 0, 75),
    "imu_board": (-60, 0, 95),
    "hip_cover": (0, 0, 120),
    "phone_cradle": (0, 0, 200),
    "servo_driver": (-70, 0, 250),
    "phone": (0, 0, 280),
    "phone_camera": (0, 0, 280),
    "bubble_lower": (0, 0, 540),
    "base_sleeve": (0, 0, 600),
    "hoop_tyre": (0, 0, 670),
    "bubble_upper": (0, 0, 760),
    "crown_cap": (0, 0, 860),
}
SERVO_OUT = 40.0        # servo pulled out of its housing, on the horn side
HUB_OUT = 22.0          # back hub pulled off the servo's back disc, along the axis
BEARING_OUT = 16.0      # the bearing a bit further, towards the paddle it presses into


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def _centre(solid: Part) -> tuple:
    bb = solid.bounding_box()
    return ((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2)


JOINT_OF_BODY = {"hip_roll": "roll", "thigh": "pitch", "shin": "knee", "foot": "ankle"}


def _bearing(extra: float) -> Part:
    """688ZZ in the joint frame of a back hub (same frame as cad.parts.back_hub): in the child's bearing paddle,
    pocket from its inner face outwards (−Y)."""
    from build123d import Cylinder
    from cad import stack as K
    b = P.BEARING_688
    ring = Cylinder(b.outer_diameter / 2, b.width, align=(Align.CENTER, Align.CENTER, Align.MAX)) \
        - Cylinder(b.inner_diameter / 2, b.width + 1, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(
            Location((0, 0, -b.width / 2)))
    return ring.rotate(Axis.X, -90).moved(Location((0, K.BEARING_PLATE_Y1 - extra, 0)))


def _place(solid: Part, inst, origin) -> Part:
    if inst.mirrored:
        solid = assembly.mirrored(solid)
    if inst.rot_z:
        solid = solid.rotate(Axis.Z, inst.rot_z)
    return solid.moved(Location(_add(origin, inst.pos)))


def _axis_out(inst) -> tuple:
    """World direction of the joint frame's −Y (servo -> back hub -> bearing) for a back-hub instance."""
    import math
    x, y = 0.0, (1.0 if inst.mirrored else -1.0)
    a = math.radians(inst.rot_z)
    return (round(x * math.cos(a) - y * math.sin(a), 6), round(x * math.sin(a) + y * math.cos(a), 6), 0.0)


def _scale(v, k):
    return tuple(k * c for c in v)


def collect() -> list[dict]:
    parts = assembly.build_parts()
    items: list[dict] = []
    offset_of: dict[str, tuple] = {}
    origin_of: dict[str, tuple] = {}         # body origin in the pelvis frame (reference solids are body-local)
    axis_of: dict[tuple, tuple] = {}         # (side, joint) -> axial out direction

    def walk(body: assembly.Body, origin: tuple, parent_off: tuple, side: str | None):
        o = _add(origin, body.pos)
        key = body.name.split("_", 1)[1] if side else None
        off = parent_off
        if side and key in LEG_STEP:
            s = 1.0 if side == "L" else -1.0
            dx, dy, dz = LEG_STEP[key]
            off = _add(parent_off, (dx, s * dy, dz))
        offset_of[body.name] = off
        origin_of[body.name] = o
        for inst in body.parts:
            part = parts[inst.part_name]
            name = inst.part_name
            if part.print_pieces:          # the bubble and its TPU covers: one item per printed piece
                for piece, psolid, _ in part.print_pieces:
                    k = "hoop_tyre" if piece.startswith("hoop_tyre") else piece
                    if name == "phone_guard_bubble":
                        k = f"bubble_{piece}"
                    bub = "bubble" in name
                    items.append(dict(id=f"{name}_{piece}", label=LABELS.get(k, piece), solid=psolid,
                                      offset=TOP.get(k, (0, 0, 400)), color=C_PCTG if bub else C_TPU,
                                      group="bolha", opacity=0.45 if bub else 1.0))
                continue
            solid = _place(part.solid, inst, o)
            sfx = f" {(SIDE_F if name in FEMININE else SIDE)[side]}" if side else ""
            if name in ("back_hub", "back_hub_roll"):
                # hub and bearing sit at the joint, with the servo (the parent's offset), spread along the axis
                joint = JOINT_OF_BODY[key]
                a = _axis_out(inst)
                axis_of[(side, joint)] = a
                extra = P.ROLL_REAR_PADDLE_SHIFT if name == "back_hub_roll" else 0.0
                jname = {"roll": "do roll", "pitch": "do pitch", "knee": "do joelho", "ankle": "do tornozelo"}[joint]
                items.append(dict(id=f"{name}_{side}_{joint}", label=f"back hub {jname}{sfx}", solid=solid,
                                  offset=_add(parent_off, _scale(a, HUB_OUT)), color=C_HUB,
                                  group=f"perna {SIDE_F[side]}", opacity=1.0, axis=a, body=body.name))
                items.append(dict(id=f"bearing_{side}_{joint}", label=f"rolamento 688ZZ {jname}{sfx}",
                                  solid=_place(_bearing(extra), inst, o),
                                  offset=_add(parent_off, _scale(a, HUB_OUT + BEARING_OUT)), color=C_BEARING,
                                  group=f"perna {SIDE_F[side]}", opacity=1.0, axis=a, body=body.name))
                continue
            if name in TOP:
                off_i, group = TOP[name], "corpo"
            else:
                off_i, group = off, (f"perna {SIDE_F[side]}" if side else "corpo")
            color = C_ACCENT if name in P.ACCENT_PARTS else C_PRINTED
            items.append(dict(id=f"{name}{'_' + side if side else ''}", label=LABELS[name] + sfx, solid=solid,
                              offset=off_i, color=color, group=group, opacity=1.0))
        for c in body.children:
            walk(c, o, off, side or (c.name[0] if c.name[:2] in ("L_", "R_") else None))

    walk(assembly.robot(), (0, 0, 0), (0, 0, 0), None)

    # bought parts
    for ref in assembly.reference_solids():
        base, _, side = ref.name.rpartition("_")
        if side not in ("L", "R"):
            base, side = ref.name, None
        if base.endswith("_servo"):
            joint = base[:-6]
            sid = SERVO_ID[joint][0 if side == "L" else 1]
            lab = f"{LABELS[base]} {SIDE[side]} · ID {sid}"
            if joint == "yaw":
                off = (0, (1 if side == "L" else -1) * 25, 55)     # lifted out of the pelvis, a bit outwards
            else:   # out of its housing on the horn side (opposite the hub and the bearing)
                off = _add(offset_of[ref.body], _scale(axis_of[(side, joint)], -SERVO_OUT))
            items.append(dict(id=ref.name, label=lab, solid=ref.solid.moved(Location(origin_of[ref.body])), offset=off,
                              color=C_SERVO,
                              group=f"perna {SIDE_F[side]}", opacity=1.0, body=ref.body,
                              axis=(0.0, 0.0, 1.0) if joint == "yaw" else axis_of[(side, joint)]))
        else:
            color = {"phone": C_PHONE, "phone_camera": C_PHONE, "battery_2s": C_BATTERY, "imu_board": C_IMU,
                     "servo_driver": C_BOARD}[base]
            items.append(dict(id=ref.name, label=LABELS[base], solid=ref.solid.moved(Location(origin_of[ref.body])),
                              offset=TOP[base], color=color,
                              group="eletrônica" if base not in ("phone", "phone_camera") else "corpo", opacity=1.0))
    return items


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="build/explode")
    args = ap.parse_args(argv)
    out = Path(args.out)
    (out / "stl").mkdir(parents=True, exist_ok=True)
    items = collect()
    meta = []
    for it in items:
        path = out / "stl" / f"{it['id']}.stl"
        export_stl(it["solid"], str(path), tolerance=0.1, angular_tolerance=0.3)
        meta.append({k: v for k, v in it.items() if k != "solid"} | {"stl": f"stl/{it['id']}.stl",
                                                                       "centre": _centre(it["solid"])})
    (out / "explode.json").write_text(json.dumps(meta, indent=1, ensure_ascii=False))
    print(f"{out}: {len(meta)} peças")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
