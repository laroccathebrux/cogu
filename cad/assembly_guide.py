"""Step-by-step assembly guide (LEGO-style PDF) from the CAD.

    uv run python -m cad.explode                       # pieces, assembled at q = 0 (build/explode/)
    uv run python -m cad.assembly_guide steps          # build/guide/steps.json
    /Applications/Blender.app/Contents/MacOS/Blender -b -P cad/assembly_guide_blender.py   # renders + arrows
    uv run python -m cad.assembly_guide pdf            # docs/build-guide/Cogu_montagem.pdf

Each step lists the pieces that are on the bench (`show`, with a displacement in mm for sub-assemblies held
apart) and the pieces that move in this step (`moves`: drawn at disp + frm, with an arrow to disp). The left
leg is drawn; the right one is its mirror image (badge "2x").
"""

from __future__ import annotations

import html
import json
import subprocess
import sys
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
EXPLODE = ROOT / "build" / "explode" / "explode.json"
OUT = ROOT / "build" / "guide"
PDF = ROOT / "docs" / "build-guide" / "Cogu_montagem.pdf"
CHROME = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"

# thumbnails for the parts boxes: key -> (piece rendered, label)
THUMBS = {
    "foot": ("foot_L", "pé"),
    "shin": ("shin_L", "canela"),
    "thigh": ("thigh_L", "coxa"),
    "roll_link": ("hip_roll_link_L", "elo do roll"),
    "yaw_link": ("hip_yaw_link_L", "elo do yaw"),
    "servo": ("knee_servo_L", "servo STS3215"),
    "hub": ("back_hub_L_knee", "back hub"),
    "hub_roll": ("back_hub_roll_L_roll", "back hub do roll"),
    "bearing": ("bearing_L_knee", "rolamento 688ZZ"),
    "pelvis": ("pelvis", "pelve"),
    "drum": ("hip_cover", "tambor"),
    "cradle": ("phone_cradle", "berço"),
    "battery": ("battery_2s", "bateria 2S"),
    "imu": ("imu_board", "IMU BMI270"),
    "board": ("servo_driver", "placa Waveshare"),
    "phone": ("phone", "iPhone"),
    "bubble_lower": ("phone_guard_bubble_lower", "bolha, baixo"),
    "bubble_upper": ("phone_guard_bubble_upper", "bolha, cima"),
    "hoop": ("phone_guard_tpu_hoop_tyre", "capa do aro"),
    "sleeve": ("phone_guard_tpu_base_sleeve", "capa da base"),
    "crown": ("phone_guard_tpu_crown_cap", "capa da coroa"),
}

LEG_VIEW = (1.0, 0.85, 0.45)       # front, left side, from above: the left leg's outer face
SUB = (0.0, 0.0, 105.0)            # a sub-assembly is held this far above its place

# ---- servo ID map ----------------------------------------------------------------------------------------------
# The firmware's IDs (firmware/medula/esp32/src/board.h, SERVO_ID in MJCF joint order) and the guide's words.
# Housing, driven part and back hub are NOT written here: servo_table() reads them off the kinematic tree.
SERVO_JOINTS = [  # (servo piece prefix, MJCF joint suffix, label word, IDs left / right)
    ("yaw", "hip_yaw", "yaw", (1, 11)),
    ("roll", "hip_roll", "roll", (2, 12)),
    ("pitch", "hip_pitch", "pitch", (3, 13)),
    ("knee", "knee", "joelho", (4, 14)),
    ("ankle", "ankle", "tornozelo", (5, 15)),
]
JOINT_WHAT = {"yaw": "gira a perna (vista de cima)", "roll": "abre e fecha a perna (para o lado)",
              "pitch": "leva a coxa para a frente e para trás", "knee": "dobra o joelho",
              "ankle": "inclina o pé (ponta para cima e para baixo)"}
PART_PT = {"pelvis": "pelve", "hip_yaw_link": "elo do yaw", "hip_roll_link": "elo do roll", "thigh": "coxa",
           "shin": "canela", "foot": "pé"}
PART_DE = {"pelvis": "da pelve", "hip_yaw_link": "do elo do yaw", "hip_roll_link": "do elo do roll", "thigh": "da coxa",
           "shin": "da canela", "foot": "do pé"}
HUB_FILE = {"back_hub": "back_hub_R_x6.stl", "back_hub_roll": "back_hub_roll_R_x2.stl"}   # build/print/cogu_v1
SIDE_LETTER = {"L": "E", "R": "D"}
ORANGE = "#FF6A13"
# the full-robot ID map: seen from BEHIND (the robot's left is on the page's left), a bit from above; the drum,
# cradle, phone, electronics and bubble are left out so the yaw servos on the pelvis show
MAP_VIEW = (-1.0, 0.0, 0.32)
MAP_HIDE_GROUPS = ("bolha", "eletrônica")
MAP_HIDE = ("hip_cover", "phone_cradle", "phone", "phone_camera")


def _stl(part: str, side: str) -> str:
    from cad import assembly
    return f"{part}_R.stl" if part in assembly.ONE_PRINT_FILE else f"{part}_{side}.stl"


def servo_table() -> list[dict]:
    """One row per servo, read off cad.assembly: the servo's body houses it (the printed part of that body), its
    horn drives the child body whose joint it is, and that child carries the back hub (none for the yaw)."""
    from cad import assembly
    bodies: dict[str, assembly.Body] = {}

    def walk(b):
        bodies[b.name] = b
        for c in b.children:
            walk(c)
    walk(assembly.robot())
    servo_body = _servo_bodies()
    rows = []
    for side in ("L", "R"):
        for key, jsuf, word, ids in SERVO_JOINTS:
            ref = f"{key}_servo_{side}"
            home = bodies[servo_body[ref]]
            housing = [p.part_name for p in home.parts if p.part_name in PART_PT]
            child = [c for c in home.children if c.joint == f"{side}_{jsuf}"]
            assert len(housing) == 1 and len(child) == 1, (ref, housing, child)
            driven = [p.part_name for p in child[0].parts if p.part_name in PART_PT]
            hub = [p.part_name for p in child[0].parts if p.part_name in HUB_FILE]
            sid = ids[0 if side == "L" else 1]
            rows.append(dict(
                id=sid, side=side, key=key, joint=f"{side}_{jsuf}", word=word, what=JOINT_WHAT[key],
                piece=ref, housing=housing[0], housing_stl=_stl(housing[0], side), driven=driven[0],
                driven_stl=_stl(driven[0], side), hub=hub[0] if hub else None,
                hub_stl=HUB_FILE[hub[0]] if hub else None, bearing=bool(hub),
                label=f"{sid} · {word} {SIDE_LETTER[side]}"))
    return rows


def _servo_bodies() -> dict[str, str]:
    """Servo piece id -> the kinematic body it moves with (from the exploded-view metadata, i.e. the CAD)."""
    return {m["id"]: m["body"] for m in json.loads(EXPLODE.read_text()) if "_servo_" in m["id"]}


def check_servo_table(rows: list[dict]) -> list[str]:
    """The table the firmware and the plan assume (board.h, PLANO.md); returns the disagreements with the CAD."""
    expect = {"yaw": ("pelvis", "hip_yaw_link", None), "roll": ("hip_yaw_link", "hip_roll_link", "back_hub_roll"),
              "pitch": ("hip_roll_link", "thigh", "back_hub"), "knee": ("thigh", "shin", "back_hub"),
              "ankle": ("shin", "foot", "back_hub")}
    out = []
    for r in rows:
        got = (r["housing"], r["driven"], r["hub"])
        if got != expect[r["key"]]:
            out.append(f"servo {r['id']} ({r['joint']}): CAD {got}, tabela {expect[r['key']]}")
    print_dir = ROOT / "build" / "print" / "cogu_v1"
    if print_dir.exists():
        files = {p.name for p in print_dir.rglob("*.stl")}
        for r in rows:
            for f in (r["housing_stl"], r["driven_stl"], r["hub_stl"]):
                if f and f not in files:
                    out.append(f"{f} não está em build/print/cogu_v1")
    return out


def _mul(v, k):
    return tuple(k * c for c in v)


def _bearing_in(axis):
    """A bearing waits between the fork's two paddles, above them: it presses into the paddle's inner face."""
    return tuple(a + b for a, b in zip(_mul(axis, -18.0), (0.0, 0.0, 40.0)))


def build_steps() -> list[dict]:
    meta = {m["id"]: m for m in json.loads(EXPLODE.read_text())}
    ax = lambda i: tuple(meta[i]["axis"])
    zero = (0.0, 0.0, 0.0)
    placed: dict[str, tuple] = {}
    steps: list[dict] = []

    def step(title, parts, moves, text, chips=(), view=LEG_VIEW, note=None, x2=False, show=None, section=None,
             servo=None, tag=()):
        vis = dict(placed)
        for ids, disp, _ in moves:
            for i in ids:
                vis[i] = disp
        keep = vis if show is None else {i: vis[i] for i in show}
        steps.append(dict(
            n=len(steps) + 1, title=title, section=section, x2=x2, note=note, view=view, servo=servo, tag=list(tag),
            parts=[dict(key=k, qty=q) for k, q in parts], chips=list(chips), text=list(text),
            show={i: list(d) for i, d in keep.items()},
            moves=[dict(ids=list(ids), disp=list(disp), frm=list(frm) if frm else None) for ids, disp, frm in moves],
        ))
        for ids, disp, _ in moves:
            for i in ids:
                placed[i] = disp

    servo_note = "Antes: o servo já tem o seu ID e está no centro (2048); mapa dos servos na página §MAPA§."
    m2_servo = "4× M2 do kit do servo, pela parede de trás do alojamento"
    m2_hub = "4× M2 do kit, no disco de trás do servo"
    m2_horn = "4× M2 do kit, pelo paddle até o horn"

    # ---- left leg, foot up -------------------------------------------------------------------------------------
    sec = "Pernas (faça as duas)"
    step("Pé e rolamento do tornozelo", [("foot", 1), ("bearing", 1)],
         [(["foot_L"], zero, None), (["bearing_L_ankle"], zero, _bearing_in(ax("bearing_L_ankle")))],
         ["Prense o rolamento no assento do garfo, pelo lado de dentro, até encostar.",
          "As 2 chaves táteis entram por baixo da sola (botão para baixo); os 2 O-rings vão nos sulcos."],
         ["2× chave tátil 6 × 6 × 5", "2× O-ring 25 × 3", "fio 28–30 AWG pela canaleta"], x2=True, section=sec)

    joints = [
        # (title of the link, link, its servo, the servo's hub, the link's proximal bearing, servo IDs, the child)
        ("Canela e servo do tornozelo", "shin_L", "ankle_servo_L", "back_hub_L_ankle", "bearing_L_knee", "ankle",
         "do pé", "shin", "tornozelo"),
        ("Coxa e servo do joelho", "thigh_L", "knee_servo_L", "back_hub_L_knee", "bearing_L_pitch", "knee",
         "da canela", "thigh", "joelho"),
        ("Elo do roll e servo do pitch", "hip_roll_link_L", "pitch_servo_L", "back_hub_L_pitch", "bearing_L_roll",
         "pitch", "da coxa", "roll_link", "pitch"),
        ("Elo do yaw e servo do roll", "hip_yaw_link_L", "roll_servo_L", "back_hub_roll_L_roll", None, "roll",
         "do elo do roll", "yaw_link", "roll"),
    ]
    sid = {k: ids for k, _, _, ids in SERVO_JOINTS}
    word = {k: w for k, _, w, _ in SERVO_JOINTS}
    for title, link, servo, hub, bear, jkey, child, key, jname in joints:
        ids = f"{sid[jkey][0]} / {sid[jkey][1]}"
        mv = [(["" + link], SUB, None), ([servo], SUB, _mul(ax(servo), -60))]
        parts = [(key, 1), ("servo", 1)]
        text = [f"Servo ID {ids} (esquerda / direita): etiquetas \"{sid[jkey][0]} · {word[jkey]} E\" e "
                f"\"{sid[jkey][1]} · {word[jkey]} D\". {servo_note}",
                "Deslize o servo no alojamento pelo lado do horn, com o cabo já plugado saindo pelo bolso."]
        if jkey == "pitch":
            text.append("Cabo do pitch no soquete de cima do servo: é o que fica livre em todo o curso.")
        if bear:
            mv.append(([bear], SUB, _bearing_in(ax(bear))))
            parts.append(("bearing", 1))
            text.append("Prense o rolamento no garfo de cima deste elo.")
        step(title, parts, mv, text, [m2_servo], x2=True, section=sec, servo=jkey, tag=[servo])
        step(f"Back hub do {jname}", [("hub_roll" if "roll_L_roll" in hub else "hub", 1)],
             [([hub], SUB, _mul(ax(hub), 45))],
             ["O pino do hub fica para fora. Aperte os 4 parafusos agora: depois que o garfo entra, eles somem."],
             [m2_hub], x2=True, section=sec, servo=jkey)
        group = [link, servo, hub] + ([bear] if bear else [])
        step(f"Junta do {jname}", [],
             [(group, (0.0, 0.0, 0.0), SUB)],
             [f"Encaixe o garfo {child} em volta do servo: o pino do hub entra no rolamento, o horn assenta "
              "no paddle do outro lado.",
              "Servo em 2048 e a junta na posição zero (perna reta) antes de apertar o horn."],
             [m2_horn], x2=True, section=sec, servo=jkey,
             note=("Primeira junta: se o garfo não passar sem abrir à força, pare e me avise (teste 1.1 do "
                   "PLANO.md).") if jname == "tornozelo" else None)

    # ---- body ---------------------------------------------------------------------------------------------------
    sec = "Corpo"
    body_ids = ["pelvis", "yaw_servo_L", "yaw_servo_R"]
    step("Servos do yaw na pelve", [("pelvis", 1), ("servo", 2)],
         [(["pelvis"], zero, None), (["yaw_servo_L"], zero, (0.0, 0.0, 70.0)), (["yaw_servo_R"], zero, (0.0, 0.0, 70.0))],
         ["IDs 1 (esquerda, etiqueta \"1 · yaw E\") e 11 (direita, \"11 · yaw D\"), no centro (2048). O corpo do "
          "servo fica em cima e o horn passa pela pelve para baixo. Esquerda = a esquerda do robô, visto de trás "
          "(mapa dos servos, página §MAPA§). Nesta figura a pelve está vista de frente, por isso o 1 aparece à "
          "direita.",
          "Os 4 insertos M3 da pelve já estão colocados (ver \"Antes de começar\")."],
         ["8× M2 do kit (4 por servo), por baixo da pelve"], view=(0.9, 0.6, 0.65), show=body_ids, section=sec,
         servo="yaw", tag=["yaw_servo_L", "yaw_servo_R"])

    leg_ids = [i for i, m in meta.items() if m["group"] in ("perna esquerda", "perna direita")
               and not i.startswith("yaw_servo")]
    for i in leg_ids:                       # the right leg was built off-page, as the mirror of the left
        placed.setdefault(i, (0.0, 0.0, 0.0))
    step("Pernas na pelve", [],
         [([i for i in leg_ids if meta[i]["group"] == "perna esquerda"], zero, (0.0, 0.0, -75.0)),
          ([i for i in leg_ids if meta[i]["group"] == "perna direita"], zero, (0.0, 0.0, -75.0))],
         ["O paddle do elo do yaw encosta por baixo no horn do yaw (servo 1 na perna esquerda, 11 na direita). "
          "Perna reta, apontada para a frente.",
          "A perna direita é a esquerda espelhada (IDs 11–15)."],
         ["8× M2 do kit (4 por perna), por baixo, no horn do yaw"], view=(1.0, 0.55, 0.3), section=sec)

    drum = ["hip_cover", "battery_2s", "imu_board"]
    step("Bateria e IMU no tambor", [("drum", 1), ("battery", 1), ("imu", 1)],
         [(["hip_cover"], zero, None), (["battery_2s"], zero, (0.0, 0.0, -70.0)), (["imu_board"], zero, (0.0, 0.0, -55.0))],
         ["Tambor de cabeça para baixo. Uma tira de velcro em cada passador; os plugues da bateria saem pela fenda "
          "de 6,5 × 12,5 mm (lado de 11 mm ao longo da fenda).",
          "Feche as tiras na frente ou embaixo da bateria, nunca atrás (só 2,6 mm até os servos do yaw).",
          "A IMU vai na plaquinha de trás com fita dupla face de espuma; anote as setas dos eixos."],
         ["2× velcro 10 mm × 15 cm", "fita dupla face de espuma", "2 insertos M3 no tampo (já colocados)"],
         view=(0.95, 0.55, -0.6), show=drum, section=sec)
    step("Tambor na pelve", [],
         [(drum, zero, (0.0, 0.0, 95.0))],
         ["Os cabos dos servos do yaw sobem pelas janelas do tampo; os fios da bateria pela fenda."],
         ["4× M3 × 8 Allen, do tampo até os insertos da pelve"], view=(1.0, 0.6, 0.45), section=sec)
    step("Berço do celular", [("cradle", 1)],
         [(["phone_cradle"], zero, (0.0, 0.0, 85.0))],
         ["Base do berço no centro do tampo, trilhos em pé."],
         ["2× M3 × 8 Allen, nos insertos do tampo"], view=(1.0, 0.6, 0.45), section=sec)
    step("Placa Waveshare", [("board", 1)],
         [(["servo_driver"], zero, (-65.0, 0.0, 0.0))],
         ["Nos 4 postes atrás do berço, componentes para trás.",
          "Ligue: barramento das duas pernas (uma porta por perna), IMU no I²C (SDA 21, SCL 22), plugue DC da "
          "bateria. Nunca uma fonte de 12 V."],
         ["4× M2 autoatarraxante"], view=(-1.0, -0.55, 0.45), section=sec)
    step("iPhone", [("phone", 1)],
         [(["phone", "phone_camera"], zero, (0.0, 0.0, 120.0))],
         ["Desliza pelos trilhos, câmeras para a frente. Ligue o USB-C pela fenda do meio do tampo, se usar."],
         view=(1.0, 0.6, 0.35), section=sec)

    sec = "Bolha de proteção (pode ficar para depois)"
    step("Bolha, metade de baixo", [("bubble_lower", 1), ("sleeve", 1)],
         [(["phone_guard_bubble_lower", "phone_guard_tpu_base_sleeve"], zero, (0.0, 0.0, 120.0))],
         ["Calce a capa de TPU no aro da base. Encaixe a saia no colar do tambor e gire 15° até travar."],
         view=(1.0, 0.6, 0.35), section=sec)
    step("Bolha, metade de cima", [("bubble_upper", 1), ("hoop", 1), ("crown", 1)],
         [(["phone_guard_bubble_upper", "phone_guard_tpu_hoop_tyre", "phone_guard_tpu_crown_cap"], zero,
           (0.0, 0.0, 160.0))],
         ["Assente o domo na metade de baixo. A capa do aro abraça a emenda e segura as duas metades "
          "(uma gota de cola é opcional). A capa da coroa vai por cima."],
         view=(1.0, 0.6, 0.35), section=sec)
    return steps


# ------------------------------------------------------------------------------------------------------------------
# PDF

CSS = """
@page { size: 297mm 210mm; margin: 0; }
* { box-sizing: border-box; }
html, body { margin: 0; padding: 0; }
body { font-family: "Avenir Next", "Avenir", "Helvetica Neue", Arial, sans-serif; color: #1b2430; }
.page { width: 297mm; height: 210mm; position: relative; overflow: hidden; page-break-after: always;
        background: #ffffff; }
.band { position: absolute; left: 0; right: 0; top: 0; height: 9mm; background: #dcebf8; display: flex;
        align-items: center; justify-content: space-between; padding: 0 10mm; font-size: 9pt; color: #3c5878;
        font-weight: 600; letter-spacing: .02em; }
.stage { position: absolute; left: 10mm; right: 10mm; top: 11mm; height: 167mm; }
.stage img.shot { position: absolute; inset: 0; width: 100%; height: 100%; object-fit: contain; }
.stage svg { position: absolute; inset: 0; width: 100%; height: 100%; }
.num { position: absolute; left: 10mm; top: 12mm; font-size: 54pt; font-weight: 700; line-height: 1;
       color: #1b2430; letter-spacing: -.02em; }
.title { position: absolute; left: 10mm; top: 33mm; font-size: 13pt; font-weight: 600; max-width: 80mm; }
.box { position: absolute; left: 10mm; top: 42mm; background: #e4f0fb; border: .4mm solid #9fc0e2;
       border-radius: 2.5mm; padding: 2.5mm 3mm; display: flex; flex-wrap: wrap; gap: 2mm 4mm; max-width: 82mm; }
.box .it { display: flex; flex-direction: column; align-items: center; width: 22mm; }
.box .it img { width: 22mm; height: 22mm; object-fit: contain; }
.box .it b { font-size: 11pt; }
.box .it span { font-size: 7pt; color: #3c5878; text-align: center; line-height: 1.15; }
.x2 { position: absolute; right: 10mm; top: 13mm; border: .6mm solid #1b2430; border-radius: 2mm;
      font-size: 16pt; font-weight: 700; padding: .5mm 3mm; background: #fff; }
.x2 small { display: block; font-size: 7pt; font-weight: 600; text-align: center; color: #3c5878; }
.notes { position: absolute; left: 10mm; right: 10mm; bottom: 8mm; display: flex; gap: 6mm; align-items: flex-end; }
.text { flex: 1; font-size: 9.5pt; line-height: 1.4; }
.text p { margin: 0 0 1mm; }
.chips { display: flex; flex-direction: column; gap: 1.5mm; align-items: flex-end; }
.chip { background: #1b2430; color: #fff; border-radius: 1.5mm; padding: 1mm 2.5mm; font-size: 8.5pt;
        font-weight: 600; white-space: nowrap; }
.warn { position: absolute; right: 10mm; top: 42mm; width: 70mm; background: #fff3d6; border: .5mm solid #e0a100;
        border-radius: 2mm; padding: 2.5mm 3mm; font-size: 9pt; line-height: 1.35; font-weight: 500; }
.warn b { display: block; margin-bottom: 1mm; }
h1 { font-size: 34pt; margin: 0; letter-spacing: -.02em; }
h2 { font-size: 15pt; margin: 0 0 3mm; }
.cover { padding: 18mm 18mm; display: grid; grid-template-columns: 1fr 1fr; gap: 10mm; height: 100%; }
.cover img { width: 100%; height: 170mm; object-fit: contain; }
.lead { font-size: 12pt; line-height: 1.5; color: #3c5878; }
.prep { padding: 16mm 18mm; columns: 2; column-gap: 12mm; font-size: 10pt; line-height: 1.45; }
.prep h2 { column-span: all; }
.prep .blk { break-inside: avoid; margin-bottom: 5mm; }
.prep h3 { font-size: 11pt; margin: 0 0 1.5mm; }
.prep ul { margin: 0; padding-left: 4.5mm; }
.prep table { border-collapse: collapse; font-size: 9.5pt; }
.prep td, .prep th { border: .3mm solid #9fc0e2; padding: 1mm 2.5mm; text-align: center; }
.inv { padding: 14mm 14mm; }
.inv .grid { display: grid; grid-template-columns: repeat(7, 1fr); gap: 3mm; margin-top: 4mm; }
.inv .cell { border: .3mm solid #c9dcef; border-radius: 2mm; padding: 2mm; display: flex; flex-direction: column;
             align-items: center; background: #f6faff; }
.inv .cell img { width: 28mm; height: 24mm; object-fit: contain; }
.inv .cell b { font-size: 12pt; }
.inv .cell span { font-size: 7.5pt; color: #3c5878; text-align: center; }
.inv .extra { margin-top: 5mm; font-size: 9.5pt; line-height: 1.5; max-width: 230mm; }
/* servo ID map (white, black and orange: the Cogu palette) */
.sid { position: absolute; right: 10mm; top: 32mm; background: #FF6A13; color: #fff; border-radius: 2.5mm;
       padding: 1mm 3mm 1.5mm; text-align: center; min-width: 22mm; }
.sid span { display: block; font-size: 7pt; font-weight: 700; letter-spacing: .08em; text-transform: uppercase; }
.sid b { display: block; font-size: 26pt; line-height: 1; font-weight: 800; }
.sid small { display: block; font-size: 7.5pt; font-weight: 600; }
.sid + .warn { top: 58mm; }
.map .stage2 { position: absolute; left: 8mm; top: 12mm; width: 150mm; height: 190mm; }
.map .stage2 img, .map .stage2 svg { position: absolute; inset: 0; width: 100%; height: 100%; object-fit: contain; }
.map .stage2 img.xray { opacity: .9; }
.map .side { position: absolute; left: 166mm; right: 10mm; top: 15mm; bottom: 8mm; font-size: 9.5pt;
             line-height: 1.4; display: flex; flex-direction: column; gap: 3.5mm; }
.map h2 { font-size: 22pt; margin: 0; letter-spacing: -.01em; }
.map .lead { font-size: 10.5pt; line-height: 1.4; color: #1b2430; }
.legs { display: flex; gap: 3mm; }
.legs div { flex: 1; border: .5mm solid #111; border-radius: 2mm; padding: 1.5mm 2.5mm; }
.legs b { display: block; font-size: 15pt; color: #FF6A13; font-weight: 800; }
.legs span { font-size: 8pt; }
.bench { background: #111; color: #fff; border-radius: 2.5mm; padding: 2.5mm 3.5mm; }
.bench h3, .tip h3 { margin: 0 0 1.2mm; font-size: 10.5pt; }
.bench ol { margin: 0; padding-left: 4.5mm; }
.bench li { margin-bottom: .6mm; }
.bench code, .tbl code, .chain code { font-family: Menlo, monospace; font-size: 8pt; }
.bench code { background: #333; color: #FF9A5C; padding: 0 1mm; border-radius: .8mm; }
.tip { border-left: 1.2mm solid #FF6A13; padding: .5mm 0 .5mm 3mm; }
.tip p { margin: 0 0 1mm; }
.chainpg { padding: 13mm 10mm 0; }
.chainpg h2 { font-size: 20pt; margin: 0 0 1.5mm; }
.chainpg .lead { font-size: 10pt; color: #1b2430; margin-bottom: 4mm; }
.chain { display: flex; align-items: stretch; margin-bottom: 5mm; }
.chain .leg { width: 13mm; writing-mode: vertical-rl; transform: rotate(180deg); text-align: center;
              font-weight: 800; font-size: 11pt; background: #111; color: #fff; border-radius: 2mm; }
.chain .card { width: 31mm; border: .4mm solid #111; border-radius: 2mm; padding: 1.5mm 1mm; text-align: center;
               display: flex; flex-direction: column; align-items: center; background: #fff; margin-left: 1.5mm; }
.chain .card img { width: 28mm; height: 30mm; object-fit: contain; }
.chain .card img.flip { transform: scaleX(-1); }
.chain .card b { font-size: 10pt; }
.chain .card code { font-size: 6.6pt; color: #333; }
.chain .card i { font-style: normal; font-size: 7pt; color: #555; }
.chain .link { width: 15mm; margin-left: 1.5mm; display: flex; flex-direction: column; align-items: center;
               justify-content: center; text-align: center; }
.chain .link .n { width: 13mm; height: 13mm; border-radius: 50%; background: #FF6A13; color: #fff; font-weight: 800;
                  font-size: 15pt; display: flex; align-items: center; justify-content: center; }
.chain .link b { font-size: 8.5pt; margin-top: 1mm; }
.chain .link small { font-size: 7pt; color: #333; line-height: 1.3; margin-top: .8mm; }
.says { display: grid; grid-template-columns: repeat(5, 1fr); gap: 2mm; margin: -2mm 0 6mm 14.5mm; }
.says div { font-size: 7.6pt; line-height: 1.35; border-top: .6mm solid #FF6A13; padding-top: 1mm; }
.says span { display: inline-block; background: #FF6A13; color: #fff; font-weight: 800; border-radius: 1mm;
             padding: 0 1.2mm; margin-right: 1.2mm; }
.says code { font-size: 6.8pt; color: #333; }
.keyrow { display: flex; gap: 6mm; font-size: 8.5pt; color: #1b2430; margin-top: 1mm; }
.keyrow span b { color: #FF6A13; }
.tblpg { padding: 12mm 10mm 0; }
.tblpg h2 { font-size: 18pt; margin: 0 0 3mm; }
.tbl { border-collapse: collapse; width: 100%; font-size: 8.2pt; line-height: 1.25; }
.tbl th { background: #111; color: #fff; text-align: left; padding: 1.3mm 2mm; font-size: 8pt; }
.tbl td { border-bottom: .3mm solid #ccc; padding: 1.1mm 2mm; vertical-align: middle; }
.tbl tr.sep td { border-bottom: .6mm solid #111; }
.tbl td.id { width: 11mm; }
.tbl td.id span { display: inline-block; min-width: 8.5mm; height: 8.5mm; line-height: 8.5mm; border-radius: 4.25mm;
                  background: #FF6A13; color: #fff; font-weight: 800; font-size: 11pt; text-align: center; }
.tbl td.lab { font-weight: 700; white-space: nowrap; }
.tbl td small { color: #555; }
.cut { margin-top: 5mm; }
.cut h3 { font-size: 10.5pt; margin: 0 0 1.5mm; }
.cut .grid { display: grid; grid-template-columns: repeat(5, 34mm); gap: 2.5mm 6mm; }
.cut .lbl { height: 11mm; border: .4mm dashed #111; border-radius: 1.5mm; display: flex; align-items: center;
            justify-content: center; gap: 1.5mm; font-weight: 800; font-size: 10pt; }
.cut .lbl b { background: #FF6A13; color: #fff; border-radius: 1mm; padding: 0 1.2mm; font-size: 12pt; }
"""

INVENTORY = [("foot", 2), ("shin", 2), ("thigh", 2), ("roll_link", 2), ("yaw_link", 2), ("pelvis", 1),
             ("drum", 1), ("cradle", 1), ("hub", 6), ("hub_roll", 2), ("bearing", 8), ("servo", 10),
             ("battery", 1), ("imu", 1), ("board", 1), ("phone", 1), ("bubble_lower", 1), ("bubble_upper", 1),
             ("hoop", 1), ("sleeve", 1), ("crown", 1)]


def _arrow_svg(arrows: list[dict], aspect: float) -> str:
    """Arrows in the image's own coordinates (viewBox 0..aspect × 0..1, y down)."""
    out = [f'<svg viewBox="0 0 {aspect:.4f} 1" preserveAspectRatio="xMidYMid meet">',
           '<defs><marker id="h" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="3.2" markerHeight="3.2" '
           'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#e8492f" stroke="#fff" '
           'stroke-width="1.2"/></marker></defs>']
    for a in arrows:
        (x0, y0), (x1, y1) = a["from"], a["to"]
        x0, x1 = x0 * aspect, x1 * aspect
        y0, y1 = 1 - y0, 1 - y1
        dx, dy = x1 - x0, y1 - y0
        L = (dx * dx + dy * dy) ** 0.5
        if L < 0.02:
            continue
        # start just outside the moving piece, stop short of the target
        s0, s1 = min(0.38, 0.05 / L + 0.18), 0.12
        ax0, ay0 = x0 + dx * s0, y0 + dy * s0
        ax1, ay1 = x1 - dx * s1, y1 - dy * s1
        for w, c in ((0.016, "#ffffff"), (0.009, "#e8492f")):
            out.append(f'<line x1="{ax0:.4f}" y1="{ay0:.4f}" x2="{ax1:.4f}" y2="{ay1:.4f}" stroke="{c}" '
                       f'stroke-width="{w}" stroke-linecap="round"'
                       + (' marker-end="url(#h)"' if c != "#ffffff" else "") + "/>")
    out.append("</svg>")
    return "".join(out)


def _map_svg(px: dict, aspect: float, rows: list[dict]) -> str:
    """Numbered callouts for the servo map: left-leg IDs in a column on the page's left, right leg on the right,
    each with a leader line to its servo (viewBox 0..aspect × 0..1, y down, like the arrows)."""
    out = [f'<svg viewBox="0 0 {aspect:.4f} 1" preserveAspectRatio="xMidYMid meet" '
           f'font-family="Avenir Next, Avenir, Helvetica Neue, Arial, sans-serif">']
    r = 0.036
    for side, cx, anchor in (("L", 0.075, "start"), ("R", aspect - 0.075, "end")):
        items = sorted((1 - px[row["piece"]][1], row) for row in rows if row["side"] == side)
        ys, last = [], -1.0
        for y, _ in items:                       # keep the circles apart, top to bottom
            y = max(y, last + 2 * r + 0.035)
            ys.append(y)
            last = y
        for (_, row), y in zip(items, ys):
            sx, sy = px[row["piece"]][0] * aspect, 1 - px[row["piece"]][1]
            ex = cx + (r if side == "L" else -r)
            for w, c in ((0.009, "#ffffff"), (0.0038, ORANGE)):
                out.append(f'<polyline points="{ex:.4f},{y:.4f} {ex + (0.03 if side == "L" else -0.03):.4f},{y:.4f} '
                           f'{sx:.4f},{sy:.4f}" fill="none" stroke="{c}" stroke-width="{w}" stroke-linejoin="round"/>')
            out.append(f'<circle cx="{sx:.4f}" cy="{sy:.4f}" r="0.009" fill="{ORANGE}" stroke="#fff" '
                       f'stroke-width="0.004"/>')
            out.append(f'<circle cx="{cx:.4f}" cy="{y:.4f}" r="{r}" fill="{ORANGE}" stroke="#fff" stroke-width="0.004"/>')
            fs = 0.042 if row["id"] < 10 else 0.036
            out.append(f'<text x="{cx:.4f}" y="{y + fs * 0.36:.4f}" font-size="{fs}" font-weight="800" fill="#fff" '
                       f'text-anchor="middle">{row["id"]}</text>')
            out.append(f'<text x="{cx:.4f}" y="{y + r + 0.024:.4f}" font-size="0.019" font-weight="700" fill="#111" '
                       f'text-anchor="middle">{html.escape(row["word"])}</text>')
        lx = px[items[-1][1]["piece"]][0] * aspect
        out.append(f'<text x="{lx:.4f}" y="0.985" font-size="0.024" font-weight="800" fill="#111" '
                   f'text-anchor="middle" letter-spacing="0.002">{"ESQUERDA" if side == "L" else "DIREITA"}</text>')
    out.append("</svg>")
    return "".join(out)


def _tag_svg(px: dict, aspect: float, rows: list[dict]) -> str:
    """Small ID tags on the servos of a step picture (same frame as the arrows)."""
    by_piece = {r["piece"]: r for r in rows}
    out = [f'<svg viewBox="0 0 {aspect:.4f} 1" preserveAspectRatio="xMidYMid meet" '
           f'font-family="Avenir Next, Avenir, Helvetica Neue, Arial, sans-serif">']
    for pid, (x, y) in px.items():
        row = by_piece[pid]
        sx, sy = x * aspect, 1 - y
        tx, ty = sx - 0.085, sy - 0.085
        for w, c in ((0.009, "#ffffff"), (0.004, ORANGE)):
            out.append(f'<line x1="{tx:.4f}" y1="{ty:.4f}" x2="{sx:.4f}" y2="{sy:.4f}" stroke="{c}" stroke-width="{w}"/>')
        out.append(f'<circle cx="{sx:.4f}" cy="{sy:.4f}" r="0.008" fill="{ORANGE}" stroke="#fff" stroke-width="0.003"/>')
        out.append(f'<circle cx="{tx:.4f}" cy="{ty:.4f}" r="0.034" fill="{ORANGE}" stroke="#fff" stroke-width="0.004"/>')
        fs = 0.04 if row["id"] < 10 else 0.032
        out.append(f'<text x="{tx:.4f}" y="{ty + fs * 0.36:.4f}" font-size="{fs}" font-weight="800" fill="#fff" '
                   f'text-anchor="middle">{row["id"]}</text>')
    out.append("</svg>")
    return "".join(out)


def _map_pages(rows: list[dict], px: dict, band) -> list[str]:
    """The three servo-ID pages: the map (whole robot, from behind), each leg's chain, the table and the labels."""
    esc = html.escape
    res = px["map_resolution"]
    svg = _map_svg(px["map"], res[0] / res[1], rows)
    left = [r for r in rows if r["side"] == "L"]
    right = [r for r in rows if r["side"] == "R"]
    pages = []
    pages.append(f"""<div class="page map">{band("Mapa dos servos · antes da fase 2 (pernas)", "visto de trás")}
      <div class="stage2"><img src="servo_map.jpg"><img class="xray" src="servo_map_servos.png">{svg}</div>
      <div class="side"><h2>Mapa dos servos</h2>
        <div class="lead">O robô <b>visto de trás</b>: a esquerda dele fica à esquerda da página. Os servos aparecem
        em preto através das peças. Cada número é o ID que o servo já tem gravado.</div>
        <div class="legs"><div><b>1 – 5</b><span>perna esquerda</span></div>
          <div><b>11 – 15</b><span>perna direita</span></div></div>
        <div class="lead" style="font-size:9pt">Do quadril para o pé: <b>yaw</b> (gira a perna) · <b>roll</b> (abre
        a perna) · <b>pitch</b> (coxa para a frente) · <b>joelho</b> · <b>tornozelo</b>. O dígito das unidades é
        sempre a junta; o 1 na frente é a perna direita.</div>
        <div class="bench"><h3>Na bancada, um servo de cada vez</h3><ol>
          <li>Todo STS3215 sai de fábrica com o ID 1: ligue <b>só um</b> servo na placa (e a bateria no DC).</li>
          <li><code>busca</code>: deve aparecer só o ID 1.</li>
          <li><code>id 1 &lt;novo&gt;</code> (ex.: <code>id 1 13</code>), depois <code>busca</code> de novo.</li>
          <li><code>move &lt;id&gt; 2048</code>: centro. <code>le &lt;id&gt;</code> confirma ~2048.</li>
          <li>Cole a etiqueta (página {{tab}}) e não gire mais o eixo até o horn estar preso.</li></ol></div>
        <div class="tip"><h3>Montagem</h3>
          <p>Todo servo entra no centro (2048) com a junta na posição zero: perna reta, pé paralelo ao chão.</p>
          <p>Pitch (3 e 13): o cabo vai no soquete <b>de cima</b>, o único livre em todo o curso.</p>
          <p>Yaw (1 e 11): fica na pelve, a mesma peça para os dois lados, com o horn para baixo (fase 3).</p></div>
      </div></div>""")

    def chain(rws, side):
        flip = ' class="flip"' if side == "R" else ""
        out = [f'<div class="chain"><div class="leg">perna {"esquerda" if side == "L" else "direita"}</div>']
        cards = [(rws[0]["housing"], rws[0]["housing_stl"])] + [(r["driven"], r["driven_stl"]) for r in rws]
        thumbs = {"pelvis": "pelvis", "hip_yaw_link": "yaw_link", "hip_roll_link": "roll_link", "thigh": "thigh",
                  "shin": "shin", "foot": "foot"}
        for i, (part, stl) in enumerate(cards):
            fl = flip if part != "pelvis" else ""
            note = "aloja o servo seguinte" if i < len(rws) else "fim da perna"
            out.append(f'<div class="card"><img{fl} src="thumb_{thumbs[part]}.png"><b>{esc(PART_PT[part])}</b>'
                       f'<code>{esc(stl)}</code><i>{note}</i></div>')
            if i < len(rws):
                r = rws[i]
                out.append(f'<div class="link"><div class="n">{r["id"]}</div><b>{esc(r["word"])}</b>'
                           f'<small>◀ corpo<br>horn ▶</small></div>')
        out.append("</div>")
        out.append('<div class="says">' + "".join(
            f'<div><span>{r["id"]}</span>fica {"na" if r["housing"] in ("pelvis", "thigh", "shin") else "no"} '
            f'<b>{esc(PART_PT[r["housing"]])}</b> <code>{esc(r["housing_stl"])}</code><br>o horn gira '
            f'{"a" if r["driven"] in ("thigh", "shin") else "o"} <b>{esc(PART_PT[r["driven"]])}</b> '
            f'<code>{esc(r["driven_stl"])}</code></div>' for r in rws) + "</div>")
        return "".join(out)

    pages.append(f"""<div class="page">{band("Mapa dos servos · antes da fase 2 (pernas)", "a cadeia de cada perna")}
      <div class="chainpg"><h2>Onde vai cada servo</h2>
        <div class="lead">Cada perna é uma corrente: <b>o corpo do servo fica preso na peça à esquerda dele, e o horn
        gira a peça à direita</b>. Ex.: o servo <b>3</b> (pitch) fica no elo do roll e o horn gira a coxa. Do lado do
        horn oposto fica o back hub, que entra no rolamento 688ZZ da peça girada (o yaw não tem: gira só no horn).
        A perna direita é o espelho da esquerda.</div>
        {chain(left, "L")}{chain(right, "R")}
        <div class="keyrow"><span><b>●</b> número = ID do servo</span><span>nome do arquivo = a peça impressa
        (pasta <code>build/print/cogu_v1</code>)</span><span>a pelve é uma peça só: <code>pelvis_R.stl</code> serve
        para os dois lados</span></div>
      </div></div>""")

    trs = []
    for i, r in enumerate(rows):
        hub = (f'<code>{esc(r["hub_stl"])}</code><br><small>+ 688ZZ no garfo {esc(PART_DE[r["driven"]])}</small>'
               if r["hub_stl"] else "<small>nenhum: gira só no horn</small>")
        obs = {"yaw": "horn para baixo, passa pela pelve", "pitch": "cabo no soquete de cima",
               "roll": "hub do roll: placa de 10 mm"}.get(r["key"], "")
        sep = ' class="sep"' if i == 4 else ""
        trs.append(f'<tr{sep}><td class="id"><span>{r["id"]}</span></td><td class="lab">{esc(r["label"])}</td>'
                   f'<td><b>{esc(r["word"])}</b> {"esquerda" if r["side"] == "L" else "direita"}<br>'
                   f'<small>{esc(r["what"])}</small></td>'
                   f'<td>{esc(PART_PT[r["housing"]])}<br><code>{esc(r["housing_stl"])}</code></td>'
                   f'<td>{esc(PART_PT[r["driven"]])}<br><code>{esc(r["driven_stl"])}</code></td>'
                   f'<td>{hub}</td><td><small>{esc(obs)}</small></td></tr>')
    labels = "".join(f'<div class="lbl"><b>{r["id"]}</b>{esc(r["word"])} {SIDE_LETTER[r["side"]]}</div>'
                     for r in rows)
    pages.append(f"""<div class="page">{band("Mapa dos servos · antes da fase 2 (pernas)", "tabela e etiquetas")}
      <div class="tblpg"><h2>Tabela dos servos</h2>
      <table class="tbl"><tr><th>ID</th><th>Etiqueta</th><th>Junta</th><th>O corpo do servo fica em</th>
        <th>O horn gira</th><th>Back hub (do lado oposto ao horn)</th><th>Atenção</th></tr>{"".join(trs)}</table>
      <div class="cut"><h3>Etiquetas para recortar (E = esquerda, D = direita, sempre a do robô)</h3>
        <div class="grid">{labels}</div></div></div></div>""")
    return pages


def build_pdf() -> Path:
    guide = json.loads((OUT / "steps.json").read_text())
    steps, rows = guide["steps"], guide["servos"]
    by_key = {(r["key"], r["side"]): r for r in rows}
    servo_px = json.loads((OUT / "servos.json").read_text())
    arrows = json.loads((OUT / "arrows.json").read_text())
    res = arrows.pop("_resolution")
    map_page, table_page = 4, 6        # cover, before starting, parts, then the three servo-map pages
    aspect = res[0] / res[1]
    esc = html.escape
    pages = []
    commit = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True,
                            text=True).stdout.strip()

    def band(left, right=""):
        return f'<div class="band"><span>{esc(left)}</span><span>{esc(right)}</span></div>'

    # cover
    pages.append(f"""<div class="page">{band("Cogu v1 · guia de montagem", f"gerado do CAD · commit {commit}")}
      <div class="cover"><div style="display:flex;flex-direction:column;justify-content:center;gap:6mm">
        <h1>Cogu</h1><div class="lead">Guia de montagem, passo a passo.<br>{len(steps)} etapas, das pernas à bolha.</div>
        <div class="lead" style="font-size:10pt">Cada etapa mostra as peças que entram (quadro azul), para onde vão
        (setas) e os parafusos (etiquetas escuras). As etapas das pernas mostram a perna <b>esquerda</b>; o selo
        <b>2×</b> lembra de fazer a direita também, que é o espelho dela.</div></div>
        <img src="final.jpg"></div></div>""")

    # before starting
    pages.append(f"""<div class="page">{band("Antes de começar")}
      <div class="prep"><h2>Antes de começar</h2>
      <div class="blk"><h3>1. Servos: ID e centro, um de cada vez (mapa: páginas {map_page}–{table_page})</h3>
        <table><tr><th></th><th>yaw</th><th>roll</th><th>pitch</th><th>joelho</th><th>tornozelo</th></tr>
        <tr><th>esquerda</th><td>1</td><td>2</td><td>3</td><td>4</td><td>5</td></tr>
        <tr><th>direita</th><td>11</td><td>12</td><td>13</td><td>14</td><td>15</td></tr></table>
        <ul><li>Todo STS3215 sai de fábrica com o ID 1: dê o ID com só aquele servo ligado na placa (console:
        <code>busca</code>, <code>id 1 &lt;novo&gt;</code>, <code>busca</code>) e cole a etiqueta dele (página
        {table_page}).</li>
        <li>Leve cada servo ao centro (<code>move &lt;id&gt; 2048</code>, confira com <code>le &lt;id&gt;</code>) e não
        gire mais o eixo até montar o horn.</li></ul></div>
      <div class="blk"><h3>2. Insertos M3 a quente</h3><ul>
        <li>4 na pelve (nos ressaltos) e 2 no tampo do tambor (pelo lado do tampo).</li>
        <li>Ferro a ~230 °C no PETG; o inserto fica rente, sem afundar.</li></ul></div>
      <div class="blk"><h3>3. Teste de uma junta</h3><ul>
        <li>Monte o tornozelo de uma perna (etapas 1 a 4) a seco, sem forçar, antes de todas as outras.</li>
        <li>Se o garfo não passar em volta do servo, pare: o CAD precisa de correção (PLANO.md, teste 1.1).</li></ul></div>
      <div class="blk"><h3>4. Ferramentas</h3><ul>
        <li>Chave Phillips pequena (parafusos M2 do kit dos servos).</li>
        <li>Chave Allen 2,5 mm (M3 × 8).</li>
        <li>Ferro de solda com ponta para insertos; abraçadeiras finas; barbante para medir os cabos.</li></ul></div>
      <div class="blk"><h3>5. Cabos</h3><ul>
        <li>De cada servo, o cabo sai pelo bolso para fora da perna e sobe pela face de fora até a junta de cima
        (hardware/wiring/README.md). Meça com barbante antes de cortar.</li></ul></div>
      <div class="blk"><h3>6. Bateria</h3><ul>
        <li>Nunca ligue a placa numa fonte de 12 V: os servos são de 7,4 V. Só a bateria 2S.</li>
        <li>A chave liga/desliga fica no chicote, por enquanto.</li></ul></div>
      </div></div>""")

    # inventory
    cells = "".join(f'<div class="cell"><img src="thumb_{k}.png"><b>{q}×</b><span>{esc(THUMBS[k][1])}</span></div>'
                    for k, q in INVENTORY)
    pages.append(f"""<div class="page">{band("Peças")}
      <div class="inv"><h2>Peças</h2><div class="grid">{cells}</div>
      <div class="extra"><b>Parafusos e miúdos:</b> parafusos M2 do kit dos servos (servo no alojamento, horn,
      back hub, servos do yaw na pelve, pernas no yaw); 6× M3 × 8 Allen e 6× inserto M3 × 5,7; 4× M2 autoatarraxante
      (placa); 4× chave tátil 6 × 6 × 5 e 4× O-ring 25 × 3 (pés); 2 tiras de velcro de 10 mm; fita dupla face de
      espuma; abraçadeiras finas. Sobram 2 rolamentos: o yaw não usa (gira só no horn).</div></div></div>""")

    # servo ID map, right before the legs (fase 2)
    assert len(pages) + 1 == map_page
    pages += [p.replace("{tab}", str(table_page)) for p in _map_pages(rows, servo_px, band)]

    section = None
    for s in steps:
        if s["section"] != section:
            section = s["section"]
        parts = "".join(f'<div class="it"><img src="thumb_{p["key"]}.png"><b>{p["qty"]}×</b>'
                        f'<span>{esc(THUMBS[p["key"]][1])}</span></div>' for p in s["parts"])
        box = f'<div class="box">{parts}</div>' if parts else ""
        x2 = '<div class="x2">2×<small>esq. e dir.</small></div>' if s["x2"] else ""
        warn = f'<div class="warn"><b>Atenção</b>{esc(s["note"])}</div>' if s["note"] else ""
        text = "".join(f"<p>{esc(t.replace('§MAPA§', str(map_page)))}</p>" for t in s["text"])
        chips = "".join(f'<div class="chip">{esc(c)}</div>' for c in s["chips"])
        svg = _arrow_svg(arrows.get(str(s["n"]), []), aspect)
        tags = servo_px.get(str(s["n"]), {})
        if tags:
            svg += _tag_svg(tags, aspect, rows)
        sid = ""
        if s.get("servo"):
            a, b = by_key[(s["servo"], "L")], by_key[(s["servo"], "R")]
            if s["x2"]:
                sid = (f'<div class="sid"><span>servo {esc(a["word"])}</span><b>{a["id"]}</b>'
                       f'<small>direita: {b["id"]}</small></div>')
            else:
                sid = (f'<div class="sid"><span>servos {esc(a["word"])}</span><b>{a["id"]} · {b["id"]}</b>'
                       f'<small>esq. · dir.</small></div>')
        pages.append(f"""<div class="page">{band(section, f"etapa {s['n']} de {len(steps)}")}
          <div class="stage"><img class="shot" src="step_{s['n']:02d}.jpg">{svg}</div>
          <div class="num">{s['n']}</div><div class="title">{esc(s['title'])}</div>{box}{x2}{sid}{warn}
          <div class="notes"><div class="text">{text}</div><div class="chips">{chips}</div></div></div>""")

    pages.append(f"""<div class="page">{band("Pronto")}
      <div class="cover"><div style="display:flex;flex-direction:column;justify-content:center;gap:6mm">
        <h1>Pronto.</h1><div class="lead">Próximo passo: a calibração com o robô pendurado (fase 4 do
        docs/build-guide/PLANO.md): zero e sentido de cada junta, orientação da IMU e limites.</div></div>
        <img src="final.jpg"></div></div>""")

    doc = f"<!doctype html><html lang=pt-BR><meta charset=utf-8><title>Cogu, guia de montagem</title>" \
          f"<style>{CSS}</style><body>{''.join(pages)}</body></html>"
    page = OUT / "guide.html"
    page.write_text(doc)
    PDF.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([CHROME, "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--allow-file-access-from-files",
                    f"--print-to-pdf={PDF}", page.as_uri()], check=True, capture_output=True)
    return PDF


def main(argv=None) -> int:
    cmd = (argv or sys.argv[1:] or ["steps"])[0]
    OUT.mkdir(parents=True, exist_ok=True)
    if cmd == "steps":
        steps = build_steps()
        rows = servo_table()
        for msg in check_servo_table(rows):
            print("ATENÇÃO (CAD x tabela):", msg)
        meta = json.loads(EXPLODE.read_text())
        hidden = [m["id"] for m in meta if m["group"] in MAP_HIDE_GROUPS or m["id"] in MAP_HIDE]
        servo_map = dict(view=list(MAP_VIEW), hide=hidden, servos=[r["piece"] for r in rows])
        (OUT / "steps.json").write_text(json.dumps(dict(thumbs={k: v[0] for k, v in THUMBS.items()}, steps=steps,
                                                        servo_map=servo_map, servos=rows),
                                                   indent=1, ensure_ascii=False))
        print(f"{OUT / 'steps.json'}: {len(steps)} etapas, {len(rows)} servos")
    elif cmd == "pdf":
        print(build_pdf())
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
