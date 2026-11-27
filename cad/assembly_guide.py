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

    def step(title, parts, moves, text, chips=(), view=LEG_VIEW, note=None, x2=False, show=None, section=None):
        vis = dict(placed)
        for ids, disp, _ in moves:
            for i in ids:
                vis[i] = disp
        keep = vis if show is None else {i: vis[i] for i in show}
        steps.append(dict(
            n=len(steps) + 1, title=title, section=section, x2=x2, note=note, view=view,
            parts=[dict(key=k, qty=q) for k, q in parts], chips=list(chips), text=list(text),
            show={i: list(d) for i, d in keep.items()},
            moves=[dict(ids=list(ids), disp=list(disp), frm=list(frm) if frm else None) for ids, disp, frm in moves],
        ))
        for ids, disp, _ in moves:
            for i in ids:
                placed[i] = disp

    servo_note = "Antes: o servo já tem o seu ID e está no centro (2048)."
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
        ("Canela e servo do tornozelo", "shin_L", "ankle_servo_L", "back_hub_L_ankle", "bearing_L_knee", "5 / 15",
         "do pé", "shin", "tornozelo"),
        ("Coxa e servo do joelho", "thigh_L", "knee_servo_L", "back_hub_L_knee", "bearing_L_pitch", "4 / 14",
         "da canela", "thigh", "joelho"),
        ("Elo do roll e servo do pitch", "hip_roll_link_L", "pitch_servo_L", "back_hub_L_pitch", "bearing_L_roll",
         "3 / 13", "da coxa", "roll_link", "pitch"),
        ("Elo do yaw e servo do roll", "hip_yaw_link_L", "roll_servo_L", "back_hub_roll_L_roll", None, "2 / 12",
         "do elo do roll", "yaw_link", "roll"),
    ]
    for title, link, servo, hub, bear, ids, child, key, jname in joints:
        mv = [(["" + link], SUB, None), ([servo], SUB, _mul(ax(servo), -60))]
        parts = [(key, 1), ("servo", 1)]
        text = [f"Servo ID {ids} (esquerda / direita). {servo_note}",
                "Deslize o servo no alojamento pelo lado do horn, com o cabo já plugado saindo pelo bolso."]
        if bear:
            mv.append(([bear], SUB, _bearing_in(ax(bear))))
            parts.append(("bearing", 1))
            text.append("Prense o rolamento no garfo de cima deste elo.")
        step(title, parts, mv, text, [m2_servo], x2=True, section=sec)
        step(f"Back hub do {jname}", [("hub_roll" if "roll_L_roll" in hub else "hub", 1)],
             [([hub], SUB, _mul(ax(hub), 45))],
             ["O pino do hub fica para fora. Aperte os 4 parafusos agora: depois que o garfo entra, eles somem."],
             [m2_hub], x2=True, section=sec)
        group = [link, servo, hub] + ([bear] if bear else [])
        step(f"Junta do {jname}", [],
             [(group, (0.0, 0.0, 0.0), SUB)],
             [f"Encaixe o garfo {child} em volta do servo: o pino do hub entra no rolamento, o horn assenta "
              "no paddle do outro lado.",
              "Servo em 2048 e a junta na posição zero (perna reta) antes de apertar o horn."],
             [m2_horn], x2=True, section=sec,
             note=("Primeira junta: se o garfo não passar sem abrir à força, pare e me avise (teste 1.1 do "
                   "PLANO.md).") if jname == "tornozelo" else None)

    # ---- body ---------------------------------------------------------------------------------------------------
    sec = "Corpo"
    body_ids = ["pelvis", "yaw_servo_L", "yaw_servo_R"]
    step("Servos do yaw na pelve", [("pelvis", 1), ("servo", 2)],
         [(["pelvis"], zero, None), (["yaw_servo_L"], zero, (0.0, 0.0, 70.0)), (["yaw_servo_R"], zero, (0.0, 0.0, 70.0))],
         ["IDs 1 (esquerda) e 11 (direita), no centro (2048). O corpo do servo fica em cima e o horn passa pela "
          "pelve para baixo.",
          "Os 4 insertos M3 da pelve já estão colocados (ver \"Antes de começar\")."],
         ["8× M2 do kit (4 por servo), por baixo da pelve"], view=(0.9, 0.6, 0.65), show=body_ids, section=sec)

    leg_ids = [i for i, m in meta.items() if m["group"] in ("perna esquerda", "perna direita")
               and not i.startswith("yaw_servo")]
    for i in leg_ids:                       # the right leg was built off-page, as the mirror of the left
        placed.setdefault(i, (0.0, 0.0, 0.0))
    step("Pernas na pelve", [],
         [([i for i in leg_ids if meta[i]["group"] == "perna esquerda"], zero, (0.0, 0.0, -75.0)),
          ([i for i in leg_ids if meta[i]["group"] == "perna direita"], zero, (0.0, 0.0, -75.0))],
         ["O paddle do elo do yaw encosta por baixo no horn do yaw. Perna reta, apontada para a frente.",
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


def build_pdf() -> Path:
    steps = json.loads((OUT / "steps.json").read_text())["steps"]
    arrows = json.loads((OUT / "arrows.json").read_text())
    res = arrows.pop("_resolution")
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
      <div class="blk"><h3>1. Servos: ID e centro, um de cada vez</h3>
        <table><tr><th></th><th>yaw</th><th>roll</th><th>pitch</th><th>joelho</th><th>tornozelo</th></tr>
        <tr><th>esquerda</th><td>1</td><td>2</td><td>3</td><td>4</td><td>5</td></tr>
        <tr><th>direita</th><td>11</td><td>12</td><td>13</td><td>14</td><td>15</td></tr></table>
        <ul><li>Dê o ID com só aquele servo ligado na placa e cole uma etiqueta nele.</li>
        <li>Leve cada servo ao centro (posição 2048) e não gire mais o eixo até montar o horn.</li></ul></div>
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

    section = None
    for s in steps:
        if s["section"] != section:
            section = s["section"]
        parts = "".join(f'<div class="it"><img src="thumb_{p["key"]}.png"><b>{p["qty"]}×</b>'
                        f'<span>{esc(THUMBS[p["key"]][1])}</span></div>' for p in s["parts"])
        box = f'<div class="box">{parts}</div>' if parts else ""
        x2 = '<div class="x2">2×<small>esq. e dir.</small></div>' if s["x2"] else ""
        warn = f'<div class="warn"><b>Atenção</b>{esc(s["note"])}</div>' if s["note"] else ""
        text = "".join(f"<p>{esc(t)}</p>" for t in s["text"])
        chips = "".join(f'<div class="chip">{esc(c)}</div>' for c in s["chips"])
        svg = _arrow_svg(arrows.get(str(s["n"]), []), aspect)
        pages.append(f"""<div class="page">{band(section, f"etapa {s['n']} de {len(steps)}")}
          <div class="stage"><img class="shot" src="step_{s['n']:02d}.jpg">{svg}</div>
          <div class="num">{s['n']}</div><div class="title">{esc(s['title'])}</div>{box}{x2}{warn}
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
        (OUT / "steps.json").write_text(json.dumps(dict(thumbs={k: v[0] for k, v in THUMBS.items()}, steps=steps),
                                                   indent=1, ensure_ascii=False))
        print(f"{OUT / 'steps.json'}: {len(steps)} etapas")
    elif cmd == "pdf":
        print(build_pdf())
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
