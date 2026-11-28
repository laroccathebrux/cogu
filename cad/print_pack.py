"""The print pack: the STLs of the robot (already in print orientation), named and grouped by build plate for the
A1 Mini, with a LEIA-ME in Portuguese. Run after cad/export.py (it copies from build/stl).

    uv run python -m cad.export --no-step && uv run python -m cad.print_pack     # -> build/print/cogu_v1/
"""

from __future__ import annotations

import argparse
import hashlib
import shutil
import subprocess
import sys
from datetime import date
from pathlib import Path

from cad import assembly
from cad.test_prints import build_test_prints

ROOT = Path(__file__).resolve().parents[1]

# (folder, title, [(stl in build/stl, copies, description, how it lies, supports)])
PLATES = [
    ("0_testes", "Testes de encaixe (antes de tudo)", [
        ("test_prints/fit_test.stl", 1, "pinos e furos com 0,1 / 0,2 / 0,3 / 0,4 mm de folga (entalhes = décimos)",
         "plana", "não"),
        ("test_prints/bearing_test.stl", 1, "assento do 688ZZ e o pino do back hub (com nervuras)", "plana", "não"),
        ("test_prints/servo_interface_test.stl", 1, "pedaço de paddle do horn + um back hub + anel com o assento do "
         "688ZZ, como no garfo", "como sai do arquivo", "não; 100 % de preenchimento"),
        ("test_prints/insert_test.stl", 1, "4 furos de inserto M3, para acertar a temperatura do ferro", "plana",
         "não"),
        ("test_prints/servo_fit_test.stl", 1, "o alojamento do servo das pernas, com a janela dos conectores",
         "em pé, como a coxa", "não"),
    ]),
    ("1_coxas_canelas", "Coxas e canelas", [
        ("thigh_L.stl", 1, "coxa esquerda", "em pé, fundo do alojamento na mesa", "árvore, só sob as bochechas"),
        ("thigh_R.stl", 1, "coxa direita", "idem", "idem"),
        ("shin_L.stl", 1, "canela esquerda", "idem", "idem"),
        ("shin_R.stl", 1, "canela direita", "idem", "idem"),
    ]),
    ("2_quadril", "Elos do quadril", [
        ("hip_roll_link_L.stl", 1, "elo do roll esquerdo (aloja o pitch)", "viga deitada, braço da frente para cima",
         "árvore sob a ponte de fora, o paddle de trás e a raiz do braço"),
        ("hip_roll_link_R.stl", 1, "elo do roll direito", "idem", "idem"),
        ("hip_yaw_link_L.stl", 1, "elo do yaw esquerdo (aloja o roll)", "de cabeça para baixo, disco na mesa",
         "sob o anel em volta do disco"),
        ("hip_yaw_link_R.stl", 1, "elo do yaw direito", "idem", "idem"),
    ]),
    ("3_pes_pelve_hubs", "Pés, pelve e back hubs", [
        ("foot_L.stl", 1, "pé esquerdo", "sola na mesa", "não; brim de 5 mm (os sulcos dos O-rings ficam embaixo)"),
        ("foot_R.stl", 1, "pé direito", "idem", "idem"),
        ("pelvis_R.stl", 1, "pelve (serve para os dois lados)", "face plana na mesa, ressaltos para cima", "não"),
        ("back_hub_R.stl", 6, "back hub: pitch, joelho e tornozelo, 3 por perna; 4× M3 × 4 cabeça panela",
         "disco na mesa, pino para cima", "não; 100 % de preenchimento"),
        ("back_hub_roll_R.stl", 2, "back hub do roll (placa de 10 mm), 1 por perna; 4× M3 × 6 do kit do servo",
         "idem", "idem"),
    ]),
    ("4_tambor_berco", "Tambor e berço do celular", [
        ("hip_cover_R.stl", 1, "tambor: passadores do velcro da bateria, furos dos fios dela, placa da IMU, janelas dos yaw",
         "tampo na mesa", "não"),
        ("phone_cradle_R.stl", 1, "berço do iPhone 15 Pro Max, com os postes da placa Waveshare",
         "base na mesa, trilhos em pé", "não"),
    ]),
    ("5_bolha", "Bolha de proteção do celular (depois)", [
        ("phone_guard_bubble_lower.stl", 1, "bolha, metade de baixo (PCTG)", "de cabeça para baixo, corte na mesa",
         "não"),
        ("phone_guard_bubble_upper.stl", 1, "bolha, metade de cima (PCTG)", "corte na mesa",
         "árvore só sob a coroa e o topo das costelas"),
        ("phone_guard_tpu_hoop_tyre.stl", 1, "capa do aro (TPU 95A)", "eixo em pé", "não"),
        ("phone_guard_tpu_base_sleeve.stl", 1, "capa da base (TPU 95A)", "eixo em pé", "não"),
        ("phone_guard_tpu_crown_cap.stl", 1, "capa da coroa (TPU 95A)", "domo para cima", "árvore sob o topo"),
    ]),
]

def commit() -> str:
    try:
        sha = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True,
                             text=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain", "cad"], capture_output=True,
                               text=True).stdout.strip()
        return sha + (" + mudanças ainda não commitadas em cad/" if dirty else "")
    except OSError:
        return "?"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stl", default=str(ROOT / "build" / "stl"))
    ap.add_argument("--out", default=str(ROOT / "build" / "print" / "cogu_v1"))
    args = ap.parse_args(argv)
    stl, out = Path(args.stl), Path(args.out)
    parts = assembly.build_parts()
    grams = {p.name: p.printed_mass_g for p in parts.values()}
    grams.update({p.name: p.printed_mass_g for p in build_test_prints().values()})
    pieces = {"phone_guard_bubble": 2, "phone_guard_tpu": 3}

    def mass(file: str) -> float:
        name = Path(file).stem
        for suffix in ("_L", "_R"):
            if name.endswith(suffix):
                name = name[:-2]
        for whole, n in pieces.items():
            if name.startswith(whole):
                return grams[whole] / n
        return grams[name]

    if out.exists():
        shutil.rmtree(out)
    rows, total_legs, missing = [], 0.0, []
    for folder, title, items in PLATES:
        d = out / folder
        d.mkdir(parents=True)
        rows.append(f"\n### {folder}: {title}\n")
        rows.append("| Arquivo | Cópias | O que é | Na mesa | Suporte | g cada |")
        rows.append("|---|---|---|---|---|---|")
        for file, copies, what, lies, support in items:
            src = stl / file
            if not src.exists():
                missing.append(file)
                continue
            name = Path(file).stem + (f"_x{copies}" if copies > 1 else "") + ".stl"
            shutil.copy2(src, d / name)
            g = mass(file)
            if folder[0] in "1234":
                total_legs += g * copies
            rows.append(f"| `{name}` | {copies} | {what} | {lies} | {support} | {g:.0f} |")
    if missing:
        print("faltam (rode cad/export.py antes):", ", ".join(missing))
        return 1
    text = README.format(today=date.today().strftime("%d/%m/%Y"), commit=commit(), tables="\n".join(rows),
                         total=total_legs)
    (out / "LEIA-ME.md").write_text(text)
    digest = hashlib.sha1(b"".join(p.read_bytes() for p in sorted(out.rglob("*.stl")))).hexdigest()[:10]
    print(f"{out}  ({sum(1 for _ in out.rglob('*.stl'))} STLs, ~{total_legs:.0f} g de PETG nas mesas 1–4, sha1 {digest})")
    return 0


README = """# Cogu v1: pacote de impressão

Gerado em {today} a partir do CAD do commit {commit}, por `cad/print_pack.py`. Os STLs já estão na orientação de
impressão. Se o CAD mudar: `uv run python -m cad.export --no-step && uv run python -m cad.print_pack`.

## Antes de tudo: a mesa 0, com um servo e um rolamento na mão

1. `fit_test`: **feito em 12/11**: justo no furo de 0,1, no limite no de 0,2, solto no de 0,3.
2. `bearing_test`: **feito em 13/11**: o 688ZZ entra no assento de Ø16,2 empurrando com um pouco de força e fica
   firme. É o assento de todas as peças. Falta conferir que o pino gira solto dentro do rolamento.
3. `insert_test`: acerte a temperatura do ferro até o inserto M3 ficar rente (PETG ≈ 230 °C, PLA ≈ 200 °C).
4. `servo_fit_test`: o STS3215 desliza para dentro sem forçar, o disco de trás assenta no furo, os 4 furos M2
   batem com os do servo e **os dois plugues do barramento entram pela janela**. Meça também quanto o plugue
   encaixado sobe acima da face do servo (o CAD supõe ~8 mm de plugue e ~11 mm com a curva do fio).
5. `servo_interface_test` (28/11), **antes de reimprimir as pernas e os hubs**, com um servo na mão:
   - **pedaço de paddle** (o disco de 3 mm): parafuso central do horn no lugar; o pedaço assenta plano no horn, sem
     tocar na cabeça do parafuso central (furo de Ø8), e os 4 M3 × 6 do kit passam livres e apertam. A ponta não
     pode passar do horn.
   - **back hub**: no disco de trás, com 4× M3 × 4: assenta plano sobre o ressalto do disco, as cabeças ficam rentes
     ou abaixo da face do hub e o hub não balança. Se quiser usar o parafuso central no disco, confira se ele cabe no
     rebaixo (cabeça + arruela até Ø6,5 × 2,0 acima do ressalto).
   - **anel**: prense o 688ZZ no anel e depois no pino do hub. O pino tem 3 nervuras (Ø8,2 nas cristas, núcleo
     Ø7,9): o rolamento entra com uma leve pressão do polegar e o anel de dentro **não gira no pino**.
   Se algo não bater, não reimprima nada: as medidas vão para `cad/parameters.py` (`stub_rib_diameter`,
   `HORN_CENTRE_HOLE_D`, `BACK_DISC_*`, `HubScrew`).

Se algo não bater, não imprima as pernas: as medidas vão para `cad/parameters.py` e o pacote sai de novo.

## Mesas
{tables}

Total das mesas 1–4: cerca de **{total:.0f} g**. A bolha (mesa 5) pode esperar: o robô anda sem ela.

## Parafusos do horn e dos back hubs (28/11)

O horn e o disco de trás do STS3215 são de alumínio, com **4 furos roscados M3** (não M2) num círculo de 14 mm;
o horn tem 2,5 mm de rosca e o disco de trás só 2,1 mm. O parafuso central do horn fica com a cabeça para fora, e o
disco de trás tem um ressalto de Ø9 × 1 mm virado para fora: as peças que encostam neles têm rebaixos no centro.

- **Horn (coxa, canela, pé e a frente do elo do roll)**: 4× **M3 × 6 do kit**, de fora para dentro, cabeça do lado
  de fora da placa de 3 mm (3 + 2,5 = 5,5 mm de rosca: a ponta fica rente ao horn). Furos Ø3,4 e um furo de Ø8 no
  centro para a cabeça do parafuso central do horn (e para a chave alcançá-lo).
- **Horn do yaw (elo do yaw)**: 4× M3 × 6 do kit, **por baixo, de dentro do alojamento do roll ainda vazio**: as
  cabeças ficam em rebaixos de Ø6 dentro da placa, e uma chave Phillips comprida (≥ 60 mm) entra pelos 4 furos de
  Ø5 no fundo do alojamento. Ou seja, o elo do yaw vai no horn do yaw **antes** do servo do roll entrar no elo
  (o guia de montagem ainda mostra a ordem antiga). Rebaixo de Ø7 × 3 no centro para o parafuso central do horn.
- **Back hubs do pitch, joelho e tornozelo** (`back_hub_R`, placa de 4 mm): **4× M3 × 4 de cabeça panela ou
  abaulada** (ISO 7045, ISO 7380 ou DIN 7985; cabeça até Ø5,7 × 2,2 mm; **não** use Allen cilíndrico, a cabeça de
  3 mm fica para fora). São 24 parafusos para comprar. O M3 × 6 do kit (rosca 5,5 mm) passaria 1,7 mm do disco e
  rasparia na tampa do servo.
- **Back hub do roll** (`back_hub_roll_R`, placa de 10 mm): **4× M3 × 6 do kit do servo** (cabeça Ø5,0 × 2,3), no
  fundo de um rebaixo de 6,7 mm.
- Nos hubs, furos Ø3,4 e rebaixos Ø6,0 (Ø5,6 no do roll) abertos para a borda (a borda não tem espaço para uma
  parede em volta); no centro da face que encosta no disco, um rebaixo de Ø9,6 × 1,3 para o ressalto do disco.
- **Parafuso central do horn** (o do saquinho): **sempre**, nos 10 servos. No yaw é obrigatório: a perna
  inteira fica pendurada nele.
- **Parafuso central do disco de trás**: **opcional**; cada saquinho tem um só parafuso central, e ele vai no
  horn. Sem ele o disco não escapa do eixo: fica parafusado no hub, cujo pino está prensado no rolamento, e o
  rolamento encosta no ressalto do paddle (folga máxima 0,8 mm, se a prensagem escorregar). Se quiser pôr um, os
  hubs têm um rebaixo de Ø7 no centro: cabeça + arruela até Ø6,5 × 2,0 acima do ressalto nos hubs de 4 mm, e até
  Ø6,5 × 3,3 no hub do roll. O de arruela que veio no disco provavelmente não cabe no de 4 mm.
- Os hubs saem agora **com o disco na mesa e o pino para cima** (o arquivo antigo vinha virado, com o pino na mesa
  e a placa em balanço). O pino tem 3 nervuras de prensagem em pé, que saem bem nessa posição.
- O pino entra no rolamento com uma leve pressão (3 nervuras). Na junta, empurre o garfo contra o servo com os
  dedos, alinhado, até o rolamento encostar; não martele.
- **O que mudou em 28/11** (reimprimir): `back_hub_R` ×6, `back_hub_roll_R` ×2, `thigh_L/R`, `shin_L/R`,
  `foot_L/R`, `hip_roll_link_L/R` e `hip_yaw_link_L/R`; na mesa 0, `bearing_test` e o novo `servo_interface_test`.
  Pelve, tambor, berço, bolha, `fit_test`, `insert_test` e `servo_fit_test` não mudaram.

## Configuração (bico 0,4)

- Camada 0,2 mm, **4 paredes**, preenchimento giroide 30 %; back hubs com 100 %.
- **PETG** (o cinza-claro que já está em casa serve para o protótipo; o branco fica para a versão final). O PLA Lite
  laranja serve para a mesa 0 e para testar encaixes, mas amolece perto de 55–60 °C e racha numa queda.
- Pés com brim de 5 mm.

## O que mudou desde o pacote de 30/10 (`parte_de_baixo`, não use mais)

- Coxa, canela e a viga do pitch ganharam a **janela sobre os conectores** do servo; a coxa e a canela, um bolso na
  bochecha de trás, aberto para fora da perna, onde o plugue e a curva do fio cabem. Antes os cabos do pitch, do
  joelho e do tornozelo não tinham por onde entrar.
- O elo do roll recuou o paddle de trás (conectores do roll livres) e usa o `back_hub_roll`, mais alto.
- O pé tem 130 × 67 mm e uma canaleta para os fios das chaves: entre as duas chaves, por baixo do garfo e subindo
  pela face de fora do paddle do rolamento até perto do eixo.
- O tambor e o berço têm uma janela sobre os conectores de cada yaw, e o tambor uma placa para a IMU (fita dupla
  face de espuma).
- O quadril vai a −130° (sentar quase no chão).
- Coxa e canela (27/11): a placa do horn de cima descia na frente da boca do alojamento e fechava os 13 mm de cima;
  o servo não entrava. Agora ela começa acima do servo. Peças já impressas: corte essa faixa (3 × 25 × 13 mm).
- O tambor perdeu a gaiola da bateria (16/11): ela fica solta na baia da frente, presa por 2 tiras de velcro que
  passam por 2 passadores embaixo do tampo. Os fios sobem por uma fenda de 6,5 × 12,5 mm na ponta da bateria (uma em cada ponta),
  em vez de voltar pelo meio.
- As chaves dos pés entram por baixo da sola (13/11): o botão de Ø3,43 não passava no furo de Ø2,5, e uma chave de
  5 mm de altura ficava 1 mm acima do chão.

## Montagem: pontos de atenção

- **Cabos por fora da perna**: de cada servo, o fio sai pelo bolso para o lado de fora e sobe pela face de fora até
  a junta de cima, cruzando perto do eixo (laço curto). Prenda com abraçadeira fina; meça os comprimentos com
  barbante antes de cortar (`hardware/wiring/README.md`).
- **Pitch**: com a perna toda à frente (+10 a +15°), o soquete de baixo fica com só 8,6 mm livres. Use o soquete
  de cima, com um cabo em Y (entrada e saída no mesmo plugue), ou confira na bancada que o plugue cabe.
- **Joelho e tornozelo**: a borda do disco da peça de baixo passa a 8,6 mm do soquete, só no milímetro mais perto do
  eixo: o plugue cabe, o fio deve sair para longe do eixo.
- **Chaves dos pés** (táteis 6 × 6 × 5, botão Ø3,43): entram **por baixo da sola**, botão para baixo, com as
  pernas para cima pelas duas fendas; o corpo encosta no teto de 1,3 mm e o botão fica 0,3 mm além dos O-rings
  (em pé, a chave fecha). Uma gota de cola só para não cair. Solde por cima da sola; fio de silicone 28–30 AWG (o
  de 22 AWG não cabe na canaleta de 2,5 × 1,5 mm).
- **Bateria** (tambor de cabeça para baixo): passe uma tira de velcro de 10 mm por cada passador (entre a barrinha e
  o tampo). Passe os plugues da bateria por uma das fendas do tampo (6,5 × 12,5 mm), com o lado de 11 mm ao longo
  da fenda. Deite a bateria sobre os passadores, de pé (30 mm de altura), com a ponta dos fios junto dessa fenda.
  Cada tira dá a volta na bateria (por cima, pela frente, por baixo, por trás) e fecha nela mesma; deixe a emenda
  dobrada na frente ou embaixo, nunca atrás (atrás sobram só 2,6 mm até os servos de yaw).
- **Chave liga/desliga**: o lugar no tambor ainda não foi decidido; no protótipo, fica no cabo da bateria.
- **Servos**: antes de montar, dê um ID a cada um e leve-os ao centro (2048). Os IDs do firmware são 1–5 na perna
  esquerda e 11–15 na direita, do yaw ao tornozelo (`firmware/medula/esp32/src/board.h`).
"""


if __name__ == "__main__":
    sys.exit(main())
