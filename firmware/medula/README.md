# A medula: o firmware do ESP32

A medula anda, senta, deita, levanta, cuida da bateria e conversa com o celular pelos pacotes do
[ADR-005](../../docs/decisions/ADR-005-protocolo-celular-medula.md). Este é o código que vai rodar na placa Waveshare
Servo Driver with ESP32, e é **o mesmo código** que o simulador roda no lugar de `sim/brain/medula.py`: o MuJoCo faz
o papel do corpo (software in the loop). Se o Cogu anda no simulador com este firmware, o firmware está certo antes
de a placa existir.

| Pasta | O que é |
|---|---|
| `src/` | O núcleo, C++ portátil sem nada de Arduino: protocolo (`protocol`), a rede neural (`mlp`), a marcha v10, o levantar v8 e o sentar/deitar com roteiro (`controllers`), as regras da medula (`medula`), o filtro da IMU (`imu`). `sil.cpp` é a ponte para o Python (só no computador). |
| `gen/` | Gerado por `tools/export.py` a partir dos checkpoints e das configurações do simulador: os pesos (`cogu_policies.h`) e cada constante e tabela (`cogu_params.h`). Não é editado à mão e não vai para o git. |
| `test/` | Os testes nativos: os pacotes de exemplo do `protocol.py` byte a byte, toda corrupção de 1 byte recusada. |
| `esp32/` | O projeto PlatformIO da placa: barramento dos servos STS3215, IMU de 6 eixos (BMI270, ou MPU-6050 se for ela que responder), as chaves dos pés, BLE (NimBLE), o laço de 50 Hz, o OLED da placa e um console serial para a bancada. Roda na placa (28/11/2026, só no USB): ver "Console da bancada" e "O OLED da placa". |

```bash
make -C firmware/medula                              # gera os headers, a biblioteca do simulador e roda os testes nativos
uv run python sim/brain/medula_c.py --test           # o firmware contra a medula em Python, e sozinho
uv run python sim/brain/pet.py --test --medula c     # o cérebro inteiro em cima do firmware
uv run python sim/brain/pet.py --test --medula robot # ... sentindo só o que o robô sente, com o filtro da IMU
uv run mjpython sim/brain/conversation.py --brain elevenlabs --voz --medula c   # conversar com o firmware
cd firmware/medula/esp32 && pio run                  # compilar para o ESP32 (uv tool install platformio)
make -C firmware/medula screens                      # cada tela do OLED em texto, sem a placa
```

## Como o firmware é conferido

1. **As redes:** os pesos exportados, numa reconstrução em NumPy e em C++, contra o JAX: diferença máxima de
   6 × 10⁻⁷ na ação, nas observações de uma corrida de verdade.
2. **Na sombra da medula em Python:** as duas recebem a mesma leitura dos sensores e os mesmos pacotes a cada passo,
   e a do Python move o corpo, numa sequência de 60 s que anda, vira, para, senta, deita, levanta, é empurrada,
   cai e levanta de novo. Os alvos dos servos ficam a no máximo 1,5 × 10⁻⁵ rad um do outro, e o estado e a
   telemetria são iguais em todos os 3000 passos.
3. **Sozinho:** os cenários do `medula.py` (celular mudo, "senta" repetido e embaralhado, bateria no fim) e os do
   cérebro (`pet.py --test` e `behavior.py --test`), com o firmware movendo o corpo.
4. **Como o robô:** o robô não mede a altura nem a velocidade do quadril. Com `--medula robot`, "parado" passa a ser
   o giroscópio abaixo de 0,3 rad/s (era a velocidade do quadril), "caído" é só a inclinação, e a gravidade vem do
   filtro do firmware alimentado pelo giroscópio e pelo acelerômetro simulados (era a orientação perfeita).

Um detalhe que só apareceu no C++: somar 0,02 s em `float` 15 vezes dá menos que 0,3, e o firmware disparava um passo
depois do Python (e o relógio da medula derivava). Os relógios e cronômetros ficam em `double`, como no Python;
o resto (a rede, os ângulos) fica em `float`.

## Resultados no simulador

`pet.py --test` (percepção só pelo celular, rádio ideal):

| Cenário | medula.py | firmware | firmware como o robô | robô, rádio ruim |
|---|---|---|---|---|
| vem, ao lado do sofá / no corredor / atrás: chega em | 11,3 / 20,7 / 8,7 s | 11,3 / 20,7 / 8,7 s | 11,1 / 19,1 / 8,5 s | 12,6 / 21,5 / 8,7 s |
| siga, a volta: distância média / p90 | 1,10 / 2,03 m | 1,12 / 2,09 m | 1,13 / 2,10 m | 1,16 / 2,17 m |
| siga, "pare": parado em | 0,34 s | 0,30 s | 0,22 s | 0,30 s |
| fica, a pessoa dá a volta: deriva | 0,22 m | 0,22 m | 0,26 m | 0,36 m |
| quedas / toques em móveis, em todos | 0 / 1 | 0 / 1 | 0 / 0 | 0 / 2 |

`behavior.py --test`:

| Cenário | medula.py | firmware | como o robô |
|---|---|---|---|
| senta / vem / deita / levanta: pronto em | 4,0 / 11,6 / 8,0 / 6,2 s | 4,0 / 11,6 / 8,0 / 6,3 s | 4,0 / 10,6 / 8,0 / 7,5 s |
| vai até o corredor / o sofá | 12,9 / 15,7 s | 13,7 / 15,7 s | 12,7 / 14,8 s |
| sozinho: senta, levanta quando a pessoa some, acha | 44 / 15 / 20 s | 44 / 15 / 20 s | 44 / 15 / 19 s |
| quedas / toques | 0 / 0 | 0 / 0 | 0 / 0 |

O "levanta" como o robô leva 1,3 s a mais: sem a velocidade do quadril, ele espera o giroscópio acalmar para
entregar à marcha.

## No ESP32

`pio run` compila para a ESP32-WROOM-32 da placa (`esp32dev`, partição de 3 MB): **997 kB de flash (32 %) e 43 kB de
RAM estática (13 %)**, com o BLE, as duas redes (320 kB de pesos, lidos direto da flash), as tabelas e o OLED (U8g2 e
4 fontes: ~17 kB de flash, ~1,5 kB de RAM). Sobra espaço para mais redes (a pose v2, movimentos novos).

O tempo do laço na placa ainda não foi medido. No Mac a marcha leva 23 µs por passo; no ESP32 (240 MHz, os pesos
vindo da flash por um cache de 32 kB) a conta dá alguns milissegundos dos 20 do passo. O console serial (`s`)
imprime o tempo de cada parte (servos e IMU, medula, escrita) e o pior laço; se a rede passar de ~5 ms, os pesos da
marcha vão para a RAM (cabem: 160 kB) ou para float16.

O laço, a cada 20 ms: lê os 10 servos (posição e velocidade, um por vez no barramento a 1 Mbps) e a IMU, passa a
gravidade pelo filtro, entrega os pacotes que chegaram pelo BLE, roda a medula e manda os alvos numa SYNC WRITE só;
a telemetria sai por notificação BLE a 10 Hz. A tensão da bateria vem dos próprios servos (um por passo).

## Console da bancada

A placa no USB, 115200 baud: `pio device monitor` (de dentro de `esp32/`), ou qualquer terminal serial. Um comando por
linha, terminado com Enter. Com a medula parada (o normal na bancada) todos funcionam; com ela rodando, os comandos
que mexem nos servos pedem `t` antes.

Ao ligar, a placa diz o que achou, por exemplo só com o USB:

```
Cogu medula: 0 de 10 servos, IMU ausente (nada respondeu em 0x68 nem 0x69), pes E solto D solto.
  sem resposta: 1 2 3 4 5 11 12 13 14 15
  I2C (SDA 21, SCL 22) responde em: 0x3C (OLED)
```

Faltar hardware não trava nada: o servo que não responde fica fora do laço (e é procurado de novo sozinho), sem IMU
ela segue rodando, e o BLE anuncia "Cogu" do mesmo jeito. **Só com o USB os servos ficam sem força**: o barramento
dos servos é alimentado só pelo plugue DC. Para os comandos de servo, a bateria tem de estar ligada.

| Comando | O que faz | Exemplo |
|---|---|---|
| `ajuda` | lista os comandos | `ajuda` |
| `s` | tempos do laço, quantos servos respondem, a IMU, os pés, a bateria | `s` |
| `p` | posição crua dos 10 servos do `board.h` (para a calibração) | `p` |
| `t` | liga/desliga a medula (torque nos 10). Só liga com os 10 servos e a IMU | `t` |
| `busca` | procura servos em todos os IDs (0–253, ~0,5 s) e lista os que responderam | `busca` |
| `id <atual> <novo>` | troca o ID de um servo e grava na EEPROM do servo | `id 1 4` |
| `move <id> <pos> [vel]` | liga o torque do servo e leva-o à posição (0–4095, centro 2048); `vel` em passos/s, padrão 600, 0 = máxima | `move 4 2048` |
| `le <id>` | posição, velocidade, carga, tensão, temperatura, torque e o byte de erro | `le 4` |
| `torque <id\|todos> <on\|off>` | torque de um servo, ou dos 10 do `board.h`. `off` sempre funciona (e para a medula) | `torque 4 off` |
| `imu` | acelerômetro (m/s²) e giroscópio (rad/s). Se a IMU faltava, procura de novo; se não achar, lista quem responde no I²C | `imu` |
| `pes` | as chaves dos pés. Com a medula parada, cada mudança também aparece sozinha | `pes` |
| `tela` | o quadro que o OLED mostra agora, em texto (128 × 32, `#` = aceso), e quantos pedaços faltam enviar | `tela` |

O `s` também diz quanto o OLED custou no pior passo (desenho e pedaço). O "worst loop" é o pior passo **sem** comando
do console: um comando que imprime ou varre o barramento leva o que leva, e o estouro que ele causa é contado à parte
("overruns N (M com comando do console)").

**Dar o ID 4 (joelho esquerdo) a um servo novo.** Todo STS3215 sai de fábrica com o ID 1. Ligue **só esse servo** na
placa, com a bateria:

```
busca          -> 1 servo(s): 1
id 1 4         -> ok: o servo 1 agora e o 4 (gravado na EEPROM)
busca          -> 1 servo(s): 4
move 4 2048    -> servo 4 -> 2048 (vel 600), torque ligado
le 4           -> servo 4: pos 2048, ..., 7.9 V, 28 C, torque ligado, erro 0x00
torque 4 off
```

O `id` destrava a EEPROM do servo (registro 55), escreve o ID (registro 5), trava de novo e confere: o ID novo tem de
responder e o antigo não. Ele recusa se o ID novo já existe no barramento (dois servos ligados) e avisa se o ID não
está na lista do `board.h` (perna esquerda 1–5, direita 11–15).

A IMU é procurada em 0x68 e 0x69: se o registro 0x00 diz 0x24 é a BMI270 (o firmware carrega nela o arquivo de
configuração da Bosch, 8 kB, a cada vez que liga), se o 0x75 diz que é da família MPU-6050 usa o driver antigo, e
se nada responde é "IMU ausente". As chaves dos pés ficam nos pinos 32 (esquerdo) e 33 (direito), com pull-up interno:
apertada = ligada ao GND. Por enquanto só aparecem no console; a marcha treinada não usa as chaves.

**Ainda não testado no hardware** (28/11/2026, a placa só no USB): o `busca`, o `id`, o `move`, o `le` e o
`torque` com um servo de verdade; a BMI270 (a carga da configuração e os eixos); as chaves dos pés. Sem nada
ligado, todos falham com a mensagem certa, sem travar.

## O OLED da placa

O display da placa é de 0,91", 128 × 32 pixels, controlador SSD1306 (o `M96-16-SSD1306` de 14 pinos do esquema), no
I²C em 0x3C, o mesmo barramento da IMU. Ele mostra o estado da medula; o firmware desenha com as fontes da U8g2 num
quadro de 512 bytes e manda o quadro ele mesmo (`esp32/src/screen.*` desenha, `esp32/src/oled.*` manda). As letras
grandes têm 10 px (~1,8 mm), para ler a meio metro; as pequenas são detalhe para quem está na bancada. Sem acento: as
fontes só têm ASCII.

**Ao ligar** (1,5 s): a marca.

```
+--------------------------------+
|                                |
|   cogu.                 medula |
|                                |
+--------------------------------+
```

**A tela de estado**, o normal:

```
+--------------------------------+
| PARADA                    7.9V |  o estado da medula e a bateria
| BLE conectado           IMU ok |  o celular e a IMU
| E ##### D ##### 10/10  pe [][] |  os 10 servos e os pés
+--------------------------------+
```

- **Linha 1, o estado:** `PARADA` (medula desligada, sem torque: o normal na bancada), e com ela ligada `EM PE`,
  `ANDANDO`, `SENTANDO`, `SENTADO`, `DEITANDO`, `DEITADO`, `LEVANTANDO` ou `CAIU` (levantando sozinha depois de
  uma queda). **A bateria** vem de um servo; `--V` quando nenhum responde (só o USB). Abaixo de 7,0 V ela pisca
  invertida (caixa acesa).
- **Linha 2:** `BLE conectado` (o celular está ligado) ou `BLE anunciando` (esperando, com o nome "Cogu"); `IMU ok`
  ou `IMU --`.
- **Linha 3:** uma caixinha por servo, na ordem da cadeia de cada perna: `E` = esquerda, IDs 1–5 (guinada, rolagem,
  arfagem, joelho, tornozelo), `D` = direita, 11–15. Cheia = responde, vazia = não responde, piscando = responde
  com um erro no byte de status (tensão, temperatura, sobrecarga...). Depois quantos respondem e os dois pés
  (cheio = chave apertada).

**Os alertas**, só com a medula ligada, tomam a tela **invertida** (fundo aceso, para ver de longe). Enquanto durarem,
alternam com a tela de estado: 3 s o alerta, 2 s o estado.

```
+--------------------------------+   +--------------------------------+   +--------------------------------+
| BATERIA!                       |   | FALHA SERVO                    |   | SEM COMANDO                    |
| 6.7V: corte em 6.8V            |   | faltam: 2 13                   |   | celular mudo > 0.3 s           |
| senta e nao levanta            |   | o celular e avisado            |   | parada no lugar                |
+--------------------------------+   +--------------------------------+   +--------------------------------+
```

A falha de servo diz quem falta (`faltam: 2 13`), ou o primeiro erro de status (`servo 4: sobrecarga`), ou
`IMU parou`. O `SEM COMANDO` é o watchdog: aparece também quando a medula é ligada pelo `t` do console, sem celular.

**Os comandos do console** mostram o resultado por 4 s (por cima de tudo, porque quem digitou está olhando):

```
+--------------------------------+   +--------------------------------+   +--------------------------------+
| BUSCA: 3                       |   | SERVO 4                        |   | ID 1 -> 4                      |
| IDs 1 4 11                     |   | pos 2048  7.9V  28C            |   | ok, gravado                    |
| procurou de 0 a 253            |   | carga -12.5% torque on         |   | na EEPROM do servo             |
+--------------------------------+   +--------------------------------+   +--------------------------------+
```

Também `MOVE 4`, `TORQUE 4 OFF`, `MEDULA LIGADA` / `MEDULA PARADA` / `NAO LIGA` (o `t`), `IMU BMI270` / `IMU AUSENTE`
e `PES`; o `busca` mostra `BUSCA...` enquanto procura. `make -C firmware/medula screens` desenha cada tela no
computador, pixel a pixel (`esp32/tools/screens.cpp`), e o `tela` do console imprime o quadro que a placa está
mostrando.

**Como o OLED fica fora do orçamento do laço.** Mandar o quadro inteiro de uma vez seguraria o I²C (e a IMU) por
~12 ms a 400 kHz. Em vez disso:

1. O OLED é a última coisa do passo, depois de ler os servos e a IMU, rodar a medula e escrever os alvos.
2. Quatro vezes por segundo o firmware olha o estado e só redesenha se o que a tela mostra mudou (o texto, um pisca,
   a vez do alerta). Desenhar custa ~1,3–1,5 ms de CPU (a U8g2 decodifica cada letra) e nada de barramento; olhar e
   não redesenhar, ~0,3 ms.
3. O quadro vai em 16 pedaços de 32 bytes (um quarto de cada uma das 4 páginas de 8 linhas), e só os pedaços que
   diferem do que o painel já mostra. Cada pedaço leva ~1,2 ms no I²C; no máximo 2 por passo, e nenhum no passo que
   desenhou. Uma tela parada não usa o barramento; uma tela nova inteira chega em ~0,2 s.
4. Cada desenho e cada pedaço só começa se faltarem pelo menos 6 ms para o fim dos 20 ms do passo. Com a medula
   pesada, o OLED espera (a tela atrasa); o laço não.
5. Sem painel (ou se ele parar de responder 3 vezes seguidas) nada é mandado; ele é procurado de novo a cada 2 s.

Medido na placa só com o USB (28/11/2026: sem servos, sem IMU, medula parada), `s` a cada 10 s, 50 Hz:

| | antes do OLED | com o OLED |
|---|---|---|
| pior passo, tela parada | 2,14–2,17 ms | 2,41–2,44 ms |
| pior passo, tela mudando | — | 4,32–4,59 ms |
| estouros dos 20 ms (fora os comandos do console) | 0 | 0 |
| custo do OLED no pior passo | — | 2,2 ms (2 pedaços); 2,5 ms no primeiro desenho |

Os ~2 ms do pior passo "antes" são o ping de um servo que falta (procurado a cada 10 passos, 2 ms de timeout); o pior
passo "com" é esse ping somado a 2 pedaços no mesmo passo. Com os 10 servos e a medula rodando ainda não foi medido.

## Revisável (bancada)

- Os pinos (servos em 18/19, I²C em 21/22), os IDs dos servos e a calibração de cada junta (`esp32/src/board.h`):
  o console serial (`p`) imprime as posições cruas para medir o zero e o sentido de cada uma.
- A IMU: a BMI270 a ±4 g e ±1000 °/s, 100 Hz com o filtro normal (~40 Hz), como estava o MPU-6050; a orientação
  dela no quadril (`IMU_TO_PELVIS`); o ganho do filtro (2 /s); o viés do giroscópio (ainda não é medido ao ligar).
- As chaves dos pés nos pinos 32 e 33 (16 e 17 são o par reserva). A placa não tem conector livre: os fios dos pés e
  os 4 da IMU são soldados nos pinos do módulo ESP32 (ver `hardware/wiring/README.md`).
- O limiar de "parado" pelo giroscópio (0,3 rad/s) e "caído" só pela inclinação.
- O torque fica desligado ao ligar a placa, até o primeiro comando do celular (ou `t` no console), e a marcha
  começa de onde as pernas estão. A medula só liga com os 10 servos e a IMU respondendo; o celular, sem isso, só vê o
  bit de falha de servo na telemetria.
- A falha de servo só é avisada (bit 3 da telemetria); desligar o torque nela fica para depois de ver as falhas reais.
- O sentar e deitar continuam com o roteiro, sem a política pose v2 (como no simulador).
- O OLED: a orientação (`OLED_FLIP` no `board.h`, se a imagem ficar de cabeça para baixo onde a placa for montada),
  as palavras e o tamanho das letras, os alertas alternando com o estado (3 s / 2 s), 4 s para o resultado de um
  comando, 6 ms de folga mínima e 2 pedaços por passo.
