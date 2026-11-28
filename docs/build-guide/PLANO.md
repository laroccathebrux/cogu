# Plano de execução: da bancada ao Cogu andando com o app

Escrito em 27/11/2026, com todas as peças compradas e as últimas impressões saindo. A ordem existe para **testar cada
coisa sozinha antes de ela ficar presa dentro do robô**. Primeiro a eletrônica na mesa, depois uma junta, depois as
pernas, e só então o robô inteiro. O app do iPhone corre em paralelo desde o começo, porque só precisa da placa
ligada no USB.

Legenda: 🧑 você na bancada · 🤖 código que o Claude escreve · ✅ como saber que deu certo.

---

## Fase 0: eletrônica na mesa (sem pernas)

Guia detalhado, com fotos das peças do chicote, os testes com o multímetro e onde soldar a IMU: [Cogu_fase0.pdf](Cogu_fase0.pdf) (fonte: `fase0/fase0.html`).

**0.1 Cabo de força** 🧑
Monte o chicote: Deans macho → porta-fusível (10 A) → chave KCD1 (só no positivo) → XT30 fêmea, e o rabicho
XT30 macho → plugue DC 5,5 × 2,1 com o **centro positivo**. Use fio 20–22 AWG e termo-retrátil em toda solda.
✅ Com o multímetro, antes de ligar na placa: ~7,4–8,4 V no plugue, centro positivo; a chave corta; sem curto entre
os polos com a chave ligada e a bateria desligada.

> ⚠️ **Nunca ligue a placa numa fonte de 12 V.** A Waveshare manda a tensão de entrada direto para os servos e
> recomenda 12 V, mas isso vale para os servos de 12 V. Os nossos STS3215 são de **7,4 V**: só a bateria 2S, ou uma
> fonte de bancada em 7,4–8,4 V.

**0.2 Placa no USB-C, sem servos** 🧑🤖
A placa vem com um firmware de demonstração (feito para servos SC). Ele é trocado pela medula
(`cd firmware/medula/esp32 && pio run -t upload`; feito em 28/11, a placa já roda a medula). Os comandos do console
estão em [firmware/medula/README.md](../../firmware/medula/README.md), "Console da bancada".
✅ O console serial responde (`s`, `p`, `ajuda`), e o iPhone enxerga um aparelho Bluetooth chamado **Cogu** (pelo app
gratuito nRF Connect, enquanto o nosso não existe).

**0.3 IDs dos servos, um por vez** 🧑🤖
Todo STS3215 sai de fábrica com o **ID 1**. Com dez servos no mesmo ID o barramento não funciona, então cada um
ganha o seu, **ligando um servo de cada vez** na placa:

| Perna esquerda | yaw 1 | roll 2 | pitch 3 | joelho 4 | tornozelo 5 |
|---|---|---|---|---|---|
| **Perna direita** | **yaw 11** | **roll 12** | **pitch 13** | **joelho 14** | **tornozelo 15** |

Cole uma etiqueta em cada servo na hora (etiquetas para recortar e o mapa de onde vai cada um: páginas 4–6 do
[Cogu_montagem.pdf](Cogu_montagem.pdf)). 🤖 O console da medula troca o ID (`busca`, depois `id 1 4`, e `busca`
de novo), assim não é preciso gravar o firmware da Waveshare só para isso. Os servos só têm força com a bateria no
plugue DC: o USB alimenta só o ESP32. (O caminho deles também funciona: gravar o firmware ST, entrar
na rede `ESP32_DEV`, senha `12345678`, abrir `192.168.4.1` e usar "Set New ID".)
✅ O comando de busca encontra exatamente o ID que você deu, e nenhum outro.

**0.4 Um servo de verdade, na bateria** 🧑
Ligue a bateria pelo chicote e um servo só. Mova-o pelo console (`move 4 1500`, `move 4 2600`), leia a tensão que
ele informa (`le 4`) e **leve-o ao centro (`move 4 2048`)**. Faça isso com os dez **antes de montar**: o horn é
preso com o servo no centro e a junta na posição zero.
✅ O servo gira para os dois lados, a tensão lida bate com a do multímetro e ele fica parado em 2048.

**0.5 IMU (BMI270)** 🤖🧑
🤖 O driver da **BMI270** está no firmware (acha sozinho a BMI270 ou um MPU-6050 em 0x68/0x69). 🧑 Você liga os 4
fios no I²C da placa (os mesmos do OLED: SDA 21, SCL 22, 3,3 V, GND). A placa não tem conector para isso: os fios
são soldados nos pinos do módulo ESP32 (tabela em [hardware/wiring/README.md](../../hardware/wiring/README.md)).
O comando `imu` do console imprime o acelerômetro e o giroscópio.
✅ Parada na mesa, a gravidade lida dá ~9,8 m/s² no eixo de cima e o giroscópio fica perto de zero.

**0.6 Chaves dos pés** 🤖🧑
🤖 O firmware lê as chaves nos pinos **IO32 (pé esquerdo) e IO33 (pé direito)**, chave para o GND, só como
informação (a marcha treinada não usa as chaves). 🧑 Os fios também são soldados nos pinos do módulo (8 e 9).
✅ Apertar a chave muda o valor no console.

---

## Fase 1: uma junta antes de todas

**1.1 Teste de montagem de UMA junta (joelho)** 🧑 ⚠️
Ficou uma dúvida em aberto do dia 16/11: no CAD, o garfo da peça de baixo abre 42,05 mm e o conjunto que entra nele
(placa do rolamento + cubo traseiro + servo + horn) mede 46,25 mm. O pino do cubo precisa entrar **de lado** no
rolamento, e os parafusos do cubo ficam escondidos depois que ele entra. Se as pernas já estão impressas, monte
**uma** junta a seco, **sem colar e sem forçar**, antes de qualquer outra:
- rolamento 688ZZ prensado no garfo; cubo traseiro parafusado no servo; servo parafusado na coxa;
- tente encaixar o garfo da canela por cima: pino no rolamento de um lado, horn do outro.

✅ Encaixa sem abrir o garfo à força, e a junta gira livre de −30° a +95°.
❌ Se não encaixar, **pare e me avise**: corrijo o CAD (por exemplo, um pino separado que entra por fora, pelo furo
da placa do rolamento) e reimprimo só o que mudar.

**1.2 A junta mexendo** 🧑
Com essa junta montada, ligue o servo e mova pelo console por todo o curso.
✅ Não raspa e não trava, e o cabo do servo sai pelo bolso sem esticar.

---

## Fase 2: pernas (uma de cada vez)

Guia visual, etapa por etapa (fases 1–3): [Cogu_montagem.pdf](Cogu_montagem.pdf), gerado do CAD por
`cad/assembly_guide.py`. As páginas 4–6 são o **mapa dos servos**: o robô visto de trás com o ID de cada servo,
a cadeia de cada perna (em que peça fica o corpo do servo e que peça o horn gira, com os nomes dos .stl) e a tabela
com as etiquetas para recortar. Cada etapa que mexe num servo mostra o ID dele num selo laranja.

Ordem: **pé → tornozelo → canela → joelho → coxa → pitch → roll → yaw**. Cada servo entra **no centro (2048)**, com a
junta na posição zero do modelo (perna reta, pé paralelo ao chão).
- Cabos: um trecho de cabo por junta, saindo pelo bolso para fora da perna e subindo pela face de fora
  (`hardware/wiring/README.md`). Meça os comprimentos com barbante antes de cortar.
- Pitch: o soquete de cima é o livre em todo o curso.
- Chaves dos pés: entram por baixo da sola, com o fio de 28–30 AWG pela canaleta (`build/print/cogu_v1/LEIA-ME.md`).

✅ Com o torque desligado, cada junta gira à mão por todo o curso sem raspar; com o torque ligado, cada servo
responde ao seu ID.

---

## Fase 3: corpo

Pelve com os dois yaw → pernas nos yaw → bateria no tambor (velcro, plugues pela fenda) → tambor parafusado na
pelve (M3 × 8) → IMU na plaquinha (fita dupla face de espuma, setas anotadas) → placa Waveshare nos postes do berço
→ berço no tambor → celular → bolha.
- Yaw: servo **1** à esquerda e **11** à direita (a esquerda do robô, visto de trás), corpo em cima da pelve e horn
  para baixo; ver o mapa dos servos (páginas 4–6 do [Cogu_montagem.pdf](Cogu_montagem.pdf)).
- A chave liga/desliga ainda não tem lugar no tambor. No primeiro protótipo ela fica solta no chicote; para furar a
  frente do tambor, preciso do diâmetro do corpo da KCD1 e da profundidade dela.

✅ Com o torque desligado, o robô inteiro fica de pé apoiado à mão, sem nada encostando onde não devia.

---

## Fase 4: calibração (robô pendurado, pés no ar)

Pendure o Cogu (barbante na alça da bolha, ou um suporte) com os pés a 2–3 cm do chão.
1. **Zero e sentido de cada junta** 🧑🤖: com o torque desligado, ponha cada junta na posição zero à mão; o console
   (`p`) imprime a posição crua. Mexa a junta no sentido positivo do modelo e anote se o número sobe ou desce. 🤖 Eu
   passo para `SERVO_ZERO` e `SERVO_DIR` em `esp32/src/board.h`.
2. **Orientação da IMU** 🤖: incline o robô para a frente e para a esquerda; ajusto `IMU_TO_PELVIS` até o roll e o
   pitch da telemetria baterem.
3. **Limites** 🧑: confira à mão que cada junta chega aos limites do firmware sem bater (`JOINT_RANGES_DEG` em `cad/parameters.py`).

✅ A pose "em pé" do firmware, com o torque ligado e o robô pendurado, fica igual à do simulador.

---

## Fase 5: primeiros movimentos

Sempre com a mão perto da chave, e o robô preso por um barbante frouxo nas primeiras vezes.
1. Pendurado: ligar o torque, ficar em pé, sentar, deitar; o tempo do laço (`s`) abaixo de 20 ms.
2. No chão, segurado: ficar em pé sozinho; soltar.
3. Andar devagar (0,1 m/s), depois virar; "pare" pelo app.
4. Levantar de uma queda, primeiro de costas, num tapete.

⚠️ **Corrente:** a placa aguenta **5 A**. O fusível de 10 A protege a bateria, não a placa. Os 2–3 A que estimei para
andar e levantar são chutes: meça a corrente no levantar (alicate amperímetro, ou a tensão caindo na telemetria). Se
passar de 5 A, a alimentação dos servos tem que ser dividida.

✅ Ele fica de pé 1 minuto, anda 2 m e para no "pare" em menos de 0,5 s, e levanta de costas.

---

## Fase 6: o app do iPhone (em paralelo, desde a fase 0)

Projeto em SwiftUI no próprio repositório (`app/ios`). Cada versão funciona sozinha antes da próxima.

| Versão | O que faz | Precisa do robô? |
|---|---|---|
| **v0 — controle remoto** | conecta no "Cogu" pelo Bluetooth; joystick de velocidade; botões em pé / senta / deita; **PARE** grande; telemetria (estado, bateria, roll/pitch, quedas). Os pacotes do ADR-005, testados byte a byte contra os exemplos do `protocol.py` | só a placa no USB |
| **v1 — comandos de voz offline** | "pare", "vem", "siga", "senta", "deita", "fica" pelo reconhecimento de fala do próprio iPhone, sem internet e sem LLM | idem |
| **v2 — navegação** | ARKit (onde o robô está) + LiDAR (obstáculos): ir até um ponto, seguir a pessoa, desviar. Porte do `sim/brain/navigation.py` | robô andando (fase 5) |
| **v3 — percepção e memória** | pessoas, o dono, a bola, o sofá (Vision, Core ML); o mapa com significado (`sim/brain/memory.py`) | idem |
| **v4 — conversa** | o agente da ElevenLabs (voz, ouvido e o Claude Haiku), com as ferramentas do Cogu; para a nuvem só vão a voz e um resumo em texto, nunca imagem. A chave fica no Keychain do iPhone | idem |

✅ da v0: do sofá, pelo app, o Cogu pendurado senta e levanta, e o "pare" chega à placa em menos de 0,3 s.

### Conta de desenvolvedor da Apple

**Não precisa pagar para começar.** Com o Apple ID normal, o Xcode cria um "Personal Team" e instala o app no seu
iPhone pelo cabo. Limites da conta gratuita:
- o app **expira em 7 dias**; é só abrir o Xcode e mandar de novo (1 minuto);
- até 3 apps por aparelho e 3 aparelhos.

Bluetooth, câmera, LiDAR/ARKit, microfone e reconhecimento de fala só pedem os textos de permissão do app, sem
entitlement pago. As coisas pagas (notificações push, iCloud, TestFlight, App Store) o Cogu não usa por enquanto.

O programa pago custa **US$ 99 por ano** (cobrado em moeda local onde houver). Vale pagar quando reinstalar a cada
7 dias cansar, ou quando quiser passar o app para outra pessoa pelo TestFlight.

---

## O que o Claude já pode fazer, sem o robô montado

1. Firmware: comando de troca de ID no console; driver da BMI270; leitura das chaves dos pés.
2. App v0 em SwiftUI, com os testes de pacote do ADR-005.
3. Se o teste 1.1 falhar: a correção do garfo no CAD.
