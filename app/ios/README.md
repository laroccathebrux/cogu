# Cogu — app do iPhone

O cérebro do Cogu no celular (ADR-002, ADR-004). Começou como a **v0, "controle remoto"** da Fase 6 do
[`PLANO.md`](../../docs/build-guide/PLANO.md): conecta na medula (o ESP32 da placa de servos) pelo Bluetooth e fala
o protocolo do [ADR-005](../../docs/decisions/ADR-005-protocolo-celular-medula.md). Agora tem três abas:

| Aba | Para quem | O que faz |
|---|---|---|
| **Controle** | quem dirige o Cogu de longe | o controle remoto da v0, igual a antes (abaixo) |
| **LiDAR** | o celular que vai no robô | o que o LiDAR do iPhone vê: imagem de profundidade, radar visto de cima e o obstáculo mais perto |
| **Rosto** | o celular que vai no robô | um rosto que fala com a voz do Cogu (ElevenLabs), com a boca sincronizada com o áudio |

SwiftUI, iOS 17 ou mais novo, sem dependências externas e sem nenhum recurso pago da Apple.

## LiDAR

ARKit com `sceneDepth` (e `smoothedSceneDepth` quando existe), só enquanto a aba está na tela. Cada quadro de
profundidade (256 × 192, em metros) é copiado na hora para fora do ARKit e processado fora da thread principal, até
15 vezes por segundo (um quadro que chega com outro ainda em processamento é descartado). Mostra:

- **o obstáculo mais perto**, em letras grandes, e para que lado (laranja quando está a menos de 50 cm);
- **a profundidade** colorida na paleta: perto laranja, longe preto (modo escuro) ou branco (modo claro); cinza onde
  não há leitura (vidro, espelho, longe demais);
- **o radar visto de cima**: o Cogu embaixo, anéis a cada metro até 5 m, o espaço que ele vê livre em laranja claro
  e os obstáculos em laranja.

Obstáculo é o que está entre 5 e 60 cm acima do chão (o Cogu tem ~40 cm). O chão é a altura mais baixa com muitos
pontos, então também funciona com o celular na mão; se o chão não aparece, a câmera é tomada a 38,6 cm (a do Cogu).
Pede a câmera (`NSCameraUsageDescription`); a imagem e a profundidade não saem do celular (ADR-004). Sem LiDAR
(iPhones que não são Pro, o Simulador) a aba diz isso; o do Cogu é o 15 Pro Max.

## Rosto e voz

O rosto ocupa a tela inteira: olhos que piscam e passeiam (sacadas), sobrancelhas e pálpebras com o humor da frase,
bochechas, a cabeça que balança um pouco quando ele fala. Quatro estados: **à toa**, **ouvindo** (olhos maiores,
"ondas" dos lados), **pensando** (olha para cima, pontinhos) e **falando**. Os olhos seguem o dedo na tela; um toque
o faz falar. Com *Reduzir movimento* ligado, a cabeça e as sacadas param (a boca continua falando). Desenhado com
`Canvas` + `TimelineView` a 60 quadros por segundo, só enquanto a aba está aberta.

**De onde vem a voz** (`Voice/CoguVoice.swift`), na ordem:

1. **Frases gravadas** na voz do Cogu (as 33 frases fixas do `sim/brain`, em `Cogu/Voice/Frases/`): tocam sem
   internet e sem chave.
2. **ElevenLabs ao vivo**, se houver uma chave: o mesmo modelo e a mesma voz do `sim/brain/eleven.py`
   (`eleven_flash_v2_5`, português), pelo `text-to-speech/…/with-timestamps`, que devolve o áudio e o instante de
   cada letra.
3. Sem chave, sem internet ou com erro: a frase gravada "Agora não consigo pensar; só entendo os comandos simples."
   (ADR-004, item 5: a voz é sempre a dele; sem nuvem ele fala menos, não troca para uma voz sintética.)

**Como a boca acompanha o áudio:** o áudio é decodificado uma vez e tocado por um `AVAudioEngine`. Das amostras sai
o volume a cada 10 ms (normalizado à frase, abre rápido e fecha mais devagar, como uma mandíbula). Das letras sai a
forma da boca (*visemas*: "a" aberta, "o"/"u" redonda, "i"/"e" esticada, "m"/"b"/"p" fechada, "f"/"v"...), com as
grafias que não soam como se escrevem ("lh", "nh", "que"). A cada quadro o rosto lê a posição do áudio que está
tocando e combina: a forma da letra daquele instante, aberta pelo volume daquele instante. Com a ElevenLabs as letras
vêm com o tempo certo; nas frases gravadas o tempo de cada letra é estimado espalhando as letras pela parte com som.

**A chave da ElevenLabs** nunca vai no app, no repositório nem no Info.plist. Para usar a voz ao vivo: na aba Rosto,
toque no botão de onda (canto de cima) › cole a chave › *Guardar no Keychain*. Ela fica só no Keychain deste iPhone
(não sincroniza, não vai para backup) e só sai no cabeçalho `xi-api-key` das chamadas à ElevenLabs. Use uma chave
restrita (só texto para fala) e com limite de créditos, criada no site da ElevenLabs. Na mesma tela dá para trocar o
id da voz, testar uma frase e ouvir as gravadas.

**Frases gravadas novas:** grave com `uv run python sim/brain/eleven.py --say "…"` (a chave fica no seu shell) e
copie para o app, na raiz do repositório:

```sh
uv run python app/ios/tools/export_phrases.py
```

**O que falta para conversar:** o microfone (reconhecimento no aparelho para os comandos fixos, Scribe para o resto)
e o agente da ElevenLabs com as ferramentas do Cogu (como no `sim/brain/eleven.py`, pelo WebSocket). Entram por
`FaceConversation`: pôr `phase` em `.listening` / `.thinking` e chamar `voice.say(resposta)`.

## Controle (o que a v0 faz)

- **Procura e conecta no "Cogu"** (pelo UUID do serviço `c0901000-…-0001` ou pelo nome), abre o canal de comando
  (`…1001`) e assina a telemetria (`…1002`). Se a ligação cair, reconecta sozinho; lembra da placa entre uma abertura
  e outra do app.
- **Manda o comando inteiro 10 vezes por segundo** enquanto está conectado. Isso também mantém a medula acordada: sem
  comando por 0,3 s ela fica parada no lugar (flag *watchdog*).
- **Joystick de velocidade**: para cima anda para a frente (até 0,30 m/s), para baixo dá ré (até 0,10 m/s), para os
  lados vira (até 1 rad/s). São as faixas em que a marcha foi treinada; a medula limita de qualquer jeito. Soltou, volta
  para zero na hora.
- **Em pé (levanta) / Senta / Deita**: cada toque é um pedido novo (o *id do pedido de postura* sobe 1), mandado na
  hora. "Em pé" sentado ou deitado faz o Cogu levantar (o protocolo não tem um "levanta" separado). O app mostra
  "pedido atendido" quando a telemetria devolve o mesmo id.
- **PARE**: o botão vermelho fica sempre na parte de baixo da tela. Manda o comando na hora com a flag PARE (zera a
  velocidade sem rampa) e fica travado: todos os comandos seguintes levam a flag, até você tocar em *liberar o
  joystick*. Se o app for para o fundo, ele também para.
- **Telemetria**: estado, bateria (laranja com bateria baixa, vermelha no corte), roll/pitch, velocidade que a marcha
  está fazendo, quedas, os alertas (watchdog, bateria baixa, corte, falha de servo) e a ligação: pacotes por segundo,
  % perdida, RSSI, pacotes recusados e o atraso de ida e volta (do comando até a telemetria que o confirma; inclui
  a espera da próxima telemetria, até ~100 ms).

Ao conectar, o app **lê a telemetria antes de mandar o primeiro comando** e copia dela o último id de postura e o
último seq. Assim, abrir o app com o Cogu sentado não o faz levantar sozinho.

## O que a v0 não faz

Voz (v1), navegação com ARKit/LiDAR (v2), percepção e memória (v3), conversa (v4). Também não anda de lado (vy fica
em 0), não tem os campos de postura expressiva (byte 11, reservado) e não funciona com o app em segundo plano.

## Abrir e rodar

1. Abra `app/ios/Cogu.xcodeproj` no Xcode (27 ou mais novo; o projeto usa as pastas sincronizadas, então qualquer
   arquivo novo em `Cogu/` ou `CoguTests/` entra sozinho).
2. **Assinatura (só na primeira vez):** clique no projeto *Cogu* › alvo **Cogu** › aba *Signing & Capabilities*.
   Deixe *Automatically manage signing* marcado e, em **Team**, escolha o seu **Personal Team** (o seu Apple ID; se
   não aparecer, *Add Account…*). Faça o mesmo no alvo **CoguTests** se quiser rodar os testes no aparelho. O Team
   fica em branco no repositório de propósito.
   - Se o Xcode reclamar que o *bundle identifier* já existe, troque `io.github.laroccathebrux.cogu` por outro
     qualquer (por exemplo com o seu nome) na mesma aba.
3. Ligue o iPhone no Mac pelo cabo, desbloqueie e confie no computador. Escolha o iPhone no seletor de destino, lá em
   cima, e aperte **Run** (⌘R).
4. Na primeira vez o iPhone recusa abrir um app de desenvolvedor desconhecido: em **Ajustes › Geral › VPN e
   Gerenciamento de Dispositivo**, toque no seu Apple ID e em *Confiar*. Nos iPhones com iOS 16 ou mais novo também
   é preciso ligar o **Modo de Desenvolvedor** (Ajustes › Privacidade e Segurança › Modo de Desenvolvedor) e
   reiniciar.
5. Na primeira abertura o app pede o Bluetooth: permita.

**Conta gratuita:** o app instalado pelo Personal Team **expira em 7 dias**. Quando parar de abrir, é só ligar o
cabo e apertar Run de novo (1 minuto). Limites: 3 apps por aparelho e 3 aparelhos. Nenhum recurso pago é usado (sem
push, iCloud ou TestFlight); o Bluetooth só pede o texto de permissão, que já está no Info.plist gerado
(`NSBluetoothAlwaysUsageDescription`).

**O Bluetooth não funciona no Simulador** (ele mostra "Este aparelho não tem Bluetooth LE"). Para falar com a placa
é preciso rodar no iPhone de verdade.

**Modo demonstração (só no Simulador e em Debug):** com o argumento `-demo`, o app finge uma medula: conecta na
hora, responde aos botões (senta, deita, levanta com a animação do estado) e ao joystick, e mostra a telemetria
mexendo. Serve para ver e ajustar a tela sem a placa. Nas outras abas: o LiDAR mostra uma sala de mentira (chão,
paredes, sofá à esquerda, uma bola rolando, uma pessoa andando e uma porta de vidro sem leitura) passando pelo mesmo
processamento; o Rosto passa sozinho por à toa › ouvindo › pensando › falando com as frases gravadas (com som) e se
cala depois de 3 minutos sem toque (um toque recomeça). `-tab lidar` ou `-tab rosto` abre direto naquela aba:
`xcrun simctl launch booted io.github.laroccathebrux.cogu -demo -tab rosto`. No Xcode: *Product › Scheme › Edit Scheme… › Run › Arguments*,
marque `-demo` (já está lá, desmarcado). Pelo terminal: `xcrun simctl launch booted io.github.laroccathebrux.cogu -demo`.
Na versão Release o modo não existe.

## Testando com a placa

Com a medula gravada (`firmware/medula/esp32`) e a placa ligada no USB:

1. Abra o app perto da placa: o status passa por "Procurando o Cogu…" › "Conectando…" › **Conectado** (bolinha verde).
2. A telemetria deve chegar a ~10 Hz. Com os servos sem torque, o primeiro comando válido liga o torque (veja o
   comentário no `main.cpp`): **segure o Cogu pendurado** antes de conectar.
3. Teste o PARE primeiro, depois Senta / Em pé, e só então o joystick. No monitor serial da placa, o `s` mostra os
   comandos aceitos, recusados (CRC), velhos (seq) e os disparos do watchdog.

## Testes

Os testes de unidade (Swift Testing) rodam no Simulador, sem Bluetooth:

```sh
cd app/ios
xcrun simctl list devices available            # escolha um iPhone da lista
xcodebuild test -project Cogu.xcodeproj -scheme Cogu \
  -destination 'platform=iOS Simulator,name=iPhone Duo'
```

No Xcode: ⌘U. (O `xcodebuild test` desliga o simulador que estiver aberto com o app; use outro aparelho.) O que eles
verificam:

- **voz e rosto:** letras › visemas (acentos, "lh", "que"), a boca fecha no silêncio e no "m/b/p", o volume a cada
  10 ms (normalizado, ataque rápido), o tempo estimado das letras, a linha do tempo e a mistura entre letras, a
  resposta da ElevenLabs com as marcas de tempo, as frases gravadas que vão no app; **três frases seguidas no
  alto-falante de verdade, com a boca abrindo em cada uma**; o humor de cada frase; o animador (pisca e reabre, olhar
  dentro dos olhos, segue o dedo, a boca só fala falando, estados e humores, *Reduzir movimento*);
- **LiDAR:** salas feitas por ray casting a partir de um celular em pé (parede à frente, só o chão, caixa à esquerda,
  tapete e prateleira que não atrapalham, celular na mão a 1,2 m, baixa confiança) › setores do radar, o mais perto,
  o chão; a imagem em pé com as cores certas nos dois modos; a sala da demonstração;

- **byte a byte** contra os pacotes do `sim/brain/protocol.py`: os 5 pacotes de referência do ADR-005 (os mesmos do
  `firmware/medula/test`) e mais 15 gerados pelo mesmo código Python (valores negativos, saturados, arredondamento
  "meio para o par", todos os estados e posturas); codifica, decodifica e codifica de novo;
- **qualquer byte corrompido é recusado**: em cada pacote, cada byte trocado por cada um dos outros 255 valores (e o
  XOR 0x5A da referência);
- tamanho errado, tipo trocado, versão errada, postura ou estado fora da faixa;
- seq que dá a volta (`newer`), o PARE travado, os ids de postura, a sincronização ao conectar e as contas da
  ligação (atraso, perda, taxa).

Os pacotes ficam em `CoguTests/Fixtures/protocol_examples.json`. **Se o protocolo mudar**, gere de novo a partir da
referência (só precisa do Python padrão), na raiz do repositório:

```sh
python3 app/ios/tools/export_fixtures.py
```

## Organização

```
app/ios/
  Cogu.xcodeproj           projeto (alvos Cogu e CoguTests, esquema compartilhado "Cogu")
  Cogu/
    CoguApp.swift          entrada do app
    UI/RootView.swift      as três abas
    Protocol/              Swift puro, sem UIKit: os pacotes do ADR-005 (CoguProtocol.swift) e o estado do controle
                           e da ligação (RemoteControl.swift)
    BLE/CoguLink.swift     CoreBluetooth: procura, conecta, reconecta, manda a 10 Hz, recebe a telemetria
    UI/                    o controle: ContentView, Joystick, TelemetryPanel
    Lidar/                 DepthProcessing (Swift puro: profundidade › radar e imagem), LidarModel (ARKit),
                           DemoDepth (a sala de mentira), LidarScreen
    Voice/                 Visemes (Swift puro: letras, volume, tempo), ElevenLabs (TTS e Keychain), Phrasebook,
                           CoguVoice (o alto-falante), Frases/ (as frases gravadas e o frases.json)
    Face/                  FaceAnimator (Swift puro: o que o rosto faz), FaceView (o desenho), FaceScreen,
                           VoiceSettingsSheet
  CoguTests/               testes (Swift Testing) e o JSON com os pacotes de referência
  tools/export_fixtures.py gera o JSON a partir do sim/brain/protocol.py
  tools/export_phrases.py  copia as frases gravadas de build/elevenlabs/frases para o app
```
