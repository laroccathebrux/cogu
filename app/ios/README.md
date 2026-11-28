# Cogu — app do iPhone

O cérebro do Cogu no celular (ADR-002, ADR-004). Esta é a **v0, "controle remoto"** da Fase 6 do
[`PLANO.md`](../../docs/build-guide/PLANO.md): conecta na medula (o ESP32 da placa de servos) pelo Bluetooth e fala
o protocolo do [ADR-005](../../docs/decisions/ADR-005-protocolo-celular-medula.md).

SwiftUI, iOS 17 ou mais novo, sem dependências externas e sem nenhum recurso pago da Apple.

## O que a v0 faz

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
mexendo. Serve para ver e ajustar a tela sem a placa. No Xcode: *Product › Scheme › Edit Scheme… › Run › Arguments*,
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

No Xcode: ⌘U. O que eles verificam:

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
    Protocol/              Swift puro, sem UIKit: os pacotes do ADR-005 (CoguProtocol.swift) e o estado do controle
                           e da ligação (RemoteControl.swift)
    BLE/CoguLink.swift     CoreBluetooth: procura, conecta, reconecta, manda a 10 Hz, recebe a telemetria
    UI/                    a tela: ContentView, Joystick, TelemetryPanel
  CoguTests/               testes (Swift Testing) e o JSON com os pacotes de referência
  tools/export_fixtures.py gera o JSON a partir do sim/brain/protocol.py
```
