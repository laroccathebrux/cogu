// The medula on the ESP32: every 20 ms read the servos and the IMU, take the phone's packets, run the medula (the
// same C++ as in the simulator), write the servo goals; telemetry over BLE at 10 Hz. A serial console for the bench
// (115200 baud, one command per line: 'ajuda' lists them).
//
// Safety on the bench: the torque stays off at power-on. It goes on with the first valid COMMAND from the phone or
// the console's 't', only with the 10 servos and the IMU answering, and the medula starts from wherever the legs are
// (no jump to `rest`).
//
// Missing hardware is not an error at power-on: a servo that does not answer is left out of the loop (and looked
// for again, one ID every 0.2 s), no IMU is reported as "IMU ausente", and the console and BLE work with nothing
// plugged in but the USB.
//
// The board's OLED shows the state (screen.h): looked at 4 times a second and redrawn when it changes, sent last in
// the step and only with time to spare, at most two 32-byte pieces per step (oled.h), so the display never costs
// the control loop its period.
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "imu.h"
#include "imu6.h"
#include "medula.h"
#include "oled.h"
#include "screen.h"
#include "sts.h"

using cogu::Medula;
using cogu::Sensors;

namespace {

constexpr float STEP_RAD = 2.0f * 3.14159265f / 4096.0f;   // one STS3215 step
constexpr uint32_t PERIOD_US = 20000;                       // 50 Hz
constexpr uint16_t ALL_SERVOS = (1u << cogu::NU) - 1;
constexpr int MISSES_TO_DROP = 5;                           // reads in a row without answer: the servo is gone
const char* SERVICE_UUID = "c0901000-6f9b-4b3a-9c3e-436f67750001";   // "Cogu"
const char* COMMAND_UUID = "c0901001-6f9b-4b3a-9c3e-436f67750001";
const char* TELEMETRY_UUID = "c0901002-6f9b-4b3a-9c3e-436f67750001";
// the OLED: the splash for 1.5 s, then the state looked at every 250 ms (at once after a console command); pieces go
// only while at least 6 ms of the step are left (a piece takes ~1.2 ms), two at most
constexpr uint32_t SPLASH_MS = 1500, DRAW_MS = 250, OLED_PROBE_MS = 2000;
constexpr int32_t OLED_SLACK_US = 6000;
constexpr int OLED_PIECES_PER_STEP = 2;

sts::Bus bus;
imu6::Imu imu;
cogu::GravityFilter gravity_filter;
Medula medula;
NimBLEServer* ble_server = nullptr;
NimBLECharacteristic* telemetry_chr = nullptr;
screen::Screen scr;
oled::Panel panel;
bool redraw = false;                         // a console result to show now
bool torque_on = false, imu_ok = false;      // torque_on: the medula drives the 10 servos
bool body_ok = false;                        // the last read_body(): the 10 servos and the IMU, no fault
uint16_t present = 0;                        // bit j: servo board::SERVO_ID[j] answers
uint16_t servo_error = 0;                    // bit j: its last status byte reported a fault
uint8_t servo_status[cogu::NU] = {};         // ... that status byte
uint8_t misses[cogu::NU] = {};
uint32_t bus_errors = 0, overruns = 0, overruns_console = 0, loops = 0;
// µs, for the console's 's'. t_max is the worst whole step without a console command in it (a command that prints
// or scans the bus takes as long as it takes, and is counted apart in overruns_console)
uint32_t t_sense = 0, t_act = 0, t_write = 0, t_max = 0;
uint32_t t_oled = 0, t_oled_max = 0;         // the display's share of the step (drawing and sending)
uint32_t t_draw_max = 0, t_piece_max = 0;    // ... one drawing, one piece
float volts = 0;                             // 0 = no servo has told us yet
bool foot[2] = {false, false};               // pressed (L, R), debounced over 2 loops

// a few packets from the BLE task to the control loop
struct Packet {
  uint8_t data[20];
  uint8_t n;
};
constexpr int QUEUE = 8;
Packet queue[QUEUE];
volatile int q_head = 0, q_tail = 0;
portMUX_TYPE q_mux = portMUX_INITIALIZER_UNLOCKED;

class CommandWrites : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    const std::string v = c->getValue();
    if (v.size() > sizeof(Packet::data)) return;
    portENTER_CRITICAL(&q_mux);
    const int next = (q_head + 1) % QUEUE;
    if (next != q_tail) {                         // full: drop (the next one carries the whole state again)
      memcpy(queue[q_head].data, v.data(), v.size());
      queue[q_head].n = static_cast<uint8_t>(v.size());
      q_head = next;
    }
    portEXIT_CRITICAL(&q_mux);
  }
};

bool pop(Packet* p) {
  bool got = false;
  portENTER_CRITICAL(&q_mux);
  if (q_tail != q_head) {
    *p = queue[q_tail];
    q_tail = (q_tail + 1) % QUEUE;
    got = true;
  }
  portEXIT_CRITICAL(&q_mux);
  return got;
}

void start_ble() {
  NimBLEDevice::init("Cogu");
  NimBLEDevice::setMTU(23);
  NimBLEServer* server = NimBLEDevice::createServer();
  ble_server = server;
  NimBLEService* svc = server->createService(SERVICE_UUID);
  NimBLECharacteristic* cmd = svc->createCharacteristic(COMMAND_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  cmd->setCallbacks(new CommandWrites());
  telemetry_chr = svc->createCharacteristic(TELEMETRY_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  svc->start();
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();
}

int count_present() { return __builtin_popcount(present); }

void print_missing() {
  if (present == ALL_SERVOS) return;
  Serial.print("  sem resposta:");
  for (int j = 0; j < cogu::NU; ++j)
    if (!(present >> j & 1)) Serial.printf(" %u", board::SERVO_ID[j]);
  Serial.println();
}

// the servos and the IMU -> the medula's Sensors (pelvis frame, MJCF joint order and units). False if a servo is
// missing or reports a fault, or the IMU is missing.
bool read_body(Sensors* s, int tick) {
  bool ok = present == ALL_SERVOS;
  for (int j = 0; j < cogu::NU; ++j) {
    if (!(present >> j & 1)) continue;
    uint8_t raw[4], err = 0;
    if (!bus.read(board::SERVO_ID[j], sts::PRESENT_POSITION, raw, 4, &err)) {
      ok = false;
      ++bus_errors;
      if (++misses[j] >= MISSES_TO_DROP) {
        present &= ~(1u << j);
        servo_error &= ~(1u << j);
      }
      continue;
    }
    misses[j] = 0;
    const int16_t pos = sts::from_sm(static_cast<uint16_t>(raw[0] | raw[1] << 8));
    const int16_t vel = sts::from_sm(static_cast<uint16_t>(raw[2] | raw[3] << 8));
    s->q[j] = board::SERVO_DIR[j] * (pos - board::SERVO_ZERO[j]) * STEP_RAD;
    s->qd[j] = board::SERVO_DIR[j] * vel * STEP_RAD;
    servo_status[j] = err;
    if (err & 0x2F) {                             // voltage, angle, overheat, overload... (status bits)
      ok = false;
      servo_error |= 1u << j;
    } else {
      servo_error &= ~(1u << j);
    }
  }
  // look for one missing servo every 10 steps (a ping that times out costs 2 ms)
  const int k = (tick / 10) % cogu::NU;
  if (tick % 10 == 0 && !(present >> k & 1) && bus.ping(board::SERVO_ID[k])) {
    present |= 1u << k;
    misses[k] = 0;
  }
  // the battery, from one answering servo per step (the first one that answers while there is no reading yet)
  int v_j = tick % cogu::NU;
  for (int j = 0; volts == 0 && j < cogu::NU; ++j)
    if (present >> j & 1) {
      v_j = j;
      break;
    }
  uint8_t v;
  if ((present >> v_j & 1) && bus.read(board::SERVO_ID[v_j], sts::PRESENT_VOLTAGE, &v, 1)) volts = v * 0.1f;
  s->volts = volts;
  float g[3] = {0, 0, 0}, a[3] = {0, 0, 9.81f};
  if (imu_ok) imu_ok = imu.read(g, a);
  for (int i = 0; i < 3; ++i) {                   // to the pelvis frame
    s->gyro[i] = 0;
    float ai = 0;
    for (int k = 0; k < 3; ++k) {
      s->gyro[i] += board::IMU_TO_PELVIS[i][k] * g[k];
      ai += board::IMU_TO_PELVIS[i][k] * a[k];
    }
    s->lin_vel[i] = ai;                           // (scratch: the accelerometer in the pelvis frame)
  }
  gravity_filter.update(s->gyro, s->lin_vel, cogu::DT);
  gravity_filter.gravity(s->gravity);
  s->truth = false;
  s->height = 0;
  for (float& x : s->lin_vel) x = 0;
  return ok && imu_ok;
}

void write_goals(const float* target) {
  int16_t pos[cogu::NU];
  for (int j = 0; j < cogu::NU; ++j) {
    const float steps = board::SERVO_ZERO[j] + board::SERVO_DIR[j] * target[j] / STEP_RAD;
    pos[j] = static_cast<int16_t>(constrain(lroundf(steps), 0, 4095));
  }
  bus.sync_goal(board::SERVO_ID, pos, cogu::NU);
}

// The medula only starts with the whole body there; otherwise why not, on the console.
bool can_start(bool say) {
  if (present == ALL_SERVOS && imu_ok) return true;
  if (say) {
    Serial.printf("medula nao liga: %d de %d servos, IMU %s\n", count_present(), cogu::NU, imu.name());
    print_missing();
  }
  return false;
}

void start_medula(const Sensors& s) {
  torque_on = true;
  bus.torque(board::SERVO_ID, cogu::NU, true);
  medula.begin(s, false);
}

// the foot switches: pressed = LOW (switch to GND, internal pull-up); a change counts after 2 equal readings
void read_feet() {
  static bool prev[2] = {false, false};
  const int pin[2] = {board::FOOT_L, board::FOOT_R};
  for (int i = 0; i < 2; ++i) {
    const bool now = digitalRead(pin[i]) == LOW;
    if (now == prev[i] && now != foot[i]) {
      foot[i] = now;
      if (!torque_on) Serial.printf("pe %s: %s\n", i == 0 ? "esquerdo" : "direito", now ? "apertado" : "solto");
    }
    prev[i] = now;
  }
}

// ---- the OLED -------------------------------------------------------------------------------------------------

// the servo fault in a few words, for the alert: who is missing, or the first status byte with a fault, or the IMU
void fault_text(char* out, size_t n) {
  out[0] = '\0';
  if (present != ALL_SERVOS) {
    int k = snprintf(out, n, "faltam:");
    for (int j = 0; j < cogu::NU; ++j) {
      if (present >> j & 1) continue;
      char id[5];
      snprintf(id, sizeof(id), " %u", board::SERVO_ID[j]);
      if (k + strlen(id) + 3 > n) {                 // no room for the rest (and the " +")
        strncat(out, " +", n - k - 1);
        break;
      }
      strncat(out, id, n - k - 1);
      k += strlen(id);
    }
  } else if (servo_error) {
    static const char* const bit_name[8] = {"tensao", "sensor", "temperatura", "corrente", "?", "sobrecarga", "?",
                                            "?"};
    const int j = __builtin_ctz(servo_error);
    const int b = __builtin_ctz(servo_status[j] & 0x2F);
    snprintf(out, n, "servo %u: %s", board::SERVO_ID[j], bit_name[b]);
  } else if (!imu_ok) {
    snprintf(out, n, "IMU parou");
  }
}

screen::Status screen_status() {
  screen::Status st;
  st.ms = millis();
  st.running = torque_on;
  st.state = medula.state();
  const float* c = medula.cmd();
  st.moving = torque_on && (c[0] != 0 || c[1] != 0 || c[2] != 0);
  st.volts = volts;
  st.low_battery = volts > 0 && volts < cogu::LOW_VOLTS;
  st.cutoff = medula.cutoff();
  st.watchdog = medula.watchdog();
  st.servo_fault = !body_ok;
  st.present = present;
  st.servo_error = servo_error;
  st.ble_connected = ble_server != nullptr && ble_server->getConnectedCount() > 0;
  st.imu_ok = imu_ok;
  st.foot[0] = foot[0];
  st.foot[1] = foot[1];
  if (torque_on && !body_ok) fault_text(st.fault, sizeof(st.fault));
  return st;
}

// The display's turn, last in the step: look at the state 4 times a second and draw if what it shows changed (~1.3 ms
// of CPU, no bus), or else send at most two pieces (~1.2 ms each); each only if at least OLED_SLACK_US of the step
// are left. `deadline` is when this step's 20 ms end.
void display_step(uint32_t deadline) {
  static uint32_t last_draw = 0, last_probe = 0;
  const uint32_t t0 = micros(), now = millis();
  auto room = [&] { return static_cast<int32_t>(deadline - micros()) > OLED_SLACK_US; };
  if (!panel.ok() && now - last_probe >= OLED_PROBE_MS && room()) {   // unplugged, or not there at power-on
    last_probe = now;
    panel.begin(scr.frame(), board::OLED_FLIP);
  }
  bool drew = false;
  if (now >= SPLASH_MS && (redraw || now - last_draw >= DRAW_MS) && room()) {
    const uint32_t d0 = micros();
    drew = scr.draw(screen_status());
    last_draw = now;
    redraw = false;
    if (micros() - d0 > t_draw_max) t_draw_max = micros() - d0;
  }
  for (int i = 0; i < OLED_PIECES_PER_STEP && !drew && room(); ++i) {   // a step that drew sends nothing
    const uint32_t p0 = micros();
    if (!panel.step()) break;
    if (micros() - p0 > t_piece_max) t_piece_max = micros() - p0;
  }
  t_oled = micros() - t0;
  if (t_oled > t_oled_max) t_oled_max = t_oled;
}

// a console command's result on the OLED for 4 s
void show(const char* title, const char* line2 = "", const char* line3 = "") {
  scr.note(millis(), title, line2, line3);
  redraw = true;
}

// ---- the bench console ----------------------------------------------------------------------------------------

void help() {
  Serial.print(
      "Console da medula (uma linha por comando):\n"
      "  s                      tempos do laco, servos, IMU, pes, bateria\n"
      "  p                      posicao crua dos 10 servos (calibracao do board.h)\n"
      "  t                      liga/desliga a medula (torque nos 10); so com os 10 servos e a IMU\n"
      "  busca                  procura servos em todos os IDs (0-253) e lista os que responderam\n"
      "  id <atual> <novo>      troca o ID de um servo (um so no barramento). Ex.: id 1 4\n"
      "  move <id> <pos> [vel]  liga o torque e leva o servo a pos (0-4095, centro 2048); vel em passos/s\n"
      "                         (padrao 600, 0 = maxima). Ex.: move 4 2048\n"
      "  le <id>                posicao, velocidade, carga, tensao, temperatura, torque. Ex.: le 4\n"
      "  torque <id|todos> <on|off>   torque de um servo ou dos 10 do board.h. Ex.: torque 4 off\n"
      "  imu                    acelerometro (m/s2) e giroscopio (rad/s); procura a IMU de novo se faltar\n"
      "  pes                    as chaves dos pes (mudancas tambem aparecem sozinhas com a medula parada)\n"
      "  tela                   o que o OLED mostra agora, em texto (128 x 32)\n"
      "  ajuda                  esta lista\n");
}

// "12" -> 12; false if not a whole number in [lo, hi]
bool number(const char* tok, long lo, long hi, long* out) {
  if (tok == nullptr) return false;
  char* end;
  const long v = strtol(tok, &end, 10);
  if (end == tok || *end != '\0' || v < lo || v > hi) return false;
  *out = v;
  return true;
}

bool medula_busy() {
  if (!torque_on) return false;
  Serial.println("a medula esta rodando: 't' para parar antes");
  return true;
}

void cmd_status() {
  const auto& st = medula.stats();
  Serial.printf("loops %u overruns %u (%u com comando do console) | sense %u us, medula %u us, write %u us, "
                "worst loop %u us | bus errors %u | state %u | cmds %u rejected %u stale %u watchdog %u\n",
                loops, overruns, overruns_console, t_sense, t_act, t_write, t_max, bus_errors, medula.state(),
                st.commands,
                st.rejected, st.stale, st.watchdog);
  Serial.printf("servos %d/%d | IMU %s", count_present(), cogu::NU, imu.name());
  if (imu_ok) Serial.printf(" (0x%02X)", imu.addr());
  if (volts > 0) Serial.printf(" | bateria %.1f V", volts);
  else Serial.print(" | bateria: sem leitura (nenhum servo)");
  Serial.printf(" | pes E %s D %s | medula %s\n", foot[0] ? "apertado" : "solto", foot[1] ? "apertado" : "solto",
                torque_on ? "ligada" : "parada");
  if (panel.ok())
    Serial.printf("OLED ok | tela: pior passo %u us (desenho %u us, pedaco de %d bytes %u us) | %u pedacos enviados\n",
                  t_oled_max, t_draw_max, oled::PIECE, t_piece_max, panel.pieces_sent());
  else Serial.println("OLED ausente (procurado de novo a cada 2 s)");
  print_missing();
  t_max = 0;
  t_oled_max = t_draw_max = t_piece_max = 0;
}

void cmd_positions() {                            // raw positions, for the calibration in board.h
  for (int j = 0; j < cogu::NU; ++j) {
    uint8_t raw[2];
    if (bus.read(board::SERVO_ID[j], sts::PRESENT_POSITION, raw, 2))
      Serial.printf("id %2u: %d\n", board::SERVO_ID[j], raw[0] | raw[1] << 8);
    else
      Serial.printf("id %2u: sem resposta\n", board::SERVO_ID[j]);
  }
}

void cmd_toggle(const Sensors& s) {
  if (torque_on) {
    torque_on = false;
    bus.torque(board::SERVO_ID, cogu::NU, false);
    Serial.println("medula parada, torque desligado");
    show("MEDULA PARADA", "torque desligado");
  } else if (can_start(true)) {
    start_medula(s);
    Serial.println("medula ligada, torque ligado");
    show("MEDULA LIGADA", "torque nos 10");
  } else {
    char l2[22];
    snprintf(l2, sizeof(l2), "servos %d/%d, IMU %s", count_present(), cogu::NU, imu_ok ? "ok" : "--");
    show("NAO LIGA", l2, "precisa dos 10 e da IMU");
  }
}

void cmd_scan() {
  if (medula_busy()) return;
  Serial.println("procurando IDs 0-253 (~0,5 s)...");
  show("BUSCA...", "procurando 0 a 253");     // the scan holds the loop: send this note now, whole (~12 ms)
  scr.draw(screen_status());
  panel.flush();
  redraw = false;
  uint8_t found[32];
  const int n = bus.scan(found, 32);
  if (n == 0) {
    Serial.println("nenhum servo respondeu (servo ligado? bateria ligada? cabo no conector da placa?)");
    show("BUSCA: 0", "nenhum servo", "bateria ligada? cabo?");
    return;
  }
  Serial.printf("%d servo(s):", n);
  for (int i = 0; i < n; ++i) Serial.printf(" %u", found[i]);
  Serial.println();
  char title[17], ids[22] = "IDs";
  snprintf(title, sizeof(title), "BUSCA: %d", n);
  for (int i = 0; i < n; ++i) {
    char id[6];
    snprintf(id, sizeof(id), " %u", found[i]);
    if (strlen(ids) + strlen(id) + 3 > sizeof(ids)) {   // keep room for the " +"
      strcat(ids, " +");
      break;
    }
    strcat(ids, id);
  }
  show(title, ids, "procurou de 0 a 253");
}

void cmd_set_id(char* a, char* b) {
  if (medula_busy()) return;
  long from, to;
  if (!number(a, 0, sts::MAX_ID, &from) || !number(b, 0, sts::MAX_ID, &to)) {
    Serial.println("uso: id <atual> <novo>, IDs de 0 a 253. Ex.: id 1 4");
    return;
  }
  char title[17], l2[22];
  snprintf(title, sizeof(title), "ID %ld -> %ld", from, to);
  switch (bus.set_id(static_cast<uint8_t>(from), static_cast<uint8_t>(to))) {
    case sts::Bus::ID_OK: {
      bool listed = false;
      for (uint8_t id : board::SERVO_ID) listed |= id == to;
      Serial.printf("ok: o servo %ld agora e o %ld (gravado na EEPROM)%s\n", from, to,
                    listed ? "" : " -- atencao: esse ID nao esta no board.h");
      show(title, "ok, gravado", listed ? "na EEPROM do servo" : "atencao: fora do board.h");
      break;
    }
    case sts::Bus::ID_NO_SERVO:
      Serial.printf("nenhum servo com ID %ld respondeu ('busca' mostra os que existem)\n", from);
      snprintf(l2, sizeof(l2), "nenhum servo com ID %ld", from);
      show(title, l2, "'busca' lista os IDs");
      break;
    case sts::Bus::ID_TAKEN:
      Serial.printf("o ID %ld ja responde no barramento: deixe so um servo ligado\n", to);
      snprintf(l2, sizeof(l2), "o ID %ld ja existe", to);
      show(title, l2, "deixe so um servo ligado");
      break;
    case sts::Bus::ID_UNLOCK_FAILED:
      Serial.printf("o servo %ld nao aceitou destravar a EEPROM; nada foi mudado\n", from);
      show(title, "EEPROM nao destravou", "nada foi mudado");
      break;
    case sts::Bus::ID_NOT_VERIFIED:
      Serial.printf("escrito, mas a conferencia falhou: rode 'busca' (o servo pode ter ficado com %ld ou %ld)\n", from,
                    to);
      show(title, "nao conferiu", "rode 'busca'");
      break;
  }
}

void cmd_move(char* a, char* b, char* c) {
  if (medula_busy()) return;
  long id, pos, vel = 600;
  if (!number(a, 0, sts::MAX_ID, &id) || !number(b, 0, 4095, &pos) || (c != nullptr && !number(c, 0, 4000, &vel))) {
    Serial.println("uso: move <id> <pos 0-4095> [vel 0-4000 passos/s]. Ex.: move 4 2048");
    return;
  }
  char title[17], l2[22];
  snprintf(title, sizeof(title), "MOVE %ld", id);
  snprintf(l2, sizeof(l2), "-> %ld, vel %ld", pos, vel);
  const uint8_t on = 1;
  if (!bus.write(static_cast<uint8_t>(id), sts::TORQUE_ENABLE, &on, 1)) {
    Serial.printf("o servo %ld nao respondeu\n", id);
    show(title, "nao respondeu");
    return;
  }
  if (bus.goal(static_cast<uint8_t>(id), static_cast<int16_t>(pos), static_cast<uint16_t>(vel), 50)) {
    Serial.printf("servo %ld -> %ld (vel %ld), torque ligado\n", id, pos, vel);
    show(title, l2, "torque ligado");
  } else {
    Serial.printf("o servo %ld nao confirmou o alvo\n", id);
    show(title, l2, "nao confirmou o alvo");
  }
}

void cmd_read(char* a) {
  long id;
  if (!number(a, 0, sts::MAX_ID, &id)) {
    Serial.println("uso: le <id>. Ex.: le 4");
    return;
  }
  uint8_t r[8], tq = 0, err = 0;   // 56..63: position, speed, load, voltage, temperature
  char title[17];
  snprintf(title, sizeof(title), "SERVO %ld", id);
  if (!bus.read(static_cast<uint8_t>(id), sts::PRESENT_POSITION, r, 8, &err)) {
    Serial.printf("o servo %ld nao respondeu\n", id);
    show(title, "nao respondeu");
    return;
  }
  bus.read(static_cast<uint8_t>(id), sts::TORQUE_ENABLE, &tq, 1);
  const int pos = sts::from_sm(static_cast<uint16_t>(r[0] | r[1] << 8));
  const int vel = sts::from_sm(static_cast<uint16_t>(r[2] | r[3] << 8));
  const int raw_load = r[4] | r[5] << 8;          // bit 10 is the direction, 0..1000 = 0..100 %
  const float load = (raw_load & 0x3FF) * ((raw_load & 0x400) ? -0.1f : 0.1f);
  Serial.printf("servo %ld: pos %d, vel %d passos/s, carga %.1f %%, %.1f V, %u C, torque %s, erro 0x%02X\n", id, pos,
                vel, load, r[6] * 0.1f, r[7], tq ? "ligado" : "desligado", err);
  char l2[22], l3[26];
  snprintf(l2, sizeof(l2), "pos %d  %.1fV  %uC", pos, r[6] * 0.1f, r[7]);
  if (err) snprintf(l3, sizeof(l3), "carga %.0f%% erro 0x%02X", load, err);
  else snprintf(l3, sizeof(l3), "carga %.1f%% torque %s", load, tq ? "on" : "off");
  show(title, l2, l3);
}

void cmd_torque(char* a, char* b) {
  const bool all = a != nullptr && strcmp(a, "todos") == 0;
  long id = 0;
  const bool on = b != nullptr && (strcmp(b, "on") == 0 || strcmp(b, "1") == 0);
  const bool off = b != nullptr && (strcmp(b, "off") == 0 || strcmp(b, "0") == 0);
  if ((!all && !number(a, 0, sts::MAX_ID, &id)) || (!on && !off)) {
    Serial.println("uso: torque <id|todos> <on|off>. Ex.: torque 4 off");
    return;
  }
  if (off && torque_on) {                         // off always works: it also stops the medula
    torque_on = false;
    Serial.println("medula parada");
  }
  if (on && medula_busy()) return;
  const uint8_t v = on ? 1 : 0;
  char title[17], l2[22];
  if (all) snprintf(title, sizeof(title), "TORQUE %s", on ? "ON" : "OFF");
  else snprintf(title, sizeof(title), "TORQUE %ld %s", id, on ? "ON" : "OFF");
  if (all) {
    bus.torque(board::SERVO_ID, cogu::NU, on);
    Serial.printf("torque %s nos 10 (%d respondem)\n", on ? "ligado" : "desligado", count_present());
    snprintf(l2, sizeof(l2), "nos 10 (%d respondem)", count_present());
    show(title, l2);
  } else if (bus.write(static_cast<uint8_t>(id), sts::TORQUE_ENABLE, &v, 1)) {
    Serial.printf("servo %ld: torque %s\n", id, on ? "ligado" : "desligado");
    show(title, on ? "ligado" : "desligado");
  } else {
    Serial.printf("o servo %ld nao respondeu\n", id);
    show(title, "nao respondeu");
  }
}

void print_i2c() {
  uint8_t found[16];
  const int n = imu6::i2c_scan(found, 16);
  Serial.print("  I2C (SDA 21, SCL 22) responde em:");
  for (int i = 0; i < n; ++i) Serial.printf(" 0x%02X%s", found[i], found[i] == 0x3C ? " (OLED)" : "");
  Serial.println(n == 0 ? " nada" : "");
}

void cmd_imu() {
  if (!imu_ok && !torque_on) {                    // plugged in after power-on: look again
    imu_ok = imu.begin() != imu6::Chip::NONE;
    if (imu_ok) Serial.printf("IMU encontrada: %s em 0x%02X\n", imu.name(), imu.addr());
  }
  if (!imu_ok) {
    Serial.printf("IMU ausente (%s)\n", imu.problem());
    print_i2c();
    show("IMU AUSENTE", "nada em 0x68 / 0x69", "ou nao configurou");
    return;
  }
  char title[17];
  snprintf(title, sizeof(title), "IMU %s", imu.name());
  float g[3], a[3];
  if (!imu.read(g, a)) {
    Serial.printf("%s em 0x%02X parou de responder\n", imu.name(), imu.addr());
    show(title, "parou de responder");
    return;
  }
  Serial.printf("%s 0x%02X | acel %+6.2f %+6.2f %+6.2f m/s2 (|a| %.2f) | giro %+6.3f %+6.3f %+6.3f rad/s\n",
                imu.name(), imu.addr(), a[0], a[1], a[2], sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), g[0], g[1],
                g[2]);
  char l2[22], l3[26];
  snprintf(l2, sizeof(l2), "|a| %.2f m/s2", sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]));
  snprintf(l3, sizeof(l3), "giro %.2f %.2f %.2f", g[0], g[1], g[2]);
  show(title, l2, l3);
}

void cmd_feet() {
  Serial.printf("pe esquerdo (GPIO%d): %s | pe direito (GPIO%d): %s\n", board::FOOT_L,
                foot[0] ? "apertado" : "solto", board::FOOT_R, foot[1] ? "apertado" : "solto");
  char l2[22];
  snprintf(l2, sizeof(l2), "E %s D %s", foot[0] ? "apertado" : "solto", foot[1] ? "apertado" : "solto");
  show("PES", l2, "GPIO 32 e 33");
}

// the frame the OLED is showing (or about to: the pieces still on their way), as text
void cmd_screen() {
  char row[screen::W + 1];
  char edge[screen::W + 3];
  memset(edge + 1, '-', screen::W);
  edge[0] = edge[screen::W + 1] = '+';
  edge[screen::W + 2] = '\0';
  Serial.println(edge);
  for (int y = 0; y < screen::H; ++y) {
    scr.ascii_row(y, row);
    Serial.printf("|%s|\n", row);
  }
  Serial.println(edge);
  if (panel.ok())
    Serial.printf("OLED em 0x%02X, %s, %d pedacos de %d por enviar\n", oled::ADDR, panel.lit() ? "aceso" : "apagado",
                  panel.pending(), oled::PIECES);
  else Serial.println("OLED ausente: o quadro acima nao esta em lugar nenhum");
}

void run(char* line, const Sensors& s) {
  char* save = nullptr;
  char* cmd = strtok_r(line, " \t", &save);
  if (cmd == nullptr) return;
  char* a = strtok_r(nullptr, " \t", &save);
  char* b = strtok_r(nullptr, " \t", &save);
  char* c = strtok_r(nullptr, " \t", &save);
  if (strcmp(cmd, "s") == 0) cmd_status();
  else if (strcmp(cmd, "p") == 0) cmd_positions();
  else if (strcmp(cmd, "t") == 0) cmd_toggle(s);
  else if (strcmp(cmd, "busca") == 0) cmd_scan();
  else if (strcmp(cmd, "id") == 0) cmd_set_id(a, b);
  else if (strcmp(cmd, "move") == 0) cmd_move(a, b, c);
  else if (strcmp(cmd, "le") == 0) cmd_read(a);
  else if (strcmp(cmd, "torque") == 0) cmd_torque(a, b);
  else if (strcmp(cmd, "imu") == 0) cmd_imu();
  else if (strcmp(cmd, "pes") == 0) cmd_feet();
  else if (strcmp(cmd, "tela") == 0) cmd_screen();
  else if (strcmp(cmd, "ajuda") == 0 || strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) help();
  else Serial.printf("comando desconhecido: '%s' ('ajuda' lista os comandos)\n", cmd);
}

// collects a line (echoing it, with backspace) and runs it at CR or LF; true if a command ran
bool console(const Sensors& s) {
  static char line[64];
  static int n = 0;
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (n == 0) continue;                       // the LF of a CRLF, or an empty line
      Serial.println();
      line[n] = '\0';
      n = 0;
      run(line, s);
      return true;                                // one command per step
    }
    if ((ch == '\b' || ch == 0x7F) && n > 0) {
      --n;
      Serial.print("\b \b");
    } else if (ch >= ' ' && n < static_cast<int>(sizeof(line)) - 1) {
      line[n++] = ch;
      Serial.write(ch);
    }
  }
  return false;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(board::FOOT_L, INPUT_PULLUP);
  pinMode(board::FOOT_R, INPUT_PULLUP);
  bus.begin(Serial1, board::SERVO_BAUD, board::SERVO_RX, board::SERVO_TX);
  Wire.begin(board::I2C_SDA, board::I2C_SCL, 400000);
  Wire.setTimeOut(10);
  scr.begin();
  scr.splash();
  if (panel.begin(scr.frame(), board::OLED_FLIP)) panel.flush();   // the splash, before the slow parts below
  imu_ok = imu.begin() != imu6::Chip::NONE;
  for (int j = 0; j < cogu::NU; ++j)
    if (bus.ping(board::SERVO_ID[j])) present |= 1u << j;
  for (int i = 0; i < 2; ++i) read_feet();
  Serial.printf("\nCogu medula: %d de %d servos, ", count_present(), cogu::NU);
  if (imu_ok) Serial.printf("IMU %s em 0x%02X", imu.name(), imu.addr());
  else Serial.printf("IMU ausente (%s)", imu.problem());
  Serial.printf(", pes E %s D %s.\n", foot[0] ? "apertado" : "solto", foot[1] ? "apertado" : "solto");
  print_missing();
  if (!imu_ok) print_i2c();
  Serial.println(panel.ok() ? "OLED: ok (0x3C)" : "OLED: nao respondeu em 0x3C");
  Serial.println("Torque desligado: 't' (ou o celular) liga a medula. 'ajuda' lista os comandos.");
  start_ble();
  Serial.println("BLE: anunciando como \"Cogu\"");
}

void loop() {
  static uint32_t next = micros();
  static Sensors s{};
  static float target[cogu::NU];
  static int tick = 0;
  const uint32_t t0 = micros();
  const bool ok = read_body(&s, tick);
  body_ok = ok;
  read_feet();
  const uint32_t t1 = micros();
  if (torque_on) medula.sense(s);
  medula.set_servo_fault(!ok);
  Packet p;
  while (pop(&p)) {
    if (!torque_on) {                              // the first valid command turns the torque on
      cogu::proto::Command c;
      if (!cogu::proto::decode(p.data, p.n, &c)) continue;
      static uint32_t said = 0;                    // why not, at most every 5 s
      const bool say = millis() - said > 5000;
      if (say) said = millis();
      if (!can_start(say)) continue;
      start_medula(s);
    }
    medula.receive(p.data, p.n, medula.time());
  }
  const uint32_t t2 = micros();
  if (torque_on) medula.act(target);
  const uint32_t t3 = micros();
  if (torque_on) write_goals(target);
  const uint32_t t4 = micros();
  if (tick % 5 == 0 && telemetry_chr != nullptr) {  // 10 Hz
    uint8_t out[cogu::proto::TEL_SIZE];
    const int n = medula.telemetry(out);
    telemetry_chr->setValue(out, n);
    telemetry_chr->notify();
  }
  display_step(next + PERIOD_US);                  // last, and only with time to spare
  const bool ran = console(s);
  t_sense = t1 - t0;
  t_act = t3 - t2;
  t_write = t4 - t3;
  const uint32_t took = micros() - t0;
  if (!ran && took > t_max) t_max = took;
  ++loops;
  ++tick;
  next += PERIOD_US;
  const int32_t wait = static_cast<int32_t>(next - micros());
  if (wait > 0) delayMicroseconds(wait);
  else {
    ++overruns;
    if (ran) ++overruns_console;
    next = micros();
  }
}
