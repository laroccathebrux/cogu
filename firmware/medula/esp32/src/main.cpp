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

sts::Bus bus;
imu6::Imu imu;
cogu::GravityFilter gravity_filter;
Medula medula;
NimBLECharacteristic* telemetry_chr = nullptr;
bool torque_on = false, imu_ok = false;      // torque_on: the medula drives the 10 servos
uint16_t present = 0;                        // bit j: servo board::SERVO_ID[j] answers
uint8_t misses[cogu::NU] = {};
uint32_t bus_errors = 0, overruns = 0, loops = 0;
uint32_t t_sense = 0, t_act = 0, t_write = 0, t_max = 0;   // µs, for the console's 's'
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
      if (++misses[j] >= MISSES_TO_DROP) present &= ~(1u << j);
      continue;
    }
    misses[j] = 0;
    const int16_t pos = sts::from_sm(static_cast<uint16_t>(raw[0] | raw[1] << 8));
    const int16_t vel = sts::from_sm(static_cast<uint16_t>(raw[2] | raw[3] << 8));
    s->q[j] = board::SERVO_DIR[j] * (pos - board::SERVO_ZERO[j]) * STEP_RAD;
    s->qd[j] = board::SERVO_DIR[j] * vel * STEP_RAD;
    if (err & 0x2F) ok = false;                   // voltage, angle, overheat, overload... (status bits)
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
  Serial.printf("loops %u overruns %u | sense %u us, medula %u us, write %u us, worst loop %u us | bus errors %u | "
                "state %u | cmds %u rejected %u stale %u watchdog %u\n",
                loops, overruns, t_sense, t_act, t_write, t_max, bus_errors, medula.state(), st.commands,
                st.rejected, st.stale, st.watchdog);
  Serial.printf("servos %d/%d | IMU %s", count_present(), cogu::NU, imu.name());
  if (imu_ok) Serial.printf(" (0x%02X)", imu.addr());
  if (volts > 0) Serial.printf(" | bateria %.1f V", volts);
  else Serial.print(" | bateria: sem leitura (nenhum servo)");
  Serial.printf(" | pes E %s D %s | medula %s\n", foot[0] ? "apertado" : "solto", foot[1] ? "apertado" : "solto",
                torque_on ? "ligada" : "parada");
  print_missing();
  t_max = 0;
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
  } else if (can_start(true)) {
    start_medula(s);
    Serial.println("medula ligada, torque ligado");
  }
}

void cmd_scan() {
  if (medula_busy()) return;
  Serial.println("procurando IDs 0-253 (~0,5 s)...");
  uint8_t found[32];
  const int n = bus.scan(found, 32);
  if (n == 0) {
    Serial.println("nenhum servo respondeu (servo ligado? bateria ligada? cabo no conector da placa?)");
    return;
  }
  Serial.printf("%d servo(s):", n);
  for (int i = 0; i < n; ++i) Serial.printf(" %u", found[i]);
  Serial.println();
}

void cmd_set_id(char* a, char* b) {
  if (medula_busy()) return;
  long from, to;
  if (!number(a, 0, sts::MAX_ID, &from) || !number(b, 0, sts::MAX_ID, &to)) {
    Serial.println("uso: id <atual> <novo>, IDs de 0 a 253. Ex.: id 1 4");
    return;
  }
  switch (bus.set_id(static_cast<uint8_t>(from), static_cast<uint8_t>(to))) {
    case sts::Bus::ID_OK: {
      bool listed = false;
      for (uint8_t id : board::SERVO_ID) listed |= id == to;
      Serial.printf("ok: o servo %ld agora e o %ld (gravado na EEPROM)%s\n", from, to,
                    listed ? "" : " -- atencao: esse ID nao esta no board.h");
      break;
    }
    case sts::Bus::ID_NO_SERVO:
      Serial.printf("nenhum servo com ID %ld respondeu ('busca' mostra os que existem)\n", from);
      break;
    case sts::Bus::ID_TAKEN:
      Serial.printf("o ID %ld ja responde no barramento: deixe so um servo ligado\n", to);
      break;
    case sts::Bus::ID_UNLOCK_FAILED:
      Serial.printf("o servo %ld nao aceitou destravar a EEPROM; nada foi mudado\n", from);
      break;
    case sts::Bus::ID_NOT_VERIFIED:
      Serial.printf("escrito, mas a conferencia falhou: rode 'busca' (o servo pode ter ficado com %ld ou %ld)\n", from,
                    to);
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
  const uint8_t on = 1;
  if (!bus.write(static_cast<uint8_t>(id), sts::TORQUE_ENABLE, &on, 1)) {
    Serial.printf("o servo %ld nao respondeu\n", id);
    return;
  }
  if (bus.goal(static_cast<uint8_t>(id), static_cast<int16_t>(pos), static_cast<uint16_t>(vel), 50))
    Serial.printf("servo %ld -> %ld (vel %ld), torque ligado\n", id, pos, vel);
  else Serial.printf("o servo %ld nao confirmou o alvo\n", id);
}

void cmd_read(char* a) {
  long id;
  if (!number(a, 0, sts::MAX_ID, &id)) {
    Serial.println("uso: le <id>. Ex.: le 4");
    return;
  }
  uint8_t r[8], tq = 0, err = 0;   // 56..63: position, speed, load, voltage, temperature
  if (!bus.read(static_cast<uint8_t>(id), sts::PRESENT_POSITION, r, 8, &err)) {
    Serial.printf("o servo %ld nao respondeu\n", id);
    return;
  }
  bus.read(static_cast<uint8_t>(id), sts::TORQUE_ENABLE, &tq, 1);
  const int pos = sts::from_sm(static_cast<uint16_t>(r[0] | r[1] << 8));
  const int vel = sts::from_sm(static_cast<uint16_t>(r[2] | r[3] << 8));
  const int raw_load = r[4] | r[5] << 8;          // bit 10 is the direction, 0..1000 = 0..100 %
  const float load = (raw_load & 0x3FF) * ((raw_load & 0x400) ? -0.1f : 0.1f);
  Serial.printf("servo %ld: pos %d, vel %d passos/s, carga %.1f %%, %.1f V, %u C, torque %s, erro 0x%02X\n", id, pos,
                vel, load, r[6] * 0.1f, r[7], tq ? "ligado" : "desligado", err);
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
  if (all) {
    bus.torque(board::SERVO_ID, cogu::NU, on);
    Serial.printf("torque %s nos 10 (%d respondem)\n", on ? "ligado" : "desligado", count_present());
  } else if (bus.write(static_cast<uint8_t>(id), sts::TORQUE_ENABLE, &v, 1)) {
    Serial.printf("servo %ld: torque %s\n", id, on ? "ligado" : "desligado");
  } else {
    Serial.printf("o servo %ld nao respondeu\n", id);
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
    return;
  }
  float g[3], a[3];
  if (!imu.read(g, a)) {
    Serial.printf("%s em 0x%02X parou de responder\n", imu.name(), imu.addr());
    return;
  }
  Serial.printf("%s 0x%02X | acel %+6.2f %+6.2f %+6.2f m/s2 (|a| %.2f) | giro %+6.3f %+6.3f %+6.3f rad/s\n",
                imu.name(), imu.addr(), a[0], a[1], a[2], sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), g[0], g[1],
                g[2]);
}

void cmd_feet() {
  Serial.printf("pe esquerdo (GPIO%d): %s | pe direito (GPIO%d): %s\n", board::FOOT_L,
                foot[0] ? "apertado" : "solto", board::FOOT_R, foot[1] ? "apertado" : "solto");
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
  else if (strcmp(cmd, "ajuda") == 0 || strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) help();
  else Serial.printf("comando desconhecido: '%s' ('ajuda' lista os comandos)\n", cmd);
}

// collects a line (echoing it, with backspace) and runs it at CR or LF
void console(const Sensors& s) {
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
      return;                                     // one command per step
    }
    if ((ch == '\b' || ch == 0x7F) && n > 0) {
      --n;
      Serial.print("\b \b");
    } else if (ch >= ' ' && n < static_cast<int>(sizeof(line)) - 1) {
      line[n++] = ch;
      Serial.write(ch);
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(board::FOOT_L, INPUT_PULLUP);
  pinMode(board::FOOT_R, INPUT_PULLUP);
  bus.begin(Serial1, board::SERVO_BAUD, board::SERVO_RX, board::SERVO_TX);
  Wire.begin(board::I2C_SDA, board::I2C_SCL, 400000);
  Wire.setTimeOut(10);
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
  console(s);
  t_sense = t1 - t0;
  t_act = t3 - t2;
  t_write = t4 - t3;
  const uint32_t took = micros() - t0;
  if (took > t_max) t_max = took;
  ++loops;
  ++tick;
  next += PERIOD_US;
  const int32_t wait = static_cast<int32_t>(next - micros());
  if (wait > 0) delayMicroseconds(wait);
  else {
    ++overruns;
    next = micros();
  }
}
