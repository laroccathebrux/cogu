// Every OLED screen (esp32/src/screen.cpp) rendered on the computer as text, two pixel rows per character, to check
// a layout without the board:   make -C firmware/medula screens
// The notes are examples of what the console commands write (main.cpp builds the real ones).
#include <stdio.h>
#include <string.h>

#include "protocol.h"
#include "screen.h"

namespace {

void show(const char* name, const screen::Screen& sc) {
  static const char* const block[4] = {" ", "▀", "▄", "█"};   // top, bottom, both
  printf("%s\n+", name);
  for (int x = 0; x < screen::W; ++x) printf("-");
  printf("+\n");
  char top[screen::W + 1], bottom[screen::W + 1];
  for (int y = 0; y < screen::H; y += 2) {
    sc.ascii_row(y, top);
    sc.ascii_row(y + 1, bottom);
    printf("|");
    for (int x = 0; x < screen::W; ++x) printf("%s", block[(top[x] == '#') | (bottom[x] == '#') << 1]);
    printf("|\n");
  }
  printf("+");
  for (int x = 0; x < screen::W; ++x) printf("-");
  printf("+\n\n");
}

screen::Status bench() {          // the board on the bench: everything there, the medula off
  screen::Status s;
  s.ms = 10000;
  s.volts = 7.9f;
  s.present = 0x3FF;
  s.imu_ok = true;
  return s;
}

}  // namespace

int main() {
  screen::Screen sc;
  sc.begin();
  sc.splash();
  show("splash (1.5 s ao ligar)", sc);

  screen::Status s;               // only the USB: no battery, no servos, no IMU
  s.ms = 10000;
  sc.draw(s);
  show("status: so o USB (sem bateria, sem servos, sem IMU)", sc);

  s = bench();
  s.ble_connected = true;
  sc.draw(s);
  show("status: na bancada, tudo ligado, medula parada, celular conectado", sc);

  s = bench();
  s.running = true;
  s.state = cogu::proto::WALKING;
  s.moving = true;
  s.ble_connected = true;
  s.present = 0x3FF & ~(1u << 1) & ~(1u << 7);
  s.servo_error = 1u << 3;
  s.volts = 6.9f;
  s.low_battery = true;
  s.foot[0] = true;
  sc.draw(s);
  show("status: andando, servos 2 e 13 faltando, 4 com erro, bateria baixa, pe esquerdo no chao (fase acesa)", sc);
  s.ms += 500;
  sc.draw(s);
  show("... a mesma, meio segundo depois (fase apagada do pisca)", sc);

  s = bench();
  s.running = true;
  s.state = cogu::proto::STANDING_UP;
  s.ble_connected = true;
  sc.draw(s);
  show("status: o nome mais longo (LEVANTANDO)", sc);

  s = bench();
  s.running = true;
  s.cutoff = true;
  s.volts = 6.7f;
  s.ms = 20000;
  sc.draw(s);
  show("alerta: corte da bateria (3 s alerta, 2 s status, enquanto durar)", sc);

  s = bench();
  s.running = true;
  s.servo_fault = true;
  s.present = 0x3FF & ~(1u << 1) & ~(1u << 7);
  snprintf(s.fault, sizeof(s.fault), "faltam: 2 13");
  s.ms = 30000;
  sc.draw(s);
  show("alerta: falha de servo", sc);

  s = bench();
  s.running = true;
  s.watchdog = true;
  s.ms = 40000;
  sc.draw(s);
  show("alerta: watchdog (o celular parou de mandar comandos)", sc);

  s = bench();
  s.ms = 50000;
  sc.note(s.ms, "BUSCA: 3", "IDs 1 4 11", "procurou de 0 a 253");
  sc.draw(s);
  show("console: busca", sc);
  sc.note(s.ms, "SERVO 4", "pos 2048  7.9V  28C", "carga -12.5% torque on");
  sc.draw(s);
  show("console: le 4", sc);
  sc.note(s.ms, "ID 1 -> 4", "ok, gravado", "na EEPROM do servo");
  sc.draw(s);
  show("console: id 1 4", sc);
  sc.note(s.ms, "MOVE 4", "-> 2048, vel 600", "torque ligado");
  sc.draw(s);
  show("console: move 4 2048", sc);
  sc.note(s.ms, "NAO LIGA", "servos 8/10, IMU --", "precisa dos 10 e da IMU");
  sc.draw(s);
  show("console: t (sem o corpo inteiro)", sc);
  sc.note(s.ms, "IMU BMI270", "|a| 9.81 m/s2", "giro 0.00 0.01 -0.00");
  sc.draw(s);
  show("console: imu", sc);
  return 0;
}
