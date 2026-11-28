// The Feetech STS servo bus protocol (STS3215): ping, read registers, and one SYNC WRITE for all the goals; for the
// bench, the bus scan and the ID change (EEPROM).
// Packet: FF FF id len instr params... checksum, checksum = ~(id + len + instr + params) & 0xFF.
#pragma once

#include <Arduino.h>

namespace sts {

// STS3215 registers (Feetech's SMS_STS memory table): EEPROM below 40 (written only with LOCK at 0), RAM from 40
constexpr uint8_t ID = 5, LOCK = 55, TORQUE_ENABLE = 40, ACC = 41, GOAL_POSITION = 42, PRESENT_POSITION = 56,
                  PRESENT_SPEED = 58, PRESENT_LOAD = 60, PRESENT_VOLTAGE = 62, PRESENT_TEMPERATURE = 63, MOVING = 66;
constexpr uint8_t MAX_ID = 253;   // 254 (0xFE) is the broadcast
constexpr uint8_t PING = 0x01, READ = 0x02, WRITE = 0x03, SYNC_WRITE = 0x83;

class Bus {
 public:
  void begin(HardwareSerial& port, uint32_t baud, int rx, int tx);
  bool ping(uint8_t id);
  // reads `n` bytes from `addr`; false on timeout or a bad checksum. `error` gets the servo's status byte.
  bool read(uint8_t id, uint8_t addr, uint8_t* out, uint8_t n, uint8_t* error = nullptr);
  bool write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t n);
  // position (0..4095) and max speed / acceleration for each id at once (no reply)
  void sync_goal(const uint8_t* ids, const int16_t* pos, int count, uint16_t speed = 0, uint8_t acc = 0);
  void torque(const uint8_t* ids, int count, bool on);
  // one goal with its speed (steps/s, 0 = the fastest) and acceleration, waiting for the servo's reply
  bool goal(uint8_t id, int16_t pos, uint16_t speed, uint8_t acc);
  // every ID from 0 to `last` that answers a ping, into `found`; how many
  int scan(uint8_t* found, int max_found, uint8_t last = MAX_ID);

  enum IdResult { ID_OK, ID_NO_SERVO, ID_TAKEN, ID_UNLOCK_FAILED, ID_NOT_VERIFIED };
  // the servo `from` becomes `to`, saved in its EEPROM: unlock, write the ID, lock again at the new ID, and check
  // that `to` answers and `from` does not. One servo on the bus at a time (they all leave the factory as ID 1).
  IdResult set_id(uint8_t from, uint8_t to);

 private:
  void send(uint8_t id, uint8_t instr, const uint8_t* params, uint8_t n);
  bool reply(uint8_t id, uint8_t* params, uint8_t n, uint8_t* error);
  HardwareSerial* port_ = nullptr;
};

// the STS sign convention: bit 15 is the sign
inline int16_t from_sm(uint16_t v) { return (v & 0x8000) ? -static_cast<int16_t>(v & 0x7FFF) : static_cast<int16_t>(v); }
inline uint16_t to_sm(int16_t v) { return v < 0 ? static_cast<uint16_t>(0x8000 | (-v & 0x7FFF)) : static_cast<uint16_t>(v); }

}  // namespace sts
