// SAAB standalone frames: 9-3 XWD (44)
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// ---- SAAB 9-3 XWD ----
// Static frames: starting values, byte meanings not known yet
static const uint8_t SAAB_93_180_DATA[8] = {0x20, 0x0F, 0xFF, 0x68, 0x98, 0x00, 0x00, 0x00}; // 0x180
static const uint8_t SAAB_93_288_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x288
static const uint8_t SAAB_93_280_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x280
static const uint8_t SAAB_93_300_DATA[8] = {0x10, 0x08, 0x00, 0x00, 0x7D, 0xFD, 0x00, 0x20}; // 0x300
static const uint8_t SAAB_93_301_DATA[8] = {0x00, 0x2E, 0xFF, 0x00, 0x00, 0x00, 0x62, 0xC2}; // 0x301
static const uint8_t SAAB_93_410_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x410
static const uint8_t SAAB_93_3ED_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00}; // 0x3ED
static const uint8_t SAAB_93_320_DATA[8] = {0x00, 0x0A, 0x0A, 0x04, 0x31, 0x28, 0x00, 0x00}; // 0x320
static const uint8_t SAAB_93_510_DATA[8] = {0x00, 0x86, 0x6A, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x510
static const uint8_t SAAB_93_398_DATA[8] = {0x80, 0x00, 0x50, 0xC3, 0x48, 0x02, 0x00, 0x00}; // 0x398

// 0x160 bytes 2/3 step through these four pairs, one per send
static const uint8_t SAAB_93_160_BYTE2[4] = {0x00, 0x5F, 0x9F, 0xDF}; // counter in bits 6-7 (step 0 sends 00)
static const uint8_t SAAB_93_160_BYTE3[4] = {0x00, 0xFF, 0xFE, 0xFD}; // protection: 0 minus the counter

// --- SAAB 9-3 XWD (GM family, 500 kbit/s, 11-bit IDs) ------------------------
// Haldex replies on SAAB_93_HALDEX_ID (0x210), decoded in parseCANHdx.
// Uses the GM "alive rolling count" idea, like our Gen41: a 2-bit counter, and
// on 0x160 a protection byte that is 0 minus the counter.

// Static frame data and the 0x160 counter / protection tables: top of this file.

void Saab93_frames10()
{
  uint8_t data[8];

  // lock request: 0 = no lock, 0x89 = the strongest value seen (100 %)
  const uint8_t lockByte = getLockTargetAdjustedValue(0x89, false);
  const bool isLockActive = (lockByte > 0);

  // 0x140 - 2-bit rolling counter in byte 0 bits 0-1
  saab140Counter = (saab140Counter + 1) & 0x03; // count 0-3, moved on before sending
  data[0] = 0xC0 | saab140Counter;               // 0xC0 + counter
  data[1] = 0x03; // static
  data[2] = 0x20; // static
  data[3] = 0xFC; // static
  data[4] = 0xDD; // static
  data[5] = 0x00; // static
  data[6] = 0x00; // static
  data[7] = 0x00; // static
  sendVolvoSaabFrame(SAAB_93_140_ID, false, data);

  // 0x110 - bytes 1-2 are engine RPM x 4 on the 9-3 P-bus, so "lock active"
  // here is really 0 rpm / 0x1F40 = 2000 rpm. Behaviour unchanged for now.
  data[0] = 0x00; // static
  data[1] = 0x00; // 00 00 = 0 rpm (off), 1F 40 = 2000 rpm (lock active)
  data[2] = 0x00;
  data[3] = 0x00; // static
  data[4] = 0x00; // static
  data[5] = 0x08; // static
  data[6] = 0x00; // static
  data[7] = 0x00; // static
  if (isLockActive)
  {
    data[1] = 0x1F;
    data[2] = 0x40;
  }
  sendVolvoSaabFrame(SAAB_93_110_ID, false, data);

  // 0x120 - carries the lock request
  data[0] = 0x00;     // static
  data[1] = lockByte; // lock request
  data[2] = 0x00;     // 0x00 off, 0x83 lock active
  data[3] = 0x2D;     // static
  data[4] = 0x00;     // static
  data[5] = 0x5B;     // static
  data[6] = 0xC0;     // static
  data[7] = 0x00;     // static
  if (isLockActive)
  {
    data[2] = 0x83;
  }
  sendVolvoSaabFrame(SAAB_93_120_ID, false, data);

  // 0x160 - counter / protection pair in bytes 2-3
  data[0] = 0x00;                           // static
  data[1] = 0x00;                           // static
  data[2] = SAAB_93_160_BYTE2[saab160Step]; // counter
  data[3] = SAAB_93_160_BYTE3[saab160Step]; // protection value
  data[4] = 0x00;                           // static
  data[5] = 0x00;                           // static
  data[6] = 0x00;                           // static
  data[7] = 0x00;                           // static
  sendVolvoSaabFrame(SAAB_93_160_ID, false, data);
  saab160Step = (saab160Step + 1) & 0x03; // next pair, 0-3

  sendVolvoSaabFrame(SAAB_93_288_ID, false, SAAB_93_288_DATA);
  sendVolvoSaabFrame(SAAB_93_180_ID, false, SAAB_93_180_DATA);
}

void Saab93_frames20()
{
  sendVolvoSaabFrame(SAAB_93_280_ID, false, SAAB_93_280_DATA);
  sendVolvoSaabFrame(SAAB_93_300_ID, false, SAAB_93_300_DATA);
}

void Saab93_frames100()
{
  sendVolvoSaabFrame(SAAB_93_301_ID, false, SAAB_93_301_DATA);
  sendVolvoSaabFrame(SAAB_93_410_ID, false, SAAB_93_410_DATA);
  sendVolvoSaabFrame(SAAB_93_3ED_ID, false, SAAB_93_3ED_DATA);
  sendVolvoSaabFrame(SAAB_93_320_ID, false, SAAB_93_320_DATA);
}

void Saab93_frames1000()
{
  sendVolvoSaabFrame(SAAB_93_510_ID, false, SAAB_93_510_DATA);
  sendVolvoSaabFrame(SAAB_93_398_ID, false, SAAB_93_398_DATA);
}
