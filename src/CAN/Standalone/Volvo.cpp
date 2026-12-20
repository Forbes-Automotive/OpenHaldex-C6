// Volvo standalone frames: P2 pre-facelift (21), P2 facelift (3), P1 (31), P3 Gen4 (43), SPC Gen5 (53)
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// ---- Volvo P2 Gen2 ----
// Static frames: starting values, byte meanings not known yet
// V11.00.13 per-byte tags: NO binary backing and no KMatrix for any gen-21 byte - every byte of every
// table below is [KM -][REA none] (no gen-21 ID in any dump, audit_volvo_c166 #86). [LOG] =
// documents/VOLVO_GEN2_VS_GEN4_LOGS_2026-11-11.md:
//   0x00224024  b0-b7  capture replay, meaning unknown
//   0x00C24000  b0[7:6] = 1, b0[5:0]:b1 = 0  | b2[7:6] = 0, b2[5:0]:b3 = 0     [LOG: 14-bit wheel speeds +
//               b4[7:6] = 3, b4[5:0]:b5 = 322 | b6[7:6] = 3, b6[5:0]:b7 = 322   2-bit qualifiers, as 0x10004002]
//               -> a FIXED front-faster slip (~5 km/h at 1/64), sent whatever the lock %
//   0x01E2402C  b0-b7  immobiliser response CEM -> ECM [LOG], not for the Haldex
//   0x03200002 / 0x03400002  b0-b7  capture replays, meaning unknown
static const uint8_t VOLVO_P2G2_224024_DATA[8] = {0xE9, 0xC9, 0x00, 0x1F, 0x01, 0xFF, 0x08, 0x00};  // 0x00224024
// V12.00.4: all four wheel words equal (0x0100) with qualifiers 3 [REA unit 5 s24/s25/s28/s29, s26/s27]. The old
// front-0 / rear-0x142 pattern froze the unit's reference at 348 whatever the torque field (RE ch21 lever sweep).
static const uint8_t VOLVO_P2G2_C24000_DATA[8] = {0xC1, 0x00, 0xC1, 0x00, 0xC1, 0x00, 0xC1, 0x00};  // 0x00C24000
static const uint8_t VOLVO_P2G2_1E2402C_DATA[8] = {0xC4, 0xF9, 0x20, 0xC6, 0x44, 0xF6, 0xAE, 0x4D}; // 0x01E2402C
static const uint8_t VOLVO_P2G2_3200002_DATA[8] = {0x04, 0xC3, 0x62, 0xAE, 0x01, 0xF4, 0x01, 0xF4}; // 0x03200002
static const uint8_t VOLVO_P2G2_3400002_DATA[8] = {0x01, 0x00, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00}; // 0x03400002

// --- Volvo P2 Gen2 (pre-facelift, 250 kbit/s, 29-bit IDs) -------------------
// Haldex replies on VOLVO_P2G2_HALDEX_ID (0x0120000A), decoded in parseCANHdx.

// Static frame data: top of this file.

void VolvoP2Gen2_frames10()
{
  uint8_t data[8];

  // V12.00.4 lever (RE ch21, unit-5 DEM 30783131 run in an emulator with its own config + EEPROM):
  //   engine speed 0x0062401E b6[4:0]:b7 is the ready gate (authority ramps up above ~401 rpm, down below ~200);
  //   engine torque 0x0042401E b2[1:0]:b3 = a SIGNED 10-bit field in the unit's program (signal type C9): raw
  //   0..511 = positive, 512..1023 = negative (raw - 1024). It sets the unit's reference with the wheels equal:
  //   raw 1020 -> valve 750 mA ... raw 540 -> 1222 mA, any raw below 512 -> 1442 mA (its ceiling).
  //   Default lever (as emulated): 0 % = 0 rpm (no authority, valve 0); 1-99 % = 2000 rpm and raw 1020 -> 540
  //   (= small -> large NEGATIVE torque); 100 % = raw 480 (positive). Valve current rises monotonically with the
  //   target (emulated: 750, 937, 1068, 1164, 1196, 1212, 1221, 1442 mA at 1/10/25/50/75/90/99/100 %).
  //   V12.00.5 setting "Positive torque lever" (volvoP2G2PositiveTorque): 1-100 % = raw 5 -> 480 (positive torque
  //   rising with the lock, the reading of the older ch12 standstill lever that was never re-run), 0 % = raw 0.
  //   Which one the real unit follows is not proven - a car test decides. The lock follows the hydraulics (learn).
  const uint8_t lockPercent = getLockTargetAdjustedValue(100, false); // 0..100
  const bool isLockActive = (lockPercent > 0);
  uint16_t torqueRaw;
  if (volvoP2G2PositiveTorque)
  {
    torqueRaw = !isLockActive ? 0 : (uint16_t)((480U * (lockPercent > 100 ? 100 : lockPercent) + 50U) / 100U);
    if (isLockActive && torqueRaw < 5)
    {
      torqueRaw = 5; // 1 % still asks for a little positive torque
    }
  }
  else
  {
    torqueRaw = !isLockActive ? 512 : (lockPercent >= 100 ? 480 : (uint16_t)(1020 - (480U * lockPercent) / 100U));
  }
  const uint16_t engineRpm = isLockActive ? 2000 : 0;

  sendVolvoSaabFrame(VOLVO_P2G2_224024_ID, true, VOLVO_P2G2_224024_DATA);

  // 0x0042401E [REA unit 5]: b0[7:6] 2-bit rolling counter (as the car), b2[1:0]:b3 = engine torque (s09),
  // b4[1:0]:b5 = pedal (s01, not on the lock path), b6 bit 6 = brake switch (s03) = 0
  static uint8_t volvoP2G2Counter = 0;
  data[0] = (uint8_t)((0xC4 & 0x3F) | (volvoP2G2Counter << 6));
  volvoP2G2Counter = (volvoP2G2Counter + 1) & 0x03;
  data[1] = 0x00;
  data[2] = (uint8_t)(0x20 | ((torqueRaw >> 8) & 0x03)); // b2[1:0] = torque bits 9-8 (bit 5 kept as the log's 0x20)
  data[3] = (uint8_t)(torqueRaw & 0xFF);                // torque bits 7-0
  data[4] = 0x45;     // static (pedal bits 9-8 = 1, b4 bits 2-5 = s10)
  data[5] = 0xF4;     // static (pedal bits 7-0)
  data[6] = 0xAE;     // static (bit 6 = brake switch: 0)
  data[7] = 0x4C;     // static
  sendVolvoSaabFrame(VOLVO_P2G2_LOCK_ID, true, data);

  // 0x0062401E [REA unit 5 s07]: b6[4:0]:b7 = engine speed, 13-bit, 1 rpm - the ready gate
  data[0] = 0xC0; // static
  data[1] = 0x00; // static
  data[2] = 0xD8; // static (b2 bits 3-4 = s08)
  data[3] = 0x00; // static
  data[4] = 0x68; // static (b4 bits 3-4 = s04)
  data[5] = 0x11; // static
  data[6] = (uint8_t)(0x60 | ((engineRpm >> 8) & 0x1F)); // 60 00 = 0 rpm, 67 D0 = 2000 rpm
  data[7] = (uint8_t)(engineRpm & 0xFF);
  sendVolvoSaabFrame(VOLVO_P2G2_ACTIVE_ID, true, data);

  sendVolvoSaabFrame(VOLVO_P2G2_C24000_ID, true, VOLVO_P2G2_C24000_DATA);
}

void VolvoP2Gen2_frames20()
{
  sendVolvoSaabFrame(VOLVO_P2G2_1E2402C_ID, true, VOLVO_P2G2_1E2402C_DATA);
}

void VolvoP2Gen2_frames100()
{
  uint8_t data[8];

  // 0x0242C07C - network heartbeat: bytes 6-7 swap to their exact opposite on each send
  // Every byte [KM -][REA none]; [LOG] same pages as gen 3's 0x10A2407C (01, 02, 05, 0x10-0x23) - only page 1 is sent
  data[0] = 0x01; // page 1 (the real car multiplexes this frame by byte 0)
  data[1] = 0x1F; // static [unknown]
  data[2] = 0x49; // static [unknown]
  data[3] = 0xDE; // static [LOG: b3-5 = a running clock on the car - frozen here]
  data[4] = 0x38; // static [clock]
  data[5] = 0x08; // static [clock]
  data[6] = 0xFE; // FE F8, then 01 07 on the next send [LOG heartbeat]
  data[7] = 0xF8;
  if (volvoHeartbeatFlip)
  {
    data[6] = 0x01;
    data[7] = 0x07;
  }
  volvoHeartbeatFlip = !volvoHeartbeatFlip;
  sendVolvoSaabFrame(VOLVO_P2G2_NETWORK_ID, true, data);

  sendVolvoSaabFrame(VOLVO_P2G2_3200002_ID, true, VOLVO_P2G2_3200002_DATA);
  sendVolvoSaabFrame(VOLVO_P2G2_3400002_ID, true, VOLVO_P2G2_3400002_DATA);
}

// ---- Volvo P2 Gen3 (the counters / toggle are shared with Volvo Gen4) ----
// Static frames: starting values, byte meanings not known yet
// V11.00.13 per-byte tags. [KM -] for every byte (no KMatrix for this 29-bit set). [REA sNN] = S60R DEM
// signal-table entry (audit_volvo_c166 a03_lanes): ctl = used for control, mon = signal-error table only,
// nr = defined, referenced nowhere; "-" = no signal on that byte. For gen 43 the same tables are sent, but
// the S60R is a different unit: there these tags are LAYOUT only [no OEM code for the P3].
//   0x0042406C  b0 counter bits 6-7 [REA #47: RX drops a frame whose byte 0 repeats - required] | b1 0x88 [-]
//               b2 0x00 [s1B ctl, bit 2 -> C018 latch; 0 sent] | b3 0x71 [s14 mon, bit 7; 0 sent]
//               b4 0x60 [s13 ctl bit 7 -> C00C (0 sent); s0E mon bits 5-6] | b5 [-] | b6 0xC1 [s0D mon bits 5-7] | b7 [-]
//   0x00224024  b0 bit 2 toggle [-: alive toggle, not read] | b1-b5 [-] | b6 0xC0 [s00 ctl bit 2 -> C027 mode logic; 0 sent] | b7 [-]
//   0x00E24026  b0-b3 [-] | b4 0x9F [s02 ctl bit 5: set = no brake vote C02A; 0 sent] | b5-b7 [-]
//   0x00C0402A  b0 0x1E [s1A nr bits 5-6] | b1, b2 [-] | b3 0x00 [s19 mon, 8-bit] | b4-b7 [-] (b4/b6 = gear lever [LOG])
//   0x10E24000  b0, b1 [-] | b2[3:0]:b3 [s24 mon 12-bit] | b4[3:0]:b5 [s22 mon 12-bit] | b6 bits 4-5 [s23 mon],
//               bits 2-3 [s10 mon], b6[1:0]:b7 [s0F mon 10-bit] - all 0 sent
//   0x11220028  b0-b2 [-] | b3[1:0]:b4 [s0B nr 10-bit, = 1] | b5-b7 [-]
//   0x11420006  b0-b5 [-] | b6 bits 2-3 [s12 nr], b6[1:0]:b7 [s11 nr 10-bit]
static const uint8_t VOLVO_P2G3_42406C_DATA[8] = {0x80, 0x88, 0x00, 0x71, 0x60, 0x00, 0xC1, 0xF3}; // 0x0042406C (byte 0 is replaced by the counter)
static const uint8_t VOLVO_P2G3_224024_DATA[8] = {0x3F, 0xF8, 0x00, 0x00, 0x13, 0xFF, 0xC0, 0x00}; // 0x00224024 (byte 0 bit 2 is toggled)
static const uint8_t VOLVO_P2G3_E24026_DATA[8] = {0x00, 0x01, 0xE0, 0xE4, 0x9F, 0x08, 0x00, 0x00}; // 0x00E24026

// V11.00.0: frames the DEM subscribes to (OEM code: MO table) that we never sent.
// Steady values from the 500k S60 log - what the bytes mean is not known.
static const uint8_t VOLVO_P2G3_C0402A_DATA[8] = {0x1E, 0xE4, 0x00, 0x00, 0x27, 0xFF, 0xD3, 0xFF};   // 0x00C0402A (bytes 4/6 move with the gear lever in the log)
static const uint8_t VOLVO_P2G3_10E24000_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 0x10E24000 (all zero for the whole log)
static const uint8_t VOLVO_P2G3_11220028_DATA[8] = {0x23, 0x60, 0x0F, 0x3C, 0x01, 0x00, 0x35, 0x2E}; // 0x11220028 (bytes 6-7 drift slowly in the log)
static const uint8_t VOLVO_P2G3_11420006_DATA[8] = {0x00, 0x00, 0x00, 0x0F, 0x00, 0x00, 0xC0, 0x00}; // 0x11420006
// V11.00.18 (2026-12-03): 0x01A2402A, the last frame in the DEM's table we never sent. Bytes from a car capture
// except b2: 0xE2 -> 0xE0 so the qualifier s17 (b2 bits 1-2) reads 0, the value the S60R monitor expects
// [REA entries 14 / 15, FUN_02f568]. b0-1, b3-5 [-: no signal]; b6 bit 7 = s16 = 1, b6[6:0]:b7 = s15 = 0 [capture].
// Monitor only - no lock reaction (lockfix_volvo_p2_lever §5).
static const uint8_t VOLVO_P2G3_1A2402A_DATA[8] = {0x00, 0x1D, 0xE0, 0x07, 0x80, 0x00, 0x80, 0x00}; // 0x01A2402A

static uint8_t volvoP2G3Counter42406C = 0; // 0x0042406C byte 0 bits 6-7: counts 0-3, one step per send (500k S60 log: 00 40 80 C0)
static bool volvoP2G3Toggle = false;       // flips every 10 ms: 0x00224024 byte 0 bit 2 and 0x0080401E byte 0 (1E <-> 06)
static uint8_t volvoP2G3Slow = 0;          // counts 10 ms sends, 0-4, so the 56/60 ms frames go out every 50 ms

// --- Volvo P2 Gen3 (facelift, 500 kbit/s, 29-bit IDs) ------------------------
// Haldex replies on VOLVO_P2G3_HALDEX_ID (0x1020000A), decoded in parseCANHdx.

// V11.00.0 (OEM code: spec_volvo_p2_s60r.md): the S60R DEM's own message table
// confirms every ID here (29-bit, all DLC 8). It runs a closed-loop slip +
// engine-torque strategy (same family as the VAG Gen2 unit), so there is no
// single "ceiling" byte: our lock request is LOCK 0x0062401E byte 1 plus the
// ACTIVE / MODE / LOCK "active" bytes, all switched together (bench-proven).
// V11.00.13 (audit_volvo_c166 #30/#31/F3): byte 1 is NOT a lock request - it is the low byte of the
// 10-bit engine torque. At any lock > 0 the bundle switches rpm 0 -> 2000, pedal 0 -> 100 %, slip 0 -> 322
// on the b4-7 wheel pair and torque-2 -2048 -> -48 at once (all normal-path OEM inputs, no EOL hack);
// only engine torque C030 = 4 x byte 1 (0..752) scales with the %. So > 0 % is a STEP and the straight
// line 0..0xBC is not backed by the code [REA]. Per-byte tags: see the table notes at the top of the file.
// "500k S60 log" = the public log volvo-CAN-exploration/0000286.TXT (500 kbit/s,
// model year not stated, carries these facelift IDs). It gave us the counters
// below and the content of four frames the DEM listens for that we never sent.
// The 2002/2003 P2 logs are pre-facelift (250 kbit/s, other IDs), not used here.

// Static frame data and counters: top of this file.
// 0x01A2402A is also in the DEM's table but never appears in the log. V11.00.18: sent every 100 ms with captured
// bytes (see VOLVO_P2G3_1A2402A_DATA). Bench A/B: TXMUTE 0x01A2402A, then read faults.

// Gen 3 lock % -> 10-bit engine torque field of 0x0062401E (b0[1:0]:b1), 2026-11-27 (lockfix_volvo_p2_lever.md §3d,
// MODELLED from the S60R DEM, table scripts/lockfix_volvo_p2/p03_table.json). In standalone the DEM sits in mode 0
// (pull-away): its pressure reference D45E = engine torque x the (clamped) max ratio, the only lever our frames have.
// raw(p) = smallest raw with D45E >= 8643 x p / 100 (the pressure sensor's full scale) - linear within +0.7 % for 1-99 %;
// 100 % = raw 1023 (D45E 8811); 0 % = raw 512 = 0 Nm. The old 0xBC scale (raw 512 + 0..0xBC) was concave and topped at
// D45E 5941 = 69 % (read-back ~68 %). Raw 803..914 is a dip in D45E (table T1), so 80 -> 81 % jumps 802 -> 918 on purpose -
// never interpolate between entries. Bench step 3 of §10 (raw sweep 512 -> 1023) overrules this model.
static const uint16_t VOLVO_P2G3_TORQUE_RAW[101] = {
    512, 515, 520, 522, 525, 528, 530, 532, 534, 536,
    539, 541, 542, 544, 546, 548, 549, 550, 553, 555,
    557, 559, 562, 564, 566, 568, 571, 573, 575, 577,
    579, 582, 584, 586, 588, 591, 593, 595, 597, 599,
    602, 604, 606, 608, 611, 614, 617, 620, 623, 626,
    629, 632, 635, 638, 642, 645, 649, 652, 656, 659,
    663, 666, 670, 675, 678, 683, 687, 692, 696, 701,
    706, 712, 719, 724, 731, 738, 745, 755, 764, 778,
    802, 918, 923, 929, 934, 939, 944, 949, 954, 959,
    964, 969, 974, 979, 984, 989, 994, 999, 1004, 1009,
    1023};

void VolvoP2Gen3_frames10()
{
  uint8_t data[8];

  // lockRequestPercent() already gives 0 while a lock gate holds lock off, and the learn sweep position while Learn runs.
  const uint8_t lockPercent = lockRequestPercent();
  const uint16_t torqueRaw = VOLVO_P2G3_TORQUE_RAW[lockPercent > 100 ? 100 : lockPercent];
  // 2026-11-27 (lockfix_volvo_p2_lever §4, option A): the "active" bundle (rpm 2000, 2nd torque 500, pedal 500, wheels
  // 322) goes out at EVERY %, 0 % included - 0 % = torque raw 512 (0 Nm): D45E 63 (= a real car at idle), read-back 0,
  // the unit stays ready and its pump on, so a 0 -> lock step engages at once. Before, 0 % sent rpm 0: the ready ramp
  // fell to 0 in 3.1 s, the pump stopped and every re-engage waited for pump prime + 0.66 s of ramp. The 2nd torque
  // (500) must never exceed the main torque (>= 512 here) or table T2 boosts the target (§3e).
  const bool isLockActive = true;

  // the toggle bit flips once per 10 ms send, like the real car
  volvoP2G3Toggle = !volvoP2G3Toggle;

  // 0x10004002 - "lock active" flags in bytes 4-7. The 500k S60 log shows this
  // frame is most likely four 10-bit wheel speeds (2 bits in bytes 0/2/4/6 +
  // bytes 1/3/5/7, all near-equal when driving), so "lock active" = 0x142 on
  // the last two wheels with the first two at 0. REA (lockpath_volvo_c166 F6): with the b0-3 pair at 0 the DEM is in
  // mode 0 (standstill / pull-away) where lock = engine torque x max ratio - this "slip" only sits in the D3B6 clamp
  // and does not make lock. Kept as bench-proven.
  // V11 TODO (bench): the log has byte 0 = 0x80, we send 0xC0 (bench capture).
  // [REA #36/#77: four 14-bit wheel speeds, not 10-bit; b0[7:6] carries no signal, so 0xC0 vs 0x80 is harmless]
  data[0] = 0xC0; // static [KM -][REA: b0[7:6] no signal; b0[5:0] = s21 wheel speed bits 13-8 (-> C034, b0-3 pair)]
  data[1] = 0x00; // static [KM -][REA s21 ctl bits 7-0: 0]
  data[2] = 0x00; // static [KM -][REA s05 ctl b2[7:6] mode selector: 0 = normal (1/2 -> C026 mode 4); b2[5:0] = s20 speed (-> C032)]
  data[3] = 0x00; // static [KM -][REA s20 ctl: 0]
  data[4] = 0xC0; // C0 00 C0 00 idle, C1 42 C1 42 lock active [KM -][REA s1F mon b4[7:6] = 3; s1D ctl b4[5:0]:b5 (-> C012, b4-7 pair)]
  data[5] = 0x00; // [KM -][REA s1D ctl: 0 idle, 0x142 = 322 active (~5 km/h at 1/64, [LOG][BENCH] scale)]
  data[6] = 0xC0; // [KM -][REA s1E mon b6[7:6] = 3; s1C ctl b6[5:0]:b7 (-> C010)]
  data[7] = 0x00; // [KM -][REA s1C ctl: 0 idle, 322 active - b4-7 faster than b0-3 = slip]
  if (isLockActive)
  {
    data[4] = 0xC1;
    data[5] = 0x42;
    data[6] = 0xC1;
    data[7] = 0x42;
  }
  sendVolvoSaabFrame(VOLVO_P2G3_ACTIVE_ID, true, data);

  // 0x0042406C - bench-captured bytes, plus the 2-bit rolling counter the
  // real car has in byte 0 bits 6-7 (500k S60 log: 00 40 80 C0 00 ... every
  // 10 ms). V11.00.0: was a frozen 0x80.
  for (uint8_t i = 0; i < 8; i++)
  {
    data[i] = VOLVO_P2G3_42406C_DATA[i]; // copy the starting values
  }
  data[0] = (uint8_t)((VOLVO_P2G3_42406C_DATA[0] & 0x3F) | (volvoP2G3Counter42406C << 6)); // byte 0: counter in bits 6-7, low bits as captured [KM -][REA #47: REQUIRED - the DEM drops a frame whose byte 0 repeats]
  sendVolvoSaabFrame(VOLVO_P2G3_42406C_ID, true, data); // b1-b7: see the table note at the top of the file
  volvoP2G3Counter42406C = (volvoP2G3Counter42406C + 1) & 0x03; // next count, 0-3

  // 0x00C0402A - V11.00.0 new: the DEM listens for it (OEM code: MO table),
  // 10 ms in the 500k S60 log, sent with that log's steady bytes
  // [REA #67: only b3 (s19, monitored for errors) and b0 bits 5-6 (s1A, referenced nowhere) are defined - no control use]
  sendVolvoSaabFrame(VOLVO_P2G3_C0402A_ID, true, VOLVO_P2G3_C0402A_DATA);

  // 0x0062401E - carries the lock request.
  // V11 TODO (bench): in the 500k S60 log this frame comes from the engine side
  // (byte 0 = 0x02 most of the time, byte 1 moves a little either side of 0,
  // so byte 1 is probably an engine-torque signal the DEM feeds forward).
  // [REA #27/#30 CONFIRMED: it is - s09 10-bit engine torque b0[1:0]:b1, C030 = 4 x raw - 2048]
  data[0] = (uint8_t)((torqueRaw >> 8) & 0x03); // torque bits 9-8 (0x02 / 0x03) [KM -][REA s09 ctl: b0[1:0]; C030 = 4 x raw - 2048; b0[7:2] no signal; getter FUN_01ebd4 has no range check]
  data[1] = (uint8_t)(torqueRaw & 0xFF);         // torque bits 7-0 [KM -][REA s09 ctl - THE lever in mode 0 (lockfix_volvo_p2_lever §3)]
  data[2] = 0x42;     // static [KM -][REA: no signal]
  data[3] = 0xEE;     // static [KM -][REA: no signal]
  data[4] = 0xE8;     // E8 00 64 00 idle, E9 F4 65 F4 lock active [KM -][REA s06 ctl: b4[1:0]:b5 second torque C016 = 4 x raw - 2048; other bits no signal]
  data[5] = 0x00;     // [KM -][REA s06 ctl: idle raw 0 -> C016 -2048, active 0x1F4 = 500 -> -48]
  data[6] = 0x64;     // [KM -][REA s01 ctl: b6[1:0]:b7 pedal C038 = (2 x raw + 5) / 10; s0A mon b6 bits 2-3 (= 1)]
  data[7] = 0x00;     // [KM -][REA s01 ctl: idle 0 -> C038 0, active 0x1F4 = 500 -> C038 100]
  if (isLockActive)
  {
    data[4] = 0xE9;
    data[5] = 0xF4;
    data[6] = 0x65;
    data[7] = 0xF4;
  }
  sendVolvoSaabFrame(VOLVO_P2G3_LOCK_ID, true, data);

  // 0x0080401E - mode flags in bytes 2-3. In the 500k S60 log bytes 2-3 follow
  // the engine (0x0366 just after start, about 0x0290 at idle, rising when driving), so
  // they are most likely engine rpm with a flag in bit 7: "lock active" 87 D0 =
  // 2000 rpm, the same trick as our Volvo P3 / SAAB frames. Kept as bench-proven.
  // [REA #33/#34 CONFIRMED: s07 13-bit engine speed; the "ready" ramp needs > ~401 rpm, so idle 0 rpm =
  // feedback b7[7:6] = 2 "not ready" (#56) - normal here, not a fault]
  data[0] = 0x1E; // 1E and 06 every other send (500k S60 log). V11.00.0: was a frozen 1E [KM -][REA: no signal]
  if (volvoP2G3Toggle)
  {
    data[0] = 0x06;
  }
  data[1] = 0x03; // static [KM -][REA: no signal]
  data[2] = 0x80; // 80 00 idle, 87 D0 lock active [KM -][REA s07 ctl: b2[4:0] = rpm bits 12-8; bits 5-7 no signal]
  data[3] = 0x00; // [KM -][REA s07 ctl: rpm bits 7-0 - idle 0 rpm, active 0x07D0 = 2000 rpm]
  data[4] = 0x00; // static [KM -][REA: no signal]
  data[5] = 0x19; // static [KM -][REA: no signal]
  data[6] = 0x72; // static [KM -][REA s03 ctl bit 3 brake switch = 0 (-> C02A); s08 mon bits 4-5 = 3; s04 mon bits 6-7 = 1]
  data[7] = 0x00; // static [KM -][REA: no signal]
  if (isLockActive)
  {
    data[2] = 0x87;
    data[3] = 0xD0;
  }
  sendVolvoSaabFrame(VOLVO_P2G3_MODE_ID, true, data);

  // 0x00224024 - bench-captured bytes; byte 0 bit 2 flips every send like the
  // real car (500k S60 log: 1C 18 1C 18 ...). V11.00.0: was a frozen 0x3F.
  // [REA: only b6 bit 2 (s00 -> C027 mode logic) is read; the b0 toggle carries no signal - cosmetic]
  for (uint8_t i = 0; i < 8; i++)
  {
    data[i] = VOLVO_P2G3_224024_DATA[i]; // copy the starting values
  }
  if (volvoP2G3Toggle)
  {
    data[0] = (uint8_t)(VOLVO_P2G3_224024_DATA[0] & ~(1 << 2)); // byte 0 bit 2 = 0 this time [KM -][REA: no signal]
  }
  else
  {
    data[0] = (uint8_t)(VOLVO_P2G3_224024_DATA[0] | (1 << 2)); // byte 0 bit 2 = 1 this time [KM -][REA: no signal]
  }
  sendVolvoSaabFrame(VOLVO_P2G3_224024_ID, true, data);

  sendVolvoSaabFrame(VOLVO_P2G3_E24026_ID, true, VOLVO_P2G3_E24026_DATA); // [REA s02 ctl: b4 bit 5 only, 0 = brake vote allowed]

  // V11.00.0 new: 0x10E24000 (56 ms in the log) and 0x11220028 (60 ms in the
  // log) go out on every 5th 10 ms send = 50 ms - a bit faster than the car,
  // which can never trip the DEM's "frame missing" timer.
  volvoP2G3Slow++;
  if (volvoP2G3Slow >= 5)
  {
    volvoP2G3Slow = 0; // start counting again
    sendVolvoSaabFrame(VOLVO_P2G3_10E24000_ID, true, VOLVO_P2G3_10E24000_DATA); // [REA #69: monitored for errors only]
    sendVolvoSaabFrame(VOLVO_P2G3_11220028_ID, true, VOLVO_P2G3_11220028_DATA); // [REA #70: its one field is referenced nowhere]
  }
}

void VolvoP2Gen3_frames100()
{
  uint8_t data[8];

  // 0x10A2407C - network heartbeat: bytes 6-7 swap to their exact opposite on each send
  // [REA s0C, #44/#46/#48/F9: only page 1 is sent - page 5 (axle-speed divisors) and pages 0x10 / 0x14
  // (calibration set) are not; without 0x10 / 0x14 the DEM stays on set 0 = the S60 log car's set]
  data[0] = 0x01; // page 1 [KM -][REA s0C page select]
  data[1] = 0x1F; // static [KM -][REA #48: bit 4 read by the network thread]
  data[2] = 0xB8; // static [KM -][REA #48: b2-b5 read by the network thread]
  data[3] = 0xFA; // static [KM -][REA #48]
  data[4] = 0xC2; // static [KM -][REA #48]
  data[5] = 0x7A; // static [KM -][REA #48]
  data[6] = 0xFE; // FE F5, then 01 0A on the next send [KM -][REA #48: b6-7 heartbeat read on no path found]
  data[7] = 0xF5;
  if (volvoHeartbeatFlip)
  {
    data[6] = 0x01;
    data[7] = 0x0A;
  }
  volvoHeartbeatFlip = !volvoHeartbeatFlip;
  sendVolvoSaabFrame(VOLVO_P2G3_NETWORK_ID, true, data);

  // 0x11420006 - V11.00.0 new: the DEM listens for it (OEM code: MO table).
  // 120 ms in the 500k S60 log; sent every 100 ms with that log's steady bytes.
  sendVolvoSaabFrame(VOLVO_P2G3_11420006_ID, true, VOLVO_P2G3_11420006_DATA); // [REA #70: its fields are referenced nowhere]

  // 0x01A2402A - V11.00.18 new, gen 3 only (gen 43's 100 ms set is VolvoGen4_frames100 - not added there)
  sendVolvoSaabFrame(VOLVO_P2G3_1A2402A_ID, true, VOLVO_P2G3_1A2402A_DATA); // [REA s15/s16/s17 mon only][car capture, b2 qualifier 0]
}

// ---- Volvo P1 ----
// V11.00.13 per-byte tags: EVERY byte of every P1 table and builder is [KM -][REA none] - no KMatrix
// covers the P1 29-bit set and no P1 AWD-module dump exists. Byte meanings are [LOG] only
// (documents/vehicle-logs/gen3/P1_V50_T5_AWD_DECODE.md, V50 + C30 traces); "steady" = most common logged value.
// Steady values (Drive.csv, 56.9 s). Bytes that are worked out each send are
// marked in the send functions below.
// 2026-12-08: the torque, rpm, wheel and speed frames are the car's own at a 540 (full) reading -
// Pull-from-standstill.csv -47.11 s, no wheelspin, every input frame caught. Was Drive.csv 56.9 s (30 km/h cruise).
static const uint8_t VOLVO_P1_0300410E_DATA[8] = {0x9A, 0x0F, 0xB8, 0x51, 0xAA, 0x2F, 0xF7, 0xB8}; // torque 527 / 559, pedal 0x3B8 = 952 in b6 bits 1-0 + b7 (bytes 0-1, 4-5, 6 bits 1-0, 7 rebuilt from the lock %)
static const uint8_t VOLVO_P1_0090411E_DATA[8] = {0x42, 0x29, 0xF1, 0x93, 0x25, 0x00, 0x9C, 0x23}; // rpm 4499 (b2 bits 0-4 + b3)
static const uint8_t VOLVO_P1_01C04026_DATA[8] = {0x8F, 0x21, 0x8F, 0x35, 0x8F, 0x3F, 0x8F, 0x48}; // wheels RL RR FL FR = 38.73 / 38.93 / 39.03 / 39.12 km/h
static const uint8_t VOLVO_P1_02104136_DATA[8] = {0xBB, 0x08, 0x3F, 0xFF, 0x24, 0xE0, 0x0F, 0x35}; // vehicle speed 38.93 km/h in bytes 6-7
#define VOLVO_P1_FULL_REAR_RAW 3883  // rear wheels, mean of RL / RR above, 0.01 km/h (pulse counters + live line)
#define VOLVO_P1_FULL_FRONT_RAW 3907 // front wheels, mean of FL / FR above, 0.01 km/h
static const uint8_t VOLVO_P1_02000026_DATA[8] = {0x7F, 0x34, 0x00, 0xFC, 0x52, 0x00, 0xE0, 0xEF}; // brake released, DSTC on
static const uint8_t VOLVO_P1_0110483C_DATA[8] = {0x08, 0xE7, 0x22, 0x00, 0x44, 0x7A, 0xFD, 0x0F}; // handbrake off
static const uint8_t VOLVO_P1_02804026_DATA[8] = {0xF8, 0x00, 0x78, 0x00, 0xF2, 0x24, 0xFD, 0xFF}; // steering + yaw set to straight (0x800)
static const uint8_t VOLVO_P1_0100082C_DATA[8] = {0x0F, 0x40, 0xB9, 0xA8, 0x66, 0x11, 0x00, 0x00};
static const uint8_t VOLVO_P1_02C00020_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x36, 0x34};
static const uint8_t VOLVO_P1_00800006_DATA[8] = {0x0A, 0x8F, 0x46, 0x95, 0x41, 0xED, 0xAF, 0x3F}; // byte 0 bits 6-7 = counter
static const uint8_t VOLVO_P1_03800006_DATA[8] = {0x1A, 0x8F, 0x9D, 0x13, 0xC1, 0xAD, 0x02, 0x85};
static const uint8_t VOLVO_P1_19000026_DATA[8] = {0x00, 0xFF, 0x01, 0x40, 0x30, 0x11, 0x86, 0x00};
static const uint8_t VOLVO_P1_19E00006_DATA[8] = {0x0A, 0x00, 0x19, 0xC6, 0x98, 0x66, 0x40, 0x00};
static const uint8_t VOLVO_P1_1B200002_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x73};
static const uint8_t VOLVO_P1_1B600002_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x87, 0x26, 0x4D, 0xCA};
static const uint8_t VOLVO_P1_1B700030_DATA[8] = {0x6F, 0xA8, 0x26, 0x1E, 0x45, 0xC0, 0x03, 0x01};
static const uint8_t VOLVO_P1_1A200020_DATA[8] = {0x0F, 0x00, 0xA2, 0x29, 0x00, 0x9D, 0x02, 0x2A}; // byte 0 bits 6-7 = counter
static const uint8_t VOLVO_P1_1AE0092C_DATA[8] = {0x00, 0x00, 0x22, 0xE0, 0x41, 0xCA, 0x00, 0x00}; // byte 0 bits 6-7 = counter

// 0x1B600002 byte 1: a 6-step pattern on the real car (C30 trace, V50 values)
static const uint8_t VOLVO_P1_1B600002_BYTE1[6] = {0x40, 0x00, 0x80, 0x00, 0x00, 0x00};

// 0x1BA0493C: 20 pages, byte 0 = page number 1-20, each with its own steady data
// (the most common value of each page across the V50 driving logs).
static const uint8_t VOLVO_P1_1BA0493C_PAGES[20][8] = {
    {0x01, 0x03, 0x02, 0x08, 0x01, 0x03, 0x04, 0x02},
    {0x02, 0x01, 0x05, 0x01, 0x03, 0x01, 0x01, 0x02},
    {0x03, 0x03, 0x02, 0x01, 0x02, 0x02, 0x01, 0x02},
    {0x04, 0x12, 0x10, 0x02, 0x01, 0x02, 0x01, 0x02},
    {0x05, 0x03, 0x01, 0x05, 0x01, 0x03, 0x01, 0x03},
    {0x06, 0x02, 0x02, 0x07, 0x01, 0x03, 0x02, 0x01},
    {0x07, 0x01, 0x03, 0x00, 0x02, 0x01, 0x01, 0x01},
    {0x08, 0x02, 0x01, 0x12, 0x02, 0x03, 0x01, 0x02},
    {0x09, 0x00, 0x00, 0x02, 0x01, 0x01, 0x01, 0x01},
    {0x0A, 0x01, 0x01, 0x01, 0x01, 0x02, 0x06, 0x01},
    {0x0B, 0x01, 0x01, 0x01, 0x01, 0x03, 0x01, 0x01},
    {0x0C, 0x02, 0x01, 0x01, 0x02, 0x02, 0x01, 0x08},
    {0x0D, 0x04, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01},
    {0x0E, 0x01, 0x02, 0x02, 0x02, 0x02, 0x01, 0x02},
    {0x0F, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    {0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    {0x11, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    {0x12, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    {0x13, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    {0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
};

// 0x1BE0493C pages (byte 0 = page). Page 01 is built each time (clock + heartbeat).
// The car also sends its VIN on pages 10, 11 and 12 - not needed, so not sent.
static const uint8_t VOLVO_P1_NETWORK_PAGE02[8] = {0x02, 0x56, 0x8A, 0x00, 0x4A, 0x03, 0xAE, 0xA2}; // status
static const uint8_t VOLVO_P1_NETWORK_PAGE05[8] = {0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x8F};

// Counters and toggles ('static' = they belong to this file only)
static uint32_t volvoP1Tick10 = 0;         // counts 10 ms sends, for the every-Nth bits and the slow frames
static uint8_t volvoP1SteerSensorCount = 0; // 0x0340412E byte 0 low nibble: 0-15, one step per send
static uint8_t volvoP1Count20 = 0;         // counts 20 ms sends: 0x00800006 counter, 0x0090411E / 0x03800006 every-Nth bits
static bool volvoP1Toggle13 = false;       // 0x19000026 byte 6 bit 3, flips every send
static uint8_t volvoP1PulsePage = 0;       // 0x19A00002 byte 0 page: 0-3 -> 02, 12, 6E, 12
static uint8_t volvoP1PulseCounter[4] = {0x52, 0x50, 0xFA, 0xAF}; // 0x19A00002 bytes 1-4: four wheel pulse counters (start as logged)
static uint8_t volvoP1Distance = 0x30;     // 0x19A00002 byte 5: distance count (start as logged)
static uint16_t volvoP1PulseHundredths = 0; // rear pulses not sent yet, in hundredths of a pulse
static uint16_t volvoP1FrontPulseHundredths = 0; // front pulses not sent yet, in hundredths of a pulse
static uint8_t volvoP1DistancePulses = 0;  // pulses since byte 5 last went up
static uint8_t volvoP1Count1B6 = 0;        // 0x1B600002 sends, 0-5
static uint8_t volvoP1Count1B7 = 0;        // 0x1B700030 sends, 0-2
static uint8_t volvoP1Count1A2 = 0;        // 0x1A200020 byte 0 bits 6-7 counter, 0-3
static uint8_t volvoP1Count1AE = 0;        // 0x1AE0092C byte 0 bits 6-7 counter, 0-3
static uint8_t volvoP1Page1BA = 0;         // 0x1BA0493C page to send next, 0-19
static uint8_t volvoP1NetworkSlot = 0;     // 0x1BE0493C 250 ms slot, 0-3
static uint32_t volvoP1NetworkClock = 0x94DECF27; // 0x1BE0493C page 01 bytes 2-5: goes up 10 a second (start as logged)
static bool volvoP1NetworkHeartbeat = false; // 0x1BE0493C page 01 bytes 6-7: 02 04, then FD FB on the next page 01
// ---- Volvo P1 (S40 / V50 AWD, generation 31) Standalone Frames (V11.00.1) ----

// Steady frame data, page tables and counters: top of this file.
// Tags below: every byte [KM -][REA none] (no P1 dump, no P1 KMatrix) - [LOG] = from the V50 / C30 traces.

// A value part-way along a straight line: atZero at 0 % lock, atFull at 100 %
static uint16_t volvoP1Scale(uint16_t atZero, uint16_t atFull, uint8_t lockPercent)
{
  int32_t change = (int32_t)atFull - (int32_t)atZero;     // how far the value moves from 0 % to 100 %
  int32_t value = (int32_t)atZero + change * lockPercent / 100;
  return (uint16_t)value;
}

// Copy a steady 8-byte frame into data[]
static void volvoP1Copy(uint8_t data[8], const uint8_t steady[8])
{
  for (uint8_t i = 0; i < 8; i++)
  {
    data[i] = steady[i];
  }
}

// =============================================================================
// Volvo P1 (S40 / V50 AWD, generation 31) Standalone Frames (V11.00.1)
// =============================================================================
// Built from Adam's 2005 V50 T5 AWD logs (documents/vehicle-logs/gen3/
// P1_V50_T5_AWD_DECODE.md). Standalone sends EVERY frame the car puts on its
// high-speed bus (22 of them), so the AWD module sees a whole car. Each one is a
// frame-edit block. A block switched off doesn't go quiet: the CAR's own frame
// with that ID is passed through to the module instead (parseCANChs). So with
// every block off the module sees the real car, and switching our frames on one
// at a time on a drive shows which of ours it won't accept.
//
// V11.00.16 - normal (OEM) mode outside Stock uses the same builders for the
// blocks ticked in its own mask (default: torque, rpm, wheel speeds, road speed,
// brake pressure, handbrake, pulse counters - ESP/Globals.cpp frameEditMaskDefaults);
// every other car frame (CEM pages incl. the VIN, steering, DSTC ...) passes
// through. So 50:50 / 60:40 / 75:25 work with the ignition on, standing still,
// like the other generations. Stock = untouched passthrough.
//
// What goes in them:
//   - Steady bytes: a real frame of each, taken from Drive.csv at 56.9 s
//     (30 km/h, light throttle, no brake, wheel straight) - except torque, rpm,
//     wheels and road speed (below).
//   - Counters / toggles: copied from the full C30 PCAN trace (idle.trc), which
//     caught every frame, so the patterns are exact.
//   - The lock (2026-12-08, no settings): 100 % = the car's own frames at a real
//     540 reading (Pull-from-standstill.csv -47.11 s, no wheelspin): torque 527 /
//     559 and pedal 952 (10-bit) scale from 0 with the lock %; rpm 4499 and wheels / road
//     speed 38.7-39.1 km/h stay at that state. Nothing is sent above what the car
//     sent. lockRequestPercent() gives the lock % (Learn sweep, learn table and
//     every lock gate already applied).
//   - Steering: straight ahead and still, with the sensor's own check byte.
//   - Brake / handbrake: from Follow Brake / Follow Handbrake.
// The AWD module answers on 0x1960000A, decoded in parseCANHdx.
//
// Send times: 10 ms frames go out every 10 ms, the car's 14-15 ms frames every
// 13 ms, 20 ms every 20 ms, 28 ms every 25 ms, 50 ms every 50 ms - never slower
// than the car. The slow ones (80 ms and up) count 10 ms steps.
// =============================================================================

// 0x0300410E - engine: two torques, brake switch, accelerator pedal (follow the lock)
static void volvoP1SendEngineTorque(uint8_t lockPercent)
{
  uint8_t data[8];
  volvoP1Copy(data, VOLVO_P1_0300410E_DATA);

  // engine torques, 12-bit with 2048 = 0 (scale not known): 0 at 0 % lock, the
  // logged 540 values (527 / 559) at 100 % - the module follows torque ~1:1
  uint16_t torqueA = 2048 + volvoP1Scale(0, VOLVO_P1_FULL_TORQUE_A, lockPercent);
  uint16_t torqueB = 2048 + volvoP1Scale(0, VOLVO_P1_FULL_TORQUE_B, lockPercent);
  uint16_t pedal = (uint16_t)volvoP1Scale(0, VOLVO_P1_FULL_PEDAL, lockPercent); // 10-bit, 0.1 %/count

  data[0] = 0x90 | ((torqueA >> 8) & 0x0F); // top nibble steady (9), bottom = torque top 4 bits [KM -][REA none][LOG]
  data[1] = torqueA & 0xFF;                 // torque bottom 8 bits [KM -][REA none][LOG: module follows it ~1:1]
  data[4] = 0xA0 | ((torqueB >> 8) & 0x0F); // top nibble A = brake off, bottom = second torque top 4 bits [KM -][REA none][LOG]
  data[5] = torqueB & 0xFF;                 // second torque bottom 8 bits [KM -][REA none][LOG]
  data[6] = (uint8_t)((data[6] & 0xFC) | ((pedal >> 8) & 0x03)); // pedal bits 9-8; rest of byte 6 as logged [KM -][REA none][LOG]
  data[7] = pedal & 0xFF;                   // pedal bits 7-0 [KM -][REA none][LOG: 0x3B8 = 952 at the 540]
  // bytes 2, 3 and byte 6 bits 7-2: as logged at the 540 [KM -][REA none]
  // (was byte 7 only, leaving byte 6's pedal bits at 3: 0 % lock still sent 768 = 77 % pedal)

  volvoP1SentTorque = torqueA - 2048; // for the live readout
  volvoP1SentPedal = pedal;

  if (brakeForHaldex())
  {
    data[4] = data[4] | (1 << 4); // byte 4 bit 4 = brake switch
    data[4] = data[4] | (1 << 6); // byte 4 bit 6 = second brake switch (always together in the logs)
  }
  sendVolvoSaabFrame(VOLVO_P1_ENGINE_TORQUE_ID, true, data);
}

// 0x0110483C - handbrake in byte 2 bit 6; byte 2 bit 7 set on every 5th send
static void volvoP1SendHandbrake()
{
  uint8_t data[8];
  volvoP1Copy(data, VOLVO_P1_0110483C_DATA);
  if (volvoP1Tick10 % 5 == 0)
  {
    data[2] = data[2] | (1 << 7); // every 5th send, like the car
  }
  if (handbrakeForHaldex())
  {
    data[2] = data[2] | (1 << 6); // handbrake on
  }
  sendVolvoSaabFrame(VOLVO_P1_HANDBRAKE_ID, true, data);
}

// 0x0100082C - steady, byte 4 bit 4 set on every 10th send
static void volvoP1Send0100082C()
{
  uint8_t data[8];
  volvoP1Copy(data, VOLVO_P1_0100082C_DATA);
  if (volvoP1Tick10 % 10 == 0)
  {
    data[4] = data[4] | (1 << 4); // every 10th send, like the car
  }
  sendVolvoSaabFrame(VOLVO_P1_0100082C_ID, true, data);
}

// 0x0340412E - steering angle sensor (it was called the steering pump frame
// before the decode). Sent as "straight ahead and not turning":
//   byte 0   0x30 + 0-15 counter (bits 4-5 = 11 as on the car, bit 6 = direction, 0)
//   bytes 1-2 fine steering rate (bit 7 of byte 1 = direction): 0
//   byte 3   check byte (above)
//   bytes 4-5 coarse steering rate (bit 7 of byte 4 = direction): 0x80 00 = 0, as the V50 sends when still
//   bytes 6-7 steering angle size: 0 = straight
static void volvoP1SendSteerSensor()
{
  uint8_t data[8];
  data[0] = 0x30 | volvoP1SteerSensorCount; // counter 0-15
  data[1] = 0x00;                           // fine rate, top byte
  data[2] = 0x00;                           // fine rate, bottom byte
  data[3] = 0x00;                           // check byte - worked out below, once the rest is filled in
  data[4] = 0x80;                           // coarse rate, top byte (sign bit set, value 0, as logged)
  data[5] = 0x00;                           // coarse rate, bottom byte
  data[6] = 0x00;                           // angle, top byte
  data[7] = 0x00;                           // angle, bottom byte
  data[3] = volvoP1SteerSensorCheck(data);
  sendVolvoSaabFrame(VOLVO_P1_STEER_SENSOR_ID, true, data);
  volvoP1SteerSensorCount = (volvoP1SteerSensorCount + 1) & 0x0F; // next count, 0-15
}

// 0x1BE0493C - one page every 250 ms: page 05, then page 01 (clock and
// heartbeat), then page 02, then a gap. Each page comes once a second.
static void volvoP1SendNetwork()
{
  uint8_t data[8];

  if (volvoP1NetworkSlot == 0)
  {
    sendVolvoSaabFrame(VOLVO_P1_NETWORK_ID, true, VOLVO_P1_NETWORK_PAGE05); // page 05
  }
  else if (volvoP1NetworkSlot == 1)
  {
    // page 01: a clock in bytes 2-5 (+10 a second) and the heartbeat in bytes 6-7
    volvoP1NetworkClock = volvoP1NetworkClock + 10;
    data[0] = 0x01;                                     // page 01
    data[1] = 0x10;                                     // steady
    data[2] = (volvoP1NetworkClock >> 24) & 0xFF;       // clock, top byte
    data[3] = (volvoP1NetworkClock >> 16) & 0xFF;       // clock
    data[4] = (volvoP1NetworkClock >> 8) & 0xFF;        // clock
    data[5] = volvoP1NetworkClock & 0xFF;               // clock, bottom byte
    data[6] = 0x02;                                     // heartbeat: 02 04 ...
    data[7] = 0x04;
    if (volvoP1NetworkHeartbeat)
    {
      data[6] = 0xFD;                                   // ... then its exact opposite, FD FB
      data[7] = 0xFB;
    }
    volvoP1NetworkHeartbeat = !volvoP1NetworkHeartbeat;
    sendVolvoSaabFrame(VOLVO_P1_NETWORK_ID, true, data);
  }
  else if (volvoP1NetworkSlot == 2)
  {
    sendVolvoSaabFrame(VOLVO_P1_NETWORK_ID, true, VOLVO_P1_NETWORK_PAGE02); // page 02, status
  }
  // slot 3: nothing, like the car

  volvoP1NetworkSlot = (volvoP1NetworkSlot + 1) & 0x03; // next slot, 0-3
}

// The slow frames (80 ms and up): counted in 10 ms steps
static void volvoP1SlowFrames()
{
  uint8_t data[8];

  // 0x1B200002 - steady, every 80 ms (85 ms on the car)
  if (volvoP1Tick10 % 8 == 0)
  {
    sendVolvoSaabFrame(VOLVO_P1_1B200002_ID, true, VOLVO_P1_1B200002_DATA);
  }

  // 0x1B600002 - every 170 ms: byte 0 bit 5 on every 6th send, byte 1 6-step pattern
  if (volvoP1Tick10 % 17 == 0)
  {
    volvoP1Copy(data, VOLVO_P1_1B600002_DATA);
    data[1] = VOLVO_P1_1B600002_BYTE1[volvoP1Count1B6]; // byte 1 pattern step
    if (volvoP1Count1B6 == 0)
    {
      data[0] = data[0] | (1 << 5); // byte 0 bit 5, every 6th send
    }
    sendVolvoSaabFrame(VOLVO_P1_1B600002_ID, true, data);
    volvoP1Count1B6++;
    if (volvoP1Count1B6 >= 6)
    {
      volvoP1Count1B6 = 0; // pattern starts again
    }
  }

  // 0x1B700030 - every 210 ms: byte 0 bit 4 on every 3rd send
  if (volvoP1Tick10 % 21 == 0)
  {
    volvoP1Copy(data, VOLVO_P1_1B700030_DATA);
    if (volvoP1Count1B7 == 0)
    {
      data[0] = data[0] | (1 << 4); // 6F -> 7F every 3rd send
    }
    sendVolvoSaabFrame(VOLVO_P1_1B700030_ID, true, data);
    volvoP1Count1B7++;
    if (volvoP1Count1B7 >= 3)
    {
      volvoP1Count1B7 = 0;
    }
  }

  // 0x1A200020 - every 310 ms (315 on the car): byte 0 bits 6-7 = 2-bit counter
  if (volvoP1Tick10 % 31 == 0)
  {
    volvoP1Copy(data, VOLVO_P1_1A200020_DATA);
    data[0] = (uint8_t)((VOLVO_P1_1A200020_DATA[0] & 0x3F) | (volvoP1Count1A2 << 6)); // counter in bits 6-7
    sendVolvoSaabFrame(VOLVO_P1_1A200020_ID, true, data);
    volvoP1Count1A2 = (volvoP1Count1A2 + 1) & 0x03; // next count, 0-3
  }

  // 0x1AE0092C - every 420 ms: byte 0 bits 6-7 = 2-bit counter
  if (volvoP1Tick10 % 42 == 0)
  {
    volvoP1Copy(data, VOLVO_P1_1AE0092C_DATA);
    data[0] = (uint8_t)((VOLVO_P1_1AE0092C_DATA[0] & 0x3F) | (volvoP1Count1AE << 6)); // counter in bits 6-7
    sendVolvoSaabFrame(VOLVO_P1_1AE0092C_ID, true, data);
    volvoP1Count1AE = (volvoP1Count1AE + 1) & 0x03; // next count, 0-3
  }

  // 0x1BA0493C - every 250 ms, the 20 pages in turn
  if (volvoP1Tick10 % 25 == 0)
  {
    sendVolvoSaabFrame(VOLVO_P1_1BA0493C_ID, true, VOLVO_P1_1BA0493C_PAGES[volvoP1Page1BA]);
    volvoP1Page1BA++;
    if (volvoP1Page1BA >= 20)
    {
      volvoP1Page1BA = 0; // back to page 1
    }
  }

  // 0x1BE0493C - every 250 ms, network heartbeat / VIN pages
  if (volvoP1Tick10 % 25 == 0)
  {
    volvoP1SendNetwork();
  }
}

void VolvoP1_frames10()
{
  // lock % to ask for: 0-100, with the learn table and every lock gate applied
  const uint8_t lockPercent = lockRequestPercent();

  volvoP1SendEngineTorque(lockPercent); // 0x0300410E - torque + pedal follow the lock
  volvoP1SendHandbrake();               // 0x0110483C
  volvoP1Send0100082C();                // 0x0100082C
  volvoP1SendSteerSensor();             // 0x0340412E
  volvoP1SlowFrames();                  // 80 ms and slower

  volvoP1Tick10++;
}

// The car's 14-15 ms frames, sent every 13 ms
void VolvoP1_frames13()
{
  uint8_t data[8];
  volvoP1SentRearRaw = VOLVO_P1_FULL_REAR_RAW;   // for the live readout and the pulse counters
  volvoP1SentFrontRaw = VOLVO_P1_FULL_FRONT_RAW;

  // 0x01C04026 - four wheel speeds (RL RR FL FR, 0x8000 + 0.01 km/h), as logged at the 540
  // [KM -][REA none][LOG]
  sendVolvoSaabFrame(VOLVO_P1_WHEELS_ID, true, VOLVO_P1_01C04026_DATA);

  // 0x02104136 - road speed in bytes 6-7, as logged at the 540 [KM -][REA none][LOG]
  sendVolvoSaabFrame(VOLVO_P1_SPEED_ID, true, VOLVO_P1_02104136_DATA);

  // 0x02000026 - brake pressure (byte 5 + byte 4 bits 6-7). Released = as logged.
  volvoP1Copy(data, VOLVO_P1_02000026_DATA);
  if (brakeForHaldex())
  {
    data[2] = 0xAD; // braking: a real pair of values from the wheelspin log [KM -][REA none][LOG]
    data[5] = 0x35; // brake pressure byte (released = 0x00) [KM -][REA none][LOG]
  }
  sendVolvoSaabFrame(VOLVO_P1_BRAKE_ID, true, data);

  // 0x02804026 - steering angle and yaw, both straight ahead
  sendVolvoSaabFrame(VOLVO_P1_STEERING_ID, true, VOLVO_P1_02804026_DATA);

  // 0x02C00020 - steady
  sendVolvoSaabFrame(VOLVO_P1_02C00020_ID, true, VOLVO_P1_02C00020_DATA);

  // 0x19000026 - byte 6 bit 3 flips every send (15 ms on the car)
  volvoP1Copy(data, VOLVO_P1_19000026_DATA);
  if (volvoP1Toggle13)
  {
    data[6] = data[6] | (1 << 3); // 86 -> 8E
  }
  volvoP1Toggle13 = !volvoP1Toggle13;
  sendVolvoSaabFrame(VOLVO_P1_19000026_ID, true, data);
}

void VolvoP1_frames20()
{
  uint8_t data[8];

  // 0x0090411E - engine rpm 4499 as logged at the 540 (1st gear at 38.9 km/h, the
  // same whatever the lock); byte 0 bit 7 on every 10th send
  volvoP1Copy(data, VOLVO_P1_0090411E_DATA);
  volvoP1SentRpm = VOLVO_P1_FULL_RPM; // for the live readout
  if (volvoP1Count20 % 10 == 0)
  {
    data[0] = data[0] | (1 << 7); // every 10th send, like the car
  }
  sendVolvoSaabFrame(VOLVO_P1_ENGINE_RPM_ID, true, data);

  // 0x00800006 - byte 0 bits 6-7 = 2-bit counter
  volvoP1Copy(data, VOLVO_P1_00800006_DATA);
  data[0] = (uint8_t)((VOLVO_P1_00800006_DATA[0] & 0x3F) | ((volvoP1Count20 & 0x03) << 6)); // counter in bits 6-7
  sendVolvoSaabFrame(VOLVO_P1_00800006_ID, true, data);

  // 0x03800006 - byte 0 bit 6 on every 5th send
  volvoP1Copy(data, VOLVO_P1_03800006_DATA);
  if (volvoP1Count20 % 5 == 0)
  {
    data[0] = data[0] | (1 << 6); // 1A -> 5A every 5th send
  }
  sendVolvoSaabFrame(VOLVO_P1_03800006_ID, true, data);

  volvoP1Count20++;
  if (volvoP1Count20 >= 100)
  {
    volvoP1Count20 = 0; // 100 is a multiple of 4, 5 and 10, so every pattern carries on smoothly
  }
}

// 0x19A00002 - wheel pulse counters, every 25 ms (28 ms on the car). Byte 0 goes
// 02, 12, 6E, 12; the counters move on the 6E page (every 100 ms here).
void VolvoP1_frames25()
{
  uint8_t data[8];
  const uint8_t pages[4] = {0x02, 0x12, 0x6E, 0x12}; // byte 0, in order

  if (volvoP1PulsePage == 2)
  {
    // pulses in 100 ms at the speeds being sent. Logs: about speed / 150 pulses
    // every 112 ms, so speed / 168 every 100 ms - kept in hundredths so none get lost.
    volvoP1PulseHundredths = volvoP1PulseHundredths + (uint16_t)((uint32_t)volvoP1SentRearRaw * 100 / 168);
    uint8_t newPulses = volvoP1PulseHundredths / 100;                            // whole rear pulses to add now
    volvoP1PulseHundredths = volvoP1PulseHundredths - (uint16_t)newPulses * 100; // keep the part-pulse for next time

    volvoP1FrontPulseHundredths = volvoP1FrontPulseHundredths + (uint16_t)((uint32_t)volvoP1SentFrontRaw * 100 / 168);
    uint8_t newFrontPulses = volvoP1FrontPulseHundredths / 100;                               // whole front pulses
    volvoP1FrontPulseHundredths = volvoP1FrontPulseHundredths - (uint16_t)newFrontPulses * 100; // keep the part-pulse

    // counters 1-2 = rear, 3-4 = front (same order as the wheel speeds; wraps at 255)
    volvoP1PulseCounter[0] = volvoP1PulseCounter[0] + newPulses;
    volvoP1PulseCounter[1] = volvoP1PulseCounter[1] + newPulses;
    volvoP1PulseCounter[2] = volvoP1PulseCounter[2] + newFrontPulses;
    volvoP1PulseCounter[3] = volvoP1PulseCounter[3] + newFrontPulses;

    // byte 5 goes up by one about every 48 pulses (from the logs)
    volvoP1DistancePulses = volvoP1DistancePulses + newPulses;
    while (volvoP1DistancePulses >= 48)
    {
      volvoP1DistancePulses = volvoP1DistancePulses - 48;
      volvoP1Distance++;
    }
  }

  data[0] = pages[volvoP1PulsePage];  // page
  data[1] = volvoP1PulseCounter[0];   // wheel pulse counter 1
  data[2] = volvoP1PulseCounter[1];   // wheel pulse counter 2
  data[3] = volvoP1PulseCounter[2];   // wheel pulse counter 3
  data[4] = volvoP1PulseCounter[3];   // wheel pulse counter 4
  data[5] = volvoP1Distance;          // distance
  data[6] = 0x00;                     // steady
  data[7] = 0xFF;                     // 0xFF moving (0xF7 stopped)
  sendVolvoSaabFrame(VOLVO_P1_PULSES_ID, true, data);

  volvoP1PulsePage = (volvoP1PulsePage + 1) & 0x03; // next page, 0-3
}

void VolvoP1_frames50()
{
  sendVolvoSaabFrame(VOLVO_P1_19E00006_ID, true, VOLVO_P1_19E00006_DATA); // 0x19E00006 - steady
}

// ---- Volvo Gen4 (P3) ----
// 0x10A2407C page 0x14 (CEM configuration) - from the 500k S60 log. Without it the
// unit stores fault 0x0015 ~32 s after start and goes into limp (clutch open, lock
// requests ignored). Only byte 7 (0x59) matters - all zero is not accepted, any
// other byte can be 0. Once a second is enough (bench: every 2 s still fine).
// Bytes [KM -]: b0 = page 0x14 | b1-b6 = log values, [bench] not needed | b7 = 0x59 [bench][no OEM code for the
// P3 fault; REA S60R #46: page 0x14 b7 (with page 0x10 b1) selects the calibration set, 0x59 = set 0 = default]
static const uint8_t VOLVO_G4_CONFIG_PAGE_DATA[8] = {0x14, 0x04, 0x02, 0x02, 0x01, 0x02, 0x03, 0x59};

// 0x10004002 top two bits of bytes 0 / 2 / 4 / 6, as the real car sends them (500k S60 log)
// [KM -] b0 = 2 [REA: no signal on b0[7:6]][bench: small effect] | b2 = 0 [REA s05 mode: 1/2 = mode 4][bench: 1/2 open
// the clutch] | b4 = 3, b6 = 3 [REA s1F/s1E mon, parameter 3][bench: anything else = fault 0x0012]
static const uint8_t VOLVO_G4_WHEEL_QUALIFIER[4] = {2, 0, 3, 3};

// Bench map (2026-11-07): slip on the bytes 4-7 pair at VOLVO_G4_CRUISE_SPEED ->
// measured pressure (feedback byte 6), held steady for 5 s at each point
static const uint16_t VOLVO_G4_SLIP_RAW[6] = {0, 150, 250, 300, 500, 600};
static const uint8_t VOLVO_G4_SLIP_PRESSURE[6] = {54, 58, 99, 119, 199, 239};

static uint8_t volvoGen4Slow = 0;   // counts 10 ms sends, 0-4, for the 50 ms frames
static uint8_t volvoGen4Config = 0; // counts 100 ms sends, 0-9, for the 1 s config page

// --- Volvo Gen4 (P3, 500 kbit/s, 29-bit IDs) ---------------------------------
// V11.00.13 tags: [KM -] on every byte (no KMatrix covers this 29-bit set). There is NO P3 dump:
// [bench] = proven on the 2026-11-07 unit, [no OEM code] = nothing backs it, [REA S60R sNN] = the
// field LAYOUT from the P2 facelift DEM (a different unit, audit_volvo_c166) - layout only.
// V11.00.5, rewritten from the 2026-11-07 bench session on a real P3 unit
// (31219215 AA / software 31219186 AE - documents/VOLVO_GEN4_BENCH_2026-11-07.md).
// The old 11-bit frames (0x12A / 0x20A / 0x220 / 0x405 from the V60 DBC) got no
// answer at all. The unit uses the same 29-bit message set as the P2 facelift
// DEM: it replies on 0x1020000A and is happy with our Gen3 frames. So this sends
// the Gen3 frames with their idle content, and makes lock from the two inputs the
// bench proved the unit really acts on (see VolvoGen4_lockRequestInputs below).
// Every frame is its own frame-edit block (FE_GEN_VOLVO_GEN4, bits in the
// comments), so any one can be switched off in Frame Editing / serial lab BLOCK.
// 0x10A2407C carries two blocks (page 1 and page 0x14), so those two are gated
// here by hand - their block entries have no CAN ID.

// Config page data, wheel qualifiers, the bench slip map and the counters: top
// of this file. VOLVO_G4_RPM_RUNNING / _CRUISE_SPEED / _SLIP_MAX: ESP/Defs.h.

// The slip that gives a lock % (pressure = percent of 0xFF), straight lines
// between the bench points. Under the lowest point (~21 %) it stays at 0 slip,
// which is the unit's own pre-load at speed (~0x36). Run Learn to fine-tune.
static uint16_t volvoGen4SlipForPercent(uint8_t lockPercent)
{
  const uint16_t wantedPressure = (uint16_t)((uint32_t)lockPercent * 255 / 100);
  if (wantedPressure <= VOLVO_G4_SLIP_PRESSURE[0])
  {
    return 0;
  }
  for (uint8_t i = 1; i < 6; i++)
  {
    if (wantedPressure <= VOLVO_G4_SLIP_PRESSURE[i])
    {
      const uint16_t slipSpan = VOLVO_G4_SLIP_RAW[i] - VOLVO_G4_SLIP_RAW[i - 1];
      const uint16_t pressureSpan = VOLVO_G4_SLIP_PRESSURE[i] - VOLVO_G4_SLIP_PRESSURE[i - 1];
      const uint16_t pressureInto = wantedPressure - VOLVO_G4_SLIP_PRESSURE[i - 1];
      return (uint16_t)(VOLVO_G4_SLIP_RAW[i - 1] + (uint32_t)slipSpan * pressureInto / pressureSpan);
    }
  }
  return VOLVO_G4_SLIP_MAX;
}

// The Gen4 lock request - what the lock inputs should be for a lock %. Shared by
// standalone and OEM mode, so a Learn table fits both. lockPercent comes from
// lockRequestPercent() (mode buttons / lock target, learn table, lock gates,
// Learn's own sweep).
//   0 %     engine rpm 0          -> pump off, clutch open
//   1-99 %  rpm 900, rear pair 4000, front pair 4000 + 150..600 (front wheels
//           spinning faster than the rear) -> pressure 0x3A..0xEF
//   100 %   rpm 900, all four wheels 0 (car stood still) -> full pull-away pre-lock, 0xFF
// Which pair is which: in the S60 log's one turn and its one wheelspin (traction
// control flag set) the bytes 4-7 pair runs faster, so bytes 4-7 = front axle,
// bytes 0-3 = rear. That also fits the bench: front-faster slip gives steady lock,
// rear-faster hunts.
// [bench][no OEM code for any threshold / pressure / pair order here; REA S60R #36: the code pairs b0-3 and
// b4-7 with separate divisors but does not say which is front]
static void VolvoGen4_lockRequestInputs(uint8_t lockPercent, uint16_t &engineRpm, uint16_t &rearSpeed, uint16_t &frontSpeed)
{
  engineRpm = 0;
  rearSpeed = 0;
  frontSpeed = 0;
  if (lockPercent >= 100)
  {
    engineRpm = VOLVO_G4_RPM_RUNNING;
  }
  else if (lockPercent > 0)
  {
    engineRpm = VOLVO_G4_RPM_RUNNING;
    rearSpeed = VOLVO_G4_CRUISE_SPEED;
    frontSpeed = VOLVO_G4_CRUISE_SPEED + volvoGen4SlipForPercent(lockPercent);
  }
}

// 0x0062401E engine torque / pedal - the values the lock request is measured with.
// Bench: any positive torque or pedal here PULLS THE LOCK DOWN (often to 0) and
// once stored fault 0x0012, and with the frame missing lock drops ~40 %. So it is
// a lock input too: with its block on we always send these (both modes since
// V11.00.7), so the car's throttle can't fight the lock request (and a Learn table stays
// true).
//   b0[1:0]:b1  engine torque, 10-bit, ~512 = 0 Nm (S60 log 502-629, follows rpm r=0.88)
//   b4[1:0]:b5  second engine torque (requested / indicated?), 10-bit, ~512 = 0 Nm
//   b6[1:0]:b7  accelerator pedal, 10-bit, 0 = foot off (S60 log 0-223)
// VOLVO_G4_TORQUE_RAW / VOLVO_G4_PEDAL_RAW (the values sent): ESP/Defs.h

// Put the torque / pedal fields into 0x0062401E, keeping every other bit of the
// frame being built (the brake switch in byte 4 bit 4, the 1 Hz toggle in byte 2, ...)
static void volvoGen4PutTorque(uint8_t *data)
{
  data[0] = (uint8_t)((data[0] & 0xFC) | ((VOLVO_G4_TORQUE_RAW >> 8) & 0x03)); // [KM -][REA S60R s09 torque bits 9-8 (layout)][bench value]
  data[1] = (uint8_t)(VOLVO_G4_TORQUE_RAW & 0xFF);                             // [KM -][REA S60R s09 torque bits 7-0, C030 = 4 x raw - 2048][bench value]
  data[4] = (uint8_t)((data[4] & 0xFC) | ((VOLVO_G4_TORQUE_RAW >> 8) & 0x03)); // [KM -][REA S60R s06 2nd torque bits 9-8][bench value]
  data[5] = (uint8_t)(VOLVO_G4_TORQUE_RAW & 0xFF);                             // [KM -][REA S60R s06 bits 7-0, C016 = 4 x raw - 2048][bench value]
  data[6] = (uint8_t)((data[6] & 0xFC) | ((VOLVO_G4_PEDAL_RAW >> 8) & 0x03));  // [KM -][REA S60R s01 pedal bits 9-8][bench value]
  data[7] = (uint8_t)(VOLVO_G4_PEDAL_RAW & 0xFF);                              // [KM -][REA S60R s01 pedal bits 7-0, C038 = (2 x raw + 5) / 10][bench value]
}

// Put one 14-bit wheel speed into 0x10004002, keeping the given qualifier bits
static void volvoGen4PutWheel(uint8_t *data, uint8_t wheel, uint8_t qualifier, uint16_t speed)
{
  data[wheel * 2] = (uint8_t)((qualifier << 6) | ((speed >> 8) & 0x3F)); // b0/b2/b4/b6 [KM -]: [7:6] qualifier (see VOLVO_G4_WHEEL_QUALIFIER), [5:0] speed bits 13-8 [REA S60R s21/s20/s1D/s1C layout]
  data[wheel * 2 + 1] = (uint8_t)(speed & 0xFF);                         // b1/b3/b5/b7 [KM -]: speed bits 7-0, 1/64 km/h [bench + vtl/volvo-ddd; no OEM code for the scale]
}

void VolvoGen4_frames10()
{
  uint8_t data[8];

  uint16_t engineRpm;
  uint16_t rearSpeed;
  uint16_t frontSpeed;
  VolvoGen4_lockRequestInputs(lockRequestPercent(), engineRpm, rearSpeed, frontSpeed);

  volvoP2G3Toggle = !volvoP2G3Toggle; // flips once per 10 ms send, like the real car

  // block 0 - 0x10004002 wheel speeds: LOCK INPUT (slip / stood still).
  // Wheels 0-1 (bytes 0-3) = rear axle, wheels 2-3 (bytes 4-7) = front axle.
  for (uint8_t wheel = 0; wheel < 4; wheel++)
  {
    uint16_t speed = rearSpeed;
    if (wheel >= 2)
    {
      speed = frontSpeed;
    }
    volvoGen4PutWheel(data, wheel, VOLVO_G4_WHEEL_QUALIFIER[wheel], speed);
  }
  sendVolvoSaabFrame(VOLVO_G4_WHEELS_ID, true, data);

  // block 1 - 0x0042406C: captured bytes + 2-bit rolling counter in byte 0 bits 6-7
  for (uint8_t i = 0; i < 8; i++)
  {
    data[i] = VOLVO_P2G3_42406C_DATA[i];
  }
  data[0] = (uint8_t)((VOLVO_P2G3_42406C_DATA[0] & 0x3F) | (volvoP2G3Counter42406C << 6)); // [KM -][REA S60R #47: repeat-drop on b0 - kept; bench: block not needed on the P3]
  sendVolvoSaabFrame(VOLVO_P2G3_42406C_ID, true, data); // b1-b7 as the gen 3 table note (layout only on the P3)
  volvoP2G3Counter42406C = (volvoP2G3Counter42406C + 1) & 0x03;

  // block 2 - 0x00C0402A: steady bytes from the S60 log
  sendVolvoSaabFrame(VOLVO_P2G3_C0402A_ID, true, VOLVO_P2G3_C0402A_DATA); // [KM -][REA S60R: b3 mon, b0 bits 5-6 nr][bench: not needed]

  // block 3 - 0x0062401E engine torque / pedal: LOCK INPUT (held at the values
  // the lock request was measured with, see volvoGen4PutTorque). Byte 4 bit 4 = brake
  // switch (ECM copy): set only with Follow Brake on and the brake pressed
  // (V11.00.8 - our frame replaces the car's, so this is the only way the unit
  // sees the pedal; Follow Brake off keeps it clear to achieve the lock).
  data[0] = 0x00; // [KM -] b0[7:2] no signal [REA S60R]; b0[1:0] set by volvoGen4PutTorque
  data[1] = 0x00; // [KM -] torque low byte, set by volvoGen4PutTorque
  data[2] = 0x42; // S60 log: 0x43/0x44 with bit 5 toggling once a second - not read by the DEM [KM -][REA S60R: no signal]
  data[3] = 0xEE; // S60 log: moves 1-253, meaning unknown - not read by the DEM [KM -][REA S60R: no signal]
  data[4] = 0xE8; // bit 4 = brake switch (0 = off) [KM -][LOG][bench; REA S60R: bit 4 is NOT in its signal table - no OEM code]
  if (brakeForHaldex())
  {
    data[4] = (uint8_t)(data[4] | 0x10); // brake pressed (Follow Brake)
  }
  data[5] = 0x00; // [KM -] 2nd torque low byte, set by volvoGen4PutTorque
  data[6] = 0x64; // [KM -][REA S60R s0A mon bits 2-3 (= 1)]; b6[1:0] pedal set by volvoGen4PutTorque
  data[7] = 0x00; // [KM -] pedal low byte, set by volvoGen4PutTorque
  volvoGen4PutTorque(data);
  sendVolvoSaabFrame(VOLVO_G4_TORQUE_ID, true, data);

  // block 4 - 0x0080401E engine rpm in bytes 2-3: LOCK INPUT (pump on / off)
  data[0] = 0x1E; // 1E and 06 every other send (500k S60 log) [KM -][REA S60R: no signal]
  if (volvoP2G3Toggle)
  {
    data[0] = 0x06;
  }
  data[1] = 0x03; // [KM -][REA S60R: no signal]
  data[2] = (uint8_t)(0x80 | ((engineRpm >> 8) & 0x1F)); // bit 7 always set (log) [KM -][REA S60R s07 rpm bits 12-8 (bits 5-7 no signal)]
  data[3] = (uint8_t)(engineRpm & 0xFF);                 // [KM -][REA S60R s07 rpm bits 7-0, 1 rpm/bit][bench: < ~300 = pump off; no OEM code for the P3 gate]
  data[4] = 0x00; // [KM -][REA S60R: no signal]
  data[5] = 0x19; // [KM -][REA S60R: no signal]
  data[6] = 0x72; // bit 3 = brake switch (bench: cuts lock to 0 while moving) [KM -][REA S60R s03 ctl brake vote; s08 / s04 mon bits 4-7]
  if (brakeForHaldex())
  {
    data[6] = (uint8_t)(data[6] | 0x08); // brake pressed (Follow Brake), as the torque frame above
  }
  data[7] = 0x00; // [KM -][REA S60R: no signal]
  sendVolvoSaabFrame(VOLVO_G4_ENGINE_ID, true, data);

  // block 5 - 0x00224024: captured bytes, byte 0 bit 2 flips every send
  // [KM -][REA S60R: only b6 bit 2 (s00) read; b0 toggle no signal][bench: block not needed]
  for (uint8_t i = 0; i < 8; i++)
  {
    data[i] = VOLVO_P2G3_224024_DATA[i];
  }
  if (volvoP2G3Toggle)
  {
    data[0] = (uint8_t)(VOLVO_P2G3_224024_DATA[0] & ~(1 << 2));
  }
  else
  {
    data[0] = (uint8_t)(VOLVO_P2G3_224024_DATA[0] | (1 << 2));
  }
  sendVolvoSaabFrame(VOLVO_P2G3_224024_ID, true, data);

  // block 6 - 0x00E24026: captured bytes
  sendVolvoSaabFrame(VOLVO_P2G3_E24026_ID, true, VOLVO_P2G3_E24026_DATA); // [KM -][REA S60R: b4 bit 5 (s02) only][bench: not needed]

  // blocks 7 / 8 - 0x10E24000 and 0x11220028 every 50 ms
  volvoGen4Slow++;
  if (volvoGen4Slow >= 5)
  {
    volvoGen4Slow = 0;
    sendVolvoSaabFrame(VOLVO_P2G3_10E24000_ID, true, VOLVO_P2G3_10E24000_DATA); // [KM -][REA S60R: mon only][bench: not needed]
    sendVolvoSaabFrame(VOLVO_P2G3_11220028_ID, true, VOLVO_P2G3_11220028_DATA); // [KM -][REA S60R: not read][bench: not needed]
  }
}

void VolvoGen4_frames100()
{
  uint8_t data[8];

  // block 9 - 0x10A2407C page 1, network heartbeat: bytes 6-7 swap to their exact opposite each send
  if (frameEditEnabled(FE_GEN_VOLVO_GEN4, VOLVO_G4_BLOCK_NETWORK))
  {
    data[0] = 0x01; // page 1 [KM -][bench: block needed (heartbeat); no OEM code for the P3]
    data[1] = 0x1F; // [KM -][REA S60R #48: bit 4 read by the network thread (layout only)]
    data[2] = 0xB8; // [KM -][REA S60R #48: b2-b5 read by the network thread]
    data[3] = 0xFA; // [KM -][REA S60R #48]
    data[4] = 0xC2; // [KM -][REA S60R #48]
    data[5] = 0x7A; // [KM -][REA S60R #48]
    data[6] = 0xFE; // FE F5, then 01 0A on the next send [KM -][REA S60R: read on no path found][LOG]
    data[7] = 0xF5; // [KM -][as byte 6]
    if (volvoHeartbeatFlip)
    {
      data[6] = 0x01;
      data[7] = 0x0A;
    }
    volvoHeartbeatFlip = !volvoHeartbeatFlip;
    sendVolvoSaabFrame(VOLVO_G4_NETWORK_ID, true, data);
  }

  // block 10 - 0x11420006: steady bytes from the S60 log
  sendVolvoSaabFrame(VOLVO_P2G3_11420006_ID, true, VOLVO_P2G3_11420006_DATA); // [KM -][REA S60R: not read][bench: not needed]

  // block 11 - 0x10A2407C page 0x14 (configuration) once a second: stops fault 0x0015 / limp
  volvoGen4Config++;
  if (volvoGen4Config >= 10)
  {
    volvoGen4Config = 0;
    if (frameEditEnabled(FE_GEN_VOLVO_GEN4, VOLVO_G4_BLOCK_CONFIG))
    {
      sendVolvoSaabFrame(VOLVO_G4_NETWORK_ID, true, VOLVO_G4_CONFIG_PAGE_DATA); // [KM -][bench: b7 0x59 stops 0x0015; bytes: see the table note]
    }
  }
}

// ---- Volvo Gen5 SPC ----
static const uint8_t VOLVO_SPC_ZERO_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // starting value for the unknown frames [KM -][REA: COM update bits clear -> 39 of the unit's 40 plain signals are never taken]

// --- Volvo Gen5 "SPC" 31380867 (generation 53, 500 kbit/s assumed, 11-bit) ---
// Added V11.00.0 from the unit's OEM code (spec_ppc_volvo_spc_bmw.md, Volvo part).
// Haldex replies on VOLVO_SPC_HALDEX_ID (0x126), decoded in parseCANHdx.
//
// The lock request: 0x041 bytes 6-7, signed 16-bit, high byte first, taken only with byte 5 bit 2 (update
// bit) set. V12.00.5 (RE ch29 §5.3): below full scale (< 0x0C96) it is a DIRECT torque set-point - the unit
// switches its own demand off and uses our value; 0x0C96 hands control back to its own strategy (never sent).
// (The older "ceiling on the unit's own demand" reading was wrong.)
// 500 kbit/s confirmed (FlexCAN CTRL 0x005A0047). No checksum or counter is checked on anything it receives.
//
// V12.00.5 (RE ch29 §6, full-system emulation): the unit range-checks 25 inputs and cuts its own output when
// one is missing. 0x501 (partial-network bits) + one wheel-speed frame (0x086 or 0x071) are the minimum for the
// lock; the monitor frames below (update bits + valid qualifiers) are needed for a fault-free unit. They are now
// always sent with that content. The frames ch29 did not name (0x231 / 0x281 / 0x285 / 0x57E / 0x57F / 0x587)
// stay all-zero placeholders under VOLVO_SPC_SEND_PLACEHOLDERS.
// V11 TODO (bench): rates below are guesses (0x0xx 10 ms, 0x1xx/0x2xx 20 ms,
// 0x5xx 100 ms); confirm content + rates from a log of a car with this unit.
// No brake / handbrake bit is known in these frames, so none is sent.

// VOLVO_SPC_ZERO_DATA (starting value for the unknown frames): top of this file.
//
// 2026-11-27 (lockpath_ppc_spc.md + lockfix_ppc_spc_frames.md §4, MODELLED from the unit's code - never benched):
// with every frame all-zero the unit gave 0 % at any request, for three reasons: engine speed 0 (0x066), usage mode 0
// (0x056) and an own demand of 0 for our ceiling to cap. The frames below open every gate: at standstill the unit's
// own demand is 50 % of the drive torque in 0x200, so 7000 there (and in 0x050) gives an own demand of 21729, above
// the 20000 capacity - the 0x041 ceiling then sets the lock over the whole 0..100 % range. Bits not listed are 0;
// no counter or CRC is checked on anything the unit receives.
static const uint8_t VOLVO_SPC_04A_DATA[8] = {0xE4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // pedal: b0.7 update bit, (b0 & 0x7F) << 8 | b1 = 0x6400 -> 200 (>> 7). Must not be 0 - a standstill latch (FUN_0002c572) switches the actuator off once torque is present
static const uint8_t VOLVO_SPC_050_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x1B, 0x58}; // b4.7 update bit, b6:b7 = 7000 (port 41); equal to 0x200 keeps the cd68 difference term 0
static const uint8_t VOLVO_SPC_056_DATA[8] = {0x00, 0x0D, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00}; // b4.0 group update bit, b1[3:0] = 13 usage mode "driving" (actuator enable FUN_000214cc). NEVER 0..2 after 13: that shuts the strategy down until power-off
static const uint8_t VOLVO_SPC_066_DATA[8] = {0x00, 0x00, 0x00, 0x03, 0xE8, 0x00, 0x09, 0x00}; // b6.3 group update bit, (b3 & 0x7F) << 8 | b4 = 1000 rpm (capacity releases above ~802, holds to ~401); V12.00.5: b6.0 = 1 (signal vid 43, event 24 - RE ch29 §6)
static const uint8_t VOLVO_SPC_200_DATA[8] = {0x1B, 0x58, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00}; // V12.00.5: b6 = 0x30 = b6[7:5] = 1 (vid 49, valid 1..7, event 10 - RE ch29 §6) + b6.4 group update bit, b0:b1 = 7000 drive torque (port 45) -> own demand 21729 at standstill. Keep 6500..12000 (below 6445 the top of the range flattens, above ~12095 an intermediate overflows)
// V12.00.5 (RE ch29 §6): monitor frames - update bits + valid qualifiers, signal values 0. Needed for a fault-free unit.
static const uint8_t VOLVO_SPC_131_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00}; // b5.6 update (validity only)
static const uint8_t VOLVO_SPC_155_DATA[8] = {0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00}; // b0.7 + b2.7 update - event 19
static const uint8_t VOLVO_SPC_158_DATA[8] = {0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00}; // b2.7 update - event 18
static const uint8_t VOLVO_SPC_161_DATA[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x80, 0x00}; // b6.7 update, b5[1:0] = 3 qualifier of the s16 on b2:b3 - event 20
static const uint8_t VOLVO_SPC_165_DATA[8] = {0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // b0.7 update - event 13
static const uint8_t VOLVO_SPC_171_DATA[8] = {0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00}; // b3.2 update - event 15
static const uint8_t VOLVO_SPC_211_DATA[8] = {0x80, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00}; // b0.7 update, b2[7:6] = 1 (valid 1..3), b0:b1 value stays 0 - events 21/22
static const uint8_t VOLVO_SPC_235_DATA[8] = {0x01, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // car configuration page 1, config 4 = "OK" - no update bit, taken every frame. Any OTHER b1 on page 1 (0xFF too) is written to EEPROM as "not configured"; never send page 2

void VolvoSpc_frames10()
{
  uint8_t data[8];

  // lock request 0-100 % (0 while a lock gate holds lock off, the sweep position while Learn runs).
  // The value is a torque CEILING on the unit's own demand: ceiling = floor(v x 1024 / 2639) x 16 (ba34).
  // 0 (and 1) = standby (system state 5: clutch open, pump off - RE ch29 §5.4, the normal "off"); 0 % sends 1.
  // V12.00.5: below 0x0C96 the value is the unit's DIRECT set-point (ch29 §5.3, lever sweep 10/25/50/100 % exact). 100 % = 0x0C95 (3221) -> 19984, the highest value
  // below the ">= full" branch: 0x0C96 (3222) releases the ceiling - never send it.
  const uint8_t lockPercent = lockRequestPercent();
  uint32_t lockRequestValue = ((uint32_t)VOLVO_SPC_REQUEST_FULL * lockPercent + 50) / 100; // round to nearest
  if (lockRequestValue == 0)
  {
    lockRequestValue = 1; // state 3 = open (0 does the same)
  }

  // 0x041 - clutch torque ceiling. REA (v_com_041.txt): one COM signal (12) in this frame, DLC must be 8.
  data[0] = 0x00; // no signal (only signal 12 is mapped in 0x041) [KM -][REA v_com_041: not read]
  data[1] = 0x00; // no signal [KM -][REA: not read]
  data[2] = 0x00; // no signal [KM -][REA: not read]
  data[3] = 0x00; // no signal [KM -][REA: not read]
  data[4] = 0x00; // no signal [KM -][REA: not read]
  data[5] = 0x04; // bit 2 = COM update bit of signal 12: without it the unit never takes bytes 6-7 (REA #35) [KM -][REA sigref 9 mask 0xA190[1] = 0x04]
  data[6] = (uint8_t)((lockRequestValue >> 8) & 0xFF); // signal 12 high byte (s16 Motorola; the unit uses |value|) [KM -][REA #35/#38-#40: -> Ram40000F42 -> port 46; ceiling, engage = |v| x 1024 / 0xA4F x 16, cap at CAL_c5fc]
  data[7] = (uint8_t)(lockRequestValue & 0xFF);        // signal 12 low byte [KM -][REA #35: b6 << 8 | b7]
  sendVolvoSaabFrame(VOLVO_SPC_REQUEST_ID, false, data);

  // The lock-path frames (lockfix_ppc_spc_frames §4) - always sent, they gate the lock
  sendVolvoSaabFrame(VOLVO_SPC_04A_ID, false, VOLVO_SPC_04A_DATA); // pedal 200 (not 0)
  sendVolvoSaabFrame(VOLVO_SPC_050_ID, false, VOLVO_SPC_050_DATA); // torque 7000
  sendVolvoSaabFrame(VOLVO_SPC_056_ID, false, VOLVO_SPC_056_DATA); // usage mode 13
  sendVolvoSaabFrame(VOLVO_SPC_066_ID, false, VOLVO_SPC_066_DATA); // 1000 rpm

  // V12.00.5 (RE ch29 §6): wheel speeds 0x086 / 0x071 - REQUIRED (one of them) for the lock, events 0-7.
  // 15-bit speeds [INF 0.01 km/h, max 32000]: A = b0[6:0]:b1, B = b4[7:0]:b5[7:1]; b0.7 = update bit;
  // b3 = 0x0A = qualifier A (b3[1:0]) and B (b3[3:2]) = 2 (valid 2..3). Which wheels sit in which frame is not
  // known, so all four get the same value: the car's speed if a speed source exists, else 0 (stationary).
  const uint16_t spcSpeed = (uint16_t)((uint32_t)receivedVehicleSpeed * 100 > 32000 ? 32000 : (uint32_t)receivedVehicleSpeed * 100);
  memset(data, 0, 8);
  data[0] = (uint8_t)(0x80 | ((spcSpeed >> 8) & 0x7F)); // b0.7 update + speed A bits 14-8
  data[1] = (uint8_t)(spcSpeed & 0xFF);                 // speed A bits 7-0
  data[3] = 0x0A;                                        // qualifiers A / B = 2
  data[4] = (uint8_t)((spcSpeed >> 7) & 0xFF);          // speed B bits 14-7 (b4[7:1] = 14-8, b4.0 = 7)
  data[5] = (uint8_t)((spcSpeed & 0x7F) << 1);          // speed B bits 6-0 in b5[7:1]
  sendVolvoSaabFrame(VOLVO_SPC_086_ID, false, data);
  sendVolvoSaabFrame(VOLVO_SPC_071_ID, false, data);    // same layout, the other wheel pair

  // 0x076: b2.7 update, b1[3:2] = 1 (signal 32, valid 1..3), b1.1 = 1 while stationary (standstill offset learning,
  // ch29 §5.5 - the old "never set b1.1" was wrong) - events 16/17
  memset(data, 0, 8);
  data[1] = (uint8_t)(0x04 | (spcSpeed == 0 ? 0x02 : 0x00));
  data[2] = 0x80;
  sendVolvoSaabFrame(VOLVO_SPC_076_ID, false, data);

  // 0x081: b7.0 update, b1[3:2] = 3 (qualifier of the signed signal on b2/b3, which stays 0) - event 23
  memset(data, 0, 8);
  data[1] = 0x0C;
  data[7] = 0x01;
  sendVolvoSaabFrame(VOLVO_SPC_081_ID, false, data);
}

void VolvoSpc_frames20()
{
  sendVolvoSaabFrame(VOLVO_SPC_200_ID, false, VOLVO_SPC_200_DATA); // drive torque 7000 - the unit's own demand (lock path)
  sendVolvoSaabFrame(VOLVO_SPC_235_ID, false, VOLVO_SPC_235_DATA); // configuration page 1, config 4 (from boot - checked in the first 1500 cycles)
  // V12.00.5 monitor frames (RE ch29 §6) - always sent
  sendVolvoSaabFrame(VOLVO_SPC_131_ID, false, VOLVO_SPC_131_DATA);
  sendVolvoSaabFrame(VOLVO_SPC_155_ID, false, VOLVO_SPC_155_DATA);
  sendVolvoSaabFrame(VOLVO_SPC_158_ID, false, VOLVO_SPC_158_DATA);
  sendVolvoSaabFrame(VOLVO_SPC_161_ID, false, VOLVO_SPC_161_DATA);
  sendVolvoSaabFrame(VOLVO_SPC_165_ID, false, VOLVO_SPC_165_DATA);
  sendVolvoSaabFrame(VOLVO_SPC_171_ID, false, VOLVO_SPC_171_DATA);
  sendVolvoSaabFrame(VOLVO_SPC_211_ID, false, VOLVO_SPC_211_DATA);
  if (VOLVO_SPC_SEND_PLACEHOLDERS)
  {
    sendVolvoSaabFrame(VOLVO_SPC_231_ID, false, VOLVO_SPC_ZERO_DATA); // starting value, content unknown
    sendVolvoSaabFrame(VOLVO_SPC_281_ID, false, VOLVO_SPC_ZERO_DATA); // starting value, content unknown
    sendVolvoSaabFrame(VOLVO_SPC_285_ID, false, VOLVO_SPC_ZERO_DATA); // starting value, content unknown
  }
}

void VolvoSpc_frames100()
{
  uint8_t data[8];

  // 0x501 - network management. The unit's CanNm listens to 0x500-0x53F (its own frame is 0x51E).
  // V12.00.5 (RE ch29 §5.1): any NM frame keeps CanNm awake, but the unit runs partial networking - without the
  // PNI bit and its three PNC requests, ComM times out 450 ms after wake and 0x126 stops. REQUIRED.
  data[0] = 0x01; // sender node number (ours - matches the ID 0x500 + 1)
  data[1] = 0x40; // control bit vector: bit 6 = PNI (partial-network information present)
  data[2] = 0x00; // user data
  data[3] = 0x38; // PN request bits 3-5 = the unit's three PNCs (its filter mask 0x38)
  data[4] = 0x00; // user data
  data[5] = 0x00; // user data
  data[6] = 0x00; // user data
  data[7] = 0x00; // user data
  sendVolvoSaabFrame(VOLVO_SPC_NM_ID, false, data);

  if (VOLVO_SPC_SEND_PLACEHOLDERS)
  {
    sendVolvoSaabFrame(VOLVO_SPC_57E_ID, false, VOLVO_SPC_ZERO_DATA); // starting value, content unknown
    sendVolvoSaabFrame(VOLVO_SPC_57F_ID, false, VOLVO_SPC_ZERO_DATA); // starting value, content unknown
    sendVolvoSaabFrame(VOLVO_SPC_587_ID, false, VOLVO_SPC_ZERO_DATA); // MUST stay zero: no update bit, b0 = 3..7 starts a factory (EOL) test mode
  }
}
