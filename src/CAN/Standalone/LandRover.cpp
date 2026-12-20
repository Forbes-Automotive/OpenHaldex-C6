// Land Rover standalone frames: Freelander 2 / Evoque Gen4 (46)
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// --- Land Rover Gen4 Haldex: Freelander 2 + Evoque (generation 46, 500 kbit/s, 11-bit) -------------
// V11.00.13, UNTESTED (no car log, no bench unit): from the unit's own firmware - FL2 BH52-4C045-AC and Evoque
// BJ32-4C045-AC (leaf_trace/audit_landrover.md, which overrules trackG_landrover.md). One generation for both:
// we never identify the controller, we send the UNION of both receive sets (each unit ignores the other's IDs;
// where both read the same ID the bytes satisfy both layouts - conflicts noted per byte) and decode whichever
// feedback arrives (0x310 FL2 / 0x301 Evoque, parseCANHdx).
// Lock request = the DSC / ABS "direct torque request" (ABS request field 4), the normal path the car uses - NOT the
// UDS DID 0xFD00 end-of-line override (ESP/Defs.h LR_* has the whole chain + every gate). T = lock % x 1500 / 100.
// Periods: not known (audit #17) - every frame 20 ms, the CCF pages 0x400 / 0x405 100 ms [GUESS - bench].
// Standalone engine rpm only while lock is asked for (as the Kuga), so in FWD the base demand is off.
// Each frame is its own frame-edit block (FE_GEN_LANDROVER_GEN4, bit = "block n" below).
static uint8_t lrTick = 0;   // 20 ms ticks for the 100 ms CCF frames
static uint8_t lrPage = 0;   // 0x400 page index / 0x405 page toggle
static const uint8_t LR_400_PAGES[4] = {0x01, 0x02, 0x09, 0x13}; // 0x400 pages the unit decodes [REA trackG / audit #42]

// lock % -> field-4 torque T. 0 % = T 0 (F257E = 0 -> clutch open through the normal path); 100 % = 1500
// (F15A0 = 24000 = the unit's cap F1548). Never above 0x0FFF: the unit's << 4 is 16-bit (audit #29a).
static uint16_t lrTorqueForPercent(uint8_t lockPercent)
{
  if (lockPercent > 100)
  {
    lockPercent = 100;
  }
  uint32_t t = ((uint32_t)lockPercent * LR_REQUEST_FULL + 50) / 100;
  if (t > LR_REQUEST_MAX)
  {
    t = LR_REQUEST_MAX;
  }
  return (uint16_t)t;
}

static void lrSend(uint32_t id, const uint8_t *data)
{
  twai_message_t f = {};
  f.identifier = id;
  f.extd = 0;
  f.data_length_code = 8; // every LR RX object is DLC 8 [REA audit_landrover #5]
  for (uint8_t i = 0; i < 8; i++)
  {
    f.data[i] = data[i];
  }
  standaloneTx(f);
}

void LandRover_frames20()
{
  const uint8_t lockPercent = lockRequestPercent();
  const bool lockAsked = lockPercent > 0;
  const uint16_t T = lrTorqueForPercent(lockPercent);
  const uint8_t tHi = (uint8_t)((T >> 8) & 0x1F);
  const uint8_t tLo = (uint8_t)(T & 0xFF);
  uint8_t d[8];

  // OEM: whenever the car's own DSC / ABS asks to open or ramp down (field 1 / 2) its lock request frames go
  // through untouched - the car's release always wins. Which field to look at follows the feedback seen
  // (FL2 0x20A b6, Evoque 0x2B5 b1); both while it is not known yet.
  bool carRelease = false;
  if (!isStandalone)
  {
    const uint8_t fl2Field = lrCar20AValid ? (uint8_t)((lrCar20A[6] >> 5) & 0x07) : 0;
    const uint8_t evqField = lrCar2B5Valid ? (uint8_t)((lrCar2B5[1] >> 2) & 0x07) : 0;
    if (lrFeedbackLayout != LR_LAYOUT_EVQ && (fl2Field == 1 || fl2Field == 2))
    {
      carRelease = true;
    }
    if (lrFeedbackLayout != LR_LAYOUT_FL2 && (evqField == 1 || evqField == 2))
    {
      carRelease = true;
    }
  }
  // Request field we send: 4 = direct torque T; Follow ABS (our ABS input says braking) = 1 = zero torque, open.
  const uint8_t field = absBrakingForHaldex() ? 1 : 4; // [REA audit_landrover #29 / E6: 1 open, 2 ramp, 3 full, 4 direct]

  // block 0 - 0x20A: THE LOCK REQUEST for both units.
  const bool car20A = !isStandalone && lrCar20AValid;
  if (car20A)
  {
    memcpy(d, lrCar20A, 8); // OEM: the car's frame is the base - only the lock request bits below change
  }
  else
  {
    d[0] = 0x00; // [KM -] [REA #40: FL2 b0 bit 1 (sig 0x16) read by nothing; EVQ: not read]
    d[1] = 0x00; // [KM -] [REA #40: FL2 b1 bits 6-7 DID only, b1 bit 4 read by nothing; EVQ: not read]
    d[2] = 0x37; // (also set below) qualifier 3 + EVQ dynamics nibble
    d[3] = 0xFF; // [KM -] [REA E5: EVQ b2[3:0]:b3 = dynamics (FL2 0x155 b6:b7 role F15A6 = raw x 10474/15999 - 1340): 0x7FF = 0; FL2: not read]
    d[4] = 0x00; // (set below)
    d[5] = 0x00;
    d[6] = 0x00; // field 0 = no request until set below
    d[7] = 0x00;
  }
  if (!carRelease)
  {
    d[2] = car20A ? (uint8_t)((d[2] & 0x8F) | 0x30)                      // OEM: car's b2 bit 7 + EVQ dynamics nibble kept
                  : 0x37; // [KM -] [REA #29: FL2 b2 bits 4-6 = 3 = field-4 qualifier (2 or 3 accepted); EVQ E9: b2 bits 4-5 quality != 0; b2[3:0] = EVQ dynamics high nibble 7]
    d[4] = (uint8_t)((car20A ? (d[4] & 0xE0) : 0x00) | tHi); // [KM -] [REA E6: EVQ torque T b4[4:0]; b4 bits 5-6 = EVQ sig 0x05 (FL2's sig 0x05 is DID only) -> 0 / OEM the car's; FL2: not read]
    d[5] = tLo;                                              // [KM -] [REA E6: EVQ torque T b5 = bits 7-0; FL2: not read]
    d[6] = (uint8_t)((field << 5) | (field == 4 ? tHi : 0)); // [KM -] [REA #29: FL2 b6 bits 5-7 = request field (4 -> F157B 1, F158C 2), b6[4:0] = T bits 12-8 (<< 4 -> F15A0)]
    d[7] = (field == 4) ? tLo : 0x00;                        // [KM -] [REA #29/#57: FL2 T bits 7-0 (DID D953 = raw T); EVQ: not read]
  }
  lrSend(LR_REQUEST_20A_ID, d);

  // block 1 - 0x2B5: FL2 wheel speeds 1-2; Evoque ABS request field (lock request).
  const bool car2B5 = !isStandalone && lrCar2B5Valid;
  if (car2B5)
  {
    memcpy(d, lrCar2B5, 8); // OEM: the car's wheel speeds / quality untouched
  }
  else
  {
    d[0] = 0x0C; // V12.00.5: was 0x04 - FL2 wheel quality, else fault level 2 + substituted values [RE ch27/28 §4.2 V12.00.5] [KM -] [REA #20: FL2 b0 bits 2-3 quality (sig 0x31) != 0; b0[1:0]:b1 (sig 0x13) read by nothing; EVQ b0 bit 0 (sig 0x18) role INF -> 0]
    d[1] = 0x00; // set below [KM -] [REA E6: EVQ b1 bits 2-4 request field; b1 bit 7 (sig 0x2F) role INF -> 0; FL2: not read]
    d[2] = 0xC0; // V12.00.5: was 0x40 [RE ch27/28 §4.2 V12.00.5] [KM -] [REA #20: FL2 b2 bits 6-7 quality (sig 0x2F) != 0; bits 4-5 (sig 0x14) read by nothing; EVQ: not read]
    d[3] = 0x00; // [KM -] [REA E5: EVQ wheel speed A b3[6:0] = 0 (standstill); FL2: not read]
    d[4] = 0x00; // [KM -] [REA #19: FL2 wheel speed 2 b4[6:0]; EVQ speed A low byte = 0]
    d[5] = 0x00; // [KM -] [REA #19: FL2 speed 2 low byte; EVQ speed B b5[6:0] = 0]
    d[6] = 0x00; // [KM -] [REA #19: FL2 wheel speed 1 b6[6:0]; EVQ speed B low byte = 0]
    d[7] = 0x1B; // V12.00.5: was 0x09 - Evoque qualities 0x33 / 0x35 == 3 (else fault level 3); FL2 wheel 1 reads 0.27 km/h, harmless [RE ch27/28 §4.2 V12.00.5]
  }
  if (!carRelease && (!car2B5 || lrFeedbackLayout != LR_LAYOUT_FL2)) // FL2: the car's 0x2B5 untouched (#4)
  {
    d[1] = (uint8_t)((d[1] & 0xE3) | (field << 2)); // [KM -] [REA E6: EVQ b1 bits 2-4 = request field (4 = direct torque); FL2 never reads b1 (#40 sig 0x13)]
  }
  lrSend(LR_REQUEST_2B5_ID, d);

  // block 2 - 0x250: FL2 wheel speeds 3-4; Evoque field-4 qualifier (lock request).
  const bool car250 = !isStandalone && lrCar250Valid;
  if (car250)
  {
    memcpy(d, lrCar250, 8); // OEM: the car's wheel speeds / quality untouched
  }
  else
  {
    d[0] = 0x00; // set below
    d[1] = 0x00; // [KM -] [REA: not read by either (EVQ b1 bit 6 = an update bit, never read - #41)]
    d[2] = 0x60; // V12.00.5: was 0x20 - FL2 wheel 3/4 quality [RE ch27/28 §4.2 V12.00.5]
    d[3] = 0x00; // [KM -] [REA: not read]
    d[4] = 0x00; // [KM -] [REA #19 / E5: FL2 wheel speed 4 b4[6:0] = 0; CONFLICT: EVQ b4[1:0]:b5 dynamics (FL2 0x155 b2:b3 role) raw 0 = its minimum - [GUESS - bench] (its zero ~0x200 would read as 5 km/h on FL2 wheel 4)]
    d[5] = 0x00; // [KM -] [REA #19: FL2 speed 4 low byte; EVQ dynamics low byte]
    d[6] = 0x80; // [KM -] [REA E9: EVQ b6 bits 6-7 quality = 2 != 0; FL2 wheel speed 3 b6[6:0] = 0 (bit 7 is outside its 15 bits)]
    d[7] = 0x00; // [KM -] [REA #19: FL2 speed 3 low byte; EVQ: not read]
  }
  // 2026-11-27 (lockpath_landrover #4): on an FL2 b0 bits 0-1 are the car's wheel-speed 3/4 quality, so the car's
  // copy is only touched when the unit is not an FL2 (an invalid flag must reach the unit).
  if (!carRelease && (!car250 || lrFeedbackLayout != LR_LAYOUT_FL2) && (d[0] & 0x07) != 2 && (d[0] & 0x07) != 3)
  {
    d[0] = (uint8_t)((d[0] & 0xF8) | 0x03); // [KM -] [REA E6: EVQ b0 bits 0-2 in {2,3} = field-4 qualifier; FL2 #20: b0 bits 0-1 quality != 0 - both met by 3. OEM: a car value already 2 / 3 is kept]
  }
  lrSend(LR_REQUEST_250_ID, d);

  // Engine rpm: standalone 800 while lock is asked for, 0 otherwise; OEM (block turned on by hand) the car's,
  // raised to 800 while lock is asked for (2026-11-27: engine off = rpm 0 = below the ~401 rpm enable, no lock,
  // Learn included). With the blocks off (default) CAN/Chassis.cpp applyOemRpmSubstitute() does the same on the car's frame.
  // V12.00.5 (RE ch27 §0.4 / ch28 §4.3): standalone keeps 800 rpm at 0 % too - T = 0 still opens the clutch, and
  // engagement drops from 1.6 s (rpm ramp from 0) to 20 ms.
  uint16_t rpm = isStandalone ? LR_RPM_RUNNING : receivedVehicleRpm;
  if (!isStandalone && lockAsked && rpm < LR_RPM_RUNNING)
  {
    rpm = LR_RPM_RUNNING;
  }

  // block 3 - 0x12A (FL2): rpm gate + engine torque
  d[0] = 0x00;                              // [KM -] [REA #24: b0 bit 2 -> F1554 = 0 (no mode 1 / 2); b0 bit 3 = update bit, not read]
  d[1] = 0x00;                              // [KM -] [REA: not read]
  d[2] = 0x00;                              // [KM -] [REA: not read (b2 bit 6 = update bit, #41)]
  d[3] = 0x00;                              // [KM -] [REA: not read]
  d[4] = 0x07;                              // [KM -] [REA #23: b4[3:0]:b5 engine torque, 0x7FF = 0 Nm (offset 2047) -> F156E]
  d[5] = 0xFF;                              // [KM -] [REA #23: torque low byte]
  d[6] = (uint8_t)(0x20 | ((rpm >> 8) & 0x1F)); // [KM -] [REA #24: b6 bits 5-6 quality = 1 != 0; #21/#22: rpm b6[4:0] - F1564 = raw x 6.7 > 2688 (~401 rpm) = base-demand gate]
  d[7] = (uint8_t)(rpm & 0xFF);             // [KM -] [REA #21: rpm low byte, 1 rpm/bit (DID F40C)]
  lrSend(LR_FL2_ENGINE_ID, d);

  // block 4 - 0x100 (EVQ): rpm gate
  d[0] = 0x00;                              // [KM -] [REA E5: b0 bit 4 -> F1554 = 0]
  d[1] = 0x00;                              // [KM -] [REA: not read]
  d[2] = 0x40;                              // [KM -] [REA E9: b2 bits 6-7 quality = 1 != 0]
  d[3] = 0x00;                              // [KM -] [REA: not read]
  d[4] = (uint8_t)((rpm >> 8) & 0x1F);      // [KM -] [REA E5: rpm b4[4:0]:b5, same 2688 / 1344 gate (cal 0x638E)]
  d[5] = (uint8_t)(rpm & 0xFF);             // [KM -] [REA E5: rpm low byte]
  d[6] = 0x00;                              // [KM -] [REA: not read]
  d[7] = 0x00;                              // [KM -] [REA: not read]
  lrSend(LR_EVQ_ENGINE_ID, d);

  // blocks 5 / 6 - 0x125 (FL2) and 0x115 (EVQ), same layout: torque 0, pedal 0, quality valid
  d[0] = 0x00;                              // [KM -] [REA: not read]
  d[1] = 0x00;                              // [KM -] [REA #26: b1 = factor for the 'E'-variant torque path (x 0x143 term = 0)]
  d[2] = 0x00;                              // [KM -] [REA #25: pedal b2[1:0]:b3, 0.1 %/bit -> F157D = 0]
  d[3] = 0x00;                              // [KM -] [REA #25: pedal low byte]
  d[4] = 0xF7;                              // V12.00.5: was 0x47 - FL2 sig 0x02 quality; torque b4[3:0] = 7 kept [RE ch27/28 §4.2 V12.00.5]
  d[5] = 0xFF;                              // [KM -] [REA #23: torque 0x7FF = 0 Nm -> F1592]
  d[6] = 0x20;                              // [KM -] [REA #26: b6 bits 5-6 quality = 1 != 0]
  d[7] = 0x00;                              // [KM -] [REA: not read]
  lrSend(LR_FL2_TORQUE_ID, d);
  lrSend(LR_EVQ_TORQUE_ID, d);              // [REA E5: 0x115 = 0x125 bit for bit (sigs 0x01 / 0x02 / 0x1C / 0x1D / 0x2D / 0x2E)]

  // block 7 - 0x116 (EVQ): second torque path, neutral
  d[0] = 0x00;                              // [KM -] [REA: not read]
  d[1] = 0x00;                              // [KM -] [REA: not read]
  d[2] = 0x02;                              // [KM -] [REA E5 sig 0x0A: b2[1:0]:b3 (FL2 0x143 role, raw - 512) = 0x200 = 0]
  d[3] = 0x00;                              // [KM -] [REA: low byte of 0x200]
  d[4] = 0x00;                              // [KM -] [REA: not read]
  d[5] = 0x00;                              // [KM -] [REA: not read]
  d[6] = 0x07;                              // [KM -] [REA E5 sig 0x0B: b6[3:0]:b7 (FL2 0x12A torque role, offset 2047) = 0x7FF = 0]
  d[7] = 0xFF;                              // [KM -] [REA: low byte of 0x7FF]
  lrSend(LR_EVQ_116_ID, d);

  // block 8 - 0x143 (both)
  d[0] = 0x00;                              // [KM -] [REA: not read]
  d[1] = 0x00;                              // [KM -] [REA: not read]
  d[2] = 0x02;                              // [KM -] [REA #26: FL2 b2[1:0]:b3 = 0x200 -> (raw - 512) = 0; EVQ: not read]
  d[3] = 0x0C;                              // V12.00.5: was 0x00 - Evoque sig 0x09 quality (bits 2-3); bit 7 stays 0 = inhibit clear (REQUIRED) [RE ch27/28 §4.2 V12.00.5]
  d[4] = 0x00;                              // [KM -] [REA E5: EVQ b4 = low byte of the 0x315-role field]
  d[5] = 0x00;                              // [KM -] [REA: not read]
  d[6] = 0x00;                              // [KM -] [REA: not read]
  d[7] = 0x00;                              // [KM -] [REA: not read]
  lrSend(LR_143_ID, d);

  // block 9 - 0x150 (both)
  d[0] = 0x00;                              // [KM -] [REA #30: FL2 b0 bit 0 F158F = 0 (no mode 2), b0 bit 4 DID only]
  d[1] = 0x00;                              // [KM -] [REA #30: FL2 b1 bit 2 F1588 = 0, b1 bit 7 nothing; EVQ b1 bits 7/5/3 + b1[1:0]:b2 roles INF -> 0]
  d[2] = 0x00;                              // [KM -] [REA: EVQ low byte of the b1[1:0]:b2 field]
  d[3] = 0x00;                              // [KM -] [REA E5: EVQ b3 bit 7 F158F = 0; wheel speed 3 b3[6:0] = 0]
  d[4] = 0x00;                              // [KM -] [REA E5: EVQ speed 3 low byte]
  d[5] = 0x7B;                              // V12.00.5: was 0x09 - Evoque qualities 0x37 / 0x39 / 0x16 [RE ch27/28 §4.2 V12.00.5]
  d[6] = 0x00;                              // [KM -] [REA E5: EVQ wheel speed 4 b6[6:0] = 0]
  d[7] = 0x00;                              // [KM -] [REA E5: EVQ speed 4 low byte]
  lrSend(LR_150_ID, d);

  // block 10 - 0x155 (FL2): dynamics at zero, quality valid
  d[0] = 0x00;                              // [KM -] [REA: not read]
  d[1] = 0x00;                              // [KM -] [REA: not read]
  d[2] = 0x02;                              // [KM -] [REA #27: b2[1:0]:b3 -> F1596 = raw x 17920/2000 - 4582: 0x200 = +5.5 ~ 0]
  d[3] = 0x00;                              // [KM -] [REA: low byte of 0x200]
  d[4] = 0x00;                              // [KM -] [REA #40: b4[3:0]:b5 (sig 0x38) DID only]
  d[5] = 0x00;                              // [KM -] [REA #40: DID only]
  d[6] = 0xF7;                              // V12.00.5: was 0x57 - FL2 sigs 0x37 / 0x12 quality; b6[3:0]:b7 = 0x7FF = 0 kept [RE ch27/28 §4.2 V12.00.5]
  d[7] = 0xFF;                              // [KM -] [REA #27: low byte of 0x7FF]
  lrSend(LR_FL2_DYN_ID, d);

  // blocks 11 / 12 - power mode, 0x160 (FL2) and 0x101 (EVQ)
  d[0] = 0x00;                              // [KM -] [REA #33: FL2 b0 bit 6 = 0 -> F15A2 = 0 (0x405 temperature table off) [GUESS - bench: what F15A2 drives]; EVQ: not read]
  d[1] = 0x0F;                              // V12.00.5: was 0x03 - bits 0-3 = power mode valid (bits 2-3 are read after all); bit 4 stays 0 (else 14400 cap) [RE ch27/28 §4.2 V12.00.5]
  d[2] = 0x00;                              // [KM -] [REA: not read]
  d[3] = 0x00;                              // [KM -] [REA: not read]
  d[4] = 0x00;                              // [KM -] [REA: not read]
  d[5] = 0x1C;                              // [KM -] [REA #31: b5[6:2] = 7 = power mode; monitors run in 6 / 7 [GUESS - bench: 7 = running is INF]]
  d[6] = 0x00;                              // [KM -] [REA: not read]
  d[7] = 0x00;                              // [KM -] [REA: not read]
  lrSend(LR_FL2_POWER_ID, d);
  lrSend(LR_EVQ_POWER_ID, d);               // [REA E5: 0x101 b1[1:0] = 3, b5[6:2] = power mode - same bits]

  // block 13 - 0x083 terrain / drive mode (both): 0 -> F1547 = 1
  d[0] = 0x00;                              // [KM -] [REA: FL2 not read; EVQ b0[3:0]:b1 (sig 0x2B) / b0 bits 4-5 (sig 0x2C) role INF -> 0]
  d[1] = 0x00;                              // [KM -] [REA: EVQ low byte of sig 0x2B]
  d[2] = 0x00;                              // [KM -] [REA: not read]
  d[3] = 0x00;                              // [KM -] [REA: not read]
  d[4] = 0x00;                              // [KM -] [REA: not read]
  d[5] = 0x00;                              // [KM -] [REA #32 / E5: FL2 b5 bits 0-2, EVQ b5 bits 5-7 = 0 -> F1547 = 0 + 1 (cap target 24000)]
  d[6] = 0x00;                              // [KM -] [REA: not read]
  d[7] = 0x00;                              // [KM -] [REA: not read]
  lrSend(LR_TERRAIN_ID, d);

  // blocks 14 / 15 / 18 / 19 / 20 / 21 - all-zero frames (each zero byte = the safe value, see the comment)
  memset(d, 0, 8);
  d[0] = 0x60;                  // V12.00.5: was 0 - FL2 sig 0x09 quality (b0 bits 5-6, not DID-only) [RE ch27/28 §4.2 V12.00.5]
  lrSend(LR_FL2_315_ID, d);     // [KM -] [REA #34: b3[1:0]:b4 x 25 -> F157C = 0]
  d[0] = 0x00;
  lrSend(LR_FL2_INHIBIT_ID, d); // [KM -] [REA #35: b7 bit 3 = 0 -> F158E = 0 - REQUIRED: set = no base demand + monitors held]
  lrSend(LR_EVQ_34F_ID, d);     // [KM -] [REA E5: b7 bits 1-3 mode request = 0]
  lrSend(LR_EVQ_369_ID, d);     // [KM -] [REA E6/E7: b5[3:0] = 0 - NOT 6 / 10 (ramp request that beats the lock request), 0xC, 3; b0 bit 6 = 0]
  lrSend(LR_EVQ_496_ID, d);     // [KM -] [REA trackG: b2 bit 6 only, role INF -> 0]
  lrSend(LR_094_ID, d);         // [KM -] [REA #28: FL2 b6:b7 -> F155E = 0 (sign b0 bit 6); EVQ b6:b7 / b3:b4 = 0, sign b5 bit 5]

  // block 16 - 0x39B (FL2) and block 17 - 0x3EE (both)
  d[6] = 0x00;                  // [KM -] [REA #36: b6:b7 -> F1578 = (raw - 1) x 256 / 10, F1532 = raw != 0: 1 = "0, valid" [GUESS - bench: meaning]]
  d[7] = 0x01;
  lrSend(LR_FL2_39B_ID, d);
  memset(d, 0, 8);
  d[1] = 0x00;                  // [KM -] [REA #37: FL2 b1 bit 7 = 0 (F15A3, no mode 4), b1 bits 3-5 = 0 (mode request)]
  d[2] = 0x30;                  // V12.00.5: Evoque sig 0x1F quality [RE ch27/28 §4.2 V12.00.5]
  d[5] = 0x00;                  // [KM -] [REA E5: EVQ b5:b6 = FL2 0x39B role -> 1 as above [GUESS - bench]; EVQ b4 bit 5 / b2 bits 4-5 role INF -> 0]
  d[6] = 0x01;
  lrSend(LR_3EE_ID, d);

  // blocks 22 / 23 - CCF 0x400 / 0x405 every 100 ms (alive needed once rpm != 0 - FUN_029f24, #42)
  if (++lrTick >= 5)
  {
    lrTick = 0;
    memset(d, 0, 8);
    d[0] = LR_400_PAGES[lrPage & 0x03]; // [KM -] [REA #42: b0 = mux page 1 / 2 / 9 / 0x13 -> FUN_02f53c..; page content not traced - zeros [GUESS - bench]]
    lrSend(LR_CCF_400_ID, d);
    memset(d, 0, 8);
    // V12.00.5 (RE ch27 §2.1 / ch28 §4.1): page 1 is MANDATORY - without it the FL2 opens for good 4.5 s after
    // power-up and the Evoque ~7 s, with no DTC. Rotation 1 / 2 / 5; page 1 alternates b6:b7 = 0x05E3 (FL2, cal 0x5ABA)
    // and 0x6120 (Evoque, cal 0x5B56) - each unit ignores the other's value and latches on its own.
    const uint8_t ccfStep = (uint8_t)(lrPage % 6);
    if (ccfStep == 0 || ccfStep == 3)
    {
      d[0] = 0x01;                                // page 1
      d[6] = (ccfStep == 0) ? 0x05 : 0x61;        // FL2 0x05E3 / Evoque 0x6120
      d[7] = (ccfStep == 0) ? 0xE3 : 0x20;
    }
    else if (ccfStep == 2 || ccfStep == 5)
    {
      d[0] = 0x05;              // [KM -] [REA #38: page 5]
      d[6] = 0x08;              // [KM -] [REA #38: b6:b7 big-endian -> F1582 = (v x 1024 + 3141) / 6283: 0x08C6 = 2246 -> 366 = the unit's own default radius]
      d[7] = 0xC6;
    }
    else
    {
      d[0] = 0x02;              // [KM -] [REA #39: page 2]
      d[2] = 0xFF;              // [KM -] [REA #39: b2 - 40 -> F1536; 0xFF = no value -> cal 0x6100 = 30 (the unit's own default)]
      // b4 x 1000 / 4 -> FUN_02f536 (#39): 0 [GUESS - bench: content not traced]
    }
    lrSend(LR_CCF_405_ID, d);
    lrPage = (uint8_t)((lrPage + 1) % 12); // 12 = common multiple of the 0x400 (4) and 0x405 (6) rotations
  }
}
