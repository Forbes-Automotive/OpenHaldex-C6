// Ford standalone frames: Focus RS (42), Kuga Mk1 (45)
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// =============================================================================
// Gen42 (Ford Focus RS / CGEA1.2 PT-CAN) Standalone Frames
// =============================================================================
// Simulates the minimum Ford vehicle PT-CAN traffic required to keep the Haldex
// AWD module (TCCM) operational and to modulate clutch engagement.
//
// Engagement control (dual signal):
//   1. FORD_GEN42_WHEEL_SPEEDS_ID (0x4B0) — Four wheel speeds sent by ABS/ESC.
//      Front wheels are inflated above rear by a lock-target-proportional delta.
//      Encoding: raw=0x2710 (10 000) = 0 km/h; (raw − 10 000) / 100 km/h.
//      At 100 % lock target the front delta reaches ~1 000 counts (~10 km/h
//      simulated slip), requesting maximum engagement. [WHEEL_SPEEDS]
//   2. FORD_GEN42_DRIVE_MODE_ID (0x190) D3 — drive-mode byte from GWM/PCM.
//      0x60 = power/demand (engagement requested), 0x20 = idle/off.
//      The Haldex is proactive/predictive and engages before wheel slip occurs.
//      [PROVISIONAL_0x190]
//
// Bus usage: all frames transmitted on CAN_BUS_1 (vehicle PT-CAN → Haldex).
// Haldex responds with FORD_GEN42_AWD_STATUS_ID (0x260) on CAN_BUS_0:
//   AwdLck_Tq_Actl D0:D1 b15|12 = actual clutch torque (1 Nm/LSB).
//   [Information4x4_CG1] — parsed later in parseCANChs (deferred).
// =============================================================================

void Gen42_frames10()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // FORD_GEN42_WHEEL_SPEEDS_ID 0x4B0 (Bus1, 10 ms) — ABS/ESC wheel speeds.
  // FL / FR / RL / RR, each 16-bit big-endian. Encoding: (raw − 10 000) / 100 km/h.
  // Raw=0x2710 (10 000) = 0 km/h standing reference.
  // Inflate front wheels above rear to request proportional AWD engagement.
  // lockTarget is refreshed every 100 ms by the frames100 dispatcher.
  // At 0 % lock: all four wheels at 0x2710 (balanced, no engagement requested).
  // At 100 % lock: front +~1 000 counts (~10 km/h simulated slip). [WHEEL_SPEEDS]
  {
    const uint8_t spdAdj = getLockTargetAdjustedValue(0xFA, false);
    const uint16_t frontDelta = (uint16_t)spdAdj * 4U; // 0 to ~1 000 counts
    const uint16_t frontSpd = 0x2710U + frontDelta;    // FL / FR speed word
    const uint16_t rearSpd = 0x2710U;                   // RL / RR at reference
    frame.identifier = FORD_GEN42_WHEEL_SPEEDS_ID;
    frame.data_length_code = 8;
    frame.data[0] = (uint8_t)(frontSpd >> 8);    // FL high byte
    frame.data[1] = (uint8_t)(frontSpd & 0xFFU); // FL low byte
    frame.data[2] = (uint8_t)(frontSpd >> 8);    // FR high byte
    frame.data[3] = (uint8_t)(frontSpd & 0xFFU); // FR low byte
    frame.data[4] = (uint8_t)(rearSpd >> 8);     // RL high byte
    frame.data[5] = (uint8_t)(rearSpd & 0xFFU);  // RL low byte
    frame.data[6] = (uint8_t)(rearSpd >> 8);     // RR high byte
    frame.data[7] = (uint8_t)(rearSpd & 0xFFU);  // RR low byte
    standaloneTx(frame);
  }

  // FORD_GEN42_TORQUE_FLAGS_ID 0x200 (Bus1, 10 ms) — PCM torque and flags.
  // D0:D1 = PrplWhlTot_Tq_Actl (4 Nm/LSB, offset −131072 Nm, Motorola b7|16).
  // D2:D3 = PrplWhlTot_Tq_LimMn (minimum propulsion torque limit).
  // D4:D5 = PrplWhlTot_Tq_Rq    (requested propulsion torque).
  // D6 b6:b7 = BrkOnOffSwtch_D_Actl, D7 b0:b6 = ACCompressorDisp (%). [TorqueDataEngFlags]
  frame.identifier = FORD_GEN42_TORQUE_FLAGS_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x28U + getLockTargetAdjustedValue(0xD7, false); // Tq_Actl high byte: 0x28→0xFF (proportional to lockTarget)
  frame.data[1] = 0xE0;                                                // Tq_Actl low byte (static)
  frame.data[2] = 0x27U + getLockTargetAdjustedValue(0xD8, false); // Tq_LimMn high byte: 0x27→0xFF
  frame.data[3] = 0x10;                                                // Tq_LimMn low byte (static)
  frame.data[4] = 0x27U + getLockTargetAdjustedValue(0xD8, false); // Tq_Rq high byte: 0x27→0xFF
  frame.data[5] = 0x10;                                                // Tq_Rq low byte (static)
  frame.data[6] = 0x88;
  frame.data[7] = 0x00; // flags / AC displacement
  standaloneTx(frame);

  // FORD_GEN42_ENG_SPD_THROTTLE_ID 0x201 (Bus1, 10 ms) — PCM engine/vehicle speed.
  // D0:D1 = EngAout_N_Actl (2 rpm/LSB, Motorola b7|13).
  // D2:D3 = Veh_V_ActlEng (0.01 kph/LSB, vehicle speed from engine estimate).
  // D4:D5 = ApedPos_Pc_ActlArb (0.1 %/LSB, arbitrated accelerator position).
  // D6 b4:b5 = ApedPosPcActl_D_Qf, D6 b2 = Autostart_B_Stat. [EngVehicleSpThrottle_CG1]
  frame.identifier = FORD_GEN42_ENG_SPD_THROTTLE_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;
  frame.data[1] = 0x00; // EngAout_N = 0 rpm
  frame.data[2] = 0x40;
  frame.data[3] = 0x00; // Veh_V_ActlEng = 0 kph
  frame.data[4] = 0x00;
  frame.data[5] = 0x00; // ApedPos = 0 %
  frame.data[6] = 0x00;
  frame.data[7] = 0x80; // quality flags / static
  standaloneTx(frame);

  // FORD_GEN42_POWERTRAIN_DATA6_ID 0x205 (Bus1, 10 ms) — PCM fuel/torque model data.
  // D4:D5 = provisional fuel-related word (rapidly varying in logs, not a tank sensor).
  // D6 = provisional fuel-related byte. [PowertrainData_6 / PROVISIONAL_0x205]
  frame.identifier = FORD_GEN42_POWERTRAIN_DATA6_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x02;
  frame.data[1] = 0x8B;
  frame.data[2] = 0x01;
  frame.data[3] = 0xFF;
  frame.data[4] = 0x02;
  frame.data[5] = 0x18; // provisional fuel-related word
  frame.data[6] = 0x01;
  frame.data[7] = 0xFF;
  standaloneTx(frame);

  // FORD_GEN42_TRANS_GEAR_DATA2_ID 0x231 (Bus1, 10 ms) — TCM torque/gear status.
  // byte[0]        = MtrGen1AoutTqRq_No_Cs  (8-bit checksum).  Fixed at 0x01.
  // byte[1] b7:b4  = MtrGen1AoutTqRq_No_Cnt (4-bit counter). Fixed at 0x5.
  // Both are frozen because the Focus RS has a MANUAL gearbox — the TCM payload
  // never changes, so the Ford CGEA No_Cnt counter never increments.
  // byte[1] b3:b0 / byte[2-5] = MtrGen1Aout_Tq_Rq (b53|14, 0.1 Nm/LSB, −800 Nm).
  // byte[6] = TrnMil_D_Rq / EngExhBrkTq_Pc_Rq. DLC=7. [TransGearData_2]
  // Log-verified payload: 01 52 64 00 01 00 80
  frame.identifier = FORD_GEN42_TRANS_GEAR_DATA2_ID;
  frame.data_length_code = 7;
  frame.data[0] = 0x01;
  frame.data[1] = 0x52; // No_Cs=0x01; No_Cnt=5 | 0x02
  frame.data[2] = 0x64;
  frame.data[3] = 0x00; // MtrGen1Aout_Tq_Rq
  frame.data[4] = 0x01;
  frame.data[5] = 0x00;                                                          // TrnMsgTxt_D_Rq / static
  frame.data[6] = 0x80U | (0x1FU + getLockTargetAdjustedValue(0x20, false)); // MtrGen1Aout_Tq_Rq upper 6 bits: 0x1F (0 Nm) → 0x3F (~+813 Nm)
  standaloneTx(frame);

  // FORD_GEN42_BODY_INFO4_ID 0x240 (Bus1, 10 ms) — BCM body information (2-byte variant).
  // DBC superset (8 B) includes EngOff_T_Actl (seconds), AmbTempImpr (0.25 °C/LSB, −128 °C).
  // Focus RS logs consistently show only 2 bytes: 0x00 0x40. [Body_Information_4_CG1]
  frame.identifier = FORD_GEN42_BODY_INFO4_ID;
  frame.data_length_code = 2;
  frame.data[0] = 0x00;
  frame.data[1] = 0x40;
  standaloneTx(frame);
}

void Gen42_frames20()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // FORD_GEN42_ACCEL_BRAKE_STATUS_ID 0x080 (Bus1, 20 ms) — PCM accel/brake status.
  // D0:D1 = AccelPedal_Pc (10-bit Motorola b6|10, 0.1 %/LSB): D0[6:5]=raw[9:8], D1[7:0]=raw[7:0].
  //         Scaled 0–100 % proportional to lockTarget. D0[2:0]=0x7 constant, BrakePedal_D=0.
  // D2:D3 = static 0x7530.  D4:D5 = static 0x0130.
  // D7 = 8-bit rolling counter (shared with 0x20F D8 and 0x211 D8).
  // DBC signals: AccelPedal_Pc b6|10 (0.1 %/LSB Motorola), BrakePedal_D b4|2. DLC=7. [ACCEL_BRAKE_STATUS]
  frame.identifier = FORD_GEN42_ACCEL_BRAKE_STATUS_ID;
  frame.data_length_code = 7;
  {
    const uint16_t rawPedal = (uint16_t)getLockTargetAdjustedValue(0xFA, false) * 4U; // 0–1000 = 0–100.0 %
    frame.data[0] = 0x07U | (uint8_t)(((rawPedal >> 8) & 0x03U) << 5);                    // AccelPedal[9:8]; BrakePedal=0; bit2:0=0x7
    frame.data[1] = (uint8_t)(rawPedal & 0xFFU);                                          // AccelPedal[7:0]
  }
  frame.data[2] = 0x75;
  frame.data[3] = 0x30; // D3:D4 = 0x7530 (constant)
  frame.data[4] = 0x01;
  frame.data[5] = 0x30;               // D5:D6 = 0x0130 (constant)
  frame.data[6] = gen42MainCounter; // D7 = 8-bit rolling counter
  standaloneTx(frame);

  // FORD_GEN42_ENGINE_DATA_ID 0x090 (Bus1, 20 ms) — PCM engine speed data.
  // D1 high nibble = 4-bit rolling counter 0x0-0xF (D1 = (counter << 4) | 0x07).
  // DBC signal: EngAout_N_Actl b35|13 (2 rpm/LSB, Motorola). D7:D8 = 0x07D0 (constant). [ENGINE_DATA]
  frame.identifier = FORD_GEN42_ENGINE_DATA_ID;
  frame.data_length_code = 8;
  frame.data[0] = (uint8_t)((gen42Frame090Nibble << 4) | 0x07U); // D1: 4-bit counter | 0x07
  frame.data[1] = 0x05;                                       // D2 (constant)
  frame.data[2] = 0x57;                                       // D3 (constant — EngAout_N upper bits)
  frame.data[3] = 0x07;                                       // D4 (constant)
  {
    const uint16_t V_rpm = 400U + (uint16_t)getLockTargetAdjustedValue(0xFA, false) * 10U; // 400–2900 → 800–5800 RPM
    frame.data[4] = (uint8_t)(0xC0U | ((V_rpm >> 8) & 0x1FU));                                 // D5: upper 5 bits of V; flags 0b110 preserved
    frame.data[5] = (uint8_t)(V_rpm & 0xFFU);                                                  // D6: lower 8 bits of V
  }
  frame.data[6] = 0x07;
  frame.data[7] = 0xD0; // D7:D8 = 0x07D0 (constant)
  standaloneTx(frame);

  // FORD_GEN42_BRAKE_DATA_ID 0x20F (Bus1, 20 ms) — ABS provisional brake data.
  // D1:D2 = 0x7530 (constant). D3:D4 = 0x2710 (wheel speed reference, constant).
  // D5 = 0x40 (constant). D6 = gen42Frame20FD6 (+0x10 per frame, mod 256).
  // D7 = 0xC8 − D6 (complement; D6 + D7 always = 0xC8 = 200 decimal).
  // D8 = shared 8-bit rolling counter (same as 0x080 D7 and 0x211 D8).
  // D2:D3 = provisional brake pressure: 0x0FB0 observed at full brake.
  frame.identifier = FORD_GEN42_BRAKE_DATA_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x75;
  frame.data[1] = 0x30; // D1:D2 = 0x7530 (constant)
  frame.data[2] = 0x27;
  frame.data[3] = 0x10;                            // D3:D4 = 0x2710 (constant)
  frame.data[4] = 0x40;                            // D5 (constant)
  frame.data[5] = gen42Frame20FD6;                    // D6: +0x10 per frame, mod 256
  frame.data[6] = (uint8_t)(0xC8U - gen42Frame20FD6); // D7: complement (D6 + D7 = 0xC8)
  frame.data[7] = gen42MainCounter;              // D8: shared 8-bit rolling counter
  standaloneTx(frame);

  // FORD_GEN42_DESIRED_TORQ_BRK_ID 0x211 (Bus1, 20 ms) — ABS desired torque/brake.
  // D0:D1 = PrplWhlTot_Tq_RqMx (4 Nm/LSB, offset −131072 Nm, Motorola b7|16).
  // D2:D3 b23|12 = RearDiffLck_Tq_RqMx (rear diff lock max torque request, Nm).
  // D3 b3 = AbsActv_B_Actl (ABS active flag). D4:D5 = static 0x4848.
  // D5:D6 b47|10 = VehLongOvrGnd_A_Est (0.035 m/s², offset −17.9 m/s²).
  // D8 = shared 8-bit rolling counter. [DesiredTorqBrk_CG1]
  frame.identifier = FORD_GEN42_DESIRED_TORQ_BRK_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0xFF;
  frame.data[1] = 0xFE;                                        // PrplWhlTot_Tq_RqMx
  frame.data[2] = getLockTargetAdjustedValue(0xFF, false); // RearDiffLck_Tq_RqMx upper 8 bits: 0→255 Nm (proportional to lockTarget)
  frame.data[3] = 0x00;                                        // RearDiffLck_Tq_RqMx lower 4 bits = 0; AbsActv_B_Actl = 0
  frame.data[4] = 0x48;
  frame.data[5] = 0x48;               // VehLongOvrGnd_A_Est (static)
  frame.data[6] = 0x00;               // constant
  frame.data[7] = gen42MainCounter; // D8: shared 8-bit rolling counter
  standaloneTx(frame);

  // FORD_GEN42_DRIVE_MODE_ID 0x190 (Bus1, 20 ms) — GWM/PCM drive mode status.
  // D3 = drive-mode byte: 0x60 when engagement is requested, 0x20 at idle/off.
  //      This is the primary proactive signal — Haldex engages BEFORE slip occurs.
  // D2 = 0x51 (engine speed proxy, ~1000 rpm idle; varies with throttle in logs).
  // D6 = 4-bit nibble counter 0x00-0x0F (gen42Frame190Counter).
  // D7:D8 = provisional steering angle word (0x8000 = 0°, per guide). [PROVISIONAL_0x190]
  {
    const uint8_t driveMode = (haldexLearnActive ? (haldexLearnCF > 0) : (lockTarget > 0.0f)) ? 0x60U : 0x20U; // Learn sweeps its own request
    frame.identifier = FORD_GEN42_DRIVE_MODE_ID;
    frame.data_length_code = 8;
    frame.data[0] = 0x00;                      // D1 (constant)
    frame.data[1] = 0x51;                      // D2: engine speed proxy (~1000 rpm idle)
    frame.data[2] = driveMode;                // D3: drive-mode (0x20=idle, 0x60=demand)
    frame.data[3] = 0x80;                      // D4 (constant)
    frame.data[4] = 0x04;                      // D5 (constant — drive-engaged status)
    frame.data[5] = gen42Frame190Counter & 0x0FU; // D6: 4-bit nibble counter 0x00-0x0F
    frame.data[6] = 0x00;                      // D7 (constant)
    frame.data[7] = 0x3C;                      // D8 (constant)
    standaloneTx(frame);
  }

  // Advance counters after all 20 ms frames are sent.
  gen42MainCounter++;                                            // free-running 8-bit (0x080/0x20F/0x211 shared)
  gen42Frame090Nibble = (uint8_t)((gen42Frame090Nibble + 1U) & 0x0FU);   // 4-bit 0-15
  gen42Frame20FD6 = (uint8_t)((gen42Frame20FD6 + 0x10U) & 0xFFU);        // +0x10, mod 256
  gen42Frame190Counter = (uint8_t)((gen42Frame190Counter + 1U) & 0x0FU); // 4-bit 0-15
}

void Gen42_frames100()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // FORD_GEN42_WARN_STATUS_ID 0x212 (Bus1, 100 ms) — IPC/ABS warning status.
  // Provisional: D3/D5 interact for DSC/TCS warning; D4 b5=brake warn, D4 b3=ABS warn.
  // Log-verified payload: F8 00 38 80 15 00 00 00 [PROVISIONAL_0x212]
  frame.identifier = FORD_GEN42_WARN_STATUS_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0xF8;
  frame.data[1] = 0x00; // D1: status byte, D2 (zero)
  frame.data[2] = 0x38;
  frame.data[3] = 0x80; // D3: DSC/TCS candidate, D4: brake/ABS candidates
  frame.data[4] = 0x15;
  frame.data[5] = 0x00; // D5: TCS candidate
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  standaloneTx(frame);

  // FORD_GEN42_COUNTER_275_ID 0x275 (Bus1, 100 ms) — unknown rolling counter frame.
  // D1 steps +0x20 per 100 ms cycle: 0x80, 0xA0, 0xC0, 0xE0, 0x00, 0x20, 0x40, 0x60, (wrap).
  // Not matched in available DBCs. DLC=3.
  frame.identifier = FORD_GEN42_COUNTER_275_ID;
  frame.data_length_code = 3;
  frame.data[0] = gen42Frame275Counter; // D1: rolling counter (+0x20 per frame)
  frame.data[1] = 0x00;              // D2 (constant)
  frame.data[2] = 0xFF;              // D3 (constant)
  standaloneTx(frame);

  gen42Frame275Counter = (uint8_t)((gen42Frame275Counter + 0x20U) & 0xFFU);
}

void Gen42_frames200()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // FORD_GEN42_UNKNOWN_270_ID 0x270 (Bus1, 200 ms) — unknown 200 ms heartbeat.
  // D1 = 0x81/0x82 (slow-varying in log); D2 = 0x01 constant. Not in available DBCs.
  // Log-verified most common payload: 81 01 00 00 00 00 00 00
  frame.identifier = FORD_GEN42_UNKNOWN_270_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x81;
  frame.data[1] = 0x01; // D1: status/counter, D2: 0x01
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  standaloneTx(frame);

  // FORD_GEN42_UNKNOWN_280_ID 0x280 (Bus1, 200 ms) — unknown 200 ms heartbeat.
  // D1:D2 = 0x00 0x00; D3 = 0xB0 (most common observed; varies slowly in log);
  // D4-D8 = 0x00. Not matched in available DBCs.
  // Log-verified most common payload: 00 00 B0 00 00 00 00 00
  frame.identifier = FORD_GEN42_UNKNOWN_280_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;
  frame.data[1] = 0x00;
  frame.data[2] = 0xB0;
  frame.data[3] = 0x00; // D3: 0xB0 most common; slowly varies
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  standaloneTx(frame);

  // FORD_GEN42_FOUR_BY_FOUR_SW_ID 0x460 (Bus1, 200 ms) — GWM 4WD switch status.
  // D1=0x00, D2=0x50 (AWD-auto / selector mode), D3-D8=0x00. [FourByFourSwitchData_FD1]
  // Log-verified payload: 00 50 00 00 00 00 00 00
  frame.identifier = FORD_GEN42_FOUR_BY_FOUR_SW_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;
  frame.data[1] = 0x50; // D2=0x50: AWD auto selector position
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  standaloneTx(frame);
}

void Gen42_frames1000()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // FORD_GEN42_PTRAIN_DATA1_ID 0x420 (Bus1, 1000 ms) — PCM powertrain data 1.
  // D1 alternates 0x62/0x63 each second.
  // D7:D8 cluster drive-mode pattern (from guide): Normal=0x10C4, Sport=0x11CC, Drift=0x12C4.
  // DBC signals: CluPdlPos_Pc_Meas D0:D1 (0.1 %/LSB), TrnTotLss_Tq_Est D3 (0.5 Nm/LSB),
  //              FuelAlcohol_Pc D7 (0.39 %/LSB). Launch Control Status: D7 b5 per guide.
  // [PowertrainData_1_CG1 / PROVISIONAL_0x420]
  {
    static uint8_t gen42Frame420Toggle = 0U;
    frame.identifier = FORD_GEN42_PTRAIN_DATA1_ID;
    frame.data_length_code = 8;
    frame.data[0] = (gen42Frame420Toggle & 1U) ? 0x63U : 0x62U; // D1 toggle
    frame.data[1] = 0x00;
    frame.data[2] = 0x00;
    frame.data[3] = 0x5D;
    frame.data[4] = 0x43; // TrnTotLss_Tq_Est / static
    frame.data[5] = 0x10;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    standaloneTx(frame);
    gen42Frame420Toggle++;
  }

  // FORD_GEN42_UNKNOWN_428_ID 0x428 (Bus1, 1000 ms) — provisional StrgWheel_PolicePkg.
  // Possible police-package steering wheel data (CGEA2011); not confirmed for Focus RS.
  // Static payload. DLC=4.
  frame.identifier = FORD_GEN42_UNKNOWN_428_ID;
  frame.data_length_code = 4;
  frame.data[0] = 0xFF;
  frame.data[1] = 0x7D;
  frame.data[2] = 0x6A;
  frame.data[3] = 0x31;
  standaloneTx(frame);

  // FORD_GEN42_CLUSTER_INFO_ID 0x430 (Bus1, 1000 ms) — IPC cluster information fragment.
  // DBC 8-byte superset includes OdometerMasterValue D2:D4 (km), DrvSlipCtlMde_D_Rq.
  // Focus RS logs show only DLC=2: 0xBC 0x12 (static). [Cluster_Information]
  frame.identifier = FORD_GEN42_CLUSTER_INFO_ID;
  frame.data_length_code = 2;
  frame.data[0] = 0xBC;
  frame.data[1] = 0x12;
  standaloneTx(frame);

  // FORD_GEN42_CLUSTER_INFO3_ID 0x433 (Bus1, 1000 ms) — IPC cluster information 3.
  // D0:D1 = FuelLvl_Pc_Dsply b7|10 (0.109 %/LSB, −5.22 % offset).
  // D4 b6 = HILL_DESC_SW (hill-descent switch). D7 b0:b3 = camera config bits.
  // Gear-state bitmask in D0-D3 per guide (gear selector position bits). [Cluster_Information_3_CG1]
  frame.identifier = FORD_GEN42_CLUSTER_INFO3_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;
  frame.data[1] = 0x01;
  frame.data[2] = 0x34;
  frame.data[3] = 0x01; // FuelLvl_Pc / gear state bits
  frame.data[4] = 0x00;
  frame.data[5] = 0x20; // HILL_DESC_SW, camera config
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  standaloneTx(frame);

  // FORD_GEN42_UNKNOWN_4F0_ID 0x4F0 (Bus1, 1000 ms) — unknown slow heartbeat.
  // Static content in all logs. Not matched in available DBCs. DLC=6.
  // Log-verified payload: 19 2C 22 50 23 45
  frame.identifier = FORD_GEN42_UNKNOWN_4F0_ID;
  frame.data_length_code = 6;
  frame.data[0] = 0x19;
  frame.data[1] = 0x2C;
  frame.data[2] = 0x22;
  frame.data[3] = 0x50;
  frame.data[4] = 0x23;
  frame.data[5] = 0x45;
  standaloneTx(frame);

  // FORD_GEN42_UNKNOWN_4F1_ID 0x4F1 (Bus1, 1000 ms) — unknown slow heartbeat.
  // Static content in all logs. Not matched in available DBCs.
  // Log-verified payload: 41 01 90 01 90 64 61 61
  frame.identifier = FORD_GEN42_UNKNOWN_4F1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x41;
  frame.data[1] = 0x01;
  frame.data[2] = 0x90;
  frame.data[3] = 0x01;
  frame.data[4] = 0x90;
  frame.data[5] = 0x64;
  frame.data[6] = 0x61;
  frame.data[7] = 0x61;
  standaloneTx(frame);

  // FORD_GEN42_VIN_ASCII_ID 0x4F3 (Bus1, 1000 ms) — static ASCII build-ID fragment.
  // Content is vehicle-specific (likely a build/part code). Varies between cars.
  // Log reference: "DAM42365" (44 41 4D 34 32 33 36 35).
  // Not matched in available DBCs.
  frame.identifier = FORD_GEN42_VIN_ASCII_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x44;
  frame.data[1] = 0x41; // 'D' 'A'
  frame.data[2] = 0x4D;
  frame.data[3] = 0x34; // 'M' '4'
  frame.data[4] = 0x32;
  frame.data[5] = 0x33; // '2' '3'
  frame.data[6] = 0x36;
  frame.data[7] = 0x35; // '6' '5'
  standaloneTx(frame);
}

// --- Ford Kuga Mk1 AWD module (generation 45, 500 kbit/s, 11-bit) -------------
// V11.00.9, from the 2026-11-18/19 bench (documents/FORD_KUGA_GEN4_BENCH_2026-11-18.md) and the
// unit's own firmware (8V41-4C045-AC, documents/haldex-binaries/leaf_trace/trackF_kuga_8v41.md).
// The frame set is exactly the unit's receive table; bytes / periods are a real 2007 Focus Mk2
// (Ford C1 = Kuga Mk1 platform) idling, tools/ford_kuga_kwp/c1_traces/parked.trc. The unit checks
// no checksum and no counter, but the counters are kept as the real car sends them.
// Lock (V11.00.11): the unit's OWN torque strategy, as in the car - no test channel. trackF
// "Strategy enable" / "Normal-path lock request": 0x201 rpm > ~401 enables the base demand, 0x201 b6 pedal
// > 5 enables the pump demand, 0x205 engine torque (w0 b0[4:0]:b1, w3 b6[4:0]:b7) drives the torque
// demand, and the ABS / ESP frame 0x211 b6 field 3 caps it at 8 x C (C = b2[3:0]:b3). The unit makes
// a pressure target from it, runs the pump from target - measured and closes the loop on the valve.
// We send the torque high and set C from the lock % - the same way the car's ESP limits the AWD torque.
// 0x260 b2[3:0]:b3 reports the clutch torque from the measured pressure in the same unit as C.
// [REA audit #13/#54/#61: 8V41 only, and +2 once the pressure-ready latch is set, full scale moves with oil
//  temperature (2438 at -40 C .. 2294 at 8 C .. 1958 at 120 C), 0x0FF = pressure-sensor fault; 9V4N = request echo]
// (V11.00.9 / 10 used the 0x6F1 test / EOL override instead: it skips the pump demand, so the pump sat
// on its standby floor - see FORD_KUGA_GEN4_BENCH_2026-11-18.md. 0x6F1 is now only released, once.)
// Standalone engine rpm is sent only while lock is asked for, so in FWD the pump stays off.
// Each frame is its own frame-edit block (FE_GEN_FORD_KUGA, bits in the comments).
// Per-byte map (V11.00.13 comment pass). [KM ..] = CAN database: Ford C1 has no KMatrix, so the Focus RS
// (focus_rs_understood_signals.dbc) / CGEA1.2 (ford_cgea1_2_ptcan_2011.dbc) / VehicleCAN.dbc name is given where
// the ID exists - "CGEA" = a later platform's layout, C1 unconfirmed. [REA ..] = the unit's own firmware:
// audit_ford_kuga.md (#n = claim ledger) overrules trackF (8V41) / trackH (9V4N). "copies n" = RX copy length.
// 0x080 (copies 6, U0121 group):
//   b0-1  0x2714 [KM RS ACCEL_BRAKE_STATUS.Accelerator_Pedal_Position 6|10 0.1 % / Brake_Pedal_Status 4|2 - overlap only]
//                [REA #25: 16-bit F1030 = raw x 28595/16000 - 17872 -> 0x2714 = ~0]
//   b2-b4 0x75 0x30 0x01 [KM -] [REA: no signal, not read]
//   b5    0x33   [KM -] [REA trackF sig 0x72: b5 bits 0-1, no reader]
//   b6    counter [KM -] [REA audit: not copied (copy length 6) - never reaches the unit]
// 0x090 (copies 8, U0121):
//   b0[7:4] counter [KM -] [REA: no signal, not read]
//   b0[3:0]:b1 0x704 [KM - (RS ENGINE_DATA.Engine_Speed 35|13 2 rpm does not fit these bytes)]
//                [REA #25: 12-bit F102C = raw x 28595/15999 - 3216 -> ~0]
//   b2-b3 0xD7 0x04 [KM -] [REA trackF: b2 bits 4-7 no reader (sig 0x6C), rest no signal]
//   b4[3:0]:b5 0x7E3 [KM -] [REA #25: 12-bit F105C = raw x 5120/2000 - 5120 -> ~48 = ~0]; b4[7:6] no reader (0x6D)
//   b6-b7 0x17 0xD0 [KM -] [REA trackF/H: no reader (8V41 0x6F/0x70, 9V4N 12-bit 0x73)]
// 0x211 (copies 7, U0121) - THE LOCK REQUEST, built in FordKuga_frames10:
//   b0-1  0xFFFE [KM CGEA DesiredTorqBrk_CG1.PrplWhlTot_Tq_RqMx 7|16 4 Nm -131072 (0xFFFE = no limit)] [REA: no signal, not read]
//   b2[7:4] 0x8  [KM -] [REA #79: bit 7 read by nothing (sig 0x5E); bits 6-4 no signal]
//   b2[3:0]:b3 C [KM - (CGEA RearDiffLck_Tq_RqMx 23|12 1 Nm sits at b2:b3[7:4] - differs)]
//                [REA #22: field 3 only, F103C = C<<3, demand F156C = unsigned min(F156C, 8 x C) @0x369EA;
//                 same unit as 0x260 b2[3:0]:b3; 9V4N: the ceiling can't fall faster than a ramp (trackH FUN_0315f4)]
//   b4    0x48   [KM -] [REA #24: bits 4 / 5 no reader (sigs 0x5F / 0x60)]
//   b5    0x48   [KM -] [REA #24: bit 0 no reader (sig 0x61) - yet on the bench b5.0 = 1 released the clutch, unexplained]
//   b6[2:1] field [KM - (CGEA bits 49/50 = AccBrkDeny/AccBrkDis - differs)] [REA #21/#36: 0 none, 1 open (F156C = 0),
//                 2 ramp-down, 3 ceiling = C; 9V4N same (trackH)]; other b6 bits no signal
//   b7    counter [KM -] [REA: not copied (copy length 7)]
// 0x231 (copies 7, U0100): all bytes [KM CGEA/VehicleCAN TransGearData_2 - C1 unconfirmed]
//                [REA trackF/H: b0[7:4] presence check only (8V41 sig 0x5A / 9V4N 0x5B); sigs 0x59/0x5B/0x5C no reader]
// 0x433 (copies 4, not presence-checked):
//   b0-b2 0x00 0x01 0x6A [KM - (CGEA Cluster_Information_3_CG1 = fuel level etc., differs)] [REA trackF: not decoded]
//   b3    0x8C   bit 0 = "handbrake" (Focus RS log) [KM -] [REA #26/#35: F103A -> mode 5 latch (8V41) / mode 4,
//                 alive-gated (9V4N): demand ramped to 0]; bit 1 [REA: 8V41 no reader; 9V4N F1399 thermal-limit
//                 ramp, 1 = down / 0 = up (trackH)] - we send 0
//   b4-b7 [KM -] [REA: not copied (copy length 4)]
// 0x4F0 (copies 6, U0100): all bytes [KM -]
//   b0 0x12 [REA: no signal]; b1 0x24 [REA 8V41: b1[2:0] presence only (sig 0x4C); 9V4N: b1[7:3] = 4 -> cal-set pick]
//   b2 0x12 [REA 9V4N: b2[3:0] = 2 -> (2,4) is no known combo -> cal set 0 = default, harmless (audit sibling table)]
//   b3-b5 0x2A 0x00 0x41 [REA: sigs 0x4D-0x52 no reader]
// 0x4F1 (copies 8, U0100): all bytes [KM -]
//   b0 0x41 [REA: b0[3:0] presence (sig 0x49); 9V4N: = 1 -> F139C = 1 -> cal set 0 (default)]
//   b1-b5 [REA: no signal]; b6-b7 0x5E 0x5E [REA: sigs 0x4A / 0x4B no reader]
static const uint8_t KUGA_080_DATA[7] = {0x27, 0x14, 0x75, 0x30, 0x01, 0x33, 0x00};       // b6 = counter
static const uint8_t KUGA_090_DATA[8] = {0x07, 0x04, 0xD7, 0x04, 0x07, 0xE3, 0x17, 0xD0}; // b0 bits 4-7 = counter
static const uint8_t KUGA_211_DATA[8] = {0xFF, 0xFE, 0x80, 0x00, 0x48, 0x48, 0x00, 0x00}; // b6 bits 1-2 ABS request, b7 = counter
static const uint8_t KUGA_231_DATA[7] = {0x01, 0x66, 0x64, 0x00, 0x01, 0x32, 0x80};
static const uint8_t KUGA_433_DATA[8] = {0x00, 0x01, 0x6A, 0x8C, 0x00, 0xD0, 0x00, 0x00}; // b3 bit 0 = handbrake
static const uint8_t KUGA_4F0_DATA[6] = {0x12, 0x24, 0x12, 0x2A, 0x00, 0x41};
static const uint8_t KUGA_4F1_DATA[8] = {0x41, 0x01, 0x95, 0x00, 0x00, 0x64, 0x5E, 0x5E};
static uint8_t kugaCounter8 = 0;      // 0x080 b6 / 0x211 b7 (the Focus counts them together)
static uint8_t kugaCounter090 = 0;    // 0x090 b0 high nibble
static uint8_t kugaTick = 0;          // 10 ms ticks for the 20 ms / 100 ms / 500 ms / 1000 ms frames
static uint16_t kugaSlowTick = 0;
static uint8_t kugaReleaseLeft = 3;   // V11.00.11: one-shot 0x6F1 release (00s) when our frames start - clears an

// The lock law, 2026-11-27 (lockfix_ford_kuga_lever.md §5, MODELLED - checked against the bench numbers it can be:
// 522 at 0 Nm, 3592-4512 at 20-32 Nm, full at 47 Nm, 12608 at 7000 Nm). Parked, the 8V41 drives the valve with the
// HIGHER of a closed-loop command (from min(demand, our ceiling C)) and an open-loop square-root map of the demand
// that C never limits - so with a fixed 7000 Nm every lock % from 1 to 100 gave the same ~12608 (lockpath FI-1).
// The engine torque (0x205 w0 = w3) is therefore the lever: T(%) = the smallest torque whose modelled feed-forward
// reaches 535 + (13089 - 535) x % / 100, and C(%) = demand / 8 + 1 so the pressure loop asks for the same demand
// (no preload floor at low %). Two torque bands are skipped on purpose - 101..339 and 623..1249 Nm: the unit's demand
// FALLS there (an overflow in its acceleration estimate). Never interpolate between entries. 0 % = 0x211 field 1 (§6).
static const uint16_t KUGA_TORQUE_NM[101] = {
    0, 4, 4, 4, 6, 6, 6, 8, 8, 8,
    8, 10, 10, 10, 12, 12, 12, 12, 14, 14,
    16, 16, 18, 18, 19, 20, 22, 23, 24, 26,
    27, 29, 31, 33, 35, 37, 38, 40, 42, 44,
    46, 48, 50, 52, 54, 57, 60, 62, 65, 68,
    70, 73, 76, 79, 81, 84, 88, 93, 97, 340,
    349, 359, 368, 378, 391, 405, 419, 432, 445, 459,
    473, 486, 500, 513, 527, 540, 554, 568, 581, 594,
    608, 622, 1269, 1296, 1323, 1350, 1377, 1404, 1431, 1459,
    1485, 1514, 1552, 1590, 1629, 1667, 1705, 1744, 1782, 1820,
    7000};
static const uint16_t KUGA_CEILING_C[101] = {
    0, 22, 22, 22, 31, 31, 31, 41, 41, 41,
    41, 50, 50, 50, 59, 59, 59, 59, 68, 68,
    78, 78, 92, 92, 97, 101, 111, 116, 121, 131,
    136, 146, 156, 166, 176, 186, 190, 200, 210, 220,
    229, 239, 249, 259, 268, 283, 297, 307, 321, 336,
    345, 359, 374, 388, 397, 411, 423, 440, 450, 463,
    475, 488, 501, 514, 532, 551, 570, 587, 605, 624,
    643, 661, 680, 697, 716, 734, 753, 772, 789, 807,
    826, 845, 863, 881, 899, 918, 936, 954, 973, 992,
    1009, 1029, 1055, 1081, 1107, 1133, 1159, 1185, 1211, 1237,
    1262};

// lock % -> ESP torque ceiling C (0x211 b2[3:0]:b3), min'd with the car's own field-3 ceiling in OEM.
// RE ch25 §6.1: on the 8V41 that min only limits the closed-loop part - from ~46 % parked the open loop (from our
// torque) governs, so the car's ceiling does not pull our lock down there; its field 1 / 2 release still does.
// On the 9V4N (min(demand, 8C), no open-loop path - ch26 §5) the car's ceiling always holds.
// 9V4N (V12.00.5): C = round(35 + 19.65 x %), 100 % = C 2000 (ch26 §6 / §8.1).
static uint16_t kugaCeilingForPercent(uint8_t lockPercent)
{
  if (lockPercent > 100)
  {
    lockPercent = 100;
  }
  uint16_t c = kugaVariant9V4N
                   ? (uint16_t)(KUGA_9V4N_C_ZERO + ((uint32_t)(KUGA_9V4N_C_FULL - KUGA_9V4N_C_ZERO) * lockPercent + 50) / 100)
                   : KUGA_CEILING_C[lockPercent];
  if (!isStandalone && kugaCarTorqueCeiling != 0xFFFF && kugaCarTorqueCeiling < c)
  {
    c = kugaCarTorqueCeiling;
  }
  return c;
}

// One-shot release of the unit's test channel (00 00 00 00 00 = its own control), 3 frames 100 ms
// apart when our frames start. Sent directly (not a frame-edit block): it must go out in both modes.
static void kugaReleaseTestChannel()
{
  if (kugaReleaseLeft == 0)
  {
    return;
  }
  twai_message_t f = {};
  f.identifier = FORD_KUGA_OVERRIDE_ID;
  f.extd = 0;
  f.data_length_code = 5; // b0-b4 = 00 [KM -] [REA #28: 8V41 b0 bits 0-1 = 0 -> F106F = 0 (normal), F1042 = 0, b0[5:2] = 0 no sub-mode;
                          //  9V4N #66: cmd b0[5:2] = 0 -> F13F2 = 0, and it auto-releases after ~100 cycles without 0x6F1 anyway]
  canSendQuiet(CAN_BUS_1, &f, 0);
  kugaReleaseLeft--;
}
                                      // override latched by V11.00.9 / 10 (or a tool); nothing is sent on 0x6F1 after that

static void kugaSend(uint32_t id, uint8_t dlc, const uint8_t *data)
{
  twai_message_t f = {};
  f.identifier = id;
  f.extd = 0;
  f.data_length_code = dlc;
  for (uint8_t i = 0; i < dlc; i++)
  {
    f.data[i] = data[i];
  }
  standaloneTx(f);
}

// V11.00.11: nothing on 0x6F1 any more. When our frames stop (Stock, controller off, generation
// change) the next start sends the one-shot release again. Called by standaloneFramesTask.
void FordKuga_releaseOverride()
{
  kugaReleaseLeft = 3;
}

void FordKuga_frames10()
{
  const uint8_t lockPercent = lockRequestPercent();
  const bool lockAsked = lockPercent > 0;
  uint8_t d[8];

  // block 3 - 0x201 engine: rpm b0-1 (base demand gate > ~401), pedal b6 (pump demand gate > 5).
  // The unit reads nothing else of this frame (RX signal table, trackF). Standalone: rpm + pedal only
  // while lock is asked for (FWD = pump off). OEM: the car's rpm and pedal, the pedal raised to
  // KUGA_PEDAL_ACTIVE while lock is asked for so the pump follows the demand foot-off too.
  uint16_t rpm = lockAsked ? KUGA_RPM_RUNNING : 0;
  uint8_t pedal = lockAsked ? KUGA_PEDAL_ACTIVE : 0;
  uint16_t speedRaw = 0;
  if (!isStandalone)
  {
    rpm = receivedVehicleRpm;
    if (lockAsked && rpm < KUGA_RPM_RUNNING)
    {
      // 2026-11-27 (lockpath_ford_kuga FI-3, Adam: units may be learned with ignition only): the car's rpm 0 with
      // the engine off keeps the unit's ~401 rpm gate F15FE shut - no lock, Learn included. While lock is asked
      // for, at least KUGA_RPM_RUNNING (the pump then runs with the engine off, as on the VAG generations).
      rpm = KUGA_RPM_RUNNING;
    }
    const float carPedal = receivedPedalValue * 2.0f; // 0.5 %/bit
    pedal = (uint8_t)constrain(carPedal, 0.0f, 250.0f);
    if (lockAsked && pedal < KUGA_PEDAL_ACTIVE)
    {
      pedal = KUGA_PEDAL_ACTIVE;
    }
    speedRaw = (uint16_t)constrain((uint32_t)receivedVehicleSpeed * 100, 0, 0xFFFF);
  }
  d[0] = (uint8_t)(rpm >> 8);      // b0[6:0] rpm bits 14-8 [KM - (CGEA EngAout_N_Actl 7|13 x2 rpm - differs)] [REA #18/#38: 15-bit b0[6:0]:b1 F1050 = raw x 6.702, gate > 2688 / 1344 = raw > ~401 / ~200; b0 bit 7 no reader (#19)]
  d[1] = (uint8_t)(rpm & 0xFF);    // b1 rpm bits 7-0, 1 rpm/bit (Focus RS log) [KM -] [REA: see b0]
  d[2] = 0x40; // torque word 0x4000 = 0 (not read by the unit) [KM -] [REA: no signal]
  d[3] = 0x00;                     // [KM -] [REA: no signal]
  d[4] = (uint8_t)(speedRaw >> 8); // road speed 0.01 km/h (not read by the unit) [KM - (CGEA Veh_V_ActlEng is b2-3)] [REA: no signal]
  d[5] = (uint8_t)(speedRaw & 0xFF); // [KM -] [REA: no signal]
  d[6] = pedal;                    // b6 pedal 0.5 %/bit (Focus RS log) [KM -] [REA #41/#35/#91: F106A; > 5 enables pump demand F156B, < 40 allows mode 2, preload factor; 9V4N also IIR -> 0x205 torque floor (trackH)]
  d[7] = 0x7F;                     // [KM -] [REA: no signal]
  kugaSend(FORD_KUGA_ENGINE_ID, 8, d);

  // block 1 - 0x205 engine torque: w0 (b0[4:0]:b1) and w3 (b6[4:0]:b7) are the ones the unit reads
  // (+ b2 bit 6 brake switch = Follow Brake [REA audit C: effect = mode 2 + preload off - it reduces the
  // demand, it never opens; "brake switch" is INF from the Focus RS log]). 2026-11-27: THE LEVER - T(%) from
  // KUGA_TORQUE_NM (lockfix_ford_kuga_lever §5); idle 25 Nm at 0 % (the clutch is opened by field 1 then).
  // w1 / w2 (min / max available) are not read - kept as the trace.
  // V12.00.5: on a 9V4N the torque is fixed at KUGA_9V4N_TORQUE_NM (300 Nm) - above 488 Nm it opens the clutch
  // (range check, mode 6, no DTC - RE ch26 §4); its demand is already at maximum for 0..488 Nm, C is the lever.
  uint16_t tqNm = KUGA_IDLE_TORQUE_NM;
  if (lockAsked)
  {
    tqNm = kugaVariant9V4N ? KUGA_9V4N_TORQUE_NM : KUGA_TORQUE_NM[lockPercent > 100 ? 100 : lockPercent];
  }
  const uint16_t tq = (uint16_t)(tqNm + 512);
  d[0] = (uint8_t)((tq >> 8) & 0x1F); // b0[4:0] w0 bits 12-8 [KM -] [REA #20: 13-bit b0[4:0]:b1 F105E = (raw-512) x 4 (1 Nm/bit +512, INF); > ~620 Nm caps the demand at C 1281 (#92); b0 bit 5 no reader]
  d[1] = (uint8_t)(tq & 0xFF);        // b1 w0 bits 7-0 [KM -] [REA: see b0]
  d[2] = 0x02; // minimum torque word high byte (0x0219 in the trace); bit 6 = brake [KM -] [REA #20: bit 6 -> F1056 (mode 2 + preload off), bit 7 no reader, b2[4:0]:b3 no signal]
  d[3] = 0x19;                        // [KM -] [REA: no signal]
  d[4] = 0x02; // maximum torque available (0x0267) [KM -] [REA trackF: w2 not read]
  d[5] = 0x67;                        // [KM -] [REA: not read]
  d[6] = (uint8_t)((tq >> 8) & 0x1F); // b6[4:0] w3 bits 12-8 [KM -] [REA #20: 13-bit b6[4:0]:b7 F1044 = (raw-512) x 4, 2nd torque; 9V4N floors it from pedal / rpm (trackH)]
  d[7] = (uint8_t)(tq & 0xFF);        // b7 w3 bits 7-0 [KM -] [REA: see b6]
  if (brakeForHaldex())
  {
    d[2] = (uint8_t)(d[2] | 0x40); // b2 bit 6 = Follow Brake [REA audit C: mode 2 + preload off - reduces, never opens]
  }
  kugaSend(FORD_KUGA_TORQUE_ID, 8, d);

  // block 4 - 0x211 ABS / ESP: THE LOCK REQUEST. The unit reads b2[3:0]:b3 (ceiling C) and b6 bits 1-2 (request
  // field: 1 = zero torque / open, 2 = ramp down, 3 = ceiling) - REA trackF + audit_ford_kuga (b7 not copied,
  // b2 bit 7 read by nothing). b0-b1, b4-b5: Focus Mk2 parked trace values (bench: b5 bit 0 = 1 released the
  // clutch, reader not found in the code - audit_ford_kuga unresolved 1).
  // V11.00.13 (audit FI-2): in OEM the car's own 0x211 is the base - only C and the field are ours, and
  // whenever the car's ESP itself asks for open / ramp-down (field 1 / 2) its whole frame goes through, so
  // the car's ABS / ESP release always wins. Standalone: the trace frame.
  const bool useCar211 = !isStandalone && kugaCar211Valid;
  for (uint8_t i = 0; i < 8; i++)
  {
    d[i] = useCar211 ? kugaCar211[i] : KUGA_211_DATA[i];
  }
  const uint8_t carField = useCar211 ? (uint8_t)((kugaCar211[6] >> 1) & 0x03) : 0;
  if (useCar211 && (carField == 1 || carField == 2))
  {
    // the car's ESP is releasing the clutch: its frame, untouched
  }
  else if (!lockAsked || absBrakingForHaldex() || brakeForHaldex())
  {
    // field 1 (bits 1-2 = 01) = zero torque, clutch open [KM -] [REA #36: mode 4, F156C = F1586 = 0, valve 0; 0x260 b1 = 0x40;
    // MEASURED kwp_c1bits: pressure to 0]. 2026-11-27 (lockfix_ford_kuga_lever §6/§7): also at 0 % (zero torque alone still
    // gives the 522 preload - 0 % was not open, FI-2) and for Follow Brake (parked, the unit's own brake input only acts
    // with pedal 0). Follow ABS as before; Follow Handbrake already gives 0 % through the lock gate.
    d[2] = (uint8_t)(d[2] & 0xF0);           // C = 0
    d[3] = 0x00;
    d[6] = (uint8_t)((d[6] & ~0x06) | 0x02);
  }
  else
  {
    const uint16_t c = kugaCeilingForPercent(lockPercent); // never above the car's own field-3 ceiling (OEM)
    d[2] = (uint8_t)((d[2] & 0xF0) | ((c >> 8) & 0x0F)); // b2[3:0] = C bits 11-8 (b2[7:4] kept: car's / trace 0x8) [KM -] [REA #22: C<<3 = demand ceiling, unsigned min @0x369EA; b2 bit 7 read by nothing (#79)]
    d[3] = (uint8_t)(c & 0xFF);                           // b3 = C bits 7-0 [KM -] [REA: see b2]
    d[6] = (uint8_t)((d[6] & ~0x06) | 0x06);              // b6 bits 1-2 = 3: torque ceiling = C [KM -] [REA #21: F1032 = 2, F103C = C<<3; 8V41 sets 0x260 b1 bit 2]
  }
  if (!useCar211)
  {
    d[7] = kugaCounter8; // b7 counter (not read by the unit; kept as the Focus sends it). OEM: the car's own counter [KM -] [REA: not copied, copy length 7]
  }
  // b0-1, b4, b5 = trace / car bytes: [REA #24: b0-1 no signal, b4 bits 4-5 and b5 bit 0 no reader (bench: b5.0 = 1 released, unexplained)]
  kugaSend(FORD_KUGA_ABS_ID, 8, d);

  // block 2 - 0x4B0 wheel speeds: stood still (raw 10000 = 0 km/h)
  for (uint8_t w = 0; w < 4; w++)
  {
    d[w * 2] = 0x27;     // wheel w high byte (FL FR RL RR) [KM RS WHEEL_SPEEDS.Wheel_Speed_1..4 0.01 km/h -100] [REA #17: |raw - 10000| x 11378/7999 - abs, direction not read]
    d[w * 2 + 1] = 0x10; // low byte: 0x2710 = 10000 = 0 km/h [KM: same signal] [REA: same]
  }
  kugaSend(FORD_KUGA_WHEELS_ID, 8, d);

  // block 7 - 0x090, counter in b0 bits 4-7
  for (uint8_t i = 0; i < 8; i++)
  {
    d[i] = KUGA_090_DATA[i];
  }
  d[0] = (uint8_t)((kugaCounter090 << 4) | (KUGA_090_DATA[0] & 0x0F)); // b0[7:4] counter [KM -] [REA: not read]; b0[3:0] = F102C high nibble [REA #25]
  kugaCounter090 = (kugaCounter090 + 1) & 0x0F;
  kugaSend(FORD_KUGA_DYNAMICS_ID, 8, d); // other bytes: see the per-byte map above KUGA_080_DATA

  // block 8 - 0x231 gear: presence
  kugaSend(FORD_KUGA_GEAR_ID, 7, KUGA_231_DATA); // [KM CGEA TransGearData_2 - C1 unconfirmed] [REA: presence only, b0[7:4] checked]

  kugaTick++;
  // block 6 - 0x080 every 20 ms, counter in b6
  if (kugaTick % 2 == 0)
  {
    for (uint8_t i = 0; i < 7; i++)
    {
      d[i] = KUGA_080_DATA[i];
    }
    d[6] = kugaCounter8; // b6 counter [KM -] [REA audit: not copied (copy length 6) - cosmetic only]
    kugaSend(FORD_KUGA_ACCEL_ID, 7, d);
  }
  kugaCounter8++;

  if (kugaTick >= 10)
  {
    kugaTick = 0;
    // block 5 - 0x433 every 100 ms: handbrake b3 bit 0 (Follow Handbrake)
    for (uint8_t i = 0; i < 8; i++)
    {
      d[i] = KUGA_433_DATA[i];
    }
    if (handbrakeForHaldex())
    {
      d[3] = (uint8_t)(d[3] | 0x01); // b3 bit 0 [KM -] [REA #26/#35: F103A -> mode 5 latch (8V41) / mode 4, alive-gated (9V4N): demand ramped to 0]
    }
    kugaSend(FORD_KUGA_HANDBRAKE_ID, 8, d); // unit copies b0-b3 only (copy length 4)

    // 0x6F1 - one-shot release only (V11.00.11), every 100 ms until done
    kugaReleaseTestChannel();

    // blocks 9 / 10 - 0x4F1 every 500 ms, 0x4F0 every 1000 ms: presence
    kugaSlowTick++;
    if (kugaSlowTick % 5 == 0)
    {
      kugaSend(FORD_KUGA_CONFIG_4F1_ID, 8, KUGA_4F1_DATA); // [KM -] [REA: 8V41 presence only; 9V4N cal-set select -> set 0 default]
    }
    if (kugaSlowTick >= 10)
    {
      kugaSlowTick = 0;
      kugaSend(FORD_KUGA_CONFIG_4F0_ID, 6, KUGA_4F0_DATA); // [KM -] [REA: 8V41 presence only; 9V4N cal-set select -> set 0 default]
    }
  }
}
