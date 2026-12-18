// VAG Gen5 standalone frames: 0CQ (50, MQB), 0AY (51, a PQ unit), VAQ (52, MQB front lock)
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// Measured frame roles (bench, Gen5 0CQ, standalone, V3 packing, CF 30, floor 0,
// one frame disabled at a time; control = 30.0% reported / 30.7% PWM / 3.88 A):
//   ESP_19  0x0B2  MANDATORY - off: 0% engagement, pump dead (0% PWM, 0.01 A)
//   Motor_11 0x0A7 MANDATORY - off: 0% engagement, pump dead (0% PWM, 0.01 A)
//   ESP_05  0x106  MANDATORY - off: 0% engagement, but pump still runs (17% PWM,
//                  1.6 A) - gates committing to/reporting lock, not actuation
//   ESP_14  0x08A  THE LIMITER - off: 98.6% engagement (peak 100) on a 30%
//                  request. BR_Vorg_*_Max is what caps delivered lock
//   Motor_12 0x0A8 no measurable effect at this operating point
//   ESP_02  0x101  no measurable effect at this operating point
//   ESP_21  0x0FD  no measurable effect at this operating point
// Command, pump duty and reported value track 1:1 in V3. Note "no effect" was
// only established at steady 30% on a bench - not during transitions or at speed.
// V11.00.0 (OEM code, documents/haldex-binaries/leaf_trace/spec_gen5_0cq.md):
// the roles above were measured with ESP_14 Min = 0, i.e. ESP_14 as a ceiling over
// the unit's own Motor_11 strategy - which is why Motor_11 looked mandatory. ESP_14
// now sends Min = Max = V (0..250), the 0CQ's "exact" mode: the clutch target is V
// itself and the Motor_11 strategy is not used. The 0CQ receives 18 frames
// (spec §3) and checks no CRC or counter on any of them; ESP_10, EPB_01, ESP_18,
// ESP_23, Parkhilfe_04, Gateway_72, Getriebe_14 and ESP_29 are not received at
// all, so their blocks are OFF in the standalone defaults (ESP/Globals.cpp).
void Gen5_0CQ_frames10()
{
  twai_message_t frame = {};
  // MQB ESP_18 (0x135, DLC 8) - ESP minor broadcast. Fixed response, no changes.
  // [REA audit_gen5_0cq R6 / spec §1: 0x135 is NOT in the 0CQ RX table - the whole frame is ignored]
  frame.identifier = ESP_18; // ESP_18 0x135
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM ESP_18.ESP_18_CRC] [REA: not received]
  frame.data[1] = 0xC0; // [KM ESP_18_BZ b1[0-3]=0, ESP_St_V_fzg_ref b1[4-5]=0, ESP_v_fzg_ref_FR b1[6-7]=3] [REA: not received]
  frame.data[2] = 0x00; // [KM ESP_Allrad_Moment_Anforderung 8 Nm/bit] [REA: not received]
  frame.data[3] = 0x00; // [KM ESP_Allrad_Anforderung b3[0-4]] [REA: not received]
  frame.data[4] = 0x00; // [KM -] [REA: not received]
  frame.data[5] = 0x00; // [KM -] [REA: not received]
  frame.data[6] = 0x00; // [KM ESP_V_fzg_ref low, 0.01 km/h] [REA: not received]
  frame.data[7] = 0x00; // [KM ESP_V_fzg_ref high] [REA: not received]
  standaloneTx(frame);

  // MQB ESP_19 (0x0B2, DLC 8) - wheel speeds (ESP_VL/VR/HL/HR_Radgeschw_02,
  // LE, 0.0075 km/h/bit - see the real decode in CAN/CAN.cpp).
  // Wheel speed MUST keep changing or haldex slowly disengages - static
  // makes it fade over time and eventually stop. The speeds DO follow the
  // lock by default (wsBaseRaw = 0: 0 km/h at 0 %, ~19-31 km/h at 100 %,
  // through the old VAG correction curve) - Adam's V11.00.0 choice, see
  // fillEsp19WheelSpeeds() in Control/Lock.cpp. Only the serial-lab
  // explicit mode (wsBaseRaw > 0) sends lock-independent speeds. The 0CQ's
  // strategy and clutch-load model read all four (spec D6 is NOT applied -
  // audit_gen5_0cq F5). Byte tags: see fillEsp19WheelSpeeds().
  frame.identifier = ESP_19; // ESP_19 0x0b2
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  fillEsp19WheelSpeeds(frame.data);
  standaloneTx(frame);

  // MQB Getriebe_11 (0x0AD, DLC 8) - transmission ECU broadcast.
  // GE_MMom_Anf_02 (engine torque request), GE_MMom_Vorhalt_02 (anticipatory torque),
  // GE_Fahrstufe (selected gear), GE_Schalt_Sequenz (shift state), GE_Zielgang.
  // The 0CQ reads only b7 bits 4-7, the target gear (OEM code: spec_gen5_0cq §3):
  // 0-7 are kept as they are (0 stays 0), 8 -> 0xFF reverse (lockpath_gen5_0cq F6: CFF2;
  // reverse only switches the capacity table, 32000 either way). In exact ESP_14 mode the
  // gear does not enter the target.
  // (Motor_14's gear is only used when this frame is missing.)
  // V11 TODO (bench): try a real gear here (e.g. b7 = 0x20 = 2nd) and compare -
  // the spec cannot say what gear 0 does to the strategy (spec §5).
  frame.identifier = GETRIEBE_11; // 0x0AD
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;                // [KM Getriebe_11.Getriebe_11_CRC] [REA audit S6/A16: no CRC check]
  frame.data[1] = GETRIEBE_11_counter; // 0x00..0x0F [KM Getriebe_11_BZ b1[0-3], GE_MMom_Soll_02 low b1[4-7]=0] [REA spec §3: not read]
  frame.data[2] = 0x00;                // (was 0xFE) [KM GE_MMom_Soll_02 high b2[0-5] (raw-509 Nm), GE_MMom_Vorhalt_02 low b2[6-7]] [REA spec §3: not read]
  frame.data[3] = 0xFE;                // [KM GE_MMom_Vorhalt_02 high (raw-509 Nm)] [REA spec §3: not read]
  frame.data[4] = 0x00;                // [KM GE_Uefkt low, 0.1/bit] [REA spec §3: not read]
  frame.data[5] = 0x00;                // [KM GE_Uefkt high b5[0-1], GE_Fahrstufe b5[2-5], GE_Ursache_Fahrstufe_N b5.6, GE_Schaltablauf b5.7] [REA spec §3: not read]
  frame.data[6] = 0x00;                // [KM GE_Uefkt_unplausibel b6.1, GE_MMom_Status_02 b6[2-4], GE_Status_Kraftschluss b6[5-7]] [REA spec §3: not read]
  frame.data[7] = 0x00;                // gear 0, see the TODO above [KM GE_MMom_Status b7[0-1], GE_Zielgang b7[4-7]] [REA lockpath_gen5_0cq F6: b7[4-7] -> CFF2, 0..7 kept (0 = 0), 8 -> 0xFF]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0AD); // for 0x0AD

  GETRIEBE_11_counter++;
  if (GETRIEBE_11_counter > 0x0F)
  {
    GETRIEBE_11_counter = 0;
  }
  standaloneTx(frame);

  // MQB Motor_12 (0x0A8, DLC 8) - engine torque limits / RPM (Motor_12).
  // MO_Mom_neg_verfuegbar (max engine braking), Mom_Statisch_Limit (static limit),
  // Mom_Dynamisch_Limit (dynamic limit), MO_Drehzahl_01 (engine RPM).
  // The 0CQ reads only b6-b7 = engine speed (OEM code: spec_gen5_0cq §3).
  frame.identifier = MOTOR_12; // Motor_12 0x0A8
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;             // [KM Motor_12.Motor_12_CRC] [REA audit S6/A16: no CRC check]
  frame.data[1] = MOTOR_12_counter; // 0x70..0x7F [KM Motor_12_BZ b1[0-3], MO_Mom_neg_verfuegbar low b1[4-7]=7] [REA spec §3: not read]
  frame.data[2] = 0x00;             // [KM MO_Mom_neg_verfuegbar high b2[0-4] (raw-509 Nm), MO_Mom_Begr_Fahr low b2[5-7]] [REA spec §3: not read]
  frame.data[3] = 0x00;             // [KM MO_Mom_Begr_Fahr high b3[0-5] (Nm), MO_Mom_Begr_Schalt low b3[6-7]] [REA spec §3: not read]
  frame.data[4] = 0x00;             // [KM MO_Mom_Begr_Schalt high (raw-509 Nm)] [REA spec §3: not read]
  frame.data[5] = 0x64;             // [KM MO_Momentenintegral_02 b5[0-6]=100 %, MO_QBit_Drehzahl_01 b5.7=0 valid] [REA spec §3: not read]
  // V11.00.0: b6-b7 are ONE 16-bit engine speed (MO_Drehzahl_01, 0.25 rpm per
  // step), not a quality bit + rpm. b7 used to follow the lock, so the rpm ran
  // from ~4 rpm at 0 % to ~16000 rpm at 100 % (spec D5). Now a steady 2000 rpm.
  frame.data[6] = 0x40; // 0x1F40 = 2000 rpm [KM MO_Drehzahl_01 low, 0.25 rpm] [REA audit S15/F7: b6-b7 one u16, raw x0x6487/0x3C00 -> 0xCEE2; strategy/monitor input; "0.25 rpm" is KM only]
  frame.data[7] = 0x1F; // [KM MO_Drehzahl_01 high] [REA audit S15: see b6]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0A8); // for 0x0A8

  MOTOR_12_counter++;
  if (MOTOR_12_counter > 0x7F)
  {
    MOTOR_12_counter = 0x70;
  }
  standaloneTx(frame);

  // MQB Motor_11 (0x0A7, DLC 8) - engine torque demand/output broadcast.
  // V11.00.0 (OEM code, spec_gen5_0cq §2.1): the 0CQ reads only MO_Mom_Soll_Roh
  // (bits 12-21) and MO_Mom_Ist_Summe (bits 22-31), raw = Nm + 509, plus b7 bit 5.
  // That torque feeds its OWN strategy, which is ignored while ESP_14 sends
  // Min = Max (the exact request below), so Motor_11 can't fight the ESP_14 lock request.
  // It still feeds the unit's clutch-load model, so it keeps a steady value.
  //
  // Two packings, selected by the user-facing "Fix Hunting" toggle (fixHunting):
  //   fixHunting == false (default): empirical V3 packing, b6/b7 now fixed at
  //                                  0xFA (they used to follow the lock).
  //                                  Confirmed working on 554C, 554D,
  //                                  554H, and 554K @ 100% lock.
  //   fixHunting == true            : DBC-correct bit-packed Soll_Roh/Ist/Solf
  //                                  with fixed BPK defaults. Required on 554K
  //                                  at partial lock (60/40, 70/30) where the
  //                                  V3 packing causes the controller to hunt.
  //
  // The previous auto-detect logic was removed because the engagement-crossing
  // heuristic falsely flagged 554D as hunting. Mode is now strictly user-set
  // and persisted to EEPROM.
  frame.identifier = MOTOR_11; // MOTOR_11 0x0A7
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;

  // Danger Zone rides on the BPK packing (raised torque ceiling), so it forces
  // that path for the cycles it is live even with Fix Hunting off.
  if (!fixHunting && !dangerZoneActive())
  {
    // ---- V3 packing (default, working on 554C/D/H and 554K@100%) ----
    frame.data[0] = 0x00;             // [KM Motor_11.Motor_11_CRC] [REA audit A14/S6: b0 never read, no CRC check]
    frame.data[1] = MOTOR_11_counter; // 0x40..0x4F [KM Motor_11_BZ b1[0-3], MO_Mom_Soll_Roh low b1[4-7]] [REA audit A14: BZ not read; Soll_Roh sig152 bits 12-21]
    frame.data[2] = 0xFA;             // Soll_Roh raw 0x3A4 = 423 Nm (spec D4) [KM MO_Mom_Soll_Roh high b2[0-5], MO_Mom_Ist_Summe low b2[6-7] (raw-509 Nm)] [REA audit A14/A20: Soll -> 0xCEE6, strategy only]
    frame.data[3] = 0xFA;             // Ist raw 0x3EB = 494 Nm [KM MO_Mom_Ist_Summe high] [REA audit A14/A20: Ist sig153 bits 22-31, x4 x MO_Faktor -> 0xCEE4; raw >= 0x3FB invalid]
    frame.data[4] = 0x00;             // [KM MO_Mom_Traegheit_Summe low] [REA audit A21: not read]
    frame.data[5] = 0xFA;             // [KM MO_Mom_Traegheit_Summe high b5[0-1], MO_Mom_Soll_gefiltert low b5[2-7]] [REA audit A21: not read]
    // b6/b7 only hold MO_Mom_Schub (never used by the 0CQ) and b7 bit 5
    // MO_Status_Normalbetrieb (fault-monitor enable only). They used to follow
    // the lock, flipping bit 61 with the lock value; the "massive effect" seen on
    // the bench came from ESP_14 changing in the same cycle (spec D3). V11.00.0:
    // fixed at the values that were sent at 100 % lock.
    frame.data[6] = 0xFA; // [KM MO_Mom_Soll_gefiltert high b6[0-3], MO_Mom_Schub low b6[4-7]] [REA audit A27: Schub getter exists, never used]
    frame.data[7] = 0xFA; // [KM MO_Mom_Schub high b7[0-4], MO_Status_Normalbetrieb_01 b7.5=1, MO_erste_Ungenauschwelle b7.6, MO_QBit_Motormomente b7.7] [REA audit A27: only b7.5 (bit 61), monitor-enable callbacks only]
  }
  else
  {
    // ---- BPK packing (Fix Hunting toggle on, or Danger Zone live) ----
    // Shared with the normal-mode packer so the two can never drift, and so the
    // serial lab tunables apply identically in both. See fillMotor11Bpk().
    // The torque here still follows the lock (the "torque-style" lock request), but the
    // 0CQ only uses it when ESP_14 is missing - ESP_14 below is what it follows.
    fillMotor11Bpk(frame.data, MOTOR_11_counter);
  }

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0A7); // for 0x0A7

  MOTOR_11_counter++;
  if (MOTOR_11_counter > 0x4F)
  {
    MOTOR_11_counter = 0x40;
  }

  standaloneTx(frame);
  /*
  0xd2,0x3d,0xcd,0x28,0x4c,0x14,0x22,0x4b,0x24,0xac,0xfa,0x55,0x66,0x80,0x0d,0x6c
  */

  // MQB ESP_14 (0x08A, DLC 8) - THE lock request on the 0CQ.
  // BR_Vorg_Quer_Min/Max (b4/b5, front lock - not read by the 0CQ),
  // BR_Vorg_Allrad_Min/Max (b6/b7 - the only bytes the 0CQ reads, spec_gen5_0cq §2).
  // V11.00.0 (spec D1/D2): b6 = b7 = V, 0..250. Min = Max is the 0CQ's "exact"
  // mode: clutch target = V (0.4 % per step, same scale as Allrad_03 byte 2),
  // and its own Motor_11 strategy is ignored. V = 0 = clutch open. Never above
  // 250: 251 / 253-255 mean "no ESP request" and the unit runs its own strategy
  // (that is what happened at full lock with the old 0..0xFE scale); 252 (0xFC)
  // in b7 OPENS the clutch - it is NOT "hold" (audit_gen5_0cq S13: b7 == 0xFC is
  // tested first; "hold" is only b6 = 0xFC with b7 != 0xFC, and only in one of
  // the two target tasks). The Launch PWM floor is not used here any more - Min
  // is already pinned to Max. "Exact" = V x 128, then the unit's falling-ramp
  // (only while flag 0xCFDC is set) and its run-time capacity cap 0xCDB2, plus
  // its fault reactions, still apply on top (audit A25 / S14).
  frame.identifier = ESP_14; // ESP_14 0x08A
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;           // [KM ESP_14.ESP_14_CRC] [REA audit S6/A13: b0 never read, no CRC check]
  frame.data[1] = ESP_14_counter; // 0x10..0x1F [KM ESP_14_BZ b1[0-3], ESP_14_Status_DSR b1[4-7]=1] [REA audit A13: not read]
  frame.data[2] = 0x00;           // [KM ESP_14_Anf_Lenkmomoffset_DSR low, 0.01 Nm] [REA audit A13: not read]
  frame.data[3] = 0x00;           // [KM Lenkmomoffset high b3.0, VZ b3.1, ESP_14_Sendestatus b3.2, BR_Status_Quer_ESP b3[3-5] (VAQ)] [REA audit A13: not read by the 0CQ]

  appliedTorque = gen5Esp14LockRequestByte(); // V, 0..250

  frame.data[4] = appliedTorque; // mirrored V [KM BR_Vorg_Quer_Min 0.4 %] [REA audit A13: not read by the 0CQ]
  frame.data[5] = appliedTorque; // mirrored V [KM BR_Vorg_Quer_Max 0.4 %] [REA audit A13: not read by the 0CQ]
  frame.data[6] = appliedTorque; // Min = V [KM BR_Vorg_Allrad_Min 0.4 %, 251 Ueberanpressung/252 schnell_zu/254 Init/255 Fehler] [REA audit A13/A17/A18: id114, Min x128; b6 = b7 <= 0xFA -> exact target]
  frame.data[7] = appliedTorque; // Max = V [KM BR_Vorg_Allrad_Max 0.4 %, 252 schnell_offen] [REA audit A13/A17/S13: id115, Max x128; 0xFC = OPEN, 0xFB/0xFD-0xFF with b6 = b7 = no request]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_08A); // for 0x08A

  ESP_14_counter++;
  if (ESP_14_counter > 0x1F)
  {
    ESP_14_counter = 0x10;
  }
  standaloneTx(frame);

  /*
  0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4
  */

  // MQB LWI_01 (0x086, DLC 8) - steering-angle sensor (Lenkwinkelinformation).
  // LWI_Lenkradwinkel (steering wheel angle * 0.1 deg), LWI_Lenkradw_Geschw (rate * 5 deg/s),
  // LWI_Sensorstatus, plus quality bits.
  frame.identifier = LWI_01; // LWI_01 0x086
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;           // [KM LWI_01.LWI_01_CRC] [REA audit S6: no CRC check]
  frame.data[1] = LWI_01_counter; // 0x10..0x1F [KM LWI_01_BZ b1[0-3], LWI_Sensorstatus b1.4=1 'nicht kalibriert', LWI_QBit_Lenkradwinkel b1.7] [REA spec §3/audit S6: counter + b1 bits 4/7 COM only, never read]
  // The 0CQ reads the steering angle from bits 16-28 (b2 + b3 bits 0-4, 0.1 deg
  // per step) and its sign from bit 29 (OEM code: spec_gen5_0cq §3). b2 is the
  // angle low byte, not a sensor status. V11.00.0: angle 0 (was 0x01 = 0.1 deg).
  frame.data[2] = 0x00;           // 0 deg [KM LWI_Lenkradwinkel low, 0.1 deg] [REA spec §3: bits 16-28 -> 0xCECC]
  frame.data[3] = 0x00;           // [KM LWI_Lenkradwinkel high b3[0-4], LWI_VZ_Lenkradwinkel b3.5, LWI_VZ_Lenkradw_Geschw b3.6, LWI_Lenkradw_Geschw low b3.7] [REA spec §3: angle + sign bit 29 read]
  frame.data[4] = 0x00;           // [KM LWI_Lenkradw_Geschw high, 5 deg/s] [REA spec §3: not read]
  frame.data[5] = 0x00;           // [KM LWI_Sub_Daten low] [REA spec §3: not read]
  frame.data[6] = 0x00;           // [KM LWI_Sub_Daten high] [REA spec §3: not read]
  frame.data[7] = 0x00;           // [KM -] [REA spec §3: not read]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_086); // for 0x086

  LWI_01_counter++;
  if (LWI_01_counter > 0x1F)
  {
    LWI_01_counter = 0x10;
  }

  standaloneTx(frame);
  /*
  0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86
  */
}

void Gen5_0CQ_frames20()
{
  twai_message_t frame = {};
  // MQB Motor_20 (0x121, DLC 8) - accelerator pedal raw + gradient + idle info.
  // The 0CQ reads bits 28-35 (b3[4-7] + b4[0-3], raw 0x94 here) as its "pedal"
  // (spec_gen5_0cq §3, name inferred) - those bits are NOT MO_Fahrpedalrohwert_01
  // in the K-matrix (that is bits 12-19), they straddle MO_Fahrpedalgradient /
  // MO_Sig_Fahrpedalgradient / MO_rel_Saugrohrdruck.
  frame.identifier = MOTOR_20;      // MOTOR_20 0x121
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = 0x00;             // [KM Motor_20.Motor_20_CRC] [REA audit S6: no CRC check]
  frame.data[1] = MOTOR_20_counter; // 0x00..0x0F [KM Motor_20_BZ b1[0-3], MO_Fahrpedalrohwert_01 low b1[4-7]] [REA spec §3: not read]
  frame.data[2] = 0x40;             // [KM MO_Fahrpedalrohwert_01 high b2[0-3] (0.4 %, = 0 %), MO_QBit_Fahrpedalwerte_01 b2.4, MO_Fahrpedalgradient low b2[5-7]] [REA spec §3: not read]
  frame.data[3] = 0x40;             // [KM MO_Fahrpedalgradient high b3[0-4] (25 %/s), MO_Sig_Fahrpedalgradient b3.5, MO_rel_Saugrohrdruck low b3[6-7]] [REA spec §3: b3[4-7] = low nibble of the 0CQ "pedal" (bits 28-35) -> 0xCFEF = raw x0xCC/0xFF]
  frame.data[4] = 0x19;             // [KM MO_rel_Saugrohrdruck high b4[0-3] (18 mbar), _gem_err b4.4, MO_Moment_im_Leerlauf b4.5, MO_Schubabschaltung b4.6, StoppVorbereitung b4.7] [REA spec §3: b4[0-3] = high nibble of the "pedal"]
  frame.data[5] = 0x59;             // [KM MO_Solldrehz_Leerlauf 10 rpm (890 rpm)] [REA spec §3: not read]
  frame.data[6] = 0x7E;             // [KM MO_Entkopplung_Sollschlupf b6[0-6] 20 rpm, MO_temporaere_Fahrerabwesenheit b6.7] [REA spec §3: not read]
  frame.data[7] = 0xFE;             // [KM TSK_a_Soll_gradientenbegrenzt b7[1-7] 0.1-7.2 m/s2] [REA spec §3: not read]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_121); // for 0x121

  MOTOR_20_counter++;
  if (MOTOR_20_counter > 0x0F)
  {
    MOTOR_20_counter = 0x00;
  }

  standaloneTx(frame);
  /*
  0xe9,0x65,0xae,0x6b,0x7b,0x35,0xe5,0x5f,0x4e,0xc7,0x86,0xa2,0xbb,0xdd,0xeb,0xb4
  */

  // MQB ESP_10 (0x116, DLC 8) - lateral dynamics / yaw + lateral accel.
  // ESP_Gierrate (yaw), ESP_Querbeschleunigung (lateral acceleration), status bits.
  // V11.00.0: the 0CQ does NOT receive ESP_10 (OEM code: spec_gen5_0cq §1 RX table,
  // D9), so block 5 is OFF in the standalone defaults. The old "affects 40 %" note
  // below must have been something else changing at the same time.
  // K-matrix: ESP_10 is the wheel-PULSE frame (ESP_Wegimpuls_*), not yaw /
  // lateral G - the old per-byte names were wrong.
  frame.identifier = ESP_10;                            // ESP_10 0x116
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_10.ESP_10_CRC] [REA spec §1: 0x116 not received]
  frame.data[1] = ESP_10_counter;                       // 0x00..0x0F [KM ESP_10_BZ b1[0-3], ESP_QBit_Wegimpuls_VL/VR/HL/HR b1[4-7]] [REA: not received]
  frame.data[2] = 0x01;                                 // [KM ESP_Wegimpuls_VL low] [REA: not received]
  frame.data[3] = 0x04;                                 // [KM ESP_Wegimpuls_VL high b3[0-1], ESP_Wegimpuls_VR low b3[2-7]] [REA: not received]
  frame.data[4] = 0x00;                                 // [KM ESP_Wegimpuls_VR high b4[0-3], ESP_Wegimpuls_HL low b4[4-7]] [REA: not received]
  frame.data[5] = 0x40;                                 // [KM ESP_Wegimpuls_HL high b5[0-5], ESP_Wegimpuls_HR low b5[6-7]] [REA: not received]
  frame.data[6] = 0x00;                                 // [KM ESP_Wegimpuls_HR high] [REA: not received]
  frame.data[7] = 0xFF;                                 // old note "affects 40 %" - not a 0CQ effect [KM ESP_VL/VR/HL/HR_Fahrtrichtung, 2 bits each] [REA: not received]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_116); // for 0x116

  ESP_10_counter++;
  if (ESP_10_counter > 0x0F)
  {
    ESP_10_counter = 0x00;
  }

  standaloneTx(frame);
  /*
  0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac
  */

  // MQB ESP_05 (0x106, DLC 8) - brake pressure + brake-light/brake-pedal flags.
  // BR_Bremsdruck (master cylinder pressure), BR_Bremslicht (brake-light), BR_Bremspedal (pedal active).
  // The 0CQ reads the brake pressure, bits 16-25 (b2 + b3 bits 0-1), and sets an
  // internal "braking" flag above a threshold (OEM code: spec_gen5_0cq §3) - used by its
  // own strategy modes only: while our ESP_14 is present it is IGNORED for the clutch
  // target (lockpath_gen5_0cq F5), so Follow Brake's release is lockRequestPercent() -> 0.
  frame.identifier = ESP_05;      // ESP_05 0x106
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0x00;           // [KM ESP_05.ESP_05_CRC] [REA audit S6: no CRC check]
  frame.data[1] = ESP_05_counter; // 0x80..0x8F [KM ESP_05_BZ b1[0-3], ESP_QBit_Bremsdruck b1.4, ESP_QBit_Fahrer_bremst b1.5, ESP_Schwelle_Unterdruck b1[6-7]=2] [REA audit S6: counter sig110 never read]
  frame.data[2] = 0x64;           // raw 0x064 = 0 bar, not braking [KM ESP_Bremsdruck low, 0.3 bar -30] [REA audit S15: bits 16-25 -> "braking" flag 0xCFE1 above a threshold]
  // b3: bits 0-1 = brake pressure high bits (0), bit 2 = ESP_Fahrer_bremst
  // (driver braking), bits 6-7 = 0xC0 as before. V11.00.0: bit 2 follows
  // brakeForHaldex() ("Follow Brake" + brake input wire or the car's CAN). The
  // 0CQ itself does not read bit 2 (spec §3) but the car's other modules do -
  // so on the 0CQ "Follow Brake" never reaches the unit (pressure stays 0 bar).
  frame.data[3] = 0xC0; // [KM ESP_Bremsdruck high b3[0-1], ESP_Fahrer_bremst b3.2, ESP_Verz_TSK_aktiv b3.3, ADS/TSK/AWV2 flags b3[4-7]] [REA spec §3: b3[0-1] read (pressure), b3.2 not read]
  if (brakeForHaldex())
  {
    frame.data[3] = frame.data[3] | (1 << 2); // [KM ESP_Fahrer_bremst] [REA spec §3: not read by the 0CQ]
  }
  frame.data[4] = 0x00;                                 // [KM ECD/HDC/Autohold/HBA/Prefill flags] [REA spec §3: not read]
  frame.data[5] = 0x00;                                 // [KM ESP_Status_Anfahrhilfe, HDC_aktiv, StartStopp_Info, ESP_Eingr_* flags] [REA spec §3: not read]
  frame.data[6] = 0xFD;                                 // [KM ESP_BKV_Unterdruck 4 mbar (1012)] [REA spec §3: not read]
  frame.data[7] = 0x00;                                 // old "affects on/off" not a 0CQ effect [KM Autohold_aktiv b7.0, ESP_Verz_EPB_aktiv b7.2, ECD_Bremslicht b7.3, ...] [REA spec §3: not read]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_106); // CRC over the finished bytes (incl. the brake bit), like applyBrakeHandbrakeCANOverride does

  ESP_05_counter++;
  if (ESP_05_counter > 0x8F)
  {
    ESP_05_counter = 0x80;
  }

  standaloneTx(frame);
  /*
  0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07
  */

  // MQB EPB_01 (0x104, DLC 8) - electronic parking brake state.
  // Not received by the 0CQ (spec_gen5_0cq §1) - block 7 is OFF in the standalone defaults.
  frame.identifier = EPB_01;                            // EPB_01 0x104
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM EPB_01.EPB_01_CRC] [REA spec §1: 0x104 not received]
  frame.data[1] = EPB_01_counter;                       // 0x30..0x3F [KM EPB_01_BZ b1[0-3], EPB_QBit_Laengsbeschleunigung b1.4, EPB_QBit_Pedalweg_Kuppl b1.5, EPB_Freig_Verzoeg_Anf b1.7] [REA: not received]
  frame.data[2] = 0xA6;                                 // [KM EPB_Verzoeg_Anf 0.048-7.968 m/s2] [REA: not received]
  frame.data[3] = 0x00;                                 // [KM -] [REA: not received]
  frame.data[4] = 0xE6;                                 // [KM EPB_Pedalweg_Kuppl 0.4 %] [REA: not received]
  frame.data[5] = 0x00;                                 // [KM -] [REA: not received]
  frame.data[6] = 0x00;                                 // [KM EPB_DAA_Randbed_erf b6.1, EPB_Fehlerstatus b6[2-3], EPB_Schalterposition b6[4-5], QBit b6.6] [REA: not received]
  frame.data[7] = 0x31;                                 // [KM EPB_Spannkraft b7[0-4] kN (17), EPB_Status b7[5-6] (1)] [REA: not received]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_104); // for 0x104

  EPB_01_counter++;
  if (EPB_01_counter > 0x3F)
  {
    EPB_01_counter = 0x30;
  }

  standaloneTx(frame);
  /*
  0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05
  */

  // MQB ESP_02 (0x101, DLC 8) - ESP brake/yaw status broadcast.
  // The 0CQ reads the lateral acceleration (b2) and the yaw rate (bits 40-53)
  // with its sign (bit 54) (OEM code: spec_gen5_0cq §3). V11.00.0: 0 g and no
  // yaw (was -0.01 g and 0.12 deg/s) - a car driving straight.
  frame.identifier = ESP_02;                            // ESP_02 0x101
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_02.ESP_02_CRC] [REA audit S6: no CRC check]
  frame.data[1] = ESP_02_counter;                       // 0x00..0x1F [KM ESP_02_BZ b1[0-3], ESP_QBit_Gierrate b1.4 (toggles with the counter), QBit_Laengsbeschl b1.5, QBit_Querb b1.6] [REA spec §3/audit S6: b1 not read, counter sig102 never read]
  frame.data[2] = 0x7F;                                 // 0 g [KM ESP_Querbeschleunigung 0.01 g -1.27] [REA spec §3: b2-0x7F signed -> 0xCED0]
  frame.data[3] = 0x0F;                                 // [KM ESP_Laengsbeschl low, 0.03125 m/s2 -16] [REA spec §3: bits 24-33 COM only, not read]
  frame.data[4] = 0x82;                                 // [KM ESP_Laengsbeschl high b4[0-1], ESC/Anschleppstart flags b4[2-6], ESP_QBit_Anf_Vert_Wank b4.7] [REA spec §3: not read]
  frame.data[5] = 0x00;                                 // 0 deg/s [KM ESP_Gierrate low, 0.01 deg/s] [REA spec §3: bits 40-53 -> 0xCECE]
  frame.data[6] = 0x00;                                 // [KM ESP_Gierrate high b6[0-5], ESP_VZ_Gierrate b6.6, ESP_Notbremsanzeige b6.7] [REA spec §3: yaw + sign bit 54 read]
  frame.data[7] = 0x00;                                 // [KM ESP_SpannungsAnf b7.0, ESP_PLA_Abbruch b7[1-3], ESP_Status_ESP_PLA b7[4-7]] [REA spec §3: not read]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_101); // for 0x101

  ESP_02_counter++;
  if (ESP_02_counter > 0x1F)
  {
    ESP_02_counter = 0x00;
  }

  standaloneTx(frame);
  /*
  0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa
  */

  // MQB ESP_21 (0x0FD, DLC 8) - ESP wheel-speed/dynamics diagnostics.
  // The 0CQ reads only b7 bits 0, 1, 4, 5 = ABS_Bremsung, ASR_Anf, EDS_Eingriff,
  // ESP_Eingriff (OEM code: spec_gen5_0cq §3; K-matrix lists Allrad_Haldex as a
  // receiver). V11.00.0: ABS_Bremsung carries absBrakingForHaldex() (the car's ABS
  // module braking, from the chassis CAN); the other three stay 0 (no intervention).
  // While our ESP_14 is present the unit IGNORES these bits for the clutch target
  // (lockpath_gen5_0cq F5): the Follow ABS release is our lock request going to 0 -
  // with Follow ABS off there is no ABS release at all.
  frame.identifier = ESP_21;      // ESP_21 0x0fd
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0x00;           // [KM ESP_21.ESP_21_CRC] [REA audit S6: no CRC check]
  frame.data[1] = ESP_21_counter; // 0x00..0x1F [KM ESP_21_BZ b1[0-3], BR_Eingriffsmoment low b1[4-7]] [REA audit S6: counter sig123 never read]
  frame.data[2] = 0x1F;           // [KM BR_Eingriffsmoment high b2[0-5] (raw-509 Nm), ESP_PLA_Bremseingriff b2.6, ESP_Diagnose b2.7] [REA spec §3: not read]
  frame.data[3] = 0x80;           // [KM ESC_Reku_Freigabe b3.0, v_Signal_Qualifier b3[1-3], ESP_Vorsteuerung b3.4, OBD_QBit_Schlechtweg b3.7=1] [REA spec §3: not read]
  frame.data[4] = 0x00;           // [KM ESP_v_Signal low, 0.01 km/h] [REA spec §3: not read]
  frame.data[5] = 0x00;           // [KM ESP_v_Signal high] [REA spec §3: not read]
  frame.data[6] = 0x00;           // [KM ASR/ESP_Tastung_passiv, ESP_Systemstatus, ASR_Schalteingriff, ..., ESP_QBit_v_Signal b6.7] [REA spec §3: not read]
  frame.data[7] = 0x00;           // no intervention [KM ABS_Bremsung b7.0, ASR_Anf b7.1, MSR_Anf b7.2, EBV b7.3, EDS_Eingriff b7.4, ESP_Eingriff b7.5] [REA spec §3: b7 bits 0/1/4/5 -> 0xCFDE/0xCFE3/0xCFE4/0xCFE0]
  if (absBrakingForHaldex())
  {
    frame.data[7] = frame.data[7] | (1 << 0); // [KM ESP_21.ABS_Bremsung] [REA spec §3: read]
  }
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0fd); // for 0x0fd (over the finished bytes)

  ESP_21_counter++;
  if (ESP_21_counter > 0x1F)
  {
    ESP_21_counter = 0x00;
  }

  standaloneTx(frame);

  /*
  0xb4,0xef,0xf8,0x49,0x1e,0xe5,0xc2,0xc0,0x97,0x19,0x3c,0xc9,0xf1,0x98,0xd6,0x61
  */
}

void Gen5_0CQ_frames25()
{
  twai_message_t frame = {};
  // MQB Kombi_01 (0x30B, DLC 8) - instrument cluster broadcast.
  // KBI_Kilometerstand (odometer), KBI_Geschw_Anzeige (displayed speed), warning lamps.
  // The 0CQ reads only b2 bit 7 = KBI_Handbremse (OEM code: spec_gen5_0cq §3,
  // and only while ESP_20 b1 bits 4-5 are not 3). V11.00.0: it carries
  // handbrakeForHaldex() ("Follow Handbrake" + wire or the car's CAN); 0 = released.
  // While our ESP_14 is present the unit ignores it for the clutch target anyway
  // (lockpath_gen5_0cq F5) - the Follow Handbrake release is our lock request going to 0.
  // NOTE: our ESP_20 below sends b1[4-5] = 3 (the counter runs 0x30..0x3F =
  // BR_Systemart "ESP_mit_integrierter_EPB"), and spec §3 says the 0CQ only uses
  // KBI_Handbremse while ESP_20 b1[4-5] != 3 (and cal 0xC0B6CF = 1) - so with our
  // own ESP_20 this bit is probably ignored by the unit (row not re-audited).
  frame.identifier = KOMBI_01; // Kombi_01 0x30B
  frame.data_length_code = 8;  // DLC 8
  frame.data[0] = 0x10;        // [KM KBI_ABS/ESP/BKL/Airbag_Lampe b0[0-3]=0, KBI_SILA_gueltig b0.4=1, ...] [REA spec §3: not read]
  frame.data[1] = 0x20;        // BZ held at 0 [KM Kombi_01_BZ b1[0-3], KBI_Anzeigestatus_GRA b1[5-6]=1] [REA spec §3: not read]
  frame.data[2] = 0x02;        // [KM KBI_MFA_v_Einheit_01 b2.1=1, KBI_Handbremse b2.7=0] [REA spec §3: only b2.7 -> 0xCFE2, gated by ESP_20 b1[4-5] != 3]
  if (handbrakeForHaldex())
  {
    frame.data[2] = frame.data[2] | (1 << 7); // [KM Kombi_01.KBI_Handbremse] [REA spec §3: read, see gate above]
  }
  frame.data[3] = 0x00;        // (not odometer) [KM KBI_V_Digital low] [REA spec §3: not read]
  frame.data[4] = 0x0C;        // [KM KBI_V_Digital high b4.0, PLA/NV/LIM display flags b4[1-5]] [REA spec §3: not read]
  frame.data[5] = 0x00;        // [KM KBI_Audioabsenkung_MIB b5[0-1]] [REA spec §3: not read]
  frame.data[6] = 0x00;        // [KM KBI_angez_Geschw low, 0.32 km/h] [REA spec §3: not read]
  frame.data[7] = 0x24;        // [KM KBI_angez_Geschw high b7[0-1], KBI_Einheit_Tacho b7.2, ACC/SWA flags, KBI_Systemstatus b7.7] [REA spec §3: not read]
  standaloneTx(frame);
}

void Gen5_0CQ_frames100()
{
  twai_message_t frame = {};
  // MQB ESP_23 (0x5BE, DLC 8) - longitudinal/lateral acceleration, tyre data.
  // BR_Laengsbeschleunigung (longitudinal G), BR_Querbeschleunigung (lateral G), BR_Tire_Circumference.
  frame.identifier = ESP_23;                            // ESP_23 0x5be - this is fixed in Savvy but CHKS in Kmatrix?
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_23.ESP_23_CRC] [REA audit R6: 0x5BE not in the 0CQ or VAQ RX table]
  frame.data[1] = ESP_23_counter;                       // [KM ESP_23_BZ b1[0-3], ESP_Gierrate_Offset_2 low b1[4-7]] [REA: not received]
  frame.data[2] = 0xBF;                                 // [KM ESP_Gierrate_Offset_2 high b2[0-6] (0.01-10.23 deg/s), ESP_Lenkwinkel_Offset low b2.7] [REA: not received]
  frame.data[3] = 0x7F;                                 // [KM ESP_Lenkwinkel_Offset high (0.1-25.5 deg)] [REA: not received]
  frame.data[4] = 0x00;                                 // [KM BR_Reifenumfang_sekundaer low, mm] [REA: not received]
  frame.data[5] = 0x00;                                 // [KM BR_Reifenumfang_sekundaer high b5[0-3], BR_QBit_Reifenumfang_sekundaer b5.4] [REA: not received]
  frame.data[6] = 0x7C;                                 // [KM ESP_Querbeschleunigung_Offset b6[2-7] (0.01-0.3 g)] [REA: not received]
  frame.data[7] = 0x78;                                 // [KM ESP_Laengsbeschleunigung_Offset (0.03125-3.9375 m/s2)] [REA: not received]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_5be); // for 0x5be

  ESP_23_counter++;
  if (ESP_23_counter > 0x1F)
  {
    ESP_23_counter = 0x00;
  }

  standaloneTx(frame);
  /*
    0xc9,0x21,0x6f,0x63,0xd2,0x42,0x6a,0x77,0x4a,0x3d,0xb0,0x62,0x9f,0x38,0xcd,0x5c
    */

  // MQB Parkhilfe_04 (0x54B, DLC 8) - park-assist module state broadcast.
  frame.identifier = Parkhilfe_04; // Parkhilfe_04 0x54B
  frame.data_length_code = 8;      // DLC 8
  frame.data[0] = 0x00;            // [KM -] [REA audit R6: 0x54B not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x00;            // [KM PH_Verschmutzungsmeldung b1[4-7]] [REA: not received]
  frame.data[2] = 0x00;            // [KM PH_Aufschaltursache b2[0-4], PH_Ton_Ausgabe b2[5-7]] [REA: not received]
  frame.data[3] = 0x00;            // [KM PH_Ton_Pausenlaenge] [REA: not received]
  frame.data[4] = 0x00;            // [KM -] [REA: not received]
  frame.data[5] = 0x00;            // [KM -] [REA: not received]
  frame.data[6] = 0x00;            // [KM PH_Ton_Richtung b6[1-3], PH_Ton_Lautstaerke b6[4-6], BCM_WAH_Meldung low b6.7] [REA: not received]
  frame.data[7] = 0x24;            // [KM BCM_WAH_Meldung high b7[0-1], PDC_Charisma_Status b7[2-3], PDC_Charisma_FahrPr b7[4-7]] [REA: not received]
  standaloneTx(frame);

  // MQB Gateway_72 (0x3DB, DLC 8) - gateway routing/diagnostic broadcast.
  frame.identifier = GATEWAY_72; // Gateway_72 0x3DB
  frame.data_length_code = 8;    // DLC 8
  frame.data[0] = 0x50;          // [KM Gateway_72 *_alt timeout flags (BCM_01/SMLS_01/ZV_02/Wischer_01/...)] [REA audit R6: 0x3DB not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x80;          // [KM WFS/Licht/ZV flags, BCM1_LDS_Stellung low b1.7] [REA: not received]
  frame.data[2] = 0x00;          // [KM BCM1_LDS_Stellung high, Verdeck/door flags] [REA: not received]
  frame.data[3] = 0x00;          // [KM door/wiper flags, AAG_Anhaenger_erkannt b3.4] [REA: not received]
  frame.data[4] = 0x05;          // [KM KL_Thermomanagement b4[0-1], WFS_Schluessel_Fahrberecht b4[2-5], ...] [REA: not received]
  frame.data[5] = 0x10;          // [KM ZV_verriegelt_soll b5[2-3], ZV_Schluessel_Zugang b5[4-7], ...] [REA: not received]
  frame.data[6] = 0x01;          // [KM WFS_ID_Geb_autorisiert b6.0, BH_Fernlicht/Blinker b6[1-3], BCM1_OBD_FStatus_ATemp b6[4-7]] [REA: not received]
  frame.data[7] = 0x78;          // [KM BCM1_Aussen_Temp_ungef 0.5-50 degC (10 degC)] [REA: not received]
  standaloneTx(frame);

  // MQB Getriebe_14 (0x3C8, DLC 8) - transmission slow broadcast (Charisma, drag torque, launch).
  frame.identifier = GETRIEBE_14; // Getriebe_14 0x3C8
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0x00;           // [KM -] [REA audit R6: 0x3C8 not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x00;           // [KM GE_OBD_AbsperrVent b1[4-7]] [REA: not received]
  frame.data[2] = 0x54;           // [KM GE_amax_moeglich low, 0.024-2.016 m/s2] [REA: not received]
  frame.data[3] = 0x24;           // [KM GE_amax_moeglich high b3.0, GE_Charisma_FahrPr b3[1-4], GE_Charisma_Status b3[5-6], WFS b3.7] [REA: not received]
  frame.data[4] = 0x00;           // [KM GE_Verlustmoment, Nm] [REA: not received]
  frame.data[5] = 0x60;           // [KM Freilauf_Charisma_FahrPr b5[0-3], Freilauf_Charisma_Status b5[4-5], WFS b5[6-7]] [REA: not received]
  frame.data[6] = 0x01;           // [KM GE_Zustand_Kuppltemp b6[0-1], GE_LaunchControl b6.3, GE_Heizwunsch b6[4-5], ...] [REA: not received]
  frame.data[7] = 0x51;           // [KM GE_Sumpftemperatur -58 degC (23 degC)] [REA: not received]
  standaloneTx(frame);

  // MQB Motor_14 (0x3BE, DLC 8) - start/stop subsystem state broadcast.
  // MO_StSt_Status (state machine), MO_StSt_Restart (restart event), MO_StSt_Stop (stop event).
  frame.identifier = MOTOR_14;                          // Motor_14 0x3BE
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM Motor_14.Motor_14_CRC] [REA 0CQ audit S6: no CRC check]
  frame.data[1] = MOTOR_14_counter;                     // 0x10..0x1F [KM Motor_14_BZ b1[0-3], MO_StartStopp_Status b1[4-5]=1, _Wiederstart b1.6, _Motorstopp b1.7] [REA spec §3: not read]
  frame.data[2] = 0xE6;                                 // [KM MO_Freig_Reku b2[0-1], MO_Kl_75 b2.2, MO_Kl_50 b2.3, MO_Gangposition b2[4-7]=14 'undefined'] [REA spec §3: b2[4-7] = gear, used only if Getriebe_11 is missing (0xD->0xFF, >8->0); VAQ getter not traced]
  frame.data[3] = 0x01;                                 // old "affects on/off" [KM MO_StartStopp_Fahrerwunsch b3[0-1]=1, MO_Fahrer_bremst b3.4, MO_QBit_Fahrer_bremst b3.5, MO_BLS b3.6] [REA spec §3: b3 bits 4/5 COM only, not read by the 0CQ]
  frame.data[4] = 0xC8;                                 // [KM MO_Timeout_ESP b4.0, MO_Aussp_Anlass b4.3, MO_Kuppl_schalter b4.5=0, MO_Interlock b4.6, MO_Motor_laeuft b4.7] [REA spec §3: b4.5 -> 0xCFF3 = (bit != 1)]
  frame.data[5] = 0x80;                                 // [KM MO_Kickdown b5.0, ..., MO_PTC_Status low b5.7] [REA spec §3: not read]
  frame.data[6] = 0x00;                                 // [KM MO_PTC_Status high, MO_QBit_Gangposition b6.2, MO_Signalquelle_Gangposition b6.3, ...] [REA spec §3: not read]
  frame.data[7] = 0x80;                                 // [KM MO_FMAus_Startvariante, MO_Zylinderabschaltung, MO_StartVorauss_erfuellt b7[6-7]] [REA spec §3: not read]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_3be); // for 0x3be

  MOTOR_14_counter++;
  if (MOTOR_14_counter > 0x1F)
  {
    MOTOR_14_counter = 0x10;
  }

  standaloneTx(frame);
  /*
  0x1f,0x28,0xc6,0x85,0xe6,0xf8,0xb0,0x19,0x5b,0x64,0x35,0x21,0xe4,0xf7,0x9c,0x24
  */

  // MQB ESP_07 (0x392, DLC 8) - ESP brake-event/intervention diagnostics.
  frame.identifier = ESP_07;                            // ESP_07 0x392
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_07.ESP_07_CRC] [REA 0CQ audit S6: no CRC check]
  frame.data[1] = ESP_07_counter;                       // 0x20..0x2F [KM ESP_07_BZ b1[0-3], ESP_ACC_LDE b1.4, ESP_Allrad_Antrieb b1.5=0, ESP_Codierung_ADS b1[6-7]] [REA spec §3: not read]
  frame.data[2] = 0x00;                                 // [KM ESP_RTA_HL 0.0488 % -6.2] [REA spec §3: not read]
  frame.data[3] = 0x00;                                 // [KM ESP_RTA_HR] [REA spec §3: not read]
  frame.data[4] = 0x00;                                 // [KM ESP_RTA_VR] [REA spec §3: not read]
  frame.data[5] = 0x00;                                 // [KM OBD_Fehler_Radsensor_HL b5[0-3], _HR b5[4-7]] [REA spec §3: not read]
  frame.data[6] = 0x00;                                 // [KM OBD_Fehler_Radsensor_VL b6[0-3], _VR b6[4-7]] [REA spec §3: not read]
  frame.data[7] = 0x00;                                 // [KM ESP_Qualifizierung_Antriebsart b7.0, ..., ESP_Rollenmodus_Deaktivieren b7.6=0] [REA spec §3: b7.6 only, used with engine speed in FUN_c4320c; VAQ getter not traced]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_392); // for 0x392

  ESP_07_counter++;
  if (ESP_07_counter > 0x2F) // V11.00.0: was "> 0x20 -> 0x2F", which ran backwards and stuck at 0x2F (spec_gen5_0cq D15; harmless, the 0CQ doesn't read it)
  {
    ESP_07_counter = 0x20; // counter runs 0x20..0x2F
  }
  standaloneTx(frame);
  /*
   0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91
   */

  // MQB ESP_29 (0x18C, DLC 8) - ESP slow-rate diagnostic broadcast.
  frame.identifier = ESP_29;  // ESP_29 0x18C
  frame.data_length_code = 8; // DLC 8
  frame.data[0] = 0x00;       // [KM - (ESP_29 has no CRC in the K-matrix)] [REA audit R6: 0x18C not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x20;       // held (no roll seen in SavvyCAN) [KM - b1[0-3] (no BZ), ESP_Monitoring_Gierrate b1[4-6]=2, ESP_Monitoring_Laengsb low b1.7] [REA: not received]
  frame.data[2] = 0x59;       // [KM ESP_Monitoring_Laengsb high b2[0-1], _Lenkwinkel b2[2-4], _Querb b2[5-7]] [REA: not received]
  frame.data[3] = 0x00;       // [KM OBD_Fehler_Bremsdruck b3[0-3]] [REA: not received]
  frame.data[4] = 0x00;       // [KM -] [REA: not received]
  frame.data[5] = 0x00;       // [KM -] [REA: not received]
  frame.data[6] = 0x00;       // [KM -] [REA: not received]
  frame.data[7] = 0x00;       // [KM -] [REA: not received]
  standaloneTx(frame);
}

void Gen5_0CQ_frames200()
{
  twai_message_t frame = {};
  // PQ Kombi_2 (0x420, DLC 8) - cluster temps (vw_pq.dbc: Kombi_2), same bytes as the
  // Gen4 / 0AY copy. Transmit currently disabled (commented out below).
  // [KM MQB: - (PQ-only ID)] [REA audit R6: 0x420 not in the 0CQ RX table] - byte names are vw_pq Kombi_2.
  frame.identifier = mKombi_2; // Kombi_2 0x420
  frame.data_length_code = 8;  // DLC 8
  frame.data[0] = 0x4C;        // Kuehlmitteltemp (coolant * 0.75 - 48 degC)
  frame.data[1] = 0x86;        // Oeltemperatur (oil temp)
  frame.data[2] = 0x85;        // Aussentemperatur_gefiltert (outside-air filtered)
  frame.data[3] = 0x00;        // Aussentemperatur_ungefiltert (outside-air raw)
  frame.data[4] = 0x00;        // reserved
  frame.data[5] = 0x30;        // status
  frame.data[6] = 0xFF;        // reserved
  frame.data[7] = 0x04;        // reserved / counter
  // standaloneTx(frame);
}

void Gen5_0CQ_frames1000()
{
  twai_message_t frame = {};
  // MQB Motor_07 (0x640, DLC 8) - engine slow-rate diagnostics broadcast.
  frame.identifier = MOTOR_07; // Motor_07 0x640, 1000 ms
  frame.data_length_code = 8;  // DLC 8
  frame.data[0] = 0xA0;        // (no CRC in KM) [KM Motor_07 QBit_Ansaugluft/Oel/Kuehlmittel_Temp b0[0-2], KL15_Abschaltempfehlung b0.3, ...] [REA: 0CQ not received (audit R6); VAQ in RX table (audit §4), getter not traced]
  frame.data[1] = 0x5A;        // [KM MO_Ansaugluft_Temp 0.75-48 degC] [REA: as b0]
  frame.data[2] = 0x56;        // [KM MO_Oel_Temp -60 degC] [REA: as b0]
  frame.data[3] = 0xA3;        // [KM MO_Kuehlmittel_Temp 0.75-48 degC] [REA: as b0]
  frame.data[4] = 0x80;        // [KM MO_Hoeheninfo 0.00781] [REA: as b0]
  frame.data[5] = 0xA0;        // [KM MO_Kennfeldk b5.0, MO_Versionsinfo_02 b5[1-5], QBit_Hoeheninfo b5.6, Getriebe_kuehlen b5.7] [REA: as b0]
  frame.data[6] = 0x59;        // [KM MO_Mom_Traegheit_02 b6[0-4], MO_Heizungspumpenansteuerung b6[5-7]] [REA: as b0]
  frame.data[7] = 0x01;        // [KM Heizungspumpe high b7.0, MO_SpannungsAnf b7.1, MO_Nachlaufzeit_Heizungspumpe b7[2-7]] [REA: as b0]
  standaloneTx(frame);

  frame.identifier = CHARISMA_01; // Charisma_01 0x385
  frame.data_length_code = 8;     // DLC 8 no effect from any
  frame.data[0] = 0x00;           // (no CRC in KM) [KM Charisma_01 CHA_Ziel_FahrPr_AGA b0[0-3], _ESP b0[4-7]] [REA: 0CQ not received (audit R6); VAQ in RX table (audit §4), getter not traced]
  frame.data[1] = 0x00;           // [KM CHA_Ziel_FahrPr_Freilauf b1[0-3], CHA_Fahrer_Umschaltung b1.6, _BMA b1.7] [REA: as b0]
  frame.data[2] = 0x22;           // [KM CHA_Ziel_FahrPr_MO b2[0-3]=2, _GE b2[4-7]=2] [REA: as b0]
  frame.data[3] = 0x02;           // [KM CHA_Ziel_FahrPr_ALR b3[0-3]=2 (Haldex), _MO_BZS b3[4-7]] [REA: as b0]
  frame.data[4] = 0x02;           // [KM CHA_Ziel_FahrPr_DR b4[0-3]=2, CHA_Ziel_FahrPr_VAQ b4[4-7]=0 'keine_Funktion'] [REA: as b0]
  frame.data[5] = 0x20;           // [KM CHA_Ziel_FahrPr_AFS b5[0-3], _RGS b5[4-7]] [REA: as b0]
  frame.data[6] = 0x02;           // [KM CHA_Ziel_FahrPr_EPS b6[0-3], _ACC b6[4-7]] [REA: as b0]
  frame.data[7] = 0x02;           // [KM CHA_Ziel_FahrPr_SAK b7[0-3], _MO_StSt b7[4-7]] [REA: as b0]
  standaloneTx(frame);

  // MQB Systeminfo_01 (0x585, DLC 8) - system identification/info broadcast.
  frame.identifier = SYSTEMINFO_01; // Systeminfo_01 0x585
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = 0x84;             // (no CRC in KM) [KM Systeminfo_01 SI_Sammel_SG_Fehler b0[0-5], SI_P_Mode_gueltig b0.6, SI_Diagnose_Aktiv b0.7] [REA spec §3: not read]
  frame.data[1] = 0x3C;             // [KM SI_QRS_Mode b1.0, SI_T_Mode b1.1, SI_NWDF b1.2=1, SI_NWDF_gueltig b1.3=1, SI_Sammelfehler b1.4=1, GW_KD_Fehler b1.5=1, ...] [REA spec §3: b1 bits 2/3 only, monitor-enable (FUN_c20236/c4b482); VAQ getter not traced]
  frame.data[2] = 0x00;             // [KM SI_BUS_01..08] [REA spec §3: not read]
  frame.data[3] = 0x7F;             // [KM SI_BUS_09..15] [REA spec §3: not read]
  frame.data[4] = 0x14;             // [KM SI_Bus_Identifikation] [REA spec §3: not read]
  frame.data[5] = 0x00;             // [KM -] [REA spec §3: not read]
  frame.data[6] = 0x00;             // [KM -] [REA spec §3: not read]
  frame.data[7] = 0x00;             // [KM -] [REA spec §3: not read]
  standaloneTx(frame);

  // MQB Motor_Code_01 (0x641, DLC 8) - engine code / identification broadcast.
  // The 0CQ reads b1 bits 4-5 = MO_Faktor_Momente (1/2/3), which MULTIPLIES the
  // Motor_11 torque, and b4 bits 4-7 once at start-up (must not be 0) (OEM code:
  // spec_gen5_0cq §3). V11.00.0: the factor is now set on purpose (= 1) instead
  // of only being 1 because the counter happened to run 0x10..0x1F (spec D18),
  // and the duplicated header lines are gone (D16).
  frame.identifier = MOTOR_CODE_01; // Motor_Code_01 0x641
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = 0x00;             // [KM Motor_Code_01.Motor_Code_01_CRC] [REA audit S6: no CRC check]
  frame.data[1] = (1 << 4) | (MOTOR_CODE_01_counter & 0x0F); // [KM Motor_Code_01_BZ b1[0-3], MO_Faktor_Momente_02 b1[4-5]=1, MO_Hybridfahrzeug b1[6-7]=0] [REA audit A20/S15: b1[4-5] multiplies the Motor_11 torque]
  frame.data[2] = 0x2B;             // [KM MO_Code] [REA spec §3: not read]
  frame.data[3] = 0x53;             // [KM MO_Getriebe_Code b3[0-5]=19 DQ250, MO_StartStopp_Codiert b3.6=1, MO_Anzeige_StSt_gueltig b3.7] [REA spec §3: not read]
  frame.data[4] = 0x14;             // [KM MO_Anzahl_Zyl b4[0-3]=4, MO_Kraftstoffart b4[4-7]=1 Benzin] [REA audit S15: b4[4-7] latched once -> 0xCEF8 = 1 (!=0) / 2 (=0)]
  frame.data[5] = 0x14;             // [KM MO_Hubraum b5[0-6] 0.1 l (2.0 l), MO_Ansaugsystem b5.7=0 Turbo] [REA spec §3: not read]
  frame.data[6] = 0xD7;             // [KM MO_Leistung low (kW)] [REA spec §3: not read]
  frame.data[7] = 0x24;             // [KM MO_Leistung high b7.0 (215 kW), MO_OBD_Typ b7[1-2], MO_DPF_verbaut b7.3, TSK_Codierung b7[4-6]] [REA spec §3: not read]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_641); // V11.00.0: real CRC (was left 0). The 0CQ checks none, the car's other modules may

  MOTOR_CODE_01_counter++;
  if (MOTOR_CODE_01_counter > 0x1F)
  {
    MOTOR_CODE_01_counter = 0x10;
  }

  standaloneTx(frame);
  /*
  0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47
  */

  // MQB ESP_20 (0x65D, DLC 8) - ESP slow diagnostic broadcast incl. tyre circumference.
  frame.identifier = ESP_20;                            // ESP_20 0x65D
  frame.data_length_code = 8;                           // DLC 8 (no effect from any byte)
  frame.data[0] = 0x00;                                 // [KM ESP_20.ESP_20_CRC] [REA 0CQ audit S6: no CRC check]
  frame.data[1] = ESP_20_counter;                       // 0x30..0x3F [KM ESP_20_BZ b1[0-3], BR_Systemart b1[4-5]=3 'ESP_mit_integrierter_EPB', ESP_SpannungsAnf_02 b1[6-7]] [REA spec §3/§8.8: b1[4-5] read (0CQ + VAQ); 3 = gate that disables the Kombi_01 handbrake flag]
  frame.data[2] = 0x2B;                                 // [KM ESP_Zaehnezahl (43)] [REA spec §3: not read]
  frame.data[3] = 0x10;                                 // [KM ESP_Charisma_FahrPr b3[0-3], ESP_Charisma_Status b3[4-5]=1, Wiederstart_Anz b3[6-7]] [REA spec §3: not read]
  frame.data[4] = 0x00;                                 // [KM ESP_Wiederstart/Stoppverbot_Anz flags] [REA spec §3: not read]
  frame.data[5] = 0x00;                                 // [KM Stoppverbot_Anz, ESP_Dachrelingsensor b5[2-3], HDC_Charisma_FahrPr low b5[5-7]] [REA spec §3: not read]
  frame.data[6] = 0xE2;                                 // [KM HDC_Charisma_Status b6[1-2], BR_QBit_Reifenumfang b6.3=0, BR_Reifenumfang low b6[4-7]] [REA spec §3: bits 52-63 read; b6.3 COM only]
  frame.data[7] = 0x79;                                 // 0x79E = 1950 mm [KM BR_Reifenumfang high, mm] [REA spec §3: tyre circumference -> rolling radius 0xCEBE = mm x1024/6283]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_65d); // for 0x65d

  ESP_20_counter++;
  if (ESP_20_counter > 0x3F)
  {
    ESP_20_counter = 0x30;
  }

  standaloneTx(frame);
  /*
  0xac,0xb3,0xab,0xeb,0x7a,0xe1,0x3b,0xf7,0x73,0xba,0x7c,0x9e,0x06,0x5f,0x02,0xd9
  */

  // MQB Diagnose_01 (0x6B2, DLC 8) - generic diagnostic broadcast.
  frame.identifier = DIAGNOSE_01; // Diagnose_01 0x6B2
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0x30;           // (no CRC in KM) [KM Diagnose_01.DGN_Verlernzaehler] [REA spec §3: b0 drive-cycle counter (FUN_c4c198), fault memory only - not control]
  frame.data[1] = 0x4D;           // [KM KBI_Kilometerstand bits 8-27, km] [REA spec §3: mileage stamp for fault memory (FUN_c1c582)]
  frame.data[2] = 0x58;           // [KM KBI_Kilometerstand] [REA spec §3: as b1]
  frame.data[3] = 0xA2;           // [KM KBI_Kilometerstand high b3[0-3], UH_Jahr low b3[4-7] (+2000)] [REA spec §3: fault-memory time stamp]
  frame.data[4] = 0x89;           // [KM UH_Jahr high b4[0-2], UH_Monat b4[3-6], UH_Tag low b4.7] [REA spec §3: time stamp]
  frame.data[5] = 0x85;           // [KM UH_Tag high b5[0-3], UH_Stunde low b5[4-7]] [REA spec §3: time stamp]
  frame.data[6] = 0x3F;           // car toggles 3F/BF [KM UH_Stunde high b6.0, UH_Minute b6[1-6], UH_Sekunde low b6.7] [REA spec §3: time stamp]
  frame.data[7] = 0x30;           // car steps 2D,2D,2E,2E.. [KM UH_Sekunde high b7[0-4], Vehicle_Driving_Cycle b7.5, Kombi_02_alt b7.6, Uhrzeit_01_alt b7.7] [REA spec §3: time stamp]
  standaloneTx(frame);

  // MQB Kombi_02 (0x6B7, DLC 8) - instrument cluster slow-rate broadcast.
  frame.identifier = KOMBI_02; // Kombi_02 0x6B7
  frame.data_length_code = 8;  // DLC 8
  frame.data[0] = 0x4D;        // (no CRC in KM) [KM Kombi_02.KBI_Kilometerstand bits 0-19, km] [REA spec §3: not read]
  frame.data[1] = 0x58;        // [KM KBI_Kilometerstand] [REA spec §3: not read]
  frame.data[2] = 0xF2;        // [KM KBI_Kilometerstand high b2[0-3], KBI_Standzeit_02 low b2[4-7], s] [REA spec §3: bits 20-36 read ONCE at start, <= 0x1FFFC seeds the clutch-temperature model 0xCEF6]
  frame.data[3] = 0xEE;        // [KM KBI_Standzeit_02] [REA spec §3: as b2]
  frame.data[4] = 0x04;        // standing time 20207 s [KM KBI_Standzeit_02 high b4.0, KBI_Reserve_Warnung_Sek b4.6, KBI_RDK_Kalibrier_Anf b4.7] [REA spec §3: bit 36 = last Standzeit bit]
  frame.data[5] = 0x2B;        // [KM KBI_Inhalt_Tank b5[0-6] l, KBI_FStatus_Tank b5.7] [REA spec §3: not read]
  frame.data[6] = 0x00;        // [KM KBI_aktive_Laengsfunktion b6[0-2], ..., KBI_QBit_Aussen_Temp_gef b6.7] [REA spec §3: not read]
  frame.data[7] = 0x78;        // [KM KBI_Aussen_Temp_gef 0.5-50 degC (10 degC)] [REA spec §3: not read]
  standaloneTx(frame);
}

// =============================================================================
// Gen5 (0AY) Standalone Frames
// The 0AY (0AY907554F) is a PQ unit - PQ frame set, feedback Allrad_1 0x2C0 -
// with the same lock request as Gen4 0BR: Bremse_4 (0x2A0) byte 0 (OEM code:
// spec_gen5_0ay §1/§2). It receives 16 broadcast frames (spec §3); none has a
// counter or checksum check. Bremse_8 0x1AC, Bremse_11 0x5B7 and Kombi_2 0x420
// are NOT received by the 0AY - their blocks default OFF (V11.00.0).
// V11.00.13 per-byte tags: [KM msg.signal scale] = vw_pq.dbc (PQ35/46 KMatrix
// naming), [REA ...] = what the 0AY's own code does with the byte - sources
// leaf_trace/audit_gen5_0ay.md (overrules) + spec_gen5_0ay.md §1/§3 (getters,
// audit #31/#32 CONFIRMED for sw7521). "not stored" = beyond the bytes the unit
// copies (spec §1 table), so it can never be read. sw7543 (0AY907554F->M) also
// stores Motor_5 b1-6 / Bremse_1 b2-7 and reads Motor_5 b6.3 + Bremse_1 b7.5 (#8).
// =============================================================================
void Gen5_0AY_frames10()
{
  twai_message_t frame = {};
  // PQ LW_1 / mLW_1 (0x0C2, DLC 8) - steering-angle replay recorded from a real
  // car (about 1.5 deg, straight ahead). The 0AY reads b0-b1 (angle, b1.7 sign)
  // and b4; a static frame would also do (spec_gen5_0ay §5).
  frame.identifier = mLW_1;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  // mLW_1_counter is shared with Gen2, which steps it in 0x10s: mask it to the 16-row
  // table so a generation change at runtime can't read past lws2 (V11.00.8)
  mLW_1_counter = mLW_1_counter & 0x0F;
  frame.data[0] = lws2[mLW_1_counter][0]; // [KM Lenkwinkel_1.LW1_LRW low, 15 bit 0.04375 deg] [REA 0AY: steering angle (sig 120) -> 0xCE4C]
  frame.data[1] = lws2[mLW_1_counter][1]; // [KM LW1_LRW bits 8-14 + b1.7 LW1_LRW_Sign] [REA 0AY: angle + sign (sig 121)]
  frame.data[2] = lws2[mLW_1_counter][2]; // [KM LW1_Lenk_Gesch low, 0.04375 deg/s] [REA 0AY: not read]
  frame.data[3] = lws2[mLW_1_counter][3]; // [KM LW1_Lenk_Gesch high + b3.7 LW1_Gesch_Sign] [REA 0AY: not read]
  frame.data[4] = lws2[mLW_1_counter][4]; // [KM LW1_ID] [REA 0AY: read in FUN_c4a69c (sig 123)]
  frame.data[5] = lws2[mLW_1_counter][5]; // [KM b5.0 LW1_Initquelle, b5.1-2 LW1_Status, b5.3 Sta_KL30, b5.4-7 LW1_Zaehler] [REA 0AY: status getter, unused; counter not read]
  frame.data[6] = lws2[mLW_1_counter][6]; // [KM LW1_Kodier] [REA 0AY: not stored (6 bytes)]
  frame.data[7] = lws2[mLW_1_counter][7]; // [KM LW1_CRC] [REA 0AY: not stored]

  mLW_1_counter++;
  if (mLW_1_counter > 15)
    mLW_1_counter = 0;
  standaloneTx(frame);

  // Steady wheel / vehicle speed for Bremse_1 and Bremse_3, in 0.01 km/h.
  // The car's real speed when OpenHaldex has a chassis bus, otherwise a fixed
  // 10.00 km/h (about what the pre-V11 frames sent). Same on all four wheels:
  // no fake slip - the lock request is Bremse_4 (spec_gen5_0ay §5 / §7 #4).
  uint16_t wheelSpeed = 1000; // 10.00 km/h when no chassis speed is available
  if (hasCANChassis)
  {
    uint16_t chassisSpeed = receivedVehicleSpeed; // km/h from the car
    if (chassisSpeed > 326)
    {
      chassisSpeed = 326; // top of the 15-bit 0.01 km/h range
    }
    wheelSpeed = chassisSpeed * 100;
  }
  uint16_t wheelSpeedWord = wheelSpeed << 1; // 15-bit value sits above bit 0 of each word

  // PQ Bremse_1 (0x1A0, DLC 8) - ABS/ESP main broadcast (vw_pq.dbc: Bremse_1).
  // The 0AY reads b0.0, b0.2, b0.3, b0.4 and b1.3 (spec_gen5_0ay §3/§5).
  // Before V11 b0 was 0x20 (BR1_ASR_Ongr) and b1 0x40 - now all intervention
  // flags off, except the real ABS-braking bit carried from the car.
  frame.identifier = BRAKES1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Bremse_1 b0.0 BR1_ASR_Anf, b0.2 BR1_ABS_Brems, b0.3 EDS_Ongr, b0.4 ESP_Ongr] [REA 0AY audit #10: b0.2 -> 0xCF50 (state 2 with BLS), b0.4 -> 0xCF52, b0.0/b0.3 -> 0xCF55/56]
  if (absBrakingForHaldex())
  {
    frame.data[0] = frame.data[0] | (1 << 2); // b0.2 BR1_ABS_Brems - ABS module is braking
  }
  frame.data[1] = 0x00; // [KM b1.0-2 lamps, b1.3 BR1_Lichtschalt, b1.4 StaDruckschw] [REA 0AY: b1.3 getter only (sig 119)]
  if (brakeForHaldex())
  {
    frame.data[1] = frame.data[1] | (1 << 3); // b1.3 BR1_Lichtschalt - brake-light switch
  }
  frame.data[2] = (uint8_t)(wheelSpeedWord & 0xFF); // [KM b2.0 BR1_BKV_active, b2.1-7 BR1_Rad_kmh low 0.01 km/h] [REA 0AY: not stored (2 bytes; sw7543 stores, no reader)]
  frame.data[3] = (uint8_t)(wheelSpeedWord >> 8);   // [KM BR1_Rad_kmh high] [REA 0AY: not stored]
  frame.data[4] = 0xFE;                             // [KM BR1_ASRMo_sl 0.39 %] no reduction [REA 0AY: not stored]
  frame.data[5] = 0xFE;                             // [KM BR1_ASRMo_fa / BR1_MSR_Mo_inv 0.39 %] [REA 0AY: not stored]
  frame.data[6] = 0x00;                             // [KM BR1_MSR_Mo 0.39 %] [REA 0AY: not stored]
  frame.data[7] = BRAKES1_counter;                  // [KM b7.0-3 BR1_Zaehler, b7.4 BR1_ASR_ESP, b7.5 ESPASR_passive, b7.6-7] 10..31 -> b7.4 toggles, b7.5 never set [REA 0AY: not stored; sw7543 reads b7.5 (FUN_c4b31c, audit F6)]
  if (++BRAKES1_counter > 0x1F)
    BRAKES1_counter = 10;
  standaloneTx(frame);

  // PQ Bremse_3 (0x4A0, DLC 8) - per-wheel speeds (vw_pq.dbc: Bremse_3).
  // Each wheel is a 16-bit little-endian word, speed in bits 1-15 (0.01 km/h).
  // Was lock-scaled before V11 (fake rear>front slip that changed with lock).
  frame.identifier = BRAKES3_ID;
  frame.data_length_code = 8;
  frame.data[0] = (uint8_t)(wheelSpeedWord & 0xFF); // [KM Bremse_3 b0.0 Frei, b0.1-7 Radgeschw__VL_4_1 low 0.01 km/h] [REA 0AY: word>>1 (sig 93) -> vehicle speed 0xCDA0, DID 0x2BF0]
  frame.data[1] = (uint8_t)(wheelSpeedWord >> 8);   // [KM Radgeschw__VL_4_1 high] [REA 0AY: VL]
  frame.data[2] = (uint8_t)(wheelSpeedWord & 0xFF); // [KM b2.0 Frei, b2.1-7 Radgeschw__VR_4_1 low] [REA 0AY: VR (sig 94)]
  frame.data[3] = (uint8_t)(wheelSpeedWord >> 8);   // [KM Radgeschw__VR_4_1 high] [REA 0AY: VR]
  frame.data[4] = (uint8_t)(wheelSpeedWord & 0xFF); // [KM b4.0 Frei, b4.1-7 Radgeschw__HL_4_1 low] [REA 0AY: HL (sig 95)]
  frame.data[5] = (uint8_t)(wheelSpeedWord >> 8);   // [KM Radgeschw__HL_4_1 high] [REA 0AY: HL]
  frame.data[6] = (uint8_t)(wheelSpeedWord & 0xFF); // [KM b6.0 Frei, b6.1-7 Radgeschw__HR_4_1 low] [REA 0AY: HR (sig 96)]
  frame.data[7] = (uint8_t)(wheelSpeedWord >> 8);   // [KM Radgeschw__HR_4_1 high] [REA 0AY: HR; avoid init marker 0xFF88]
  standaloneTx(frame);

  // PQ Bremse_4 (0x2A0, DLC 8) - THE LOCK REQUEST (OEM code: spec_gen5_0ay §2).
  // Byte 0: 0x7F = clutch open, 0x80 + n = n x 112 torque request, 0xFD = max.
  // 0xFE = hold (5 ms routine) or capacity 0xCD34 (10 ms copy) on the 0AY - never
  // used - and 0x00-0x7E / 0xFF are ignored, so 100 % is
  // 0xFD. vagLockRequestByte() sends 0x7F whenever a lock gate is closed - ABS
  // braking, handbrake (Follow Handbrake), speed / throttle settings - which
  // a valid Bremse_4 needs, because it outranks the unit's own clutch-open.
  // Before V11 this was adj(0x7F) - 0x7F: 100 % gave 0x00 (ignored!).
  frame.identifier = BRAKES4_ID;
  frame.data_length_code = 8;
  frame.data[0] = vagLockRequestByte(GEN51_REQUEST_FULL, GEN51_REQUEST_FULL_BYTE); // [KM Bremse_4.ABS_Vorgabewert_mitte_Kupplungs (3,-381) Nm/min] [REA audit_gen5_0ay #11/#12: 0x7F open, 0x80-0xFD (b-0x80)x112 capped by 0xCD34, 0xFE hold, else invalid]
  frame.data[1] = 0x00;                 // [KM ABS_Vorgabewert_hinten_Kupplung 0.7874 %] [REA 0AY: not read]
  frame.data[2] = 0x00;                 // [KM b2.0 Einheit_Kupplungssteifigkeit, b2.1-7 Frei_Bremse_4_1] [REA 0AY: b2 bits 0-1 getter (sig 103), no consumer]
  frame.data[3] = 0x00;                 // [KM -] [REA 0AY: not stored (3 bytes)]
  frame.data[4] = 0x00;                 // [KM -] [REA 0AY: not stored]
  frame.data[5] = 0x00;                 // [KM -] [REA 0AY: not stored]
  frame.data[6] = BRAKES4_counter;      // [KM -] rolling counter [REA 0AY: not stored]
  BRAKES4_crc = pqXorChecksum(frame.data, 0, 6);
  frame.data[7] = BRAKES4_crc; // [KM -] XOR over data[0..6] [REA 0AY: not stored]
  BRAKES4_counter = BRAKES4_counter + 16;
  if (BRAKES4_counter > 0xF0)
    BRAKES4_counter = 0x00;
  standaloneTx(frame);

  // PQ Motor_1 (0x280, DLC 8) - engine ECU broadcast (vw_pq.dbc: Motor_1).
  // Only feeds the unit's own strategy (which a valid Bremse_4 overrides), so
  // steady plausible values from spec_gen5_0ay §5. Was lock-scaled before V11
  // (rpm 0 at FWD, torque / pedal 0xFE at 100 %).
  frame.identifier = MOTOR1_ID;
  frame.data_length_code = 8;
  // rpm gates lock on the 0AY as on the 0BR: > 2688 internal (~401 rpm) sets the
  // enable cf20, <= 1344 (~200 rpm) clears it (lockpath_gen5_0ay §5) - 800 rpm is above.
  frame.data[0] = 0x00; // [KM Motor_1 b0.0 Leergasinformation .. b0.3 Kupplungsschalter .. b0.7] [REA 0AY: b0.3 (sig 109) -> 0xCF67 = !bit; other bits not read]
  frame.data[1] = 0x20; // [KM inneres_Motor_Moment 0.39 % MDI] [REA 0AY: with b6 -> torque estimate 0xCE62 (skipped if 0xFF)]
  frame.data[2] = 0x80; // [KM Motordrehzahl low, 16 bit 0.25 rpm] 0x0C80 = 800 rpm [REA 0AY: rpm (sig 111) -> 0xCE60]
  frame.data[3] = 0x0C; // [KM Motordrehzahl high] [REA 0AY: rpm]
  frame.data[4] = 0x20; // [KM inneres_Motor_Moment_ohne_exter 0.39 % MDI] [REA 0AY: never read]
  frame.data[5] = 0x00; // [KM Fahrpedalwert_oder_Drosselklapp 0.4 %] 0 % [REA 0AY: pedal (sig 112) -> 0xCF61, state machine]
  frame.data[6] = 0x10; // [KM mechanisches_Motor_Verlustmomen 0.39 % MDI] [REA 0AY: loss torque -> 0xCE62 (skipped if 0xFF)]
  frame.data[7] = 0x00; // [KM Fahrerwunschmoment 0.39 % MDI] [REA 0AY: used only if Motor_5 latch 0xCE78 == 1]
  standaloneTx(frame);

  // ---------------------------------------------------------------------------
  // PQ Getriebe_2 / mGetriebe_2 (0x540, DLC 8) - transmission status broadcast.
  // Source: PQ35_46 ACAN KMatrix V5.20.6F, cycle 10 ms, timeout 500 ms.
  // Required by haldex DTC 17497 (mGetriebe_2 timeout) on 0AY.
  // Layout (KMatrix bytes are 1-based; byte 1 = data[0]):
  //   data[0]: bit0 LFR_Adap_Freig, bit1 Schub_AbsUnterst, bit2 ECO/4_1,
  //            bit3 ZwGasFlag, bits4..7 = Zaehler_Getriebe_2 (rolling 0..F)
  //   data[1]: Leerlaufsolldrehzahl (idle target rpm, scale 10)
  //   data[2]: Gradientenbegrenzung (torque-gradient limit, init 0xFF = no limit)
  //   data[3]: Synchronisations_Wunschdrehzahl (sync rpm wish, scale 25)
  //   data[4]: invertierte_Synchronisations_Wu (init 0xFF)
  //   data[5]: Synchronisationszeit (sync time ms, scale 20)
  //   data[6]: status bit-field (Hochschaltlampe, Starter, Gong, Unterdrueck,
  //            ShiftLock, ECO, KriechAdapt, Fehler_Kupp)
  //   data[7]: low nibble Ganganzeige_Kombi (display gear, 0xF = ---),
  //            high nibble eingelegte_Fahrstufe (PRNDL position)
  // ---------------------------------------------------------------------------
  frame.identifier = mGetriebe_2;
  frame.data_length_code = 8;
  frame.data[0] = (mGetriebe_2_counter << 4) & 0xF0; // [KM Getriebe_2 b0.0-3 flags, b0.4-7 Zahler_Getriebe_2] [REA 0AY: not read]
  frame.data[1] = 0x50;                              // [KM Leerlaufsolldrehzahl__Getriebe 10 rpm] 800 rpm [REA 0AY: not read]
  frame.data[2] = 0xFF;                              // [KM Gradientenbegrenzung 10 Nm/s] [REA 0AY: not read]
  frame.data[3] = 0x00;                              // [KM Synchronisations_Wunschdrehzahl 25 rpm] [REA 0AY: not read]
  frame.data[4] = 0xFF;                              // [KM invertierte_Synchronisations_Wu 25 rpm] [REA 0AY: not read]
  frame.data[5] = 0x00;                              // [KM Synchronisationszeit 20 ms] [REA 0AY: not read]
  frame.data[6] = 0x00;                              // [KM b6.0 Hochschaltlampe .. b6.5 ECO_Anzeige .. b6.7 Fehlerlampe_Kupplung] [REA 0AY: b6.5 (sig 124) = use b7 gear when Getriebe_1 absent]
  frame.data[7] = 0xFF;                              // [KM b7.0-3 Ganganzeige_Kombi, b7.4-7 eingelegte_Fahrstufe] [REA 0AY: b7.0-3 gear (sig 125), only if b6.5 = 1]
  mGetriebe_2_counter = (mGetriebe_2_counter + 1) & 0x0F;
  standaloneTx(frame);
  // The 0AY reads Getriebe_2 b6.5 and b7 bits 0-3 (gear) only when Getriebe_1
  // is missing and b6.5 = 1 (spec_gen5_0ay §3). b6 = 0 here, so the gear comes
  // from Getriebe_1 (sent in Gen5_0AY_frames20).

  // PQ Bremse_5 (0x4A8, DLC 8) - ESP brake-event broadcast.
  // vw_pq.dbc: BR5_Giergeschw / BR5_Gierrate (yaw rate * 0.01 deg/s),
  //            BR5_Bremsdruck (brake pressure * 0.1 bar), BR5_Bremslicht,
  //            BR5_Notbremsung (emergency-brake), BR5_HDC_bereit (hill-descent-ready).
  // The 0AY reads only b0 + b1 bits 0-5 (yaw rate) and b1.7 (sign) - spec_gen5_0ay
  // §3/§5: yaw 0. Before V11 b0/b1 were 0xFE/0x7F (near-maximum yaw), noted on
  // the car as "affects estimated torque AND vehicle mode" - that was the unit's
  // own strategy, which only ran because Bremse_4 was being ignored.
  frame.identifier = BRAKES5_ID;
  frame.data_length_code = 8;       // DLC 8 (the 0AY stores 2 bytes)
  // V11.00.13: b3-b7 names corrected from vw_pq.dbc (no "Gierrate" signal at b4-5).
  frame.data[0] = 0x00;             // [KM Bremse_5.BR5_Giergeschw low, 14 bit 0.01 deg/s] yaw 0 [REA 0AY: yaw (sig 90) -> 0xCE4E]
  frame.data[1] = 0x00;             // [KM b1.0-5 Giergeschw high, b1.6 BR5_Sta_Gierrate, b1.7 BR5_Vorzeichen] [REA 0AY: yaw + sign (sig 92); b1.6 never used]
  frame.data[2] = 0x03;             // [KM BR5_Bremsdruck low, 12 bit 0.1 bar] [REA 0AY: not stored (2 bytes)]
  frame.data[3] = 0x00;             // [KM b3.0-3 Bremsdruck high, b3.4 Stillstand, b3.5 Druckvalid, b3.6 Sta_Druck, b3.7 Sign_Druck] [REA 0AY: not stored]
  frame.data[4] = 0x00;             // [KM b4.2-7 ESP_Rollenmodus / FallBack_eBKV / Anforderung_EPB / Autohold] [REA 0AY: not stored]
  frame.data[5] = 0x00;             // [KM b5.0 Anhi_Sta .. b5.3 BR5_Bremslicht, b5.4 Notbremsung ..] [REA 0AY: not stored]
  frame.data[6] = BRAKES5_counter;  // [KM b6.0-3 ZT/ANB/HDC_bereit/ECD_Lampe flags, b6.4-7 Bremse_5.COUNTER] (+10 steps also toggle b6.0-3) [REA 0AY: not stored]
  frame.data[7] = BRAKES5_counter2; // [KM Bremse_5.CHECKSUM] (not a real XOR) [REA 0AY: not stored]
  BRAKES5_counter = BRAKES5_counter + 10;
  if (BRAKES5_counter > 0xF0)
  {
    BRAKES5_counter = 0;
  }
  BRAKES5_counter2 = BRAKES5_counter2 + 10;
  if (BRAKES5_counter2 > 0xF3)
  {
    BRAKES5_counter2 = 3;
  }
  standaloneTx(frame);

  // PQ Bremse_8 / mBremse_8 (0x1AC, DLC 8) - ESP supplemental broadcast.
  // NOT received by the 0AY (no message object - spec_gen5_0ay §1): its block
  // defaults OFF in standalone (V11.00.0), so standaloneTx() skips it.
  // data[0] rolls 0x80..0x8F, data[1] rolls 0x00..0x0F (independent counters).
  frame.identifier = BRAKES8_ID;
  frame.data_length_code = 8;
  frame.data[0] = BRAKES8_counter;  // [KM Bremse_8.BR8_Checksumme] 0x80..0x8F [REA 0AY: not received]
  frame.data[1] = BRAKES8_counter1; // [KM b1.0-3 BR8_Zaehler, b1.4-7 status flags] 0x00..0x0F [REA 0AY: not received]
  frame.data[2] = 0x00;             // [KM BR8_TolAbgl_HL 0.0488 % -6.2] [REA 0AY: not received]
  frame.data[3] = 0x00;             // [KM BR8_TolAbgl_HR 0.0488 % -6.2] [REA 0AY: not received]
  frame.data[4] = 0x69;             // [KM BR8_Istbeschl low, 9 bit 0.02 m/s2 -7.22] [REA 0AY: not received]
  frame.data[5] = 0x21;             // [KM b5.0 Istbeschl high, b5.1 Sta_HW_BLS .. b5.7 StaBrSyst] [REA 0AY: not received]
  frame.data[6] = 0x00;             // [KM BR8_Laengsbeschl low, 10 bit 0.03125 m/s2 -16] [REA 0AY: not received]
  frame.data[7] = 0xC1;             // [KM b7.0-1 Laengsbeschl high, b7.2-7 ADR/Quattro/VerzReg/BLS/EPB flags] [REA 0AY: not received]
  standaloneTx(frame);
  if (++BRAKES8_counter > 0x8F)
    BRAKES8_counter = 0x80;
  if (++BRAKES8_counter1 > 0x0F)
    BRAKES8_counter1 = 0x00;
}

void Gen5_0AY_frames20()
{
  twai_message_t frame = {};
  // PQ Bremse_2 (0x5A0, DLC 8) - ESP/ABS sensor broadcast (vw_pq.dbc: Bremse_2).
  // The 0AY reads b0 (lateral accel, 0x7F = 0 g), b1.0 (mux) and b7.7 -
  // spec_gen5_0ay §5: b0 = 0x7F, b1.0 = 0, b7.7 = 0. Before V11: b0 0x80
  // (+0.01 g) and b7 0xAB (b7.7 = 1). Byte names corrected from vw_pq.dbc.
  frame.identifier = BRAKES2_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x7F;            // [KM Bremse_2.Querbeschleunigung (mux 0) 0.01 g -1.27] 0 g [REA 0AY: lat accel centred 0x7F (sig 83) -> 0xCE50]
  frame.data[1] = 0x7A;            // [KM b1.0 Querbeschl__TimerTic (mux), b1.1-7 mittlere_Raddrehzahl low 0.002 U/s] [REA 0AY: b1.0 read (sig 84, FUN_c46198); rest not read]
  frame.data[2] = 0x05;            // [KM mittlere_Raddrehzahl__Bremse_2 high] [REA 0AY: not read]
  frame.data[3] = BRAKES2_counter; // [KM Zeitstempel low, 16 bit tics] [REA 0AY: not read]
  frame.data[4] = 0x7F;            // [KM Zeitstempel high] [REA 0AY: not read]
  frame.data[5] = 0xCA;            // [KM Wegimpulse_Vorderachse low, 11 bit] [REA 0AY: not read]
  frame.data[6] = 0x1B;            // [KM b6.0-2 Wegimpulse high, b6.3 Wegimpulszaehlerstatus, b6.4 Fehlerspeichereintrag_Bremse, b6.5 Warnlampe_DDS, b6.6 Frei, b6.7 Fehlerstatus_Wegimpulse] [REA 0AY: b6.6 getter (sig 85), unused]
  frame.data[7] = 0x2B;            // [KM b7.0-5 Impulszahl, b7.6 Frei, b7.7 gemessene_Querbeschleunigung] b7.7 = 0 [REA 0AY: b7.7 read (sig 86, FUN_c46198)]
  standaloneTx(frame);
  BRAKES2_counter = BRAKES2_counter + 16;
  if (BRAKES2_counter > 0xF0)
  {
    BRAKES2_counter = 0;
  }

  // PQ Motor_2 (0x288, DLC 8) - engine broadcast (vw_pq.dbc: Motor_2).
  // The 0AY reads b0 (mux: bits 6-7 = 3 -> max torque), b2.0 MO2_BLS
  // (brake-light switch, used for its own brake clutch-open) and b2.4.
  frame.identifier = MOTOR2_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Motor_2 b0.6-7 mux, b0.0-5 MO2_CAN_Vers (mux 0)] - not mux 3 [REA 0AY: mux 3 -> b0[5:0] x 40 = max torque 0xCE6E; other mux ignored]
  frame.data[1] = 0x30; // [KM MO2_Kuehlm_T 0.75 -48 degC] [REA 0AY: never read]
  frame.data[2] = 0x00; // [KM b2.0 MO2_BLS, b2.1 MO2_BTS, b2.4 MO2_Sta_No_Bet] [REA 0AY: b2.0 -> 0xCF53 (state 2), b2.1 getter (sig 107), b2.4 read in FUN_c4d13a]
  if (brakeForHaldex())
  {
    frame.data[2] = frame.data[2] | (1 << 0); // b2.0 MO2_BLS - brake pedal pressed
  }
  frame.data[3] = 0x0A; // [KM b3.1 TSK_Limiter_ausgewaehlt, b3.3 MO2_Sport_Error (both = 1 here), b3.2/3.4-7] [REA 0AY: not stored (3 bytes)]
  frame.data[4] = 0x0A; // [KM MO2_GRA_Soll 1.28 km/h] [REA 0AY: not stored]
  frame.data[5] = 0x10; // [KM MO2_LL_Solldz 10 rpm] 160 rpm [REA 0AY: not stored]
  frame.data[6] = 0xFE; // [KM MO2_Begr_Mo 0.39 %] [REA 0AY: not stored]
  frame.data[7] = 0xFE; // [KM MO2_Mo_ZWR 0.39 %] [REA 0AY: not stored]
  standaloneTx(frame);

  // PQ Motor_5 (0x480, DLC 8) - engine broadcast (vw_pq.dbc: Motor_5, multiplexed).
  // The 0AY only latches b0 once, when the mux (bits 6-7) = 2 (spec_gen5_0ay §3).
  // 0xFE = mux 3, so nothing is latched. Must be present: if Motor_5 is missing
  // the unit sets the limp bit 0x2C0 b0.4 by itself (spec §6).
  frame.identifier = MOTOR5_ID;   // 0x480
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0xFE;           // [KM Motor_5 b0.6-7 MO5_Mp_Code = 3, b0.0-5 Abgastyp / OBD / DPF_reg flags (mux 3)] [REA 0AY: latch only when mux == 2 (0xCE78 = bit5 + 1)] from car testing: ASR 0x04 sets bit 4, 0x08 removes it
  frame.data[1] = 0x00;           // [KM b1.1 Vorgluehen, b1.2 E_Gas, b1.3 OBD_2, b1.4 Heissl, b1.5-7 Klima] [REA 0AY: not stored (1 byte; sw7543 stores 7, no reader)] was 0x00; 0x41? 0x43? tried
  frame.data[2] = 0x00;           // [KM MO5_Verbrauch low, 15 bit ul] [REA 0AY: not stored] was 0x00 no effect
  frame.data[3] = 0x00;           // [KM MO5_Verbrauch high + b3.7 UeberlVerb] [REA 0AY: not stored] was 0xFE no effect
  frame.data[4] = 0x00;           // [KM MO5_Luefter 0.4 %] [REA 0AY: not stored] was 0xFE no effect
  frame.data[5] = 0x00;           // [KM b5.0 HLeuchte .. b5.7 Interlock] [REA 0AY: not stored] was 0xFE no effect
  frame.data[6] = 0x00;           // [KM b6.0 Start, b6.1 Anlasser, b6.2 GRA_Hauptsch, b6.3 MO5_Momente, b6.4-7 Motortext] [REA 0AY: not stored; sw7543 reads b6.3 (scales Motor_2 max torque, audit F7)]
  frame.data[7] = MOTOR5_counter; // [KM Motor_5.CHECKSUM] (rolling counter, not a real XOR) [REA 0AY: not stored]
  MOTOR5_counter++;               // V11: was BRAKES1_counter++ (copy-paste bug, spec_gen5_0ay §7 #14)
  standaloneTx(frame);

  // PQ Getriebe_1 (0x440, DLC 8) - gearbox broadcast (vw_pq.dbc: Getriebe_1).
  // V11.00.0: NEW. The 0AY receives it (PDU 8, stores 2 bytes) and prefers it
  // for the gear: b1 bits 0-3 GE1_Zielgang (spec_gen5_0ay §3/§5, §7 #8). It
  // was never sent before, so the unit was missing a frame it supervises.
  // Values: K-matrix / DBC meanings, gear 0 = "P / disengaged" (no gear).
  // No counter / checksum check in the 0AY.
  frame.identifier = mGetriebe_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Getriebe_1 b0.0 GE1_Schaltung, b0.1 Sta_Schutz, b0.2 Klimakompr, b0.3-4 GE1_WK, b0.5-6 StSt_Info, b0.7 EGS_Anf] [REA 0AY: b0.3-4 getter (sig 100), unused]
  frame.data[1] = 0x00; // [KM b1.0-3 GE1_Zielgang, b1.4-7 GE1_Wahl_Pos] gear 0 [REA 0AY: Zielgang (sig 99) = gear 0xCF66 (7 -> 0xFF, 8/9 mapped)]
  frame.data[2] = 0x0A; // [KM GE1_Mrad_Mkurb 0.1] 1.0 [REA 0AY: not stored (2 bytes)]
  frame.data[3] = 0x00; // [KM GE1_Soll_Mo 0.39 %] [REA 0AY: not stored]
  frame.data[4] = 0x7F; // [KM GE1_Fahrwistd 0.249 -31.6] ~0 [REA 0AY: not stored]
  frame.data[5] = 0x00; // [KM b5.0-3 GE1_Notlauf, b5.4-5 GE1_Kuehlung, b5.7 Sta_OBD] [REA 0AY: not stored]
  frame.data[6] = 0x00; // [KM b6.0-2 Launch / Infobit / SleepInd, b6.3-6 COUNTER, b6.7 GE1_Fehlereintr] [REA 0AY: not stored]
  frame.data[7] = 0x00; // [KM GE1_WaVerl_Mo 0.39 %] [REA 0AY: not stored]
  standaloneTx(frame);
}

void Gen5_0AY_frames25()
{
  twai_message_t frame = {};
  // PQ Kombi_1 (0x320, DLC 8) - instrument-cluster broadcast (vw_pq.dbc: Kombi_1).
  // The 0AY reads b1.1 KO1_Handbremse (handbrake) only - spec_gen5_0ay §3.
  frame.identifier = mKombi_1;
  frame.data_length_code = 8;
  // V11.00.13: b2-b7 names corrected from vw_pq.dbc (the old ones were shifted).
  frame.data[0] = 0x24; // [KM Kombi_1 b0.0 Fahrertuer, b0.1 Fehlerstatus_Tank, b0.2 Oeldruck, b0.3 Dyn_Oeldruckwarnung, b0.4 Kuehlmittelmangel, b0.5 Heissleuchten_Vorwarnung, b0.6-7] [REA 0AY: not read]
  frame.data[1] = 0x00; // [KM b1.0-1 Bremsinfo (KMatrix: b1.1 KO1_Handbremse), b1.2 Ladekontroll, b1.3 Stellgliedtest, b1.7 Tankstop] [REA 0AY: b1.1 (sig 101) -> 0xCF54 (cal 0xC0B6CC = 1) -> state 4]
  if (handbrakeForHaldex())
  {
    frame.data[1] = frame.data[1] | (1 << 1); // b1.1 KO1_Handbremse - handbrake pulled
  }
  frame.data[2] = 0x1D; // [KM b2.0-6 Tankinhalt 1 l, b2.7 Tankwarnung] 29 l [REA 0AY: not stored (2 bytes)]
  frame.data[3] = 0xB9; // [KM b3.0 Signalquelle_Geschwindigkeit, b3.1-7 Geschwindigkeit__Kombi_1_ low 0.01 km/h] [REA 0AY: not stored]
  frame.data[4] = 0x07; // [KM Geschwindigkeit__Kombi_1_ high] ~9.9 km/h [REA 0AY: not stored]
  frame.data[5] = 0x42; // [KM b5.0-1 Frei, b5.2 ADR_Summer, b5.3 Zeitluecke, b5.4-5 Blinker, b5.6-7 Angezeigte_Geschwindigkeit low 0.32 km/h] [REA 0AY: not stored]
  frame.data[6] = 0x09; // [KM Angezeigte_Geschwindigkeit high] [REA 0AY: not stored]
  frame.data[7] = 0x81; // [KM Frei_Kombi_1_3] [REA 0AY: not stored]
  standaloneTx(frame);

  // PQ Kombi_3 (0x520, DLC 8) - cluster mux data / stand time / odometer (vw_pq.dbc: Kombi_3).
  // V11.00.13: byte names corrected from vw_pq.dbc (the old ones were shifted).
  frame.identifier = mKombi_3;
  frame.data_length_code = 8;
  frame.data[0] = 0x60; // [KM Kombi_3 b0 mux data (mux 1: b0.0-3 Derivat, b0.4-7 Generation)] [REA 0AY: (b0 + b1 bits 0-5) & 0xFFF used only when mux == 2 (sig 88)]
  frame.data[1] = 0x43; // [KM b1.0-5 mux data, b1.6-7 Kombi_Multiplex_Code] code 1 [REA 0AY: mux code (sig 87) - 1 here, so ignored]
  frame.data[2] = 0x01; // [KM b2.0-3 Schluesselinfo, b2.4-7 Frei_Kombi_3_1] [REA 0AY: not read]
  frame.data[3] = 0x10; // [KM Standzeit low, 15 bit x 4 s] [REA 0AY: stand time (sig 89) -> 0xCE74, latched once at start-up]
  frame.data[4] = 0x66; // [KM b4.0-6 Standzeit high, b4.7 Fehlerstatus_Standzeit] [REA 0AY: bits 0-6 stand time]
  frame.data[5] = 0xF1; // [KM Kilometerstand low, 20 bit km] [REA 0AY: not stored (5 bytes)]
  frame.data[6] = 0x03; // [KM Kilometerstand mid] [REA 0AY: not stored]
  frame.data[7] = 0x02; // [KM b7.0-3 Kilometerstand high, b7.4-7 Frei_Kombi_3_2] [REA 0AY: not stored]
  standaloneTx(frame);
}

void Gen5_0AY_frames100()
{
  twai_message_t frame = {};
  // PQ Gate_Komf_1 (0x390, DLC 8) - gateway-comfort broadcast (vw_pq.dbc: Gate_Komf_1).
  frame.identifier = mGate_Komf_1;
  frame.data_length_code = 8;
  // V11.00.13: byte names corrected from vw_pq.dbc (b3.4 is GK1_Rueckfahr).
  frame.data[0] = 0x03; // [KM Gate_Komf_1 b0.0 GK1_Sta_RDK_Warn, b0.1 GK1_Sta_Anhaen, b0.2-5 light / door status, b0.7 SleepAckn] [REA 0AY: not read]
  frame.data[1] = 0x11; // [KM b1.0-3 GK1_CharismaModus (mux 1), b1.4-7 GK1_SamFktNr (mux)] [REA 0AY: not read]
  frame.data[2] = 0x58; // [KM b2.0 Fa_Tuerkont, b2.1 GK1_RueckfahrSch, b2.2 ELV, b2.3 Kessy_2, b2.4 Stdhzg, b2.5 SH_Verbau, b2.6 ParkFrontWi, b2.7 KW_Warm] [REA 0AY: not read]
  frame.data[3] = 0x00; // [KM b3.4 GK1_Rueckfahr; b3.0/3.2-3 remote start / boot, b3.5-7 GK1_BrLi] not reversing [REA 0AY: b3.4 (sig 128) = 1 -> gear forced 0xFF]
  frame.data[4] = 0x40; // [KM b4.0-7 BLS_ILM / EDC / Blinker_li/re / def_P_verr / Fernlicht / b4.6 GK1_Sta_Licht2 / Sta_LSM] [REA 0AY: not stored (4 bytes)]
  frame.data[5] = 0x00; // [KM b5 GK1_Count_Anhaen / BSK / BLS_AAG / Anhaenger bits] [REA 0AY: not stored]
  frame.data[6] = 0x01; // [KM b6.0 GK1_Abblendlicht .. b6.7 Warnblk_Status] [REA 0AY: not stored]
  frame.data[7] = 0x08; // [KM b7.0 SH_laeuft .. b7.3 GK1_Bremslicht (= 1 here) .. b7.7] [REA 0AY: not stored]
  standaloneTx(frame);

  // PQ Bremse_11 (0x5B7, DLC 8) - extended brake frame (vw_pq.dbc: Bremse_11).
  // NOT received by the 0AY (no message object - spec_gen5_0ay §1): its block
  // defaults OFF in standalone (V11.00.0), so standaloneTx() skips it.
  frame.identifier = BRAKES11_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Bremse_11.CHECKSUM] [REA 0AY: not received]
  frame.data[1] = 0XC0; // [KM b1.0-3 COUNTER, b1.5 B11_HydHalten, b1.6-7 B11_Br_StSt_Info] [REA 0AY: not received]
  frame.data[2] = 0x00; // [KM B11_OBD_Nib_VL / _VR] [REA 0AY: not received]
  frame.data[3] = 0x00; // [KM B11_OBD_Nib_HL / _HR] [REA 0AY: not received]
  frame.data[4] = 0x00; // [KM b4.0 B11_EPB_Steller_akt, b4.1 _gue] [REA 0AY: not received]
  frame.data[5] = 0x00; // [KM -] [REA 0AY: not received]
  frame.data[6] = 0x00; // [KM -] [REA 0AY: not received]
  frame.data[7] = 0x00; // [KM -] [REA 0AY: not received]
  standaloneTx(frame);

  // ---------------------------------------------------------------------------
  // PQ Systeminfo_1 / mSysteminfo_1 (0x5D0, DLC 8) - gateway vehicle-identity
  // broadcast.  Source: PQ35_46 ACAN KMatrix V5.20.6F, cycle 100 ms, TO 1000 ms.
  // Required by haldex DTC 16659 (Sys_01 / Systeminfo_1 timeout) on 0AY.
  // The 0AY reads only b6.6 / b6.7 (not in the clutch path) - b6 = 0 here.
  // Layout (KMatrix bytes 1-based; byte 1 = data[0]):
  //   data[0]: status bits (Verbauinfo, Lenker, Tueren, ...) - 0 = defaults
  //   data[1]: low nibble Fzg_Klasse, high nibble Fzg_Marke (Audi/VW/...)
  //   data[2]: low nibble Fzg_Derivat, high nibble Fzg_Gen (PQ35=3)
  //   data[3]: low nibble Fzg_Index (init 0xF), high nibble misc status
  //   data[4]: low nibble Komf_NV (init 9), high nibble Komf_HV (init 3)
  //   data[5]: low nibble Ant_NV (init 9), high nibble Ant_HV (init 5)
  //   data[6]: misc status (Relais_FAS, ELV_Lock, NWDF...) - 0
  //   data[7]: misc status (Notbrems_Status...) - 0
  // No checksum, no rolling counter in this message.
  // ---------------------------------------------------------------------------
  frame.identifier = mSysteminfo_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Systeminfo_1 b0.0-7 CAN_Extern / Diagnose / Sleep flags, Verbauinformation_gueltig] [REA 0AY: not read]
  frame.data[1] = 0x24; // [KM b1.0-3 Fahrzeug_Klasse, b1.4-7 Fahrzeug_Marke_2] [REA 0AY: not read]
  frame.data[2] = 0x35; // [KM b2.0-3 Fahrzeug_Derivat, b2.4-7 Fahrzeug_Generation] [REA 0AY: not read]
  frame.data[3] = 0x0F; // [KM b3.0-3 Fahrzeug_Index, b3.4 Rechtslenker, b3.5 Viertuerer] [REA 0AY: not read]
  frame.data[4] = 0x39; // [KM CAN_Stand_4_1_Komfort_Daten_Neb / _Hau] [REA 0AY: not read]
  frame.data[5] = 0x59; // [KM CAN_Stand_4_1_Antrieb_Daten_Neb / _Hau] [REA 0AY: not read]
  frame.data[6] = 0x00; // [KM -] (KMatrix: FAS/ELV/QRS/NWDF flags) [REA 0AY: b6.6 / b6.7 read (sig 127/126, FUN_c4a780 / FUN_c4d13a, not the clutch path)]
  frame.data[7] = 0x00; // [KM -] [REA 0AY: not stored (7 bytes)]
  standaloneTx(frame);
}

void Gen5_0AY_frames200()
{
  twai_message_t frame = {};
  // PQ Kombi_2 (0x420, DLC 8) - cluster temps (vw_pq.dbc: Kombi_2).
  // NOT received by the 0AY (no message object - spec_gen5_0ay §1): its block
  // defaults OFF in standalone (V11.00.0), so standaloneTx() skips it.
  // V11.00.13: byte names corrected from vw_pq.dbc (the old ones were shifted).
  frame.identifier = mKombi_2;
  frame.data_length_code = 8;
  frame.data[0] = 0x4C; // [KM Kombi_2 b0.0-2 Fehlerstatus Aussen/Oel/Kuehlm, b0.3 Anhaenger_erkannt, b0.7 Fehlerspeichereintrag] [REA 0AY: not received]
  frame.data[1] = 0x86; // [KM Aussentemperatur_gefiltert 0.5 -50 degC] [REA 0AY: not received]
  frame.data[2] = 0x85; // [KM Aussentemp__ungefiltert 0.5 -50 degC] [REA 0AY: not received]
  frame.data[3] = 0x00; // [KM Oeltemperatur_4_1 1 -60 degC] [REA 0AY: not received]
  frame.data[4] = 0x00; // [KM Kuehlmitteltemp__4_1 0.75 -48 degC] [REA 0AY: not received]
  frame.data[5] = 0x30; // [KM b5.0-6 Klemme_58d %, b5.7 Fehlerstatus] [REA 0AY: not received]
  frame.data[6] = 0xFF; // [KM b6.0-6 Klemme_58s %, b6.7 Fehlerstatus] [REA 0AY: not received]
  frame.data[7] = 0x04; // [KM Frei_Kombi_2_2] [REA 0AY: not received]
  standaloneTx(frame);
}

void Gen5_0AY_frames1000()
{
  twai_message_t frame = {};
  // PQ Diagnose_1 (0x7D0, DLC 8) - diagnostic timestamp broadcast (vw_pq.dbc: Diagnose_1).
  // REA 0AY: km (20 bit) + date / time fields 70-77 read only by FUN_c1c3b0
  // (fault-memory environment record, INF) - spec_gen5_0ay §3, stores 8 bytes.
  frame.identifier = mDiagnose_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x26;                // [KM Diagnose_1.DI1_VerlernZaehl] [REA 0AY: fault-memory record]
  frame.data[1] = 0xF2;                // [KM DI1_km_Stand low, 20 bit km] [REA 0AY: km]
  frame.data[2] = 0x03;                // [KM DI1_km_Stand mid] [REA 0AY: km]
  frame.data[3] = 0x12;                // [KM b3.0-3 DI1_km_Stand high, b3.4-7 DI1_Jahr low (+2000)] [REA 0AY: km / date]
  frame.data[4] = 0x70;                // [KM b4.0-2 DI1_Jahr high, b4.3-6 DI1_Monat, b4.7 DI1_Tag low] [REA 0AY: date]
  frame.data[5] = 0x19;                // [KM b5.0-3 DI1_Tag high, b5.4-7 DI1_Stunde low] [REA 0AY: date / time]
  frame.data[6] = 0x25;                // [KM b6.0 DI1_Stunde high, b6.1-6 DI1_Minute, b6.7 DI1_Sekunde low] [REA 0AY: time]
  frame.data[7] = mDiagnose_1_counter; // [KM b7.0-4 DI1_Sekunde high, b7.6 KM_Stand_alt, b7.7 Zeit_alt] rolling 0..31 [REA 0AY: time]
  standaloneTx(frame);
  mDiagnose_1_counter++;
  if (mDiagnose_1_counter > 0x1F)
  {
    mDiagnose_1_counter = 0;
  }
}

// =============================================================================
// Gen5 (0CQ) VAQ Standalone Frames - generation 52
// A copy of the Gen5 0CQ set (same IDs, bytes, counters, CRCs and
// standaloneTx gating - gen 52 shares the FE_GEN_50 frame-edit blocks). 
// Each frame carries a 'VAQ K-matrix' note saying which signals
// the VAQ node is listed as receiving (MQB FCAN K-matrix, node 'VAQ'); frames
// marked NOT in its receive list are the first candidates to drop. 
// Feedback comes back on Quersperre_03 (0x137) rather than Allrad_03 (0x118);
// diagnostics on 0x71E/0x788 rather than 0x70F/0x779 (both decoded/selectable).
// REA (audit_gen5_0cq §4, VAQ 0CQ907554A/E dump 0xC10000-0xC4FFFF): the VAQ RX
// table = the 0CQ's 18 operational IDs + 0x640 Motor_07 + 0x385 Charisma_01, so
// ESP_18, ESP_10, EPB_01, ESP_23, Parkhilfe_04, Gateway_72, Getriebe_14 and
// ESP_29 are NOT received. Traced VAQ getters: ESP_14 b3[3-5]/b4/b5 and Motor_11
// Soll/Ist + one b6-b7 bit only; every other "[REA spec §3 ...]" tag in this set
// is the 0CQ's reading (same COM table address, getters not traced on the VAQ).
// All VAQ scales (ESP_14 0.4 %, 0x137 b2, 0x2BF3) live in the calibration
// block 0xC00000-0xC0FFFF that is MISSING from the dump - bench-only, not REA.
// =============================================================================
void Gen5_0CQ_VAQ_frames10()
{
  twai_message_t frame = {};
  // MQB ESP_18 (0x135, DLC 8) - ESP minor broadcast. Fixed response, no changes.
  // VAQ K-matrix: NOT in the VAQ receive list (no VAQ signal on ESP_18). Kept
  // like-for-like; block 10 can drop it to prove it is dead weight on this unit.
  frame.identifier = ESP_18; // ESP_18 0x135
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM ESP_18.ESP_18_CRC] [REA audit §4: 0x135 not in the VAQ RX table]
  frame.data[1] = 0xC0; // [KM ESP_18_BZ b1[0-3]=0, ESP_St_V_fzg_ref b1[4-5], ESP_v_fzg_ref_FR b1[6-7]=3] [REA: not received]
  frame.data[2] = 0x00; // [KM ESP_Allrad_Moment_Anforderung 8 Nm/bit] [REA: not received]
  frame.data[3] = 0x00; // [KM ESP_Allrad_Anforderung b3[0-4]] [REA: not received]
  frame.data[4] = 0x00; // [KM -] [REA: not received]
  frame.data[5] = 0x00; // [KM -] [REA: not received]
  frame.data[6] = 0x00; // [KM ESP_V_fzg_ref low, 0.01 km/h] [REA: not received]
  frame.data[7] = 0x00; // [KM ESP_V_fzg_ref high] [REA: not received]
  standaloneTx(frame);

  // MQB ESP_19 (0x0B2, DLC 8) - wheel speeds (ESP_VL/VR/HL/HR_Radgeschw_02,
  // LE, 0.0075 km/h/bit - see the real decode in CAN/CAN.cpp).
  // Wheel speed MUST keep changing or haldex slowly disengages - static
  // makes it fade over time and eventually stop. All four corners share the
  // same keep-alive dither (a front/rear slip delta was tried and reverted) -
  // see fillEsp19WheelSpeeds(). By default (wsBaseRaw = 0) the speeds
  // follow the lock (0 km/h at 0 %), same as the 0CQ set.
  // [REA audit §4: 0x0B2 in the VAQ RX table; getter not traced]
  // VAQ K-matrix: reads all four ESP_*_Radgeschw_02 (LE16, 0.0075 km/h/bit):
  // b0-1 HL, b2-3 HR, b4-5 VL, b6-7 VR. For a FRONT transverse lock the
  // relevant slip is left vs right (VL vs VR), not front vs rear - the 0CQ
  // keep-alive dither is kept as-is, a VL/VR delta is the VAQ-specific lock request.
  frame.identifier = ESP_19; // ESP_19 0x0b2
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  fillEsp19WheelSpeeds(frame.data);
  standaloneTx(frame);

  // MQB Getriebe_11 (0x0AD, DLC 8) - transmission ECU broadcast.
  // GE_MMom_Anf_02 (engine torque request), GE_MMom_Vorhalt_02 (anticipatory torque),
  // GE_Fahrstufe (selected gear), GE_Schalt_Sequenz (shift state), GE_Zielgang.
  // VAQ K-matrix: reads only GE_Zielgang (b7 bits 4-7: 0 P/N, 1-8 gear).
  frame.identifier = GETRIEBE_11; // 0x0AD
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;                // [KM Getriebe_11.Getriebe_11_CRC] [REA audit §4: no CRC check]
  frame.data[1] = GETRIEBE_11_counter; // 0x00..0x0F [KM Getriebe_11_BZ b1[0-3], GE_MMom_Soll_02 low b1[4-7]] [REA: not traced]
  frame.data[2] = 0x00;                // (was 0xFE) [KM GE_MMom_Soll_02 high b2[0-5] (raw-509 Nm), GE_MMom_Vorhalt_02 low b2[6-7]] [REA: not traced]
  frame.data[3] = 0xFE;                // [KM GE_MMom_Vorhalt_02 high (raw-509 Nm)] [REA: not traced]
  frame.data[4] = 0x00;                // [KM GE_Uefkt low, 0.1/bit] [REA: not traced]
  frame.data[5] = 0x00;                // [KM GE_Uefkt high b5[0-1], GE_Fahrstufe b5[2-5], GE_Ursache_Fahrstufe_N b5.6, GE_Schaltablauf b5.7] [REA: not traced]
  frame.data[6] = 0x00;                // [KM GE_Uefkt_unplausibel b6.1, GE_MMom_Status_02 b6[2-4], GE_Status_Kraftschluss b6[5-7]] [REA: not traced]
  frame.data[7] = 0x00;                // gear 0 [KM GE_MMom_Status b7[0-1], GE_Zielgang b7[4-7]] [REA spec §8.8: VAQ COM table has GE_Zielgang at the same b7[4-7]]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0AD); // for 0x0AD

  GETRIEBE_11_counter++;
  if (GETRIEBE_11_counter > 0x0F)
  {
    GETRIEBE_11_counter = 0;
  }
  standaloneTx(frame);

  // MQB Motor_12 (0x0A8, DLC 8) - engine torque limits / RPM (Motor_12).
  // MO_Mom_neg_verfuegbar (max engine braking), Mom_Statisch_Limit (static limit),
  // Mom_Dynamisch_Limit (dynamic limit), MO_Drehzahl_01 (engine RPM).
  // VAQ K-matrix: reads only MO_Drehzahl_01 (b6-7 LE16, 0.25 rpm/bit).
  // VAQ bench 2026-09-17 (see ESP_14 below): rpm has NO effect on the VAQ's lock -
  // ESP_14 alone is the lock request. The "does affect" notes that were on b6/b7 here
  // were 0CQ findings copied over, and b7 was the frame counter scaled by the
  // lock (a 7170-8130 rpm saw-tooth at 100 %). V11.00.8: a steady 2000 rpm, the
  // same as the 0CQ set (spec_gen5_0cq D5) - a plausible "engine running" value.
  frame.identifier = MOTOR_12; // Motor_12 0x0A8
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;                                                    // [KM Motor_12.Motor_12_CRC] [REA audit §4: no CRC check]
  frame.data[1] = MOTOR_12_counter;                                        // 0x70..0x7F [KM Motor_12_BZ b1[0-3], MO_Mom_neg_verfuegbar low b1[4-7]] [REA: not traced]
  frame.data[2] = 0x00;                                                    // [KM MO_Mom_neg_verfuegbar high b2[0-4], MO_Mom_Begr_Fahr low b2[5-7]] [REA: not traced]
  frame.data[3] = 0x00;                                                    // [KM MO_Mom_Begr_Fahr high b3[0-5], MO_Mom_Begr_Schalt low b3[6-7]] [REA: not traced]
  frame.data[4] = 0x00;                                                    // [KM MO_Mom_Begr_Schalt high] [REA: not traced]
  frame.data[5] = 0x64;                                                    // [KM MO_Momentenintegral_02 b5[0-6]=100 %, MO_QBit_Drehzahl_01 b5.7=0] [REA: not traced]
  frame.data[6] = 0x40; // 0x1F40 = 2000 rpm [KM MO_Drehzahl_01 low, 0.25 rpm] [REA: not traced on the VAQ (0CQ: b6-b7 u16, audit S15)]
  frame.data[7] = 0x1F; // [KM MO_Drehzahl_01 high] [REA: not traced]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0A8); // for 0x0A8

  MOTOR_12_counter++;
  if (MOTOR_12_counter > 0x7F)
  {
    MOTOR_12_counter = 0x70;
  }
  standaloneTx(frame);

  // MQB Motor_11 (0x0A7, DLC 8) - engine torque demand/output broadcast.
  //
  // Two packings, selected by the user-facing "Fix Hunting" toggle (fixHunting):
  //   fixHunting == false (default): empirical V3 packing, b6/b7 lock-modulated
  //                                  0..0xFA. Confirmed working on 554C, 554D,
  //                                  554H, and 554K @ 100% lock.
  //   fixHunting == true            : DBC-correct bit-packed Soll_Roh/Ist/Solf
  //                                  with fixed BPK defaults. Required on 554K
  //                                  at partial lock (60/40, 70/30) where the
  //                                  V3 packing causes the controller to hunt.
  //
  // The previous auto-detect logic was removed because the engagement-crossing
  // heuristic falsely flagged 554D as hunting. Mode is now strictly user-set
  // and persisted to EEPROM.
  // VAQ K-matrix: reads MO_Mom_Soll_Roh (b1[4-7]+b2[0-5]), MO_Mom_Ist_Summe
  // (b2[6-7]+b3), MO_Mom_Schub (b6[4-7]+b7[0-4]) and MO_Status_Normalbetrieb_01
  // (b7 bit 5). It does NOT list MO_Mom_Soll_gefiltert (Haldex-only). V3 packing
  // puts appliedTorque in b6/b7, so Normalbetrieb follows bit 5 of the lock
  // value (clear for 0x40-0x5F, 0x80-0x9F, 0xC0-0xDF). FIXHUNT 1 (BPK packing)
  // is DBC-correct and holds Normalbetrieb = 1 - test it early on the VAQ.
  frame.identifier = MOTOR_11; // MOTOR_11 0x0A7
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;

  if (!fixHunting && !dangerZoneActive())
  {
    // ---- V3 packing (default, working on 554C/D/H and 554K@100%) ----
    appliedTorque = getLockTargetAdjustedValue(0xFA, false);

    frame.data[0] = 0x00;             // [KM Motor_11.Motor_11_CRC] [REA audit §4: no CRC check]
    frame.data[1] = MOTOR_11_counter; // 0x40..0x4F [KM Motor_11_BZ b1[0-3], MO_Mom_Soll_Roh low b1[4-7]] [REA audit §4: Soll_Roh position holds (FUN_c2143a, buffer 0xCAD4)]
    frame.data[2] = 0xFA;             // Soll_Roh 423 Nm [KM MO_Mom_Soll_Roh high b2[0-5], MO_Mom_Ist_Summe low b2[6-7] (raw-509 Nm)] [REA audit §4: Soll/Ist positions hold]
    frame.data[3] = 0xFA;             // Ist 494 Nm [KM MO_Mom_Ist_Summe high] [REA audit §4: Ist position holds (FUN_c21456)]
    frame.data[4] = 0x00;             // [KM MO_Mom_Traegheit_Summe low] [REA: not traced]
    frame.data[5] = 0xFA;             // [KM MO_Mom_Traegheit_Summe high b5[0-1], MO_Mom_Soll_gefiltert low b5[2-7]] [REA: not traced]
    frame.data[6] = appliedTorque;    // lock-modulated, (t+20)/2 curve [KM MO_Mom_Soll_gefiltert high b6[0-3], MO_Mom_Schub low b6[4-7]] [REA audit §4/F8: one b6-b7 bit read (FUN_c25856 <- 0xCADA); bench: no effect]
    frame.data[7] = appliedTorque;    // [KM MO_Mom_Schub high b7[0-4], MO_Status_Normalbetrieb_01 b7.5 (flips with the lock), b7.6, MO_QBit_Motormomente b7.7] [REA audit F8: hold constant like the 0CQ set (spec D3)]
  }
  else
  {
    // ---- BPK packing (Fix Hunting toggle on; needed for 554K @ partial lock) ----
    // Shared with the normal-mode packer so the two can never drift, and so the
    // serial lab tunables apply identically in both. See fillMotor11Bpk().
    // (appliedTorque is set by the ESP_14 frame below.)
    fillMotor11Bpk(frame.data, MOTOR_11_counter);
  }

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0A7); // for 0x0A7

  MOTOR_11_counter++;
  if (MOTOR_11_counter > 0x4F)
  {
    MOTOR_11_counter = 0x40;
  }

  standaloneTx(frame);
  /*
  0xd2,0x3d,0xcd,0x28,0x4c,0x14,0x22,0x4b,0x24,0xac,0xfa,0x55,0x66,0x80,0x0d,0x6c
  */

  // MQB ESP_14 (0x08A, DLC 8) - ESP-to-AWD coupling-range limits.
  // BR_Vorg_Quer_Min/Max (lateral stability range), BR_Vorg_Allrad_Min/Max (AWD range).
  // Old 0CQ note: 100 % torque = 2000 Nm, data[7] has a massive effect on engagement.
  // VAQ K-matrix: reads BR_Status_Quer_ESP (b3 bits 3-5: 0 cross lock
  // deactivated, 1 ESP error, 2 comms disturbed, 3 ESP ready, 4 ESP requests
  // cross lock, 5 AYC support), BR_Vorg_Quer_Min (b4) and BR_Vorg_Quer_Max (b5),
  // 0.4 %/bit, 252 = quick close/open, 254 init, 255 error. The Allrad bytes
  // b6/b7 are NOT read by the VAQ. 0CQ sends b3 = 0x00 = 'cross lock
  // deactivated' - PRIME SUSPECT if the VAQ never engages: try b3 = 0x18
  // (ready) or 0x20 (ESP requests cross lock) with OVR 08A 3 0x18 / 0x20.
  //
  // BENCH RESULT 2026-09-17 (real 0CQ907554E VAQ): this frame IS the lock request.
  //   - BR_Status_Quer_ESP must be >= 3 (0x18 ready / 0x20 request / 0x28 AYC);
  //     0 "deactivated" -> always 0 %, whatever Min/Max say.
  //   - QUER_Ist_Proz follows BR_Vorg_Quer_Min 1:1 (0.4 %/bit): 0x0A -> 4 %,
  //     0x32 -> 20 %, 0x7D -> 50 %, 0xC8/0xE1/0xFA -> 80 % (cap at standstill).
  //   - Min > Max is rejected (0 %, pump off). Min 0 with Max > 0 -> ~11 %
  //     rule-mode preload. Min = Max = 0 -> 0 %, pump idles at 15 % PWM.
  //   - Motor_11 packing (FIXHUNT), Charisma, rpm, wheel-speed splits: no effect.
  //   Both bytes have to change together, which is why single-byte sweeps
  //   never found it. The torque-ceiling scaling of the 0CQ path is wrong
  //   here: the VAQ wants plain percent.
  frame.identifier = ESP_14; // ESP_14 0x08A
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;           // [KM ESP_14.ESP_14_CRC] [REA audit §4: no CRC check]
  frame.data[1] = ESP_14_counter; // 0x10..0x1F [KM ESP_14_BZ b1[0-3], ESP_14_Status_DSR b1[4-7]=1] [REA audit §4: not read (only b3-b5 decoded)]
  frame.data[2] = 0x00;           // [KM ESP_14_Anf_Lenkmomoffset_DSR low, 0.01 Nm] [REA audit §4: not read]

  // Cross-lock request in plain percent: 0..250 = 0..100 % (0.4 %/bit).
  // OEM code (spec_gen5_0cq §8.8, D20): the VAQ reads b3 bits 3-5, b4 and b5 -
  // this layout matches. 2026-11-27 (lockpath_gen5_0cq.md F1): linear like gen 50 -
  // the VAQ has the 0CQ's exact-request decoder (FUN_c171da shape) and the bench says
  // QUER_Ist_Proz follows Quer_Min 1:1. Before this it went through the old
  // (target + 20) / 2 curve, so 50 % sent 35 %. The 0.4 %/bit, 250 = 100 % scale is
  // K-matrix + bench only: the VAQ's own scale is in the calibration block missing
  // from the dump (audit §4).
  const uint8_t quer = gen5Esp14LockRequestByte();
  frame.data[3] = quer ? 0x20 : 0x00; // 4 / 0 [KM BR_Status_Quer_ESP b3[3-5]: 0 deaktiviert, 3 ESP_bereit, 4 ESP_Anf_Quersperre, 5 AYC] [REA audit §4/F9: FUN_c24ab6; status 0 or 2 -> open branch]
  frame.data[4] = quer;               // [KM BR_Vorg_Quer_Min 0.4 %, 252 schnell_zu, 254 Init, 255 Fehler] [REA audit §4: Min (FUN_c257ee), same 5-branch decode as the 0CQ (FUN_c171da); scale not in dump]
  frame.data[5] = quer;               // Max = Min = exact [KM BR_Vorg_Quer_Max 0.4 %, 252 schnell_offen] [REA audit §4/F9: Max (FUN_c25108); Min = Max -> exact; 0xFC presumably OPEN as on the 0CQ]

  // Allrad bytes (b6/b7) are not stored by the VAQ (OEM code: its ESP_14 buffer
  // is only 6 bytes long, spec §8.8). V11.00.0: same packing as the 0CQ set
  // (Min = Max = V, 0..250) so the two stay comparable.
  appliedTorque = gen5Esp14LockRequestByte();
  frame.data[6] = appliedTorque; // [KM BR_Vorg_Allrad_Min 0.4 %] [REA audit §4: not stored (6-byte buffer, len table 0xC16350)]
  frame.data[7] = appliedTorque; // [KM BR_Vorg_Allrad_Max 0.4 %] [REA audit §4: not stored]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_08A); // for 0x08A

  ESP_14_counter++;
  if (ESP_14_counter > 0x1F)
  {
    ESP_14_counter = 0x10;
  }
  standaloneTx(frame);

  /*
  0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4,0xd4
  */

  // MQB LWI_01 (0x086, DLC 8) - steering-angle sensor (Lenkwinkelinformation).
  // LWI_Lenkradwinkel (steering wheel angle * 0.1 deg), LWI_Lenkradw_Geschw (rate * 5 deg/s),
  // LWI_Sensorstatus, plus quality bits.
  // VAQ K-matrix: reads BZ, LWI_Sensorstatus (b1 bit 4), QBit (b1 bit 7),
  // LWI_Lenkradwinkel (b2 + b3[0-4], 0.1 deg/bit) and VZ (b3 bit 5). The 0CQ
  // b2 = 0x01 is really Lenkradwinkel low byte = 0.1 deg, harmless.
  // Bench 2026-09-17: the VAQ logged the LWI_01 "missing" DTC (0x00410D) with
  // the 0CQ packing on. Cause: the 0CQ counter runs 0x10..0x1F, which keeps
  // b1 bit 4 = LWI_Sensorstatus = 1 "not calibrated" (K-matrix VAL_ 134). The
  // Haldex never checked it; the VAQ does. Low nibble only -> status 0 "OK".
  frame.identifier = LWI_01; // LWI_01 0x086
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;                  // [KM LWI_01.LWI_01_CRC] [REA audit §4: no CRC check]
  frame.data[1] = LWI_01_counter & 0x0F; // [KM LWI_01_BZ b1[0-3], LWI_Sensorstatus b1.4=0 iO, LWI_QBit_Lenkradwinkel b1.7=0] [REA: getter not traced; bench DTC 0x00410D cured by b1.4 = 0]
  frame.data[2] = 0x01;                  // 0.1 deg [KM LWI_Lenkradwinkel low, 0.1 deg] [REA: not traced]
  frame.data[3] = 0x00;                  // [KM LWI_Lenkradwinkel high b3[0-4], LWI_VZ_Lenkradwinkel b3.5, VZ_Lenkradw_Geschw b3.6, Lenkradw_Geschw low b3.7] [REA: not traced]
  frame.data[4] = 0x00;                  // [KM LWI_Lenkradw_Geschw high, 5 deg/s] [REA: not traced]
  frame.data[5] = 0x00;                  // [KM LWI_Sub_Daten low] [REA: not traced]
  frame.data[6] = 0x00;                  // [KM LWI_Sub_Daten high] [REA: not traced]
  frame.data[7] = 0x00;                  // [KM -] [REA: not traced]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_086); // for 0x086

  LWI_01_counter++;
  if (LWI_01_counter > 0x1F)
  {
    LWI_01_counter = 0x10;
  }

  standaloneTx(frame);
  /*
  0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86,0x86
  */
}

void Gen5_0CQ_VAQ_frames20()
{
  twai_message_t frame = {};
  // MQB Motor_20 (0x121, DLC 8) - accelerator pedal raw/filtered + status.
  // MO_Accelerator_Raw_Value_01 (raw pedal), MO_Fahrpedal_Roh, MO_Pedal_Filt.
  // VAQ K-matrix: reads MO_Fahrpedalrohwert_01 (b1[4-7]+b2[0-3], 0.4 %/bit)
  // and MO_QBit_Fahrpedalwerte_01 (b2 bit 4). Counter 0x0X + b2 0x40 -> pedal
  // raw 0 %, QBit 0 (valid).
  // Bench 2026-09-17: the VAQ logged the Motor_20 "missing" DTC (0x004157,
  // plus 0x004457) with the 0CQ packing on. Bytes 2..5 now match a real MQB
  // idle capture (b2 0x00, b3 0xC0, b4 0x39, b5 0x50) instead of the 0CQ
  // guesses (0x40 0x40 0x19 0x59); the 0CQ never checked them, the VAQ does.
  frame.identifier = MOTOR_20;      // MOTOR_20 0x121
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = 0x00;             // [KM Motor_20.Motor_20_CRC] [REA audit §4: no CRC check]
  frame.data[1] = MOTOR_20_counter; // [KM Motor_20_BZ b1[0-3], MO_Fahrpedalrohwert_01 low b1[4-7]=0] [REA: not traced]
  frame.data[2] = 0x00;             // [KM MO_Fahrpedalrohwert_01 high b2[0-3] (0.4 %, = 0 %), MO_QBit_Fahrpedalwerte_01 b2.4=0, MO_Fahrpedalgradient low b2[5-7]] [REA: not traced]
  frame.data[3] = 0xC0;             // real-car idle [KM MO_Fahrpedalgradient high b3[0-4], MO_Sig_Fahrpedalgradient b3.5, MO_rel_Saugrohrdruck low b3[6-7]] [REA: not traced (0CQ reads bits 28-35 here, spec §3)]
  frame.data[4] = 0x39;             // real-car idle [KM MO_rel_Saugrohrdruck high b4[0-3], _gem_err b4.4, MO_Moment_im_Leerlauf b4.5, ...] [REA: not traced]
  frame.data[5] = 0x50;             // real-car idle [KM MO_Solldrehz_Leerlauf 10 rpm (800 rpm)] [REA: not traced]
  frame.data[6] = 0x7E;             // real-car idle [KM MO_Entkopplung_Sollschlupf b6[0-6], MO_temporaere_Fahrerabwesenheit b6.7] [REA: not traced]
  frame.data[7] = 0xFE;             // real-car idle [KM TSK_a_Soll_gradientenbegrenzt b7[1-7]] [REA: not traced]

  frame.data[0] = calcChecksum(frame.data, ID_SEQ_121); // for 0x121

  MOTOR_20_counter++;
  if (MOTOR_20_counter > 0x0F)
  {
    MOTOR_20_counter = 0x00;
  }

  standaloneTx(frame);
  /*
  0xe9,0x65,0xae,0x6b,0x7b,0x35,0xe5,0x5f,0x4e,0xc7,0x86,0xa2,0xbb,0xdd,0xeb,0xb4
  */

  // MQB ESP_10 (0x116, DLC 8) - lateral dynamics / yaw + lateral accel.
  // ESP_Gierrate (yaw), ESP_Querbeschleunigung (lateral acceleration), status bits.
  // VAQ K-matrix: NOT in the VAQ receive list (only the Haldex reads
  // ESP_*_Fahrtrichtung from it). Kept like-for-like; candidate to drop.
  frame.identifier = ESP_10;                            // ESP_10 0x116
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_10.ESP_10_CRC] [REA audit §4: 0x116 not in the VAQ RX table]
  frame.data[1] = ESP_10_counter;                       // [KM ESP_10_BZ b1[0-3], ESP_QBit_Wegimpuls_VL/VR/HL/HR b1[4-7]] [REA: not received]
  frame.data[2] = 0x01;                                 // [KM ESP_Wegimpuls_VL low] [REA: not received]
  frame.data[3] = 0x04;                                 // [KM ESP_Wegimpuls_VL high b3[0-1], _VR low b3[2-7]] [REA: not received]
  frame.data[4] = 0x00;                                 // [KM ESP_Wegimpuls_VR high b4[0-3], _HL low b4[4-7]] [REA: not received]
  frame.data[5] = 0x40;                                 // [KM ESP_Wegimpuls_HL high b5[0-5], _HR low b5[6-7]] [REA: not received]
  frame.data[6] = 0x00;                                 // [KM ESP_Wegimpuls_HR high] [REA: not received]
  frame.data[7] = 0xFF;                                 // old "affects 40 %" note was a 0CQ copy, impossible [KM ESP_*_Fahrtrichtung 2 bits each] [REA: not received]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_116); // for 0x116

  ESP_10_counter++;
  if (ESP_10_counter > 0x0F)
  {
    ESP_10_counter = 0x00;
  }

  standaloneTx(frame);
  /*
  0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac,0xac
  */

  // MQB ESP_05 (0x106, DLC 8) - brake pressure + brake-light/brake-pedal flags.
  // BR_Bremsdruck (master cylinder pressure), BR_Bremslicht (brake-light), BR_Bremspedal (pedal active).
  // VAQ K-matrix: reads BZ, ESP_QBit_Fahrer_bremst (b1 bit 5), ESP_Fahrer_bremst
  // (b3 bit 2), ESP_Verz_TSK_aktiv (b3 bit 3), ESP_Verz_EPB_aktiv (b7 bit 2).
  // The 0CQ 'b3 affects' finding is ESP_Fahrer_bremst (brake threshold
  // exceeded); 0xC0 leaves it clear.
  // V11.00.0: b3 bit 2 follows brakeForHaldex() ("Follow Brake"); off = 0 as before.
  frame.identifier = ESP_05;                            // ESP_05 0x106
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_05.ESP_05_CRC] [REA audit §4: no CRC check]
  frame.data[1] = ESP_05_counter;                       // 0x80..0x8F [KM ESP_05_BZ b1[0-3], ESP_QBit_Bremsdruck b1.4, ESP_QBit_Fahrer_bremst b1.5, ESP_Schwelle_Unterdruck b1[6-7]=2] [REA: not traced]
  frame.data[2] = 0x64;                                 // 0 bar [KM ESP_Bremsdruck low, 0.3 bar -30] [REA: not traced (0CQ reads bits 16-25)]
  frame.data[3] = 0xC0;                                 // [KM ESP_Bremsdruck high b3[0-1], ESP_Fahrer_bremst b3.2=0, ESP_Verz_TSK_aktiv b3.3, AWV2 flags b3[6-7]] [REA: not traced]
  if (brakeForHaldex())
  {
    frame.data[3] = frame.data[3] | (1 << 2); // [KM ESP_05.ESP_Fahrer_bremst] [REA: not traced]
  }
  frame.data[4] = 0x00;                                 // [KM ECD/HDC/Autohold/HBA/Prefill flags] [REA: not traced]
  frame.data[5] = 0x00;                                 // [KM ESP_Status_Anfahrhilfe, HDC_aktiv, StartStopp_Info, ESP_Eingr_* flags] [REA: not traced]
  frame.data[6] = 0xFD;                                 // [KM ESP_BKV_Unterdruck 4 mbar] [REA: not traced]
  frame.data[7] = 0x00;                                 // old "affects on/off" (was 0x10 = b7.4 ESP_Verzoeg_EPB_verf) [KM Autohold_aktiv b7.0, ESP_Verz_EPB_aktiv b7.2, ECD_Bremslicht b7.3] [REA: not traced]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_106); // for 0x106

  ESP_05_counter++;
  if (ESP_05_counter > 0x8F)
  {
    ESP_05_counter = 0x80;
  }

  standaloneTx(frame);
  /*
  0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07,0x07
  */

  // MQB EPB_01 (0x104, DLC 8) - electronic parking brake state.
  // VAQ K-matrix: NOT in the VAQ receive list. Kept like-for-like.
  frame.identifier = EPB_01;                            // EPB_01 0x104
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM EPB_01.EPB_01_CRC] [REA audit §4: 0x104 not in the VAQ RX table]
  frame.data[1] = EPB_01_counter;                       // 0x30..0x3F [KM EPB_01_BZ b1[0-3], EPB_QBit_* b1[4-5], EPB_Freig_Verzoeg_Anf b1.7] [REA: not received]
  frame.data[2] = 0xA6;                                 // [KM EPB_Verzoeg_Anf 0.048-7.968 m/s2] [REA: not received]
  frame.data[3] = 0x00;                                 // [KM -] [REA: not received]
  frame.data[4] = 0xE6;                                 // [KM EPB_Pedalweg_Kuppl 0.4 %] [REA: not received]
  frame.data[5] = 0x00;                                 // [KM -] [REA: not received]
  frame.data[6] = 0x00;                                 // [KM EPB_DAA_Randbed_erf, EPB_Fehlerstatus, EPB_Schalterposition, QBit] [REA: not received]
  frame.data[7] = 0x31;                                 // [KM EPB_Spannkraft b7[0-4] kN, EPB_Status b7[5-6]] [REA: not received]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_104); // for 0x104

  EPB_01_counter++;
  if (EPB_01_counter > 0x3F)
  {
    EPB_01_counter = 0x30;
  }

  standaloneTx(frame);
  /*
  0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05,0x05
  */

  // MQB ESP_02 (0x101, DLC 8) - ESP brake/yaw status broadcast.
  // VAQ K-matrix: reads BZ, the three QBits (b1 bits 4-6), Querbeschleunigung
  // (b2, 0.01 g - 1.27), Laengsbeschl (b3 + b4[0-1], 0.03125 m/s2 - 16),
  // Gierrate (b5 + b6[0-5], 0.01 deg/s) and VZ_Gierrate (b6 bit 6). 0CQ values
  // decode to -0.01 g lateral, +0.47 m/s2 longitudinal, 0.12 deg/s yaw.
  // Bench 2026-09-17: the VAQ logged the ESP_02 "missing" DTC (0x00410F) with
  // the 0CQ packing on. Cause: the 0CQ counter runs 0x00..0x1F, so for half
  // of every cycle b1 bit 4 = 1 - per the K-matrix b1.4 is ESP_QBit_Gierrate
  // (b1.5 QBit_Laengsbeschl, b1.6 QBit_Querb), "replacement/error value"
  // (K-matrix VAL_ 257). Low nibble only -> all three QBits (b1[4-6]) = 0 valid.
  frame.identifier = ESP_02;                            // ESP_02 0x101
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_02.ESP_02_CRC] [REA audit §4: no CRC check]
  frame.data[1] = ESP_02_counter & 0x0F;                // [KM ESP_02_BZ b1[0-3], ESP_QBit_Gierrate b1.4, QBit_Laengsbeschl b1.5, QBit_Querb b1.6 = 0] [REA: not traced; bench DTC 0x00410F cured by QBits = 0]
  frame.data[2] = 0x7E;                                 // -0.01 g [KM ESP_Querbeschleunigung 0.01 g -1.27] [REA: not traced]
  frame.data[3] = 0x0F;                                 // [KM ESP_Laengsbeschl low, 0.03125 m/s2 -16] [REA: not traced]
  frame.data[4] = 0x82;                                 // +0.47 m/s2 [KM ESP_Laengsbeschl high b4[0-1], ESC flags b4[2-6], ESP_QBit_Anf_Vert_Wank b4.7=1] [REA: not traced]
  frame.data[5] = 0x0C;                                 // 0.12 deg/s [KM ESP_Gierrate low, 0.01 deg/s] [REA: not traced]
  frame.data[6] = 0x40;                                 // [KM ESP_Gierrate high b6[0-5], ESP_VZ_Gierrate b6.6=1 negativ, ESP_Notbremsanzeige b6.7] [REA: not traced]
  frame.data[7] = 0x00;                                 // [KM ESP_SpannungsAnf b7.0, ESP_PLA_Abbruch b7[1-3], ESP_Status_ESP_PLA b7[4-7]] [REA: not traced]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_101); // for 0x101

  ESP_02_counter++;
  if (ESP_02_counter > 0x1F)
  {
    ESP_02_counter = 0x00;
  }

  standaloneTx(frame);
  /*
  0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa
  */

  // MQB ESP_21 (0x0FD, DLC 8) - ESP wheel-speed/dynamics diagnostics.
  // VAQ K-matrix: reads BZ and b7 bits 0 ABS_Bremsung, 1 ASR_Anf, 4
  // EDS_Eingriff, 5 ESP_Eingriff. 0CQ b7 = 0x00 -> no interventions.
  // V11.00.0: ABS_Bremsung (b7 bit 0) carries absBrakingForHaldex() (the car's ABS).
  frame.identifier = ESP_21;                            // ESP_21 0x0fd
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_21.ESP_21_CRC] [REA audit §4: no CRC check]
  frame.data[1] = ESP_21_counter;                       // 0x00..0x1F [KM ESP_21_BZ b1[0-3], BR_Eingriffsmoment low b1[4-7]] [REA: not traced]
  frame.data[2] = 0x1F;                                 // [KM BR_Eingriffsmoment high b2[0-5], ESP_PLA_Bremseingriff b2.6, ESP_Diagnose b2.7] [REA: not traced]
  frame.data[3] = 0x80;                                 // [KM ESC_Reku_Freigabe, v_Signal_Qualifier, ..., OBD_QBit_Schlechtweg b3.7=1] [REA: not traced]
  frame.data[4] = 0x00;                                 // [KM ESP_v_Signal low, 0.01 km/h] [REA: not traced]
  frame.data[5] = 0x00;                                 // [KM ESP_v_Signal high] [REA: not traced]
  frame.data[6] = 0x00;                                 // [KM ASR/ESP_Tastung_passiv, ESP_Systemstatus, ..., ESP_QBit_v_Signal b6.7] [REA: not traced]
  frame.data[7] = 0x00;                                 // no intervention [KM ABS_Bremsung b7.0, ASR_Anf b7.1, EDS_Eingriff b7.4, ESP_Eingriff b7.5] [REA: not traced]
  if (absBrakingForHaldex())
  {
    frame.data[7] = frame.data[7] | (1 << 0); // [KM ESP_21.ABS_Bremsung] [REA: not traced]
  }
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_0fd); // for 0x0fd (over the finished bytes)

  ESP_21_counter++;
  if (ESP_21_counter > 0x1F)
  {
    ESP_21_counter = 0x00;
  }

  standaloneTx(frame);

  /*
  0xb4,0xef,0xf8,0x49,0x1e,0xe5,0xc2,0xc0,0x97,0x19,0x3c,0xc9,0xf1,0x98,0xd6,0x61
  */
}

void Gen5_0CQ_VAQ_frames25()
{
  twai_message_t frame = {};
  // MQB Kombi_01 (0x30B, DLC 8) - instrument cluster broadcast.
  // KBI_Kilometerstand (odometer), KBI_Geschw_Anzeige (displayed speed), warning lamps.
  // VAQ K-matrix: reads only KBI_Handbremse (b2 bit 7). 0CQ b2 = 0x02 -> off.
  // Handbrake-follow rewrites this bit for gen 52 too (see CAN/CAN.cpp).
  // Bench 2026-09-17: the VAQ logged the Kombi_01 "missing" DTC (0x00410E)
  // with the static 0CQ frame on. K-matrix: Kombi_01_BZ is b1[0-3], a rolling
  // counter the 0CQ never needed advanced. Roll it for the VAQ.
  // REA: audit §4 found no counter check in the VAQ's RX copy routine, so what
  // the static BZ tripped (a timeout/plausibility monitor?) is not traced.
  static uint8_t kombi01Bz = 0;
  frame.identifier = KOMBI_01;                          // Kombi_01 0x30B
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x10;                                 // [KM KBI_*_Lampe b0[0-3]=0, KBI_SILA_gueltig b0.4=1] [REA: not traced]
  frame.data[1] = (uint8_t)(0x20 | (kombi01Bz & 0x0F)); // rolling [KM Kombi_01_BZ b1[0-3], KBI_Anzeigestatus_GRA b1[5-6]=1] [REA: not traced; bench DTC 0x00410E cured by rolling it]
  kombi01Bz++;
  frame.data[2] = 0x02; // [KM KBI_MFA_v_Einheit_01 b2.1=1, KBI_Handbremse b2.7=0] [REA: not traced]
  if (handbrakeForHaldex())
  {
    frame.data[2] = frame.data[2] | (1 << 7); // [KM Kombi_01.KBI_Handbremse] [REA: not traced]
  }
  frame.data[3] = 0x00; // (not odometer) [KM KBI_V_Digital low] [REA: not traced]
  frame.data[4] = 0x0C; // [KM KBI_V_Digital high b4.0, PLA/NV/LIM display flags] [REA: not traced]
  frame.data[5] = 0x00; // [KM KBI_Audioabsenkung_MIB b5[0-1]] [REA: not traced]
  frame.data[6] = 0x00; // [KM KBI_angez_Geschw low, 0.32 km/h] [REA: not traced]
  frame.data[7] = 0x24; // [KM KBI_angez_Geschw high b7[0-1], KBI_Einheit_Tacho b7.2, ACC/SWA flags] [REA: not traced]
  standaloneTx(frame);
}

void Gen5_0CQ_VAQ_frames100()
{
  twai_message_t frame = {};
  // MQB ESP_23 (0x5BE, DLC 8) - longitudinal/lateral acceleration, tyre data.
  // BR_Laengsbeschleunigung (longitudinal G), BR_Querbeschleunigung (lateral G), BR_Tire_Circumference.
  // VAQ K-matrix: NOT in the VAQ receive list. Kept like-for-like.
  frame.identifier = ESP_23;                            // ESP_23 0x5be - this is fixed in Savvy but CHKS in Kmatrix?
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_23.ESP_23_CRC] [REA audit R6: 0x5BE not in the 0CQ or VAQ RX table]
  frame.data[1] = ESP_23_counter;                       // [KM ESP_23_BZ b1[0-3], ESP_Gierrate_Offset_2 low b1[4-7]] [REA: not received]
  frame.data[2] = 0xBF;                                 // [KM ESP_Gierrate_Offset_2 high b2[0-6] (0.01-10.23 deg/s), ESP_Lenkwinkel_Offset low b2.7] [REA: not received]
  frame.data[3] = 0x7F;                                 // [KM ESP_Lenkwinkel_Offset high (0.1-25.5 deg)] [REA: not received]
  frame.data[4] = 0x00;                                 // [KM BR_Reifenumfang_sekundaer low, mm] [REA: not received]
  frame.data[5] = 0x00;                                 // [KM BR_Reifenumfang_sekundaer high b5[0-3], BR_QBit_Reifenumfang_sekundaer b5.4] [REA: not received]
  frame.data[6] = 0x7C;                                 // [KM ESP_Querbeschleunigung_Offset b6[2-7] (0.01-0.3 g)] [REA: not received]
  frame.data[7] = 0x78;                                 // [KM ESP_Laengsbeschleunigung_Offset (0.03125-3.9375 m/s2)] [REA: not received]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_5be); // for 0x5be

  ESP_23_counter++;
  if (ESP_23_counter > 0x1F)
  {
    ESP_23_counter = 0x00;
  }

  standaloneTx(frame);
  /*
    0xc9,0x21,0x6f,0x63,0xd2,0x42,0x6a,0x77,0x4a,0x3d,0xb0,0x62,0x9f,0x38,0xcd,0x5c
    */

  // MQB Parkhilfe_04 (0x54B, DLC 8) - park-assist module state broadcast.
  // VAQ K-matrix: NOT in the VAQ receive list. Kept like-for-like.
  frame.identifier = Parkhilfe_04; // Parkhilfe_04 0x54B
  frame.data_length_code = 8;      // DLC 8
  frame.data[0] = 0x00;            // [KM -] [REA audit R6: 0x54B not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x00;            // [KM PH_Verschmutzungsmeldung b1[4-7]] [REA: not received]
  frame.data[2] = 0x00;            // [KM PH_Aufschaltursache b2[0-4], PH_Ton_Ausgabe b2[5-7]] [REA: not received]
  frame.data[3] = 0x00;            // [KM PH_Ton_Pausenlaenge] [REA: not received]
  frame.data[4] = 0x00;            // [KM -] [REA: not received]
  frame.data[5] = 0x00;            // [KM -] [REA: not received]
  frame.data[6] = 0x00;            // [KM PH_Ton_Richtung b6[1-3], PH_Ton_Lautstaerke b6[4-6], BCM_WAH_Meldung low b6.7] [REA: not received]
  frame.data[7] = 0x24;            // [KM BCM_WAH_Meldung high b7[0-1], PDC_Charisma_Status b7[2-3], PDC_Charisma_FahrPr b7[4-7]] [REA: not received]
  standaloneTx(frame);

  // MQB Gateway_72 (0x3DB, DLC 8) - gateway routing/diagnostic broadcast.
  // VAQ K-matrix: NOT in the VAQ receive list. Kept like-for-like.
  frame.identifier = GATEWAY_72; // Gateway_72 0x3DB
  frame.data_length_code = 8;    // DLC 8
  frame.data[0] = 0x50;          // [KM Gateway_72 *_alt timeout flags (BCM_01/SMLS_01/ZV_02/Wischer_01/...)] [REA audit R6: 0x3DB not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x80;          // [KM WFS/Licht/ZV flags, BCM1_LDS_Stellung low b1.7] [REA: not received]
  frame.data[2] = 0x00;          // [KM BCM1_LDS_Stellung high, Verdeck/door flags] [REA: not received]
  frame.data[3] = 0x00;          // [KM door/wiper flags, AAG_Anhaenger_erkannt b3.4] [REA: not received]
  frame.data[4] = 0x05;          // [KM KL_Thermomanagement b4[0-1], WFS_Schluessel_Fahrberecht b4[2-5], ...] [REA: not received]
  frame.data[5] = 0x10;          // [KM ZV_verriegelt_soll b5[2-3], ZV_Schluessel_Zugang b5[4-7], ...] [REA: not received]
  frame.data[6] = 0x01;          // [KM WFS_ID_Geb_autorisiert b6.0, BH_Fernlicht/Blinker b6[1-3], BCM1_OBD_FStatus_ATemp b6[4-7]] [REA: not received]
  frame.data[7] = 0x78;          // [KM BCM1_Aussen_Temp_ungef 0.5-50 degC (10 degC)] [REA: not received]
  standaloneTx(frame);

  // MQB Getriebe_14 (0x3C8, DLC 8) - transmission slow broadcast (Charisma, drag torque, launch).
  // VAQ K-matrix: NOT in the VAQ receive list. Kept like-for-like.
  frame.identifier = GETRIEBE_14; // Getriebe_14 0x3C8
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0x00;           // [KM -] [REA audit R6: 0x3C8 not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x00;           // [KM GE_OBD_AbsperrVent b1[4-7]] [REA: not received]
  frame.data[2] = 0x54;           // [KM GE_amax_moeglich low, 0.024-2.016 m/s2] [REA: not received]
  frame.data[3] = 0x24;           // [KM GE_amax_moeglich high b3.0, GE_Charisma_FahrPr b3[1-4], GE_Charisma_Status b3[5-6], WFS b3.7] [REA: not received]
  frame.data[4] = 0x00;           // [KM GE_Verlustmoment, Nm] [REA: not received]
  frame.data[5] = 0x60;           // [KM Freilauf_Charisma_FahrPr b5[0-3], Freilauf_Charisma_Status b5[4-5], WFS b5[6-7]] [REA: not received]
  frame.data[6] = 0x01;           // [KM GE_Zustand_Kuppltemp b6[0-1], GE_LaunchControl b6.3, GE_Heizwunsch b6[4-5], ...] [REA: not received]
  frame.data[7] = 0x51;           // [KM GE_Sumpftemperatur -58 degC (23 degC)] [REA: not received]
  standaloneTx(frame);

  // MQB Motor_14 (0x3BE, DLC 8) - start/stop subsystem state broadcast.
  // MO_StSt_Status (state machine), MO_StSt_Restart (restart event), MO_StSt_Stop (stop event).
  // VAQ K-matrix: reads MO_Gangposition (b2 bits 4-7: 0 N, 1-8 gear, 9 P,
  // 10 S, 11 D/E, 13 R, 14 undefined), MO_Fahrer_bremst (b3 bit 4), its QBit
  // (b3 bit 5) and MO_Kuppl_schalter (b4 bit 5). 0CQ b2 = 0xE6 -> gear 14
  // 'not defined'; try 0x26 (gear 2) if the VAQ wants a real gear.
  frame.identifier = MOTOR_14;                          // Motor_14 0x3BE
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM Motor_14.Motor_14_CRC] [REA 0CQ audit S6: no CRC check]
  frame.data[1] = MOTOR_14_counter;                     // 0x10..0x1F [KM Motor_14_BZ b1[0-3], MO_StartStopp_Status b1[4-5]=1, _Wiederstart b1.6, _Motorstopp b1.7] [REA spec §3: not read]
  frame.data[2] = 0xE6;                                 // [KM MO_Freig_Reku b2[0-1], MO_Kl_75 b2.2, MO_Kl_50 b2.3, MO_Gangposition b2[4-7]=14 'undefined'] [REA spec §3: b2[4-7] = gear, used only if Getriebe_11 is missing (0xD->0xFF, >8->0); VAQ getter not traced]
  frame.data[3] = 0x01;                                 // old "affects on/off" [KM MO_StartStopp_Fahrerwunsch b3[0-1]=1, MO_Fahrer_bremst b3.4, MO_QBit_Fahrer_bremst b3.5, MO_BLS b3.6] [REA spec §3: b3 bits 4/5 COM only, not read by the 0CQ]
  frame.data[4] = 0xC8;                                 // [KM MO_Timeout_ESP b4.0, MO_Aussp_Anlass b4.3, MO_Kuppl_schalter b4.5=0, MO_Interlock b4.6, MO_Motor_laeuft b4.7] [REA spec §3: b4.5 -> 0xCFF3 = (bit != 1)]
  frame.data[5] = 0x80;                                 // [KM MO_Kickdown b5.0, ..., MO_PTC_Status low b5.7] [REA spec §3: not read]
  frame.data[6] = 0x00;                                 // [KM MO_PTC_Status high, MO_QBit_Gangposition b6.2, MO_Signalquelle_Gangposition b6.3, ...] [REA spec §3: not read]
  frame.data[7] = 0x80;                                 // [KM MO_FMAus_Startvariante, MO_Zylinderabschaltung, MO_StartVorauss_erfuellt b7[6-7]] [REA spec §3: not read]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_3be); // for 0x3be

  MOTOR_14_counter++;
  if (MOTOR_14_counter > 0x1F)
  {
    MOTOR_14_counter = 0x10;
  }

  standaloneTx(frame);
  /*
  0x1f,0x28,0xc6,0x85,0xe6,0xf8,0xb0,0x19,0x5b,0x64,0x35,0x21,0xe4,0xf7,0x9c,0x24
  */

  // MQB ESP_07 (0x392, DLC 8) - ESP brake-event/intervention diagnostics.
  // VAQ K-matrix: reads only ESP_Rollenmodus_Deaktivieren (b7 bit 6).
  frame.identifier = ESP_07;                            // ESP_07 0x392
  frame.data_length_code = 8;                           // DLC 8
  frame.data[0] = 0x00;                                 // [KM ESP_07.ESP_07_CRC] [REA 0CQ audit S6: no CRC check]
  frame.data[1] = ESP_07_counter;                       // 0x20..0x2F [KM ESP_07_BZ b1[0-3], ESP_ACC_LDE b1.4, ESP_Allrad_Antrieb b1.5=0, ESP_Codierung_ADS b1[6-7]] [REA spec §3: not read]
  frame.data[2] = 0x00;                                 // [KM ESP_RTA_HL 0.0488 % -6.2] [REA spec §3: not read]
  frame.data[3] = 0x00;                                 // [KM ESP_RTA_HR] [REA spec §3: not read]
  frame.data[4] = 0x00;                                 // [KM ESP_RTA_VR] [REA spec §3: not read]
  frame.data[5] = 0x00;                                 // [KM OBD_Fehler_Radsensor_HL b5[0-3], _HR b5[4-7]] [REA spec §3: not read]
  frame.data[6] = 0x00;                                 // [KM OBD_Fehler_Radsensor_VL b6[0-3], _VR b6[4-7]] [REA spec §3: not read]
  frame.data[7] = 0x00;                                 // [KM ESP_Qualifizierung_Antriebsart b7.0, ..., ESP_Rollenmodus_Deaktivieren b7.6=0] [REA spec §3: b7.6 only, used with engine speed in FUN_c4320c; VAQ getter not traced]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_392); // for 0x392

  ESP_07_counter++;
  if (ESP_07_counter > 0x2F) // V11.00.0: was "> 0x20 -> 0x2F", which ran backwards and stuck at 0x2F (spec_gen5_0cq D15; harmless, the 0CQ doesn't read it)
  {
    ESP_07_counter = 0x20; // counter runs 0x20..0x2F
  }
  standaloneTx(frame);
  /*
   0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91,0x91
   */

  // MQB ESP_29 (0x18C, DLC 8) - ESP slow-rate diagnostic broadcast.
  // VAQ K-matrix: NOT in the VAQ receive list. Kept like-for-like.
  frame.identifier = ESP_29;  // ESP_29 0x18C
  frame.data_length_code = 8; // DLC 8
  frame.data[0] = 0x00;       // [KM - (ESP_29 has no CRC in the K-matrix)] [REA audit R6: 0x18C not in the 0CQ or VAQ RX table]
  frame.data[1] = 0x20;       // held (no roll seen in SavvyCAN) [KM - b1[0-3] (no BZ), ESP_Monitoring_Gierrate b1[4-6]=2, ESP_Monitoring_Laengsb low b1.7] [REA: not received]
  frame.data[2] = 0x59;       // [KM ESP_Monitoring_Laengsb high b2[0-1], _Lenkwinkel b2[2-4], _Querb b2[5-7]] [REA: not received]
  frame.data[3] = 0x00;       // [KM OBD_Fehler_Bremsdruck b3[0-3]] [REA: not received]
  frame.data[4] = 0x00;       // [KM -] [REA: not received]
  frame.data[5] = 0x00;       // [KM -] [REA: not received]
  frame.data[6] = 0x00;       // [KM -] [REA: not received]
  frame.data[7] = 0x00;       // [KM -] [REA: not received]
  standaloneTx(frame);
}

void Gen5_0CQ_VAQ_frames200()
{
  twai_message_t frame = {};
  // PQ Kombi_2 (0x420, DLC 8) - cluster temps (vw_pq.dbc: Kombi_2), same bytes as the
  // Gen4 / 0AY copy. Transmit currently disabled (commented out below).
  // VAQ K-matrix: PQ-era ID, not an MQB FCAN message at all. Transmit stays
  // disabled, exactly as in the 0CQ set. [KM -] [REA audit §4: 0x420 not in the VAQ RX table]
  frame.identifier = mKombi_2; // Kombi_2 0x420
  frame.data_length_code = 8;  // DLC 8
  frame.data[0] = 0x4C;        // Kuehlmitteltemp (coolant * 0.75 - 48 degC)
  frame.data[1] = 0x86;        // Oeltemperatur (oil temp)
  frame.data[2] = 0x85;        // Aussentemperatur_gefiltert (outside-air filtered)
  frame.data[3] = 0x00;        // Aussentemperatur_ungefiltert (outside-air raw)
  frame.data[4] = 0x00;        // reserved
  frame.data[5] = 0x30;        // status
  frame.data[6] = 0xFF;        // reserved
  frame.data[7] = 0x04;        // reserved / counter
  // standaloneTx(frame);
}

void Gen5_0CQ_VAQ_frames1000()
{
  twai_message_t frame = {};
  // MQB Motor_07 (0x640, DLC 8) - engine slow-rate diagnostics broadcast.
  // VAQ K-matrix: NOT in the VAQ receive list. Kept like-for-like.
  frame.identifier = MOTOR_07; // Motor_07 0x640, 1000 ms
  frame.data_length_code = 8;  // DLC 8
  frame.data[0] = 0xA0;        // (no CRC in KM) [KM Motor_07 QBit_Ansaugluft/Oel/Kuehlmittel_Temp b0[0-2], KL15_Abschaltempfehlung b0.3, ...] [REA: 0CQ not received (audit R6); VAQ in RX table (audit §4), getter not traced]
  frame.data[1] = 0x5A;        // [KM MO_Ansaugluft_Temp 0.75-48 degC] [REA: as b0]
  frame.data[2] = 0x56;        // [KM MO_Oel_Temp -60 degC] [REA: as b0]
  frame.data[3] = 0xA3;        // [KM MO_Kuehlmittel_Temp 0.75-48 degC] [REA: as b0]
  frame.data[4] = 0x80;        // [KM MO_Hoeheninfo 0.00781] [REA: as b0]
  frame.data[5] = 0xA0;        // [KM MO_Kennfeldk b5.0, MO_Versionsinfo_02 b5[1-5], QBit_Hoeheninfo b5.6, Getriebe_kuehlen b5.7] [REA: as b0]
  frame.data[6] = 0x59;        // [KM MO_Mom_Traegheit_02 b6[0-4], MO_Heizungspumpenansteuerung b6[5-7]] [REA: as b0]
  frame.data[7] = 0x01;        // [KM Heizungspumpe high b7.0, MO_SpannungsAnf b7.1, MO_Nachlaufzeit_Heizungspumpe b7[2-7]] [REA: as b0]
  standaloneTx(frame);

  // MQB Charisma_01 (0x385, DLC 8) - drive-mode (Charisma) target per system.
  // VAQ K-matrix: reads CHA_Ziel_FahrPr_VAQ (b4 bits 4-7). 0CQ b4 = 0x02 ->
  // VAQ programme 0 'no function'. Candidates: 0x12 / 0x22 / 0x32 (programme
  // 1 / 2 / 3) via OVR 385 4 0x12 etc.
  frame.identifier = CHARISMA_01; // Charisma_01 0x385
  frame.data_length_code = 8;     // DLC 8 no effect from any
  frame.data[0] = 0x00;           // (no CRC in KM) [KM Charisma_01 CHA_Ziel_FahrPr_AGA b0[0-3], _ESP b0[4-7]] [REA: 0CQ not received (audit R6); VAQ in RX table (audit §4), getter not traced]
  frame.data[1] = 0x00;           // [KM CHA_Ziel_FahrPr_Freilauf b1[0-3], CHA_Fahrer_Umschaltung b1.6, _BMA b1.7] [REA: as b0]
  frame.data[2] = 0x22;           // [KM CHA_Ziel_FahrPr_MO b2[0-3]=2, _GE b2[4-7]=2] [REA: as b0]
  frame.data[3] = 0x02;           // [KM CHA_Ziel_FahrPr_ALR b3[0-3]=2 (Haldex), _MO_BZS b3[4-7]] [REA: as b0]
  frame.data[4] = 0x02;           // [KM CHA_Ziel_FahrPr_DR b4[0-3]=2, CHA_Ziel_FahrPr_VAQ b4[4-7]=0 'keine_Funktion'] [REA: as b0]
  frame.data[5] = 0x20;           // [KM CHA_Ziel_FahrPr_AFS b5[0-3], _RGS b5[4-7]] [REA: as b0]
  frame.data[6] = 0x02;           // [KM CHA_Ziel_FahrPr_EPS b6[0-3], _ACC b6[4-7]] [REA: as b0]
  frame.data[7] = 0x02;           // [KM CHA_Ziel_FahrPr_SAK b7[0-3], _MO_StSt b7[4-7]] [REA: as b0]
  standaloneTx(frame);

  // MQB Systeminfo_01 (0x585, DLC 8) - system identification/info broadcast.
  // VAQ K-matrix: reads SI_NWDF (b1 bit 2) and SI_NWDF_gueltig (b1 bit 3).
  // 0CQ b1 = 0x3C sets both (network diagnostics released and valid).
  frame.identifier = SYSTEMINFO_01; // Systeminfo_01 0x585
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = 0x84;             // (no CRC in KM) [KM Systeminfo_01 SI_Sammel_SG_Fehler b0[0-5], SI_P_Mode_gueltig b0.6, SI_Diagnose_Aktiv b0.7] [REA spec §3: not read]
  frame.data[1] = 0x3C;             // [KM SI_QRS_Mode b1.0, SI_T_Mode b1.1, SI_NWDF b1.2=1, SI_NWDF_gueltig b1.3=1, SI_Sammelfehler b1.4=1, GW_KD_Fehler b1.5=1, ...] [REA spec §3: b1 bits 2/3 only, monitor-enable (FUN_c20236/c4b482); VAQ getter not traced]
  frame.data[2] = 0x00;             // [KM SI_BUS_01..08] [REA spec §3: not read]
  frame.data[3] = 0x7F;             // [KM SI_BUS_09..15] [REA spec §3: not read]
  frame.data[4] = 0x14;             // [KM SI_Bus_Identifikation] [REA spec §3: not read]
  frame.data[5] = 0x00;             // [KM -] [REA spec §3: not read]
  frame.data[6] = 0x00;             // [KM -] [REA spec §3: not read]
  frame.data[7] = 0x00;             // [KM -] [REA spec §3: not read]
  standaloneTx(frame);

  // MQB Motor_Code_01 (0x641, DLC 8) - engine code / identification broadcast.
  // VAQ K-matrix: reads MO_Faktor_Momente_02 (b1 bits 4-5) and MO_Kraftstoffart
  // (b4 bits 4-7). b4 = 0x14 -> petrol. OEM code (spec_gen5_0cq §8.8): the VAQ
  // reads Motor_Code_01 b1 bits 4-5 at the same place as the 0CQ.
  // V11.00.0: Faktor = 1 set on purpose (spec D18), duplicate header lines gone
  // (D16). Same bytes as before, so nothing changes on the wire. The checksum is
  // still left at 0 here (it always was on the VAQ set).
  frame.identifier = MOTOR_CODE_01; // Motor_Code_01 0x641
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = 0x00;             // left 0 [KM Motor_Code_01.Motor_Code_01_CRC] [REA audit §4: no CRC check]
  frame.data[1] = (1 << 4) | (MOTOR_CODE_01_counter & 0x0F); // [KM Motor_Code_01_BZ b1[0-3], MO_Faktor_Momente_02 b1[4-5]=1, MO_Hybridfahrzeug b1[6-7]] [REA spec §8.8: VAQ COM table has b1[4-5] at the same place; use not re-checked (audit §4)]
  frame.data[2] = 0x2B;                  // [KM MO_Code] [REA: not traced]
  frame.data[3] = 0x53;                  // [KM MO_Getriebe_Code b3[0-5]=19 DQ250, MO_StartStopp_Codiert b3.6, MO_Anzeige_StSt_gueltig b3.7] [REA: not traced]
  frame.data[4] = 0x14;                  // [KM MO_Anzahl_Zyl b4[0-3]=4, MO_Kraftstoffart b4[4-7]=1 Benzin] [REA: not traced]
  frame.data[5] = 0x14;                  // [KM MO_Hubraum b5[0-6] 0.1 l, MO_Ansaugsystem b5.7] [REA: not traced]
  frame.data[6] = 0xD7;                  // [KM MO_Leistung low, kW] [REA: not traced]
  frame.data[7] = 0x24;                  // [KM MO_Leistung high b7.0, MO_OBD_Typ, MO_DPF_verbaut, TSK_Codierung] [REA: not traced]

  MOTOR_CODE_01_counter++;
  if (MOTOR_CODE_01_counter > 0x1F)
  {
    MOTOR_CODE_01_counter = 0x10;
  }

  standaloneTx(frame);
  /*
  0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47,0x47
  */

  // MQB ESP_20 (0x65D, DLC 8) - ESP slow diagnostic broadcast incl. tyre circumference.
  // VAQ K-matrix: reads BR_Systemart (b1 bits 4-5), BR_QBit_Reifenumfang (b6
  // bit 3) and BR_Reifenumfang (b6[4-7] + b7, mm). Counter 0x30-0x3F ->
  // Systemart 3 'ESP with EPB'; b6/b7 = 0xE2/0x79 -> 1950 mm, QBit 0.
  frame.identifier = ESP_20;                            // ESP_20 0x65D
  frame.data_length_code = 8;                           // DLC 8 (no effect from any byte)
  frame.data[0] = 0x00;                                 // [KM ESP_20.ESP_20_CRC] [REA 0CQ audit S6: no CRC check]
  frame.data[1] = ESP_20_counter;                       // 0x30..0x3F [KM ESP_20_BZ b1[0-3], BR_Systemart b1[4-5]=3 'ESP_mit_integrierter_EPB', ESP_SpannungsAnf_02 b1[6-7]] [REA spec §3/§8.8: b1[4-5] read (0CQ + VAQ); 3 = gate that disables the Kombi_01 handbrake flag]
  frame.data[2] = 0x2B;                                 // [KM ESP_Zaehnezahl (43)] [REA spec §3: not read]
  frame.data[3] = 0x10;                                 // [KM ESP_Charisma_FahrPr b3[0-3], ESP_Charisma_Status b3[4-5]=1, Wiederstart_Anz b3[6-7]] [REA spec §3: not read]
  frame.data[4] = 0x00;                                 // [KM ESP_Wiederstart/Stoppverbot_Anz flags] [REA spec §3: not read]
  frame.data[5] = 0x00;                                 // [KM Stoppverbot_Anz, ESP_Dachrelingsensor b5[2-3], HDC_Charisma_FahrPr low b5[5-7]] [REA spec §3: not read]
  frame.data[6] = 0xE2;                                 // [KM HDC_Charisma_Status b6[1-2], BR_QBit_Reifenumfang b6.3=0, BR_Reifenumfang low b6[4-7]] [REA spec §3: bits 52-63 read; b6.3 COM only]
  frame.data[7] = 0x79;                                 // 0x79E = 1950 mm [KM BR_Reifenumfang high, mm] [REA spec §3: tyre circumference -> rolling radius 0xCEBE = mm x1024/6283]
  frame.data[0] = calcChecksum(frame.data, ID_SEQ_65d); // for 0x65d

  ESP_20_counter++;
  if (ESP_20_counter > 0x3F)
  {
    ESP_20_counter = 0x30;
  }

  standaloneTx(frame);
  /*
  0xac,0xb3,0xab,0xeb,0x7a,0xe1,0x3b,0xf7,0x73,0xba,0x7c,0x9e,0x06,0x5f,0x02,0xd9
  */

  // MQB Diagnose_01 (0x6B2, DLC 8) - generic diagnostic broadcast.
  // VAQ K-matrix: reads DGN_Verlernzaehler (b0), KBI_Kilometerstand (b1-b3[0-3])
  // and the date/time fields. All static in this set.
  frame.identifier = DIAGNOSE_01; // Diagnose_01 0x6B2
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0x30;           // (no CRC in KM) [KM Diagnose_01.DGN_Verlernzaehler] [REA spec §3: b0 drive-cycle counter (FUN_c4c198), fault memory only - not control]
  frame.data[1] = 0x4D;           // [KM KBI_Kilometerstand bits 8-27, km] [REA spec §3: mileage stamp for fault memory (FUN_c1c582)]
  frame.data[2] = 0x58;           // [KM KBI_Kilometerstand] [REA spec §3: as b1]
  frame.data[3] = 0xA2;           // [KM KBI_Kilometerstand high b3[0-3], UH_Jahr low b3[4-7] (+2000)] [REA spec §3: fault-memory time stamp]
  frame.data[4] = 0x89;           // [KM UH_Jahr high b4[0-2], UH_Monat b4[3-6], UH_Tag low b4.7] [REA spec §3: time stamp]
  frame.data[5] = 0x85;           // [KM UH_Tag high b5[0-3], UH_Stunde low b5[4-7]] [REA spec §3: time stamp]
  frame.data[6] = 0x3F;           // car toggles 3F/BF [KM UH_Stunde high b6.0, UH_Minute b6[1-6], UH_Sekunde low b6.7] [REA spec §3: time stamp]
  frame.data[7] = 0x30;           // car steps 2D,2D,2E,2E.. [KM UH_Sekunde high b7[0-4], Vehicle_Driving_Cycle b7.5, Kombi_02_alt b7.6, Uhrzeit_01_alt b7.7] [REA spec §3: time stamp]
  standaloneTx(frame);

  // MQB Kombi_02 (0x6B7, DLC 8) - instrument cluster slow-rate broadcast.
  // VAQ K-matrix: reads KBI_Standzeit_02 (b2[4-7] .. b4[0-4], seconds).
  frame.identifier = KOMBI_02; // Kombi_02 0x6B7
  frame.data_length_code = 8;  // DLC 8
  frame.data[0] = 0x4D;        // (no CRC in KM) [KM Kombi_02.KBI_Kilometerstand bits 0-19, km] [REA spec §3: not read]
  frame.data[1] = 0x58;        // [KM KBI_Kilometerstand] [REA spec §3: not read]
  frame.data[2] = 0xF2;        // [KM KBI_Kilometerstand high b2[0-3], KBI_Standzeit_02 low b2[4-7], s] [REA spec §3: bits 20-36 read ONCE at start, <= 0x1FFFC seeds the clutch-temperature model 0xCEF6]
  frame.data[3] = 0xEE;        // [KM KBI_Standzeit_02] [REA spec §3: as b2]
  frame.data[4] = 0x04;        // standing time 20207 s [KM KBI_Standzeit_02 high b4.0, KBI_Reserve_Warnung_Sek b4.6, KBI_RDK_Kalibrier_Anf b4.7] [REA spec §3: bit 36 = last Standzeit bit]
  frame.data[5] = 0x2B;        // [KM KBI_Inhalt_Tank b5[0-6] l, KBI_FStatus_Tank b5.7] [REA spec §3: not read]
  frame.data[6] = 0x00;        // [KM KBI_aktive_Laengsfunktion b6[0-2], ..., KBI_QBit_Aussen_Temp_gef b6.7] [REA spec §3: not read]
  frame.data[7] = 0x78;        // [KM KBI_Aussen_Temp_gef 0.5-50 degC (10 degC)] [REA spec §3: not read]
  standaloneTx(frame);
}
