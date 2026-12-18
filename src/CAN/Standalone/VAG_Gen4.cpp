// VAG Gen4 (0BR / 0BS / 2K, generation 4) standalone frames - PQ frame set
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// Gen4 Standalone Frames (0BR / 0BS / 2K, PQ frame set).
// V11.00.0: rebuilt from the OEM code (documents/haldex-binaries/leaf_trace/
// spec_gen4_0br.md). The lock request is Bremse_4 byte 0 (linear, no counter/CRC
// check). Every other frame the unit monitors is sent with steady, plausible
// content so it never logs a false "missing message" fault - its own genuine
// protections (over-temperature, limp, lamp) are left alone and reported.
// Replays steering (LW_1) from a 16-step capture (lws2[]).
// All frames go out on the haldex bus (CAN_BUS_1).
// V11.00.13 per-byte tags: [KM msg.signal scale] = vw_pq.dbc (PQ35/46 KMatrix
// naming), [REA ...] = what the 0BR's own code does with the byte - sources
// leaf_trace/audit_gen4_0br.md (overrules) + spec_gen4_0br.md §3 (bytes read,
// audit #11/#45 CONFIRMED in sw3016/3017/4013/5010). "not copied" = beyond the
// unit's RX copy length (min DLC, spec §1), so it can never be read.

// Gen4-only rolling counters. "static" here = private to this file.
static uint8_t gen4Bremse5Counter = 0; // Bremse_5 b6 high nibble, 0..15 (not checked by the 0BR)
static uint8_t gen4Bremse8Counter = 0; // Bremse_8 b1 low nibble, 0..15 (not checked by the 0BR)

// ---- Small helpers -------------------------------------------------------------

// Wheel / vehicle speed word for Bremse_3 (and Bremse_1 b2-3) on Gen4.
// Bremse_3 carries each wheel as a 15-bit 0.01 km/h value in bits 1-15 of a
// 16-bit word (bit 0 is a spare flag), so word = km/h x 100 x 2.
// Real vehicle speed when the car's CAN is connected; otherwise a steady
// 10 km/h, close to the ~9.9 km/h (0x07B6-0x07D2) the pre-V11 frames sent.
// All four wheels get the same value: no fake slip (spec_gen4_0br §5).
static uint16_t gen4SpeedWord()
{
  uint16_t speedKmh = 10; // fallback when no real speed is known
  if (hasCANChassis)
  {
    speedKmh = receivedVehicleSpeed; // real speed from the car's ABS / engine frames
  }
  if (speedKmh > 326)
  {
    speedKmh = 326; // top of the 15-bit 0.01 km/h range
  }
  uint16_t speedWord = (uint16_t)(speedKmh * 100) << 1; // 0.01 km/h steps, shifted past spare bit 0
  return speedWord;
}

void Gen4_frames10()
{
  twai_message_t frame = {};
  // PQ LW_1 / mLW_1 (0x0C2, DLC 8) - steering-angle replay (vw_pq.dbc: LW_1).
  frame.identifier = mLW_1;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  // Byte layout as the 0BR reads it (spec_gen4_0br §3); replay table is fine (§5).
  // mLW_1_counter is shared with Gen2, which steps it in 0x10s: mask it to the 16-row
  // table so a generation change at runtime can't read past lws2 (V11.00.8)
  mLW_1_counter = mLW_1_counter & 0x0F;
  frame.data[0] = lws2[mLW_1_counter][0]; // [KM Lenkwinkel_1.LW1_LRW low, 15 bit 0.04375 deg] [REA 0BR: steering angle]
  frame.data[1] = lws2[mLW_1_counter][1]; // [KM LW1_LRW bits 8-14 + b1.7 LW1_LRW_Sign] [REA 0BR: angle + sign]
  frame.data[2] = lws2[mLW_1_counter][2]; // [KM LW1_Lenk_Gesch low, 0.04375 deg/s] [REA 0BR: not read]
  frame.data[3] = lws2[mLW_1_counter][3]; // [KM LW1_Lenk_Gesch high + b3.7 LW1_Gesch_Sign] [REA 0BR: not read]
  frame.data[4] = lws2[mLW_1_counter][4]; // [KM LW1_ID] [REA 0BR: read]
  frame.data[5] = lws2[mLW_1_counter][5]; // [KM b5.0 LW1_Initquelle, b5.1-2 LW1_Status, b5.3 LW1_Sta_KL30, b5.4-7 LW1_Zaehler] [REA 0BR: status b5.1-2 read, counter not checked]
  frame.data[6] = lws2[mLW_1_counter][6]; // [KM LW1_Kodier] [REA 0BR: not copied (RX len 6)]
  frame.data[7] = lws2[mLW_1_counter][7]; // [KM LW1_CRC] [REA 0BR: not copied (RX len 6)]

  mLW_1_counter++;
  if (mLW_1_counter > 15)
    mLW_1_counter = 0;
  standaloneTx(frame);

  // Speed shared by Bremse_1 and Bremse_3 this cycle (real, or a steady 10 km/h)
  uint16_t speedWord = gen4SpeedWord();

  // PQ Bremse_1 (0x1A0, DLC 8) - ABS/ESP main broadcast (vw_pq.dbc: Bremse_1).
  // The 0BR reads b0.0 ASR request, b0.2 ABS braking, b0.3 EDS, b0.4 ESP,
  // b1.3 / b1.4 and the b7 counter (not checked) - spec_gen4_0br §3. It does
  // NOT read the vehicle speed (b2-3) or b4-6.
  uint8_t bremse1Byte0 = 0x00; // no ASR / ABS / EDS / ESP intervention
  if (absBrakingForHaldex())
  {
    bremse1Byte0 = bremse1Byte0 | (1 << 2); // b0.2 BR1_ABS_Brems: the car's ABS is braking
  }
  frame.identifier = BRAKES1_ID;
  frame.data_length_code = 8;
  frame.data[0] = bremse1Byte0;                     // [KM Bremse_1 b0.0 BR1_ASR_Anf, b0.1 MSR_Anf, b0.2 BR1_ABS_Brems, b0.3 EDS_Ongr, b0.4 ESP_Ongr, b0.5-6 ASR_Ongr, b0.7 EBV] [REA 0BR: b0.0/0.2/0.3/0.4 read; b0.2 = F13E0 -> state 2 together with the brake light (lockpath_gen4_0br #6)] (V11: was 0x20)
  frame.data[1] = 0x00;                             // [KM b1.0-2 lamps ABS/ASR/BK, b1.3 BR1_Lichtschalt, b1.4 BR1_StaDruckschw, b1.5-7] [REA 0BR: b1.3 + b1.4 read] (V11: was 0x40)
  frame.data[2] = (uint8_t)(speedWord & 0xFF);      // [KM b2.0 BR1_BKV_active, b2.1-7 BR1_Rad_kmh low 0.01 km/h] [REA 0BR: not read]
  frame.data[3] = (uint8_t)(speedWord >> 8);        // [KM BR1_Rad_kmh high] [REA 0BR: not read]
  frame.data[4] = 0xFE;                             // [KM BR1_ASRMo_sl 0.39 %] no ASR cut [REA 0BR: not read]
  frame.data[5] = 0xFE;                             // [KM BR1_ASRMo_fa (mux 0) / BR1_MSR_Mo_inv (mux 1) 0.39 %] [REA 0BR: not read]
  frame.data[6] = 0x00;                             // [KM BR1_MSR_Mo 0.39 %] no drag-torque request [REA 0BR: not read]
  frame.data[7] = BRAKES1_counter & 0x0F;           // [KM b7.0-3 BR1_Zaehler, b7.4 ASR_ESP, b7.5 ESPASR_passive, b7.6 Sta_ESP, b7.7 Ersatz_Kmh] [REA 0BR: counter read, not checked]
  BRAKES1_counter++;
  if (BRAKES1_counter > 0x0F)
    BRAKES1_counter = 0; // V11: was 10..0x1F, which jumped F -> A in the nibble (§7 #21)
  standaloneTx(frame);

  // PQ Bremse_3 (0x4A0, DLC 8) - per-wheel speeds (vw_pq.dbc: Bremse_3).
  // V11: four EQUAL, steady speeds (real vehicle speed when we have it). Before
  // V11 these were lock-scaled to fake slip; the lock request is Bremse_4 now (§7 #9).
  frame.identifier = BRAKES3_ID;
  frame.data_length_code = 8;
  frame.data[0] = (uint8_t)(speedWord & 0xFF); // [KM Bremse_3 b0.0 Frei_Bremse_3_1, b0.1-7 Radgeschw__VL_4_1 low 0.01 km/h] [REA 0BR audit #12: word>>1 = wheel speed (own strategy / slip)]
  frame.data[1] = (uint8_t)(speedWord >> 8);   // [KM Radgeschw__VL_4_1 high] [REA 0BR: VL]
  frame.data[2] = (uint8_t)(speedWord & 0xFF); // [KM b2.0 Frei_Bremse_3_2, b2.1-7 Radgeschw__VR_4_1 low] [REA 0BR: VR, bit 0 ignored]
  frame.data[3] = (uint8_t)(speedWord >> 8);   // [KM Radgeschw__VR_4_1 high] [REA 0BR: VR]
  frame.data[4] = (uint8_t)(speedWord & 0xFF); // [KM b4.0 Frei_Bremse_3_3, b4.1-7 Radgeschw__HL_4_1 low] [REA 0BR: HL, bit 0 ignored]
  frame.data[5] = (uint8_t)(speedWord >> 8);   // [KM Radgeschw__HL_4_1 high] [REA 0BR: HL]
  frame.data[6] = (uint8_t)(speedWord & 0xFF); // [KM b6.0 Frei_Bremse_3_4, b6.1-7 Radgeschw__HR_4_1 low] [REA 0BR: HR, bit 0 ignored]
  frame.data[7] = (uint8_t)(speedWord >> 8);   // [KM Radgeschw__HR_4_1 high] [REA 0BR: HR]
  standaloneTx(frame);

  // Bremse_4 byte 0 = the 0BR's direct clutch-torque lock request (OEM code:
  // spec_gen4_0br §2.2 / §2.6):
  //   0 %     -> 0x7F  valid zero request, clutch commanded fully open
  //   1-99 %  -> 0x80 + % x capacity / 11200 (2026-11-27, gen4LockRequestByte: % of the present clutch capacity,
  //              exact up to 44 % cold / 54 % at 90 C, then the top step 0xFD = 14000; 112 internal torque units per
  //              step, 1/16 Nm = 7 Nm per step [REA lockfix_readback_fullscale §6, audit_gen4_0br #41 INF])
  //   100 %   -> 0xFE  "mode 4": request = last cycle's capacity F1B00 (ramped,
  //              target 32000) - always >= 0xFD's fixed 14000, so 0xFE is right
  //              at 100 % in OEM and standalone alike [REA audit_gen4_0br §8, #43]
  // The unit still caps this: final = min(request, F1AFE limit), and F1AFE only
  // ramps up while Motor_1 rpm > ~401 rpm (off < ~200) and no over-temperature
  // [REA audit_gen4_0br #28]; states 5 / 6 (own fault reaction) outrank it (#26).
  // V11: was 0x7F x CF/100 (below 0x7F = ignored) and 0x7F at 100 % outside
  // 50:50 = clutch open (§7 #1 / #2). Learn sweeps this byte too (§7 #3).
  appliedTorque = gen4LockRequestByte(); // Gen4: % of the present capacity, 0xFE = full lock

  // PQ Bremse_4 (0x2A0, DLC 8) - only byte 0 is read; byte 6 counter and byte
  // 7 checksum are ignored by the 0BR (§7 #20), kept as before.
  frame.identifier = BRAKES4_ID;
  frame.data_length_code = 8;
  frame.data[0] = appliedTorque;   // [KM Bremse_4.ABS_Vorgabewert_mitte_Kupplungs (3,-381) Nm/min] [REA audit_gen4_0br #14: 0x7F open, 0x80-0xFD (b-0x80)x112, 0xFE mode 4, else invalid]
  frame.data[1] = 0x00;            // [KM ABS_Vorgabewert_hinten_Kupplung 0.7874 %] [REA 0BR: not read]
  frame.data[2] = 0x00;            // [KM b2.0 Einheit_Kupplungssteifigkeit, b2.1-7 Frei_Bremse_4_1] [REA 0BR: not read]
  frame.data[3] = 0x64;            // [KM -] [REA 0BR: not read]
  frame.data[4] = 0x00;            // [KM -] [REA 0BR: not read]
  frame.data[5] = 0x00;            // [KM -] [REA 0BR: not read]
  frame.data[6] = BRAKES4_counter; // [KM -] rolling counter, high nibble [REA audit_gen4_0br #16: sig 0x6D defined, never loaded]
  BRAKES4_crc = pqXorChecksum(frame.data, 0, 6);
  frame.data[7] = BRAKES4_crc; // [KM -] XOR over data[0..6] [REA 0BR: not copied (RX len 7)]
  BRAKES4_counter = BRAKES4_counter + 16;
  if (BRAKES4_counter > 0xF0)
    BRAKES4_counter = 0x00;
  standaloneTx(frame);

  // PQ Motor_1 (0x280, DLC 8) - engine ECU broadcast (vw_pq.dbc: Motor_1).
  // V11: steady values, no longer lock-scaled (§5). Not only the own strategy:
  // Motor_1 rpm (b2-3) is the 0BR's engine-running switch for ALL lock - its
  // torque limit F1AFE ramps up only while rpm > ~401 rpm and ramps out below
  // ~200 rpm, final = min(Bremse_4 request, F1AFE) [REA audit_gen4_0br #28 /
  // FI-1]. So keep the steady 2000 rpm here (> 401). Other bytes: own strategy.
  // Light-cruise figures chosen as plausible - not from a log.
  frame.identifier = MOTOR1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Motor_1 b0.0 Leergasinformation .. b0.3 Kupplungsschalter .. b0.7 Momentenangaben_ungenau] [REA 0BR audit #19: b0.3 read (F13D3 = !bit, clutch pedal); other bits not read] (V11: was left over from Bremse_4 = "pressed", §7 #4)
  frame.data[1] = 0x20; // [KM inneres_Motor_Moment 0.39 % MDI] [REA 0BR: inner torque x F13C0/256, own strategy]
  frame.data[2] = 0x40; // [KM Motordrehzahl low, 16 bit 0.25 rpm] 0x1F40 = 2000 rpm [REA audit_gen4_0br #17/#28: rpm -> F13BE; > 2688 (~401 rpm) enables lock, < 1344 (~200) ramps it out]
  frame.data[3] = 0x1F; // [KM Motordrehzahl high] [REA 0BR: rpm, as b2]
  frame.data[4] = 0x20; // [KM inneres_Motor_Moment_ohne_exter 0.39 % MDI] [REA 0BR: not read]
  frame.data[5] = 0x20; // [KM Fahrpedalwert_oder_Drosselklapp 0.4 %] 12.8 % [REA 0BR: pedal F13D4, own strategy]
  frame.data[6] = 0x08; // [KM mechanisches_Motor_Verlustmomen 0.39 % MDI] [REA 0BR: loss torque, own strategy]
  frame.data[7] = 0x20; // [KM Fahrerwunschmoment 0.39 % MDI] [REA 0BR: driver demand F13C8, own strategy]
  standaloneTx(frame);
}

void Gen4_frames20()
{
  twai_message_t frame = {};
  // PQ Bremse_2 (0x5A0, DLC 8) - ESP/ABS sensor broadcast (vw_pq.dbc: Bremse_2).
  // Gen4 reads b0, b1.0, b3 bits 4-7, b6.6, b7.7 - not b4 (spec_gen4_0br §3).
  frame.identifier = BRAKES2_ID;
  frame.data_length_code = 8;
  // V11.00.13: byte names below corrected from vw_pq.dbc (the old ones were shifted).
  frame.data[0] = 0x80;                                        // [KM Bremse_2.Querbeschleunigung (mux 0) 0.01 g -1.27 / Timer (mux 1)] 0x80 = +0.01 g [REA 0BR: read (lat accel / timer per mux)]
  frame.data[1] = 0x7A;                                        // [KM b1.0 Querbeschl__TimerTic (mux), b1.1-7 mittlere_Raddrehzahl__Bremse_2 low 0.002 U/s] [REA 0BR: b1.0 read, rest not read]
  frame.data[2] = 0x05;                                        // [KM mittlere_Raddrehzahl__Bremse_2 high] [REA 0BR: not read]
  frame.data[3] = BRAKES2_counter;                             // [KM Zeitstempel low, 16 bit tics] counter in bits 4-7 [REA 0BR: b3 bits 4-7 read]
  frame.data[4] = getLockTargetAdjustedValue(0x7F, false); // [KM Zeitstempel high] (lock-scaled leftover, no effect) [REA 0BR: not read]
  frame.data[5] = 0xCA;                                        // [KM Wegimpulse_Vorderachse low, 11 bit] [REA 0BR: not read]
  frame.data[6] = 0x1B;                                        // [KM b6.0-2 Wegimpulse high, b6.3 Wegimpulszaehlerstatus, b6.4 Fehlerspeichereintrag_Bremse, b6.5 Warnlampe_DDS, b6.6 Frei_Bremse_2_5, b6.7 Fehlerstatus_Wegimpulse] [REA 0BR: b6.6 read (= 0 here)]
  frame.data[7] = 0xAB;                                        // [KM b7.0-5 Impulszahl, b7.6 Frei, b7.7 gemessene_Querbeschleunigung] b7.7 = 1 here [REA 0BR: b7.7 read, use not traced]
  standaloneTx(frame);
  BRAKES2_counter = BRAKES2_counter + 16;
  if (BRAKES2_counter > 0xF0)
    BRAKES2_counter = 0;

  // ---- V11.00.0: frames the 0BR monitors that we never sent (spec_gen4_0br §3 / §7 #5).
  // Each has a 50-tick alive window in the unit; 20 ms is well inside it.
  // Content: K-matrix value tables (vw_pq.dbc) with steady, plausible values -
  // no PQ log of these frames was available.

  // PQ Motor_2 (0x288, DLC 8). Gen4 reads b0 (mux), b2.0 brake light, b2.1, b2.4.
  uint8_t motor2Byte2 = 0x10; // b2.4 MO2_Sta_No_Bet = 1: engine in normal operation
  if (brakeForHaldex())
  {
    motor2Byte2 = motor2Byte2 | (1 << 0); // b2.0 MO2_BLS: brake light on (Follow Brake)
  }
  frame.identifier = MOTOR2_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0xDE;        // [KM Motor_2 b0.6-7 mux, b0.0-5 MO2_max_Mo (mux 3) 10 Nm] 0x1E = 300 Nm [REA 0BR: mux 3 -> max torque = b0[5:0] x 40 (F13C0, own-strategy torque scale)]
  frame.data[1] = 0xB8;        // [KM MO2_Kuehlm_T 0.75 -48 degC] 90 degC [REA 0BR: not read]
  frame.data[2] = motor2Byte2; // [KM b2.0 MO2_BLS, b2.1 MO2_BTS, b2.2-3 Sta_Kuehlm/Klima, b2.4 MO2_Sta_No_Bet, b2.5 TSK, b2.6-7 Sta_GRA] [REA 0BR: b2.0 brake light F13B0 -> states 1 and 2 (lockpath_gen4_0br #7), b2.1, b2.4 read]
  frame.data[3] = 0x00;        // [KM b3.1 TSK_Limiter, b3.2 GRAregelt, b3.3 Sport_Error, b3.4 OffRoad, b3.5-7 RME_Gehalt] [REA 0BR: not copied (RX len 3)]
  frame.data[4] = 0x00;        // [KM MO2_GRA_Soll 1.28 km/h] [REA 0BR: not copied]
  frame.data[5] = 0x50;        // [KM MO2_LL_Solldz 10 rpm] 800 rpm [REA 0BR: not copied]
  frame.data[6] = 0xFE;        // [KM MO2_Begr_Mo 0.39 %] [REA 0BR: not copied]
  frame.data[7] = 0x00;        // [KM MO2_Mo_ZWR 0.39 %] [REA 0BR: not copied]
  standaloneTx(frame);

  // PQ Motor_5 (0x480, DLC 8). Must be present: without it the 0BR sets its own
  // limp bit (0x2C0 b0.4) - OEM code FUN_032880. Gen4 reads b0 (mux) and b6.3.
  frame.identifier = MOTOR5_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x1E; // [KM Motor_5 b0.6-7 MO5_Mp_Code, b0.0-5 MO5_max_Moment (mux 0) 10 Nm] 300 Nm [REA 0BR: mux data + code read]
  frame.data[1] = 0x00; // [KM b1.1 Vorgluehen, b1.2 E_Gas, b1.3 OBD_2, b1.4 Heissl, b1.5-7 Klima] [REA 0BR: not read]
  frame.data[2] = 0x00; // [KM MO5_Verbrauch low, 15 bit ul] [REA 0BR: not read]
  frame.data[3] = 0x00; // [KM MO5_Verbrauch high + b3.7 UeberlVerb] [REA 0BR: not read]
  frame.data[4] = 0x00; // [KM MO5_Luefter 0.4 %] [REA 0BR: not read]
  frame.data[5] = 0x00; // [KM b5.0 HLeuchte .. b5.7 Interlock] [REA 0BR: not read]
  frame.data[6] = 0x00; // [KM b6.0 Start, b6.1 Anlasser, b6.2 GRA_Hauptsch, b6.3 MO5_Momente, b6.4-7 Motortext] [REA 0BR: b6.3 read (torque reference x2)]
  frame.data[7] = 0x00; // [KM Motor_5.CHECKSUM] worked out below [REA 0BR: not copied (RX len 7)]
  frame.data[7] = pqXorChecksum(frame.data, 0, 6); // XOR of bytes 0-6 (the 0BR copies only 7 bytes, so it never checks it)
  standaloneTx(frame);

  // PQ Bremse_5 (0x4A8, DLC 8). Gen4 reads the yaw rate b0 + b1 bits 0-5
  // (0.01 deg/s), b1.6 status, b1.7 sign and the b6 counter (not checked).
  frame.identifier = BRAKES5_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;                            // [KM Bremse_5.BR5_Giergeschw low, 14 bit 0.01 deg/s] yaw 0 [REA 0BR: yaw rate]
  frame.data[1] = 0x00;                            // [KM b1.0-5 BR5_Giergeschw high, b1.6 BR5_Sta_Gierrate, b1.7 BR5_Vorzeichen] [REA 0BR: yaw + status + sign read]
  frame.data[2] = 0x00;                            // [KM BR5_Bremsdruck low, 12 bit 0.1 bar] [REA 0BR: not read]
  frame.data[3] = 0x00;                            // [KM b3.0-3 Bremsdruck high, b3.4 Stillstand, b3.5 Druckvalid, b3.6 Sta_Druck, b3.7 Sign_Druck] [REA 0BR: not read]
  frame.data[4] = 0x00;                            // [KM b4.2-7 ESP_Rollenmodus / FallBack_eBKV / Anforderung_EPB / Autohold] [REA 0BR: not read]
  frame.data[5] = 0x00;                            // [KM b5.0 Anhi_Sta .. b5.3 BR5_Bremslicht, b5.4 Notbremsung ..] [REA 0BR: not read]
  frame.data[6] = (uint8_t)(gen4Bremse5Counter << 4); // [KM b6.0-3 flags (ZT/ANB/HDC/ECD), b6.4-7 Bremse_5.COUNTER] [REA 0BR: counter read, not checked]
  frame.data[7] = 0x00;                            // [KM Bremse_5.CHECKSUM] worked out below [REA 0BR: not copied (RX len 7)]
  frame.data[7] = pqXorChecksum(frame.data, 0, 6); // XOR of bytes 0-6 (not copied by the 0BR, DLC 7)
  standaloneTx(frame);
  gen4Bremse5Counter++;
  if (gen4Bremse5Counter > 0x0F)
    gen4Bremse5Counter = 0;

  // PQ Bremse_8 (0x1AC, DLC 8). Gen4 reads b1 bits 0-3 counter (not checked),
  // b1.4, b1.7 and b4.4; b0 checksum is not checked (spec_gen4_0br §3).
  frame.identifier = BRAKES8_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;                       // [KM Bremse_8.BR8_Checksumme] worked out below [REA 0BR: not checked]
  frame.data[1] = gen4Bremse8Counter & 0x0F;  // [KM b1.0-3 BR8_Zaehler, b1.4 BR8_Sta_ACC_Anf, b1.5 Verz_EPB_akt, b1.6 Sta_Br_temp, b1.7 BR8_Sta_Br_Druck] [REA 0BR: counter (not checked), b1.4, b1.7 read]
  frame.data[2] = 0x7F;                       // [KM BR8_TolAbgl_HL 0.0488 % -6.2] 0x7F = 0 % [REA 0BR: not read]
  frame.data[3] = 0x7F;                       // [KM BR8_TolAbgl_HR 0.0488 % -6.2] 0 % [REA 0BR: not read]
  frame.data[4] = 0x69;                       // [KM BR8_Istbeschl low, 9 bit 0.02 m/s2 -7.22] 0x169 = 0 m/s2 [REA 0BR: b4.4 read (= 0)]
  frame.data[5] = 0x01;                       // [KM b5.0 Istbeschl bit 8, b5.1 Sta_HW_BLS, b5.2 QB_LBeschl, b5.3-4 ESC_Mode, b5.5-7] [REA 0BR: not copied (RX len 5)]
  frame.data[6] = 0x00;                       // [KM BR8_Laengsbeschl low, 10 bit 0.03125 m/s2 -16] 0x200 = 0 [REA 0BR: not copied]
  frame.data[7] = 0x02;                       // [KM b7.0-1 Laengsbeschl high, b7.2 Sta_ADR_BR, b7.3 BR8_Quattro, b7.4-7 VerzReg/BLS/EPB] [REA 0BR: not copied]
  frame.data[0] = pqXorChecksum(frame.data, 1, 7); // XOR of bytes 1-7 (not checked by the 0BR)
  standaloneTx(frame);
  gen4Bremse8Counter++;
  if (gen4Bremse8Counter > 0x0F)
    gen4Bremse8Counter = 0;

  // PQ Getriebe_1 (0x440, DLC 8). Gen4 reads b1 bits 0-3 target gear, b2 wheel /
  // crank torque ratio (0.1 per bit) and b6 bits 4-7 (spec_gen4_0br §3).
  frame.identifier = mGetriebe_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Getriebe_1 b0.0 GE1_Schaltung, b0.1 Sta_Schutz, b0.2 Klimakompr, b0.3-4 GE1_WK, b0.5-6 StSt_Info, b0.7 EGS_Anf] [REA 0BR: not read]
  frame.data[1] = 0x55; // [KM b1.0-3 GE1_Zielgang, b1.4-7 GE1_Wahl_Pos] 5th gear, D [REA 0BR: Zielgang read (gear)]
  frame.data[2] = 0x0A; // [KM GE1_Mrad_Mkurb 0.1] ratio 1.0 [REA 0BR: read (wheel / crank torque ratio)]
  frame.data[3] = 0x00; // [KM GE1_Soll_Mo 0.39 %] [REA 0BR: not read]
  frame.data[4] = 0x7F; // [KM GE1_Fahrwistd 0.249 -31.6] 0x7F = 0 [REA 0BR: not read]
  frame.data[5] = 0x00; // [KM b5.0-3 GE1_Notlauf, b5.4-5 GE1_Kuehlung, b5.7 Sta_OBD] [REA 0BR: not read]
  frame.data[6] = 0x00; // [KM b6.0 LaunchControl, b6.1 Infobit, b6.2 SleepInd, b6.3-6 Getriebe_1.COUNTER, b6.7 GE1_Fehlereintr] [REA 0BR: b6 bits 4-7 read] V11 TODO (bench): sent as 0 = no gearbox fault; try a counter here if the unit logs a Getriebe_1 fault
  frame.data[7] = 0x00; // [KM GE1_WaVerl_Mo 0.39 %] [REA 0BR: not copied (RX len 7)]
  standaloneTx(frame);
}

void Gen4_frames25()
{
  twai_message_t frame = {};
  // PQ Kombi_1 (0x320, DLC 8) - instrument-cluster broadcast (vw_pq.dbc: Kombi_1).
  // Gen4 reads b1.1 handbrake and b5 bits 0-3 (spec_gen4_0br §3).
  uint8_t kombi1Byte1 = 0x00; // b1.0 brake-fluid warning off, b1.1 handbrake released
  if (handbrakeForHaldex())
  {
    kombi1Byte1 = kombi1Byte1 | (1 << 1); // b1.1 KO1_Handbremse: handbrake pulled (Follow Handbrake)
  }
  frame.identifier = mKombi_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x24;        // [KM Kombi_1 b0.0 Fahrertuer, b0.1 Fehlerstatus_Tank, b0.2 Oeldruck, b0.3 Dyn_Oeldruckwarnung, b0.4 Kuehlmittelmangel, b0.5 Heissleuchten_Vorwarnung, b0.6-7] [REA 0BR: not read]
  frame.data[1] = kombi1Byte1; // [KM b1.0-1 Bremsinfo (KMatrix: b1.1 KO1_Handbremse), b1.2 Ladekontroll, b1.3 Stellgliedtest, b1.7 Tankstop] [REA 0BR: b1.1 handbrake F13F2 -> handbrake latch F1BE2 -> state 4 (lockpath_gen4_0br #8)] (V11: was always 0)
  frame.data[2] = 0x1D;        // [KM b2.0-6 Tankinhalt 1 l, b2.7 Tankwarnung] 29 l [REA 0BR: not read]
  frame.data[3] = 0xB9;        // [KM b3.0 Signalquelle_Geschwindigkeit, b3.1-7 Geschwindigkeit__Kombi_1_ low 0.01 km/h] [REA 0BR: not read]
  frame.data[4] = 0x07;        // [KM Geschwindigkeit__Kombi_1_ high] ~9.9 km/h [REA 0BR: not read]
  frame.data[5] = 0x42;        // [KM b5.0-1 Frei_Kombi_1_2, b5.2 ADR_Summer, b5.3 Zeitluecke, b5.4-5 Blinker, b5.6-7 Angezeigte_Geschwindigkeit low 0.32 km/h] [REA 0BR: b5 bits 0-3 read]
  frame.data[6] = 0x09;        // [KM Angezeigte_Geschwindigkeit high] [REA 0BR: not copied (RX len 6)]
  frame.data[7] = 0x81;        // [KM Frei_Kombi_1_3] [REA 0BR: not copied]
  standaloneTx(frame);

  // PQ Kombi_3 (0x520, DLC 8) - cluster mux data / stand time / odometer (vw_pq.dbc: Kombi_3).
  // V11.00.13: byte names corrected from vw_pq.dbc (the old ones were shifted).
  frame.identifier = mKombi_3;
  frame.data_length_code = 8;
  frame.data[0] = 0x60; // [KM Kombi_3 b0 mux data (mux 1: b0.0-3 Derivat, b0.4-7 Generation)] [REA 0BR: mux data read]
  frame.data[1] = 0x43; // [KM b1.0-5 mux data (mux 1: Baureihe / Marke), b1.6-7 Kombi_Multiplex_Code] code 1 [REA 0BR: mux data bits 0-5 + code read]
  frame.data[2] = 0x01; // [KM b2.0-3 Schluesselinfo, b2.4-7 Frei_Kombi_3_1] [REA 0BR: not read]
  frame.data[3] = 0x10; // [KM Standzeit low, 15 bit x 4 s] [REA 0BR: stand time]
  frame.data[4] = 0x66; // [KM b4.0-6 Standzeit high, b4.7 Fehlerstatus_Standzeit] [REA 0BR: bits 0-6 stand time]
  frame.data[5] = 0xF1; // [KM Kilometerstand low, 20 bit km] [REA 0BR: not copied (RX len 5)]
  frame.data[6] = 0x03; // [KM Kilometerstand mid] [REA 0BR: not copied]
  frame.data[7] = 0x02; // [KM b7.0-3 Kilometerstand high, b7.4-7 Frei_Kombi_3_2] [REA 0BR: not copied]
  standaloneTx(frame);
}

void Gen4_frames100()
{
  twai_message_t frame = {};
  // PQ Gate_Komf_1 (0x390, DLC 8) - gateway-comfort broadcast (vw_pq.dbc: Gate_Komf_1).
  // Gen4 reads only b3.4 GK1_Rueckfahr (reverse) - spec_gen4_0br §3.
  frame.identifier = mGate_Komf_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x03; // [KM Gate_Komf_1 b0.0 GK1_Sta_RDK_Warn, b0.1 GK1_Sta_Anhaen, b0.2-5 light / door status, b0.7 SleepAckn] [REA 0BR: not read]
  frame.data[1] = 0x11; // [KM b1.0-3 GK1_CharismaModus (mux 1), b1.4-7 GK1_SamFktNr (mux)] [REA 0BR: not read]
  frame.data[2] = 0x58; // [KM b2.0 Fa_Tuerkont, b2.1 GK1_RueckfahrSch, b2.2 ELV, b2.3 Kessy_2, b2.4 Stdhzg, b2.5 SH_Verbau, b2.6 ParkFrontWi, b2.7 KW_Warm] [REA 0BR: not read]
  frame.data[3] = 0x00; // [KM b3.4 GK1_Rueckfahr; b3.0/3.2-3 remote start / boot, b3.5-7 GK1_BrLi] not reversing [REA 0BR: b3.4 read (reverse)]
  frame.data[4] = 0x40; // [KM b4.0-7 BLS_ILM / EDC / Blinker_li/re / def_P_verr / Fernlicht / b4.6 GK1_Sta_Licht2 / Sta_LSM] [REA 0BR: not copied (RX len 4)]
  frame.data[5] = 0x00; // [KM b5 GK1_Count_Anhaen / BSK / BLS_AAG / Anhaenger bits] [REA 0BR: not copied]
  frame.data[6] = 0x01; // [KM b6.0 GK1_Abblendlicht .. b6.7 Warnblk_Status] [REA 0BR: not copied]
  frame.data[7] = 0x08; // [KM b7.0 SH_laeuft .. b7.3 GK1_Bremslicht (= 1 here) .. b7.7] [REA 0BR: not copied]
  standaloneTx(frame);

  // PQ Bremse_11 (0x5B7, DLC 8) - extended brake frame (vw_pq.dbc: Bremse_11).
  // Not in the Gen4 0BR receive table at all - the unit ignores it (spec_gen4_0br
  // §3), so its block is OFF in the V11 standalone default (same for Kombi_2).
  frame.identifier = BRAKES11_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // [KM Bremse_11.CHECKSUM] [REA 0BR: not received]
  frame.data[1] = 0XC0; // [KM b1.0-3 COUNTER, b1.5 B11_HydHalten, b1.6-7 B11_Br_StSt_Info] StSt_Info 3 [REA 0BR: not received]
  frame.data[2] = 0x00; // [KM B11_OBD_Nib_VL / _VR] [REA 0BR: not received]
  frame.data[3] = 0x00; // [KM B11_OBD_Nib_HL / _HR] [REA 0BR: not received]
  frame.data[4] = 0x00; // [KM b4.0 B11_EPB_Steller_akt, b4.1 _gue] [REA 0BR: not received]
  frame.data[5] = 0x00; // [KM -] [REA 0BR: not received]
  frame.data[6] = 0x00; // [KM -] [REA 0BR: not received]
  frame.data[7] = 0x00; // [KM -] [REA 0BR: not received]
  standaloneTx(frame);
}

void Gen4_frames200()
{
  twai_message_t frame = {};
  // PQ Kombi_2 (0x420, DLC 8) - cluster temps (vw_pq.dbc: Kombi_2). Not in the
  // 0BR receive table (spec_gen4_0br §3) - block OFF in the standalone default.
  // V11.00.13: byte names corrected from vw_pq.dbc (the old ones were shifted).
  frame.identifier = mKombi_2;
  frame.data_length_code = 8;
  frame.data[0] = 0x4C; // [KM Kombi_2 b0.0-2 Fehlerstatus Aussen/Oel/Kuehlm, b0.3 Anhaenger_erkannt, b0.7 Fehlerspeichereintrag] [REA 0BR: not received]
  frame.data[1] = 0x86; // [KM Aussentemperatur_gefiltert 0.5 -50 degC] [REA 0BR: not received]
  frame.data[2] = 0x85; // [KM Aussentemp__ungefiltert 0.5 -50 degC] [REA 0BR: not received]
  frame.data[3] = 0x00; // [KM Oeltemperatur_4_1 1 -60 degC] [REA 0BR: not received]
  frame.data[4] = 0x00; // [KM Kuehlmitteltemp__4_1 0.75 -48 degC] [REA 0BR: not received]
  frame.data[5] = 0x30; // [KM b5.0-6 Klemme_58d %, b5.7 Fehlerstatus] [REA 0BR: not received]
  frame.data[6] = 0xFF; // [KM b6.0-6 Klemme_58s %, b6.7 Fehlerstatus] [REA 0BR: not received]
  frame.data[7] = 0x04; // [KM Frei_Kombi_2_2] [REA 0BR: not received]
  standaloneTx(frame);
}

void Gen4_frames1000()
{
  twai_message_t frame = {};
  // PQ Diagnose_1 (0x7D0, DLC 8) - diagnostic timestamp broadcast (vw_pq.dbc: Diagnose_1).
  // REA 0BR: relearn count / km / date fields read (spec_gen4_0br §3), 500-tick window.
  frame.identifier = mDiagnose_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x26;                // [KM Diagnose_1.DI1_VerlernZaehl] [REA 0BR: relearn count]
  frame.data[1] = 0xF2;                // [KM DI1_km_Stand low, 20 bit km] [REA 0BR: km]
  frame.data[2] = 0x03;                // [KM DI1_km_Stand mid] [REA 0BR: km]
  frame.data[3] = 0x12;                // [KM b3.0-3 DI1_km_Stand high, b3.4-7 DI1_Jahr low (+2000)] [REA 0BR: km / date]
  frame.data[4] = 0x70;                // [KM b4.0-2 DI1_Jahr high, b4.3-6 DI1_Monat, b4.7 DI1_Tag low] [REA 0BR: date]
  frame.data[5] = 0x19;                // [KM b5.0-3 DI1_Tag high, b5.4-7 DI1_Stunde low] [REA 0BR: date / time]
  frame.data[6] = 0x25;                // [KM b6.0 DI1_Stunde high, b6.1-6 DI1_Minute, b6.7 DI1_Sekunde low] [REA 0BR: time]
  frame.data[7] = mDiagnose_1_counter; // [KM b7.0-4 DI1_Sekunde high, b7.6 KM_Stand_alt, b7.7 Zeit_alt] rolling 0..31 [REA 0BR: time]
  standaloneTx(frame);
  mDiagnose_1_counter++;
  if (mDiagnose_1_counter > 0x1F)
    mDiagnose_1_counter = 0;
}
