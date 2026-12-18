// VAG Gen2 (7H0 / 1K0, generation 2) standalone frames - PQ frame set
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// Gen2 Standalone Frames (PQ - VW Touran/early Audi etc.)
// Richer than Gen1: needs steering-angle (LW_1), Kombi_1, and several brake-side frames.
// All transmitted on the haldex bus (CAN_BUS_1).
// V11.00.0 (OEM code: documents/haldex-binaries/leaf_trace/spec_gen2_7h0.md §5):
//   - lock request = Bremse_4 (0x2A0) byte 0 (0x7F open .. 0xFD full), with Motor_1 held
//     at full demand and a little front-wheel slip while lock is wanted (gen2DemandValue).
//   - the unit checks NO checksums; alive counters only on Bremse_1 b7 bits 0-3,
//     LW_1 b5 bits 4-7 and 0x4A8 b6 bits 4-7 - those must change every frame.
//   - Motor_3 (0x380), Bremse_9 (0x0AE), Bremse_10 (0x3A0) are not received by the
//     7H0 / 1K0 - their blocks are off by default (frameEditMaskDefaultsSA).
//   - 1K0907554B: same frames we send; but its final-request scale is 0x540 (7H0 0x440), so full valve
//     comes at Bremse_4 b0 0xEA (7H0 0xD6), its 0x2C0 read-back tops at ~0xEC (7H0 ~0xD7) and its
//     0x2C0 is DLC 4 (no byte 5/7, no counter) [REA audit_gen2_7h0 #55/#57/#61/#4].
//   - both CAN controllers of the OEM code sit on the same pins = one bus [REA audit_gen2_7h0 #9/F9],
//     so every frame here reaches the unit on that bus.
void Gen2_frames10()
{
  twai_message_t frame = {};
  // PQ Bremse_1 (0x1A0, DLC 8) - ABS/ESP main broadcast (vw_pq.dbc: Bremse_1).
  // The unit reads (audit_gen2_7h0 #24, corrects spec §3): b0 bit2/bit4, b1 bits 0/3/4/7, b2 bit0,
  // b7 bit5, and b7 bits 0-3 as an alive counter - NOT b6. "ABS/ESP bits clear" = normal car.
  // No Bremse_1 also sets 0x2C0 b0 bit2 (fault/lamp) [REA audit_gen2_7h0 #63].
  frame.identifier = BRAKES1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // all off [KM Bremse_1.BR1_ASR_Anf b0.0 .. BR1_ABS_Brems b0.2 .. BR1_ESP_Ongr b0.4 .. BR1_EBV_Ongr b0.7] [REA audit_gen2_7h0 #24: b0.2 + b0.4 read (ABS/ESP votes)]
  if (absBrakingForHaldex())
  {
    frame.data[0] = frame.data[0] | (1 << 2); // bit2 BR1_ABS_Brems: car's ABS is braking. The 7H0 only acts on it inside its brake path (E388 in E296, lockpath_gen2_7h0 L6) - the release itself is our lock gate sending 0x7F
  }
  frame.data[1] = 0x40;                   // bit0 ABS lamp now OFF (was 0x41) - V11 TODO (bench): confirm [KM Bremse_1.BR1_Lampe_ABS b1.0, BR1_Lichtschalt b1.3, BR1_StaDruckschw b1.4, BR1_Sta_MAD b1.6, BR1_Diagnose b1.7] [REA audit_gen2_7h0 #24: b1.0/.3/.4/.7 read, b1.6 not]
  frame.data[2] = 0x00;                   // [KM Bremse_1.BR1_BKV_active b2.0 + BR1_Rad_kmh low bits1-7, 0.01 km/h] [REA audit_gen2_7h0 #24: b2.0 read, speed not]
  frame.data[3] = 0xFE;                   // [KM Bremse_1.BR1_Rad_kmh high] [REA audit_gen2_7h0 #24: not read]
  frame.data[4] = 0xFE;                   // [KM Bremse_1.BR1_ASRMo_sl 0.39 %] [REA audit_gen2_7h0 #24: not read]
  frame.data[5] = 0xFE;                   // [KM Bremse_1.BR1_ASRMo_fa 0.39 % (m0) / BR1_MSR_Mo_inv (m1)] [REA audit_gen2_7h0 #24: not read]
  frame.data[6] = 0x00;                   // [KM Bremse_1.BR1_MSR_Mo 0.39 %] [REA audit_gen2_7h0 #24/F7: NOT read (old "low nibble read" was wrong)]
  frame.data[7] = BRAKES1_counter & 0x0F; // [KM Bremse_1.BR1_Zaehler b7.0-3, BR1_ESPASR_passive b7.5 = 0] [REA audit_gen2_7h0 #17/#18/#24: b7.0-3 alive counter (repeat = frame absent), b7.5 read]
  if (++BRAKES1_counter > 0xF)
    BRAKES1_counter = 0;
  standaloneTx(frame);

  // PQ Bremse_2 (0x5A0, DLC 8) - ESP/ABS sensor broadcast (vw_pq.dbc: Bremse_2).
  // Gen2 (OEM code, spec_gen2_7h0 §3) only reads b0, b1 bit0 and b7 bit7 - the
  // lock-adjusted b4/b5 below are ignored by the unit (harmless, left as they were).
  frame.identifier = BRAKES2_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x7F;                                        // 0x7F = 0 g [KM Bremse_2.Querbeschleunigung (m0) 0.01 g -1.27 / Timer (m1) 0.04 us] [REA audit_gen2_7h0 #32: (b0-0x7F) -> E3D0 only if b1.0 set]
  frame.data[1] = 0xAE;                                        // b1.0 = 0 [KM Bremse_2.Querbeschl__TimerTic b1.0 (mux) + mittlere_Raddrehzahl__Bremse_2 low bits9-15 0.002 U/s] [REA audit_gen2_7h0 #32: b1.0 read (gates b0)]
  frame.data[2] = 0x3D;                                        // [KM Bremse_2.mittlere_Raddrehzahl__Bremse_2 high] [REA spec_gen2_7h0 §3: not read]
  frame.data[3] = BRAKES2_counter;                             // rolling counter [KM Bremse_2.Zeitstempel low, 1 tic] [REA spec_gen2_7h0 §3: not read]
  frame.data[4] = getLockTargetAdjustedValue(0x7F, false); // [KM Bremse_2.Zeitstempel high] [REA spec_gen2_7h0 §3: not read - the lock scaling here does nothing]
  frame.data[5] = getLockTargetAdjustedValue(0xFE, false); // [KM Bremse_2.Wegimpulse_Vorderachse low 8 of 11 bits] [REA spec_gen2_7h0 §3: not read - the lock scaling here does nothing]
  frame.data[6] = 0x5E;                                        // [KM Bremse_2.Wegimpulse_Vorderachse high b6.0-2, Wegimpulszaehlerstatus b6.3, Fehlerspeichereintrag b6.4, Warnlampe_DDS b6.5, Fehlerstatus_Wegimpulse b6.7] [REA spec_gen2_7h0 §3: not read]
  frame.data[7] = 0x2B;                                        // b7.7 = 0 [KM Bremse_2.Impulszahl b7.0-5, gemessene_Querbeschleunigung b7.7] [REA audit_gen2_7h0 #32: b7.7 read (role not decoded)]
  BRAKES2_counter = BRAKES2_counter + 10;
  if (BRAKES2_counter > 0xF7)
    BRAKES2_counter = 7;
  standaloneTx(frame);

  // PQ Bremse_3 (0x4A0, DLC 8) - per-wheel speeds (see Gen1 for signal layout).
  // The unit works out slip from these (front average - rear average). Front wheels a
  // little faster than the rear = fake slip, so the unit's own request is above the
  // Bremse_4 ceiling and the lock request decides. Full whenever lock is wanted (gen2DemandValue).
  // Safety: synthetic speeds - the unit's slip protection never sees real slip in standalone.
  frame.identifier = BRAKES3_ID;
  frame.data_length_code = 8;
  frame.data[0] = gen2DemandValue(0xFE); // front left low [KM Bremse_3.Radgeschw__VL bits1-15 0.01 km/h, b0.0 Frei] [REA audit_gen2_7h0 #25/#45: (hi<<7)|(lo>>1); front avg - rear avg = slip E420]
  frame.data[1] = 0x0A;                  // [KM Bremse_3.Radgeschw__VL high] [REA audit_gen2_7h0 #25: valid < 0x7F80]
  frame.data[2] = gen2DemandValue(0xFE); // front right low [KM Bremse_3.Radgeschw__VR bits17-31 0.01 km/h] [REA audit_gen2_7h0 #45: front avg]
  frame.data[3] = 0x0A;                  // [KM Bremse_3.Radgeschw__VR high] [REA audit_gen2_7h0 #25: valid < 0x7F80]
  frame.data[4] = 0x00;                  // rear left low [KM Bremse_3.Radgeschw__HL bits33-47 0.01 km/h] [REA audit_gen2_7h0 #45: rear avg]
  frame.data[5] = 0x0A;                  // [KM Bremse_3.Radgeschw__HL high] [REA audit_gen2_7h0 #25: valid < 0x7F80]
  frame.data[6] = 0x00;                  // rear right low [KM Bremse_3.Radgeschw__HR bits49-63 0.01 km/h] [REA audit_gen2_7h0 #45: rear avg]
  frame.data[7] = 0x0A;                  // [KM Bremse_3.Radgeschw__HR high] [REA audit_gen2_7h0 #25/#46: valid < 0x7F80; no Bremse_3 = request forced to 0 only when the brake sources disagree or a brake fault is stored, else the valve runs open-loop at 100/250 (tiny) - lockpath_gen2_7h0 L7]
  standaloneTx(frame);

  // PQ Bremse_4 (0x2A0) - THE LOCK LOCK REQUEST (OEM code: spec_gen2_7h0 §2.3, audit_gen2_7h0).
  // The unit copies 3 bytes and uses only b0: a ceiling (b0 - 0x80) x 28 on its clutch
  // request, in the same 0x80-offset units as the engagement it sends back (0x2C0 byte 1).
  //   0x7F = 0 % (clutch open), 0x80 = ramp down to open (-40/cycle, never sent),
  //   0x81..0xE9 = 1..99 % (gen2LockRequestByte), 0xFD = 100 %; full valve from 0xD6 (7H0) / 0xEA (1K0).
  //   0xFE / 0xFF / below 0x7F = "no limit" (pre-V11 sent 0x00 here = no limit).
  frame.identifier = BRAKES4_ID;
  frame.data_length_code = 8;                    // unit needs at least 3
  frame.data[0] = gen2LockRequestByte();             // lock ceiling 0x7F / 0x81..0xE9 / 0xFD [KM Bremse_4.ABS_Vorgabewert_mitte_Kupplungs 3 Nm/min -381] [REA audit_gen2_7h0 #48/#49/#55: E34A = (b0-0x80) x 28; full valve from 0xD6 7H0 / 0xEA 1K0]
  frame.data[1] = 0x00;                          // 0 as before [KM Bremse_4.ABS_Vorgabewert_hinten_Kupplung 0.7874 %] [REA audit_gen2_7h0 #30: copied, getter has no caller]
  frame.data[2] = 0x00;                          // 0 as before [KM Bremse_4.Einheit_Kupplungssteifigkeit b2.0, rest Frei] [REA audit_gen2_7h0 #30: copied, never used]
  frame.data[3] = 0x00;                          // [KM - (Bremse_4 is DLC 3)] [REA spec_gen2_7h0 §1: not copied (RX DLC 3)]
  frame.data[4] = 0x00;                          // [KM -] [REA spec_gen2_7h0 §1: not copied]
  frame.data[5] = 0x00;                          // [KM -] [REA spec_gen2_7h0 §1: not copied]
  frame.data[6] = BRAKES4_counter;               // kept as before [KM -] [REA spec_gen2_7h0 §1: not copied]
  frame.data[7] = BRAKES4_counter;               // kept as before [KM -] [REA spec_gen2_7h0 §1: not copied]
  BRAKES4_counter = BRAKES4_counter + 10;
  if (BRAKES4_counter > 0xF0)
  {
    BRAKES4_counter = 0;
  }
  standaloneTx(frame);

  // PQ Bremse_5 (0x4A8, DLC 8) - ESP brake-event broadcast.
  // vw_pq.dbc: BR5_Giergeschw / BR5_Gierrate (yaw rate * 0.01 deg/s),
  //            BR5_Bremsdruck (brake pressure * 0.1 bar), BR5_Bremslicht,
  //            BR5_Notbremsung (emergency-brake), BR5_HDC_bereit (hill-descent-ready).
  // The unit reads a 12-bit value in b2-3 plus flags, and checks b6 bits 4-7 as an
  // alive counter - it must change every frame (spec_gen2_7h0 §1). No checksum checked.
  frame.identifier = BRAKES5_ID;
  frame.data_length_code = 8;                    // unit needs at least 7
  frame.data[0] = 0xFE;                          // yaw rate low [KM Bremse_5.BR5_Giergeschw low of 14 bits, 0.01 deg/s] [REA audit_gen2_7h0 #29: not read]
  frame.data[1] = 0x7F;                          // [KM Bremse_5.BR5_Giergeschw high b1.0-5, BR5_Sta_Gierrate b1.6, BR5_Vorzeichen b1.7] [REA audit_gen2_7h0 #29: not read]
  frame.data[2] = 0x03;                          // 0.3 bar [KM Bremse_5.BR5_Bremsdruck low of 12 bits, 0.1 bar] [REA audit_gen2_7h0 #29: sig85 12-bit b2-3 read]
  frame.data[3] = 0x00;                          // [KM Bremse_5.BR5_Bremsdruck high b3.0-3, BR5_Stillstand b3.4, BR5_Druckvalid b3.5, BR5_Sta_Druck b3.6, BR5_Sign_Druck b3.7] [REA audit_gen2_7h0 #29: b3.0-3, b3.5, b3.7 read]
  frame.data[4] = 0x00;                          // [KM Bremse_5.ESP_Rollenmodus b4.2, ESP_Stat_FallBack_eBKV b4.3, ESP_Anforderung_EPB b4.4-5, ESP_Autohold b4.6-7] [REA audit_gen2_7h0 #29: not read]
  frame.data[5] = 0x00;                          // [KM Bremse_5.BR5_Anhi_Sta b5.0 .. BR5_Bremslicht b5.3, BR5_Notbremsung b5.4 .. BR5_AWV2_Fehler b5.7] [REA audit_gen2_7h0 #29: not read]
  BRAKES5_counter = BRAKES5_counter + 0x10;      // next alive count in the top 4 bits (wraps 0xF? -> 0x0? on its own)
  frame.data[6] = BRAKES5_counter & 0xF0;        // (was +10 per frame, which repeated values) [KM Bremse_5.COUNTER b6.4-7; BR5_ZT_Rueckk / ANB_CM / HDC_bereit / ECD_Lampe b6.0-3] [REA audit_gen2_7h0 #17/#18: b6.4-7 alive counter, repeat = frame absent]
  frame.data[7] = BRAKES5_counter2;              // [KM Bremse_5.CHECKSUM] [REA audit_gen2_7h0 #19: not copied (RX DLC 7), no checksum]
  BRAKES5_counter2 = BRAKES5_counter2 + 10;
  if (BRAKES5_counter2 > 0xF3)
  {
    BRAKES5_counter2 = 3;
  }
  standaloneTx(frame);

  // PQ Bremse_9 (0x0AE, DLC 8) - extended ABS/ESP frame (NOT in vw_pq.dbc).
  // NOT received by the 7H0 / 1K0 (OEM code: no receive object) - block off by default.
  // Older bench note: "only data[6] really matters (0x02 OK, 0x01 changes haldex behaviour)".
  frame.identifier = BRAKES9_ID;    // 0x0AE - not received by Gen2
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = BRAKES9_counter;  // checksum / rolling counter A [KM - (0x0AE not in vw_pq.dbc)] [REA audit_gen2_7h0 F15: 0x0AE not received]
  frame.data[1] = BRAKES9_counter2; // checksum / rolling counter B [KM -] [REA audit_gen2_7h0 F15: not received]
  frame.data[2] = 0x00;             // [KM -] [REA audit_gen2_7h0 F15: not received]
  frame.data[3] = 0x00;             // [KM -] [REA audit_gen2_7h0 F15: not received]
  frame.data[4] = 0x00;             // [KM -] [REA audit_gen2_7h0 F15: not received]
  frame.data[5] = 0x00;             // [KM -] [REA audit_gen2_7h0 F15: not received]
  frame.data[6] = 0x02;             // old bench "mode-control byte" [KM -] [REA audit_gen2_7h0 F15: not received - the old note cannot be a 7H0/1K0 effect]
  frame.data[7] = 0x00;             // [KM -] [REA audit_gen2_7h0 F15: not received]
  standaloneTx(frame);
  BRAKES9_counter = BRAKES9_counter + 10;
  if (BRAKES9_counter > 0xF1)
  {
    BRAKES9_counter = 0x11;
  }
  BRAKES9_counter2 = BRAKES9_counter2 + 10;
  if (BRAKES9_counter2 > 0xF0)
  {
    BRAKES9_counter2 = 0x00;
  }

  // PQ LW_1 / mLW_1 (0x0C2, DLC 8) - steering-angle broadcast (vw_pq.dbc: LW_1).
  // Lenkrad = steering wheel; LRW = Lenkradwinkel.
  frame.identifier = mLW_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x20;          // [KM Lenkwinkel_1.LW1_LRW low of 15 bits, 0.04375 deg] [REA audit_gen2_7h0 #28: sig118 angle read]
  frame.data[1] = 0x00;          // [KM Lenkwinkel_1.LW1_LRW high b1.0-6, LW1_LRW_Sign b1.7] [REA audit_gen2_7h0 #28: angle + sign read]
  frame.data[2] = 0x00;          // [KM Lenkwinkel_1.LW1_Lenk_Gesch low of 15 bits, 0.04375 deg/s] [REA audit_gen2_7h0 #28: not read]
  frame.data[3] = 0x00;          // [KM Lenkwinkel_1.LW1_Lenk_Gesch high b3.0-6, LW1_Gesch_Sign b3.7] [REA audit_gen2_7h0 #28: not read]
  frame.data[4] = 0x80;          // [KM Lenkwinkel_1.LW1_ID] [REA audit_gen2_7h0 #28: not read]
  frame.data[5] = mLW_1_counter; // steps of 0x10, low bits 0 [KM Lenkwinkel_1.LW1_Initquelle b5.0, LW1_Status b5.1-2, LW1_Sta_KL30 b5.3, LW1_Zaehler b5.4-7] [REA audit_gen2_7h0 #17/#28: status <= 1 = valid; b5.4-7 alive counter, repeat = frame absent]
  frame.data[6] = 0x00;          // [KM Lenkwinkel_1.LW1_Kodier] [REA spec_gen2_7h0 §1: not copied (RX DLC 6)]
  mLW_1_crc = lw1Checksum(frame.data);
  frame.data[7] = mLW_1_crc; // inverted sum over data[0..3]+data[5] [KM Lenkwinkel_1.LW1_CRC] [REA audit_gen2_7h0 #19: not copied (RX DLC 6), no checksum]
  mLW_1_counter = mLW_1_counter + 16;
  if (mLW_1_counter >= 0xF0)
    mLW_1_counter = 0;
  standaloneTx(frame);
}

void Gen2_frames20()
{
  twai_message_t frame = {};
  // PQ Motor_1 (0x280, DLC 8) - engine ECU broadcast (vw_pq.dbc: Motor_1).
  // V11 (OEM code, spec_gen2_7h0 §2.2 / §5): the unit reads b1 inner torque (ADDED to its
  // torque estimate), b6 loss torque (SUBTRACTED from b1), b5 pedal, b2-3 rpm and b0 bit3.
  // Before V11 b6 rose with lock and cancelled b1, and the rpm high byte was scaled with
  // lock (low lock = rpm near 0 = pump off). Now: rpm fixed, b6 = 0, b1/b5 full while lock
  // is wanted - the Bremse_4 lock request (frames10) sets the actual lock.
  frame.identifier = MOTOR1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x08;                  // as before [KM Motor_1.Kupplungsschalter b0.3 (+ Leergasinformation b0.0 .. Momentenangaben_ungenau b0.7)] [REA audit_gen2_7h0 #22: only b0.3 read -> E472.2 status copy]
  frame.data[1] = gen2DemandValue(0xFE); // full while lock wanted [KM Motor_1.inneres_Motor_Moment 0.39 % MDI] [REA audit_gen2_7h0 #34/#41: E26E = E280 x b1/255, PLUS side of (b1 - b6); 0xFF -> uses b6 value]
  frame.data[2] = 0x20;                  // [KM Motor_1.Motordrehzahl low, 0.25 rpm] [REA audit_gen2_7h0 #35: raw rpm E41E; >= 0xFF00 -> 0x1F40]
  frame.data[3] = 0x4E;                  // 0x4E20 = 5000 rpm, fixed (above pump-on) [KM Motor_1.Motordrehzahl high] [REA audit_gen2_7h0 #27/#42: raw thresholds 0x640/0x960; - rpm/64 term; ratio E396]
  frame.data[4] = 0xFA;                  // [KM Motor_1.inneres_Motor_Moment_ohne_exter 0.39 % MDI] [REA audit_gen2_7h0 #23: not read]
  frame.data[5] = gen2DemandValue(0xFE); // full while lock wanted [KM Motor_1.Fahrpedalwert_oder_Drosselklapp 0.4 %] [REA audit_gen2_7h0 #36: E354 = b5 x 0x6600/255 (slew + pedal table)]
  frame.data[6] = 0x00;                  // 0, never 0xFF [KM Motor_1.mechanisches_Motor_Verlustmomen 0.39 % MDI] [REA audit_gen2_7h0 #33/#41: E3BE = E280 x b6/255, SUBTRACTED from b1; 0xFF -> 30 Nm + error]
  frame.data[7] = 0xFA;                  // [KM Motor_1.Fahrerwunschmoment 0.39 % MDI] [REA audit_gen2_7h0 #23: never read]
  standaloneTx(frame);

  // PQ Motor_2 (0x288, DLC 8) - secondary engine broadcast (vw_pq.dbc: Motor_2).
  // Unit reads b0 (mux 3 = max engine torque; mux 0 here leaves its 300 Nm default)
  // and b2 bits 0/1 (brake vote).
  frame.identifier = MOTOR2_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // mux 0 [KM Motor_2.MO2_Mp_Code b0.6-7 / MO2_CAN_Vers (m0) b0.0-5] [REA audit_gen2_7h0 #38/#39: E280 only set at mux 3 -> stays 0x4B00 = 300 Nm]
  frame.data[1] = 0x30; // [KM Motor_2.MO2_Kuehlm_T 0.75 -48 degC] [REA spec_gen2_7h0 §3: not read]
  frame.data[2] = 0x00; // all off [KM Motor_2.MO2_BLS b2.0, MO2_BTS b2.1, MO2_Sta_Kuehlm .. MO2_Sta_GRA b2.2-7] [REA audit_gen2_7h0 #32 / spec §3: b2.0 + b2.1 read (brake vote)]
  if (brakeForHaldex())
  {
    frame.data[2] = frame.data[2] | (1 << 0); // bit0 MO2_BLS: Follow Brake on and the brake is pressed
  }
  frame.data[3] = 0x0A; // [KM Motor_2.TSK_Limiter b3.1, MO2_GRAregelt b3.2, MO2_Sport_Error b3.3, MO2_OffRoad b3.4, MO2_RME_Gehalt b3.5-7] [REA spec_gen2_7h0 §1: not copied (RX DLC 3)]
  frame.data[4] = 0x0A; // [KM Motor_2.MO2_GRA_Soll 1.28 km/h] [REA: not copied (RX DLC 3)]
  frame.data[5] = 0x10; // [KM Motor_2.MO2_LL_Solldz 10 rpm] [REA: not copied (RX DLC 3)]
  frame.data[6] = 0xFE; // [KM Motor_2.MO2_Begr_Mo 0.39 %] [REA: not copied (RX DLC 3)]
  frame.data[7] = 0xFE; // [KM Motor_2.MO2_Mo_ZWR 0.39 %] [REA: not copied (RX DLC 3)]
  standaloneTx(frame);

  // PQ Motor_5 (0x480, DLC 8) - tertiary engine broadcast (vw_pq.dbc: Motor_5, multiplexed).
  // The unit only takes b0 (bits 0-5 value, bits 6-7 mux) - the rest is ignored.
  frame.identifier = MOTOR5_ID;   // 0x480
  frame.data_length_code = 8;     // DLC 8
  frame.data[0] = 0xFE;           // mux 3; old car-test note: ASR 0x04 sets bit 4, 0x08 removes it (coupling open/closed) [KM Motor_5.MO5_Mp_Code b0.6-7, m3 = MO5_Abgastyp/OBD/MO5_DPF_reg b0.0-5] [REA spec_gen2_7h0 §3: sig93 b0.0-5 + sig94 b0.6-7 read, role not decoded]
  frame.data[1] = 0x00;           // (old note: "can use to disable (>130 dec)") [KM Motor_5.MO5_Vorgluehen b1.1, MO5_E_Gas b1.2, MO5_OBD_2 b1.3 .. MO5_KliKo_Red b1.7] [REA spec_gen2_7h0 §1: not copied (RX DLC 1)]
  frame.data[2] = 0x00;           // [KM Motor_5.MO5_Verbrauch low, 1 ul] [REA: not copied (RX DLC 1)]
  frame.data[3] = 0x00;           // [KM Motor_5.MO5_Verbrauch high b3.0-6, MO5_UeberlVerb b3.7] [REA: not copied (RX DLC 1)]
  frame.data[4] = 0x00;           // [KM Motor_5.MO5_Luefter 0.4 %] [REA: not copied (RX DLC 1)]
  frame.data[5] = 0x00;           // [KM Motor_5.MO5_HLeuchte b5.0 .. MO5_Interlock b5.7] [REA: not copied (RX DLC 1)]
  frame.data[6] = 0x00;           // [KM Motor_5.MO5_Start b6.0 .. MO5_Motortext4 b6.7] [REA: not copied (RX DLC 1)]
  frame.data[7] = MOTOR5_counter; // rolling value [KM Motor_5.CHECKSUM] [REA: not copied (RX DLC 1), no checksum]
  MOTOR5_counter++;               // V11: was ++BRAKES1_counter (copy-paste bug that bumped Bremse_1's alive counter)
  standaloneTx(frame);

  // PQ Bremse_10 (0x3A0, DLC 8) - extended ABS/ESP frame (in "vw_pq (1).dbc" / vw_golf_mk4.dbc, not in opendbc vw_pq.dbc).
  // NOT received by the 7H0 / 1K0 (OEM code: no receive object) - block off by default.
  frame.identifier = BRAKES10_ID;   // 0x3A0 - not received by Gen2
  frame.data_length_code = 8;       // DLC 8
  frame.data[0] = 0xA6;             // static value [KM Bremse_10.B10_Checksumme] [REA audit_gen2_7h0 F15: 0x3A0 not received]
  frame.data[1] = BRAKES10_counter; // rolling counter [KM Bremse_10.B10_Zaehler b1.0-3, B10_QB_Wegimp_VL..HR b1.4-7] [REA: not received]
  frame.data[2] = 0x75;             // static value [KM Bremse_10.B10_Wegimp_VL low of 10 bits] [REA: not received]
  frame.data[3] = 0xD4;             // static value [KM Bremse_10.B10_Wegimp_VL high b3.0-1, B10_Wegimp_VR low b3.2-7] [REA: not received]
  frame.data[4] = 0x51;             // static value [KM Bremse_10.B10_Wegimp_VR high b4.0-3, B10_Wegimp_HL low b4.4-7] [REA: not received]
  frame.data[5] = 0x47;             // static value [KM Bremse_10.B10_Wegimp_HL high b5.0-5, B10_Wegimp_HR low b5.6-7] [REA: not received]
  frame.data[6] = 0x1D;             // static value [KM Bremse_10.B10_Wegimp_HR high] [REA: not received]
  frame.data[7] = 0x0F;             // fixed - NOT a checksum per the DBC [KM Bremse_10.B10_QB_Fahrtr_* b7.0-3, B10_Fahrtr_* b7.4-7] [REA: not received]
  BRAKES10_counter = BRAKES10_counter + 1;
  if (BRAKES10_counter > 0xF)
  {
    BRAKES10_counter = 0;
  }
  standaloneTx(frame);
}

void Gen2_frames25()
{
  twai_message_t frame = {};
  // PQ Kombi_1 (0x320, DLC 8) - instrument-cluster broadcast (vw_pq.dbc: Kombi_1).
  frame.identifier = mKombi_1;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // lamp bits [KM Kombi_1.Fahrertuer_4_1 b0.0 .. Oeldruck b0.2, Dynamische_Oeldruckwarnung b0.3 .. Vorgluehlampe b0.7] [REA spec_gen2_7h0 §3: not read]
  frame.data[1] = 0x00; // bit0 fluid warn off, bit1 released. V11: was 0x02 = handbrake PULLED [KM Kombi_1.Bremsinfo b1.0-1 = KMatrix V5.20.6F KO1_Bremsinfo b1.0 / KO1_Handbremse b1.1] [REA audit_gen2_7h0 #32 / spec §3: sig95 b1.1 handbrake vote]
  if (handbrakeForHaldex())
  {
    frame.data[1] = frame.data[1] | (1 << 1); // bit1 KO1_Handbremse: Follow Handbrake on and the handbrake is pulled
  }
  frame.data[2] = 0x00; // [KM Kombi_1.Tankinhalt b2.0-6 1 l, Tankwarnung b2.7] (old label "speed low" was wrong) [REA spec_gen2_7h0 §1: not copied (RX DLC 2)]
  frame.data[3] = 0x00; // [KM Kombi_1.Signalquelle_Geschwindigkeit b3.0 + Geschwindigkeit__Kombi_1_ low, 0.01 km/h] [REA: not copied (RX DLC 2)]
  frame.data[4] = 0x36; // (old label "Tankinhalt" was wrong) [KM Kombi_1.Geschwindigkeit__Kombi_1_ high] [REA: not copied (RX DLC 2)]
  frame.data[5] = 0x00; // [KM Kombi_1.ADR_Summer / Zeitluecke / Blinker b5.2-5 + Angezeigte_Geschwindigkeit low b5.6-7] [REA: not copied (RX DLC 2)]
  frame.data[6] = 0x00; // [KM Kombi_1.Angezeigte_Geschwindigkeit high, 0.32 km/h] [REA: not copied (RX DLC 2)]
  frame.data[7] = 0x00; // [KM Kombi_1.Frei_Kombi_1_3] [REA: not copied (RX DLC 2)]
  standaloneTx(frame);
}

void Gen2_frames100() {}
void Gen2_frames200() {}
void Gen2_frames1000() {}
