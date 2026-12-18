// VAG Gen1 (02D, generation 1) standalone frames - PQ frame set
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// Gen1 Standalone Frames
// Synthesises the minimum PQ messages the haldex needs while no donor chassis bus is
// present. All frames go out on the haldex bus (CAN_BUS_1).

// The 02D keeps the LAST Bremse_4 byte 0 it received until power-off (lockpath_gen1_02d.md F1:
// E062 is only written by the RX copy and init; 0x1308c reads it with no presence test). So when
// our ceiling stops (Stock, controller disabled, Bremse_4 block off, generation changed, chassis
// bus quiet) a car with no 0x2A0 of its own would keep our last ceiling - after FWD that is 0x7F =
// clutch held open in "Stock". Gen1_releaseCeiling() sends 3 x 0x2A0 with byte 0 = 0x00 (0x00..0x7E =
// "no ceiling") 20 ms apart, then stays quiet. A car's own 0x2A0 overrides it. V11.00.13 had this;
// the first 11.00.14 build removed it as "not needed" - the 2026-11-27 lock-path audit shows it is.
static bool gen1CeilingOnBus = false; // our Bremse_4 ceiling has been sent since the last release
static uint8_t gen1ReleaseLeft = 0;    // release frames still to send
static uint32_t gen1ReleaseLastMs = 0;

void Gen1_releaseCeiling(bool ceilingStillOurs)
{
  if (ceilingStillOurs)
  {
    gen1ReleaseLeft = 0;
    return;
  }
  if (gen1CeilingOnBus)
  {
    gen1CeilingOnBus = false;
    gen1ReleaseLeft = 3;
    gen1ReleaseLastMs = millis() - 20;
  }
  if (gen1ReleaseLeft == 0 || (uint32_t)(millis() - gen1ReleaseLastMs) < 20)
  {
    return;
  }
  twai_message_t f = {};
  f.identifier = BRAKES4_ID; // PQ Bremse_4 0x2A0, DLC 3
  f.extd = 0;
  f.data_length_code = 3;
  f.data[0] = 0x00; // [KM Bremse_4.ABS_Vorgabewert_mitte_Kupplungs] [REA lockpath_gen1_02d §9/F1: b0 < 0x7F = no ceiling]
  f.data[1] = 0x00; // [KM Bremse_4.ABS_Vorgabewert_hinten_Kupplung] [REA spec_gen1_02d §3: not read]
  f.data[2] = 0x00; // [KM Bremse_4.Einheit_Kupplungssteifigkeit b2.0] [REA spec_gen1_02d §3: not read]
  canSendQuiet(CAN_BUS_1, &f, 0); // direct: the Bremse_4 block may be off, and Stock sends nothing else
  gen1ReleaseLastMs = millis();
  gen1ReleaseLeft--;
}

void Gen1_frames10()
{
  // not used in Gen1
}

void Gen1_frames20()
{
  twai_message_t frame = {};
  // PQ Motor_1 (0x280, DLC 8) - main engine ECU broadcast (vw_pq.dbc: Motor_1).
  // Byte layout and what the 02D reads: OEM code, spec_gen1_02d §3 / §5.
  frame.identifier = MOTOR1_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;                     // status bits all clear [KM Motor_1.Leergasinformation b0.0 .. Kupplungsschalter b0.3 .. Momentenangaben_ungenau b0.7] [REA audit_gen1_02d #15: only b0.3 read -> E1E2.3 status]
  frame.data[1] = gen1DemandValue(0xFE);  // the demand [KM Motor_1.inneres_Motor_Moment 0.39 % MDI] [REA audit_gen1_02d #19/#25: E11A = E108 x b1/255, PLUS side of (b1 - b6); 0xFF invalid]
  // Motordrehzahl (KMatrix vw_pq Motor_1 b2-3, 0.25 rpm/bit). REA (audit_gen1_02d F2): the 02D's rpm term asks for
  // lock by itself - it needs >~4000 rpm for full lock (pump enable > 400 rpm, off < 200 rpm), so 0x4E21 = 4992 rpm
  // while lock is wanted. V11.00.13 (audit F3): with the Bremse_4 block OFF that rpm alone made the 02D ask ~53 %
  // in FWD, so with the block off and no demand the rpm drops to 0x0021 (8 rpm = pump off = open, as V10).
  // Keyed on the demand bytes (b1 / b5) themselves, so the rpm can never drop while we are sending demand.
  // (Low rpm is also a trigger of the 02D's latched clutch release E1E2.0 - only armed once Motor_1 b0.3 has
  // toggled, which ours never does.)
  const bool gen1RpmLow = !gen1CeilingRequestActive() && gen1DemandValue(0xFE) == 0;
  frame.data[2] = 0x21;                     // same in both cases [KM Motor_1.Motordrehzahl low, 0.25 rpm] [REA audit_gen1_02d #21: rpm E1BC = b2-3, >= 0xFF00 -> 8000]
  frame.data[3] = gen1RpmLow ? 0x00 : 0x4E; // 0x4E21 = 4992 rpm (lock wanted) / 0x0021 (FWD, block off) [KM Motor_1.Motordrehzahl high] [REA audit_gen1_02d #52/F2/F3: pump on > raw 0x640 (400 rpm), off on the 2nd low-rpm cycle (lockpath_gen1_02d F8); rpm term E1FE + ratio E188; latch set 0x13008]
  frame.data[4] = 0x00;                     // (spec D10, was mislabelled "pedal") [KM Motor_1.inneres_Motor_Moment_ohne_exter 0.39 % MDI] [REA audit_gen1_02d #23: not read]
  frame.data[5] = gen1DemandValue(0xFE);  // the demand [KM Motor_1.Fahrpedalwert_oder_Drosselklapp 0.4 %] [REA audit_gen1_02d #22/F5: used only once "pedal learned" (<= 30 % for 30 cycles) - harmless]
  appliedTorque = gen1LossTorqueByte(0x00); // mechanisches_Motor_Verlustmoment: the 02D subtracts it from byte 1 (0x00 = max demand)
  frame.data[6] = appliedTorque;            // loss torque [KM Motor_1.mechanisches_Motor_Verlustmomen 0.39 % MDI] [REA audit_gen1_02d #18/#25: E1A0 = E108 x b6/255, SUBTRACTED from b1; 0xFF -> 30 Nm]
  frame.data[7] = 0x00;                     // driver-wish torque [KM Motor_1.Fahrerwunschmoment 0.39 % MDI] [REA audit_gen1_02d #20: E112 computed, never used]
  standaloneTx(frame);

  // PQ Motor_2 (0x288, DLC 8) - NEW in V11 (spec_gen1_02d D4). The 02D watches for
  // this frame: without it its "all inputs valid" check never passes and 0x2C0
  // byte 0 bit 4 stays set for ever (our UI used to show that as "limp mode").
  frame.identifier = MOTOR2_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0xDA; // mux 3 + 26 x 10 Nm = 260 Nm [KM Motor_2.MO2_Mp_Code b0.6-7 / MO2_max_Mo b0.0-5 10 Nm] [REA audit_gen1_02d #17: E108 = bits0-5 x 640 when mux 3; own init 0x4100 = 260 Nm]
  frame.data[1] = 0x00; // [KM Motor_2.MO2_Kuehlm_T 0.75 -48 degC] [REA spec_gen1_02d §3: not read]
  frame.data[2] = 0x00; // status bits, set below [KM Motor_2.MO2_BLS b2.0, MO2_BTS b2.1, MO2_Sta_No_Bet b2.4] [REA audit_gen1_02d #15/#40: b2.0 -> E1EC.6, b2.1 -> E1EC.8 brake votes (brake path, ~11 % cap #41); b2.4 -> E1E4.0 monitor]
  if (brakeForHaldex())
  {
    frame.data[2] = frame.data[2] | (1 << 0); // bit 0 MO2_BLS: brake light switch (Follow Brake on + brake pressed)
  }
  frame.data[3] = 0x00; // [KM Motor_2.TSK_Limiter / MO2_GRAregelt / MO2_Sport_Error / MO2_OffRoad / MO2_RME_Gehalt] [REA spec_gen1_02d §3: not read]
  frame.data[4] = 0x00; // [KM Motor_2.MO2_GRA_Soll 1.28 km/h] [REA spec_gen1_02d §3: not read]
  frame.data[5] = 0x00; // [KM Motor_2.MO2_LL_Solldz 10 rpm] [REA spec_gen1_02d §3: not read]
  frame.data[6] = 0x00; // [KM Motor_2.MO2_Begr_Mo 0.39 %] [REA spec_gen1_02d §3: not read]
  frame.data[7] = 0x00; // [KM Motor_2.MO2_Mo_ZWR 0.39 %] [REA spec_gen1_02d §3: not read]
  standaloneTx(frame);

  // PQ Bremse_4 (0x2A0, DLC 3 per K-matrix vw_pq.dbc) - NEW in V11. Byte 0 is a
  // torque CEILING on the 02D's own request = our lock request (spec_gen1_02d §2.3).
  // Motor_1 above is held at maximum demand while this block is on.
  frame.identifier = BRAKES4_ID;
  frame.data_length_code = 3;
  frame.data[0] = gen1LockRequestByte(); // 0x7F = open, 0x81..0xC9 = partial (0xA5 ~ 50 %), 0xFD = full [KM Bremse_4.ABS_Vorgabewert_mitte_Kupplungs 3 Nm/min -381] [REA audit_gen1_02d #57/#68: ceiling (b0-0x80) x 192 on E258, 0x7F = 0 at once, sticky #12]
  frame.data[1] = 0x00;              // [KM Bremse_4.ABS_Vorgabewert_hinten_Kupplung 0.7874 %] [REA spec_gen1_02d §3: not read]
  frame.data[2] = 0x00;              // [KM Bremse_4.Einheit_Kupplungssteifigkeit b2.0, rest Frei] [REA spec_gen1_02d §3: not read]
  if (gen1CeilingRequestActive())
  {
    gen1CeilingOnBus = true; // the 02D now holds our ceiling until it sees another 0x2A0 (see Gen1_releaseCeiling)
  }
  standaloneTx(frame);

  // PQ Motor_3 (0x380, DLC 8) - secondary engine ECU broadcast (vw_pq.dbc: Motor_3).
  // The 02D has NO receive slot for 0x380 (OEM code, spec_gen1_02d §1), so this
  // frame does nothing; its block is off by default since V11 (D8).
  frame.identifier = MOTOR3_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // status flags [KM Motor_3.MO3_Vorgluehen b0.0 .. MO3_Sta_Pedal b0.4 .. MO3_Sta_Temp b0.7] [REA audit_gen1_02d #2: 0x380 not received]
  frame.data[1] = 0x50; // [KM Motor_3.MO3_Offsentemp 0.75 -48 degC] [REA audit_gen1_02d #2: not received]
  frame.data[2] = 0x00; // [KM Motor_3.MO3_Pedalwert 0.4 %] [REA audit_gen1_02d #2: not received]
  frame.data[3] = 0x00; // [KM Motor_3.MO3_Rad_Wu_Mo low 8 of 12 bits, 0.39 %] [REA audit_gen1_02d #2: not received]
  frame.data[4] = 0x00; // [KM Motor_3.MO3_Rad_Wu_Mo high nibble, MO3_Vorz_RadWu b4.4, MO3_Freigabe_Segeln b4.5] [REA audit_gen1_02d #2: not received]
  frame.data[5] = 0x00; // [KM Motor_3.MO3_Dz_Beeinfl 0.39 %] [REA audit_gen1_02d #2: not received]
  frame.data[6] = 0x00; // [KM Motor_3.MO3_WunschDz 25 rpm] [REA audit_gen1_02d #2: not received]
  frame.data[7] = 0xFE; // [KM Motor_3.MO3_DKW 0.4 % (m0) / MO3_FPGradient (m1)] [REA audit_gen1_02d #2: not received]
  standaloneTx(frame);

  // PQ Bremse_1 (0x1A0, DLC 8) - ABS/ESP main broadcast.
  // Bremse = brake. The 02D reads bytes 0-2 only (OEM code, spec_gen1_02d §3);
  // it does not check the counter.
  frame.identifier = BRAKES1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x80; // bit 7 as before; bit 2 set below [KM Bremse_1.BR1_EBV_Ongr b0.7, BR1_ABS_Brems b0.2] [REA audit_gen1_02d #15/#42: only b0.2 read -> E1E2.6 / E276 = 0 (brake-path request 0)]
  if (absBrakingForHaldex())
  {
    frame.data[0] = frame.data[0] | (1 << 2); // bit 2 BR1_ABS_Brems: the car's ABS is braking (only with a chassis bus)
  }
  frame.data[1] = 0x00; // all clear (brake goes in Motor_2) [KM Bremse_1.BR1_Lichtschalt b1.3, BR1_StaDruckschw b1.4, BR1_Diagnose b1.7] [REA audit_gen1_02d #15/#40/#50/F7: b1.3 -> E1EC.7 / b1.4 -> E1EC.9 brake votes, b1.7 -> request 0 + pump off]
  frame.data[2] = 0x00; // [KM Bremse_1.BR1_BKV_active b2.0 + BR1_Rad_kmh low bits] [REA audit_gen1_02d #15: b2.0 -> E1E4.13 brake-source select; speed not read]
  frame.data[3] = 0x0A; // [KM Bremse_1.BR1_Rad_kmh high, 0.01 km/h] [REA spec_gen1_02d §3: not read]
  frame.data[4] = 0xFE; // [KM Bremse_1.BR1_ASRMo_sl 0.39 %] [REA spec_gen1_02d §3: not read]
  frame.data[5] = 0xFE; // [KM Bremse_1.BR1_ASRMo_fa 0.39 % (m0) / BR1_MSR_Mo_inv (m1)] [REA spec_gen1_02d §3: not read]
  frame.data[6] = 0x00; // [KM Bremse_1.BR1_MSR_Mo 0.39 %] [REA spec_gen1_02d §3: not read]
  frame.data[7] = BRAKES1_counter; // [KM Bremse_1.BR1_Zaehler b7.0-3, BR1_ASR_ESP..BR1_Ersatz_Kmh b7.4-7] [REA trackE/audit_gen1_02d #11: no counter check, presence only]
  if (++BRAKES1_counter > 0xF)
    BRAKES1_counter = 0;
  standaloneTx(frame);

  // PQ Bremse_3 (0x4A0, DLC 8) - per-wheel speeds (vw_pq.dbc: Bremse_3, word >> 1 = 0.01 km/h).
  // Without this frame the 02D's request falls to <= 11 % (stock EEPROM byte 0x28 = 0: the no-wheel fallback;
  // 0 only on units whose EEPROM byte 0x28 != 0) - lockpath_gen1_02d F6.
  // 0x0A00 = 12.8 km/h on every wheel; the fronts get up to 1.27 km/h of fake slip from the demand byte.
  // Keep it at 12.8 km/h - car test 2026-11-27: 1.28 km/h capped the lock at ~86 %. The 02D divides its
  // request by E216, which includes E19A = table 0x6062(speed): 0x100 at 0 km/h, 0x80 at 20-100 km/h
  // (0x11ABE / 0x114E8), so a lower speed = a smaller request (~70 % at 1.28 km/h, under the 0x3700 cap).
  // The handbrake clutch release (E1E2.0, set at 5-100 km/h) clears again when the handbrake bit falls
  // (0x12ED0) - same as the car.
  frame.identifier = BRAKES3_ID;
  frame.data_length_code = 8;
  frame.data[0] = gen1DemandValue(0xFE); // front-left low [KM Bremse_3.Radgeschw__VL bits1-15 0.01 km/h, b0.0 Frei] [REA audit_gen1_02d #32/#33/F6: (word>>1); fronts - rears = slip E1BE; the fake slip is a SECOND path to full lock - slip controller E25C 14222 > 0x3700, keeps full lock down to ~1700 rpm, ramp 301/cycle vs 1280 (lockpath_gen1_02d F7) - keep it]
  frame.data[1] = 0x0A;                    // [KM Bremse_3.Radgeschw__VL high] [REA audit_gen1_02d #13: wheel valid while word>>1 < 0x7F80; speed -> E19A T6062, keep 12.8 km/h]
  frame.data[2] = gen1DemandValue(0xFE); // front-right low [KM Bremse_3.Radgeschw__VR bits17-31 0.01 km/h] [REA audit_gen1_02d #33: front avg]
  frame.data[3] = 0x0A;                    // [KM Bremse_3.Radgeschw__VR high] [REA audit_gen1_02d #13: valid < 0x7F80]
  frame.data[4] = 0x00;                                        // rear-left low [KM Bremse_3.Radgeschw__HL bits33-47 0.01 km/h] [REA audit_gen1_02d #33: rear avg]
  frame.data[5] = 0x0A;                                        // [KM Bremse_3.Radgeschw__HL high] [REA audit_gen1_02d #13: valid < 0x7F80]
  frame.data[6] = 0x00;                                        // rear-right low [KM Bremse_3.Radgeschw__HR bits49-63 0.01 km/h] [REA audit_gen1_02d #33: rear avg]
  frame.data[7] = 0x0A;                                        // [KM Bremse_3.Radgeschw__HR high] [REA audit_gen1_02d #13/#43: valid < 0x7F80; no Bremse_3 = request 0]
  standaloneTx(frame);
}

void Gen1_frames25()
{
  // not used in Gen1
}
void Gen1_frames100()
{
  // PQ Kombi_1 (0x320, DLC 8) - NEW in V11, block OFF by default. The 02D reads
  // byte 1 bit 1 (KO1_Handbremse): pulling the handbrake between 5 and 100 km/h
  // opens the clutch (OEM code, spec_gen1_02d §2.2). While this frame is NOT sent
  // the 02D uses its own handbrake wire instead, which is why it is off by default.
  twai_message_t frame = {};
  frame.identifier = mKombi_1;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00; // lamp bits [KM Kombi_1.Fahrertuer_4_1 b0.0 .. Oeldruck b0.2 .. Vorgluehlampe b0.7] [REA spec_gen1_02d §3: not read]
  frame.data[1] = 0x00; // bit 1 set below; bit 0 clear [KM Kombi_1.Bremsinfo b1.0-1 = KMatrix V5.20.6F KO1_Bremsinfo b1.0 / KO1_Handbremse b1.1] [REA audit_gen1_02d #15: b1.1 -> E1E2.7 handbrake, rising edge at 5-100 km/h opens the clutch]
  if (handbrakeForHaldex())
  {
    frame.data[1] = frame.data[1] | (1 << 1); // bit 1: handbrake pulled (Follow Handbrake on + handbrake pulled)
  }
  frame.data[2] = 0x00; // [KM Kombi_1.Tankinhalt b2.0-6 1 l, Tankwarnung b2.7] [REA spec_gen1_02d §3: not read]
  frame.data[3] = 0x00; // [KM Kombi_1.Signalquelle_Geschwindigkeit b3.0 + Geschwindigkeit__Kombi_1_ low (0.01 km/h)] [REA spec_gen1_02d §3: not read]
  frame.data[4] = 0x00; // [KM Kombi_1.Geschwindigkeit__Kombi_1_ high] [REA spec_gen1_02d §3: not read]
  frame.data[5] = 0x00; // [KM Kombi_1.ADR_Summer / Zeitluecke / Blinker b5.2-5 + Angezeigte_Geschwindigkeit low b5.6-7] [REA spec_gen1_02d §3: not read]
  frame.data[6] = 0x00; // [KM Kombi_1.Angezeigte_Geschwindigkeit high, 0.32 km/h] [REA spec_gen1_02d §3: not read]
  frame.data[7] = 0x00; // [KM Kombi_1.Frei_Kombi_1_3] [REA spec_gen1_02d §3: not read]
  standaloneTx(frame);
}
void Gen1_frames200()
{
  // not used in Gen1
}
void Gen1_frames1000()
{
  // not used in Gen1
}
