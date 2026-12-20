// Ford KWP2000 on CAN (Kuga, gen 45): live data (ReadDataByCommonIdentifier, default session) and fault codes.
// Shared declarations of the diagnostics files: CAN/Diag/DiagShared.h. CAN IDs: CAN/CANID.h.

#include "CAN/Diag/DiagShared.h"

// Ford Kuga live data (V11.00.10): Ford KWP2000 ReadDataByCommonIdentifier 22 HH LL on
// 0x761 / 0x769, in the module's default session - NO session change is ever sent (10 FB
// stops the unit's normal control). DIDs from the unit's own firmware (leaf_trace/
// trackF_kuga_8v41.md, trackH_kuga_9v4n.md) and the bench (FORD_KUGA_GEN4_BENCH_2026-11-18.md),
// big-endian (Ford = Motorola):
//   8V41 (bench unit):
//   (KWP DIDs are in no CAN database: [KM -] for all of them. REA = audit_ford_kuga.md #n.)
//     0x0042 supply, mV                         [bench: 13968 = 13.97 V on a 13.97 V supply] [REA #72: E430 x 24 mV]
//     0x1943 oil temperature, s16 0.1 degC      [bench: 0x4D = 7.7 C at ~5 C ambient; 0xFDDB = open]
//                                               [REA #33/#73: E3FA = E40C (0.1 K) - 0xAAB]
//     0x1944 measured clutch pressure: filtered sensor (E422:E424)/100, 0..800 [REA #33/#44: ADC clamped
//            0x66..0x39A (10..90 % ratiometric) x 0x619A/256 - 0x26E3; "0.5 V .. 4.5 V" and any bar unit
//            are NOT in the code (#45 unverifiable) - the bar scale below is PROVISIONAL]
//     0x1945 valve (solenoid) current, E442>>4 [follows the raw actuator value 1:1, 920..1411 when
//            regulating] - mA by inference [REA #46: filtered measured coil current, ADC ch 11, EEPROM gain]
//     0x1946 pump motor current: supply-side ADC / duty [INF mA; the unit's limit is 4.0-6.5 A]
//            [REA #85: G(duty) x (ADC10 or 2 x ADC15) >> 5, unit INF]
//     0x1947 VALVE COMMAND, not a pressure reading [REA #32/#43, audit FI-8: FUN_01f8ec(E4A8) = inverse
//            map of the actuator command = closed-loop output, in F1058 units (= 0x1944 x 19.53).
//            The old "0.1 kPa" (idle 4008 = 0.40 MPa) was a fit to Volvo's Gen4 spec, not from the code]
//   The firmware converts setpoint -> sensor units with x512/10000 (FUN_019cea), so one 0x1944
//   count = 19.53 setpoint counts: both pressures are shown in the same (provisional) bar scale,
//   0x1947 / 1000 and 0x1944 x 0.01953. Absolute bar still needs a gauge on a working coupling.
//   PROVISIONAL [REA #6/#70, audit FI-4]: no bar/mbar unit exists in the firmware; 0.01953 bar/count
//   (here) and the older "0.05 bar/count = 40 bar full scale" (ESP/Version.h history) are both assumptions.
//   9V4N (static only, never on the bench): no 0x1943 / 0x1944 / 0x1947 [REA #62]. Temperature 0x19BA
//   (s8 degC, E48A/10 INF), setpoint 0xEE04 (E554 = commanded pressure setpoint, units unknown - shown
//   raw), pump 0x1946 (FUN_01a582), supply 0x0042.
//   0x1945 on 9V4N is the VALVE COIL CURRENT, not pressure [REA #63/#64, audit FI-1]: same ADC ch 11
//   path as 8V41's 0x1945. 9V4N has NO pressure read-back at all (its converted sensor value E4A6/E4AC
//   is never read, audit D) - V11.00.13: kFord9V4N maps it to the valve current; no pressure is shown on 9V4N.
// Stands down for 15 s after any serial-lab / web UDS request so bench scripts own the channel.
static uint32_t fordDiagLastPollMs = 0;
static uint32_t fordDiagLastGoodMs = 0;
static uint8_t fordDiagIdx = 0;
static uint8_t fordDiagMisses = 0;

struct FordDid
{
    uint16_t did;
    uint8_t field;  // FORD_DIAG_*
    bool oneByte;   // signed 8-bit value instead of a 16-bit word
};

static const FordDid kFord8V41[] = {
    {0x1944, FORD_DIAG_PMEAS, false}, {0x1947, FORD_DIAG_PCMD, false}, {0x1945, FORD_DIAG_VALVE, false},
    {0x1946, FORD_DIAG_PUMP, false},  {0x1943, FORD_DIAG_TEMP, false}, {0x0042, FORD_DIAG_SUPPLY, false},
};
static const FordDid kFord9V4N[] = {
    {0x1945, FORD_DIAG_VALVE, false}, {0xEE04, FORD_DIAG_PCMD, false}, {0x1946, FORD_DIAG_PUMP, false}, // V11.00.13: 0x1945 = valve coil current (was shown as pressure) - 9V4N has no pressure read-back [REA #63, audit D]
    {0x19BA, FORD_DIAG_TEMP, true},   {0x0042, FORD_DIAG_SUPPLY, false},
};

static void fordDiagClear()
{
    fordDiagConnected = false;
    fordDiagValid = 0;
    fordDiagVariant = 0;
    fordDiagIdx = 0;
    fordDiagMisses = 0;
    fordDiagLastGoodMs = 0;
}

// ---- Fault codes over Ford KWP2000 (gen 45, Kuga) - V11.00.9 ----
// Read: 18 00 FF 00 -> 58 <n> then n x {code hi, code lo, status}. Clear: 14 FF 00 -> 54 FF 00.
// Codes are SAE 2-byte: bits 15-14 = P / C / B / U, then four hex digits (C1 21 -> U0121).
bool dtcRunFordKwp(uint8_t action)
{
    if (!dtcTapBegin(udsHaldexRespId))
    {
        snprintf(dtcMessage, sizeof(dtcMessage), "Diagnostic channel busy - try again");
        return false;
    }
    static uint8_t rsp[128];
    size_t n = 0;
    bool ok = false;
    if (action == 1)
    {
        const uint8_t req[4] = {0x18, 0x00, 0xFF, 0x00};
        const int rc = dtcIsoTp(req, 4, rsp, sizeof(rsp), n, 1500);
        if (rc < 0)
            snprintf(dtcMessage, sizeof(dtcMessage), "No answer from the module (0x%03lX)", (unsigned long)udsHaldexReqId);
        else if (n >= 3 && rsp[0] == 0x7F)
            snprintf(dtcMessage, sizeof(dtcMessage), "Module refused the read (NRC 0x%02X)", rsp[2]);
        else if (n >= 2 && rsp[0] == 0x58)
        {
            const uint8_t count = rsp[1];
            for (uint8_t i = 0; i < count && (size_t)(2 + i * 3 + 2) < n + 1; i++)
            {
                const uint8_t hi = rsp[2 + i * 3];
                const uint8_t lo = rsp[3 + i * 3];
                const uint8_t st = (size_t)(4 + i * 3) < n ? rsp[4 + i * 3] : 0;
                static const char letter[4] = {'P', 'C', 'B', 'U'};
                char code[12];
                snprintf(code, sizeof(code), "%c%X%X%02X", letter[hi >> 6], (hi >> 4) & 0x03, hi & 0x0F, lo);
                char detail[64];
                // V11.00.13 (dtc_check_ford_lr): Kuga status bits 0x20 stored, 0x40 active now, 0x10 not tested yet, 0x80 lamp
                snprintf(detail, sizeof(detail), "status %02X%s%s%s%s", st, (st & 0x40) ? ", active" : "", (st & 0x20) ? ", stored" : "",
                         (st & 0x10) ? ", not tested yet" : "", (st & 0x80) ? ", warning lamp" : "");
                dtcAdd(code, detail);
            }
            ok = true;
        }
        else
            snprintf(dtcMessage, sizeof(dtcMessage), "Unexpected reply from the module");
    }
    else
    {
        const uint8_t req[3] = {0x14, 0xFF, 0x00};
        const int rc = dtcIsoTp(req, 3, rsp, sizeof(rsp), n, 1500);
        if (rc < 0)
            snprintf(dtcMessage, sizeof(dtcMessage), "No answer from the module (0x%03lX)", (unsigned long)udsHaldexReqId);
        else if (n >= 1 && rsp[0] == 0x54)
            ok = true;
        else if (n >= 3 && rsp[0] == 0x7F)
            snprintf(dtcMessage, sizeof(dtcMessage), "Module refused the clear (NRC 0x%02X)", rsp[2]);
        else
            snprintf(dtcMessage, sizeof(dtcMessage), "Unexpected reply from the module");
    }
    dtcTapEnd();
    return ok;
}

// One 22 HH LL read. 1 = value in out, 0 = negative response (DID not in this firmware),
// -1 = no answer, -2 = channel busy (another request in flight - not the module's fault).
static int fordReadDid(uint16_t did, bool oneByte, int32_t &out)
{
    if (!dtcTapBegin(udsHaldexRespId)) return -2;
    static uint8_t rsp[16];
    size_t n = 0;
    const uint8_t req[3] = {0x22, (uint8_t)(did >> 8), (uint8_t)(did & 0xFF)};
    const int rc = dtcIsoTp(req, sizeof(req), rsp, sizeof(rsp), n, 250);
    dtcTapEnd();
    if (rc < 0) return -1;
    if (n >= 2 && rsp[0] == 0x7F && rsp[1] == 0x22) return 0;
    if (n >= 4 && rsp[0] == 0x62 && rsp[1] == (uint8_t)(did >> 8) && rsp[2] == (uint8_t)(did & 0xFF))
    {
        if (oneByte)
        {
            out = (int8_t)rsp[3];
            return 1;
        }
        if (n >= 5)
        {
            out = (int32_t)(((uint16_t)rsp[3] << 8) | rsp[4]);
            return 1;
        }
    }
    return -1;
}

static void fordDiagStore(uint8_t field, int32_t raw)
{
    const bool v8V41 = (fordDiagVariant == 1);
    switch (field)
    {
    case FORD_DIAG_SUPPLY:
        fordSupplyV = (float)raw / 1000.0f; // 0x0042 mV [REA #72: E430 x 24]
        break;
    case FORD_DIAG_TEMP:
        fordOilTemp = v8V41 ? (float)(int16_t)(uint16_t)raw / 10.0f : (float)raw; // 8V41 0x1943 0.1 C [REA #73]; 9V4N 0x19BA s8 C [REA #62, INF]
        // the dashboard's Haldex temperature tile too; below -50 C = open sensor
        receivedHaldexTempC = fordOilTemp < -50.0f ? -128 : (int16_t)lroundf(fordOilTemp);
        break;
    case FORD_DIAG_PMEAS:
        fordPressureRaw = (uint16_t)raw;
        fordPressureBar = (float)raw * 0.01953f; // 8V41 only - provisional (see above) [REA #6/#45: no unit in the code - assumption; 9V4N raw = valve current #63]
        break;
    case FORD_DIAG_PCMD:
        fordSetpointRaw = (uint16_t)raw;
        fordSetpointBar = (float)raw / 1000.0f; // 8V41 only - provisional [REA #43/FI-8: 0x1947 = valve command in F1058 units (0x1944 x 19.53), not 0.1 kPa; /1000 = same assumed scale as 0x1944 x 0.01953]
        break;
    case FORD_DIAG_VALVE:
        fordValveCurrentA = (float)raw / 1000.0f; // 0x1945 on 8V41 and 9V4N (same ADC ch 11) [REA #46/#63: measured coil current; mA = INF]
        break;
    case FORD_DIAG_PUMP:
        fordPumpCurrentA = (float)raw / 1000.0f; // 0x1946 [REA #85: G(duty) x ADC >> 5; mA = INF]
        break;
    default:
        return;
    }
    fordDiagValid |= field;
}

void fordDiagPoll()
{
    const bool allowed = liveDiagEnabled && hasCANHaldex && haldexGeneration == GEN_FORD_KUGA &&
                         !externalDiagActive() && !analyzerMode && !analyzerSerial &&
                         (udsManualLastMs == 0 || millis() - udsManualLastMs > 15000);
    if (!allowed)
    {
        if (fordDiagLastGoodMs != 0 && haldexGeneration == GEN_FORD_KUGA)
        {
            receivedHaldexTempC = -128; // stopped reading: show "--", not an old value
        }
        if (fordDiagConnected || fordDiagValid) fordDiagClear();
        return;
    }
    const uint32_t gap = fordDiagConnected ? 250 : 2000;
    if (millis() - fordDiagLastPollMs < gap) return;
    fordDiagLastPollMs = millis();
    udsApplyDefaultIds(); // 0x761 / 0x769 unless pinned in the serial lab

    int32_t raw = 0;
    if (fordDiagVariant == 0)
    {
        // Identify the firmware by its DID set: 0x1943 exists only in 8V41, 0x19BA only in 9V4N.
        int r = fordReadDid(0x1943, false, raw);
        if (r == 1)
        {
            fordDiagVariant = 1;
            fordDiagStore(FORD_DIAG_TEMP, raw);
        }
        else if (r == 0)
        {
            r = fordReadDid(0x19BA, true, raw);
            if (r == 1)
            {
                fordDiagVariant = 2;
                fordDiagStore(FORD_DIAG_TEMP, raw);
            }
            else if (r == 0)
            {
                fordDiagVariant = 3; // neither: not identified - poll the 9V4N set, its DIDs answer or NRC on their own (V12.00.5: 3, not 2, so no variant warning)
            }
        }
        if (r >= 0)
        {
            fordDiagConnected = true;
            fordDiagLastGoodMs = millis();
            fordDiagMisses = 0;
            fordDiagIdx = 0;
        }
        return;
    }

    const FordDid *set = (fordDiagVariant == 1) ? kFord8V41 : kFord9V4N;
    const uint8_t count = (fordDiagVariant == 1) ? (uint8_t)(sizeof(kFord8V41) / sizeof(kFord8V41[0]))
                                                 : (uint8_t)(sizeof(kFord9V4N) / sizeof(kFord9V4N[0]));
    if (fordDiagIdx >= count) fordDiagIdx = 0;
    const FordDid &d = set[fordDiagIdx];
    const int r = fordReadDid(d.did, d.oneByte, raw);
    if (r == -2) return; // busy - same DID next time
    fordDiagIdx = (uint8_t)((fordDiagIdx + 1) % count);
    if (r == 1)
    {
        fordDiagStore(d.field, raw);
    }
    else if (r == 0)
    {
        fordDiagValid &= (uint8_t)~d.field; // this firmware hasn't got it
    }
    if (r >= 0)
    {
        fordDiagLastGoodMs = millis();
        fordDiagMisses = 0;
    }
    else if (++fordDiagMisses >= 6)
    {
        // a whole cycle without an answer: module off / unplugged - show "--" and re-identify later
        receivedHaldexTempC = -128;
        fordDiagClear();
    }
}
