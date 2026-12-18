// Tester streams the VAG units send on CAN only when asked (V12.00.1 Gen1, V12.00.2 Gen2).
// Shared declarations of the diagnostics files: CAN/Diag/DiagShared.h. CAN IDs: CAN/CANID.h.
// All of it runs only with Live Diagnostics on, like the KWP / UDS reads. Stream frames are replies to us:
// kept off Bus 0 (testerStreamRx returns true).
//
// ---- Gen1 02D (V12.00.1) ----
// The 02D sends only 0x2C0 (2 bytes) to the car: no temperature. While 0x6C0 arrives with byte 0 bit 0 set (fresh
// within 50 of its control cycles) it streams 0x6C1-0x6C4 every cycle. 0x6C1 bytes 4-5 = F696, the oil temperature
// in whole degC (NTC table - 100), the value the 02D compares with 100 for its own valve cut-off.
// [REA g1_02d: stream gate FUN_010186 0x101A0 (b0.0) + 0x101AC (0x6C0 present, E1F4.7); 0x6C1 buffer E032,
//  data from E036 (as 0x2C0 E02C -> E030, 0x6C2 E0A0 -> E0A4); temp word E03A = b4-5, at 0x135A2 / 0x136C6;
//  F696 = table 0x6E0E(NTC ADC) + trim - 100 at 0x15E7E] [not bench-checked yet]
// SAFETY: 0x6C0 byte 0 bits 1/2/3 are the 02D's valve / direct-valve / pump overrides [REA gates 0x13568 /
// 0x11FEA / 0x11FB0]. We send 01 00 00 00 00 00 00 00 only.
//
// ---- Gen2 7H0 / 1K0 (V12.00.2) ----
// The unit has five engineering frames 0x6C9-0x6CD, blocked at power-up by a TX mask (D07E bit 0). KWP routine
// 31 BA 00 0A (session 10 84, which needs the level-3 login) clears it if 0x6C8 byte 0 bit 0 is set at that moment;
// the frames then go out every cycle, like 0x2C0, until power-off (or 31 BA 00 0B). RAM only, nothing stored.
// The KWP task (KWP_TP20.cpp gen2StreamStart) runs the routine; this file sends 0x6C8 = 01 00 00 00 00 00 00 while
// it does (gen2InfoCtrlArm) and decodes the frames.
// [REA 7h0: gate 0x22A60 (sub 0xBA, signal 0x5C62 = 0x6C8 b0.0) -> 0x1ADC8(0xFE); TX mask test 0x1A51C;
//  builder FUN_035408 0x35512-0x3594C. 0x6C8 b0.0 -> E472.11, which nothing reads (decode 0x2EEEC).]
// [REA 1k0: same routine (handler 0x20B8E, signal 0x5C5A); 0x6C8 b0.0 -> E3B2.11 (decode 0x2D3C2), no reader -
//  every E3B2 read uses bits 0-9 / 12-15. Frame IDs not re-traced on the 1K0: INFERRED the same 0x6C9-0x6CD.]
// SAFETY: 0x6C8 byte 0 bits 1-5 are live pump / valve / set-point overrides (7H0 FUN_02FA92). We send 01 only.
// [not bench-checked yet]

#include "CAN/Diag/DiagShared.h"

static bool testerStreamAllowed(uint8_t gen)
{
    return haldexGeneration == gen && liveDiagEnabled && hasCANHaldex && !analyzerMode && !analyzerSerial;
}

// ---------------------------------------------------------------- Gen1

static const uint32_t GEN1_STREAM_PERIOD_MS = 100; // well inside the 02D's 50-cycle presence window
static const uint32_t GEN1_STREAM_STALE_MS = 2000; // no 0x6C1 for this long -> "--"
static uint32_t gen1LastTxMs = 0;
static volatile uint32_t gen1LastGoodMs = 0;

static void gen1Poll()
{
    if (!testerStreamAllowed(1))
    {
        gen1LastGoodMs = 0;
        receivedHaldexTempC = -128; // not reading: show "--"
        return;
    }
    const uint32_t now = millis();
    if (gen1LastGoodMs != 0 && now - gen1LastGoodMs > GEN1_STREAM_STALE_MS)
    {
        gen1LastGoodMs = 0;
        receivedHaldexTempC = -128; // stream stopped (unit off / asleep): no stale value
    }
    if (now - gen1LastTxMs < GEN1_STREAM_PERIOD_MS)
        return;
    gen1LastTxMs = now;
    twai_message_t m{};
    m.identifier = GEN1_TESTER_REQ_ID;
    m.extd = 0;
    m.data_length_code = 8;
    m.data[0] = 0x01; // bit 0 = stream on. Bits 1-3 (overrides) must stay 0 - see the header comment.
    canTransmit(CAN_BUS_1, &m);
}

static bool gen1Rx(const twai_message_t &m)
{
    if (m.identifier < GEN1_TESTER_STREAM1_ID || m.identifier > GEN1_TESTER_STREAM4_ID || !testerStreamAllowed(1))
        return false; // not ours: forward as usual
    if (m.identifier == GEN1_TESTER_STREAM1_ID && m.data_length_code >= 8)
    {
        const int16_t t = (int16_t)(uint16_t)(m.data[4] | (m.data[5] << 8)); // b4-5 = F696, s16 little-endian
        if (t >= -60 && t <= 200)
        {
            receivedHaldexTempC = t;
            gen1LastGoodMs = millis();
        }
        else
        {
            receivedHaldexTempC = -128; // out of any real oil range: sensor fault / not ready
        }
    }
    return true; // a reply to our 0x6C0: the car never asked for it
}

// ---------------------------------------------------------------- Gen2

static const uint32_t GEN2_INFOCTRL_PERIOD_MS = 20; // 0x6C8 rate while a start is armed (the C6's usual 20 ms)
static const uint32_t GEN2_STREAM_STALE_MS = 1000;  // 0x6C9 comes every unit cycle (~20 ms): 1 s = stopped
static volatile uint32_t gen2InfoArmUntilMs = 0;    // 0 = not armed
static uint32_t gen2InfoLastTxMs = 0;
static volatile uint32_t gen2LastGoodMs = 0;

void gen2InfoCtrlArm(uint32_t ms)
{
    const uint32_t until = millis() + ms;
    gen2InfoArmUntilMs = until ? until : 1;
}

void gen2InfoCtrlDisarm()
{
    gen2InfoArmUntilMs = 0;
}

bool gen2StreamRunning()
{
    const uint32_t last = gen2LastGoodMs;
    return last != 0 && millis() - last <= GEN2_STREAM_STALE_MS;
}

void testerStreamTick()
{
    const uint32_t until = gen2InfoArmUntilMs;
    if (until == 0)
        return;
    const uint32_t now = millis();
    if ((int32_t)(now - until) >= 0 || !testerStreamAllowed(2))
    {
        gen2InfoArmUntilMs = 0; // self-expires: never left running by a stuck start
        return;
    }
    if (now - gen2InfoLastTxMs < GEN2_INFOCTRL_PERIOD_MS)
        return;
    gen2InfoLastTxMs = now;
    twai_message_t m{};
    m.identifier = GEN2_INFOCTRL_ID;
    m.extd = 0;
    m.data_length_code = 7; // DLC 7 as the unit's decoder reads it (bytes 0-6)
    m.data[0] = 0x01;       // bit 0 = info control. Bits 1-5 = pump / valve / set-point overrides: NEVER set.
    canTransmitTimeout(CAN_BUS_1, &m, 0);
}

static void gen2ClearValues()
{
    hdxStreamOn = false;
    hdxStreamOilTemp = hdxStreamPressure = 0.0f;
    hdxStreamPumpmA = 0;
    hdxStreamValveCmd = hdxStreamSetpoint = 0;
    hdxStreamPumpOn = false;
    hdxStreamClutchReq = hdxStreamClutchTarget = hdxStreamClutchMeas = 0;
}

static void gen2Poll()
{
    if (!testerStreamAllowed(2))
    {
        if (gen2LastGoodMs != 0 || hdxStreamOn)
        {
            gen2LastGoodMs = 0;
            gen2ClearValues();
            if (haldexGeneration == 2)
                receivedHaldexTempC = -128;
        }
        if (haldexGeneration != 2)
            hdxStreamStartFails = 0; // a new try when gen 2 comes back
        return;
    }
    if (gen2LastGoodMs != 0 && !gen2StreamRunning())
    {
        gen2LastGoodMs = 0; // unit powered off / asleep: the KWP task starts it again
        gen2ClearValues();
        receivedHaldexTempC = -128;
    }
}

static inline uint16_t le16(const uint8_t *d, uint8_t i) { return (uint16_t)(d[i] | (d[i + 1] << 8)); }

static bool gen2Rx(const twai_message_t &m)
{
    if (m.identifier < GEN2_STREAM_6C9_ID || m.identifier > GEN2_STREAM_6CD_ID || !testerStreamAllowed(2) ||
        m.data_length_code < 8)
        return false;
    const uint8_t *d = m.data;
    switch (m.identifier)
    {
    case GEN2_STREAM_6C9_ID:
    {
        hdxStreamValveCmd = (int16_t)le16(d, 0);  // E31C valve command [REA 7h0 builder FUN_035408]
        hdxStreamSetpoint = (int16_t)le16(d, 2);  // E404 commanded set-point (diag 32.2 source)
        const int16_t t10 = (int16_t)le16(d, 4);  // E32A = D76C oil temperature, 0.1 degC (diag 02.1 = D76C / 10)
        hdxStreamPumpmA = le16(d, 6);             // E26C pump motor current, mA (diag 32.3 source E010 >> 4)
        if (t10 >= -600 && t10 <= 2000)
        {
            hdxStreamOilTemp = t10 / 10.0f;
            receivedHaldexTempC = (int16_t)((t10 + (t10 >= 0 ? 5 : -5)) / 10); // whole degC for the tile
        }
        else
        {
            receivedHaldexTempC = -128; // sensor fault / not ready
        }
        hdxStreamOn = true;
        gen2LastGoodMs = millis() ? millis() : 1;
        break;
    }
    case GEN2_STREAM_6CA_ID:
        hdxStreamPressure = le16(d, 0) / 10.0f; // E2C4 = sensor mbar x 0x200 / 10000 -> ~0.1 bar [unit INFERRED]
        break;
    case GEN2_STREAM_6CB_ID:
        hdxStreamPumpOn = (d[0] & 0x01) != 0;   // E47C.2 pump enable
        break;
    case GEN2_STREAM_6CD_ID:
        hdxStreamClutchReq = le16(d, 0);        // E3F6 final clutch request
        hdxStreamClutchTarget = le16(d, 2);     // E284 clutch target
        hdxStreamClutchMeas = le16(d, 6);       // E410 measured (0x2C0 b1 = E410 x 0x440 / 0x1000 - 3.8 bar offset)
        break;
    default: // 0x6CC page mux: not decoded (raw in the analyzer)
        break;
    }
    return true;
}

// ---------------------------------------------------------------- shared

void testerStreamPoll()
{
    if (haldexGeneration == 1)
        gen1Poll();
    else
        gen1LastGoodMs = 0;
    gen2Poll();
}

bool testerStreamRx(const twai_message_t &m)
{
    if (m.extd)
        return false;
    if (haldexGeneration == 1)
        return gen1Rx(m);
    if (haldexGeneration == 2)
        return gen2Rx(m);
    return false;
}
