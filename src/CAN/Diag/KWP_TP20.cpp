// VW KWP2000 over TP2.0 (PQ Gen2 / Gen4): channel setup, the Gen2 login, the measuring-block poller
// (kwpTp20Task) and the KWP fault-code read / clear.
// Shared declarations of the diagnostics files: CAN/Diag/DiagShared.h. CAN IDs: CAN/CANID.h.

#include "CAN/Diag/DiagShared.h"

// ---- Statics -------------------------------------------------------------------

static bool gen2LoginLoaded = false;
static bool tp20KLine = false;           // V12.00.5: the open channel is the 7H0's short channel (K-line KWP inside)
static uint32_t gen2LoginBlockedMs = 0;  // millis() of the last 7F 27 36 / 37, 0 = none

// ---- KWP2000-over-VW-TP2.0 diagnostics — Gen2 / Gen4 (PQ) Haldex ----

// A 16-bit CAN id is carried in the setup frame as [low8][ (id>>8)&0x0F | valid-flag ],
// where bit 4 (0x10) of the prefix means "invalid / not specified".
static void tp20EncodeId(uint32_t id, bool valid, uint8_t &low, uint8_t &prefix)
{
    low = (uint8_t)(id & 0xFF);
    prefix = (uint8_t)((id >> 8) & 0x0F);
    if (!valid) prefix |= 0x10;
}

static uint32_t tp20DecodeId(uint8_t low, uint8_t prefix, bool &valid)
{
    valid = (prefix & 0xF0) == 0;
    return (((uint32_t)(prefix & 0x0F)) << 8) | low;
}

static bool tp20SendRaw(uint32_t canId, const uint8_t *data, uint8_t len)
{
    if (externalOwnsTp20()) return false; // VCDS / ODIS has the channel now (V12.00.8)
    if (len == 0 || len > 8) return false;
    twai_message_t msg{};
    msg.identifier = canId;
    msg.extd = 0;
    msg.rtr = 0;
    msg.data_length_code = len;
    memcpy(msg.data, data, len);
    return canTransmit(CAN_BUS_1, &msg);
}

// Receive the next TP2.0 frame matching expectedId, waiting until the absolute
// deadline (millis timebase). Returns false on timeout.
static bool tp20RecvId(uint32_t expectedId, twai_message_t &out, uint32_t deadlineMs)
{
    while ((int32_t)(deadlineMs - millis()) > 0)
    {
        uint32_t remaining = deadlineMs - millis();
        twai_message_t f{};
        if (xQueueReceive(tp20RxQueue, &f, pdMS_TO_TICKS(remaining < 20 ? (remaining ? remaining : 1) : 20)) != pdTRUE)
            continue;
        if (!f.extd && (f.identifier & 0x1FFFFFFF) == expectedId)
        {
            out = f;
            return true;
        }
    }
    return false;
}

static bool tp20SendAck(uint32_t testerTxId, uint8_t recvSeq)
{
    const uint8_t ack = (uint8_t)(0xB0 | ((recvSeq + 1) & 0x0F));
    return tp20SendRaw(testerTxId, &ack, 1);
}

static void tp20Disconnect(uint32_t testerTxId)
{
    if (testerTxId != 0)
    {
        const uint8_t disc = 0xA8; // channel disconnect
        tp20SendRaw(testerTxId, &disc, 1);
    }
    kwpTp20EcuTxId = 0;
    tp20KLine = false;
}

// VW/VAG KWP2000 measuring-block scaling. Each measured value is a 3-byte
// group [formula][a][b]; the formula index selects the conversion. Only the
// formulas the Gen4 ST10 Haldex (0BR / 0BS / 2K0 / 0AY907554C) serves for the
// polled groups are implemented; unknown formulas fall back to raw b. Confirmed
// against VCDS-displayed values and the unit's own group table (0BR sw3016 @0x269A2,
// leaf_trace/diag_gen4_0br.md):
//   0x06: 0.001*a*b      V   (voltage)      0x0E: 0.005*a*b       bar (pressure; the unit always sends b = 200)
//   0x18: 0.001*a*b      A   (current)      0x1A: b - a           °C  (temperature)
//   0x21: 0.01*a*b       %   (duty)         0x5E: 0.1*a*(b-128)   Nm  (torque)
//   0x02: 0.002*a*b      %   (Gen2 valve duty, group 0x33 - after the level-3 login; Gen4 G0C pedal)
//   0x01: 0.2*a*b        rpm (Gen4 G0B slip, G0C engine)   0x07: 0.01*a*b   km/h (Gen4 G0B / G0C speed)
//   0x10: b bits, 0x30: a*256+b plain number (Gen4 G05, decoded in tp20DecodeGen4) - V12.00.2
// Gen2 (7H0 / 1K0) also uses 0x25 = text code a*256+b (switch states / CAN status - decoded
// from b in tp20DecodeGen2, never through here). leaf_trace/diag_gen2_7h0.md.
static float vagScale(uint8_t formula, uint8_t a, uint8_t b)
{
    switch (formula)
    {
    case 0x06: return 0.001f * a * b;                    // supply voltage: a=100,b=2 -> 0.2 V
    case 0x0E: return 0.005f * a * b;                    // pressure:       a=27,b=200 -> 27 bar (standard VAG 0x0E)
    case 0x18: return 0.001f * a * b;                    // valve current:  a=10,b=191 -> 1.910 A
    case 0x1A: return (float)((int)b - (int)a);          // temperature:    a=0,b=24  -> 24 °C
    case 0x21: return 0.01f * a * b;                     // clutch duty:    a=100,b=40 -> 40 %
    case 0x02: return 0.002f * a * b;                    // duty (Gen2):    a=200,b=100 -> 40 %
    case 0x5E: return 0.1f * a * ((int)b - 128);         // est. torque:    a=160,b=255 -> 2032 Nm
    case 0x01: return 0.2f * a * b;                      // rpm:            a=2,b=50 -> 20 rpm (V12.00.2)
    case 0x07: return 0.01f * a * b;                     // speed:          a=v,b=100 -> v km/h (V12.00.2)
    default:   return (float)b;                          // unknown formula - raw high byte
    }
}

// Gen2 SecurityAccess level 3 (V11.00.10, leaf_trace/diag_gen2_7h0.md §6): 27 03 -> 67 03 + 4-byte
// [REA audit_gen2_7h0 #84/#85/F11: confirmed exactly; sendKey without a fresh 67 03 -> 7F 27 12]
// [11.00.17: the audit checked these BYTES against the unit, not that kwpTp20Transact could SEND them -
//  it refused > 5 bytes until 11.00.17, so 27 04 never left. Check the transport, not just the message.]
// seed (BE), 27 04 + key (BE) -> 67 04 34. key = seed + 0x762B, fixed in 7H0 and 1K0 code (checked
// against a real seed/key pair in a 1K0 EEPROM dump) - no login code. It unlocks measuring groups
// 0x32-0x37 (pump current, valve duty / current) for as long as the TP2.0 channel stays open.
// The unit allows 3 wrong keys, then LOCKS ALL LEVELS and stores the lockout in EEPROM (it survives
// a power cycle; 7F 27 37 = delay running, ~10 min, every request restarts it). So: one key per
// channel, and after a single wrong key we NEVER try again - the refusal (NRC, seed, key) is SAVED
// in our settings (Preferences "g2LoginNrc" / "g2LoginSeed" / "g2LoginKey") so it survives reboots
// and is shown as a warning on the Gen2 live-data card, until someone presses "Allow one more try"
// (POST /api/kwp/gen2login/reset -> gen2LoginReset). On 36 / 37 we wait 15 min before asking again.
static uint32_t gen2Key(uint32_t seed) { return seed + 0x0000762BUL; }

static void gen2LoginLoad()
{
    if (gen2LoginLoaded) return;
    gen2LoginLoaded = true;
    kwpGen2LoginNrc = pref.getUChar("g2LoginNrc", 0);
    kwpGen2LoginSeed = pref.getUInt("g2LoginSeed", 0);
    kwpGen2LoginKey = pref.getUInt("g2LoginKey", 0);
}

static void gen2LoginRefused(uint8_t nrc, uint32_t seed, uint32_t key)
{
    kwpGen2LoginSeed = seed;
    kwpGen2LoginKey = key;
    kwpGen2LoginNrc = nrc; // last: the API reads this as "refusal recorded"
    pref.putUInt("g2LoginSeed", seed);
    pref.putUInt("g2LoginKey", key);
    pref.putUChar("g2LoginNrc", nrc);
}

static void tp20ClearValues()
{
    kwpOilTemp = kwpPlateTemp = kwpSupplyVoltage = 0.0f;
    kwpOilPressure = kwpEstTorque = kwpClutchDuty = kwpClutchValveCurrent = 0.0f;
    kwpPumpDuty = kwpPumpCurrent = 0.0f;
    kwpBrakeSwitch = -1;
    kwpCanStatus = kwpCanStatusValid = 0;
    kwpG4Status = kwpG4VehicleState = kwpG4FaultLevel = -1;
    kwpVehicleSpeed = kwpSlipRpm = kwpEngineRpm = kwpPedalPct = 0.0f;
}

// ===========================================================================
// KWP2000-over-VW-TP2.0 diagnostics — Gen2 / Gen4 (PQ) Haldex
// ===========================================================================
// The PQ-platform Haldex (AWD) controller is diagnosed with KWP2000 tunnelled
// over VW TP2.0, not raw UDS/ISO-TP. Sequence:
//   1. Broadcast a TP2.0 channel-setup (0xC0) to KWP_TP20_SETUP_TX_ID (0x200)
//      targeting logical address KWP_TP20_HALDEX_ADDR (0x0A). The ECU answers
//      on KWP_TP20_SETUP_RX_ID (0x20A) with 0xD0 and the negotiated data IDs
//      (confirmed 1K0 Gen2 capture: tester TX 0x764, ECU TX 0x300).
//   2. Negotiate channel timing parameters (0xA0 / 0xA1).
//   3. Open a KWP session: StartDiagnosticSession 0x10 0x89.
//   4. Poll measuring blocks: ReadDataByLocalIdentifier 0x21, group N.
//
// This build performs a RAW capture only: each group's response bytes
// (formula-id + a/b per value) are dumped into kwpTp20RawDump so real scaling
// — especially temperatures — can be confirmed from a bench unit before it is
// hard-coded. All frames go on Bus 1 (Haldex) and are routed here by
// parseCANHdx via tp20RxQueue.
// ===========================================================================

// Open the TP2.0 channel and negotiate timing. On success testerTxId/ecuTxId
// hold the data-channel IDs and kwpTp20EcuTxId is set so RX routing is live.
static bool tp20OpenChannelStd(uint32_t &testerTxId, uint32_t &ecuTxId, uint32_t timeoutMs)
{
    xQueueReset(tp20RxQueue);
    kwpTp20EcuTxId = 0;
    tp20KLine = false;

    uint8_t rxLow, rxPre, txLow, txPre;
    tp20EncodeId(0, false, rxLow, rxPre);                    // let the ECU assign the tester->ECU id
    tp20EncodeId(KWP_TP20_TESTER_RX_ID, true, txLow, txPre); // ask the ECU to transmit on 0x300

    const uint8_t setup[7] = {
        KWP_TP20_HALDEX_ADDR, 0xC0, rxLow, rxPre, txLow, txPre, 0x01 /* application = KWP2000 */
    };
    if (!tp20SendRaw(KWP_TP20_SETUP_TX_ID, setup, sizeof(setup))) return false;

    twai_message_t resp{};
    if (!tp20RecvId(KWP_TP20_SETUP_RX_ID, resp, millis() + timeoutMs)) return false;
    if (resp.data_length_code < 7 || resp.data[1] != 0xD0) return false; // 0xD0 = setup positive

    bool ecuValid = false, testerValid = false;
    ecuTxId    = tp20DecodeId(resp.data[2], resp.data[3], ecuValid);
    testerTxId = tp20DecodeId(resp.data[4], resp.data[5], testerValid);
    if (!ecuValid || !testerValid || ecuTxId == 0 || testerTxId == 0) return false;
    kwpTp20EcuTxId = ecuTxId; // enable RX routing for the negotiated data channel

    // Channel timing parameters (0xA0 request / 0xA1 response). Byte values from
    // confirmed VW captures: 0F 8A FF 32 FF.
    const uint8_t params[6] = {0xA0, 0x0F, 0x8A, 0xFF, 0x32, 0xFF};
    if (!tp20SendRaw(testerTxId, params, sizeof(params))) return false;
    twai_message_t pr{};
    if (!tp20RecvId(ecuTxId, pr, millis() + 500)) return false;
    if (pr.data_length_code < 1 || (pr.data[0] & 0xF0) != 0xA0) return false; // 0xA1 = param ack

    return true;
}

// ---- V12.00.5: Gen2 7H0 short channel with K-line KWP2000 inside (RE re_gen2_7h0 15 §5, C6_HANDOFF C5) ----
// The 7H0 accepts the 7-byte setup but never answers it (its transmitter has no caller). Its own path:
//   setup   0x200 "0A C0 40" (3 bytes)       -> 0x20A "00 D0 AA": tester sends on 0x740, the unit on 0x7AA
//   timing  "A0 0F 8A FF 32 FF"              -> "A1 0F 94 82 81 F4"
//   data    TP frames (2x = more, 1x = last + ACK wanted) carrying K-line bytes, NO 2-byte length prefix;
//           the unit's receive sequence restarts at 0 after each of its responses, so ours does too
//   init    "A2" -> "55 6B 8F" (5-baud init emulation), then "70" -> "5D"
//   KWP     [0x80 | n][1C][F1][data n][sum8]  ->  [0x80 | n][F1][1C][data][sum8], or 0x80 + a separate length byte
// Emulated end to end on the 7H0 image incl. the level-3 login (key = seed + 0x762B -> 67 04 34). Not yet on a unit.

// Send one raw K-line payload as TP frames (no length prefix).
static bool tp20KLineSend(uint32_t testerTxId, const uint8_t *msg, uint8_t len, uint8_t &txSeq)
{
    uint8_t sent = 0;
    while (sent < len)
    {
        uint8_t frame[8];
        uint8_t chunk = (uint8_t)(len - sent);
        if (chunk > 7) chunk = 7;
        memcpy(&frame[1], msg + sent, chunk);
        sent = (uint8_t)(sent + chunk);
        const bool last = (sent >= len);
        frame[0] = (uint8_t)((last ? 0x10 : 0x20) | (txSeq & 0x0F));
        if (!tp20SendRaw(testerTxId, frame, (uint8_t)(chunk + 1))) return false;
        txSeq = (uint8_t)((txSeq + 1) & 0x0F);
        if (!last) vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

// Collect one raw K-line response (until the unit's last frame), ACK it and restart our sequence.
// Returns the byte count, 0 on timeout / disconnect.
static uint16_t tp20KLineRecv(uint32_t testerTxId, uint32_t ecuTxId, uint8_t *out, uint16_t cap, uint32_t deadline, uint8_t &txSeq)
{
    uint16_t off = 0;
    while ((int32_t)(deadline - millis()) > 0)
    {
        twai_message_t f{};
        if (!tp20RecvId(ecuTxId, f, deadline)) return 0;
        if (f.data_length_code == 0) continue;
        const uint8_t op = f.data[0] >> 4;
        if (op == 0x0B || op == 0x09) continue; // the unit's ACK of our frames
        if (op > 0x03)
        {
            if (f.data[0] == 0xA8) return 0;    // the unit closed the channel
            continue;                           // other channel management
        }
        for (uint8_t i = 1; i < f.data_length_code && off < cap; i++) out[off++] = f.data[i];
        if (op == 0x00 || op == 0x01)
        {
            (void)tp20SendAck(testerTxId, f.data[0] & 0x0F);
            txSeq = 0; // the 7H0 restarts its receive sequence after each of its responses
            return off;
        }
    }
    return 0;
}

// One KWP request over the 7H0 channel. Same contract as kwpTp20Transact (returns the KWP payload length).
static uint8_t kwpKLineTransact(uint32_t testerTxId, uint32_t ecuTxId, const uint8_t *req, uint8_t reqLen,
                                uint8_t &txSeq, uint8_t *out, uint8_t outCap, uint32_t timeoutMs)
{
    if (reqLen == 0 || reqLen > 63) return 0; // n is 6 bits in the format byte
    uint8_t msg[68];
    msg[0] = (uint8_t)(0x80 | reqLen);
    msg[1] = 0x1C; // target: the Haldex (K-line address)
    msg[2] = 0xF1; // source: tester
    memcpy(&msg[3], req, reqLen);
    uint8_t sum = 0;
    for (uint8_t i = 0; i < 3 + reqLen; i++) sum = (uint8_t)(sum + msg[i]);
    msg[3 + reqLen] = sum;
    if (!tp20KLineSend(testerTxId, msg, (uint8_t)(reqLen + 4), txSeq)) return 0;

    uint32_t deadline = millis() + timeoutMs;
    static uint8_t raw[264];
    while (true)
    {
        const uint16_t rlen = tp20KLineRecv(testerTxId, ecuTxId, raw, sizeof(raw), deadline, txSeq);
        if (rlen < 4) return 0;
        uint16_t n = raw[0] & 0x3F;
        uint16_t h = 3;
        if (n == 0) { n = raw[3]; h = 4; } // format byte 0x80: the length is a separate byte
        if (rlen < h + n + 1 || n == 0 || n > outCap) return 0;
        uint8_t chk = 0;
        for (uint16_t i = 0; i < h + n; i++) chk = (uint8_t)(chk + raw[i]);
        if (chk != raw[h + n])
        {
            DEBUG("KWP 7H0 - bad checksum");
            return 0;
        }
        memcpy(out, &raw[h], n);
        if (n >= 3 && out[0] == 0x7F && out[2] == 0x78) // response pending (the clear does this) - wait for the real one
        {
            deadline = millis() + 5000;
            continue;
        }
        return (uint8_t)n;
    }
}

static bool tp20OpenChannel7H0(uint32_t &testerTxId, uint32_t &ecuTxId, uint32_t timeoutMs)
{
    xQueueReset(tp20RxQueue);
    kwpTp20EcuTxId = 0;
    tp20KLine = false;

    const uint8_t setup[3] = {KWP_TP20_HALDEX_ADDR, 0xC0, KWP_TP20_7H0_CHANNEL};
    if (!tp20SendRaw(KWP_TP20_SETUP_TX_ID, setup, sizeof(setup))) return false;
    twai_message_t resp{};
    if (!tp20RecvId(KWP_TP20_SETUP_RX_ID, resp, millis() + timeoutMs)) return false;
    if (resp.data_length_code < 3 || resp.data[1] != 0xD0) return false; // 00 D0 AA
    testerTxId = KWP_TP20_7H0_DATA_BASE | KWP_TP20_7H0_CHANNEL;           // 0x740
    ecuTxId = KWP_TP20_7H0_DATA_BASE | resp.data[2];                      // 0x7AA
    kwpTp20EcuTxId = ecuTxId;

    const uint8_t params[6] = {0xA0, 0x0F, 0x8A, 0xFF, 0x32, 0xFF};
    if (!tp20SendRaw(testerTxId, params, sizeof(params))) return false;
    twai_message_t pr{};
    if (!tp20RecvId(ecuTxId, pr, millis() + 500)) return false;
    if (pr.data_length_code < 1 || (pr.data[0] & 0xF0) != 0xA0) return false; // A1

    // 5-baud init emulation: A2 -> 55 6B 8F, then the inverted key byte 70 -> 5D
    uint8_t seq = 0;
    uint8_t r[8];
    const uint8_t init1 = 0xA2;
    if (!tp20KLineSend(testerTxId, &init1, 1, seq)) return false;
    uint16_t n = tp20KLineRecv(testerTxId, ecuTxId, r, sizeof(r), millis() + 500, seq);
    if (n < 3 || r[0] != 0x55) return false;
    const uint8_t init2 = (uint8_t)~r[2]; // ~0x8F = 0x70
    if (!tp20KLineSend(testerTxId, &init2, 1, seq)) return false;
    n = tp20KLineRecv(testerTxId, ecuTxId, r, sizeof(r), millis() + 500, seq);
    if (n < 1) return false;

    tp20KLine = true;
    DEBUG("KWP TP2.0 - 7H0 short channel open (0x%03lX / 0x%03lX)", (unsigned long)testerTxId, (unsigned long)ecuTxId);
    return true;
}

// Open the Haldex's diagnostic channel. Gen2: a known 7H0 (0x2C0 DLC 8) goes straight to its short channel;
// otherwise the standard 7-byte setup first and, on no answer, the short one (a 7H0 not identified yet).
static bool tp20OpenChannel(uint32_t &testerTxId, uint32_t &ecuTxId, uint32_t timeoutMs)
{
    if (haldexGeneration == 2 && gen2UnitType == 1)
    {
        if (tp20OpenChannel7H0(testerTxId, ecuTxId, timeoutMs)) return true;
        return tp20OpenChannelStd(testerTxId, ecuTxId, timeoutMs);
    }
    if (tp20OpenChannelStd(testerTxId, ecuTxId, timeoutMs)) return true;
    if (haldexGeneration == 2 && gen2UnitType != 2) // not a known 1K0
    {
        return tp20OpenChannel7H0(testerTxId, ecuTxId, timeoutMs);
    }
    return false;
}

// Send one KWP request telegram and collect the response. Returns the KWP
// payload length (>=1) on success, 0 on failure/timeout. txSeq is the running
// TP2.0 send sequence and is advanced across calls (one step per frame sent).
//
// V11.00.17: a request longer than 5 bytes is split over several frames, the same way the unit
// sends its own long answers (1K0 capture, vehicle-logs/vw-pq/1K0 554A: 21 00 30 .. 22 .. 27 .., then
// 18 .. and the tester ACKs B9):
//   first frame  [0x2|seq][len_hi][len_lo][5 bytes]   0x2 = more frames follow, no ACK wanted
//   middle       [0x2|seq][7 bytes]
//   last frame   [0x1|seq][1..7 bytes]                0x1 = last frame, ACK wanted
// A request of 5 bytes or fewer is one 0x1 frame, exactly as before. Up to 5 + 14 x 7 = 103 bytes =
// 15 frames = the block size both sides agree in A0 / A1 (0x0F), so no ACK is due mid-telegram.
// Until 11.00.17 this function refused anything over 5 bytes, so the Gen2 key "27 04 K3 K2 K1 K0"
// (6 bytes) was never sent: the level-3 login added in V11.00.10 could not work.
static constexpr uint8_t KWP_TP20_MAX_REQUEST = 103;

static uint8_t kwpTp20Transact(uint32_t testerTxId, uint32_t ecuTxId, const uint8_t *req,
                               uint8_t reqLen, uint8_t &txSeq, uint8_t *out, uint8_t outCap,
                               uint32_t timeoutMs)
{
    if (tp20KLine)
    {
        return kwpKLineTransact(testerTxId, ecuTxId, req, reqLen, txSeq, out, outCap, timeoutMs); // V12.00.5: 7H0
    }
    if (reqLen == 0 || reqLen > KWP_TP20_MAX_REQUEST)
    {
        DEBUG("KWP TP2.0 - request of %u bytes not sent (1..%u)", (unsigned)reqLen, (unsigned)KWP_TP20_MAX_REQUEST);
        return 0;
    }

    uint8_t sent = 0;
    while (sent < reqLen)
    {
        uint8_t frame[8];
        uint8_t len = 1;
        if (sent == 0)
        {
            frame[1] = 0x00;   // telegram length, high byte
            frame[2] = reqLen; // telegram length, low byte (first frame only)
            len = 3;
        }
        uint8_t chunk = (uint8_t)(8 - len);
        if (chunk > reqLen - sent) chunk = (uint8_t)(reqLen - sent);
        memcpy(&frame[len], req + sent, chunk);
        len = (uint8_t)(len + chunk);
        sent = (uint8_t)(sent + chunk);

        const bool last = (sent >= reqLen);
        frame[0] = (uint8_t)((last ? 0x10 : 0x20) | (txSeq & 0x0F));
        if (!tp20SendRaw(testerTxId, frame, len)) return 0;
        txSeq = (uint8_t)((txSeq + 1) & 0x0F);
        if (!last) vTaskDelay(pdMS_TO_TICKS(10)); // the unit spaces its own frames ~10 ms (1K0 capture, A1 T3 = 0x4A)
    }

    const uint8_t expectAck = txSeq; // ACK carries the sequence after the last frame sent
    uint32_t deadline = millis() + timeoutMs; // V11.00.13: not const - a "response pending" pushes it out

    // Wait for the ECU ACK (0xBx). The ECU may skip it and start the response
    // telegram directly, so requeue any data frame we see instead.
    while ((int32_t)(deadline - millis()) > 0)
    {
        twai_message_t f{};
        if (!tp20RecvId(ecuTxId, f, deadline)) return 0;
        if (f.data_length_code == 0) continue;
        const uint8_t op = f.data[0] >> 4;
        if (op == 0x0B) { if ((f.data[0] & 0x0F) == expectAck) break; continue; }
        if (op <= 0x03) { (void)xQueueSendToFront(tp20RxQueue, &f, 0); break; }
        // 0x09 (not-ready ACK) / channel mgmt: ignore
    }

    // Collect the response telegram, ACKing frames that request it.
    uint16_t total = 0, off = 0;
    bool haveFirst = false;
    while ((int32_t)(deadline - millis()) > 0)
    {
        twai_message_t f{};
        if (!tp20RecvId(ecuTxId, f, deadline)) return 0;
        if (f.data_length_code == 0) continue;
        const uint8_t op  = f.data[0] >> 4;
        const uint8_t seq = f.data[0] & 0x0F;
        if (op == 0x0B || op == 0x09) continue; // stray ACK
        if (op > 0x03) continue;                // channel management

        if (!haveFirst)
        {
            if (f.data_length_code < 3) return 0;
            total = ((uint16_t)f.data[1] << 8) | f.data[2];
            if (total == 0 || total > outCap) return 0;
            for (uint8_t i = 3; i < f.data_length_code && off < total; i++) out[off++] = f.data[i];
            haveFirst = true;
        }
        else
        {
            for (uint8_t i = 1; i < f.data_length_code && off < total; i++) out[off++] = f.data[i];
        }

        if (op == 0x00 || op == 0x01) (void)tp20SendAck(testerTxId, seq); // ECU is waiting for our ACK

        if (haveFirst && off >= total)
        {
            // V11.00.13 (dtc_check_vag_kwp): the 7H0 answers a clear with 7F 14 78 ("response pending")
            // and only then 54 FF 00 - keep listening for the real answer instead of reporting a refusal.
            if (total >= 3 && out[0] == 0x7F && out[2] == 0x78)
            {
                haveFirst = false;
                off = 0;
                total = 0;
                deadline = millis() + 5000;
                continue;
            }
            return (uint8_t)total;
        }
    }
    return 0;
}

// Decode the Gen4 measuring groups into the named kwp* globals (V11.00.10: checked against
// the 0BR sw3016 firmware, leaf_trace/diag_gen4_0br.md - same layout on 0BS sw4013, 0BR sw3017,
// 2K0 sw5010 and the PQ 0AY907554C, which is a Gen4 KWP unit).
// buf = [61][GG][f a b][f a b]... ; measured value k starts at buf[2 + 3k].
static void tp20DecodeGen4(uint8_t group, const uint8_t *buf, uint8_t n)
{
    auto value = [&](uint8_t k) -> float {
        uint8_t off = (uint8_t)(2 + 3 * k);
        if ((uint16_t)off + 3 > n) return 0.0f;
        return vagScale(buf[off], buf[off + 1], buf[off + 2]);
    };
    switch (group)
    {
    // Per field: [KM -] (KWP measuring groups have no KMatrix signal) + [REA diag_gen4_0br /
    // audit_gen4_0br #] = what the 0BR's group handler puts there (all CONFIRMED in the audit).
    case 0x01: // [REA handler 0x3588E]
        kwpOilTemp       = value(0); // [KM -] [REA #53: f 0x1A, E48A oil temperature SENSOR (ADC ch2 + NTC curve), whole degC]
        kwpPlateTemp     = value(1); // [KM -] [REA #54 UNVERIFIABLE: f 0x1A, plate temperature MODEL FUN_0408cc (oil temp + torque x slip heat) - no sensor]
        kwpSupplyVoltage = value(2); // [KM -] [REA #55: f 0x06, a=100, b=(mV+200)/100 - ADC ch8, unit adds +0.2 V]; field 4 = 0x25 empty
        break;
    case 0x03: // [REA handler 0x35A7E]
        kwpOilPressure        = value(0); // [KM -] [REA #56/#62: f 0x0E, a = F1B0C/195, b = 200 -> whole bar; pressure TARGET
                                          // FUN_040614(F1B08), NOT the sensor: the ch5 sensor is computed but never read]
        kwpEstTorque          = value(1); // [KM -] [REA #41/#57: f 0x5E, F1B08 in 1/16 Nm = COMMANDED min(F1A74, F1AFE), saturates at 2032 Nm]
        kwpClutchDuty         = value(2); // [KM -] [REA #58: f 0x21, a=100, b = E4FC/10 - valve PWM duty (command), clamp 0..90 %]
        kwpClutchValveCurrent = value(3); // [KM -] [REA #59: f 0x18, a=10, b = mA/10 - valve current MEASURED (ADC ch11), 0.01 A steps]
        break;
    case 0x04: // [REA handler 0x35B62] fields 0/1 = pump state text "HI"/"LO" (formula 0x11, not decoded)
        kwpPumpDuty    = value(2);        // [KM -] [REA #60: f 0x21, pump motor PWM duty E5CE (command)]
        kwpPumpCurrent = value(3);        // [KM -] [REA #61/#63: f 0x18, a = 20 (sw3016/4013) or 40 (sw3017/5010), G(duty) x ch10/ch15 current sense; mA INF]
        break;
    // V12.00.2 (vag_hidden_can_data 2026-12-17 §3.5; handler bytes checked on sw3016; same shapes on sw3017 / 4013 / 5010
    // per diag_gen4_0br "Builds compared")
    case 0x05: // [REA handler 0x35C24] 10 FF bits | 30 vehicle state | 30 FUN_03CE7E != 0 | 30 fault level
        if (n >= 2 + 3 * 1)
            kwpG4Status = buf[4];              // [REA 0x35C92-0x35CA0: 10 FF b; b5 = F1AFC over-temperature]
        if (n >= 2 + 3 * 2)
            kwpG4VehicleState = (int16_t)((buf[6] << 8) | buf[7]); // [REA 0x35CA4-0x35CC0: 30 hi lo of FUN_041A3A (F1BCC), 3 = following Bremse_4]
        if (n >= 2 + 3 * 4)
            kwpG4FaultLevel = (int16_t)((buf[12] << 8) | buf[13]); // [REA 0x35CE6-0x35CF4: 30 00 FUN_03FF5E]
        break;
    case 0x0B: // [REA handler 0x35E10] 07 speed | 01 slip |F1BBC| | 51 steering | 0E pressure set-point
        kwpVehicleSpeed = value(0);
        kwpSlipRpm = value(1);
        break;
    case 0x0C: // [REA handler 0x35F0A] 07 speed | 01 engine rpm (Motor_1 b2-3) | 02 Motor_1 b1 | 0E pressure set-point
        kwpVehicleSpeed = value(0);
        kwpEngineRpm = value(1);
        kwpPedalPct = value(2);
        break;
    default:
        break;
    }
}

// Gen2 (7H0 / 1K0907554B, identical handlers) measuring groups, from the unit's own group table
// (7H0 @0x163D8, 1K0 @0x1620A - leaf_trace/diag_gen2_7h0.md, V11.00.10). Session 0x89 serves
// 01 02 03 50 5A 62 7D; the pump / valve current groups 0x32-0x37 need SecurityAccess (27 03/04,
// gen2SecurityLogin) and answer NRC 0x31 without it. The 1K0 capture matches byte for byte.
static void tp20DecodeGen2(uint8_t group, const uint8_t *buf, uint8_t n)
{
    auto field = [&](uint8_t k, uint8_t &f, uint8_t &a, uint8_t &b) -> bool {
        const uint8_t off = (uint8_t)(2 + 3 * k);
        if ((uint16_t)off + 3 > n) return false;
        f = buf[off];
        a = buf[off + 1];
        b = buf[off + 2];
        return true;
    };
    uint8_t f, a, b;
    switch (group)
    {
    case 0x01: // brake-light switch (ADC ch7, text code 00C1 / 00A7), supply voltage (ch8, +0.2 V)
        if (field(0, f, a, b) && f == 0x25) // 01.1 [KM -] [REA audit_gen2_7h0 #79 / diag §3: 25 00 A7 (E4B0, ch7 low = braking) / C1]
            kwpBrakeSwitch = (b == 0xA7) ? 1 : (b == 0xC1 ? 0 : -1);
        if (field(1, f, a, b)) // 01.2 [KM -] [REA audit_gen2_7h0 #79: 06 64 b, b = (D7FA x 24 + 200)/100 -> V = b/10 incl. +0.2 V]
            kwpSupplyVoltage = vagScale(f, a, b);
        break;               // 01.3/01.4 = 25 00 00 empty [REA diag_gen2_7h0 §3]
    case 0x02: // oil / clutch temperature (NTC ch4), MEASURED clutch oil pressure (ch5, 0.5-4.5 V, 1 bar steps)
        if (field(0, f, a, b)) // 02.1 [KM -] [REA diag_gen2_7h0 §3: 1A a b, b - a = D76C/10 degC (NTC ch4)]
            kwpOilTemp = vagScale(f, a, b);
        if (field(1, f, a, b)) // 02.2 [KM -] [REA audit_gen2_7h0 #80: 0E C8 b, b = filtered ch5 pressure E14C:E14E/1000, whole bar]
            kwpOilPressure = vagScale(f, a, b);
        break;               // 02.3/02.4 = empty [REA diag_gen2_7h0 §3]
    case 0x32: // (logged in) oil temp, commanded set-point (model), PUMP MOTOR current (ADC ch11, measured)
               // 32.1 1A temp, 32.2 36 hi lo = FUN_027acc(D7F8) x 1000/1907 set-point - both not decoded [REA audit_gen2_7h0 #81]
        if (field(2, f, a, b)) // 32.3 [KM -] [REA audit_gen2_7h0 #81: 18 0A b, b = (E010>>4)/10 -> A = b/100; "pump" label INF]
            kwpPumpCurrent = vagScale(f, a, b);
        break;
    case 0x33: // (logged in) valve driver HI/LO, VALVE duty (formula 0x02), VALVE current (ch10), pressure
               // 33.1 11 'H''I'/'L''O' (D751 valve driver enable) and 33.4 0E C8 pressure (= 02.2) not decoded [REA audit_gen2_7h0 #82]
        if (field(1, f, a, b)) // 33.2 [KM -] [REA audit_gen2_7h0 #82: 02 C8 b, b = D75A>>2 -> % = 0.4 x b]
            kwpClutchDuty = vagScale(f, a, b);
        if (field(2, f, a, b)) // 33.3 [KM -] [REA audit_gen2_7h0 #82: 18 14 b, b = valve mA/20 -> A = b/50]
            kwpClutchValveCurrent = vagScale(f, a, b);
        break;
    case 0x7D: // CAN status: engine (DTC 01314), ABS (01316), cluster (01317), steering sensor 0x0C2.
               // Formula 0x25, odd b = received OK, even b = no communication.
        for (uint8_t k = 0; k < 4; k++)
        {
            if (!field(k, f, a, b) || f != 0x25) continue; // 7D.1-4 [KM -] [REA audit_gen2_7h0 #83: 25 01 72/73 engine (cond 0x3C), 74/75 ABS (0x3D),
                                                            //  78/79 cluster (0x3F), 7C/7D 0x0C2 present (RX idx 0x13 7H0 / 0x0C 1K0)]
            kwpCanStatusValid |= (uint8_t)(1u << k);
            if (b & 1)
                kwpCanStatus |= (uint8_t)(1u << k);
            else
                kwpCanStatus &= (uint8_t)~(1u << k);
        }
        break;
    default:
        break;
    }
}

void gen2LoginReset()
{
    pref.remove("g2LoginNrc");
    pref.remove("g2LoginSeed");
    pref.remove("g2LoginKey");
    kwpGen2LoginNrc = 0;
    kwpGen2LoginSeed = kwpGen2LoginKey = 0;
    gen2LoginBlockedMs = 0;
    gen2LoginLoaded = true;
}

static bool gen2SecurityLogin(uint32_t testerTxId, uint32_t ecuTxId, uint8_t &seq)
{
    gen2LoginLoad();
    if (kwpGen2LoginNrc != 0) return false; // a key was refused once - never risk the unit's lockout
    if (gen2LoginBlockedMs != 0 && millis() - gen2LoginBlockedMs < 15UL * 60UL * 1000UL) return false;
    uint8_t buf[16];
    const uint8_t reqSeed[] = {0x27, 0x03};
    uint8_t n = kwpTp20Transact(testerTxId, ecuTxId, reqSeed, sizeof(reqSeed), seq, buf, sizeof(buf), 1000);
    if (n >= 3 && buf[0] == 0x7F && buf[1] == 0x27)
    {
        if (buf[2] == 0x36 || buf[2] == 0x37) gen2LoginBlockedMs = millis() ? millis() : 1;
        kwpGen2LoginBlockedNrc = buf[2]; // shown on the card (not saved - the unit's own delay)
        DEBUG("KWP Gen2 - seed refused (NRC %02X)", buf[2]);
        return false;
    }
    kwpGen2LoginBlockedNrc = 0;
    if (n < 6 || buf[0] != 0x67 || buf[1] != 0x03) return false;
    const uint32_t seed = ((uint32_t)buf[2] << 24) | ((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 8) | buf[5];
    if (seed == 0)
    {
        return true; // a zero seed = level already unlocked (KWP convention) - no key needed [REA audit_gen2_7h0 F10: 7H0/1K0 never send it (answer 7F 27 12) - dead path, harmless]
    }
    const uint32_t key = gen2Key(seed);
    // 6 bytes = two TP2.0 frames (kwpTp20Transact splits it; until 11.00.17 it was silently dropped here)
    const uint8_t sendKey[] = {0x27, 0x04, (uint8_t)(key >> 24), (uint8_t)(key >> 16), (uint8_t)(key >> 8), (uint8_t)key};
    n = kwpTp20Transact(testerTxId, ecuTxId, sendKey, sizeof(sendKey), seq, buf, sizeof(buf), 1000);
    if (n == 0)
    {
        DEBUG("KWP Gen2 - no answer to the key (seed %08lX key %08lX)", (unsigned long)seed, (unsigned long)key);
        return false;
    }
    if (n >= 2 && buf[0] == 0x67 && buf[1] == 0x04)
    {
        DEBUG("KWP Gen2 - security level 3 unlocked");
        return true;
    }
    if (n >= 3 && buf[0] == 0x7F && buf[1] == 0x27)
    {
        if (buf[2] == 0x36 || buf[2] == 0x37)
            gen2LoginBlockedMs = millis() ? millis() : 1;
        else
            gen2LoginRefused(buf[2], seed, key); // 0x35 invalidKey (or anything else): stop for good, saved
        DEBUG("KWP Gen2 - key %08lX for seed %08lX refused (NRC %02X)", (unsigned long)key, (unsigned long)seed, buf[2]);
    }
    return false;
}

// Gen2 engineering stream start (V12.00.2; what it is and why it is safe: CAN/Diag/TesterStream.cpp).
// Needs the level-3 login on this channel. 0x6C8 = 01 is sent (gen2InfoCtrlArm) only for the few seconds this
// takes; the unit keeps the frames on until power-off. Success = 0x6C9 actually arriving, not the reply text.
static uint32_t gen2StreamNextTryMs = 0;

static bool gen2StreamWanted()
{
    return haldexGeneration == 2 && !gen2StreamRunning() && hdxStreamStartFails < 3 &&
           (int32_t)(millis() - gen2StreamNextTryMs) >= 0;
}

static bool gen2StreamStart(uint32_t testerTxId, uint32_t ecuTxId, uint8_t &seq)
{
    uint8_t buf[32] = {};
    gen2InfoCtrlArm(4000);           // 0x6C8 = 01 00 00 00 00 00 00 every 20 ms, self-expires
    vTaskDelay(pdMS_TO_TICKS(200));  // present (FDEC.0) before the routine looks at it
    const uint8_t sess[] = {0x10, 0x84}; // [REA 7h0 FUN_01DA7E 0x1DB6A: 0x84 needs D20A == 2 = level 3]
    uint8_t n = kwpTp20Transact(testerTxId, ecuTxId, sess, sizeof(sess), seq, buf, sizeof(buf), 1000);
    bool ok = false;
    if (n >= 1 && buf[0] == 0x50)
    {
        const uint8_t routine[] = {0x31, 0xBA, 0x00, 0x0A}; // [REA 7h0 0x1E02A -> 0x22A60 sub 0xBA; 1k0 0x1D77E -> 0x20B8E]
        n = kwpTp20Transact(testerTxId, ecuTxId, routine, sizeof(routine), seq, buf, sizeof(buf), 1000);
        DEBUG("KWP Gen2 - 31 BA 00 0A -> %u bytes, first %02X", (unsigned)n, n ? buf[0] : 0);
        const uint32_t deadline = millis() + 1500;
        while (!gen2StreamRunning() && (int32_t)(deadline - millis()) > 0)
            vTaskDelay(pdMS_TO_TICKS(50));
        ok = gen2StreamRunning();
    }
    else
    {
        DEBUG("KWP Gen2 - session 0x84 refused (%u bytes, %02X %02X %02X)", (unsigned)n, buf[0], buf[1], buf[2]);
    }
    gen2InfoCtrlDisarm();
    if (ok)
    {
        hdxStreamStartFails = 0;
    }
    else
    {
        hdxStreamStartFails++;
        gen2StreamNextTryMs = millis() + 60000; // one try a minute, three per power-up
    }
    DEBUG("KWP Gen2 - engineering stream %s", ok ? "ON" : "did not start");
    return ok;
}

// ---- Fault codes over KWP2000 / TP2.0 (PQ Gen2 / Gen4) ----
bool dtcRunKwp(uint8_t action)
{
    if (tp20RxQueue == nullptr)
    {
        snprintf(dtcMessage, sizeof(dtcMessage), "TP2.0 not ready");
        return false;
    }
    uint32_t testerTxId = 0, ecuTxId = 0;
    bool opened = tp20OpenChannel(testerTxId, ecuTxId, 1000);
    if (!opened)
    {
        // V11.00.13 (dtc_check_vag_kwp): a channel left open by an earlier tester makes the module ignore the
        // setup silently until it times out - wait ~1 s and try once more before reporting "no answer".
        vTaskDelay(pdMS_TO_TICKS(1000));
        opened = tp20OpenChannel(testerTxId, ecuTxId, 1000);
    }
    if (!opened)
    {
        snprintf(dtcMessage, sizeof(dtcMessage), "No answer from the module (TP2.0 address 0x%02X)", KWP_TP20_HALDEX_ADDR);
        kwpTp20EcuTxId = 0;
        return false;
    }
    uint8_t seq = 0;
    static uint8_t buf[128];
    bool ok = false;
    const uint8_t sess[] = {0x10, 0x89};
    uint8_t n = kwpTp20Transact(testerTxId, ecuTxId, sess, sizeof(sess), seq, buf, sizeof(buf), 1000);
    if (n < 1 || buf[0] != 0x50)
    {
        snprintf(dtcMessage, sizeof(dtcMessage), "Module refused the diagnostic session");
    }
    else if (action == 1)
    {
        const uint8_t req[] = {0x18, 0x02, 0xFF, 0x00}; // ReadDiagnosticTroubleCodesByStatus, all groups
        n = kwpTp20Transact(testerTxId, ecuTxId, req, sizeof(req), seq, buf, sizeof(buf), 2000);
        if (n >= 2 && buf[0] == 0x58)
        {
            // 0x58 <count> then 3 bytes per code: code high, code low, status
            for (uint8_t i = 2; i + 3 <= n; i += 3)
            {
                const uint16_t vag = (uint16_t)((buf[i] << 8) | buf[i + 1]);
                if (vag == 0xFFFF) continue; // "no fault" filler some units send
                char code[14];
                char detail[64];
                snprintf(code, sizeof(code), "%05u", (unsigned)vag);
                // V11.00.13 (dtc_check_vag_kwp): status 0x6n = active now, 0x2n = stored, not active (bit 0x20 is
                // always set) - so "intermittent" only when bit 6 is clear. Low nibble = fault type.
                snprintf(detail, sizeof(detail), "status %02X (type %02u)%s", buf[i + 2], (unsigned)(buf[i + 2] & 0x0F),
                         ((buf[i + 2] & 0x60) == 0x20) ? ", intermittent" : ((buf[i + 2] & 0x40) ? ", active" : ""));
                dtcAdd(code, detail);
            }
            ok = true;
        }
        else if (n >= 3 && buf[0] == 0x7F)
            snprintf(dtcMessage, sizeof(dtcMessage), "Module refused the read (NRC 0x%02X)", buf[2]);
        else
            snprintf(dtcMessage, sizeof(dtcMessage), "No reply to the read");
    }
    else
    {
        const uint8_t req[] = {0x14, 0xFF, 0x00}; // ClearDiagnosticInformation, all groups
        n = kwpTp20Transact(testerTxId, ecuTxId, req, sizeof(req), seq, buf, sizeof(buf), 3000);
        if (n >= 1 && buf[0] == 0x54)
            ok = true;
        else if (n >= 3 && buf[0] == 0x7F)
            snprintf(dtcMessage, sizeof(dtcMessage), "Module refused the clear (NRC 0x%02X)", buf[2]);
        else
            snprintf(dtcMessage, sizeof(dtcMessage), "No reply to the clear");
    }
    tp20Disconnect(testerTxId);
    return ok;
}

void kwpTp20Task(void *arg)
{
    (void)arg;
    // Measuring-block groups differ by generation (confirmed from VCDS captures):
    //   Gen2 (7H0 / 1K0): groups 0x01 (brake switch, supply), 0x02 (oil temp, measured oil
    //               pressure), 0x7D (CAN status); after the level-3 login also 0x32 (pump current)
    //               and 0x33 (valve duty, valve current) - V11.00.10
    //   Gen4 (0BR/0BS/2K0, also 0AY907554C): groups 0x01 (oil temp, plate temp model, voltage),
    //               0x03 (pressure target, torque command, valve duty, valve current),
    //               0x04 (pump state, pump duty, pump current) - V11.00.10
    // Response bytes are dumped raw into kwpTp20RawDump; known Gen4 fields are
    // additionally scaled into the kwp* globals via vagScale().
    static const uint8_t kGroupsGen2[] = {0x01, 0x02, 0x7D};
    static const uint8_t kGroupsGen2Login[] = {0x01, 0x02, 0x7D, 0x32, 0x33}; // after SecurityAccess level 3
    static const uint8_t kGroupsGen4[] = {0x01, 0x03, 0x04, 0x05, 0x0B, 0x0C}; // 05 / 0B / 0C: V12.00.2
    static char lineBuf[8][56];

    tp20RxQueue = xQueueCreate(16, sizeof(twai_message_t));

    while (1)
    {
        if (!liveDiagEnabled || externalDiagActive() || !hasCANHaldex || (haldexGeneration != 2 && haldexGeneration != 4) ||
            analyzerMode || analyzerSerial || dtcBusy) // V11.00.5: dtcBusy = a fault-code read / clear owns the channel
        {
            kwpTp20Connected = false;
            kwpTp20EcuTxId = 0;
            tp20ClearValues();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        uint32_t testerTxId = 0, ecuTxId = 0;
        if (!tp20OpenChannel(testerTxId, ecuTxId, 1000))
        {
            kwpTp20Connected = false;
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        // Open the KWP session (StartDiagnosticSession, VAG development mode 0x89).
        uint8_t seq = 0;
        uint8_t buf[64];
        const uint8_t sess[] = {0x10, 0x89};
        uint8_t n = kwpTp20Transact(testerTxId, ecuTxId, sess, sizeof(sess), seq, buf, sizeof(buf), 1000);
        if (n < 2 || buf[0] != 0x50)
        {
            tp20Disconnect(testerTxId);
            kwpTp20Connected = false;
            vTaskDelay(pdMS_TO_TICKS(1500));
            continue;
        }

        kwpTp20Connected = true;

        // Select the measuring groups for this generation and seed the raw dump.
        const bool isGen4 = (haldexGeneration == 4);
        // Gen2: log in (level 3) for the pump / valve groups 0x32 / 0x33 - V11.00.10.
        kwpGen2LoggedIn = !isGen4 && gen2SecurityLogin(testerTxId, ecuTxId, seq);
        // V12.00.2: switch on the 0x6C9-0x6CD stream (oil temp, pump current, clutch pressure every cycle), then
        // reopen the channel so the groups are read in the usual 0x89 session.
        if (kwpGen2LoggedIn && gen2StreamWanted())
        {
            gen2StreamStart(testerTxId, ecuTxId, seq);
            tp20Disconnect(testerTxId);
            kwpTp20Connected = false;
            kwpGen2LoggedIn = false;
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        const uint8_t *kGroups = isGen4 ? kGroupsGen4 : (kwpGen2LoggedIn ? kGroupsGen2Login : kGroupsGen2);
        const uint8_t kGroupCount = isGen4
            ? (uint8_t)(sizeof(kGroupsGen4) / sizeof(kGroupsGen4[0]))
            : (kwpGen2LoggedIn ? (uint8_t)(sizeof(kGroupsGen2Login) / sizeof(kGroupsGen2Login[0]))
                               : (uint8_t)(sizeof(kGroupsGen2) / sizeof(kGroupsGen2[0])));
        for (uint8_t i = 0; i < kGroupCount; i++)
            snprintf(lineBuf[i], sizeof(lineBuf[i]), "G%02X: --", kGroups[i]);

        uint8_t gi = 0;
        uint8_t consecutiveFails = 0;

        while (liveDiagEnabled && !externalDiagActive() && hasCANHaldex && (haldexGeneration == 2 || haldexGeneration == 4) &&
               !analyzerMode && !analyzerSerial && !dtcBusy)
        {
            const uint8_t group = kGroups[gi];
            const uint8_t req[] = {0x21, group}; // ReadDataByLocalIdentifier
            n = kwpTp20Transact(testerTxId, ecuTxId, req, sizeof(req), seq, buf, sizeof(buf), 600);

            char *ln = lineBuf[gi];
            if (n >= 2 && buf[0] == 0x61 && buf[1] == group)
            {
                consecutiveFails = 0;
                int p = snprintf(ln, 56, "G%02X:", group);
                for (uint8_t i = 2; i < n && p > 0 && p < 54; i++)
                    p += snprintf(ln + p, 56 - p, " %02X", buf[i]);

                // Scale the confirmed Gen4 fields into the named globals.
                if (isGen4)
                    tp20DecodeGen4(group, buf, n);
                else
                    tp20DecodeGen2(group, buf, n);
            }
            else if (n >= 3 && buf[0] == 0x7F)
            {
                consecutiveFails = 0;
                snprintf(ln, 56, "G%02X: NRC %02X", group, buf[2]);
            }
            else
            {
                snprintf(ln, 56, "G%02X: no data", group);
                consecutiveFails++;
            }

            // Rebuild the shared raw-dump buffer (bounded).
            size_t pos = 0;
            for (uint8_t i = 0; i < kGroupCount && pos < sizeof(kwpTp20RawDump) - 1; i++)
            {
                int w = snprintf(kwpTp20RawDump + pos, sizeof(kwpTp20RawDump) - pos, "%s%s", i ? "\n" : "", lineBuf[i]);
                if (w < 0) break;
                pos += (size_t)w;
            }

            gi = (uint8_t)((gi + 1) % kGroupCount);
            if (gi == 0) DEBUG("KWP TP2.0 blocks:\n%s", kwpTp20RawDump);

            // The whole channel is dead (e.g. ECU closed it) — bail out and reopen.
            if (consecutiveFails >= (uint8_t)(kGroupCount * 2)) break;
            // Gen2 stream stopped (unit power-cycled) or not yet on: reopen and start it (V12.00.2)
            if (kwpGen2LoggedIn && gen2StreamWanted()) break;

            vTaskDelay(pdMS_TO_TICKS(100)); // keeps the TP2.0 channel alive between polls
        }

        tp20Disconnect(testerTxId);
        kwpTp20Connected = false;
        kwpGen2LoggedIn = false; // the unlock ends with the channel
        tp20ClearValues();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
