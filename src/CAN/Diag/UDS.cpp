// UDS over ISO-TP: the UDS client class, the Gen5 (0CQ / VAQ) live-diagnostic poller (udsMQBTask), the shared
// Bus 1 UDS client (udsBusTransact - serial lab, fault codes, Magna) and the UDS fault-code read / clear.
// Shared declarations of the diagnostics files: CAN/Diag/DiagShared.h. CAN IDs: CAN/CANID.h.

#include "CAN/Diag/DiagShared.h"

// Outcome of one ReadDataByIdentifier exchange (see udsPollDid).
enum UdsPollResult : uint8_t
{
    UDS_POLL_OK = 0,      // positive 0x62 response for the requested DID
    UDS_POLL_NRC_SESSION, // 0x7F with a session/security NRC - needs extended session
    UDS_POLL_NRC_OTHER,   // 0x7F with any other NRC (DID unknown, busy, ...)
    UDS_POLL_TIMEOUT,     // nothing matching inside the window
};

// ---- Small helpers -------------------------------------------------------------

// ---------------------------------------------------------------------------
// UDS MQB polling task (Gen 5 only)
// Requests are sent on Bus 1 to udsHaldexReqId: 0x70F (ISO_ALLRAD_REQ, Haldex
// physical address - was wrongly noted as 0x771) or 0x71E on the VAQ.
// Responses come from 0x779 (VAQ 0x788) on Bus 1, routed here via udsRxQueue by
// parseCANHdx so there is no TWAI RX queue contention.
// [KM -] UDS DIDs are not K-matrix signals. REA = diag_gen5_0cq §2 / §3, re-checked
// in audit_gen5_0cq G1-G19 (DID tables 0xC14B14 0CQ / 0xC14BD4 VAQ).
// ---------------------------------------------------------------------------

static bool udsSendFrame(uint32_t canId, const uint8_t *payload, uint8_t payloadLen)
{
    if (payloadLen > 7) return false;
    twai_message_t msg{};
    msg.identifier = canId;
    msg.extd       = 0;
    msg.rtr        = 0;
    msg.data_length_code = 8;
    msg.data[0] = uint8_t(0x00 | payloadLen); // SF PCI byte
    memcpy(&msg.data[1], payload, payloadLen);
    for (uint8_t i = payloadLen + 1; i < 8; i++) msg.data[i] = 0xAA; // ISO-TP padding
    return canTransmit(CAN_BUS_1, &msg);
}

// DiagnosticSessionControl. Waits for the 0x50 ack (or NRC) so the queue is
// clean before polling starts. Returns true on a positive response.
static bool udsSessionControl(uint32_t reqId, uint8_t session, uint32_t windowMs)
{
    const uint8_t sessReq[] = {0x10, session};
    if (!udsSendFrame(reqId, sessReq, sizeof(sessReq))) return false;

    const uint32_t deadline = millis() + windowMs;
    twai_message_t rsp;
    for (;;)
    {
        const uint32_t now = millis();
        if ((int32_t)(deadline - now) <= 0) return false;
        const uint32_t remaining = deadline - now;
        if (xQueueReceive(udsRxQueue, &rsp, pdMS_TO_TICKS(remaining < 50 ? remaining : 50)) != pdTRUE)
            continue;
        if ((rsp.data[0] & 0xF0) != 0x00 || rsp.data_length_code < 3) continue;
        if (rsp.data[1] == 0x50 && rsp.data[2] == session) return true;
        if (rsp.data[1] == 0x7F && rsp.data[2] == 0x10) return false;
    }
}

static void udsClearValues()
{
    udsTerminalVoltage = 0.0f;
    udsModuleTemp      = 0.0f;
    udsClutchTemp      = 0.0f;
    udsCoolingFinTemp  = 0.0f;
    udsClutchCurrent   = 0.0f;
    udsClutchPWM       = 0;
    udsClutchVoltage   = 0.0f;
    udsClutchTorquePct = 0.0f;
    udsAxleSpeedDiff   = 0.0f;
}

static void udsDecodeDID(uint16_t did, const twai_message_t &frame)
{
    // Validate: single-frame (PCI high nibble 0), positive RDBI response (0x62), DID echo matches.
    if ((frame.data[0] & 0xF0) != 0x00) return;
    const uint8_t payloadLen = frame.data[0] & 0x0F;
    if (payloadLen < 4) return;                                      // need SID(1) + DID(2) + data(1+)
    if (frame.data[1] != 0x62) return;
    const uint16_t respDID = ((uint16_t)frame.data[2] << 8) | frame.data[3];
    if (respDID != did) return;

    udsLastDecodeMs = millis(); // freshness for the BLE Diag characteristic (values persist after polling stops)

    // Actual measurement data starts at frame.data[4]
    switch (did)
    {
    case 0x0286: // Terminal Voltage: 1 byte, × 0.1 V  (0x8F=143 → 14.3 V confirmed)
                 // [KM -] [REA 0AY audit_gen5_0ay #61: sat_add(0xCBB6 (ch10) x 248/10, 50) mV / 100, 1 byte]
                 // [REA 0CQ audit_gen5_0cq G6: (CC28 x 248/10 + 50)/100, CC28 = IIR(ADC0 ch10, 9/64); VAQ same from CC66 (diag §3)]
        if (payloadLen >= 4)
            udsTerminalVoltage = frame.data[4] * 0.1f;
        break;

    case 0x028D: // Control Module Temperature: byte 0 = T + 55 °C (whole °C, -55..150), byte 1 always 0.
                 // V11.00.10 firmware trace (0CQ sw7082, 0AY sw7521/7543, VAQ): a REAL sensor of its own -
                 // ADC ch15, linear 10 mV/°C IC sensor (T = adc x 0.488 - 50), own filter + range checks.
                 // 0x2BF1 is a second sensor of the same type on ch13 (the firmware's backup when this one
                 // fails), which is why the two track each other. Neither is in the clutch pack.
                 // Heat-sweep confirmed (VCDS, both modules):
                 //   0CQ 554C: 0x4F=79 → 24 °C … 0x76=118 → 63 °C (probe ~25→68)
                 //   0CQ 554D: 0x52=82 → 27 °C … 0x7F=127 → 72 °C (probe ~27→73)
                 // Offset 55 cross-checked against clutch temp at all 4 anchors → mean 55.0.
                 // [KM -] [REA 0AY audit_gen5_0ay #62: (0xCCD8 - 2731)/10 clamp -55..150 -> [T+55, 0x00];
                 // "real ch15 sensor" = #74 UNVERIFIABLE beyond 0xCCD8 (diag_gen5_0ay §3)]
                 // [REA 0CQ audit_gen5_0cq G5/G7: len 2, b0 = clamp((CD52-2731)/10, -55..150)+55, b1 = 0; CD52 =
                 // conv(IIR ADC0 ch15), the unit checks CHNR = 15 in the ADC result. VAQ: CD92, same (audit §4)]
        if (payloadLen >= 4)
            udsModuleTemp = (float)frame.data[4] - 55.0f;
        break;

    case 0x2BE6: // PUMP MOTOR current (VCDS "clutch current"): BE16 mA + a fixed 5 the firmware adds
                 // (0x0005 = 0 A). Measured: current ADC x EEPROM gain/offset, filtered (V11.00.10 trace).
                 // [KM -] [REA 0AY audit_gen5_0ay #66/F2: I + 5, BE16, I = (0xCADE:CAE0 x 0xCCCC (ch0)) >> 14;
                 // encoding CONFIRMED, the mA unit is INFERRED, not proven]
                 // [REA 0CQ audit_gen5_0cq G10: BE16 = I + 5, I = (CB46:48 x CD46 + CB4A:4C) >> 14, mA INF;
                 // VAQ FUN_c20f6a, same Q14 (diag §3)]
        if (payloadLen >= 5)
        {
            const uint16_t raw = ((uint16_t)frame.data[4] << 8) | frame.data[5];
            udsClutchCurrent = (raw > 5 ? raw - 5 : 0) * 0.001f;
        }
        break;

    case 0x2BE7: // PUMP PWM duty as commanded: 1 byte, raw %  (0x00=0 → 0 % confirmed)
                 // [KM -] [REA 0AY audit_gen5_0ay #67: (0xCB9C + 5)/10, 0xCB9C = PWM duty 0.1 % clamp 0..990]
                 // [REA 0CQ audit_gen5_0cq G11: 1 B = (CC0E + 5)/10, CC0E duty 0.1 % clamp 0..990; VAQ from CC4C]
        if (payloadLen >= 4)
            udsClutchPWM = frame.data[4];
        break;

    case 0x2BF1: // "Clutch Temperature" (VCDS) = control-unit temperature SENSOR 2 (ADC ch13, same sensor type
                 // and curve as 0x028D) - V11.00.10 trace. LE16, (D6×256+D5 − 22767)/100 °C
                 // Heat-sweep confirmed (VCDS, both modules); tracks 0x028D within ~1 °C:
                 //   0CQ 554C: 25227 → 24.6 °C … 28987 → 62.2 °C
                 //   0CQ 554D: 25477 → 27.1 °C … 29967 → 72.0 °C
                 // [KM -] [REA 0AY audit_gen5_0ay #63: 10 x 0xCCDA (ch13, 0.1 K) - 4543, LE16, limits 455 / 7007]
                 // [REA 0CQ audit_gen5_0cq G8: LE16 = CD54 x 10 - 4543 (CD54 < 455 -> 0, > 7007 -> 0xFFF1), ADC0 ch13;
                 // VAQ CD94, same (audit §4)]
        if (payloadLen >= 5)
            udsClutchTemp = ((int32_t)((uint16_t)frame.data[5] * 256 + frame.data[4]) - 22767) / 100.0f;
        break;

    case 0x2BE4: // Cooling Fin Temperature - a MODEL (node of the unit's 5-node thermal model), whole °C:
                 // LE16, raw = 100 x T + 22757 (V11.00.10 trace; was decoded with 22767 = 0.1 °C low).
                 // Fins shed heat so they stay cooler:
                 //   0CQ 554C: 25057 → 22.9 °C … 26957 → 41.9 °C
                 //   0CQ 554D: 25357 → 25.9 °C … 25657 → 28.9 °C (barely moved, as observed)
                 // [KM -] [REA 0AY audit_gen5_0ay #65: (0xCE6A + 273) x 10 -> 0x2BF1 encoding = 100T + 22757, LE16]
                 // [REA 0CQ audit_gen5_0cq G9/G18: (CEEE + 273) x 10 then the 0x2BF1 encoding; CEEE = thermal-model
                 // node 3 (0xC82C), node meaning ("fin") UNVERIFIED; VAQ CF34 (audit §4)]
        if (payloadLen >= 5)
            udsCoolingFinTemp = ((int32_t)((uint16_t)frame.data[5] * 256 + frame.data[4]) - 22757) / 100.0f;
        break;

    case 0x2BE9: // PUMP MOTOR voltage, CALCULATED (not measured): duty x supply - current x R_winding(T)
                 // ~= back-EMF, a pump-speed proxy. ONE byte x 0.1 V - the second byte is never written
                 // (V11.00.10 trace, 0CQ / 0AY / VAQ): the old LE16 read turned a leftover 0x57 there into
                 // ~2227 V (554C sw7754 log). Bench 2026-09-20 (0CQ, 61 % PWM, 13.4 V): 50 00 -> 8.0 V.
                 // [KM -] [REA 0AY audit_gen5_0ay #68: (V + 50)/100, one byte, V = duty x Vsup - I x R(T) - K(T); back-EMF INF]
                 // [REA 0CQ audit_gen5_0cq G12: 1 B = (V + 50)/100, R(T) 28..41 @ -30..100 degC, U0 = 0; VAQ 1 byte too]
        if (payloadLen >= 4)
            udsClutchVoltage = (float)frame.data[4] * 0.1f;
        break;

    case 0x2BF3: // Clutch torque APPLIED, 1 byte (V11.00.10 trace) - the same value the unit sends on CAN:
                 // 0CQ / VAQ = Allrad_03 (0x118) byte 2, 0..250 = 0..100 %; 0AY = 0x2C0 byte 1 without its
                 // 0x80 offset, torque / 112, 0..125 = 0..100 %. 0 when open or in a fault state.
                 // [KM -] [REA 0AY audit_gen5_0ay #69: round(0xCE70 / 112) cap 0xFA, 0 when 0xCB9E in {2,3,4};
                 // 0xCE70 = the 0x2C0 b1 torque, so x 0.8 = the same % scale as the lock request / b1 read-back]
                 // [REA 0CQ audit_gen5_0cq G13: 1 B = min(round(CEF2/128), 250), 0 in CC10 {2,3,4} - same value as
                 // 0x118 b2 (record len 2, 1 byte written)]
                 // [REA VAQ audit G19/F10: CF38 via cal 0xC0B67E/80, which is in the MISSING calibration block -
                 // the "/128, 0.4 %/bit" VAQ scale is an assumption, bench-checked only]
        if (payloadLen >= 4)
        {
            const float pct = (haldexGeneration == 51) ? frame.data[4] * 0.8f : frame.data[4] * 0.4f;
            udsClutchTorquePct = pct > 100.0f ? 100.0f : pct;
        }
        break;

    case 0x2BF0: // Axle speed difference |front avg - rear avg| from the wheel speeds, BE16 x 0.1 km/h
                 // (0CQ / 0AY only - the VAQ has no 0x2BF0). V11.00.10 trace.
                 // [KM -] [REA 0AY audit_gen5_0ay #70: |avg(Bremse_3 VL,VR)/10 - avg(HL,HR)/10| clamp 0xCBC, BE16;
                 // NRC without Bremse_3; 0.1 km/h assumes Bremse_3 0.01 km/h/bit (INF)]
                 // [REA 0CQ audit_gen5_0cq G14/G15: BE16 = min(|avg(FL,FR) - avg(RL,RR)|, 3260) of
                 // (ESP_19 raw x 75 + 500)/1000, NRC if PDU 0x0C bad; VAQ: absent, has 0x2F05 (L/R diff) instead]
        if (payloadLen >= 5)
            udsAxleSpeedDiff = (float)(((uint16_t)frame.data[4] << 8) | frame.data[5]) * 0.1f;
        break;

    default:
        break;
    }
}

// Send one RDBI for `did` and drain udsRxQueue until the matching positive
// response, a negative response for service 0x22, or the window expires.
// Positive responses for OTHER DIDs that land meanwhile are still decoded, so
// an out-of-order / stale reply is never wasted. TesterPresent acks and any
// other frames are discarded.
static UdsPollResult udsPollDid(uint32_t reqId, uint16_t did, uint32_t windowMs)
{
    const uint8_t rdbiReq[] = {0x22, (uint8_t)(did >> 8), (uint8_t)(did & 0xFF)};
    if (!udsSendFrame(reqId, rdbiReq, sizeof(rdbiReq))) return UDS_POLL_TIMEOUT;

    const uint32_t deadline = millis() + windowMs;
    twai_message_t rsp;
    for (;;)
    {
        const uint32_t now = millis();
        if ((int32_t)(deadline - now) <= 0) break;
        const uint32_t remaining = deadline - now;
        if (xQueueReceive(udsRxQueue, &rsp, pdMS_TO_TICKS(remaining < 50 ? remaining : 50)) != pdTRUE)
            continue;
        if ((rsp.data[0] & 0xF0) != 0x00 || rsp.data_length_code < 4) continue; // not a single frame we care about

        if (rsp.data[1] == 0x62)
        {
            const uint16_t respDID = ((uint16_t)rsp.data[2] << 8) | rsp.data[3];
            udsDecodeDID(respDID, rsp);
            if (respDID == did) return UDS_POLL_OK;
            continue; // reply to an earlier request - keep waiting for ours
        }
        if (rsp.data[1] == 0x7F && rsp.data[2] == 0x22)
        {
            // ISO 14229 NRCs that mean "not in this session": 0x7E subFunction /
            // 0x7F serviceNotSupportedInActiveSession, 0x33 securityAccessDenied.
            // 0x22 conditionsNotCorrect is about vehicle state (speed etc.), not
            // the session, so it must NOT push us into extended. 0x78 (response
            // pending) is not final - keep waiting for the real answer.
            const uint8_t nrc = rsp.data[3];
            if (nrc == 0x78) continue;
            if (nrc == 0x7E || nrc == 0x7F || nrc == 0x33) return UDS_POLL_NRC_SESSION;
            return UDS_POLL_NRC_OTHER;
        }
        // 0x7E TesterPresent ack, 0x50 session ack, anything else: discard
    }
    return UDS_POLL_TIMEOUT;
}

void udsApplyDefaultIds()
{
    if (udsIdsManual) return; // pinned from the serial lab (DIAGID) - leave alone
    static bool fdSetForMagna = false; // V12.00.0: we turned udsLabSendFd on for gen 61 - turn it back off on leaving
    if (fdSetForMagna && haldexGeneration != GEN_MAGNA_FD)
    {
        udsLabSendFd = false;
        fdSetForMagna = false;
    }
    if (haldexGeneration == 52)
    {
        udsHaldexReqId  = ISO_QUERSPERRE_REQ;  // 0x71E
        udsHaldexRespId = ISO_QUERSPERRE_RESP; // 0x788
    }
    else if (haldexGeneration == GEN_FORD_KUGA)
    {
        udsHaldexReqId  = FORD_KUGA_DIAG_REQ;  // 0x761 (V11.00.9, bench)
        udsHaldexRespId = FORD_KUGA_DIAG_RESP; // 0x769
    }
    else if (haldexGeneration == GEN_LANDROVER_GEN4)
    {
        udsHaldexReqId  = LR_DIAG_REQ;  // 0x795 (V11.00.13, dtc_check_ford_lr.md - FL2 + Evoque the same)
        udsHaldexRespId = LR_DIAG_RESP; // 0x79D (answered from the unit's other CAN controller - CAN/CAN.cpp taps both buses)
    }
    else if (haldexGeneration == GEN_VOLVO_SPC_GEN5)
    {
        udsHaldexReqId  = VOLVO_SPC_DIAG_REQ;  // 0x738 (V11.00.13, OEM code: dtc_check_volvo - CanIf RX PDU 1)
        udsHaldexRespId = VOLVO_SPC_DIAG_RESP; // 0x638 (CanIf TX PDU 2)
    }
#if OH_MAGNA
    else if (isMagnaGeneration(haldexGeneration))
    {
        const bool fd = (haldexGeneration == GEN_MAGNA_FD); // gen 60 / 61 diagnostic IDs: CAN/MagnaID.h
        udsHaldexReqId  = fd ? MAGNA_DIAG_REQ_R : MAGNA_DIAG_CL_REQ_R;
        udsHaldexRespId = fd ? MAGNA_DIAG_RSP_R : MAGNA_DIAG_CL_RSP_R;
        if (haldexGeneration == GEN_MAGNA_FD)
        {
            udsLabSendFd = true; // gen 61 units answer and listen in CAN FD format only
            fdSetForMagna = true;
        }
    }
#endif
    else
    {
        udsHaldexReqId  = ISO_ALLRAD_REQ;  // 0x70F
        udsHaldexRespId = ISO_ALLRAD_RESP; // 0x779
    }
}

UDS::UDS(uint8_t canBus, QueueHandle_t rxQueue)
    : _canBus(canBus), _rxQueue(rxQueue)
{
}

bool UDS::sendSingleFrame(uint32_t canId, const uint8_t *payload, uint8_t length)
{
    if (length > 7)
        return false;

    twai_message_t msg{};
    msg.identifier = canId;
    msg.extd = 0;
    msg.rtr = 0;
    msg.data_length_code = length + 1;
    msg.data[0] = uint8_t(0x00 | length);
    memcpy(&msg.data[1], payload, length);

    return canTransmit(_canBus, &msg);
}

bool UDS::sendFirstFrame(uint32_t canId, const uint8_t *payload, uint16_t length)
{
    if (length <= 7 || length > 4095)
        return false;

    twai_message_t msg{};
    msg.identifier = canId;
    msg.extd = 0;
    msg.rtr = 0;
    msg.data_length_code = 8;
    msg.data[0] = uint8_t(0x10 | ((length >> 8) & 0x0F));
    msg.data[1] = uint8_t(length & 0xFF);
    memcpy(&msg.data[2], payload, 6);

    return canTransmit(_canBus, &msg);
}

bool UDS::sendConsecutiveFrame(uint32_t canId, const uint8_t *payload, uint8_t sequenceCounter, uint8_t length)
{
    if (length > 7 || sequenceCounter > 0x0F)
        return false;

    twai_message_t msg{};
    msg.identifier = canId;
    msg.extd = 0;
    msg.rtr = 0;
    msg.data_length_code = length + 1;
    msg.data[0] = uint8_t(0x20 | (sequenceCounter & 0x0F));
    memcpy(&msg.data[1], payload, length);

    return canTransmit(_canBus, &msg);
}

bool UDS::sendFlowControl(uint32_t canId, uint8_t flowStatus, uint8_t blockSize, uint8_t stMin)
{
    twai_message_t msg{};
    msg.identifier = canId;
    msg.extd = 0;
    msg.rtr = 0;
    msg.data_length_code = 3;
    msg.data[0] = uint8_t(0x30 | (flowStatus & 0x0F));
    msg.data[1] = blockSize;
    msg.data[2] = stMin;

    return canTransmit(_canBus, &msg);
}

bool UDS::receiveFrame(twai_message_t &frame, uint32_t timeoutMs)
{
    // Queue mode: frames are copied here by the parse task for the selected bus
    // (already filtered to the response ID). Reading the TWAI driver directly
    // would make this a second consumer racing the gateway parse task - every
    // frame this side won was consumed and never forwarded to the Haldex.
    if (_rxQueue != nullptr)
    {
        return xQueueReceive(_rxQueue, &frame, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
    }

    uint32_t start = millis();
    while ((millis() - start) < timeoutMs)
    {
        if (canReceive(_canBus, frame, 10 / portTICK_PERIOD_MS))
            return true;
        delay(1);
    }
    return false;
}

bool UDS::sendRequest(uint32_t requestId,
                      uint32_t responseId,
                      const uint8_t *requestData,
                      size_t requestLen,
                      uint8_t *responseBuf,
                      size_t &responseLen,
                      uint32_t timeoutMs)
{
    if (requestData == nullptr || responseBuf == nullptr || responseLen == 0)
        return false;

    // responseLen carries the buffer capacity on entry and the received length
    // on return; capture the capacity before responseLen is reused as the
    // output below, otherwise every copy is bounded by 0 and the read returns
    // no data.
    const size_t capacity = responseLen;

    // Send the request (single or multi-frame)
    if (requestLen <= 7)
    {
        if (!sendSingleFrame(requestId, requestData, requestLen))
            return false;
    }
    else
    {
        if (!sendFirstFrame(requestId, requestData, requestLen))
            return false;

        // Wait for Flow Control frame from ECU (on responseId) before sending Consecutive frames
        twai_message_t fc;
        if (!receiveFrame(fc, timeoutMs))
            return false;

        if (fc.identifier != responseId || (fc.data_length_code < 3) || ((fc.data[0] & 0xF0) != 0x30))
            return false;

        uint8_t blockSize = fc.data[1];
        uint8_t stMin = fc.data[2];

        size_t sent = 6;
        uint8_t seq = 1;
        size_t remaining = requestLen - sent;

        while (remaining > 0)
        {
            size_t chunk = (remaining > 7) ? 7 : remaining;
            if (!sendConsecutiveFrame(requestId, &requestData[sent], seq, chunk))
                return false;

            sent += chunk;
            remaining -= chunk;
            seq = (seq + 1) & 0x0F;

            if (blockSize != 0 && (seq % blockSize == 0))
            {
                // wait for next flow control from ECU
                if (!receiveFrame(fc, timeoutMs))
                    return false;
                if (fc.identifier != responseId || (fc.data_length_code < 3) || ((fc.data[0] & 0xF0) != 0x30))
                    return false;
                blockSize = fc.data[1];
                stMin = fc.data[2];
            }

            if (stMin != 0)
            {
                uint16_t sleepMs = (stMin <= 0x7F) ? stMin : 25; // 0x00-0x7F ms; 0xF1..0xF9 for 100..900ms
                delay(sleepMs);
            }
        }
    }

    // Collect response from ECU
    responseLen = 0;
    twai_message_t frame;

    if (!receiveFrame(frame, timeoutMs))
        return false;

    if (frame.identifier != responseId)
        return false;

    auto pci = frame.data[0] & 0xF0;
    if (pci == 0x00)
    {
        // Single Frame
        uint8_t dataLen = frame.data[0] & 0x0F;
        size_t copyLen = min<size_t>(dataLen, capacity);
        memcpy(responseBuf, &frame.data[1], copyLen);
        responseLen = copyLen;
        return true;
    }

    if (pci == 0x10)
    {
        // First Frame
        uint16_t totalLength = ((frame.data[0] & 0x0F) << 8) | frame.data[1];
        size_t bytesCopied = min<size_t>(6, totalLength);
        if (bytesCopied > capacity)
            return false; // buffer too small

        memcpy(responseBuf, &frame.data[2], bytesCopied);
        size_t receivedTotal = bytesCopied;

        if (!sendFlowControl(requestId, 0x00, 0x00, 0x00)) // CTS
            return false;

        uint8_t seq = 1;
        while (receivedTotal < totalLength)
        {
            if (!receiveFrame(frame, timeoutMs))
                return false;
            if (frame.identifier != responseId)
                continue;
            if ((frame.data[0] & 0xF0) != 0x20)
                return false;
            uint8_t payloadLen = min<uint8_t>(7, totalLength - receivedTotal);
            if (payloadLen > capacity - receivedTotal)
                return false;

            memcpy(responseBuf + receivedTotal, &frame.data[1], payloadLen);
            receivedTotal += payloadLen;
            seq = (seq + 1) & 0x0F;
        }

        responseLen = receivedTotal;
        return true;
    }

    return false;
}

bool UDS::readDataByIdentifier(uint32_t requestId,
                               uint32_t responseId,
                               uint16_t did,
                               uint8_t *dataOut,
                               size_t &dataOutLen,
                               uint32_t timeoutMs)
{
    if (dataOut == nullptr || dataOutLen == 0)
        return false;

    uint8_t req[3];
    req[0] = 0x22;
    req[1] = uint8_t((did >> 8) & 0xFF);
    req[2] = uint8_t(did & 0xFF);

    size_t rawRespLen = dataOutLen;
    if (!sendRequest(requestId, responseId, req, sizeof(req), dataOut, rawRespLen, timeoutMs))
        return false;

    if (rawRespLen < 1)
        return false;

    if (dataOut[0] == 0x62)
    {
        // positive response, payload begins at index 1
        size_t payloadLen = rawRespLen - 1;
        memmove(dataOut, dataOut + 1, payloadLen);
        dataOutLen = payloadLen;
        return true;
    }

    // negative response is 0x7F 0x22 <NRC>
    if (rawRespLen >= 3 && dataOut[0] == 0x7F && dataOut[1] == 0x22)
    {
        dataOutLen = 0;
        return false;
    }

    dataOutLen = 0;
    return false;
}

bool UDS::diagnosticSessionControl(uint32_t requestId,
                                   uint32_t responseId,
                                   uint8_t sessionType,
                                   uint32_t timeoutMs)
{
    uint8_t req[2] = {0x10, sessionType};
    uint8_t resp[4];
    size_t respLen = sizeof(resp);

    if (!sendRequest(requestId, responseId, req, sizeof(req), resp, respLen, timeoutMs))
        return false;

    if (respLen >= 2 && resp[0] == 0x50 && resp[1] == sessionType)
        return true;

    return false;
}

// ---- Fault codes over UDS / ISO-TP (single-frame request, SF / FF+CF reply) ----
// Returns 0 on a reply (rsp / n filled), -1 timeout, -2 send failed.
int dtcIsoTp(const uint8_t *req, uint8_t reqLen, uint8_t *rsp, size_t cap, size_t &n, uint32_t timeoutMs)
{
    n = 0;
    xQueueReset(udsWebRxQueue);
    twai_message_t m{};
    m.identifier = udsHaldexReqId;
    m.data_length_code = 8;
    m.data[0] = reqLen;
    memcpy(&m.data[1], req, reqLen);
    for (uint8_t i = reqLen + 1; i < 8; i++) m.data[i] = 0xAA;
    if (!canTransmit(CAN_BUS_1, &m)) return -2;

    uint32_t deadline = millis() + timeoutMs;
    uint16_t total = 0;
    bool multi = false;
    twai_message_t f{};
    while ((int32_t)(deadline - millis()) > 0)
    {
        if (xQueueReceive(udsWebRxQueue, &f, pdMS_TO_TICKS(50)) != pdTRUE) continue;
        const uint8_t pci = f.data[0] & 0xF0;
        if (!multi)
        {
            if (pci == 0x00)
            {
                size_t len = f.data[0] & 0x0F;
                if (len >= 3 && f.data[1] == 0x7F && f.data[3] == 0x78)
                {
                    // responsePending - the answer follows. V11.00.13 (dtc_check_vag_uds): the Gen5 units allow up to
                    // 5000 ms per pending period (P2* @0xC44732), so wait at least 5.5 s after a 0x78.
                    deadline = millis() + (timeoutMs > 5500 ? timeoutMs : 5500);
                    continue;
                }
                if (len > 7) len = 7;
                if (len > cap) len = cap;
                memcpy(rsp, &f.data[1], len);
                n = len;
                return 0;
            }
            if (pci == 0x10)
            {
                total = (uint16_t)(((f.data[0] & 0x0F) << 8) | f.data[1]);
                size_t len = total < 6 ? total : 6;
                if (len > cap) len = cap;
                memcpy(rsp, &f.data[2], len);
                n = len;
                multi = true;
                twai_message_t fc{};
                fc.identifier = udsHaldexReqId;
                fc.data_length_code = 8;
                fc.data[0] = 0x30; // clear to send, no block limit
                fc.data[1] = 0x00; // block size 0 = send everything
                fc.data[2] = 0x02; // V11.00.13: STmin 2 ms - a full Gen5 code list is ~36 frames into an 8-deep queue
                for (uint8_t i = 3; i < 8; i++) fc.data[i] = 0xAA;
                canTransmit(CAN_BUS_1, &fc);
                if (n >= total || n >= cap) return 0;
            }
            continue;
        }
        if (pci != 0x20) continue;
        size_t len = (size_t)total - n;
        if (len > 7) len = 7;
        if (n + len > cap) len = cap - n;
        memcpy(rsp + n, &f.data[1], len);
        n += len;
        if (n >= total || n >= cap) return 0;
    }
    return -1;
}

bool dtcRunUds(uint8_t action)
{
    if (!dtcTapBegin(udsHaldexRespId))
    {
        snprintf(dtcMessage, sizeof(dtcMessage), "Diagnostic channel busy - try again");
        return false;
    }
    static uint8_t rsp[256];
    size_t n = 0;
    bool ok = false;
    bool extendedOpened = false;

    if (action == 1)
    {
        // Implementations differ in which status masks they accept
        static const uint8_t masks[] = {0xFF, 0xAE, 0x09, 0x08};
        for (uint8_t mi = 0; mi < sizeof(masks); mi++)
        {
            const uint8_t req[3] = {0x19, 0x02, masks[mi]};
            const int rc = dtcIsoTp(req, 3, rsp, sizeof(rsp), n, 1500);
            if (rc < 0)
            {
                snprintf(dtcMessage, sizeof(dtcMessage), "No answer from the module (UDS 0x%03lX)", (unsigned long)udsHaldexReqId);
                break;
            }
            if (n >= 3 && rsp[0] == 0x7F)
            {
                if ((rsp[2] == 0x31 || rsp[2] == 0x12) && mi + 1 < sizeof(masks)) continue; // try the next mask
                snprintf(dtcMessage, sizeof(dtcMessage), "Module refused the read (NRC 0x%02X)", rsp[2]);
                break;
            }
            if (n < 3 || rsp[0] != 0x59 || rsp[1] != 0x02)
            {
                snprintf(dtcMessage, sizeof(dtcMessage), "Unexpected reply 0x%02X", n ? rsp[0] : 0);
                break;
            }
            static const char letters[4] = {'P', 'C', 'B', 'U'};
            for (size_t i = 3; i + 4 <= n; i += 4)
            {
                char code[14];
                char detail[64];
                const uint8_t b0 = rsp[i], b1 = rsp[i + 1], b2 = rsp[i + 2];
                // V11.00.13 (dtc_check_vag_uds): after a clear every code in the unit's table reads status 0x10
                // ("not tested since clear") and matches mask 0xFF - 60-65 non-faults that pushed real codes out
                // of our list. Only codes that are active (bit 0) or stored (bit 3) are faults.
                if ((rsp[i + 3] & 0x09) == 0)
                {
                    continue;
                }
                snprintf(code, sizeof(code), "%c%u%X%02X-%02X", letters[(b0 >> 6) & 0x03],
                         (unsigned)((b0 >> 4) & 0x03), (unsigned)(b0 & 0x0F), b1, b2);
                dtcUdsStatusText(rsp[i + 3], detail, sizeof(detail));
                dtcAdd(code, detail);
            }
            ok = true;
            break;
        }
    }
    else
    {
        const uint8_t req[4] = {0x14, 0xFF, 0xFF, 0xFF};
        int rc = dtcIsoTp(req, 4, rsp, sizeof(rsp), n, 2000);
        if (rc == 0 && n >= 3 && rsp[0] == 0x7F && (rsp[2] == 0x7F || rsp[2] == 0x22 || rsp[2] == 0x33))
        {
            // Not allowed in the default session: open the extended session and try once more
            const uint8_t sess[2] = {0x10, 0x03};
            if (dtcIsoTp(sess, 2, rsp, sizeof(rsp), n, 1500) == 0 && n >= 2 && rsp[0] == 0x50)
            {
                extendedOpened = true;
                rc = dtcIsoTp(req, 4, rsp, sizeof(rsp), n, 2000);
            }
        }
        if (rc < 0)
            snprintf(dtcMessage, sizeof(dtcMessage), "No answer from the module (UDS 0x%03lX)", (unsigned long)udsHaldexReqId);
        else if (n >= 1 && rsp[0] == 0x54)
            ok = true;
        else if (n >= 3 && rsp[0] == 0x7F)
            snprintf(dtcMessage, sizeof(dtcMessage), "Module refused the clear (NRC 0x%02X)", rsp[2]);
        else
            snprintf(dtcMessage, sizeof(dtcMessage), "Unexpected reply 0x%02X", n ? rsp[0] : 0);
        if (extendedOpened)
        {
            const uint8_t back[2] = {0x10, 0x01};
            dtcIsoTp(back, 2, rsp, sizeof(rsp), n, 500); // hand the module back to its default session
        }
    }
    dtcTapEnd();
    return ok;
}

// ---- Main code -----------------------------------------------------------------

void udsMQBTask(void *arg)
{
    // Request/response pair comes from udsHaldexReqId / udsHaldexRespId (ESP/Defs.h):
    // Haldex 0x70F -> 0x779 (VCDS uses 0x70F on Bus 0, bridged to Bus 1; response
    // confirmed from a SavvyCAN capture), VAQ 0x71E -> 0x788 per the K-matrix.
    // parseCANHdx routes udsHaldexRespId frames into udsRxQueue.

    static constexpr uint16_t kDIDs[] = {
        0x0286, // Terminal Voltage
        0x028D, // Control Module Temperature
        0x2BE6, // Haldex Clutch Current
        0x2BE7, // Haldex Clutch PWM
        0x2BF1, // Clutch Temperature
        0x2BE4, // Cooling Fin Temperature
        0x2BE9, // Pump motor voltage (calculated)
        0x2BF3, // Clutch torque applied (V11.00.10)
        0x2BF0, // Axle speed difference (V11.00.10; not on the VAQ - skipped there)
    };
    static constexpr uint8_t kDIDCount = sizeof(kDIDs) / sizeof(kDIDs[0]);

    // Timing. Temperatures / voltages move slowly, so one DID every 500 ms
    // (full cycle ~3.5 s) is plenty and cuts diagnostic traffic ~3x versus the
    // old 150 ms cadence. TesterPresent is only needed in extended session and
    // just has to beat the 5 s S3 timer.
    static constexpr uint32_t kPollGapMs   = 500;  // idle gap between DID requests
    static constexpr uint32_t kRespWindow  = 500;  // max wait for one response
    static constexpr uint32_t kTesterMs    = 2000; // TesterPresent period (extended session only)

    // Session strategy. Try plain RDBI in the default session first - no
    // session change, no TesterPresent, nothing for the module to time out of.
    // Only if the module answers with a session-related NRC do we open the
    // extended session (0x03), and then we hand it back (0x01) on exit instead
    // of leaving the module to drop it on S3 timeout. Once extended is known to
    // be required it is used directly on later reconnects.
    static bool preferExtended = false;

    udsRxQueue = xQueueCreate(8, sizeof(twai_message_t));

    auto pollAllowed = []() -> bool {
        // Gen5 family: MQB 0CQ (50), PQ-derived 0AY (51), VAQ (52) - same UDS stack.
        return liveDiagEnabled && !externalDiagActive() && hasCANHaldex &&
               isGen5Family() && !analyzerMode && !analyzerSerial &&
               !dtcBusy; // V11.00.5: stand down while a fault-code read / clear runs
    };

    while (1)
    {
        if (!pollAllowed())
        {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        xQueueReset(udsRxQueue); // flush any stale frames before opening the channel
        udsApplyDefaultIds();    // generation may have changed since the last connect
        const uint32_t kReqId = udsHaldexReqId;
        udsPollActive = true;    // from here on 0x779 replies are ours - keep them off Bus 0

        uint8_t session = preferExtended ? 0x03 : 0x01;
        bool sessionOk = false;

        if (session == 0x01)
        {
            // Probe: one RDBI in the default session.
            const UdsPollResult r = udsPollDid(kReqId, kDIDs[0], kRespWindow);
            if (r == UDS_POLL_OK || r == UDS_POLL_NRC_OTHER)
            {
                sessionOk = true; // module talks to us without a session change
            }
            else if (r == UDS_POLL_NRC_SESSION)
            {
                DEBUG("UDS - RDBI refused in default session (NRC), falling back to extended");
                preferExtended = true;
                session = 0x03;
            }
            // TIMEOUT: module silent - retry below
        }

        if (session == 0x03)
        {
            sessionOk = udsSessionControl(kReqId, 0x03, 2000);
        }

        if (!sessionOk)
        {
            udsPollActive = false;
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue; // no usable channel yet - retry
        }

        udsSessionMode = session;
        DEBUG("UDS - polling Haldex in %s session", session == 0x03 ? "extended" : "default");

        uint32_t lastTP = millis();
        uint8_t  didIdx = (session == 0x01) ? 1 : 0; // default-session probe already read kDIDs[0]
        bool     needExtended = false;

        while (pollAllowed())
        {
            if (udsHaldexReqId != kReqId)
            {
                break; // generation changed (e.g. 0CQ -> VAQ): reconnect on the new ID pair (V11.00.8)
            }
            if (session == 0x03 && (millis() - lastTP) >= kTesterMs)
            {
                // TesterPresent with suppress-positive-response bit set (0x80) - no reply expected
                const uint8_t tpReq[] = {0x3E, 0x80};
                udsSendFrame(kReqId, tpReq, sizeof(tpReq));
                lastTP = millis();
            }

            const UdsPollResult r = udsPollDid(kReqId, kDIDs[didIdx], kRespWindow);
            if (r == UDS_POLL_NRC_SESSION)
            {
                // Default session: a DID the probe did not cover needs the extended
                // session after all. Extended session: the module has dropped back to
                // default (e.g. reset while cranking) - V11.00.8: reconnect instead of
                // polling on with frozen values.
                needExtended = true;
                break;
            }

            didIdx = (didIdx + 1) % kDIDCount;
            if (kDIDs[didIdx] == 0x2BF0 && haldexGeneration == 52)
                didIdx = (didIdx + 1) % kDIDCount; // the VAQ has no axle-difference DID
            vTaskDelay(pdMS_TO_TICKS(kPollGapMs));
        }

        // Leaving the channel. Return the module to its default session
        // ourselves rather than letting S3 expire - but not if a real tool has
        // just appeared on Bus 0: it may already own a session of its own.
        if (session == 0x03 && !externalDiagActive())
        {
            udsSessionControl(kReqId, 0x01, 300);
        }
        udsSessionMode = 0;
        udsPollActive = false;

        if (needExtended)
        {
            DEBUG("UDS - DID refused in default session, switching to extended");
            preferExtended = true;
            continue; // reconnect straight away in the extended session
        }

        // Session ended or conditions changed - clear all UDS data
        udsClearValues();
    }
}

// ===========================================================================
// Shared UDS client on Bus 1 (V12.00.0 - was the serial lab's labUdsTransact, V11.00.19)
// ===========================================================================
// Replies are read as whole CanFdFrames (udsLabFdQueue), filled by the classic tap in CAN/Haldex.cpp and by the FD
// path in CAN/CAN.cpp, so a unit that answers in CAN FD format (MQB evo / Magna 08E) works. ISO 15765-2:
//   single frame  classic:  b0 = 0x0N (N bytes follow)
//                 CAN FD :  b0 = 0x00, b1 = length, data from b2 (frames > 8 bytes)
//   first frame   b0 = 0x1H, b1 = L (12-bit total length), data from b2
//                 (b0..b1 = 0x1000 means a 32-bit length in b2..b5, data from b6)
//   consecutive   b0 = 0x2n, data from b1 to the end of the frame
// Requests: 1..7 bytes as a classic single frame; 8..62 bytes as a CAN FD single frame (sendFd only).
#define UDS_BUS_REQ_MAX 62 // longest CAN FD single frame (64 - 2 PCI bytes)

static SemaphoreHandle_t udsBusMutex()
{
    static StaticSemaphore_t buffer;
    static SemaphoreHandle_t handle = nullptr;
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    taskENTER_CRITICAL(&mux);
    if (handle == nullptr)
        handle = xSemaphoreCreateMutexStatic(&buffer);
    taskEXIT_CRITICAL(&mux);
    return handle;
}

// One diagnostic frame (request or flow control) on Bus 1. `data` holds `len` bytes, already padded with
// 0xAA up to a legal CAN FD length when > 8.
static bool udsBusSendFrame(uint32_t reqId, bool sendFd, const uint8_t *data, uint8_t len)
{
    CanFdFrame f;
    memset(&f, 0, sizeof(f));
    f.id = reqId;
    f.ext = (reqId > 0x7FF) ? 1 : 0;
    f.len = len;
    memcpy(f.data, data, len);
    if (sendFd && canFdActive())
    {
        f.fd = 1; // CAN FD format, like the evo units' own frames
        f.brs = (canFdDataFactor > 1) ? 1 : 0;
    }
    return canTransmitFd(CAN_BUS_1, f);
}

int udsBusTransact(uint32_t reqId, uint32_t rspId, bool sendFd, const uint8_t *req, size_t reqLen,
                   uint8_t *rsp, size_t cap, size_t &rspLen, uint32_t timeoutMs)
{
    rspLen = 0;
    sendFd = sendFd && canFdActive();
    if (reqLen == 0 || reqLen > UDS_BUS_REQ_MAX || (reqLen > 7 && !sendFd))
        return -5;
    SemaphoreHandle_t mutex = udsBusMutex();
    if (mutex == nullptr || xSemaphoreTake(mutex, pdMS_TO_TICKS(timeoutMs + 500)) != pdTRUE)
        return -7;
    {
        // A background live poll (Ford Kuga, Volvo D2) holds the tap for at most ~300 ms - wait it out
        const uint32_t until = millis() + 400;
        while (udsWebRespId != 0 && (int32_t)(until - millis()) > 0)
            vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (udsWebRespId != 0)
    {
        xSemaphoreGive(mutex);
        return -1; // web read in flight
    }
    if (udsPollActive)
    {
        xSemaphoreGive(mutex);
        return -2; // live-diag poller owns the channel
    }
    if (udsLabFdQueue == nullptr)
        udsLabFdQueue = xQueueCreate(8, sizeof(CanFdFrame));
    if (udsLabFdQueue == nullptr)
    {
        xSemaphoreGive(mutex);
        return -3;
    }
    xQueueReset(udsLabFdQueue);
    udsWebBus = 1;
    udsLabOwnsRead = true;
    udsWebRespId = rspId;

    uint8_t out[64];
    memset(out, 0xAA, sizeof(out));
    uint8_t outLen = 8;
    if (reqLen <= 7)
    {
        out[0] = (uint8_t)reqLen; // classic SF PCI
        memcpy(&out[1], req, reqLen);
    }
    else
    {
        out[0] = 0x00; // CAN FD SF escape: length in byte 1
        out[1] = (uint8_t)reqLen;
        memcpy(&out[2], req, reqLen);
        outLen = canFdPadLen((uint8_t)(reqLen + 2));
    }
    int rc = -6; // timeout unless something lands
    if (!udsBusSendFrame(reqId, sendFd, out, outLen))
    {
        rc = -4;
    }
    else
    {
        uint32_t deadline = millis() + timeoutMs;
        CanFdFrame f;
        uint32_t total = 0; // total length of a multi-frame answer
        size_t got = 0;     // bytes of it collected so far
        bool multi = false;
        while ((int32_t)(deadline - millis()) > 0)
        {
            const uint32_t rem = deadline - millis();
            if (xQueueReceive(udsLabFdQueue, &f, pdMS_TO_TICKS(rem < 50 ? rem : 50)) != pdTRUE)
                continue;
            if (f.len == 0)
                continue;
            const uint8_t pci = f.data[0] & 0xF0;
            if (!multi)
            {
                if (pci == 0x00)
                {
                    size_t n = f.data[0] & 0x0F;
                    size_t first = 1; // index of the first data byte
                    if (n == 0 && f.len > 8)
                    {
                        n = f.data[1]; // CAN FD single frame: length in byte 1
                        first = 2;
                    }
                    if (first + n > f.len)
                        n = f.len - first; // never read past the frame
                    if (n >= 3 && f.data[first] == 0x7F && f.data[first + 2] == 0x78)
                    {
                        deadline = millis() + timeoutMs; // responsePending - the real answer follows
                        continue;
                    }
                    if (n > cap)
                        n = cap;
                    memcpy(rsp, &f.data[first], n);
                    rspLen = n;
                    rc = 0;
                    break;
                }
                if (pci == 0x10)
                {
                    total = ((uint32_t)(f.data[0] & 0x0F) << 8) | f.data[1];
                    size_t first = 2;
                    if (total == 0 && f.len >= 6)
                    {
                        // escape: 32-bit length in bytes 2..5
                        total = ((uint32_t)f.data[2] << 24) | ((uint32_t)f.data[3] << 16) | ((uint32_t)f.data[4] << 8) | f.data[5];
                        first = 6;
                    }
                    size_t n = f.len > first ? f.len - first : 0;
                    if (n > total)
                        n = total;
                    if (n > cap)
                        n = cap;
                    memcpy(rsp, &f.data[first], n);
                    got = n;
                    multi = true;
                    const uint8_t fc[8] = {0x30, 0x00, 0x00, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA}; // CTS, BS all, STmin 0
                    udsBusSendFrame(reqId, sendFd, fc, 8);
                    if (got >= total || got >= cap)
                    {
                        rspLen = got;
                        rc = 0;
                        break;
                    }
                    continue;
                }
                continue; // stray FC / CF - not ours
            }
            if (pci != 0x20)
                continue;
            // consecutive frame: data from byte 1 to the end of the frame (7 classic, up to 63 FD)
            size_t n = f.len - 1;
            if (got + n > total)
                n = total - got;
            if (got + n > cap)
                n = cap - got;
            memcpy(rsp + got, &f.data[1], n);
            got += n;
            if (got >= total || got >= cap)
            {
                rspLen = got;
                rc = 0;
                break;
            }
        }
    }
    udsWebRespId = 0;
    udsLabOwnsRead = false;
    xSemaphoreGive(mutex);
    return rc;
}
