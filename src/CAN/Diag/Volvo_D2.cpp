// Volvo D2 over CAN (29-bit; gens 3 / 21 / 31 / 43): oil-temperature live read and fault codes.
// Shared declarations of the diagnostics files: CAN/Diag/DiagShared.h. CAN IDs: CAN/CANID.h.

#include "CAN/Diag/DiagShared.h"

// Volvo D2 live data (V11.00.5): the P2 / P3 AWD module's CAN reply has no
// temperature, so with Live Diagnostics on it is read over D2 every 2 s:
// A6 00 02 byte 0 = oil temperature, signed degC (vtl/volvo-ddd "DEM oil
// temperature"; bench 10-13 degC in a cold garage) -> the Haldex temperature tile.
// [KM -][WEB vtl/volvo-ddd][bench P3][REA: S60R diag handlers FUN_01f122 / 01f17a not decoded for the A6
// local IDs - no OEM code for this value; gen 3 / 21 use it untested]
// [V11.00.18: gen 31 (P1) uses it too, untested]
static uint32_t volvoDiagLastPollMs = 0;
static uint32_t volvoDiagLastGoodMs = 0;

// What the P3 bench taught us about its codes (not Volvo's own texts) [bench][no OEM code - no P3 dump]
static const char *volvoG4DtcNote(uint16_t code)
{
    switch (code)
    {
    case 0x0015: return "no CEM configuration (0x10A2407C page 0x14) - unit limps";
    case 0xE003: return "network frames missing (logged before they started)";
    case 0x0012: return "wheel-speed signal invalid (bench: a front wheel-speed qualifier not 3)";
    default: return "";
    }
}

// ---- Volvo D2 transport + fault codes (29-bit) ----
// Request 0x000FFFFE [0xC8 + n, module, service, params]; reply on 0x01204001.
// Reply header byte: bit 7 = first frame, bit 6 = last frame, bits 2-0 = data
// bytes in this frame (first / last / single); middle frames carry 7 bytes.
// Frames come ~20 ms apart. Bench-proven on the P3 unit, 2026-11-07.
// [KM -][REA audit_volvo_c166 #15/#45/#71: S60R MO03 = exact-match RX of 0x000FFFFE, module byte 0x1A,
// reply MO01 0x01204001. Headers F7 / EF on the same ID are a TEST-COMMAND channel that can force the clutch
// setpoint - never send them; our 0xC8+n headers never match. Gen 21: the reply ID is NOT known (facelift
// value assumed); gen 43: no P3 dump, IDs [bench]]
// V11.00.18: the HDX tap also passes 0x01004001 / 0x00404001 while we wait on 0x01204001 - for gen 21 / 31.
// Frames from one module only: the reply is still checked for module 0x1A.
static int dtcVolvoD2(uint8_t service, uint8_t param, uint8_t *out, size_t cap, size_t &n)
{
    n = 0;
    xQueueReset(udsWebRxQueue);
    twai_message_t m{};
    m.identifier = VOLVO_G4_DIAG_REQUEST_ID;
    m.extd = 1;
    m.data_length_code = 8;
    m.data[0] = 0xCB; // single frame, 3 bytes: module, service, param [bench][REA: not the F7/EF test header]
    m.data[1] = VOLVO_G4_DIAG_MODULE; // [REA S60R #45/#71: byte 1 == 0x1A checked]
    m.data[2] = service; // AE / AF [bench][no OEM code for the service table]
    m.data[3] = param;   // 0x11 [bench]
    if (!canTransmit(CAN_BUS_1, &m)) return -2;

    uint32_t deadline = millis() + 1500; // V11.00.13: not const - a "still working" reply pushes it out
    bool started = false;
    twai_message_t f{};
    while ((int32_t)(deadline - millis()) > 0)
    {
        if (xQueueReceive(udsWebRxQueue, &f, pdMS_TO_TICKS(50)) != pdTRUE) continue;
        if (!f.extd || f.data_length_code < 2) continue;
        const uint8_t h = f.data[0];          // reply byte 0 = header [bench][no OEM code for the framing]
        const bool first = (h & 0x80) != 0;   // bit 7 first frame [bench]
        const bool last = (h & 0x40) != 0;    // bit 6 last frame [bench]
        if (first)
        {
            n = 0;
            started = true;
        }
        if (!started) continue;
        uint8_t len = 7;
        if (first || last) len = (uint8_t)(h & 0x07);
        for (uint8_t i = 0; i < len && n < cap; i++) out[n++] = f.data[1 + i];
        if (last)
        {
            // V11.00.13 (dtc_check_volvo): "1A 7E <svc> 23" = the DEM is still working on the answer (sent every
            // COM tick, FUN_01f242) - throw it away and keep waiting for the real reply
            if (n >= 4 && out[1] == 0x7E && out[3] == 0x23)
            {
                n = 0;
                started = false;
                deadline = millis() + 3000;
                continue;
            }
            return 0;
        }
    }
    return -1;
}

bool dtcRunVolvoD2(uint8_t action)
{
    if (!dtcTapBegin(VOLVO_G4_DIAG_RESPONSE_ID))
    {
        snprintf(dtcMessage, sizeof(dtcMessage), "Diagnostic channel busy - try again");
        return false;
    }
    static uint8_t buf[128];
    size_t n = 0;
    bool ok = false;
    const uint8_t service = (action == 1) ? 0xAE : 0xAF; // read / clear stored faults
    if (action != 1)
    {
        // V11.00.13 (dtc_check_volvo): the DEM only accepts AF 11 after an AE 11 read since power-up
        // (flag 0xCF18, S60R FUN_021b46) - otherwise 7F AF 12 (DEM.bin: 7F AF 83). Read first, ignore the result.
        dtcVolvoD2(0xAE, 0x11, buf, sizeof(buf), n);
        n = 0;
    }
    const int rc = dtcVolvoD2(service, 0x11, buf, sizeof(buf), n);
    if (rc < 0)
        snprintf(dtcMessage, sizeof(dtcMessage), "No answer from the AWD module (Volvo D2, module 0x%02X)", VOLVO_G4_DIAG_MODULE);
    else if (n >= 4 && buf[0] == VOLVO_G4_DIAG_MODULE && buf[1] == 0x7F)
        snprintf(dtcMessage, sizeof(dtcMessage), "Module refused (code 0x%02X)", buf[3]);
    else if (n >= 3 && buf[0] == VOLVO_G4_DIAG_MODULE && buf[1] == (uint8_t)(service + 0x40) && buf[2] == 0x11)
    {
        ok = true;
        if (action == 1)
        {
            for (size_t i = 3; i + 2 <= n; i += 2)
            {
                const uint16_t code = (uint16_t)((buf[i] << 8) | buf[i + 1]);
                if (code == 0x0000) continue; // (the DEM never pads - dtc_check_volvo #3 - kept as a harmless guard)
                char text[14];
                snprintf(text, sizeof(text), "AWD-%04X", code);
                // V11.00.18: the notes are what the P3 bench taught us - only shown on gen 43 (a P1 / P2 code
                // with the same number would get a P3 explanation)
                dtcAdd(text, haldexGeneration == GEN_VOLVO_GEN4 ? volvoG4DtcNote(code) : "");
            }
        }
    }
    else
        snprintf(dtcMessage, sizeof(dtcMessage), "Unexpected reply");
    dtcTapEnd();
    return ok;
}

void volvoDiagPoll()
{
    const bool allowed = liveDiagEnabled && hasCANHaldex && dtcProtoFor(haldexGeneration) == DTC_PROTO_VOLVO_D2 &&
                         !externalDiagActive() && !analyzerMode && !analyzerSerial;
    if (!allowed)
    {
        if (volvoDiagLastGoodMs != 0 && dtcProtoFor(haldexGeneration) == DTC_PROTO_VOLVO_D2)
        {
            receivedHaldexTempC = -128; // stopped reading: show "--", not an old value
        }
        volvoDiagLastGoodMs = 0;
        return;
    }
    if (millis() - volvoDiagLastPollMs < 2000) return;
    volvoDiagLastPollMs = millis();
    if (!dtcTapBegin(VOLVO_G4_DIAG_RESPONSE_ID)) return; // channel busy (web / serial-lab read) - next time
    // read data by local identifier 0x0002: CD 1A A6 00 02 01 -> 1A E6 00 02 <temp> ...
    xQueueReset(udsWebRxQueue);
    twai_message_t m{};
    m.identifier = VOLVO_G4_DIAG_REQUEST_ID;
    m.extd = 1;
    m.data_length_code = 8;
    m.data[0] = 0xCD; // single frame, 5 bytes [bench]
    m.data[1] = VOLVO_G4_DIAG_MODULE; // 0x1A [REA S60R #71]
    m.data[2] = 0xA6; // read data by local ID [bench][WEB]
    m.data[3] = 0x00; // local ID high [bench]
    m.data[4] = 0x02; // local ID 0x0002 = DEM oil temperature [WEB vtl/volvo-ddd]
    m.data[5] = 0x01; // [bench]
    if (canTransmit(CAN_BUS_1, &m))
    {
        const uint32_t deadline = millis() + 300;
        twai_message_t f{};
        while ((int32_t)(deadline - millis()) > 0)
        {
            if (xQueueReceive(udsWebRxQueue, &f, pdMS_TO_TICKS(30)) != pdTRUE) continue;
            // first (or single) frame: [hdr][1A][E6][00][02][temp] ...
            if (f.extd && (f.data[0] & 0x80) && f.data[1] == VOLVO_G4_DIAG_MODULE && f.data[2] == 0xE6 &&
                f.data[3] == 0x00 && f.data[4] == 0x02)
            {
                receivedHaldexTempC = (int16_t)(int8_t)f.data[5]; // reply b5 = oil temp, s8 degC [KM -][WEB][bench][no OEM code]
                volvoDiagLastGoodMs = millis();
                break;
            }
        }
    }
    dtcTapEnd();
    if (volvoDiagLastGoodMs != 0 && millis() - volvoDiagLastGoodMs > 6000)
    {
        receivedHaldexTempC = -128; // no answer for a while
    }
}
