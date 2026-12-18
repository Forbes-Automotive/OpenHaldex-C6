// Fault codes: the shared result list, the protocol per generation and dtcTask, which runs a read / clear
// with the generation's protocol (UDS.cpp, KWP_TP20.cpp, Ford_KWP.cpp, Volvo_D2.cpp, Magna.cpp) and, between
// requests, the Volvo / Ford / Magna live-data polls and the Magna unit jobs.
// Shared declarations of the diagnostics files: CAN/Diag/DiagShared.h. CAN IDs: CAN/CANID.h.

#include "CAN/Diag/DiagShared.h"

// ---- Fault codes - read / clear for every generation we know how to talk to ----
// The read / clear itself is in each protocol's file (dtcRun* - DiagShared.h).

volatile uint8_t dtcState = DTC_IDLE;
volatile uint8_t dtcRequest = 0;
volatile bool dtcBusy = false;
uint8_t dtcLastAction = 0;
uint8_t dtcCount = 0;
DtcEntry dtcList[DTC_MAX];
char dtcProtocol[24] = "";
char dtcMessage[96] = "";
uint32_t dtcDoneMs = 0;

uint8_t dtcProtoFor(uint8_t gen)
{
    switch (gen)
    {
    case 2:
    case 4:
        return DTC_PROTO_KWP;
    case 50:
    case 51:
    case 52:
    case GEN_LANDROVER_GEN4: // V11.00.13 (dtc_check_ford_lr.md): UDS 0x795 -> 0x79D, default session, no security;
                             // 19 02 <mask> -> 59 02 FF + 4-byte records (<= 32 FL2 / 34 Evoque = 139 B, fits rsp[256]);
                             // 14 FF FF FF -> 54 (another group = NRC 0x31). Same on FL2 and Evoque. Untested on a unit.
    case GEN_VOLVO_SPC_GEN5: // V11.00.13 (dtc_check_volvo): plain UDS 0x738 -> 0x638, 19 02 / 14 FF FF FF, no security
        return DTC_PROTO_UDS;
    case GEN_MAGNA_CAN:
    case GEN_MAGNA_FD:
        return DTC_PROTO_MAGNA;
    case GEN_FORD_KUGA:
        return DTC_PROTO_FORD_KWP;
    case GEN_VOLVO_P2_GEN2:
    case GEN_VOLVO_P2_GEN3:
    case GEN_VOLVO_P1: // V11.00.18 (2026-12-03): the same D2 request (module 0x1A) to the P1.
                       // UNTESTED on a P1 -
                       // module 0x1A and the reply ID (0x01204001 / 0x01004001 / 0x00404001 all accepted) are [INF]
    case GEN_VOLVO_GEN4:
        return DTC_PROTO_VOLVO_D2;
    default:
        return DTC_PROTO_NONE;
    }
}

void dtcAdd(const char *code, const char *detail)
{
    if (dtcCount >= DTC_MAX) return;
    snprintf(dtcList[dtcCount].code, sizeof(dtcList[dtcCount].code), "%s", code);
    snprintf(dtcList[dtcCount].detail, sizeof(dtcList[dtcCount].detail), "%s", detail);
    dtcCount++;
}

// Borrow the /api/uds/read copy-tap on Bus 1 for one reply ID
bool dtcTapBegin(uint32_t respId)
{
    if (udsWebRespId != 0) return false; // a web UDS read / serial-lab request is in flight
    if (udsWebRxQueue == nullptr) udsWebRxQueue = xQueueCreate(8, sizeof(twai_message_t));
    if (udsWebRxQueue == nullptr) return false;
    xQueueReset(udsWebRxQueue);
    udsWebBus = 1;
    udsWebRespId = respId;
    return true;
}

void dtcTapEnd()
{
    udsWebRespId = 0;
}

void dtcUdsStatusText(uint8_t st, char *out, size_t cap)
{
    snprintf(out, cap, "status %02X%s%s%s%s%s", st,
             (st & 0x01) ? ", active" : "",
             (st & 0x08) ? ", stored" : "",
             (st & 0x04) ? ", pending" : "",
             (st & 0x10) ? ", not tested since clear" : "",
             (st & 0x80) ? ", warning lamp" : "");
}

// ===========================================================================
// Fault codes - read / clear for every generation we know how to talk to
// (V11.00.5). One request at a time, run by dtcTask so the web handler never
// blocks. While a request runs (dtcBusy) both live-diag pollers stand down, so
// two testers never talk to the module at once.
//   UDS (ISO-TP)          gens 50 / 51 / 52 (0CQ, 0AY, VAQ) and 46 (Land Rover, 0x795 -> 0x79D) on udsHaldexReqId/RespId:
//                         0x19 02 <mask> read, 0x14 FF FF FF clear
//   KWP2000 over TP2.0    gens 2 / 4 (PQ 7H0 / 1K0, 0BR): 0x18 02 FF 00 read,
//                         0x14 FF 00 clear, VAG 5-digit codes
//   Volvo D2 over CAN     gens 3 / 21 / 43 (P2 DEM, P3 Gen4) and 31 (P1, V11.00.18, untested), module 0x1A:
//                         AE 11 read, AF 11 clear (bench-proven on the P3 unit); replies on 0x01204001 /
//                         0x01004001 / 0x00404001 (the last two since V11.00.18, untested)
//   Ford KWP2000 on CAN   gen 45 (Kuga), 0x761 -> 0x769 ISO-TP: 0x18 00 FF 00 read (2-byte SAE
//                         codes + status), 0x14 FF 00 clear (bench-proven 2026-11-19, V11.00.9)
//   (53 Volvo SPC and 46 Land Rover are under UDS above.)
// Gen 1 is K-line only. 41 / 42 / 44: diagnostic address not known yet.
// ===========================================================================

const char *dtcProtocolForGeneration(uint8_t gen)
{
    switch (dtcProtoFor(gen))
    {
    case DTC_PROTO_UDS:
        return "UDS";
    case DTC_PROTO_KWP:
        return "KWP2000 / TP2.0";
    case DTC_PROTO_VOLVO_D2:
        return "Volvo D2";
    case DTC_PROTO_FORD_KWP:
        return "Ford KWP2000";
    case DTC_PROTO_MAGNA:
        return (gen == GEN_MAGNA_FD) ? "UDS CAN FD, both halves" : "UDS, both halves"; // dtcProtocol[24]
    default:
        return nullptr;
    }
}

void dtcTask(void *arg)
{
    (void)arg;
    while (1)
    {
        if (dtcRequest == 0)
        {
            testerStreamPoll(); // V12.00.1 Gen1 0x6C0 stream / V12.00.2 Gen2 stream time-out (Live Diagnostics on)
            volvoDiagPoll();
            fordDiagPoll();
            magnaIdentifyPoll(); // V12.00.3: Magna identification (Bus 1 held until it answers) / background check
            magnaDiagPoll(); // V12.00.0 / V12.00.3: the unit's own VIN for VIN_01 (both modes) if not read yet
            magnaLivePoll(); // V12.00.0: Magna live data, both halves (Live Diagnostics on)
            if (magnaUnitRequest != 0)
            {
                const uint8_t action = magnaUnitRequest; // V12.00.0: Magna unit bus read / convert
                magnaUnitRequest = 0;
                dtcBusy = true; // the live pollers stand down
                if (action == MAGNA_UNIT_CALIBRATE)
                    magnaCalRun();
                else
                    magnaUnitRun(action);
                dtcBusy = false;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        const uint8_t action = dtcRequest; // 1 = read, 2 = clear
        dtcRequest = 0;
        dtcLastAction = action;
        dtcCount = 0;
        dtcMessage[0] = '\0';
        const uint8_t gen = haldexGeneration;
        const uint8_t proto = dtcProtoFor(gen);
        const char *name = dtcProtocolForGeneration(gen);
        snprintf(dtcProtocol, sizeof(dtcProtocol), "%s", name ? name : "");

        bool ok = false;
        if (proto == DTC_PROTO_NONE)
            snprintf(dtcMessage, sizeof(dtcMessage), "%s", gen == 1 ? "Gen1 is diagnosed over K-line - use VCDS" : "Not available for this generation yet");
        else if (!hasCANHaldex)
            snprintf(dtcMessage, sizeof(dtcMessage), "The Haldex is not on the bus");
        else if (analyzerMode || analyzerSerial)
            snprintf(dtcMessage, sizeof(dtcMessage), "Turn the CAN analyser off first");
        else if (externalDiagActive())
            snprintf(dtcMessage, sizeof(dtcMessage), "A scan tool is connected - use that");
        else
        {
            dtcBusy = true;
            // let the live-diag pollers finish their current request and let go
            const uint32_t waitUntil = millis() + 3000;
            while ((udsPollActive || kwpTp20Connected) && (int32_t)(waitUntil - millis()) > 0)
                vTaskDelay(pdMS_TO_TICKS(50));
            vTaskDelay(pdMS_TO_TICKS(100));
            if (proto == DTC_PROTO_UDS)
            {
                udsApplyDefaultIds(); // V11.00.13: this generation's pair (not whatever the live poller last used)
                ok = dtcRunUds(action);
            }
            else if (proto == DTC_PROTO_KWP)
                ok = dtcRunKwp(action);
            else if (proto == DTC_PROTO_FORD_KWP)
            {
                udsApplyDefaultIds(); // 0x761 / 0x769 unless pinned in the serial lab
                ok = dtcRunFordKwp(action);
            }
            else if (proto == DTC_PROTO_MAGNA)
                ok = dtcRunMagna(action); // both halves, their own IDs
            else
                ok = dtcRunVolvoD2(action);
            dtcBusy = false;
        }
        // (a protocol may leave its own note - V12.00.0 Magna: one half silent / checks not run yet)
        if (ok && action == 2 && dtcMessage[0] == '\0') snprintf(dtcMessage, sizeof(dtcMessage), "Fault codes cleared");
        if (ok && action == 1 && dtcCount == 0 && dtcMessage[0] == '\0') snprintf(dtcMessage, sizeof(dtcMessage), "No fault codes stored");
        dtcDoneMs = millis();
        dtcState = ok ? DTC_DONE : DTC_ERROR;
    }
}
