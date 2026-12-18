#pragma once

#include "ESP/Defs.h"

namespace OpenHaldexC6
{
    class UDS
    {
    public:
        // rxQueue: when given, responses are read from this queue (filled by a
        // copy-tap in the parse task for that bus) instead of the TWAI driver,
        // so the helper never competes with the gateway for frames. Only the
        // bench/no-bridge case should leave it null.
        explicit UDS(uint8_t canBus = CAN_BUS_0, QueueHandle_t rxQueue = nullptr); // CAN_BUS_0 / CAN_BUS_1 (V11.00.19)

        // requestId: ECU request listener, usually 0x7E0 (physical) for VW
        // responseId: ECU response source, usually 0x7E8 for VW
        bool sendRequest(uint32_t requestId,
                         uint32_t responseId,
                         const uint8_t *requestData,
                         size_t requestLen,
                         uint8_t *responseBuf,
                         size_t &responseLen,
                         uint32_t timeoutMs = 2000);

        bool readDataByIdentifier(uint32_t requestId,
                                  uint32_t responseId,
                                  uint16_t did,
                                  uint8_t *dataOut,
                                  size_t &dataOutLen,
                                  uint32_t timeoutMs = 2000);

        bool diagnosticSessionControl(uint32_t requestId,
                                      uint32_t responseId,
                                      uint8_t sessionType,
                                      uint32_t timeoutMs = 1500);

    private:
        bool sendSingleFrame(uint32_t canId, const uint8_t *payload, uint8_t length);
        bool sendFirstFrame(uint32_t canId, const uint8_t *payload, uint16_t length);
        bool sendConsecutiveFrame(uint32_t canId, const uint8_t *payload, uint8_t sequenceCounter, uint8_t length);
        bool sendFlowControl(uint32_t canId, uint8_t flowStatus, uint8_t blockSize, uint8_t stMin);
        bool receiveFrame(twai_message_t &frame, uint32_t timeoutMs);

        uint8_t _canBus; // CAN_BUS_0 / CAN_BUS_1
        QueueHandle_t _rxQueue;
    };

    // Known VW-DSG and Haldex USAGE constants (for reference).
}

// UDS MQB diagnostic polling task (Gen 5 only).
// Sends requests to 0x771 on Bus 1; reads responses from udsRxQueue
// (parseCANHdx routes 0x779 frames there when udsRxQueue != nullptr).
void udsMQBTask(void *arg);

// KWP2000-over-VW-TP2.0 diagnostic task (Gen2 / Gen4 PQ Haldex).
// Opens a TP2.0 channel to the AWD module (see KWP_TP20_* in CAN/CANID.h), starts a
// KWP session and sweeps measuring-block groups, dumping the raw response bytes
// into kwpTp20RawDump for capture. Frames are routed via tp20RxQueue.
void kwpTp20Task(void *arg);

// Gen2 SecurityAccess (V11.00.10): forget a saved key refusal so the login is tried once more.
void gen2LoginReset();

// Fault codes - read / clear (V11.00.5). The API sets dtcRequest (1 = read,
// 2 = clear); dtcTask runs it with the protocol for the live generation (UDS,
// KWP2000 over TP2.0, or Volvo D2) and fills the results below. While dtcBusy
// the live-diag pollers stand down.
enum
{
    DTC_IDLE = 0,
    DTC_BUSY,
    DTC_DONE,
    DTC_ERROR,
};
#define DTC_MAX 48 // V12.00.0: was 24 - the Magna reports two halves into one list
struct DtcEntry
{
    char code[14];   // e.g. "U0121-00", "01312", "AWD-0015"
    char detail[64]; // status / note
};
extern volatile uint8_t dtcState;
extern volatile uint8_t dtcRequest;
extern volatile bool dtcBusy;
extern uint8_t dtcLastAction; // 1 = read, 2 = clear
extern uint8_t dtcCount;
extern DtcEntry dtcList[DTC_MAX];
extern char dtcProtocol[24];
extern char dtcMessage[96];
extern uint32_t dtcDoneMs;
const char *dtcProtocolForGeneration(uint8_t gen); // nullptr = not available for that generation
void dtcTask(void *arg);
bool testerStreamRx(const twai_message_t &m); // Gen1 0x6C1-0x6C4 / Gen2 0x6C9-0x6CD: true = our stream, keep it off Bus 0
void testerStreamTick();   // Gen2: sends 0x6C8 = 01 every 20 ms while a stream start is armed (standaloneFramesTask)

// V12.00.0: one UDS request / reply on Bus 1 with explicit IDs (29-bit above 0x7FF), classic or CAN FD
// frames (sendFd: FD board only), ISO-TP single / multi frame, 0x78 responsePending. One at a time
// (mutex) - the serial lab, the fault-code reader and the Magna VIN read share it.
// 0 = reply in rsp / rspLen; -1 another read in flight, -2 live poller owns the channel, -3 no queue,
// -4 send failed, -5 bad request length, -6 timeout, -7 busy (mutex).
// V12.00.0 Magna unit bus (classic <-> CAN FD, for units moved between cars): the API sets magnaUnitRequest,
// dtcTask runs it and leaves the result in magnaUnitState / magnaUnitMsg.
enum
{
    MAGNA_UNIT_READ = 1,       // read which bus each half runs
    MAGNA_UNIT_TO_CLASSIC = 2, // set both halves to classic CAN, then generation 60
    MAGNA_UNIT_TO_FD = 3,      // set both halves to CAN FD, then generation 61
    MAGNA_UNIT_CALIBRATE = 4,  // the unit's own clutch learns, both halves
};
enum
{
    MAGNA_UNIT_IDLE = 0,
    MAGNA_UNIT_BUSY,
    MAGNA_UNIT_DONE,
    MAGNA_UNIT_ERROR,
};
extern volatile uint8_t magnaUnitRequest;
extern volatile uint8_t magnaUnitState;
extern char magnaUnitMsg[112];
extern uint8_t magnaUnitCode[2][2]; // [half][0] = factory code, [1] = set code (0xFF = not read)

int udsBusTransact(uint32_t reqId, uint32_t rspId, bool sendFd, const uint8_t *req, size_t reqLen,
                   uint8_t *rsp, size_t cap, size_t &rspLen, uint32_t timeoutMs);
