#pragma once
// What the diagnostics files (CAN/Diag/*.cpp) share with each other - not for use outside CAN/Diag.
// The public diagnostics API is CAN/Diag/UDS.h.

#include "CAN/Diag/UDS.h"
#include "CAN/CAN.h" // canTransmit

using namespace OpenHaldexC6;

// Fault-code protocol per generation (dtcProtoFor)
enum
{
    DTC_PROTO_NONE = 0,
    DTC_PROTO_UDS,
    DTC_PROTO_KWP,
    DTC_PROTO_VOLVO_D2,
    DTC_PROTO_FORD_KWP, // V11.00.9: Ford Kuga
    DTC_PROTO_MAGNA,    // V12.00.0: Magna TorquSplit - UDS on both halves (29-bit, classic or CAN FD)
};

// DTC.cpp - the fault-code list
uint8_t dtcProtoFor(uint8_t gen);
void dtcAdd(const char *code, const char *detail);
bool dtcTapBegin(uint32_t respId);
void dtcTapEnd();
void dtcUdsStatusText(uint8_t st, char *out, size_t cap);

// UDS.cpp
int dtcIsoTp(const uint8_t *req, uint8_t reqLen, uint8_t *rsp, size_t cap, size_t &n, uint32_t timeoutMs);
bool dtcRunUds(uint8_t action);

// KWP_TP20.cpp
bool dtcRunKwp(uint8_t action);

// Ford_KWP.cpp
bool dtcRunFordKwp(uint8_t action);
void fordDiagPoll();

// TesterStream.cpp (V12.00.1 Gen1, V12.00.2 Gen2)
void testerStreamPoll();
bool gen2StreamRunning();
void gen2InfoCtrlArm(uint32_t ms);
void gen2InfoCtrlDisarm();

// Volvo_D2.cpp
bool dtcRunVolvoD2(uint8_t action);
void volvoDiagPoll();

// Magna.cpp
bool dtcRunMagna(uint8_t action);
void magnaDiagPoll();
void magnaLivePoll();
void magnaUnitRun(uint8_t action);
void magnaCalRun();
