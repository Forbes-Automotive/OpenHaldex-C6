// Generations 60 / 61 (Gen6) when the firmware is built without their files (the public source):
// every hook the shared code calls is here, doing nothing. With CAN/MagnaID.h present (OH_MAGNA 1)
// this file is empty and CAN/Standalone/VAG_Magna.cpp + CAN/Diag/Magna.cpp supply the real ones.
#include "ESP/Defs.h"

#if !OH_MAGNA
#include "CAN/CANFD.h"
#include "CAN/Checksum.h"
#include "CAN/Standalone/Standalone.h"
#include "CAN/Diag/DiagShared.h"
#include "CAN/Diag/UDS.h"

// ---- frames / passthrough (60 / 61 are refused, but the passthrough hooks still run for every generation) ----
void magnaInit() {}
bool magnaTestActive() { return false; }
bool magnaLabCommand(const char *, const char *) { return false; }
const char *magnaSweepRun(bool, uint8_t, bool, uint8_t, uint16_t) { return "Not in this build"; }
void magnaSweepStop() {}
void magnaSweepInfo(MagnaSweepInfo &info) { info = {}; }
void magnaComputeWindows(uint8_t out[4])
{
  out[0] = 0;
  out[1] = MAGNA_WINDOW_OPEN;
  out[2] = 0;
  out[3] = MAGNA_WINDOW_OPEN;
}
// Called for every generation's car frames: false = not ours, carry on to the normal hold-back (true would forward it)
bool magnaEditCarLock(twai_message_t &) { return false; }
bool magnaCarFdFrame(CanFdFrame &) { return true; }      // forward untouched
void Gen6_Magna_frames10() {}
void Gen6_Magna_frames20() {}
void Gen6_Magna_frames25() {}
void Gen6_Magna_frames100() {}
void Gen6_Magna_frames200() {}
void Gen6_Magna_frames1000() {}
void Gen6_Magna_fd10() {}
void Gen6_Magna_fd20() {}
void Gen6_Magna_fd100() {}
void magnaVinTick() {}
void magnaStockTick() {}
const uint8_t *idSeqForFd(uint32_t) { return nullptr; }
void fdCounterAndCrc(CanFdFrame &f, uint8_t &ctr)
{
  f.data[1] = (uint8_t)((f.data[1] & 0xF0) | (ctr & 0x0F));
  ctr = (uint8_t)((ctr + 1) & 0x0F);
}
void hdxDecodeMagnaStatus(uint32_t, const uint8_t *, uint8_t) {}
void chsDecodeMagnaFd(const CanFdFrame &) {}

// ---- diagnostics / identification ----
bool dtcRunMagna(uint8_t) { return false; }
void magnaDiagPoll() {}
void magnaLivePoll() {}
void magnaUnitRun(uint8_t) {}
void magnaCalRun() {}
void magnaIdentifyBoot() { magnaIdState = MAGNA_ID_NONE; }
void magnaIdentifyPoll() {}
bool magnaIdRequestId(uint32_t, bool) { return false; }
bool magnaNoteBus1(uint32_t, bool, uint8_t, bool) { return false; }
volatile uint8_t magnaUnitRequest = 0;
volatile uint8_t magnaUnitState = MAGNA_UNIT_IDLE;
char magnaUnitMsg[112] = "";
uint8_t magnaUnitCode[2][2] = {{0xFF, 0xFF}, {0xFF, 0xFF}};
#endif
