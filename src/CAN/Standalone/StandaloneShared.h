#pragma once
// Shared by the standalone frame files in this folder (not used outside it).
#include "CAN/Standalone/Standalone.h"
#include "Control/Lock.h"
#include "CAN/CAN.h"      // canSendQuiet (TWAI or MCP2518FD by board)
#include "UI/Analyzer.h"  // analyzerQueueFrame / analyzerQueueFdFrame (our frames show on bus 1 in SavvyCAN)
#include "CAN/Checksum.h"

// Every Haldex-bus transmit goes through these (Standalone.cpp): serial-lab mutes, the frame-edit
// block gate, serial-lab byte overrides (checksum redone), then canSendQuiet on bus 1.
void standaloneTx(twai_message_t &f);
void standaloneTxFd(CanFdFrame &f); // V12.00.0: CAN FD frame (Magna gen 61)
void sendVolvoSaabFrame(uint32_t id, bool isExtended, const uint8_t data[8]); // one 8-byte Volvo / SAAB frame
