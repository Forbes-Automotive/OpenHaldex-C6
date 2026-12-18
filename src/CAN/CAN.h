#pragma once

#include "ESP/Defs.h"
#include "CAN/CANFD.h" // CanFdFrame + the MCP2518FD backend (board rev 2, V11.00.19)

// CAN is three files (V11.00.14):
//   CAN/CAN.cpp  shared: driver set-up, recovery, transmit, census, loop test, 0x6B0 broadcast
//   CAN/Chassis.cpp  Bus 0 - chassis: setupCHS(), chassis decode per generation, parseCANChs()
//   CAN/Haldex.cpp  Bus 1 - Haldex:  setupHDX(), feedback decode per generation, parseCANHdx()

// ---- Setup ----
void setupCAN(); // TWAI board: bus speed for the generation, then setupCHS() + setupHDX(). FD board: canFdSetup()
void setupCHS(); // install + start controller 0 (chassis)
void setupHDX(); // install + start controller 1 (Haldex)
void canInstallBus(uint8_t controllerId, int txPin, int rxPin, twai_handle_t *bus); // shared driver settings

// ---- Serial-lab raw monitor (UI/SerialLab.cpp, bench) ----
// Copies a received frame to the lab's MON queue when its ID is watched. Returns true when the ID was
// named explicitly (MON <id>): the caller then keeps it off the other bus - it is the bench host's own
// diagnostic traffic, like the UDS / TP2.0 taps.
bool labMonTap(const twai_message_t &m, uint8_t bus);
// FDMON (V11.00.19, from the 12.00.x FD tree): every received frame, classic and CAN FD, both boards,
// queued for the lab task as RX,<t_us>,<bus>,<id>,<ext>,<fd>,<len>,<hex>. Cheap when FDMON is off.
void labFdMonTap(uint8_t bus, uint32_t id, bool extd, bool fd, uint8_t len, const uint8_t *data);

// ---- Tasks ----
void broadcastOpenHaldex(void *arg);
void parseCANChs(void *arg);
void parseCANHdx(void *arg);
void canBusRecovery();

// Counted transmit: firmware transmits on the bridge and diagnostic paths go
// through here so a failed send (TX queue still full after the 10 ms wait,
// driver stopped / bus-off) is tallied in canTxDropBus0/1 instead of vanishing.
// Returns true when the frame was queued.
// V11.00.19: `bus` is CAN_BUS_0 / CAN_BUS_1 (was a twai_handle_t). Native TWAI on board
// rev 1, MCP2518FD on rev 2 - decided in CAN/CAN.cpp, never by the caller.
bool canTransmit(uint8_t bus, const twai_message_t *msg);                        // counted, 10 ms wait
bool canTransmitTimeout(uint8_t bus, const twai_message_t *msg, TickType_t wait); // counted, own wait
bool canSendQuiet(uint8_t bus, const twai_message_t *msg, TickType_t wait);       // NOT counted (standalone sets, wait 0)
bool canTransmitFd(uint8_t bus, const CanFdFrame &f);                            // may be CAN FD / > 8 bytes (FD board)
// V12.00.3: while haldexBusHeld() (a Magna may be fitted and has not answered yet) every Bus 1 frame but the Magna's
// identification requests is dropped quietly in canSendQuiet / canTransmitFd and counted here.
extern volatile uint32_t canHeldBus1;
void canHoldBypass(bool on); // serial lab only: frames this task sends between on / off ignore the hold (bench raw TX)
// Receive one classic frame. FD board: long / CAN FD frames are handled in here (census,
// FDMON, analyzer, lab diag queue, bridge) and skipped, so callers only see classic frames.
bool canReceive(uint8_t bus, twai_message_t &m, TickType_t wait);

// ---- Shared by the CHS and HDX receive tasks ----
bool canLoopTestCatch(const twai_message_t &m, uint8_t rxBus); // true = loop-test frame, swallow it
void chsRxCensus(const twai_message_t &m);                      // Bus 0 per-ID tally (CAN Test card)
void hdxRxCensus(const twai_message_t &m);                      // Bus 1 per-ID tally (serial lab RXIDS)
