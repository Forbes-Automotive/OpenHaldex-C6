#pragma once

#include <OpenHaldexC6_defs.h>

// =============================================================================
// CAN FD backend - board rev 2 (OpenHaldexC6-FD): two MCP2518FD on SPI
// =============================================================================
// The rest of the firmware speaks twai_message_t (8-byte classic frames). On
// the FD board the TWAI peripheral is not wired to anything, so this module
// owns the two MCP2518FD controllers and OpenHaldexC6_can.cpp routes every
// classic transmit / receive through it when canFdActive(). Frames longer than
// 8 bytes (the MQB evo ESP_NEW_* / MOTOR_NEW_* set) never fit twai_message_t;
// they travel as CanFdFrame and are handled by canFdHandleLongFrame() in
// OpenHaldexC6_can.cpp (census, bridge, analyzer accounting).
//
// Driver: pierremolinaro/ACAN2517FD, run in polled mode from our own receive
// tasks (INT pin = "not used" as far as the library is concerned). Its ESP32
// interrupt path spawns a 1 KB handler task per controller that does SPI work,
// which is too thin to trust on the RISC-V C6; instead our parse tasks call
// receive() (which services the controller in the caller's context) and are
// woken by a GPIO edge ISR on the real INT pins, with a 2 ms fallback poll so a
// frame that lands while the previous service is still running is never
// stranded. The library serialises SPI access between tasks itself.
// =============================================================================

struct CanFdFrame
{
  uint32_t id;
  uint8_t ext;  // 29-bit identifier
  uint8_t rtr;  // remote frame (classic only)
  uint8_t fd;   // CAN FD frame (FDF)
  uint8_t brs;  // bit-rate switch in the data phase
  uint8_t len;  // payload bytes: 0..8, 12, 16, 20, 24, 32, 48, 64
  uint8_t data[64];
};

struct CanFdStatus
{
  bool up;              // begin() succeeded and the controller is running
  uint32_t beginError;  // ACAN2517FD::begin() error code (0 = ok)
  uint8_t mode;         // ACAN2517FDSettings::OperationMode
  uint32_t trec;        // CiTREC: REC b0-7, TEC b8-15, EWARN b16, RXWARN b17, TXWARN b18, RXBP b19, TXBP b20, TXBO b21
  uint8_t hwRxOverflow; // controller receive FIFO overflows since last clear
  uint32_t drvRxPeak;   // peak fill of the driver receive buffer
  uint32_t drvTxCount;  // frames waiting in the driver transmit buffer
  uint32_t drvTxPeak;
  uint32_t txDrops;     // tryToSend() refusals (buffer full / invalid)
  uint32_t rxFrames;    // frames handed to the firmware
  uint32_t rxFdFrames;  // of which CAN FD / > 8 bytes
  uint32_t arbKbps;     // actual arbitration bit rate the settings resolved to
  uint32_t dataKbps;    // actual data bit rate
};

bool canFdActive();                 // true once canFdSetup() brought both controllers up
bool canFdSetup();                  // configure SPI + both MCP2518FD from canFdArbKbps/canFdDataFactor
bool canFdRestart(uint16_t arbKbps, uint8_t dataFactor); // stop, re-time, restart both (serial lab FDRATE)
bool canFdTransmit(uint8_t bus, const CanFdFrame &f);     // non-blocking; false when the driver buffer is full
bool canFdReceive(uint8_t bus, CanFdFrame &f, TickType_t wait); // blocks up to `wait` (portMAX_DELAY ok)
bool canFdGetStatus(uint8_t bus, CanFdStatus &out);
void canFdRecover(uint8_t bus);     // leave Restricted Operation after an error burst
bool canFdBusFault(uint8_t bus);    // bus-off / error-passive right now (for isBusFailure)

// Conversions between the classic frame the firmware uses and CanFdFrame.
void canFdFromTwai(const twai_message_t &m, CanFdFrame &f);
bool canFdToTwai(const CanFdFrame &f, twai_message_t &m); // false if it does not fit (len > 8 or FD)

// Pad a payload length up to the next legal CAN FD DLC (9..11 -> 12, ... 49..63 -> 64).
uint8_t canFdPadLen(uint8_t len);
