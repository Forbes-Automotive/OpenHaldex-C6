#pragma once
#include "ESP/Defs.h"

// =============================================================================
// Every checksum / check byte the firmware works out, in generation order:
//   VAG PQ   - XOR checksum (Motor_5, Bremse_4 / 5 / 8), LW_1 inverted sum
//   VAG MQB  - VW E2E (CRC-8/AUTOSAR + counter-indexed data ID), Gen5 and Magna,
//              classic 8-byte frames and Magna CAN FD frames
//   GM       - byte sum + constant (0x1E5 steering)
//   Volvo P1 - 0x0340412E steering angle sensor check byte
// Rolling counters and counter "protection" bytes (SAAB 0x160, Ford 0x20F) stay
// with their frames: they are counters, not checksums.
// =============================================================================

struct CanFdFrame; // CAN/CANFD.h

// ----- VAG PQ -----
uint8_t pqXorChecksum(const uint8_t *data, uint8_t first, uint8_t last); // XOR of data[first..last]
uint8_t lw1Checksum(const uint8_t *data);                                // LW_1 b7: 255 - (b0 + b1 + b2 + b3 + b5)

// ----- VAG MQB / Magna: VW E2E -----
uint8_t crc8Autosar(uint8_t *data, uint8_t len);
uint8_t calcChecksum(uint8_t *frame, const uint8_t *idSeq);                     // 8-byte frame: new byte 0
uint8_t calcChecksumLen(const uint8_t *frame, uint8_t len, const uint8_t *idSeq); // same E2E over len bytes (CAN FD frames)
const uint8_t *idSeqFor(uint32_t id);   // data-ID table of a checksummed classic frame, or nullptr
const uint8_t *idSeqForFd(uint32_t id); // data-ID table of a CAN FD frame (CRC over the whole frame), or nullptr
void fdCounterAndCrc(CanFdFrame &f, uint8_t &ctr); // counter into byte 1 (low nibble), CRC over the whole frame into byte 0

// Per-frame shortcuts (not called anywhere at the moment)
uint8_t checksum0A8(uint8_t *frame);
uint8_t checksum0AD(uint8_t *frame);
uint8_t checksum0A7(uint8_t *frame);
uint8_t checksum08A(uint8_t *frame);
uint8_t checksum086(uint8_t *frame);
uint8_t checksum121(uint8_t *frame);
uint8_t checksum110(uint8_t *frame);
uint8_t checksum106(uint8_t *frame);
uint8_t checksum104(uint8_t *frame);
uint8_t checksum116(uint8_t *frame);
uint8_t checksum101(uint8_t *frame);
uint8_t checksum0fd(uint8_t *frame);
uint8_t checksum5be(uint8_t *frame);
uint8_t checksum3be(uint8_t *frame);
uint8_t checksum641(uint8_t *frame);
uint8_t checksum645(uint8_t *frame);
uint8_t checksum65d(uint8_t *frame);
uint8_t checksum392(uint8_t *frame);

// Data-ID tables (16 bytes, indexed by the frame's counter)
extern const uint8_t ID_SEQ_0A8[16];
extern const uint8_t ID_SEQ_0AD[16];
extern const uint8_t ID_SEQ_0A7[16];
extern const uint8_t ID_SEQ_08A[16];
extern const uint8_t ID_SEQ_086[16];
extern const uint8_t ID_SEQ_121[16];
extern const uint8_t ID_SEQ_110[16];
extern const uint8_t ID_SEQ_106[16];
extern const uint8_t ID_SEQ_104[16];
extern const uint8_t ID_SEQ_116[16];
extern const uint8_t ID_SEQ_101[16];
extern const uint8_t ID_SEQ_0fd[16];
extern const uint8_t ID_SEQ_5be[16];
extern const uint8_t ID_SEQ_3be[16];
extern const uint8_t ID_SEQ_641[16];
extern const uint8_t ID_SEQ_645[16];
extern const uint8_t ID_SEQ_65d[16];
extern const uint8_t ID_SEQ_392[16];
extern const uint8_t ID_SEQ_0B1[16];    // Getriebe_17

// ----- GM -----
uint8_t gmSumChecksum(const uint8_t *data, uint8_t constant); // b0 + .. + b5 + constant (0x1E5 steering b7)

// ----- Volvo -----
uint8_t volvoP1SteerSensorCheck(const uint8_t data[8]); // 0x0340412E byte 3
