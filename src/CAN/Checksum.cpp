#include "CAN/Checksum.h"
#include "CAN/CANFD.h" // CanFdFrame

// =============================================================================
// VAG PQ
// =============================================================================

// XOR of data[first..last] - the PQ checksum byte (Motor_5 / Bremse_4 / Bremse_5 b7 over b0-b6, Bremse_8 b0 over b1-b7)
uint8_t pqXorChecksum(const uint8_t *data, uint8_t first, uint8_t last)
{
  uint8_t x = 0;
  for (uint8_t i = first; i <= last; i++)
  {
    x ^= data[i];
  }
  return x;
}

// LW_1 (0x0C2) byte 7: inverted sum over data[0..3] + data[5]
uint8_t lw1Checksum(const uint8_t *data)
{
  return 255 - (data[0] + data[1] + data[2] + data[3] + data[5]);
}

// =============================================================================
// VAG MQB / Magna - VW E2E
// =============================================================================

// ============================================================
//  Core CRC8/AUTOSAR function
// ============================================================
extern uint8_t crc8Autosar(uint8_t *data, uint8_t len)
{
    uint8_t crc = 0xFF;
    for (uint8_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x80)
            {
                crc = (crc << 1) ^ 0x2F;
            }
            else
            {
                crc = (crc << 1);
            }
        }
    }
    return crc ^ 0xFF;
}

// ============================================================
//  Checksum calculator - pass 8-byte frame, returns new B0
//  frame[0] = existing/placeholder checksum (will be replaced)
//  frame[1] = counter byte (lower nibble = alive counter 0-15)
//  frame[2..7] = frame data
// ============================================================
extern uint8_t calcChecksum(uint8_t *frame, const uint8_t *idSeq)
{
    uint8_t counter = frame[1] & 0x0F; // extract alive counter from B1
    uint8_t crcInput[8];

    // VW E2E profile: CRC-8 (0x2F) over B1..B7 with the counter-indexed
    // DataID byte APPENDED last. Verified 2026-09-17 against a real MQB
    // capture: 4,400+ frames on 13 IDs (086 0A7 0A8 0AD 0FD 101 104 106 116
    // 121 392 3BE 641 65D) match 100 % with the DataID last and 0 % with it
    // first. The Gen5 Haldex never rejected the old (wrong) checksum; the
    // VAQ does check at least some frames.
    for (uint8_t i = 1; i < 8; i++)
    {
        crcInput[i - 1] = frame[i]; // B1..B7
    }
    crcInput[7] = idSeq[counter]; // DataID byte last

    return crc8Autosar(crcInput, 8);
}

// V12.00.0: the same VW E2E over a CAN FD frame of len bytes (2..64): CRC-8 (0x2F) over B1..B(len-1)
// with the counter-indexed DataID byte LAST. The Magna's FD frames are checked over their whole length.
extern uint8_t calcChecksumLen(const uint8_t *frame, uint8_t len, const uint8_t *idSeq)
{
    if (len < 2 || len > 64)
    {
        return 0;
    }
    uint8_t crcInput[64];
    for (uint8_t i = 1; i < len; i++)
    {
        crcInput[i - 1] = frame[i]; // B1..B(len-1)
    }
    crcInput[len - 1] = idSeq[frame[1] & 0x0F]; // DataID byte last
    return crc8Autosar(crcInput, len);
}

// ============================================================
//  Convenience wrappers per message
// ============================================================
extern uint8_t checksum0A8(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_0A8);
}

extern uint8_t checksum0AD(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_0AD);
}

extern uint8_t checksum0A7(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_0A7);
}

extern uint8_t checksum08A(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_08A);
}

extern uint8_t checksum086(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_086);
}

extern uint8_t checksum121(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_121);
}

extern uint8_t checksum110(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_110);
}

extern uint8_t checksum106(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_106);
}

extern uint8_t checksum104(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_104);
}

extern uint8_t checksum116(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_116);
}

extern uint8_t checksum101(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_101);
}

extern uint8_t checksum0fd(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_0fd);
}

extern uint8_t checksum5be(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_5be);
}

extern uint8_t checksum3be(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_3be);
}

extern uint8_t checksum641(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_641);
}

extern uint8_t checksum645(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_645);
}

extern uint8_t checksum65d(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_65d);
}

extern uint8_t checksum392(uint8_t *frame)
{
    return calcChecksum(frame, ID_SEQ_392);
}

/*
These are all for Gen5 checksum:
Calculation see specifications 'Communication Security for FlexRay and CAN'
From MQB and MLBevo: "Calculation see specifications 'End-to-End Communication Security'"
Final values see accompanying document "S-PDU Identification Sequences"
 */
// CAN ID 0x0A8 - Motor_12
const uint8_t ID_SEQ_0A8[16] = {
    0x52, 0x8C, 0x50, 0xEE, 0x4F, 0xA6, 0xCC, 0xCF,
    0x7D, 0x2F, 0x98, 0x6B, 0x27, 0x41, 0x9F, 0x93};

// CAN ID 0x0AD - Getriebe_11
const uint8_t ID_SEQ_0AD[16] = {
    0x3F, 0x69, 0x39, 0xDC, 0x94, 0xF9, 0x14, 0x64,
    0xD8, 0x6A, 0x34, 0xCE, 0xA2, 0x55, 0xB5, 0x2C};

// CAN ID 0x0A7 - Motor_11
const uint8_t ID_SEQ_0A7[16] = {
    0xd2, 0x3d, 0xcd, 0x28, 0x4c, 0x14, 0x22, 0x4b,
    0x24, 0xac, 0xfa, 0x55, 0x66, 0x80, 0x0d, 0x6c};

// CAN ID 0x08A - ESP_14
const uint8_t ID_SEQ_08A[16] = {
    0xd4, 0xd4, 0xd4, 0xd4, 0xd4, 0xd4, 0xd4, 0xd4,
    0xd4, 0xd4, 0xd4, 0xd4, 0xd4, 0xd4, 0xd4, 0xd4};

// CAN ID 0x086 - LWI_01
const uint8_t ID_SEQ_086[16] = {
    0x86, 0x86, 0x86, 0x86, 0x86, 0x86, 0x86, 0x86,
    0x86, 0x86, 0x86, 0x86, 0x86, 0x86, 0x86, 0x86};

// CAN ID 0x121 - MOTOR_20
const uint8_t ID_SEQ_121[16] = {
    0xe9, 0x65, 0xae, 0x6b, 0x7b, 0x35, 0xe5, 0x5f,
    0x4e, 0xc7, 0x86, 0xa2, 0xbb, 0xdd, 0xeb, 0xb4};

// CAN ID 0x110 - ESP_10
const uint8_t ID_SEQ_110[16] = {
    0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac,
    0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac};

// CAN ID 0x106 - ESP_05
const uint8_t ID_SEQ_106[16] = {
    0x07, 0x07, 0x07, 0x07, 0x07, 0x07, 0x07, 0x07,
    0x07, 0x07, 0x07, 0x07, 0x07, 0x07, 0x07, 0x07};

// CAN ID 0x104 - EPB_01
const uint8_t ID_SEQ_104[16] = {
    0x05, 0x05, 0x05, 0x05, 0x05, 0x05, 0x05, 0x05,
    0x05, 0x05, 0x05, 0x05, 0x05, 0x05, 0x05, 0x05};

// CAN ID 0x116 - ESP_10
const uint8_t ID_SEQ_116[16] = {
    0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac,
    0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac, 0xac};

// CAN ID 0x101 - ESP_02
const uint8_t ID_SEQ_101[16] = {
    0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa,
    0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0xaa};

// CAN ID 0x0fd - ESP_21
const uint8_t ID_SEQ_0fd[16] = {
    0xb4, 0xef, 0xf8, 0x49, 0x1e, 0xe5, 0xc2, 0xc0,
    0x97, 0x19, 0x3c, 0xc9, 0xf1, 0x98, 0xd6, 0x61};

// CAN ID 0x5be - ESP_23
const uint8_t ID_SEQ_5be[16] = {
    0xc9, 0x21, 0x6f, 0x63, 0xd2, 0x42, 0x6a, 0x77,
    0x4a, 0x3d, 0xb0, 0x62, 0x9f, 0x38, 0xcd, 0x5c};

// CAN ID 0x3be - MOTOR_14
const uint8_t ID_SEQ_3be[16] = {
    0x1f, 0x28, 0xc6, 0x85, 0xe6, 0xf8, 0xb0, 0x19,
    0x5b, 0x64, 0x35, 0x21, 0xe4, 0xf7, 0x9c, 0x24};

// CAN ID MOTOR_CODE_01 - 0x641
const uint8_t ID_SEQ_641[16] = {
    0x47, 0x47, 0x47, 0x47, 0x47, 0x47, 0x47, 0x47,
    0x47, 0x47, 0x47, 0x47, 0x47, 0x47, 0x47, 0x47};

// CAN ID ESP_20 - 0x645
const uint8_t ID_SEQ_645[16] = {
    0xac, 0xb3, 0xab, 0xeb, 0x7a, 0xe1, 0x3b, 0xf7,
    0x73, 0xba, 0x7c, 0x9e, 0x06, 0x5f, 0x02, 0xd9};

// CAN ID ESP_20 - 0x65d
const uint8_t ID_SEQ_65d[16] = {
    0xac, 0xb3, 0xab, 0xeb, 0x7a, 0xe1, 0x3b, 0xf7,
    0x73, 0xba, 0x7c, 0x9e, 0x06, 0x5f, 0x02, 0xd9};

// CAN ID 0x392 - ESP_07
const uint8_t ID_SEQ_392[16] = {
    0x91, 0x91, 0x91, 0x91, 0x91, 0x91, 0x91, 0x91,
    0x91, 0x91, 0x91, 0x91, 0x91, 0x91, 0x91, 0x91};

// CAN ID 0x0B1 - Getriebe_17 (from real MQB car logs: every one of 2,769 frames matches)
const uint8_t ID_SEQ_0B1[16] = {
    0xE1, 0x9E, 0xC2, 0xE9, 0x48, 0x98, 0xF5, 0xB6,
    0x47, 0x83, 0x26, 0x45, 0x9A, 0x10, 0x7B, 0x1C};

// Checksummed frames: map a CAN ID to its ID sequence so an overridden byte can
// have its CRC recomputed. IDs absent here carry no checksum.
const uint8_t *idSeqFor(uint32_t id)
{
  switch (id)
  {
  case MOTOR_12:
    return ID_SEQ_0A8;
  case GETRIEBE_11:
    return ID_SEQ_0AD;
  case MOTOR_11:
    return ID_SEQ_0A7;
  case ESP_14:
    return ID_SEQ_08A;
  case LWI_01:
    return ID_SEQ_086;
  case MOTOR_20:
    return ID_SEQ_121;
  case MQB_110_ID:
    return ID_SEQ_110;
  case ESP_05:
    return ID_SEQ_106;
  case EPB_01:
    return ID_SEQ_104;
  case ESP_10:
    return ID_SEQ_116;
  case ESP_02:
    return ID_SEQ_101;
  case ESP_21:
    return ID_SEQ_0fd;
  case ESP_23:
    return ID_SEQ_5be;
  case MOTOR_14:
    return ID_SEQ_3be;
  case MOTOR_CODE_01:
    return ID_SEQ_641;
  case MQB_645_ID:
    return ID_SEQ_645;
  case ESP_20:
    return ID_SEQ_65d;
  case ESP_07:
    return ID_SEQ_392;
  case GETRIEBE_17:
    return ID_SEQ_0B1; // V12.00.0 Getriebe_17 (Magna)
#if OH_MAGNA
  case EVO_26C:
    return ID_SEQ_26C;
#endif
  default:
    return nullptr;
  }
}

// =============================================================================
// GM
// =============================================================================

// 0x1E5 steering frame byte 7: the sum of bytes 0-5 plus a per-bus constant (wraps at 256)
uint8_t gmSumChecksum(const uint8_t *data, uint8_t constant)
{
  return static_cast<uint8_t>(data[0] + data[1] + data[2] + data[3] + data[4] + data[5] + constant);
}

// =============================================================================
// Volvo
// =============================================================================

// 0x0340412E byte 3, the steering angle sensor's check byte. From all 26,820
// logged frames (V50 and C30, every one fits):
//   byte 3 = 0x02 - (byte 0 with its two nibbles swapped + byte 1 bit 7
//                    + byte 4 + byte 5 + byte 6 + byte 7)       (wraps at 256)
// with 0x04 instead of 0x02 when byte 0 bit 6 (the angle direction) is set.
// Bytes 1-2 (the fine steering rate) are not in it, apart from byte 1's sign bit.
uint8_t volvoP1SteerSensorCheck(const uint8_t data[8])
{
  uint8_t byte0Swapped = (uint8_t)(((data[0] & 0x0F) << 4) | (data[0] >> 4)); // byte 0 with its nibbles swapped
  uint8_t base = VOLVO_P1_STEER_CHECK_BASE;                                  // 0x02
  if (data[0] & (1 << 6))
  {
    base = VOLVO_P1_STEER_CHECK_BASE + 2; // byte 0 bit 6 set (the other steering direction): 0x04
  }
  uint8_t total = byte0Swapped;  // adds up in a byte, so it wraps at 256 by itself
  total = total + (data[1] & 0x80); // byte 1 sign bit only
  total = total + data[4];
  total = total + data[5];
  total = total + data[6];
  total = total + data[7];
  return (uint8_t)(base - total);
}
