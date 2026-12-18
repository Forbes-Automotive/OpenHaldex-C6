// GM standalone frames: Vauxhall / Opel Insignia FDCM (41, Haldex Gen4.1, dual bus)
// Shared send helpers and the scheduler: CAN/Standalone/Standalone.cpp. CAN IDs: CAN/CANID.h.

#include "CAN/Standalone/StandaloneShared.h"

// Gen4.1 (GM/SAAB) Standalone Frames
// VIN: W0LGS8EF2B1064055  (digits 10..17 = "B1064055")
//
// Simulation scenario: bench test simulating a running car at high load.
//   Driven (front) wheels:     ~20 km/h
//   Non-driven (rear) wheels:  ~15 km/h
//   Engine:                    2000 rpm, running, high torque, ~80% pedal override
//   Brakes / handbrake:        OFF
//   Steering angle:            0 deg (straight), Calibrated
//   Ignition:                  Run (Run/Crank active)
//   Transmission:              D, 3rd gear, TCC Locked, Engaged Forward
//   Validity bits:             0 = Valid  (REMINDER: 1 = Invalid)
//   Virtual Device Avail bits: 1 = Available
//
// Wheel pulse model: 30 mm per pulse, 2 us per timestamp tick.
//   Driven     ~20 km/h -> +4 pulses, +10800 ticks per 10 ms
//   Non-driven ~15 km/h -> +3 pulses, +10800 ticks per 10 ms
//   Sequence Number shared L/R per packet (spec: samples within 0.5 ms).
//   Timestamp Rollover Counter increments each time the 16-bit timestamp wraps.
//   Reset Occurred held True for ~200 ms after power-up, then cleared.
//
// Bucket mapping (spec rate -> scheduler bucket):
//   10 ms:   0x0C1, 0x0C5, 0x0F1, 0x180 (Bus1 SAS), 0x0C9 (spec 12.5ms)
//   20 ms:   0x1CE, 0x1E9, 0x1F5 (spec 25ms)
//   25 ms:   0x2F9 (spec 50ms)
//   100 ms:  0x1F1
//   200 ms:  0x3F1 (spec 250ms), 0x4C1 (spec 500ms)
//   1000 ms: 0x4E1, 0x120 Bus0 (Vehicle_Odometer_HS)
//
// RX (received from Haldex / other modules, not transmitted):
//   0x1CC - Secondary Axle Status
//   0x1CF - Secondary Axle General Information
//   0x1D0 - Front Axle Status
//   0x1D1 - Rear Axle Status

// --- Gen41 simulation state (shared across the 10 ms frames) ---
static uint8_t gen41Seq = 0;          // 2-bit sequence number, same L/R per packet
static uint16_t gen41Frame10Cnt = 0; // frames since power-up (10 ms bucket)

// Driven (front) wheels - ~20 km/h
static uint16_t gen41DrvLPulse = 0;
static uint16_t gen41DrvRPulse = 0;
static uint16_t gen41DrvLTs = 0;
static uint16_t gen41DrvRTs = 0;
static uint8_t gen41DrvLRoll = 0;
static uint8_t gen41DrvRRoll = 0;

// Non-driven (rear) wheels - ~15 km/h
static uint16_t gen41NdrvLPulse = 0;
static uint16_t gen41NdrvRPulse = 0;
static uint16_t gen41NdrvLTs = 0;
static uint16_t gen41NdrvRTs = 0;
static uint8_t gen41NdrvLRoll = 0;
static uint8_t gen41NdrvRRoll = 0;

// Alive Rolling Counts (2-bit) per message
static uint8_t gen41ThrottleArc = 0; // 0x0C9 Driver Throttle Override Detection ARC
static uint8_t gen41BrakeArc = 0;    // 0x0F1 Brake Pedal Position ARC
static uint8_t gen41Frame1e9Counter = 0;  // 0x1E9 4-step rolling counter: B6=(ctr<<5)

struct Gen41ReplayState
{
  uint8_t step;
  uint8_t mask;
};

static Gen41ReplayState gen41Frame130State = {0U, 0x03U};
static Gen41ReplayState gen41Frame330State = {0U, 0x07U};
static Gen41ReplayState gen41Frame2c3State = {0U, 0x03U};
static Gen41ReplayState gen41Frame230State = {0U, 0x07U};

// 0x230 (Bus0) — 8-state synchronized replay table covering 86% of OEM frames.
static const uint8_t gen41Frame230B1[8] = {0x00, 0x10, 0x00, 0x10, 0x00, 0x10, 0x00, 0x10};
static const uint8_t gen41Frame230B2[8] = {0x00, 0x01, 0x10, 0x11, 0x20, 0x21, 0x30, 0x31};
static const uint8_t gen41Frame230B3[8] = {0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00};
static const uint8_t gen41Frame230B6[8] = {0x00, 0x00, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F};
static const uint8_t gen41Frame230B7[8] = {0x00, 0x00, 0xFF, 0xFF, 0xFE, 0xFE, 0xFD, 0xFD};

// 0x130 (Bus1) - Multi-axis inertial sensor. Checksum = sum(D0..D5) + 0x26 (D6 excluded).
static const uint8_t gen41Frame130Bus1Tbl[4][8] = {
    {0x00, 0x0E, 0x10, 0x03, 0xFF, 0x20, 0x09, 0x6E},
    {0x20, 0x0F, 0x10, 0x03, 0xFF, 0x40, 0x09, 0xAF},
    {0x40, 0x10, 0x10, 0x03, 0xFF, 0xC0, 0x0A, 0x50},
    {0x60, 0x11, 0x10, 0x00, 0x00, 0x20, 0x08, 0xCF},
};

// 0x330 Bus1: two 12-bit signed acceleration-like values in D0:D1 and D2:D3.
static const uint8_t gen41Frame330Bus1Tbl[8][4] = {
    {0x00, 0x00, 0x00, 0x00},
    {0x00, 0x00, 0x0F, 0xFD},
    {0x00, 0x00, 0x00, 0x00},
    {0x00, 0x00, 0x00, 0x03},
    {0x00, 0x00, 0x00, 0x00},
    {0x00, 0x03, 0x00, 0x00},
    {0x00, 0x00, 0x00, 0x00},
    {0x0F, 0xFD, 0x00, 0x00},
};

static const uint16_t gen41Frame2c3WheelSpeedTbl[4] = {
    0x0A8C,
    0x0A8A,
    0x0A8E,
    0x0A8C,
};

static volatile uint16_t gen41LastWheelSpeed2c3 = 0x0A8C;

// Bus0 mirrors these from Bus1 payload generation with dedicated per-ID timing.
portMUX_TYPE gen41Bus0CacheMux = portMUX_INITIALIZER_UNLOCKED;
twai_message_t gen41Bus0CacheC1;
twai_message_t gen41Bus0CacheC5;
bool gen41Bus0CacheValidC1 = false;
bool gen41Bus0CacheValidC5 = false;

// 0x1E5 PPEI Steering Wheel Angle (GMW8762, DLC=8, 10 ms cadence)
static int16_t gen41SwaAngleRaw = 1;
static uint8_t gen41SwaArc = 0;
static uint8_t gen41SwaPhase = 0;

static constexpr int16_t kSwaRateWobble[8] = {0, +2, 0, -3, 0, +2, +4, -5};
static constexpr uint8_t kSwaAgeBus0[4] = {0x02, 0x02, 0x03, 0x01};
static constexpr uint8_t kSwaAgeBus1[4] = {0xFB, 0xFB, 0xFC, 0xFA};

static uint8_t gen41TakeReplayIndex(Gen41ReplayState &state)
{
  const uint8_t idx = static_cast<uint8_t>(state.step & state.mask);
  state.step = static_cast<uint8_t>((state.step + 1U) & state.mask);
  return idx;
}

static void gen41SwaAdvanceWobble()
{
  gen41SwaPhase++;
  if ((gen41SwaPhase & 0x07U) == 0U)
  {
    if (gen41SwaPhase & 0x08U)
      gen41SwaAngleRaw++;
    else
      gen41SwaAngleRaw--;
  }
  gen41SwaArc = static_cast<uint8_t>((gen41SwaArc + 1U) & 0x03U);
}

static void gen41Build1e5(twai_message_t &frame, bool bus1)
{
  const uint16_t angleBits = static_cast<uint16_t>(gen41SwaAngleRaw);
  const int16_t rate = kSwaRateWobble[gen41SwaPhase & 0x07U];
  const uint16_t rateBits = static_cast<uint16_t>(rate) & 0x0FFFU;

  const uint8_t status = bus1 ? 0x4FU : 0x4CU;
  const uint8_t marker = bus1 ? 0xFFU : 0x00U;
  const uint8_t epvK = bus1 ? 0x5BU : 0x5DU;
  const uint8_t age = bus1 ? kSwaAgeBus1[gen41SwaPhase & 0x03U]
                           : kSwaAgeBus0[gen41SwaPhase & 0x03U];

  frame.identifier = GM_STEERING_ANGLE_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;

  frame.data[0] = status;
  frame.data[1] = static_cast<uint8_t>((angleBits >> 8) & 0xFFU);
  frame.data[2] = static_cast<uint8_t>(angleBits & 0xFFU);
  frame.data[3] = static_cast<uint8_t>(((gen41SwaArc & 0x03U) << 5) | 0x10U | ((rateBits >> 8) & 0x0FU));
  frame.data[4] = static_cast<uint8_t>(rateBits & 0xFFU);
  frame.data[5] = marker;
  frame.data[6] = age;
  frame.data[7] = gmSumChecksum(frame.data, epvK);
}

static void gen41Build180(twai_message_t &frame)
{
  const uint16_t angleBits = static_cast<uint16_t>(gen41SwaAngleRaw);
  const int16_t rate = kSwaRateWobble[gen41SwaPhase & 0x07U];
  const uint16_t rateBits = static_cast<uint16_t>(rate) & 0x0FFFU;
  const uint8_t arc = gen41SwaArc & 0x03U;
  const uint8_t d2 = static_cast<uint8_t>(angleBits & 0xFFU);

  frame.identifier = GM_STEERING_180_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;

  frame.data[0] = 0x4EU;
  frame.data[1] = static_cast<uint8_t>((angleBits >> 8) & 0xFFU);
  frame.data[2] = d2;
  frame.data[3] = static_cast<uint8_t>(0x80U | (arc << 5) | ((rateBits >> 8) & 0x0FU));
  frame.data[4] = static_cast<uint8_t>(rateBits & 0xFFU);
  frame.data[5] = 0xFFU;
  frame.data[6] = static_cast<uint8_t>((0U - d2 - arc) & 0xFFU);
  frame.data[7] = 0x00U;
}

static bool gen41PeriodicDue(uint32_t &lastMs,
                                      uint32_t nowMs,
                                      uint32_t periodMs,
                                      uint32_t firstDelayMs)
{
  if (lastMs == 0U)
  {
    if (nowMs < firstDelayMs)
    {
      return false;
    }
    lastMs = nowMs;
    return true;
  }

  if ((nowMs - lastMs) < periodMs)
  {
    return false;
  }

  lastMs = nowMs;
  return true;
}

static uint8_t gen41WheelStatusByte(uint8_t roll, uint8_t seq,
                                              uint8_t resetOccurred,
                                              uint16_t pulse)
{
  return (uint8_t)(((roll & 0x3) << 6) |
                   ((seq & 0x3) << 4) |
                   ((resetOccurred & 0x1) << 3) |
                   ((pulse >> 8) & 0x3));
}

void gen41StepWheel(uint16_t &pulse, uint16_t &ts, uint8_t &roll,
                      uint16_t pulseInc, uint16_t tsInc)
{
  pulse = (uint16_t)((pulse + pulseInc) & 0x3FF);
  uint32_t newTs = (uint32_t)ts + (uint32_t)tsInc;
  if (newTs > 0xFFFF)
  {
    roll = (uint8_t)((roll + 1) & 0x3);
  }
  ts = (uint16_t)(newTs & 0xFFFF);
}

void Gen41_frames10()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  const uint16_t spdMod = 15;
  gen41StepWheel(gen41DrvLPulse, gen41DrvLTs, gen41DrvLRoll, 2, (uint16_t)(13000 + spdMod * 100));
  gen41StepWheel(gen41DrvRPulse, gen41DrvRTs, gen41DrvRRoll, 2, (uint16_t)(13000 + spdMod * 100));
  gen41StepWheel(gen41NdrvLPulse, gen41NdrvLTs, gen41NdrvLRoll, 2, (uint16_t)(12000 + spdMod * 100));
  gen41StepWheel(gen41NdrvRPulse, gen41NdrvRTs, gen41NdrvRRoll, 2, (uint16_t)(12000 + spdMod * 100));

  const uint8_t resetOcc = 0;
  const uint8_t seq = gen41Seq;

  // 0x0C1 - PPEI Driven Wheel Rotational Status (10 ms), EBCM TX
  frame.identifier = GM_DRIVEN_WHEELS_ID;
  frame.data_length_code = 8;
  frame.data[0] = gen41WheelStatusByte(gen41DrvLRoll, seq, resetOcc, gen41DrvLPulse);
  frame.data[1] = (uint8_t)(gen41DrvLPulse & 0xFF);
  frame.data[2] = (uint8_t)((gen41DrvLTs >> 8) & 0xFF);
  frame.data[3] = (uint8_t)(gen41DrvLTs & 0xFF);
  frame.data[4] = gen41WheelStatusByte(gen41DrvRRoll, seq, resetOcc, gen41DrvRPulse);
  frame.data[5] = (uint8_t)(gen41DrvRPulse & 0xFF);
  frame.data[6] = (uint8_t)((gen41DrvRTs >> 8) & 0xFF);
  frame.data[7] = (uint8_t)(gen41DrvRTs & 0xFF);
  taskENTER_CRITICAL(&gen41Bus0CacheMux);
  gen41Bus0CacheC1 = frame;
  gen41Bus0CacheValidC1 = true;
  taskEXIT_CRITICAL(&gen41Bus0CacheMux);
  standaloneTx(frame);

  // 0x0C5 - PPEI Non Driven Wheel Rotational Status (10 ms), EBCM TX
  frame.identifier = GM_NON_DRIVEN_WHEELS_ID;
  frame.data_length_code = 8;
  frame.data[0] = gen41WheelStatusByte(gen41NdrvLRoll, seq, resetOcc, gen41NdrvLPulse);
  frame.data[1] = (uint8_t)(gen41NdrvLPulse & 0xFF);
  frame.data[2] = (uint8_t)((gen41NdrvLTs >> 8) & 0xFF);
  frame.data[3] = (uint8_t)(gen41NdrvLTs & 0xFF);
  frame.data[4] = gen41WheelStatusByte(gen41NdrvRRoll, seq, resetOcc, gen41NdrvRPulse);
  frame.data[5] = (uint8_t)(gen41NdrvRPulse & 0xFF);
  frame.data[6] = (uint8_t)((gen41NdrvRTs >> 8) & 0xFF);
  frame.data[7] = (uint8_t)(gen41NdrvRTs & 0xFF);
  taskENTER_CRITICAL(&gen41Bus0CacheMux);
  gen41Bus0CacheC5 = frame;
  gen41Bus0CacheValidC5 = true;
  taskEXIT_CRITICAL(&gen41Bus0CacheMux);
  standaloneTx(frame);

  // 0x0C9 - PPEI Engine General Status 1 (spec 12.5 ms), ECM TX
  frame.identifier = GM_ENGINE_STATUS_1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x80;
  frame.data[1] = getLockTargetAdjustedValue(0x1F, false);
  frame.data[2] = getLockTargetAdjustedValue(0x40, false);
  {
    const uint8_t tArc = gen41ThrottleArc & 0x3U;
    const uint8_t tSig = 1U;
    const uint8_t tPv = static_cast<uint8_t>((~(tSig + tArc) + 1U) & 0x3U);
    frame.data[3] = static_cast<uint8_t>(0x10U | (tArc << 2U) | tPv);
  }
  frame.data[4] = 0xFE;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x64;
  canSendQuiet(CAN_BUS_0, &frame, 0);
  gen41ThrottleArc = (uint8_t)((gen41ThrottleArc + 1) & 0x3);

  // 0x0F1 - PPEI Brake Apply Status (10 ms), BSM TX
  frame.identifier = GM_BRAKE_APPLY_ID;
  frame.data_length_code = 6;
  {
    const uint8_t bArc = gen41BrakeArc & 0x3U;
    const uint8_t bSig = 0U;
    const uint8_t bPv = static_cast<uint8_t>((~(bSig + bArc) + 1U) & 0x3U);
    frame.data[0] = static_cast<uint8_t>((bArc << 4U) | (bPv << 2U));
  }
  frame.data[1] = 0x00;
  frame.data[2] = 0x00;
  frame.data[3] = 0x40;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);
  gen41BrakeArc = (uint8_t)((gen41BrakeArc + 1) & 0x3);

  gen41Seq = (uint8_t)((gen41Seq + 1) & 0x3);
  if (gen41Frame10Cnt < 0xFFFF)
    gen41Frame10Cnt++;

  // 0x130 (Bus1) - Multi-axis inertial sensor (~10-13 ms cadence)
  {
    frame.identifier = GM_INERTIAL_130_ID;
    frame.extd = 0;
    frame.rtr = 0;
    frame.data_length_code = 8;
    const uint8_t idx = gen41TakeReplayIndex(gen41Frame130State);
    const uint8_t *r130 = gen41Frame130Bus1Tbl[idx];
    for (uint8_t i = 0U; i < 8U; i++)
    {
      frame.data[i] = r130[i];
    }
    standaloneTx(frame);
  }

  // 0x140 (Bus1) - Chassis Inertial Sensor (Yaw Rate), ~10 ms cadence
  {
    static uint8_t gen41Frame140Counter = 0U;
    const uint8_t d0 = (uint8_t)(0x80U | ((gen41Frame140Counter & 0x03U) << 2));
    const uint8_t d5 = 0xDAU;
    const uint8_t d7 = (uint8_t)((d0 + d5 + 0x37U) & 0xFFU);
    frame.identifier = GM_YAW_RATE_ID;
    frame.extd = 0;
    frame.rtr = 0;
    frame.data_length_code = 8;
    frame.data[0] = d0;
    frame.data[1] = 0x00;
    frame.data[2] = 0x00;
    frame.data[3] = 0x00;
    frame.data[4] = 0x0F;
    frame.data[5] = d5;
    frame.data[6] = 0x01;
    frame.data[7] = d7;
    standaloneTx(frame);
    gen41Frame140Counter = (gen41Frame140Counter + 1U) & 0x03U;
  }
}

void Gen41_frames20()
{
  uint8_t step = static_cast<uint8_t>(Gen41_1CE234_counter & 0x03);
  uint8_t d4Common = (step == 0) ? 0x00 : static_cast<uint8_t>(0x100 - step);

  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // 0x1CE (Bus1) - PPEI Secondary Axle Torque Request (GMW8762, EBCM TX, 20 ms)
  {
    const uint8_t arc = static_cast<uint8_t>(step & 0x03U);
    const float reqNm = gen41TorqueRequestNm;
    const bool requesting = (reqNm > 0.0f);
    const float scaled = reqNm / (float)GEN41_REQUEST_STEP + 0.5f;
    const uint8_t d1 = requesting
                           ? static_cast<uint8_t>(scaled >= 255.0f ? 255U : static_cast<uint8_t>(scaled))
                           : 0x00U;
    const uint8_t d0 = static_cast<uint8_t>((arc << 3) | (requesting ? 0x04U : 0x00U));
    const uint8_t d2 = requesting ? 0x03U : (arc == 0U ? 0x00U : 0x07U);
    const uint8_t d3 = static_cast<uint8_t>((0U - arc - d1) & 0xFFU);
    frame.identifier = GM_SEC_AXLE_TORQUE_REQ_ID;
    frame.data_length_code = 8;
    frame.data[0] = d0;
    frame.data[1] = d1;
    frame.data[2] = d2;
    frame.data[3] = d3;
    frame.data[4] = 0x00;
    frame.data[5] = 0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    standaloneTx(frame);
  }

  // 0x1E9 - PPEI Chassis General Status 1 (20 ms), EBCM TX
  frame.identifier = GM_CHASSIS_STATUS_1_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x0F;
  frame.data[1] = 0xFC;
  frame.data[2] = 0x00;
  frame.data[3] = 0x0E;
  frame.data[4] = 0x80;
  frame.data[5] = 0x06;
  frame.data[6] = static_cast<uint8_t>(gen41Frame1e9Counter << 5);
  frame.data[7] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);
  gen41Frame1e9Counter = static_cast<uint8_t>((gen41Frame1e9Counter + 1U) & 0x03U);

  // 0x1F5 - PPEI Transmission General Status 2 (spec 25 ms), TCM TX
  frame.identifier = GM_TRANS_STATUS_2_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0xE2;
  frame.data[1] = 0x03;
  frame.data[2] = 0x00;
  frame.data[3] = 0x0F;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x01;
  frame.data[7] = 0x0F;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x234 (Bus1) - Insignia-specific rolling counter frame
  frame.identifier = GM_COUNTER_234_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 4;
  {
    uint8_t byte0Value = static_cast<uint8_t>(0x04 + (step << 4));
    frame.data[0] = byte0Value;
    frame.data[1] = 0x00;
    frame.data[2] = static_cast<uint8_t>(step == 0 ? 0x0C : 0x0B);
    frame.data[3] = d4Common;
  }
  {
    Gen41_1CE234_counter = (Gen41_1CE234_counter + 1) & 0x03;
  }
  standaloneTx(frame);
}

void Gen41_frames25()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // 0x2F9 - PPEI Chassis General Status 2 (spec 50 ms), EBCM TX
  {
    static uint8_t gen41Frame2f9Counter = 0;
    frame.identifier = GM_CHASSIS_STATUS_2_ID;
    frame.data_length_code = 7;
    frame.data[0] = static_cast<uint8_t>((gen41Frame2f9Counter << 3) | (gen41Frame2f9Counter < 16U ? 0x03U : 0x00U));
    frame.data[1] = 0x01;
    frame.data[2] = 0x10;
    frame.data[3] = 0x00;
    frame.data[4] = 0x00;
    frame.data[5] = 0x00;
    frame.data[6] = 0x00;
    canSendQuiet(CAN_BUS_0, &frame, 0);
    gen41Frame2f9Counter = static_cast<uint8_t>((gen41Frame2f9Counter + 1U) & 0x1FU);
  }

  // 0x1C3 (Bus0) — GMW8762 "PPEI Engine Torque Status 2" (25ms), ECM TX
  frame.identifier = GM_ENGINE_TORQUE_2_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = getLockTargetAdjustedValue(0x2E, true) + 0x1A;
  frame.data[1] = 0x51;
  frame.data[2] = 0x06;
  frame.data[3] = 0x51;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0xFE;
  frame.data[7] = tempCounter;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x191 (Bus0) - EngineData, OEM 23ms cadence
  frame.identifier = GM_ENGINE_DATA_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x06;
  frame.data[1] = 0xAA;
  frame.data[2] = 0x08;
  frame.data[3] = 0xCA;
  frame.data[4] = 0x06;
  frame.data[5] = 0xAA;
  frame.data[6] = 0x00;
  frame.data[7] = 0x17;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x1C5 (Bus0) - PPEI Driver Intended Axle Torque Status (spec 25ms), ECM TX
  {
    frame.identifier = GM_AXLE_TORQUE_ID;
    frame.extd = 0;
    frame.rtr = 0;
    frame.data_length_code = 8;
    frame.data[0] = 0x2E;
    frame.data[1] = 0x91;
    frame.data[2] = 0x2B;
    frame.data[3] = 0x66;
    frame.data[4] = 0x2F;
    frame.data[5] = 0xAF;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    canSendQuiet(CAN_BUS_0, &frame, 0);
  }

  // 0x330 (Bus1) - Insignia inertial/accel sensor, OEM ~25-30ms cadence
  {
    frame.identifier = GM_ACCEL_SENSOR_ID;
    frame.extd = 0;
    frame.rtr = 0;
    frame.data_length_code = 8;
    const uint8_t idx = gen41TakeReplayIndex(gen41Frame330State);
    const uint8_t *r330 = gen41Frame330Bus1Tbl[idx];
    frame.data[0] = r330[0];
    frame.data[1] = r330[1];
    frame.data[2] = r330[2];
    frame.data[3] = r330[3];
    frame.data[4] = 0x00;
    frame.data[5] = 0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    standaloneTx(frame);
  }
}

void Gen41_frames100()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // 0x230 (Bus0) — OEM 96 ms cadence. 8-state synchronized replay table.
  {
    const uint8_t idx = gen41TakeReplayIndex(gen41Frame230State);
    frame.identifier = GM_REPLAY_230_ID;
    frame.data_length_code = 8;
    frame.data[0] = 0x00;
    frame.data[1] = gen41Frame230B1[idx];
    frame.data[2] = gen41Frame230B2[idx];
    frame.data[3] = gen41Frame230B3[idx];
    frame.data[4] = 0x00;
    frame.data[5] = 0x00;
    frame.data[6] = gen41Frame230B6[idx];
    frame.data[7] = gen41Frame230B7[idx];
    canSendQuiet(CAN_BUS_0, &frame, 0);
  }

  // 0x348 (Bus0) — OEM 101 ms cadence. DLC=5.
  frame.identifier = GM_348_ID;
  frame.data_length_code = 5;
  frame.data[0] = 0x00;
  frame.data[1] = 0x00;
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x1B;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x34A (Bus0) — OEM 103 ms cadence. DLC=5.
  frame.identifier = GM_REAR_WHEELS_ID;
  frame.data_length_code = 5;
  frame.data[0] = 0x00;
  frame.data[1] = 0x00;
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x1B;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x1F1 - PPEI Platform General Status (100 ms), BCM/GW TX
  frame.identifier = GM_PLATFORM_STATUS_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0xAE;
  frame.data[1] = 0x0A;
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x08;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x7A;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x17D (Bus0) — GMW8762 "Antilock_Brake_and_TC_Status_HS" (100ms), EBCM TX
  frame.identifier = GM_ABS_TC_STATUS_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 6;
  frame.data[0] = 0x22;
  frame.data[1] = 0x24;
  frame.data[2] = 0x42;
  frame.data[3] = 0xFF;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);
}

void Gen41_frames200()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // 0x12A (Bus0) - BCMDoorBeltStatus
  frame.identifier = GM_DOOR_BELT_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;
  frame.data[1] = 0x20;
  frame.data[2] = 0x60;
  frame.data[3] = 0x75;
  frame.data[4] = 0x00;
  frame.data[5] = 0x30;
  frame.data[6] = 0x00;
  frame.data[7] = 0x80;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x135 (Bus0) - ECMPRDNL: Transmission PRNDL gear position & ESP button
  frame.identifier = GM_PRNDL_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x02;
  frame.data[1] = 0x00;
  frame.data[2] = 0x1D;
  frame.data[3] = 0x00;
  frame.data[4] = 0x03;
  frame.data[5] = 0x1A;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x4C1 - PPEI Engine General Status 4 (spec 500 ms), ECM TX
  frame.identifier = GM_ENGINE_STATUS_4_ID;
  frame.data_length_code = 8;
  frame.data[0] = 0x10;
  frame.data[1] = 0xC6;
  frame.data[2] = 0x5F;
  frame.data[3] = 0x3B;
  frame.data[4] = 0x60;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);
}

void Gen41_frames1000()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;
  const uint32_t nowMs = millis();

  // 0x4F1 (Bus0) — GMW8762 "PPEI Powertrain Configuration Data" (1000ms), ECM TX
  frame.identifier = GM_PT_CONFIG_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  static const uint16_t TYRE_CIRC_4F1_F = 420U;
  static const uint16_t TYRE_CIRC_4F1_R = 420U;
  frame.data[0] = static_cast<uint8_t>((TYRE_CIRC_4F1_F >> 8) & 0xFFU);
  frame.data[1] = static_cast<uint8_t>(TYRE_CIRC_4F1_F & 0xFFU);
  frame.data[2] = static_cast<uint8_t>((TYRE_CIRC_4F1_R >> 8) & 0xFFU);
  frame.data[3] = static_cast<uint8_t>(TYRE_CIRC_4F1_R & 0xFFU);
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x500 (Bus0) - GMLAN NM frame, ~2 s heartbeat
  {
    static uint32_t gen41Frame500LastMs = 0U;
    if (gen41PeriodicDue(gen41Frame500LastMs, nowMs, 2000U, 2000U))
    {
      frame.identifier = GM_NM_ID;
      frame.extd = 0;
      frame.rtr = 0;
      frame.data_length_code = 4;
      frame.data[0] = 0x30;
      frame.data[1] = 0x30;
      frame.data[2] = 0x01;
      frame.data[3] = 0xF4;
      canSendQuiet(CAN_BUS_0, &frame, 0);
    }
  }
}

void Gen41_frames13()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // 0x0F9 (Bus0) — GMW8762 "PPEI Transmission General Status 1" (12.5ms), TCM/ECM TX
  frame.identifier = GM_TRANS_STATUS_1_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x07;
  frame.data[1] = 0xF3;
  frame.data[2] = 0x00;
  frame.data[3] = 0x00;
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);

  // 0x180 (Bus1) - GM SAS, 10 ms cadence
  gen41Build180(frame);
  standaloneTx(frame);

  gen41SwaAdvanceWobble();
}

void Gen41_frames50()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // 0x2C3 (Bus0) — GMW8762 "PPEI Engine Torque Status 3" (50ms), ECM TX
  frame.identifier = GM_ENGINE_TORQUE_3_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  const uint8_t idx2c3 = gen41TakeReplayIndex(gen41Frame2c3State);
  const uint16_t speed2c3 = gen41Frame2c3WheelSpeedTbl[idx2c3];
  gen41LastWheelSpeed2c3 = speed2c3;
  frame.data[0] = static_cast<uint8_t>((speed2c3 >> 8) & 0xFFU);
  frame.data[1] = static_cast<uint8_t>(speed2c3 & 0xFFU);
  frame.data[2] = static_cast<uint8_t>((speed2c3 >> 8) & 0xFFU);
  frame.data[3] = static_cast<uint8_t>(speed2c3 & 0xFFU);
  frame.data[4] = 0x00;
  frame.data[5] = 0x00;
  frame.data[6] = 0x00;
  frame.data[7] = 0x00;
  canSendQuiet(CAN_BUS_0, &frame, 0);
}

void Gen41_frames250()
{
  twai_message_t frame = {};
  frame.extd = 0;
  frame.rtr = 0;

  // 0x3F1 - PPEI Platform Engine Control Request (spec 250 ms), GW TX
  frame.identifier = GM_ENGINE_CONTROL_REQ_ID;
  frame.extd = 0;
  frame.rtr = 0;
  frame.data_length_code = 8;
  frame.data[0] = 0x00;
  frame.data[1] = 0xC5;
  frame.data[2] = 0x7E;
  frame.data[3] = 0x08;
  frame.data[4] = 0x11;
  frame.data[5] = 0xFA;
  frame.data[6] = 0x0A;
  frame.data[7] = 0x60;
  canSendQuiet(CAN_BUS_0, &frame, 0);
}

// Gen4.1 dual-bus: repeat the cached chassis 0x0C1 / 0x0C5 frames onto bus 0.
void gen41Bus0Frames20()
{
  if (haldexGeneration != 41)
    return;

  extern twai_message_t gen41Bus0CacheC1;
  extern twai_message_t gen41Bus0CacheC5;
  extern bool gen41Bus0CacheValidC1;
  extern bool gen41Bus0CacheValidC5;
  extern portMUX_TYPE gen41Bus0CacheMux;

  twai_message_t c1, c5;
  bool hasC1, hasC5;
  taskENTER_CRITICAL(&gen41Bus0CacheMux);
  hasC1 = gen41Bus0CacheValidC1;
  hasC5 = gen41Bus0CacheValidC5;
  if (hasC1)
    c1 = gen41Bus0CacheC1;
  if (hasC5)
    c5 = gen41Bus0CacheC5;
  taskEXIT_CRITICAL(&gen41Bus0CacheMux);

  if (hasC1)
    canSendQuiet(CAN_BUS_0, &c1, 0);
  if (hasC5)
    canSendQuiet(CAN_BUS_0, &c5, 0);
}
