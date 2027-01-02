// Standalone / our-frames core: the shared send helpers and the one scheduler task that runs every
// generation's frame builders. The builders themselves are one file per make in this folder, in
// generation order: VAG_Gen1, VAG_Gen2, VAG_Gen4, VAG_Gen5, VAG_Magna, Ford, GM, LandRover, SAAB, Volvo.
//
// The frames built here are "ours" (V11.00.7, both modes): a frame-edit block
// ON sends our whole frame and CAN/CAN.cpp holds the car's copy of that ID back;
// OFF sends nothing here and the car's own frame (if it sends one) goes
// through untouched. Frames that are not listed as blocks for the active
// generation always send. Every Haldex-bus transmit goes through
// standaloneTx() instead of calling canSendQuiet directly.

#include "CAN/Standalone/StandaloneShared.h"
#include "CAN/Diag/UDS.h" // testerStreamTick (V12.00.2)

void standaloneTx(twai_message_t &f)
{
  f.self = 0; // a self-received frame reads as a live Haldex (flicker to ✓ with lock 0)
  // Serial-lab mutes (TXMUTE): bench bisecting / whole-set replacement by TXADD.
  if (labMuteAll)
    return;
  for (uint8_t i = 0; i < LAB_MUTE_MAX; i++)
    if (labMuteIds[i] != 0 && labMuteIds[i] == f.identifier)
      return;
  int genid = frameEditGenIdx(haldexGeneration);
  if (genid >= 0)
  {
    for (uint16_t i = 0; i < frameEditBlockCount; i++)
    {
      if (frameEditBlocks[i].genIdx == (uint8_t)genid &&
          frameEditBlocks[i].canId == f.identifier)
      {
        if (!frameEditEnabled((uint8_t)genid, frameEditBlocks[i].bit))
          return; // block disabled -> do not generate this frame
        break;
      }
    }
  }

  // Serial-lab byte overrides, applied last so they beat whatever built the
  // frame. CRC is recomputed after, or the Haldex would reject the frame and
  // the measurement would be of a dropped frame rather than a changed byte.
  bool overridden = false;
  for (uint8_t i = 0; i < LAB_OVR_MAX; i++)
  {
    if (labOverrides[i].canId == f.identifier && labOverrides[i].byteIdx < 8)
    {
      f.data[labOverrides[i].byteIdx] = labOverrides[i].value;
      overridden = true;
    }
  }
  if (overridden)
  {
    const uint8_t *seq = idSeqFor(f.identifier);
    // Volvo / SAAB frames carry no VW checksum: SAAB's 0x110 shares an ID with
    // a checksummed VW frame, so only recompute the CRC on the VW generations.
    if (seq && !isVolvoOrSaabGeneration(haldexGeneration) && haldexGeneration != GEN_FORD_KUGA &&
        haldexGeneration != GEN_LANDROVER_GEN4) // V11.00.13: LR 0x101 / 0x116 share IDs with checksummed VW frames - no checksum here
      f.data[0] = calcChecksum(f.data, seq);
  }

  noteOurFrame(f); // V11.00.7: Long Learn reports our bytes next to the car's
  if (canSendQuiet(CAN_BUS_1, &f, 0))
  {
    analyzerQueueFrame(f, 1); // SavvyCAN: our frames show on bus 1 next to the Haldex's replies (no-op when not logging)
  }
}

// V12.00.0: standaloneTx() for a CAN FD frame (Magna gen 61) - same mutes, block gate and lab overrides, CRC
// redone over the whole frame. Only the CAN FD board can send these; elsewhere the call does nothing.
void standaloneTxFd(CanFdFrame &f)
{
  if (!canFdActive())
    return; // TWAI board (or the FD controllers are down)
  if (labMuteAll || magnaFdHold)
    return; // magnaFdHold: a Magna unit bus change is running
  for (uint8_t i = 0; i < LAB_MUTE_MAX; i++)
    if (labMuteIds[i] != 0 && labMuteIds[i] == f.id)
      return;
  const int genid = frameEditGenIdx(haldexGeneration);
  if (genid >= 0)
  {
    for (uint16_t i = 0; i < frameEditBlockCount; i++)
    {
      if (frameEditBlocks[i].genIdx == (uint8_t)genid && frameEditBlocks[i].canId == f.id)
      {
        if (!frameEditEnabled((uint8_t)genid, frameEditBlocks[i].bit))
          return; // block disabled -> do not generate this frame
        break;
      }
    }
  }
  bool overridden = false;
  for (uint8_t i = 0; i < LAB_OVR_MAX; i++)
  {
    if (labOverrides[i].canId == f.id && labOverrides[i].byteIdx < f.len)
    {
      f.data[labOverrides[i].byteIdx] = labOverrides[i].value;
      overridden = true;
    }
  }
  if (overridden)
  {
    const uint8_t *seq = idSeqForFd(f.id);
    if (seq)
      f.data[0] = calcChecksumLen(f.data, f.len, seq);
  }
  if (canTransmitFd(CAN_BUS_1, f))
  {
    analyzerQueueFdFrame(f, 1); // SavvyCAN: our FD frames on bus 1 too
  }
}

// =============================================================================
// Volvo / SAAB Standalone Frames (V10.00.0)
// =============================================================================
// Starting point for four new Haldex generations: IDs, send rates, counters
// and the bytes that carry the lock request. The Volvo network heartbeat
// matches a real Volvo PCAN trace.
//
// What each static byte MEANS is not known yet: those frames are sent with
// fixed starting values, untouched. Adjust any byte live with the serial lab
// (OVR <id> <byte> <value>) and watch the result in SavvyCAN, then replace these
// with decoded values once we have our own logs.
//
// Lock request: the strongest known lock value for each car is used as "100 %",
// scaled down by getLockTargetAdjustedValue() (0 when lock is off).
// All frames go out on the Haldex bus through standaloneTx().
// =============================================================================

// Send one 8-byte Volvo / SAAB frame. isExtended = true for Volvo's 29-bit IDs.
void sendVolvoSaabFrame(uint32_t id, bool isExtended, const uint8_t data[8])
{
  twai_message_t frame = {};
  frame.identifier = id;
  frame.extd = 0; // 11-bit ID
  if (isExtended)
  {
    frame.extd = 1; // 29-bit ID
  }
  frame.rtr = 0;
  frame.data_length_code = 8;
  for (uint8_t i = 0; i < 8; i++)
  {
    frame.data[i] = data[i];
  }
  standaloneTx(frame);
}

static void frames10()
{
  switch (haldexGeneration)
  {
  case 1:
    Gen1_frames10();
    break;
  case 2:
    Gen2_frames10();
    break;
  case 4:
    Gen4_frames10();
    break;
  case 50:
    Gen5_0CQ_frames10();
    break;
  case 51:
    Gen5_0AY_frames10();
    break;
  case 52:
    Gen5_0CQ_VAQ_frames10();
    break;
  case GEN_MAGNA_CAN: // V12.00.0 Magna classic CAN
  case GEN_MAGNA_FD:  // V12.00.0 Magna CAN FD (+ its FD frames inside)
    Gen6_Magna_frames10();
    break;
  case 42:
    Gen42_frames10();
    break;
  case GEN_FORD_KUGA:
    FordKuga_frames10();
    break;
  case 41:
    Gen41_frames10();
    break;
  case GEN_SAAB_93_XWD:
    Saab93_frames10();
    break;
  case GEN_VOLVO_P2_GEN2:
    VolvoP2Gen2_frames10();
    break;
  case GEN_VOLVO_P2_GEN3:
    VolvoP2Gen3_frames10();
    break;
  case GEN_VOLVO_P1:
    VolvoP1_frames10();
    break;
  case GEN_VOLVO_GEN4:
    VolvoGen4_frames10();
    break;
  case GEN_VOLVO_SPC_GEN5:
    VolvoSpc_frames10();
    break;
  }
}

static void frames20()
{
  switch (haldexGeneration)
  {
  case 1:
    Gen1_frames20();
    break;
  case 2:
    Gen2_frames20();
    break;
  case 4:
    Gen4_frames20();
    break;
  case 50:
    Gen5_0CQ_frames20();
    break;
  case 51:
    Gen5_0AY_frames20();
    break;
  case 52:
    Gen5_0CQ_VAQ_frames20();
    break;
  case GEN_MAGNA_CAN: // V12.00.0 Magna classic CAN
  case GEN_MAGNA_FD:  // V12.00.0 Magna CAN FD (+ its FD frames inside)
    Gen6_Magna_frames20();
    break;
  case 42:
    Gen42_frames20();
    break;
  case 41:
    Gen41_frames20();
    break;
  case GEN_LANDROVER_GEN4:
    LandRover_frames20(); // V11.00.13: Land Rover FL2 / Evoque - whole union set (20 ms, CCF 100 ms inside)
    break;
  case GEN_SAAB_93_XWD:
    Saab93_frames20();
    break;
  case GEN_VOLVO_P2_GEN2:
    VolvoP2Gen2_frames20();
    break;
  case GEN_VOLVO_P1:
    VolvoP1_frames20();
    break;
  case GEN_VOLVO_SPC_GEN5:
    VolvoSpc_frames20();
    break;
  }
}

static void frames25()
{
  switch (haldexGeneration)
  {
  case 1:
    Gen1_frames25();
    break;
  case 2:
    Gen2_frames25();
    break;
  case 4:
    Gen4_frames25();
    break;
  case 50:
    Gen5_0CQ_frames25();
    break;
  case 51:
    Gen5_0AY_frames25();
    break;
  case 52:
    Gen5_0CQ_VAQ_frames25();
    break;
  case GEN_MAGNA_CAN: // V12.00.0 Magna classic CAN
  case GEN_MAGNA_FD:  // V12.00.0 Magna CAN FD (+ its FD frames inside)
    Gen6_Magna_frames25();
    break;
  case 41:
    Gen41_frames25();
    break;
  case GEN_VOLVO_P1:
    VolvoP1_frames25();
    break;
  }
}

static void frames100()
{
  updateLockTarget(); // mode / triggers / release rate limit -> lockTarget (both modes, V11.00.7)
  switch (haldexGeneration)
  {
  case 1:
    Gen1_frames100();
    break;
  case 2:
    Gen2_frames100();
    break;
  case 4:
    Gen4_frames100();
    break;
  case 50:
    Gen5_0CQ_frames100();
    break;
  case 51:
    Gen5_0AY_frames100();
    break;
  case 52:
    Gen5_0CQ_VAQ_frames100();
    break;
  case GEN_MAGNA_CAN: // V12.00.0 Magna classic CAN
  case GEN_MAGNA_FD:  // V12.00.0 Magna CAN FD (+ its FD frames inside)
    Gen6_Magna_frames100();
    break;
  case 42:
    Gen42_frames100();
    break;
  case 41:
    Gen41_frames100();
    break;
  case GEN_SAAB_93_XWD:
    Saab93_frames100();
    break;
  case GEN_VOLVO_P2_GEN2:
    VolvoP2Gen2_frames100();
    break;
  case GEN_VOLVO_P2_GEN3:
    VolvoP2Gen3_frames100();
    break;
  case GEN_VOLVO_GEN4:
    VolvoGen4_frames100();
    break;
  case GEN_VOLVO_SPC_GEN5:
    VolvoSpc_frames100();
    break;
  }
}

static void frames200()
{
  switch (haldexGeneration)
  {
  case 1:
    Gen1_frames200();
    break;
  case 2:
    Gen2_frames200();
    break;
  case 4:
    Gen4_frames200();
    break;
  case 50:
    Gen5_0CQ_frames200();
    break;
  case 51:
    Gen5_0AY_frames200();
    break;
  case 52:
    Gen5_0CQ_VAQ_frames200();
    break;
  case GEN_MAGNA_CAN: // V12.00.0 Magna classic CAN
  case GEN_MAGNA_FD:  // V12.00.0 Magna CAN FD (+ its FD frames inside)
    Gen6_Magna_frames200();
    break;
  case 42:
    Gen42_frames200();
    break;
  case 41:
    Gen41_frames200();
    break;
  }
}

static void frames1000()
{
  switch (haldexGeneration)
  {
  case 1:
    Gen1_frames1000();
    break;
  case 2:
    Gen2_frames1000();
    break;
  case 4:
    Gen4_frames1000();
    break;
  case 50:
    Gen5_0CQ_frames1000();
    break;
  case 51:
    Gen5_0AY_frames1000();
    break;
  case 52:
    Gen5_0CQ_VAQ_frames1000();
    break;
  case GEN_MAGNA_CAN: // V12.00.0 Magna classic CAN
  case GEN_MAGNA_FD:  // V12.00.0 Magna CAN FD (+ its FD frames inside)
    Gen6_Magna_frames1000();
    break;
  case 42:
    Gen42_frames1000();
    break;
  case 41:
    Gen41_frames1000();
    break;
  case GEN_SAAB_93_XWD:
    Saab93_frames1000();
    break;
  }
}

static void frames13()
{
  switch (haldexGeneration)
  {
  case 41:
    Gen41_frames13();
    break;
  case GEN_VOLVO_P1:
    VolvoP1_frames13(); // the P1's 14-15 ms frames
    break;
  }
}

static void frames50()
{
  switch (haldexGeneration)
  {
  case 41:
    Gen41_frames50();
    break;
  case GEN_VOLVO_P1:
    VolvoP1_frames50();
    break;
  }
}

static void frames250()
{
  switch (haldexGeneration)
  {
  case 41:
    Gen41_frames250();
    break;
  }
}

// One task drives every standalone rate. These used to be ten tasks (one per
// rate, plus the Gen4.1 bus-0 repeater), each with its own stack and all of them
// held suspended for an entire OEM-mode drive; as one task they give ~23 KB back
// to the C6's shared SRAM (WiFi + BLE + web server). Buckets are listed in the
// old task-priority order, so a tick due for several rates sends them in the
// same order as before. Every TX is non-blocking, so no bucket stalls the rest.
void standaloneFramesTask(void *arg)
{
  struct Bucket
  {
    uint16_t periodMs;
    void (*run)();
    uint32_t dueMs;
  };
  Bucket buckets[] = {
      {10, frames10, 0},
      {13, frames13, 0},
      {20, gen41Bus0Frames20, 0},
      {20, frames20, 0},
      {25, frames25, 0},
      {50, frames50, 0},
      {100, frames100, 0},
      {200, frames200, 0},
      {250, frames250, 0},
      {1000, frames1000, 0},
  };

  while (1)
  {
    // V11.00.7: our frames go out whenever they are the Haldex's frames - in
    // standalone, and in normal mode outside Stock (a block ON = our frame, the
    // car's copy is held back in CAN/CAN.cpp). Never in analyzer mode (passive
    // bridge), Stock, or with the controller disabled.
    // Gen1: hand the 02D's sticky Bremse_4 ceiling back when we stop sending it (lockpath_gen1_02d F1)
    Gen1_releaseCeiling(ownFramesActive() && haldexGeneration == 1 && gen1CeilingRequestActive());
    testerStreamTick(); // V12.00.2: Gen2 0x6C8 = 01 while the KWP task starts the engineering stream (any mode)
    magnaVinTick();     // V12.00.3: Magna in a car - our VIN_01 (its own VIN), every mode but Controller Disabled
    magnaStockTick();   // V12.00.11: Magna in a car that never had one - what Stock needs
    if (!ownFramesActive())
    {
      FordKuga_releaseOverride(); // V11.00.11: re-arms the Kuga's one-shot 0x6F1 release for the next start
      vTaskDelay(10 / portTICK_PERIOD_MS);
      continue;
    }
    if (haldexGeneration != GEN_FORD_KUGA)
    {
      FordKuga_releaseOverride(); // generation changed away from the Kuga: release again when it comes back
    }

    const uint32_t now = millis();
    for (Bucket &b : buckets)
    {
      if ((int32_t)(now - b.dueMs) < 0)
        continue;
      b.run();
      b.dueMs += b.periodMs;
      if ((int32_t)(now - b.dueMs) >= 0) // first run, or back from suspend / analyzer: restart the cadence, don't burst
        b.dueMs = now + b.periodMs;
    }

    vTaskDelay(1); // one tick
  }
}
