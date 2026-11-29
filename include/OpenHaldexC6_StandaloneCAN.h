#pragma once

#include <OpenHaldexC6_defs.h>

// Periodic frame task: one scheduler for every standalone rate and generation.
// V11.00.7: it runs in both modes - it sends whenever ownFramesActive() says
// our frames are going to the Haldex (standalone, or normal mode outside Stock).
void standaloneFramesTask(void *arg);

// Gen1 standalone frames
void Gen1_frames10();
void Gen1_frames20();
void Gen1_frames25();
void Gen1_frames100();
void Gen1_frames200();
void Gen1_frames1000();
void Gen1_releaseCeiling(bool ceilingStillOurs); // 3 x 0x2A0 b0 = 0x00 when our Gen1 ceiling stops (the 02D holds the last one - lockpath_gen1_02d F1)

// Gen2 standalone frames
void Gen2_frames10();
void Gen2_frames20();
void Gen2_frames25();
void Gen2_frames100();
void Gen2_frames200();
void Gen2_frames1000();

// Gen4 standalone frames
void Gen4_frames10();
void Gen4_frames20();
void Gen4_frames25();
void Gen4_frames100();
void Gen4_frames200();
void Gen4_frames1000();

// Gen4.1 (GM/SAAB) standalone frames
void Gen41_frames10();
void Gen41_frames13();
void Gen41_frames20();
void Gen41_frames25();
void Gen41_frames50();
void Gen41_frames100();
void Gen41_frames200();
void Gen41_frames250();
void Gen41_frames1000();

// Gen5 (0CQ) standalone frames - MQB Gen5 controller
void Gen5_0CQ_frames10();
void Gen5_0CQ_frames20();
void Gen5_0CQ_frames25();
void Gen5_0CQ_frames100();
void Gen5_0CQ_frames200();
void Gen5_0CQ_frames1000();

// Gen5 (0CQ) VAQ standalone frames - MQB front-diff controller.
// Starting base clones 0CQ output; specialise these to diverge from 0CQ later.
void Gen5_0CQ_VAQ_frames10();
void Gen5_0CQ_VAQ_frames20();
void Gen5_0CQ_VAQ_frames25();
void Gen5_0CQ_VAQ_frames100();
void Gen5_0CQ_VAQ_frames200();
void Gen5_0CQ_VAQ_frames1000();

// Gen5 (0AY) standalone frames - 0AY is a PQ unit (PQ frame set, Bremse_4 lock request, Allrad_1 0x2C0 feedback)
void Gen5_0AY_frames10();
void Gen5_0AY_frames20();
void Gen5_0AY_frames25();
void Gen5_0AY_frames100();
void Gen5_0AY_frames200();
void Gen5_0AY_frames1000();

// Gen42 (Ford) standalone frames
void Gen42_frames10();
void Gen42_frames20();
void Gen42_frames100();
void Gen42_frames200();
void Gen42_frames1000();

// Volvo P2 Gen2 (pre-facelift, 250 kbit/s) standalone frames
void VolvoP2Gen2_frames10();
void VolvoP2Gen2_frames20();
void VolvoP2Gen2_frames100();

// Volvo P2 Gen3 (facelift) standalone frames
void VolvoP2Gen3_frames10();
void VolvoP2Gen3_frames100();

// Volvo Gen4 (P3, 29-bit) standalone frames (V11.00.5)
void FordKuga_frames10();        // Ford Kuga (generation 45): whole receive set; lock request = 0x211 ESP torque ceiling (V11.00.11)
void LandRover_frames20();       // Land Rover FL2 / Evoque (generation 46, V11.00.13): union receive set; lock request = 0x20A field 4 torque
void FordKuga_releaseOverride(); // re-arms the one-shot 0x6F1 test-channel release - called when our frames stop
void VolvoGen4_frames10();
void VolvoGen4_frames100();

// Volvo Gen5 "SPC" 31380867 (generation 53, V11.00.0) standalone frames
void VolvoSpc_frames10();
void VolvoSpc_frames20();
void VolvoSpc_frames100();

// Volvo P1 S40 / V50 AWD (generation 31, V11.00.1) standalone frames
void VolvoP1_frames10();
void VolvoP1_frames13();
void VolvoP1_frames20();
void VolvoP1_frames25();
void VolvoP1_frames50();

// SAAB 9-3 XWD standalone frames
void Saab93_frames10();
void Saab93_frames20();
void Saab93_frames100();
void Saab93_frames1000();