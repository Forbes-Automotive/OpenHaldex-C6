#pragma once
#include "ESP/Defs.h"

// Periodic frame task: one scheduler for every standalone rate and generation.
// V11.00.7: it runs in both modes - it sends whenever ownFramesActive() says
// our frames are going to the Haldex (standalone, or normal mode outside Stock).
void standaloneFramesTask(void *arg);

// Frame builders, one file per make in this folder, in generation order.

// ----- VAG_Gen1.cpp - Gen1 (02D) -----
void Gen1_frames10();
void Gen1_frames20();
void Gen1_frames25();
void Gen1_frames100();
void Gen1_frames200();
void Gen1_frames1000();
void Gen1_releaseCeiling(bool ceilingStillOurs); // 3 x 0x2A0 b0 = 0x00 when our Gen1 ceiling stops (the 02D holds the last one - lockpath_gen1_02d F1)

// ----- VAG_Gen2.cpp - Gen2 (7H0 / 1K0) -----
void Gen2_frames10();
void Gen2_frames20();
void Gen2_frames25();
void Gen2_frames100();
void Gen2_frames200();
void Gen2_frames1000();

// ----- VAG_Gen4.cpp - Gen4 (0BR / 0BS / 2K) -----
void Gen4_frames10();
void Gen4_frames20();
void Gen4_frames25();
void Gen4_frames100();
void Gen4_frames200();
void Gen4_frames1000();

// ----- VAG_Gen5.cpp - Gen5 -----
// 0CQ (50) - MQB Gen5 controller
void Gen5_0CQ_frames10();
void Gen5_0CQ_frames20();
void Gen5_0CQ_frames25();
void Gen5_0CQ_frames100();
void Gen5_0CQ_frames200();
void Gen5_0CQ_frames1000();
// 0AY (51) - a PQ unit (PQ frame set, Bremse_4 lock request, Allrad_1 0x2C0 feedback)
void Gen5_0AY_frames10();
void Gen5_0AY_frames20();
void Gen5_0AY_frames25();
void Gen5_0AY_frames100();
void Gen5_0AY_frames200();
void Gen5_0AY_frames1000();
// VAQ (52) - MQB front-diff controller.
// Starting base clones 0CQ output; specialise these to diverge from 0CQ later.
void Gen5_0CQ_VAQ_frames10();
void Gen5_0CQ_VAQ_frames20();
void Gen5_0CQ_VAQ_frames25();
void Gen5_0CQ_VAQ_frames100();
void Gen5_0CQ_VAQ_frames200();
void Gen5_0CQ_VAQ_frames1000();

// ----- VAG_Magna.cpp - Gen6 Magna TorquSplit: 60 (classic CAN) and 61 (CAN FD, + the fd ones) - V12.00.0 -----
void Gen6_Magna_frames10();
void Gen6_Magna_frames20();
void Gen6_Magna_frames25();
void Gen6_Magna_frames100();
void Gen6_Magna_frames200();
void Gen6_Magna_frames1000();
void Gen6_Magna_fd10();  // CAN FD frames (gen 61, FD board only)
void Gen6_Magna_fd20();
void Gen6_Magna_fd100();

// ----- Ford.cpp -----
// Focus RS (42)
void Gen42_frames10();
void Gen42_frames20();
void Gen42_frames100();
void Gen42_frames200();
void Gen42_frames1000();
// Kuga Mk1 (45): whole receive set; lock request = 0x211 ESP torque ceiling (V11.00.11)
void FordKuga_frames10();
void FordKuga_releaseOverride(); // re-arms the one-shot 0x6F1 test-channel release - called when our frames stop

// ----- GM.cpp - Gen4.1 (41, Insignia FDCM, dual bus) -----
void Gen41_frames10();
void Gen41_frames13();
void Gen41_frames20();
void Gen41_frames25();
void Gen41_frames50();
void Gen41_frames100();
void Gen41_frames200();
void Gen41_frames250();
void Gen41_frames1000();
void gen41Bus0Frames20(); // dual bus: repeats the cached chassis 0x0C1 / 0x0C5 frames onto bus 0 (scheduled every 20 ms)

// ----- LandRover.cpp - Freelander 2 / Evoque (46, V11.00.13): union receive set; lock request = 0x20A field 4 torque -----
void LandRover_frames20();

// ----- SAAB.cpp - 9-3 XWD (44) -----
void Saab93_frames10();
void Saab93_frames20();
void Saab93_frames100();
void Saab93_frames1000();

// ----- Volvo.cpp -----
// P2 pre-facelift (21, 250 kbit/s)
void VolvoP2Gen2_frames10();
void VolvoP2Gen2_frames20();
void VolvoP2Gen2_frames100();
// P2 facelift (3)
void VolvoP2Gen3_frames10();
void VolvoP2Gen3_frames100();
// P1 S40 / V50 AWD (31, V11.00.1)
void VolvoP1_frames10();
void VolvoP1_frames13();
void VolvoP1_frames20();
void VolvoP1_frames25();
void VolvoP1_frames50();
// P3 Gen4 (43, 29-bit, V11.00.5)
void VolvoGen4_frames10();
void VolvoGen4_frames100();
// Gen5 "SPC" 31380867 (53, V11.00.0)
void VolvoSpc_frames10();
void VolvoSpc_frames20();
void VolvoSpc_frames100();
