#include "ESP/EEP.h"          // include the header for EEPROM/preference functions
#include "Control/Lock.h" // for haldexLearnTable and learn globals
#include "UI/ESPNow.h"       // espNowEnabled / espNowControl
#include "ESP/Settings.h"     // vehicle geometry defaults per generation

// V11.00.0 one-off settings upgrade, called by readEEP() the first time a V11
// firmware boots (after the saved frame-edit masks are loaded).
//
// OEM (normal) masks: the job in every non-Stock mode is to achieve the lock %.
// A mask still on the OLD default moves to the new V11 default (lock request byte +
// lock-scaled wheel speeds + Motor_1 demand where used). A mask the user changed
// (by hand or with Long Learn) keeps its extra blocks, but every lock-driving
// block (frameEditLockDriven - incl. the new lock requests) is switched on in it.
//
// Standalone masks: still on the old default -> new default. Otherwise the
// frames the unit needs are switched on (the lock request, and on Gen4 the five
// monitored frames - a missing Motor_5 made it set its own limp bit). Only Gen4
// also switches off the two frames it never reads; the others leave a
// customised mask's extra frames alone (harmless - the unit ignores them).
//
// Learn table: on the VAG units the lock request itself changed in V11 (Bremse_4 /
// ESP_14), so a table learned against the old 0x7F x CF scaling no longer fits.
// It is cleared - run Learn once after the update.
static void migrateSettingsToV11()
{
  DEBUG("EEPROM - upgrading saved settings to V11.00.0...");

  // ----- Gen1 02D (FE_GEN_1): old OEM 0x0F, old standalone 0x0F -----
  if (frameEditMask[FE_GEN_1] == 0x0FULL)
  {
    frameEditMask[FE_GEN_1] = frameEditMaskDefaults[FE_GEN_1]; // -> the current default (V11.00.4: Motor_1, Motor_3, Bremse_1, Bremse_3, Bremse_4)
  }
  frameEditMask[FE_GEN_1] = frameEditMask[FE_GEN_1] | frameEditLockDriven[FE_GEN_1]; // lock-driving blocks on
  if (frameEditMaskSA[FE_GEN_1] == 0x0FULL)
  {
    frameEditMaskSA[FE_GEN_1] = frameEditMaskDefaultsSA[FE_GEN_1]; // -> + Bremse_4 + Motor_2, Motor_3 off
  }
  else
  {
    frameEditMaskSA[FE_GEN_1] = frameEditMaskSA[FE_GEN_1] | (1ULL << 4); // bit 4 Bremse_4 on (the lock request)
    frameEditMaskSA[FE_GEN_1] = frameEditMaskSA[FE_GEN_1] | (1ULL << 5); // bit 5 Motor_2 on (missing = false limp)
  }

  // ----- Gen2 7H0 / 1K0 (FE_GEN_2): old OEM 0x1F, old standalone 0x1FFF -----
  if (frameEditMask[FE_GEN_2] == 0x1FULL)
  {
    frameEditMask[FE_GEN_2] = frameEditMaskDefaults[FE_GEN_2]; // -> the current default (V11.00.4: V10's blocks back on)
  }
  frameEditMask[FE_GEN_2] = frameEditMask[FE_GEN_2] | frameEditLockDriven[FE_GEN_2]; // lock-driving blocks on
  if (frameEditMaskSA[FE_GEN_2] == 0x1FFFULL)
  {
    frameEditMaskSA[FE_GEN_2] = frameEditMaskDefaultsSA[FE_GEN_2]; // -> Motor_3 / Bremse_9 / Bremse_10 off (not received)
  }
  else
  {
    frameEditMaskSA[FE_GEN_2] = frameEditMaskSA[FE_GEN_2] | (1ULL << 5); // bit 5 Bremse_4 on (the lock request)
  }

  // ----- Gen4 0BR (FE_GEN_4): old OEM 0x3F, old standalone 0xFFF -----
  if (frameEditMask[FE_GEN_4] == 0x3FULL)
  {
    frameEditMask[FE_GEN_4] = frameEditMaskDefaults[FE_GEN_4]; // -> the current default (V11.00.4: V10's blocks back on)
  }
  frameEditMask[FE_GEN_4] = frameEditMask[FE_GEN_4] | frameEditLockDriven[FE_GEN_4]; // lock-driving blocks on
  frameEditMaskSA[FE_GEN_4] = frameEditMaskSA[FE_GEN_4] | 0x1F000ULL;  // bits 12-16 on: Motor_2, Motor_5, Bremse_5, Bremse_8, Getriebe_1
  frameEditMaskSA[FE_GEN_4] = frameEditMaskSA[FE_GEN_4] | (1ULL << 5); // bit 5 Bremse_4 on (the lock request)
  frameEditMaskSA[FE_GEN_4] = frameEditMaskSA[FE_GEN_4] & ~(1ULL << 9);  // bit 9 Bremse_11 off (Gen4 doesn't read it)
  frameEditMaskSA[FE_GEN_4] = frameEditMaskSA[FE_GEN_4] & ~(1ULL << 10); // bit 10 Kombi_2 off (Gen4 doesn't read it)

  // ----- Gen5 0CQ / VAQ (FE_GEN_50): old OEM 0xFF -----
  // The VAQ (gen 52) shares this mask, so a VAQ unit keeps its saved (bench-proven)
  // OEM mask - only the lock-driving blocks are made sure of.
  if (haldexGeneration != 52)
  {
    if (frameEditMask[FE_GEN_50] == 0xFFULL || frameEditMask[FE_GEN_50] == 0x3FFULL)
    {
      frameEditMask[FE_GEN_50] = frameEditMaskDefaults[FE_GEN_50]; // -> the current default (V11.00.4: V10's blocks back on)
    }
  }
  frameEditMask[FE_GEN_50] = frameEditMask[FE_GEN_50] | frameEditLockDriven[FE_GEN_50]; // lock-driving blocks on
  // Standalone default stays all-on (shared with the VAQ); just make sure the lock request is on
  frameEditMaskSA[FE_GEN_50] = frameEditMaskSA[FE_GEN_50] | (1ULL << 4); // bit 4 ESP_14 on (the lock request)

  // ----- Gen5 0AY (FE_GEN_51): old OEM 0x0F, old standalone 0x3FFFF -----
  if (frameEditMask[FE_GEN_51] == 0x0FULL)
  {
    frameEditMask[FE_GEN_51] = frameEditMaskDefaults[FE_GEN_51]; // -> the current default (V11.00.4: V10's blocks back on)
  }
  frameEditMask[FE_GEN_51] = frameEditMask[FE_GEN_51] | frameEditLockDriven[FE_GEN_51]; // lock-driving blocks on
  if (frameEditMaskSA[FE_GEN_51] == 0x3FFFFULL)
  {
    frameEditMaskSA[FE_GEN_51] = frameEditMaskDefaultsSA[FE_GEN_51]; // -> + Getriebe_1, unread frames off
  }
  else
  {
    frameEditMaskSA[FE_GEN_51] = frameEditMaskSA[FE_GEN_51] | (1ULL << 18); // bit 18 Getriebe_1 on (new)
    frameEditMaskSA[FE_GEN_51] = frameEditMaskSA[FE_GEN_51] | (1ULL << 2);  // bit 2 Bremse_4 on (the lock request)
  }

  // ----- Learn table: the VAG lock requests changed, so the old table no longer fits -----
  if (haldexGeneration == 1 || haldexGeneration == 2 || haldexGeneration == 4 ||
      haldexGeneration == 50 || haldexGeneration == 51)
  {
    if (haldexLearnTableValid)
    {
      haldexLearnTableValid = false; // run Learn again after the update
      DEBUG("EEPROM - V11 lock request change: old learn table cleared, run Learn again");
    }
  }

  DEBUG("EEPROM - upgraded saved settings to V11.00.0!");
}

// Generations whose lock request (what a given lock % sends) changed in the 2026-11-27 lock-path fixes: a learn
// table recorded before maps the OLD request, so the "lp1127" one-off clears it.
static bool lockRequestChangedGeneration(uint8_t generation)
{
  switch (generation)
  {
  case 2:  // Gen2: per-unit 7H0 / 1K0 scale
  case 4:  // Gen4: lock % of the clutch capacity (was 0..14000 for 1-99 %)
  case 50: // 0CQ: ESP_19 speeds 0 km/h (were lock-scaled, which heated its temperature model and lowered byte 2)
  case 52: // VAQ: linear ESP_14 Quer request (was the (target + 20) / 2 curve)
  case 45: // Ford Kuga: engine torque is the lever (7000 Nm at any % before)
  case 21: // Volvo P2 pre-facelift: rpm is a gate now (the lock % was in the rpm field)
  case 3:  // Volvo P2 facelift: torque-field table (was the concave 0xBC scale)
  case 53: // Volvo SPC: lock-path frames filled in, 100 % = 0x0C95
    return true;
  default:
    return false;
  }
}

void readEEP() // function to read stored preferences into runtime variables
{              // start readEEP
#if detailedDebugEEP
  DEBUG("EEPROM initialising!"); // debug: EEPROM init start
#endif

  // use ESP32's 'Preferences' to remember settings. Every key lives in this one
  // namespace: Preferences ignores begin() once it is open, so the 38 further
  // begin("...") calls that were here never opened anything (removed V11.00.8).
  // The name stays "broadcastOpen" - renaming it would lose every saved setting.
  pref.begin("broadcastOpen", false);

  // First run: nothing saved yet, so write the defaults. (On the Teensy a blank
  // EEPROM read 255; here the check is "haldexGen has never been written" - the
  // old test read a key that never existed, so this branch never ran. V11.00.8)
  if (!pref.isKey("haldexGen")) // detect first run
  {                             // if first run
#if detailedDebugEEP
    DEBUG("First run..."); // debug: first run detected
#endif
    pref.putBool("broadcastOpen", broadcastOpenHaldexOverCAN); // save broadcast setting
    pref.putBool("isStandalone", isStandalone);                // save standalone setting
    pref.putBool("useCANifAvail", useCANifAvailable);          // save use CAN if available setting
    pref.putBool("disableControl", disableController);         // save controller disable
    pref.putBool("followBrake", followBrake);                  // save follow brake
    pref.putBool("followHandbrake", followHandbrake);          // save follow handbrake
    pref.putBool("invertBrake", invertBrake);                  // save invert brake
    pref.putBool("invertHandbrake", invertHandbrake);          // save invert handbrake
    pref.putBool("followABS", followABS);                      // save follow ABS
    pref.putBool("evenLock", evenLockScale);                   // save Gen4 / 0AY even lock scale (V12.00.8)
    pref.putBool("kuga9V4N", kugaVariant9V4N);                 // save Kuga unit = 9V4N (V12.00.5)
    pref.putBool("v21PosTq", volvoP2G2PositiveTorque);         // save gen 21 positive torque lever (V12.00.5)
    pref.putBool("tcForceMode", tcForceMode);                  // save tc force mode
    pref.putBool("extBtnForceMode", extBtnForceMode);          // save ext button force mode
    pref.putBool("hazardForceMode", hazardForceMode);          // save hazard force mode
    pref.putBool("dsbOnboardBtn", disableOnboardButton);       // save disable onboard button
    pref.putBool("dsbExtBtn", disableExternalButton);          // save disable external button
    pref.putBool("fixHunting", fixHunting);                    // save Motor_11 BPK-mode toggle
    pref.putBool("dangerZone", dangerZoneEnabled);             // save Danger Zone (full-duty 50:50)
    pref.putUShort("bpkCeilNm", bpkCeilingNm);                 // save per-car BPK ceiling (Nm)
    pref.putUChar("esp14Floor", esp14MinFloorPct);             // save ESP_14 launch PWM floor (%)
    pref.putString("llNotes", longLearnNotes);                 // save Long Learn notes (empty on first run)
    pref.putBytes("heldBack", heldBackIds, sizeof(heldBackIds)); // V11.00.7: car IDs Long Learn keeps from the Haldex (none)
    pref.putBool("canSleepEn", canSleepEnabled);               // save CAN-wake light sleep enable
    pref.putBool("benchMode", benchMode);                      // save bench mode (off)
    pref.putBool("canSleepAggr", canSleepAggressive);          // save aggressive CAN sleep enable
    pref.putUShort("lpWakeFps", lpWakeThresholdFps);           // save LP wake threshold (fps)
    pref.putUChar("sleepCal", sleepCalState);                  // save sleep auto-setup state
    pref.putUShort("sleepCalAvg", sleepCalAvgFps);             // save parked-bus average (fps)
    pref.putUChar("ledBrightness", ledBrightness);             // save LED brightness
    pref.putUShort("fdArbKbps", canFdArbKbps);                 // V11.00.19: CAN FD board arbitration rate
    pref.putUChar("fdDataX", canFdDataFactor);                 // V11.00.19: CAN FD board data-phase factor
    pref.putUChar("mgTorque", magnaTorqueMode);                // V12.00.0: Magna window mode
    pref.putChar("mgBiasLR", magnaBiasLR);                     // V12.00.0: Magna L/R split (not used yet)
    pref.putUChar("mgAddPct", magnaAddPct);                    // V12.00.0: Magna Add Lock, fixed %
    pref.putBool("mgThrOn", magnaThrAddOn);                    // V12.00.0: Magna Add Lock, throttle
    pref.putUChar("mgThrPct", magnaThrAddPct);
    pref.putUChar("mgThrStart", magnaThrAddStart);
    pref.putBool("mgStrOn", magnaSteerAddOn);                  // V12.00.0: Magna Add Lock, steering
    pref.putUChar("mgStrPct", magnaSteerAddPct);
    pref.putUShort("mgStrStart", magnaSteerAddStart);
    pref.putUShort("mgStrFull", magnaSteerAddFull);
    pref.putBool("mgStrOut", magnaSteerAddOutside);
    pref.putUShort("slipWheelbase", slipWheelbaseMm);                         // save vehicle wheelbase (mm)
    pref.putUShort("slipTrackFront", slipTrackFrontMm);                       // save vehicle front track (mm)
    pref.putUShort("slipTrackRear", slipTrackRearMm);                         // save vehicle rear track (mm)
    pref.putFloat("slipSteerRatio", slipSteeringRatio);                       // save steering ratio

    pref.putBool("otaUpdate", otaUpdate);                                            // save OTA update flag
    pref.putUChar("haldexGen", haldexGeneration);                                    // save haldex generation
    pref.putUChar("tcFMV", tcForceModeValue);                                        // save TC force mode value
    pref.putUChar("hazFMV", hazardForceModeValue);                                   // save Hazard force mode value
    pref.putUChar("extFMV", extBtnForceModeValue);                                   // save ExtBtn force mode value
    pref.putUChar("lastMode", lastMode);                                             // save last used mode
    pref.putUChar("disableThrottle", disableThrottle);                               // save throttle disable
    pref.putUShort("disengageUSpeed", disengageUnderSpeed);                          // save disengage under speed
    pref.putUShort("disengageASpeed", disengageAboveSpeed);                          // save disengage above speed
    pref.putBytes("speedArray", (byte *)(&speedArray), sizeof(speedArray));          // save speed array bytes
    pref.putBytes("throttleArray", (byte *)(&throttleArray), sizeof(throttleArray)); // save throttle array bytes
    pref.putBytes("lockArray", (byte *)(&lockArray), sizeof(lockArray));             // save lock array bytes
    pref.putULong64("lockPT", lockPTMask);                                           // save Expert PT cells (V11.00.12)
    pref.putBytes("steerArray", (byte *)(&steeringArray), sizeof(steeringArray));                   // save steering breakpoint bytes
    pref.putBytes("steerScale", (byte *)(&steeringLockScaleArray), sizeof(steeringLockScaleArray)); // save steering lock-scale bytes
    pref.putBool("learnOK", false);                                                  // learn table not valid on first run
    pref.putString("wifiPwd", wifiPassword);                                         // save WiFi password (empty = open network)
    pref.putString("wifiSsid", wifiSsid);                                            // save WiFi SSID (factory default on first run)
    pref.putString("wifiStaSsid", wifiStaSsid);                                      // save home-network SSID (empty = bridge mode off)
    pref.putString("wifiStaPwd", wifiStaPassword);                                   // save home-network password
    pref.putBool("udsMQBEn", liveDiagEnabled);                                       // save live-diagnostics enable (legacy key)
    pref.putUChar("forceModesPrio", forceModesPriority);                             // save force-modes priority order
    pref.putBool("driveModeFM", driveModeForce);                                     // save drive mode select force mode (off)
    pref.putBytes("driveModeFMV", driveModeForceValue, sizeof(driveModeForceValue)); // save drive mode table (defaults)
    pref.putFloat("lockReleaseRate", lockReleaseRatePerSec);                         // save lock release rate (%/s)
    pref.putBool("lockReleaseEn", lockReleaseEnabled);                               // save lock release enable
    pref.putBool("steerScaleEn", steeringScaleEnabled);                              // save steering-scale enable
    pref.putBool("steerThrEn", steeringThrottleOverrideEnabled);                     // save steering throttle override enable (off)
    pref.putUChar("steerThrLo", steeringThrottleOverrideStart);                      // save steering throttle override start % (40)
    pref.putUChar("steerThrHi", steeringThrottleOverrideFull);                       // save steering throttle override full % (75)
    pref.putBytes("feMask", frameEditMask, sizeof(frameEditMask));                    // save frame-edit masks (defaults)
    pref.putBytes("feMaskSA", frameEditMaskSA, sizeof(frameEditMaskSA));              // save standalone frame-edit masks (defaults)
    pref.putBool("v11Mig", true);                                                     // fresh install already has the V11 defaults - skip the V11 upgrade (it would clear a learn table made before the next boot)
  } // end if first run
  else // normal run: load stored values
  {
    broadcastOpenHaldexOverCAN = pref.getBool("broadcastOpen", false);      // load broadcast setting
    espNowEnabled = pref.getBool("espNowOn", true);                        // load gauges over ESP-NOW (default on)
    espNowControl = pref.getBool("espNowCtl", true);                       // load gauge control over ESP-NOW (default on)
    espNowSetRelayRate(pref.getUChar("canRelay", 0));                       // load CAN frame relay to gauges (default off)
    isStandalone = pref.getBool("isStandalone", false);                     // load standalone setting
    useCANifAvailable = pref.getBool("useCANifAvail", false);               // load use CAN if available setting
    disableController = pref.getBool("disableControl", false);              // load controller disable
    followBrake = pref.getBool("followBrake", false);                       // load follow brake
    followHandbrake = pref.getBool("followHandbrake", false);               // load follow handbrake
    invertBrake = pref.getBool("invertBrake", false);                       // load invert brake
    invertHandbrake = pref.getBool("invertHandbrake", false);               // load invert handbrake
    followABS = pref.getBool("followABS", true);                            // load follow ABS (default on - the Haldex's own safety)
    volvoP2G2PositiveTorque = pref.getBool("v21PosTq", false);             // load gen 21 positive torque lever (V12.00.5; default off)
    evenLockScale = pref.getBool("evenLock", false);                       // load Gen4 / 0AY even lock scale (V12.00.8; default off)
    kugaVariant9V4N = pref.getBool("kuga9V4N", false);                     // load Kuga unit = 9V4N (V12.00.5; default 8V41)
    // 2026-12-08: the five Volvo P1 settings (p1Source, p1SpeedKmh, p1Gear, p1TorqueFull, p1SlipKmh) were removed
    tcForceMode = pref.getBool("tcForceMode", false);                       // load tc force mode
    extBtnForceMode = pref.getBool("extBtnForceMode", false);               // load ext button force mode
    hazardForceMode = pref.getBool("hazardForceMode", false);               // load hazard force mode
    disableOnboardButton = pref.getBool("dsbOnboardBtn", false);            // load disable onboard button
    disableExternalButton = pref.getBool("dsbExtBtn", false);               // load disable external button
    fixHunting = pref.getBool("fixHunting", false);                         // load Motor_11 BPK-mode toggle
    dangerZoneEnabled = pref.getBool("dangerZone", false);      // load Danger Zone (full-duty 50:50)
    canSleepEnabled = pref.getBool("canSleepEn", true);                     // load CAN-wake light sleep enable
    benchMode = pref.getBool("benchMode", false);                           // load bench mode
    bleEnabled = pref.getBool("bleEn", true);                               // load BLE enable
    blePasskey = pref.getUInt("blePasskey", 0);                             // load BLE pairing code (0 = generate)
    canSleepAggressive = pref.getBool("canSleepAggr", false);               // load aggressive CAN sleep enable
    lpWakeThresholdFps = pref.getUShort("lpWakeFps", 1100);                  // load LP wake threshold (fps)
    sleepCalState = pref.getUChar("sleepCal", SLEEP_CAL_NONE);              // load sleep auto-setup state
    sleepCalAvgFps = pref.getUShort("sleepCalAvg", 0);                      // load parked-bus average (fps)
    ledBrightness = pref.getUChar("ledBrightness", ledBrightnessDefault); // load LED brightness
    canFdArbKbps = pref.getUShort("fdArbKbps", 500);       // V11.00.19: CAN FD board arbitration rate
    canFdDataFactor = pref.getUChar("fdDataX", 4);         // V11.00.19: CAN FD board data-phase factor
    magnaTorqueMode = pref.getUChar("mgTorque", MAGNA_TORQUE_FLOOR); // V12.00.0: Magna window mode (floor / pinned)
    if (magnaTorqueMode > MAGNA_TORQUE_PINNED)
      magnaTorqueMode = MAGNA_TORQUE_FLOOR;
    magnaBiasLR = (int8_t)constrain((int)pref.getChar("mgBiasLR", 0), -100, 100); // V12.00.0: future L/R split (0)
    magnaAddPct = (uint8_t)constrain((int)pref.getUChar("mgAddPct", 0), 0, 100);  // V12.00.0: Add Lock, fixed %
    magnaThrAddOn = pref.getBool("mgThrOn", false);
    magnaThrAddPct = (uint8_t)constrain((int)pref.getUChar("mgThrPct", 30), 0, 100);
    magnaThrAddStart = (uint8_t)constrain((int)pref.getUChar("mgThrStart", 20), 0, 95);
    magnaSteerAddOn = pref.getBool("mgStrOn", false);
    magnaSteerAddPct = (uint8_t)constrain((int)pref.getUChar("mgStrPct", 20), 0, 100);
    magnaSteerAddStart = (uint16_t)constrain((int)pref.getUShort("mgStrStart", 15), 0, 540);
    magnaSteerAddFull = (uint16_t)constrain((int)pref.getUShort("mgStrFull", 180), 1, 600);
    if (magnaSteerAddFull <= magnaSteerAddStart)
      magnaSteerAddFull = magnaSteerAddStart + 1;
    magnaSteerAddOutside = pref.getBool("mgStrOut", false);
    if (canFdArbKbps < 125 || canFdArbKbps > 1000)
      canFdArbKbps = 500;
    if (canFdDataFactor < 1 || canFdDataFactor > 10)
      canFdDataFactor = 4;
    slipWheelbaseMm = pref.getUShort("slipWheelbase", 2505);                     // load vehicle wheelbase (mm), default Audi TT Mk3
    slipTrackFrontMm = pref.getUShort("slipTrackFront", 1572);                  // load vehicle front track (mm), default Audi TT Mk3
    slipTrackRearMm = pref.getUShort("slipTrackRear", 1543);                    // load vehicle rear track (mm), default Audi TT Mk3
    slipSteeringRatio = pref.getFloat("slipSteerRatio", 15.0f);                 // load steering ratio, default Audi TT Mk3

    otaUpdate = pref.getBool("otaUpdate", false);                          // load OTA update flag
    haldexGeneration = pref.getUChar("haldexGen", 1);                      // load haldex generation with default
    if (haldexGeneration == 5) haldexGeneration = 50;                      // migrate legacy Gen5 -> Gen5 (0CQ)
    // 2026-12-01: a unit set up from an erased flash (web installer) saved generation 0 on its first boot -
    // haldexGeneration had no starting value. 0 has no frame blocks: OEM mode passed the car's frames untouched
    // (no pump with the engine off), standalone sent no Gen1 bus, the Frame Editing card said "Not available",
    // and the web dropdown still showed Gen1. Anything not in the list (42 = serial-lab bench only) -> Gen1, saved.
    if (!isSupportedGeneration(haldexGeneration) && haldexGeneration != 42)
    {
      DEBUG("EEPROM - saved generation %u is not valid, set to Gen1", (unsigned)haldexGeneration);
      haldexGeneration = 1;
      pref.putUChar("haldexGen", haldexGeneration);
    }
    udsApplyDefaultIds(); // UDS pair follows the generation from boot (0x71E/0x788 for the VAQ), not only once the poller connects
    // V11.00.14: a unit still on the old one-for-all geometry (Audi TT Mk3, also
    // what a first boot saves) gets its generation's car instead. Typed-in figures stay.
    vehicleGeometryFollowGeneration(0, haldexGeneration);
    tcForceModeValue = pref.getUChar("tcFMV", 2);                          // load TC force mode value (default 50:50)
    hazardForceModeValue = pref.getUChar("hazFMV", 2);                     // load Hazard force mode value
    extBtnForceModeValue = pref.getUChar("extFMV", 2);                     // load ExtBtn force mode value
    lastMode = pref.getUChar("lastMode", 0);                               // load last mode with default
    disableThrottle = pref.getUChar("disableThrottle", 0);                 // load throttle disable with default
    state.pedalThreshold = disableThrottle;                               // apply throttle disable to state
    disengageUnderSpeed = pref.getUShort("disengageUSpeed", 0);            // load disengage under speed
    disengageAboveSpeed = pref.getUShort("disengageASpeed", 0);            // load disengage above speed
    pref.getBytes("speedArray", &speedArray, sizeof(speedArray));          // read speed array bytes
    pref.getBytes("throttleArray", &throttleArray, sizeof(throttleArray)); // read throttle array bytes
    pref.getBytes("lockArray", &lockArray, sizeof(lockArray));             // read lock array bytes
    for (uint8_t t = 0; t < throttleArrayCount; t++)                        // V11.00.12: a cell is 0-100, never more
      for (uint8_t sp = 0; sp < speedArrayCount; sp++)
        if (lockArray[t][sp] > 100)
          lockArray[t][sp] = 100;
    lockPTMask = pref.getULong64("lockPT", 0) & LOCK_PT_ALL;              // Expert PT cells (missing on older saves = none)
    if (pref.getBytesLength("steerArray") == sizeof(steeringArray))
      pref.getBytes("steerArray", &steeringArray, sizeof(steeringArray)); // read steering breakpoints (keep defaults if absent)
    if (pref.getBytesLength("steerScale") == sizeof(steeringLockScaleArray))
      pref.getBytes("steerScale", &steeringLockScaleArray, sizeof(steeringLockScaleArray)); // read steering lock-scale (keep defaults if absent)
    haldexLearnTableValid = pref.getBool("learnOK", false);                // read learn table valid flag
    if (haldexLearnTableValid)
    {
      pref.getBytes("learnTbl", haldexLearnTable, sizeof(haldexLearnTable)); // read learn table bytes
    }
    pref.getString("wifiPwd", wifiPassword, sizeof(wifiPassword)); // load WiFi AP password
    pref.getString("wifiSsid", wifiSsid, sizeof(wifiSsid));        // load WiFi AP SSID
    if (wifiSsid[0] == '\0')                                       // legacy installs: missing key
    {
      strncpy(wifiSsid, wifiHostNameDefault, sizeof(wifiSsid) - 1); // restore factory default
    }
    pref.getString("wifiStaSsid", wifiStaSsid, sizeof(wifiStaSsid));        // load home-network SSID (missing key = "" = bridge mode off)
    pref.getString("wifiStaPwd", wifiStaPassword, sizeof(wifiStaPassword)); // load home-network password
    liveDiagEnabled = pref.getBool("udsMQBEn", false);             // load live-diagnostics enable (legacy key)
    forceModesPriority = pref.getUChar("forceModesPrio", 0);       // load force-modes priority (0=Haz>TC>Ext)
    driveModeForce = pref.getBool("driveModeFM", false);           // load drive mode select force mode (default off)
    if (pref.getBytesLength("driveModeFMV") == sizeof(driveModeForceValue))
      pref.getBytes("driveModeFMV", driveModeForceValue, sizeof(driveModeForceValue)); // load drive mode table (keep defaults if absent)
    lockReleaseRatePerSec = pref.getFloat("lockReleaseRate", 120.0f); // load lock release rate (%/s)
    lockReleaseEnabled = pref.getBool("lockReleaseEn", true);        // load lock release enable
    steeringScaleEnabled = pref.getBool("steerScaleEn", true);       // load steering-scale enable
    steeringThrottleOverrideEnabled = pref.getBool("steerThrEn", false);                             // load steering throttle override enable (missing = off)
    steeringThrottleOverrideStart = pref.getUChar("steerThrLo", STEERING_THROTTLE_START_DEFAULT);   // load steering throttle override start %
    steeringThrottleOverrideFull = pref.getUChar("steerThrHi", STEERING_THROTTLE_FULL_DEFAULT);     // load steering throttle override full %
    if (steeringThrottleOverrideFull > 100 || steeringThrottleOverrideStart >= steeringThrottleOverrideFull)
    {
      steeringThrottleOverrideStart = STEERING_THROTTLE_START_DEFAULT; // bad saved pair: go back to 40
      steeringThrottleOverrideFull = STEERING_THROTTLE_FULL_DEFAULT;   // and 75
    }
    bpkCeilingNm = pref.getUShort("bpkCeilNm", 220);                 // load per-car BPK ceiling (Nm)
    esp14MinFloorPct = pref.getUChar("esp14Floor", 0);              // load ESP_14 launch PWM floor (%)
    pref.getString("llNotes", longLearnNotes, sizeof(longLearnNotes)); // load Long Learn notes (empty if absent)
    if (pref.getBytesLength("heldBack") == sizeof(heldBackIds))
      pref.getBytes("heldBack", heldBackIds, sizeof(heldBackIds)); // V11.00.7: car IDs Long Learn keeps from the Haldex
    bool frameEditMasksChanged = false;
    // V11.00.1: the masks are one 8-byte number per generation, and the list got
    // longer (spare V12 slot + Volvo P1). A save from an older version has fewer
    // numbers: load the ones it has and give the new generations their defaults,
    // so nobody loses their frame-edit choices. V11.00.13: Land Rover (FE_GEN_LANDROVER_GEN4)
    // is appended as slot 9 for exactly this reason - a 9-slot save from 11.00.9-11.00.12 loads
    // slots 0-8 into the same generations and slot 9 gets its defaults (OEM 0x07, standalone all 24 on).
    uint8_t savedSlots = pref.getBytesLength("feMask") / sizeof(uint64_t); // generations in the saved normal-mode masks
    if (savedSlots > 0 && savedSlots <= FE_GEN_COUNT &&
        pref.getBytesLength("feMask") == savedSlots * sizeof(uint64_t))
    {
      pref.getBytes("feMask", frameEditMask, savedSlots * sizeof(uint64_t)); // load the saved frame-edit masks
      for (uint8_t i = savedSlots; i < FE_GEN_COUNT; i++)
      {
        frameEditMask[i] = frameEditMaskDefaults[i]; // generation added since that save: use its default
        frameEditMasksChanged = true;
      }
      if (savedSlots > FE_GEN_50 && frameEditMask[FE_GEN_50] == 0x000003FFULL)
      {
        frameEditMask[FE_GEN_50] = frameEditMaskDefaults[FE_GEN_50]; // migrate old 0CQ normal default: Motor_14/ESP_07 passthrough
        frameEditMasksChanged = true;
      }
    }
    else
    {
      for (uint8_t i = 0; i < FE_GEN_COUNT; i++)
        frameEditMask[i] = frameEditMaskDefaults[i];                 // legacy install: use normal defaults
      frameEditMasksChanged = true;
    }
    savedSlots = pref.getBytesLength("feMaskSA") / sizeof(uint64_t); // generations in the saved standalone masks
    if (savedSlots > 0 && savedSlots <= FE_GEN_COUNT &&
        pref.getBytesLength("feMaskSA") == savedSlots * sizeof(uint64_t))
    {
      pref.getBytes("feMaskSA", frameEditMaskSA, savedSlots * sizeof(uint64_t)); // load the saved standalone masks
      for (uint8_t i = savedSlots; i < FE_GEN_COUNT; i++)
      {
        frameEditMaskSA[i] = frameEditMaskDefaultsSA[i]; // generation added since that save: all its frames on
        frameEditMasksChanged = true;
      }
    }
    else
    {
      for (uint8_t i = 0; i < FE_GEN_COUNT; i++)
        frameEditMaskSA[i] = frameEditMaskDefaultsSA[i];             // legacy install: use standalone all-on defaults
      frameEditMasksChanged = true;
    }
    // V11.00.5 Volvo Gen4 (P3): the blocks the unit can't run without are kept on,
    // whatever was saved - OEM: the lock inputs (wheel speeds, engine torque,
    // engine rpm); standalone: the same plus the CEM configuration page (without
    // it the unit goes into limp 32 s after power-up). Bench 2026-11-07.
    if (frameEditKeepRequired()) // shared with the config restore (/api/backup)
      frameEditMasksChanged = true;
    // V11.00.0 one-off upgrade (OEM code spec, documents/haldex-binaries/). Runs once,
    // then "v11Mig" is saved so it never runs again.
    if (!pref.getBool("v11Mig", false))
    {
      migrateSettingsToV11();
      frameEditMasksChanged = true;
      pref.putBool("v11Mig", true);                         // done - don't run again
      pref.putBool("learnOK", haldexLearnTableValid);       // save the learn table state after the upgrade
    }

    // V11.00.4 one-off fix (Gen1 02D, OEM mode). The V11.00.0 upgrade above switched
    // Motor_3 and Bremse_1 off, and with the car's own Bremse_1 reaching the 02D a parked
    // Gen1 stopped at ~42 % and dropped on the brake pedal. Switch both back on, as V10
    // had them. A Gen1 learn table was recorded against that cap, so it's cleared too.
    // Runs once, then "v1104G1" is saved so it never runs again.
    if (!pref.getBool("v1104G1", false))
    {
      frameEditMask[FE_GEN_1] = frameEditMask[FE_GEN_1] | (1ULL << 1); // bit 1 Motor_3 on (as V10)
      frameEditMask[FE_GEN_1] = frameEditMask[FE_GEN_1] | (1ULL << 2); // bit 2 Bremse_1 on (as V10)
      frameEditMasksChanged = true;
      if (haldexGeneration == 1 && haldexLearnTableValid)
      {
        haldexLearnTableValid = false;                  // learned under the ~42 % cap - run Learn again
        pref.putBool("learnOK", haldexLearnTableValid); // save the cleared state
        DEBUG("EEPROM - V11.00.4 Gen1 fix: old learn table cleared, run Learn again");
      }
      pref.putBool("v1104G1", true); // done - don't run again
    }

    // V11.00.4 one-off fix for the other generations (OEM mode), same reason as Gen1:
    // V11.00.0 switched off frame edits V10 had on - on the spec's word, not a bench test -
    // and let the car's brake bits / brake pressure reach the unit. Switch V10's blocks
    // back on. A learn table for these generations is cleared (recorded with the old
    // frames). A VAQ (gen 52) keeps its saved mask, as the V11.00.0 upgrade did.
    // Runs once, then "v1104Gx" is saved so it never runs again. Separate from "v1104G1"
    // so a Gen1 that already ran that one doesn't lose its new learn table.
    if (!pref.getBool("v1104Gx", false))
    {
      frameEditMask[FE_GEN_2] = frameEditMask[FE_GEN_2] | (1ULL << 1); // Gen2 bit 1 Motor_3 on (as V10)
      frameEditMask[FE_GEN_2] = frameEditMask[FE_GEN_2] | (1ULL << 2); // Gen2 bit 2 Bremse_1 on (as V10)
      frameEditMask[FE_GEN_2] = frameEditMask[FE_GEN_2] | (1ULL << 3); // Gen2 bit 3 Bremse_2 on (as V10)
      frameEditMask[FE_GEN_4] = frameEditMask[FE_GEN_4] | (1ULL << 0); // Gen4 bit 0 LW_1 on (as V10)
      frameEditMask[FE_GEN_4] = frameEditMask[FE_GEN_4] | (1ULL << 2); // Gen4 bit 2 Bremse_1 on (as V10)
      frameEditMask[FE_GEN_4] = frameEditMask[FE_GEN_4] | (1ULL << 3); // Gen4 bit 3 Bremse_2 on (as V10)
      if (haldexGeneration != 52)
      {
        frameEditMask[FE_GEN_50] = frameEditMask[FE_GEN_50] | (1ULL << 1); // 0CQ bit 1 Getriebe_11 on (as V10)
        frameEditMask[FE_GEN_50] = frameEditMask[FE_GEN_50] | (1ULL << 5); // 0CQ bit 5 ESP_10 on (as V10)
        frameEditMask[FE_GEN_50] = frameEditMask[FE_GEN_50] | (1ULL << 6); // 0CQ bit 6 ESP_05 on (as V10)
        frameEditMask[FE_GEN_50] = frameEditMask[FE_GEN_50] | (1ULL << 7); // 0CQ bit 7 EPB_01 on (as V10)
      }
      frameEditMask[FE_GEN_51] = frameEditMask[FE_GEN_51] | (1ULL << 0); // 0AY bit 0 Motor_1 on (as V10)
      frameEditMask[FE_GEN_51] = frameEditMask[FE_GEN_51] | (1ULL << 3); // 0AY bit 3 LW_1 on (as V10)
      frameEditMasksChanged = true;
      if ((haldexGeneration == 2 || haldexGeneration == 4 || haldexGeneration == 50 || haldexGeneration == 51) &&
          haldexLearnTableValid)
      {
        haldexLearnTableValid = false;                  // learned with the old frames - run Learn again
        pref.putBool("learnOK", haldexLearnTableValid); // save the cleared state
        DEBUG("EEPROM - V11.00.4 fix: old learn table cleared, run Learn again");
      }
      pref.putBool("v1104Gx", true); // done - don't run again
    }

    // 2026-11-27 one-off (lock-path audit, documents/haldex-binaries/leaf_trace/lockpath_<unit>.md). Default changes
    // that are not "required" blocks, so frameEditKeepRequired() can't bring them to a saved mask:
    //  - Gen4 OEM: Bremse_3 (4) OFF - our equal wheel speeds hid real slip from the 0BR's plate heat model and its
    //    300 C cut-out (lockpath_gen4_0br #1). A safety item, so it is applied to saved masks once.
    //  - 0CQ / VAQ OEM: ESP_19 (0) OFF - same reason as Gen4 Bremse_3 (the car's real slip feeds the 0CQ's clutch-
    //    temperature model, lockfix_gen5_0cq_speeds).
    //  - Gen1 both modes: Kombi_1 (6) ON - our b1.1 = Follow Handbrake; without it the 02D's own wire / the car's
    //    Kombi_1 opened the clutch on a handbrake pull at our fake 12.8 km/h (lockpath_gen1_02d F3).
    // A learn table on a generation whose lock request changed in this release is cleared (it maps the old request).
    // Runs once, then "lp1127" is saved so it never runs again.
    if (!pref.getBool("lp1127", false))
    {
      frameEditMask[FE_GEN_4] = frameEditMask[FE_GEN_4] & ~(1ULL << 4);   // Gen4 OEM Bremse_3 = the car's
      frameEditMask[FE_GEN_50] = frameEditMask[FE_GEN_50] & ~(1ULL << 0); // 0CQ / VAQ OEM ESP_19 = the car's (real slip for its clutch-temperature model)
      frameEditMask[FE_GEN_1] = frameEditMask[FE_GEN_1] | (1ULL << 6);    // Gen1 OEM Kombi_1 ours
      frameEditMaskSA[FE_GEN_1] = frameEditMaskSA[FE_GEN_1] | (1ULL << 6); // Gen1 standalone Kombi_1 ours
      frameEditMasksChanged = true;
      if (lockRequestChangedGeneration(haldexGeneration) && haldexLearnTableValid)
      {
        haldexLearnTableValid = false;                  // learned against the old lock request - run Learn again
        pref.putBool("learnOK", haldexLearnTableValid); // save the cleared state
        DEBUG("EEPROM - 2026-11-27 lock-path fix: old learn table cleared, run Learn again");
      }
      pref.putBool("lp1127", true); // done - don't run again
    }

    // V11.00.16 one-off (Volvo P1, gen 31): OEM mode outside Stock now sends our lock inputs (torque, rpm,
    // wheel / road speed, brake, handbrake, pulse counters - frameEditMaskDefaults). A saved P1 OEM mask still
    // on the old default (0 = untouched passthrough in every mode) moves to the new default; a mask someone
    // changed keeps its choices (frameEditKeepRequired above already switched torque / rpm / speeds on).
    // A P1 car also gets Follow Brake on (the brake opens the clutch, as stock); it can be switched off.
    // Runs once, then "p1oem16" is saved so it never runs again.
    if (!pref.getBool("p1oem16", false))
    {
      if ((frameEditMask[FE_GEN_VOLVO_P1] & ~frameEditLockDriven[FE_GEN_VOLVO_P1]) == 0)
      {
        frameEditMask[FE_GEN_VOLVO_P1] = frameEditMaskDefaults[FE_GEN_VOLVO_P1]; // old default (only the forced blocks) -> new default
        frameEditMasksChanged = true;
      }
      if (haldexGeneration == GEN_VOLVO_P1 && !followBrake)
      {
        followBrake = true;                        // P1 default: follow the brake
        pref.putBool("followBrake", followBrake); // save it
      }
      pref.putBool("p1oem16", true); // done - don't run again
    }

    // V12.00.0 one-off: slot 5 was a spare placeholder and now holds gen 60 - reset it to its defaults once
    // ("mg1200" is saved so it never runs again). Slot 10 (FE_GEN_MAGNA_FD) is new: it got its defaults above.
    if (!pref.getBool("mg1200", false))
    {
      frameEditMask[FE_GEN_MAGNA_CAN] = frameEditMaskDefaults[FE_GEN_MAGNA_CAN];
      frameEditMaskSA[FE_GEN_MAGNA_CAN] = frameEditMaskDefaultsSA[FE_GEN_MAGNA_CAN];
      frameEditMasksChanged = true;
      pref.putBool("mg1200", true); // done - don't run again
    }

    if (frameEditMasksChanged)
    {
      pref.putBytes("feMask", frameEditMask, sizeof(frameEditMask));       // persist missing normal defaults
      pref.putBytes("feMaskSA", frameEditMaskSA, sizeof(frameEditMaskSA)); // persist missing standalone defaults
    }

    switch (lastMode) // map stored lastMode to runtime enum
    {
    case 0:
      state.mode = MODE_STOCK;  // set MODE_STOCK
      break;
    case 1:
      state.mode = MODE_FWD;    // set MODE_FWD
      break;
    case 2:
      state.mode = MODE_5050;   // set MODE_5050
      break;
    case 3:
      state.mode = MODE_6040;   // set MODE_6040
      break;
    case 4:
      state.mode = MODE_7525;   // set MODE_7525
      break;
    case 5:
      state.mode = MODE_EXPERT; // set MODE_EXPERT
      break;
    default:                    // unrecognized value
      state.mode = MODE_FWD;    // default to MODE_FWD
      break;
    } 
    if (isStandalone && state.mode == MODE_STOCK && !disableController)
    {
      state.mode = MODE_FWD; // V11.00.12: standalone has no Stock (older firmware could save it)
      lastMode = state.mode; // V12.00.0: and remember it, as setStandaloneMode() does - /api/settings showed Stock until a mode change
    }
  }

#if detailedDebugEEP
  DEBUG("EEPROM initialised with...");                                                           // debug: print loaded prefs
  DEBUG("    Broadcast OpenHaldex over CAN: %s", broadcastOpenHaldexOverCAN ? "true" : "false"); // debug broadcast
  DEBUG("    Standalone mode: %s", isStandalone ? "true" : "false");                             // debug standalone
  DEBUG("    Follow handbrake: %s", followHandbrake ? "true" : "false");                         // debug handbrake
  DEBUG("    Follow brake: %s", followBrake ? "true" : "false");                                 // debug brake
  DEBUG("    Invert handbrake: %s", invertHandbrake ? "true" : "false");                         // debug invert handbrake
  DEBUG("    Invert brake: %s", invertBrake ? "true" : "false");                                 // debug invert brake
  DEBUG("    tcForceMode: %s", tcForceMode ? "true" : "false");                                  // debug tc force mode
  DEBUG("    extBtnForceMode: %s", extBtnForceMode ? "true" : "false");                          // debug ext btn force

  DEBUG("    Haldex Generation: %d", haldexGeneration); // debug haldex gen
  DEBUG("    Force Mode TC/Haz/Ext: %d/%d/%d", tcForceModeValue, hazardForceModeValue, extBtnForceModeValue);
  DEBUG("    Last Mode: %d", lastMode);                      // debug last mode
  DEBUG("    Disable Under Speed: %d", disengageUnderSpeed); // debug disengage under speed
  DEBUG("    Disable Above Speed: %d", disengageAboveSpeed); // debug disengage above speed
  DEBUG("    System Update on Reboot: %d", otaUpdate);       // debug ota update flag
#endif
} 

void writeEEP(void *arg) // task function to periodically write preferences
{                        // start writeEEP
  while (1)              // loop forever in task
  {
    stackwriteEEP = uxTaskGetStackHighWaterMark(NULL); // record stack high watermark

#if detailedDebugEEP
    DEBUG("Writing EEPROM..."); // debug: writing prefs
#endif

    // update EEP only if changes have been made
    pref.putBool("broadcastOpen", broadcastOpenHaldexOverCAN); // write broadcast setting
    pref.putBool("espNowOn", espNowEnabled);                   // write gauges over ESP-NOW
    pref.putBool("espNowCtl", espNowControl);                  // write gauge control over ESP-NOW
    pref.putUChar("canRelay", espNowRelayRate());              // write CAN frame relay to gauges
    pref.putBool("isStandalone", isStandalone);                // write standalone setting
    pref.putBool("useCANifAvail", useCANifAvailable);          // write use CAN if available setting
    pref.putBool("disableControl", disableController);         // write controller disable
    pref.putBool("followBrake", followBrake);                  // write follow brake
    pref.putBool("followHandbrake", followHandbrake);          // write follow handbrake
    pref.putBool("invertBrake", invertBrake);                  // write invert brake
    pref.putBool("invertHandbrake", invertHandbrake);          // write invert handbrake
    pref.putBool("followABS", followABS);                      // write follow ABS
    pref.putBool("evenLock", evenLockScale);                   // write Gen4 / 0AY even lock scale (V12.00.8)
    pref.putBool("kuga9V4N", kugaVariant9V4N);                 // write Kuga unit = 9V4N (V12.00.5)
    pref.putBool("v21PosTq", volvoP2G2PositiveTorque);         // write gen 21 positive torque lever (V12.00.5)
    pref.putBool("tcForceMode", tcForceMode);                  // write tc force mode
    pref.putBool("extBtnForceMode", extBtnForceMode);          // write ext button force mode
    pref.putBool("hazardForceMode", hazardForceMode);          // write hazard force mode
    pref.putBool("dsbOnboardBtn", disableOnboardButton);       // write disable onboard button
    pref.putBool("dsbExtBtn", disableExternalButton);          // write disable external button
    // V11.00.8: a Learn / Long Learn run changes these temporarily (half-built table,
    // "every block ours", test values) - write them only when no run is active, so a
    // power cut mid-run keeps the last finished state.
    const bool learnRunning = haldexLearnActive || longLearnActive;
    if (!learnRunning)
    {
      pref.putBool("fixHunting", fixHunting); // write Motor_11 BPK-mode toggle
    }
    pref.putBool("dangerZone", dangerZoneEnabled);             // write Danger Zone (full-duty 50:50)
    pref.putBool("canSleepEn", canSleepEnabled);               // write CAN-wake light sleep enable
    pref.putBool("benchMode", benchMode);                      // write bench mode
    pref.putBool("bleEn", bleEnabled);                         // write BLE enable
    pref.putUInt("blePasskey", blePasskey);                    // write BLE pairing code
    pref.putBool("canSleepAggr", canSleepAggressive);          // write aggressive CAN sleep enable
    pref.putUShort("lpWakeFps", lpWakeThresholdFps);           // write LP wake threshold (fps)
    pref.putUChar("sleepCal", sleepCalState);                  // write sleep auto-setup state
    pref.putUShort("sleepCalAvg", sleepCalAvgFps);             // write parked-bus average (fps)
    pref.putUChar("ledBrightness", ledBrightness);             // write LED brightness
    pref.putUShort("fdArbKbps", canFdArbKbps);                 // V11.00.19: CAN FD board arbitration rate
    pref.putUChar("fdDataX", canFdDataFactor);                 // V11.00.19: CAN FD board data-phase factor
    pref.putUChar("mgTorque", magnaTorqueMode);                // V12.00.0: Magna window mode
    pref.putChar("mgBiasLR", magnaBiasLR);                     // V12.00.0: Magna L/R split (not used yet)
    pref.putUChar("mgAddPct", magnaAddPct);                    // V12.00.0: Magna Add Lock, fixed %
    pref.putBool("mgThrOn", magnaThrAddOn);                    // V12.00.0: Magna Add Lock, throttle
    pref.putUChar("mgThrPct", magnaThrAddPct);
    pref.putUChar("mgThrStart", magnaThrAddStart);
    pref.putBool("mgStrOn", magnaSteerAddOn);                  // V12.00.0: Magna Add Lock, steering
    pref.putUChar("mgStrPct", magnaSteerAddPct);
    pref.putUShort("mgStrStart", magnaSteerAddStart);
    pref.putUShort("mgStrFull", magnaSteerAddFull);
    pref.putBool("mgStrOut", magnaSteerAddOutside);
    pref.putUShort("slipWheelbase", slipWheelbaseMm);                         // write vehicle wheelbase (mm)
    pref.putUShort("slipTrackFront", slipTrackFrontMm);                       // write vehicle front track (mm)
    pref.putUShort("slipTrackRear", slipTrackRearMm);                         // write vehicle rear track (mm)
    pref.putFloat("slipSteerRatio", slipSteeringRatio);                       // write steering ratio

    pref.putUChar("haldexGen", haldexGeneration);                                    // write haldex generation
    pref.putUChar("tcFMV", tcForceModeValue);                                        // write TC force mode value
    pref.putUChar("hazFMV", hazardForceModeValue);                                   // write Hazard force mode value
    pref.putUChar("extFMV", extBtnForceModeValue);                                   // write ExtBtn force mode value
    pref.putUChar("lastMode", lastMode);                                             // write last mode
    pref.putUChar("disableThrottle", disableThrottle);                               // write throttle disable
    pref.putUShort("disengageUSpeed", disengageUnderSpeed);                          // write disengage under speed
    pref.putUShort("disengageASpeed", disengageAboveSpeed);                          // write disengage above speed
    pref.putBytes("speedArray", (byte *)(&speedArray), sizeof(speedArray));          // write speed array
    pref.putBytes("throttleArray", (byte *)(&throttleArray), sizeof(throttleArray)); // write throttle array
    pref.putBytes("lockArray", (byte *)(&lockArray), sizeof(lockArray));             // write lock array
    pref.putULong64("lockPT", lockPTMask);                                           // write Expert PT cells (V11.00.12)
    pref.putBytes("steerArray", (byte *)(&steeringArray), sizeof(steeringArray));                   // write steering breakpoints
    pref.putBytes("steerScale", (byte *)(&steeringLockScaleArray), sizeof(steeringLockScaleArray)); // write steering lock-scale
    if (!learnRunning)
    {
      pref.putBool("learnOK", haldexLearnTableValid); // write learn valid flag
      if (haldexLearnTableValid)
      {
        pref.putBytes("learnTbl", haldexLearnTable, sizeof(haldexLearnTable)); // write learn table bytes
      }
    }
    pref.putString("wifiSsid", wifiSsid);    // write WiFi AP SSID
    pref.putString("wifiPwd", wifiPassword); // write WiFi AP password
    pref.putString("wifiStaSsid", wifiStaSsid);    // write home-network (bridge mode) SSID
    pref.putString("wifiStaPwd", wifiStaPassword); // write home-network password
    pref.putBool("udsMQBEn", liveDiagEnabled); // write live-diagnostics enable (legacy key)
    pref.putUChar("forceModesPrio", forceModesPriority);      // write force-modes priority order
    pref.putBool("driveModeFM", driveModeForce);              // write drive mode select force mode
    pref.putBytes("driveModeFMV", driveModeForceValue, sizeof(driveModeForceValue)); // write drive mode table
    pref.putFloat("lockReleaseRate", lockReleaseRatePerSec);  // write lock release rate (%/s)
    pref.putBool("lockReleaseEn", lockReleaseEnabled);        // write lock release enable
    pref.putBool("steerScaleEn", steeringScaleEnabled);       // write steering-scale enable
    pref.putBool("steerThrEn", steeringThrottleOverrideEnabled); // write steering throttle override enable
    pref.putUChar("steerThrLo", steeringThrottleOverrideStart);  // write steering throttle override start %
    pref.putUChar("steerThrHi", steeringThrottleOverrideFull);   // write steering throttle override full %
    if (!learnRunning)
    {
      pref.putUShort("bpkCeilNm", bpkCeilingNm); // write per-car BPK ceiling (Nm)
    }
    pref.putUChar("esp14Floor", esp14MinFloorPct);           // write ESP_14 launch PWM floor (%)
    pref.putString("llNotes", longLearnNotes);                // write Long Learn chassis/car notes
    if (!learnRunning)
    {
      pref.putBytes("heldBack", heldBackIds, sizeof(heldBackIds));         // write the car IDs Long Learn keeps from the Haldex
      pref.putBytes("feMask", frameEditMask, sizeof(frameEditMask));       // write frame-edit masks
      pref.putBytes("feMaskSA", frameEditMaskSA, sizeof(frameEditMaskSA)); // write standalone frame-edit masks
    }

#if detailedDebugEEP
    DEBUG("Written EEPROM with data:");                                                            // debug: print written prefs
    DEBUG("    Broadcast OpenHaldex over CAN: %s", broadcastOpenHaldexOverCAN ? "true" : "false"); // debug broadcast
    DEBUG("    Standalone mode: %s", isStandalone ? "true" : "false");                             // debug standalone
    DEBUG("    Follow handbrake: %s", followHandbrake ? "true" : "false");                         // debug handbrake
    DEBUG("    Follow brake: %s", followBrake ? "true" : "false");                                 // debug brake
    DEBUG("    Invert handbrake: %s", invertHandbrake ? "true" : "false");                         // debug invert handbrake
    DEBUG("    Invert brake: %s", invertBrake ? "true" : "false");                                 // debug invert brake
    DEBUG("    Haldex Generation: %d", haldexGeneration);                                          // debug haldex gen
    DEBUG("    tcForceMode: %s", tcForceMode ? "true" : "false");                                  // debug tc force mode
    DEBUG("    extBtnForceMode: %s", extBtnForceMode ? "true" : "false");                          // debug ext btn force
    DEBUG("    Force Mode TC/Haz/Ext: %d/%d/%d", tcForceModeValue, hazardForceModeValue, extBtnForceModeValue);
    DEBUG("    Last Mode: %d", lastMode);                      // debug last mode
    DEBUG("    Disable Below Throttle: %d", disableThrottle);  // debug disable throttle
    DEBUG("    Disable Under Speed: %d", disengageUnderSpeed); // debug disengage under speed
    DEBUG("    Disable Above Speed: %d", disengageAboveSpeed); // debug disengage above speed
#endif

    vTaskDelay(eepRefresh / portTICK_PERIOD_MS); // wait before next write
  } // end while
} // end writeEEP
