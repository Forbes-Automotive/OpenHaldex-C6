#include "IO/IO.h"
#include "CAN/CAN.h"
#include "UI/WiFiSetup.h"
#include "UI/OTA.h" // otaWebClientActive(): bridge-mode browsers hold WiFi up
#include "UI/ESPNow.h" // espNowClientActive(): a gauge on ESP-NOW holds WiFi up
#include "UI/Analyzer.h" // setAnalyzerMode(): enabling the controller leaves analyzer mode
#include "esp_pm.h"                // release/take the no-light-sleep lock around deliberate sleep

// ---- Defines -------------------------------------------------------------------

// Low-power state: 
//   WATCHING = WiFi Active, Normal IO
//   SLEEPING = WiFi Off, LED off, and (if canSleepAggressive) CAN transceivers in standby
//   using GPIO ISR Wake on the CAN_RX pins.
#define LP_WATCHING 0
#define LP_SLEEPING 1

// ---- Statics -------------------------------------------------------------------

static uint8_t  lpState              = LP_WATCHING;
static uint32_t lpNoClientsSince     = 0;
static uint32_t lpLastFpsCheck       = 0;
static uint32_t lpLastChassisSnap    = 0;
static uint32_t lpLastHaldexSnap     = 0;
static uint32_t lpChassisFps         = 0;
static uint32_t lpHaldexFps          = 0;

// Bench self-test (button held at power-up): owns the LED and keeps low power off.
static volatile bool bootSelfTestActive = false;

static uint32_t sleepCalSum          = 0; // chassis fps summed over the current window
static uint16_t sleepCalSecs         = 0; // seconds in the current window

// Bench mode support (PR #39): latches true the first time real CAN traffic is
// seen on either bus this power cycle. Once set, benchMode stops suppressing
// sleep - the unit is demonstrably harnessed - so a forgotten toggle can't
// weaken the parked-car battery protection. Not persisted; resets on boot.
static bool everSawCANThisSession = false;

// Aggressive-mode state.
static bool     lpTransceiversStandby = false; // CAN_RS pins driven high (TCAN1044 standby)
static bool     lpWakeIsrAttached     = false; // GPIO ISRs currently armed on CAN_RX
static bool     lpTasksSuspended      = false; // background periodic tasks parked

// Background tasks paused while LP_SLEEPING + aggressive. None of these have
// anything useful to do without bus traffic - frame generators TX into a
// dead bus, broadcastOpenHaldex sends state nobody is listening to,
// showHaldexState logs to a serial port that is almost certainly closed.
// Frame generators are only resumed in standalone mode (they were never
// running in OEM mode - see setupTasks()).
struct LpManagedTask { TaskHandle_t *handle; };
static const LpManagedTask lpManagedTasks[] = {
  { &handleBroadcastOpenHaldex },
  { &handleShowHaldexState },
  { &handleStandaloneFrames }, // runs in both modes, idles itself when not needed (V11.00.7)
};

// ---- Small helpers -------------------------------------------------------------

// Light sleep is only allowed while the low-power state machine has
// deliberately put the module to sleep. No-op when CAN sleep is off (no lock).
static void pmAllowLightSleep(bool allow)
{
  if (pmNoLightSleepLock == nullptr)
    return;
  esp_pm_lock_handle_t lk = (esp_pm_lock_handle_t)pmNoLightSleepLock;
  if (allow)
    esp_pm_lock_release(lk);
  else
    esp_pm_lock_acquire(lk);
}

// GPIO ISRs - fire on the first falling edge of CAN_RX while the
// transceivers are parked in standby. The TCAN1044 in standby still drives
// RXD low on any valid bus activity, so this gives us a microsecond-scale
// wake without ever having to power the transceiver up to look. We flag the
// request and notify updateTriggers so it can act immediately. This is the
// only wake path in aggressive mode - there is no periodic probe.
static void IRAM_ATTR onCanWakeEdge()
{
  canWakeRequest = true;
  if (handleUpdateTriggers)
  {
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(handleUpdateTriggers, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
  }
}

static void lpAttachWakeIsrs()
{
  if (lpWakeIsrAttached) return;
  attachInterrupt(digitalPinToInterrupt(CAN0_RX), onCanWakeEdge, FALLING);
  attachInterrupt(digitalPinToInterrupt(CAN1_RX), onCanWakeEdge, FALLING);
  lpWakeIsrAttached = true;
}

static void lpDetachWakeIsrs()
{
  if (!lpWakeIsrAttached) return;
  detachInterrupt(digitalPinToInterrupt(CAN0_RX));
  detachInterrupt(digitalPinToInterrupt(CAN1_RX));
  lpWakeIsrAttached = false;
}

// TCAN1044: RS pin HIGH = standby (RXD reflects wake events, very low current draw);
//           RS pin LOW  = normal operation. ISRs are armed BEFORE entering
// standby so we never miss the first SOF edge, and torn down AFTER leaving
// standby so the TWAI driver has uncontested ownership of the RX pin.
static void lpSetTransceiverStandby(bool standby)
{
  if (standby == lpTransceiversStandby) return;
  // V11.00.19 FD board: the transceivers' STB pins hang off the MCP2518FDs (XSTBY),
  // CAN0_RX / CAN1_RX are SPI MISO / CAN0_CS and GPIO22 is CAN1_CS. Aggressive standby
  // is a no-op there (the WiFi-off / task-suspend part still applies; wake comes from
  // the frame count, the receive tasks keep polling the controllers).
  if (boardRev == BOARD_REV_CANFD) return;
  if (standby)
  {
    canWakeRequest = false;
    lpAttachWakeIsrs();
    digitalWrite(CAN0_RS, HIGH);
    digitalWrite(CAN1_RS, HIGH);
  }
  else
  {
    digitalWrite(CAN0_RS, LOW);
    digitalWrite(CAN1_RS, LOW);
    lpDetachWakeIsrs();
    canWakeRequest = false;
  }
  lpTransceiversStandby = standby;
}

static void lpSuspendBackgroundTasks()
{
  if (lpTasksSuspended) return;
  for (uint8_t i = 0; i < sizeof(lpManagedTasks) / sizeof(lpManagedTasks[0]); i++)
  {
    TaskHandle_t handle = *lpManagedTasks[i].handle;
    if (handle && eTaskGetState(handle) != eSuspended)
    {
      vTaskSuspend(handle);
    }
  }
  lpTasksSuspended = true;
}

static void lpResumeBackgroundTasks()
{
  if (!lpTasksSuspended) return;
  for (uint8_t i = 0; i < sizeof(lpManagedTasks) / sizeof(lpManagedTasks[0]); i++)
  {
    TaskHandle_t handle = *lpManagedTasks[i].handle;
    if (handle && eTaskGetState(handle) == eSuspended)
    {
      vTaskResume(handle);
    }
  }
  lpTasksSuspended = false;
}

// ---- Setup ---------------------------------------------------------------------

// Majority of three reads of a pin with the given internal pull, then the pull is released.
static bool readPinMajority(uint8_t pin, uint8_t pullMode)
{
  pinMode(pin, pullMode);
  delay(2); // let the pull settle against whatever is on the pad
  uint8_t highs = 0;
  for (uint8_t i = 0; i < 3; i++)
  {
    if (digitalRead(pin) == HIGH)
      highs++;
    delay(1);
  }
  pinMode(pin, INPUT); // release the internal pull again
  return highs >= 2;
}

// V11.00.19 (ported from the 12.00.x FD tree): which PCB is this? See BOARD_ID_PIN and
// BOARD_CS1_SENSE_PIN in ESP/Defs.h. Runs first in setup(), before setupIO() drives any pin,
// so the CAN backend and pin-out can be chosen from it. Either check says "CAN FD board":
//   1. the ID pin (IO4) pulled down by a 4k7 (only on a board that has it fitted)
//   2. GPIO22 pulled UP by the board: FD board CAN1_CS with a 10k pull-up (R31); TWAI
//      board CAN1_RS with a 10k pull-down (R26). Read against the internal pull-DOWN:
//      FD ~2.7 V (HIGH), TWAI 0 V (LOW). Passive - nothing driven, warm reset reads the same.
void readBoardRev()
{
  const bool idPinHigh = readPinMajority(BOARD_ID_PIN, INPUT_PULLUP);           // HIGH = no ID resistor
  const bool cs1PulledUp = readPinMajority(BOARD_CS1_SENSE_PIN, INPUT_PULLDOWN); // HIGH = FD board's CS pull-up
  if (!idPinHigh || cs1PulledUp)
    boardRev = BOARD_REV_CANFD;
  else
    boardRev = BOARD_REV_TWAI;
  DEBUG("Board revision: %u (ID pin %d %s, GPIO%d %s)", (unsigned)boardRev, BOARD_ID_PIN,
        idPinHigh ? "floating" : "pulled down", BOARD_CS1_SENSE_PIN, cs1PulledUp ? "pulled up" : "pulled down");
}

void setupIO()
{
  if (boardRev == BOARD_REV_TWAI)
  {
    // using the TCAN1044 for CAN control (rev 1 only - on the FD board these GPIOs
    // are SPI chip selects and the STB pins belong to the MCP2518FDs)
    pinMode(CAN0_RS, OUTPUT);   // gpio for controlling can_0 state - enabled or disabled
    pinMode(CAN1_RS, OUTPUT);   // gpio for controlling can_0 slope - enabled or disabled
    digitalWrite(CAN0_RS, LOW); // set chip enable
    digitalWrite(CAN1_RS, LOW); // set chip enable
  }

  pinMode(gpioHbIn, INPUT_PULLDOWN);    // gpio for handbrake in signal (pulldown so floating harness draws 0mA)
  pinMode(gpioBrakeIn, INPUT_PULLDOWN); // gpio for brake in signal (pulldown so floating harness draws 0mA)
  pinMode(gpioHbOut, OUTPUT);    // gpio for handbrake out signal
  pinMode(gpioBrakeOut, OUTPUT); // gpio for brake out signal

  strip.begin();            // begin RGB LED onboard
  strip.setBrightness(255); // always full library scale; brightness controlled via color values
}

// One second of the sleep auto-setup. Counts only while nobody is connected,
// the car is parked with the ignition off (KL15, where the car sends it) and
// CAN has been seen this session (not on the bench). Anything else restarts
// the 15 min window.
static void sleepCalTick(bool noClients)
{
  const bool parked = receivedVehicleSpeed == 0 && (receivedVehicleRpm == 0 || !hasCANChassis) && !ignitionOn();
  if (!noClients || !parked || !everSawCANThisSession)
  {
    sleepCalSum = 0;
    sleepCalSecs = 0;
    return;
  }

  if (sleepCalSecs == 0)
  {
    canSleepEnabled = true;
    canSleepAggressive = true;
    DEBUG("Sleep auto-setup: measuring parked bus for %u s", (unsigned)SLEEP_CAL_WINDOW_S);
  }
  sleepCalSum += lpChassisFps;
  sleepCalSecs++;
  if (sleepCalSecs < SLEEP_CAL_WINDOW_S)
    return;

  sleepCalAvgFps = (uint16_t)(sleepCalSum / sleepCalSecs);
  uint32_t t = sleepCalAvgFps + SLEEP_CAL_MARGIN_FPS;
  t = ((t + 9) / 10) * 10; // slider step
  lpWakeThresholdFps = (uint16_t)constrain(t, 100UL, 2000UL);
  sleepCalState = SLEEP_CAL_DONE;
  DEBUG("Sleep auto-setup: parked avg %u fps -> wake threshold %u fps",
        (unsigned)sleepCalAvgFps, (unsigned)lpWakeThresholdFps);
}

// Step to the next mode, as both mode buttons do. Standalone skips Expert and
// never lands on Stock (Stock = passthrough, which standalone doesn't have).
// V11.00.8: one copy for both buttons (it was two identical 35-line copies).
static void cycleToNextMode()
{
  if (disableController)
  {
    return; // controller disabled: the mode stays Stock (same rule as requestMode)
  }

  uint8_t nextMode = (uint8_t)state.mode + 1; // Determine the next mode in the sequence.

  if (isStandalone)
  {
    // In standalone mode, skip MODE_EXPERT when cycling through modes as it's not used.
    if (nextMode == MODE_EXPERT)
    {
      nextMode++;
    }
  }

  if (nextMode < (uint8_t)openHaldexMode_t_MAX && modeAvailable(nextMode))
  {
    state.mode = (openHaldexMode_t)nextMode; // If the next mode is valid, change the current mode to it.
  }
  // On overflow, start over from MODE_STOCK.
  else
  {
    if (!isStandalone)
    {
      state.mode = MODE_STOCK; // If in non-standalone mode, loop back to MODE_STOCK after the last mode.
    }
    else
    {
      state.mode = MODE_FWD; // If in standalone mode, loop back to MODE_FWD after the last mode.
    }
  }
  lastMode = state.mode;
}

void modeChange(void)
{
#if enableDebug
  DEBUG("Internal mode button pressed!");
#endif
  if (disableOnboardButton)
    return; // onboard button disabled, ignore press
  cycleToNextMode();
}

// The factory modes (V12.00.10) need the car's own frames and a unit that reads the drive profile
bool modeAvailable(uint8_t mode)
{
  if (mode == MODE_FACTORY_RACE || mode == MODE_FACTORY_DRIFT)
  {
    return isMagnaGeneration(haldexGeneration) && !isStandalone;
  }
  return mode < (uint8_t)openHaldexMode_t_MAX;
}

bool requestMode(uint8_t mode)
{
  if (!modeAvailable(mode) || disableController)
  {
    return false;
  }

  if (isStandalone && mode == MODE_STOCK)
  {
    state.mode = (openHaldexMode_t)lastMode; // Stock is passthrough-only: standalone keeps the last driving mode
  }
  else
  {
    state.mode = (openHaldexMode_t)mode;
  }
  lastMode = state.mode;
  return true;
}

// Standalone on / off (V11.00.12). Stock is passthrough-only and standalone has no
// car frames to pass through, so switching standalone on while in Stock moves to FWD
// - the same place the mode button lands when it wraps in standalone. Used by the
// web UI, the gauges (ESP-NOW) and the serial lab, so they all behave the same.
void setStandaloneMode(bool on)
{
  isStandalone = on; // the frame task follows on its own (ownFramesActive)
  if (isStandalone && (state.mode == MODE_STOCK || !modeAvailable(state.mode)) && !disableController)
  {
    state.mode = MODE_FWD;
    lastMode = state.mode;
  }
}

void setControllerDisabled(bool disabled)
{
  disableController = disabled;
  if (disableController)
  {
    state.mode = MODE_STOCK;
    lastMode = 0;
  }
}

void modeChangeExt(void)
{
#if enableDebug
  DEBUG("External mode button pressed!");
#endif
  if (disableExternalButton)
    return; // external button disabled, ignore press
  if (extBtnForceMode)
    return; // Hold mode: short press has no effect; only hold triggers force mode
  cycleToNextMode();
}

void modeChangeExtLong(void)
{
#if enableDebug
  DEBUG("External mode button long pressed!");
#endif

  extButtonForceModeFlag = true;
}

// Button let go: ends the "hold to force the mode" (V11.00.8 - this was never
// bound, so one hold forced the mode until reboot). Also fires after a short
// press, where clearing an already-clear flag does nothing.
void modeChangeExtLongOff(void)
{
#if enableDebug
  DEBUG("External mode button released");
#endif

  extButtonForceModeFlag = false;
}

void setupButtons()
{
  // setup buttons / inputs
  btnMode.setMenuCount(0);
  btnMode.setMenuLevel(0);           // Use the functions bound to the first menu associated with the button
  btnMode.setMode(Mode_Synchronous); // can be caught in the main loop - no rush

  btnModeExt.setMenuCount(0);
  btnModeExt.setMenuLevel(0);           // Use the functions bound to the first menu associated with the button
  btnModeExt.setMode(Mode_Synchronous); // can be caught in the main loop - no rush

  // InterruptButton::m_RTOSservicerStackDepth = 4096; // Use larger values for more memory intensive functions if using Asynchronous mode.
  btnMode.bind(Event_KeyPress, 0, &modeChange);            // short press: cycle mode
  btnMode.bind(Event_LongKeyPress, 0, &resetWifi); // long press: clear WiFi password + restore default SSID, restart AP open

  btnModeExt.bind(Event_KeyPress, 0, &modeChangeExt);         // short press: cycle mode (external button)
  btnModeExt.bind(Event_LongKeyPress, 0, &modeChangeExtLong); // long press: force mode (external button)
  btnModeExt.bind(Event_KeyUp, 0, &modeChangeExtLongOff);     // released: stop forcing
}

// ---- Bench self-test (button held at power-up) ---------------------------------
// For bench-testing boards without joining the WiFi. Hold the onboard mode
// button while powering up:
//   1. the LED shows red, green, blue, pink, cyan, white at full brightness
//      (every channel lit on its own, whatever the saved LED brightness is);
//   2. let go of the button (the LED stays off until you do);
//   3. with CHS and HDX wired together, the CAN loop test runs once a second:
//      fast green blink = both directions got through, solid red = they didn't.
//      It follows the wiring live (unplug the link and it goes red) until the
//      next power-up. Everything else starts as normal; the LED just stays the
//      test's until then, and low power is held off so the transceivers stay on.
// The button pin is read here before setupButtons(): InterruptButton configures
// the pin on its first bind(), and if it started with the button down, the
// release would count as a short press and change the mode. So this waits for
// the release first.

bool bootSelfTestCheck()
{
  pinMode(gpioMode, INPUT_PULLDOWN); // pressed = HIGH; InterruptButton sets the same pull-down on bind()
  delay(5);
  for (uint8_t i = 0; i < 10; i++) // held for 100 ms solid: not a glitch at power-up
  {
    if (digitalRead(gpioMode) != HIGH)
      return false;
    delay(10);
  }

  DEBUG("Self-test: mode button held at power-up - LED colour cycle, then CAN loop test");

  static const uint8_t colours[][3] = {
      {255, 0, 0},    // red
      {0, 255, 0},    // green
      {0, 0, 255},    // blue
      {255, 16, 240}, // neon pink (mode 3)
      {0, 255, 255},  // cyan
      {255, 255, 255} // white
  };
  for (const auto &c : colours)
  {
    strip.setLedColorData(ledChannel, c[0], c[1], c[2]);
    strip.show();
    delay(500);
  }
  strip.setLedColorData(ledChannel, 0, 0, 0);
  strip.show();

  // Wait for the release (see above). 10 s cap so a stuck button can't hang the boot.
  const uint32_t waitStart = millis();
  uint8_t releasedReads = 0;
  while (releasedReads < 5 && (millis() - waitStart) < 10000UL)
  {
    releasedReads = (digitalRead(gpioMode) == HIGH) ? 0 : releasedReads + 1;
    delay(10);
  }
  return true;
}

static void bootSelfTestTask(void *arg)
{
  const uint8_t both = LOOP_CHS_TO_HDX | LOOP_HDX_TO_CHS;
  bool pass = false;
  bool started = false;
  uint8_t step = 0; // 100 ms steps: test sent at 0, read at 3, repeats every 10 (1 s)
  while (1)
  {
    if (step == 0)
    {
      started = canLoopTestStart(); // refuses only on a moving car
    }
    else if (step == 3) // two 8-byte frames take well under 1 ms - 300 ms is plenty
    {
      const uint8_t seen = canLoopTestSeen();
      const bool nowPass = started && (seen & both) == both;
      if (nowPass != pass)
        DEBUG("Self-test: CAN loop %s (seen bits 0x%02X)", nowPass ? "PASS" : "FAIL", (unsigned)seen);
      pass = nowPass;
    }

    if (pass && (step & 1))
      strip.setLedColorData(ledChannel, 0, 0, 0);
    else if (pass)
      strip.setLedColorData(ledChannel, 0, 255, 0); // fast green blink (5 Hz) = loop OK
    else
      strip.setLedColorData(ledChannel, 255, 0, 0); // solid red = loop failed / not wired
    strip.show();

    step = (step + 1) % 10;
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void bootSelfTestStart()
{
  bootSelfTestActive = true; // updateTriggers stops writing the mode colour and stays out of low power
  xTaskCreate(bootSelfTestTask, "bootSelfTest", 3072, NULL, 3, NULL);
}

// ---- Main code -----------------------------------------------------------------

void updateTriggers(void *arg)
{
  while (1)
  {
    const uint32_t now = millis();
    const uint32_t lastChassisMs = lastCANChassisTick; // copies: the CAN tasks write these
    const uint32_t lastHaldexMs = lastCANHaldexTick;
    hasCANChassis = (lastChassisMs != 0) && ((now - lastChassisMs) <= canHealthTimeoutMs); // healthy = a frame within canHealthTimeoutMs (1000 ms)
    hasCANHaldex = (lastHaldexMs != 0) && ((now - lastHaldexMs) <= canHealthTimeoutMs);

    // Fail safe on signal loss: parseCAN only ever overwrites these on frame
    // arrival, so on bus loss they latch their last value forever. In
    // standalone that means synthesizing lock from stale speed/throttle (and a
    // stale ESP/hazard force flag holding a force mode on) indefinitely. Zero
    // them once the health timeout declares the bus dead so the speed/throttle
    // gates and force triggers see "no input" instead of the last frame.
    // lastChassisMs != 0 keeps the boot state (never seen a frame) as-is.
    if (!hasCANChassis && lastChassisMs != 0)
    {
      receivedVehicleSpeed = 0;
      receivedPedalValue = 0;
      tcForceModeFlag = false;
      hazardForceModeFlag = false;
      isABSValid = false;
      absBrakingFromCAN = false;  // no ABS frames = no ABS braking release latched on
      kugaCarTorqueCeiling = 0xFFFF; // V11.00.11: no car ESP ceiling either
      kugaCar211Valid = false;       // V11.00.13: and no car 0x211 to build our OEM lock request frame on
      lrCar20AValid = lrCar2B5Valid = lrCar250Valid = false; // V11.00.13 Land Rover: no car lock request frames to build on either
      brakeFromCAN = false;       // same for the brake pedal...
      handbrakeFromCAN = false;   // ...and the handbrake
    }
    if (!hasCANHaldex && lastHaldexMs != 0)
    {
      receivedHaldexEngagement = 0; // stale engagement would freeze telemetry and poison a running learn
    }

    if (hasCANChassis || hasCANHaldex)
      everSawCANThisSession = true; // real bus seen: bench mode (if on) stops holding WiFi up from here on

    // Low-power WiFi management
    // Standalone: Haldex bus fps. OEM: chassis bus fps.
    //
    // LP_WATCHING : no clients + canActive false for watchMs -> shut WiFi+LED -> LP_SLEEPING
    // LP_SLEEPING : canActive -> restore WiFi -> LP_WATCHING
    //               CPU auto-sleeps via esp_pm_configure in main.cpp when FreeRTOS is idle.
    //
    // Aggressive add-on (canSleepAggressive=true): while LP_SLEEPING we also
    // put the CAN transceivers in standby and suspend the background
    // periodic tasks. A GPIO ISR on CAN_RX is the only wake path - the moment
    // bus activity returns, the falling edge on CAN_RX fires the ISR and brings
    // everything back.
    {
      // Compute frames-per-second once per second from the running frame counters.
      bool fpsUpdated = false;
      if ((now - lpLastFpsCheck) >= 1000UL)
      {
        fpsUpdated = true;
        lpChassisFps = lpChassisFrameCount - lpLastChassisSnap;
        lpHaldexFps = lpHaldexFrameCount - lpLastHaldexSnap;
        lpLastChassisSnap = lpChassisFrameCount;
        lpLastHaldexSnap = lpHaldexFrameCount;
        lpLastFpsCheck = now;
        if (lpState == LP_SLEEPING)
        {
          DEBUG("LP_SLEEPING: chassis=%lu fps  haldex=%lu fps  threshold=%u  standalone=%d  clients=%d",
                (unsigned long)lpChassisFps, (unsigned long)lpHaldexFps,
                (unsigned)lpWakeThresholdFps, (int)isStandalone,
                (int)WiFi.softAPgetStationNum());
        }
        else
        {
          DEBUG("LP_WATCHING: chassis=%lu fps  haldex=%lu fps  threshold=%u  standalone=%d  clients=%d  gauge=%d  noClientSince=%lu  kl15=%d  sleepCal=%u %us",
                (unsigned long)lpChassisFps, (unsigned long)lpHaldexFps,
                (unsigned)lpWakeThresholdFps, (int)isStandalone,
                (int)WiFi.softAPgetStationNum(), (int)espNowClientActive(),
                lpNoClientsSince ? (unsigned long)(now - lpNoClientsSince) : 0UL,
                (int)ignitionOn(), (unsigned)sleepCalState, (unsigned)sleepCalSecs);
        }
      }

      // "No clients" = nobody joined to our AP AND no browser polling the UI.
      // The second half covers a phone/laptop reaching us through the home
      // router (bridge mode), which softAPgetStationNum() can't see - without
      // it the controller could switch WiFi off in the middle of an OTA update
      // done over the bridge on the bench. An upload in progress always holds.
      // A gauge on ESP-NOW (never joins the AP) counts too: it sends OHX_HELLO.
      const bool noClients = (WiFi.softAPgetStationNum() == 0) && (WiFi.getMode() != WIFI_OFF) && !otaWebClientActive() &&
                             !espNowClientActive();
      // Standalone: Haldex fps >= fixed 50 fps threshold.
      // OEM: chassis fps >= lpWakeThresholdFps (UI slider, default 50).
      const bool canActive = isStandalone ? (lpHaldexFps >= 50U)
                                          : (lpChassisFps >= lpWakeThresholdFps);
      // Bench mode: with no real CAN seen this session, behave as if the bus
      // were active so LP_WATCHING never sleeps. The instant traffic appears
      // (everSawCANThisSession latches) this stops applying.
      const bool benchHold = benchMode && !everSawCANThisSession;

      // Sleep auto-setup: hold sleep off until the parked bus has been measured once.
      const bool sleepCalHold = (sleepCalState == SLEEP_CAL_ARMED) && !isStandalone;
      if (sleepCalHold && fpsUpdated)
        sleepCalTick(noClients);

      switch (lpState)
      {
      case LP_WATCHING:
        // canSleepEnabled is the UI toggle: it used to gate only the CPU
        // frequency scaling in main.cpp, never this WiFi shutdown, so turning
        // it off did nothing visible (PR #39 fix).
        if (canSleepEnabled && noClients && !canActive && !benchHold && !sleepCalHold && !bootSelfTestActive) // self-test: loop frames aren't counted as traffic
        {
          if (lpNoClientsSince == 0)
            lpNoClientsSince = now;
#if debugCANSleep
          if ((now - lpNoClientsSince) >= 2000UL)
#else
          if ((now - lpNoClientsSince) >= lowPowerWatchMs)
#endif
          {
            lowPowerMode = true;
            lpState = LP_SLEEPING;
            pmAllowLightSleep(true);
            DEBUG("Low power: no clients + CAN idle (%lu fps) - shutting down WiFi+LED%s",
                  (unsigned long)(isStandalone ? lpHaldexFps : lpChassisFps),
                  canSleepAggressive ? " + transceivers standby (ISR wake)" : "");
            strip.setLedColorData(ledChannel, 0, 0, 0);
            strip.show();
            // Aggressive: shutdown transceivers immediately and suspend background
            // periodic tasks. Wake is purely ISR-driven on the CAN_RX pins.
            if (canSleepAggressive)
            {
              lpSetTransceiverStandby(true);
              lpSuspendBackgroundTasks();
            }
          }
        }
        else
        {
          lpNoClientsSince = 0;
        }
        break;

      case LP_SLEEPING:
        // Aggressive: ISR-driven wake. The CAN_RX GPIO ISR sets
        // canWakeRequest on the first falling edge from the (standby)
        // transceiver; we then bring the transceivers live so the fps path
        // can confirm real traffic and exit to LP_WATCHING.
        if (canSleepAggressive)
        {
          if (lpTransceiversStandby && canWakeRequest)
          {
            lpSetTransceiverStandby(false);
            DEBUG("LP aggressive: RX edge detected - transceivers live");
          }
        }
        else if (lpTransceiversStandby)
        {
          // Aggressive was disabled while sleeping - restore normal mode.
          lpSetTransceiverStandby(false);
          lpResumeBackgroundTasks();
        }

        if (canActive)
        {
          // Ensure transceivers are back to normal before we re-enable WiFi/IO.
          lpSetTransceiverStandby(false);
          lpResumeBackgroundTasks();
          pmAllowLightSleep(false);
          lowPowerMode = false;
          lpNoClientsSince = 0;
          lpState = LP_WATCHING;
          DEBUG("Low power: CAN active (%lu fps, threshold %u) - restoring WiFi",
                (unsigned long)(isStandalone ? lpHaldexFps : lpChassisFps),
                (unsigned)lpWakeThresholdFps);
          rebootWiFi = true;
        }
        // CPU auto-sleeps via esp_pm_configure(light_sleep_enable=true) in main.cpp.
        break;
      }
    }

    // 2026-12-08: analyzer mode no longer skips the brake / handbrake outputs -
    // the controller runs as normal while logging.

    btnMode.processSyncEvents();     // Only required if using sync events
    btnModeExt.processSyncEvents(); // Only required if using sync events

    handbrakeSignalActive = digitalRead(gpioHbIn);
    brakeSignalActive = digitalRead(gpioBrakeIn);

    if (followHandbrake)
    {
      bool hbOut = invertHandbrake ? !handbrakeSignalActive : handbrakeSignalActive;
      digitalWrite(gpioHbOut, hbOut);
      handbrakeActive = hbOut;
    }
    else
    {
      digitalWrite(gpioHbOut, LOW);
      handbrakeActive = false;
    }

    if (followBrake)
    {
      bool brakeOut = invertBrake ? !brakeSignalActive : brakeSignalActive;
      digitalWrite(gpioBrakeOut, brakeOut);
      brakeActive = brakeOut;
    }
    else
    {
      digitalWrite(gpioBrakeOut, LOW);
      brakeActive = false;
    }

    // Poll both controllers and drive the bus-off recovery state machine.
    canBusRecovery();

    if (!lowPowerMode && !bootSelfTestActive) // self-test owns the LED until the next power-up
    {
      switch (state.mode)
      {
      case 0:
        strip.setLedColorData(ledChannel, ledBrightness, 0, 0); // red
        break;
      case 1:
        strip.setLedColorData(ledChannel, 0, ledBrightness, 0); // green
        break;
      case 2:
        strip.setLedColorData(ledChannel, 0, 0, ledBrightness); // blue
        break;
      case 3:
      {
        // neon pink
        uint8_t r = (uint8_t)((255 * ledBrightness) / 255); // 255
        uint8_t g = (uint8_t)((16 * ledBrightness) / 255);
        uint8_t b = (uint8_t)((240 * ledBrightness) / 255);
        strip.setLedColorData(ledChannel, r, g, b); // scaled with brightness
        break;
      }
      case 4:
        strip.setLedColorData(ledChannel, 0, ledBrightness, ledBrightness); // cyan
        break;
      case 5:
        strip.setLedColorData(ledChannel, ledBrightness, ledBrightness, ledBrightness); // white
        break;
      case MODE_FACTORY_RACE:
        strip.setLedColorData(ledChannel, ledBrightness, ledBrightness / 2, 0); // amber
        break;
      case MODE_FACTORY_DRIFT:
        strip.setLedColorData(ledChannel, ledBrightness / 2, 0, ledBrightness); // purple
        break;
      }
      strip.show(); // Update the LED strip to reflect the new colour settings
    }

    // Aggressive sleep: block on a task notification with a long timeout
    // instead of polling every 500ms. The CAN_RX wake ISRs give a
    // notification on any bus activity, so wake latency stays ~ISR + 1
    // tick. The timeout caps how long we sit idle if no edge ever fires
    // (safety-net probe + sanity check).
    if (canSleepAggressive && lowPowerMode)
    {
      // 2s timeout aligns with the safety-net probe cadence.
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));
    }
    else
    {
      vTaskDelay(updateTriggersRefresh / portTICK_PERIOD_MS);
    }
  }
}
