let currentEditCell = null; // global flag for current editted cell

const MODE_NAMES = ["Stock", "FWD", "50:50", "60:40", "75:25", "Expert", "Factory Race", "Factory Drift"]; // mode names as Strings
const FACTORY_MODE_FIRST = 6; // Factory Race, Factory Drift: Magna only
let _factoryModes = false;

// MQB drive mode select ("Charisma"). Numbers from the MQB K-matrix and jilleb/MQB-FPA
// (https://github.com/jilleb/MQB-FPA). Drive profiles: what the driver picked (Charisma_07).
const DRIVE_PROFILE_NAMES = [
  "None",                       // 0
  "Comfort",                    // 1
  "Normal",                     // 2
  "Sport",                      // 3
  "Offroad",                    // 4
  "Eco",                        // 5
  "Race",                       // 6
  "Individual",                 // 7
  "Range / PHEV 1",             // 8
  "Lift / PHEV 2",              // 9
  "Snow / PHEV 3",              // 10
  "Offroad Individual / PHEV 4", // 11
];
// Requested / actual mode for one system (Charisma_01 requests, Allrad_03 / Quersperre_03 replies)
const CHARISMA_MODE_NAMES = [
  "No Function", "Comfort", "Normal", "Sport", "Offroad", "Eco", "Race", "Individual / Eco+",
  "On", "Off", "Snow", "Car-Specific 11", "Car-Specific 12", "Car-Specific 13", "Reserved 14", "Reserved 15",
];
// Status the Haldex / VAQ reports with its mode (K-matrix ALR_Charisma_Status)
const CHARISMA_STATUS_NAMES = ["Starting Up", "Available", "Not Available", "Out of Step (Driver)"];
const DRIVE_MODE_NOT_SET = 255; // "N/A" in the drive mode table
// Default table: Comfort = Stock, Sport = 60:40, Race = 50:50, Individual = Expert, the rest N/A
const DRIVE_MODE_DEFAULTS = [255, 0, 255, 3, 255, 255, 2, 5, 255, 255, 255, 255];

// Cached settings for banner force-mode display and state legend (loaded once from /api/settings)
let _tcForceModeValue     = 2;
let _hazardForceModeValue = 2;
let _extBtnForceModeValue = 2;
let _tcForceMode = false;
let _hazardForceMode = false;
let _extBtnForceMode = false;
let _forceModesPriority = 0;
let _driveModeForce = false;                        // "Use Drive Mode to Force Mode" setting
let _driveModeForceValues = DRIVE_MODE_DEFAULTS.slice(); // copy of the default table until /api/settings loads
let _haldexGeneration = 1;
let _isStandalone = false;
let _useCANifAvailable = false;
let _disableController = false;
const setIntervalDuration = 500; // set refresh duration (for quickly to poll ESP for data)

var speedHeader = [0, 30, 60, 90, 120, 160, 180]; // default speed header (for x-axis)
var throttleHeader = [0, 15, 30, 45, 60, 75, 90]; // default throttle header (for y-axis)

const arrayColumns = speedHeader.length; // var for number of columns
const arrayRows = throttleHeader.length; // var for number of rows

var defaultSpeedHeader = [0, 30, 60, 90, 120, 160, 180]; // default speed header (for x-axis)
var defaultThrottleHeader = [0, 15, 30, 45, 60, 75, 90]; // default throttle header (for y-axis)

// constant for default lock (for restoring settings)
const defaultLock = [
  [0, 0, 0, 0, 0, 0, 0],
  [100, 50, 20, 15, 10, 5, 0],
  [100, 60, 30, 20, 15, 10, 0],
  [100, 70, 40, 30, 15, 15, 10],
  [100, 90, 60, 60, 30, 20, 10],
  [100, 100, 80, 70, 50, 30, 15],
  [100, 100, 100, 80, 60, 50, 40],
];

// variable for current lock (to be used / traced)
var currentLock = [
  [0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0],
  [0, 0, 5, 5, 5, 5, 5],
  [0, 5, 10, 80, 80, 80, 80],
  [10, 20, 30, 40, 40, 40, 40],
  [10, 20, 30, 40, 40, 40, 40],
  [10, 20, 30, 40, 40, 40, 40],
];

// Expert PT (pass-through) cells (V11.00.12): same 7x7 layout as currentLock, 1 = PT.
// A PT cell keeps its number in currentLock, so clearing PT brings it back.
function blankPT() {
  return Array.from({ length: throttleHeader.length }, () => new Array(speedHeader.length).fill(0));
}
function normalisePT(pt) {
  const out = blankPT();
  if (!Array.isArray(pt)) return out; // older firmware / backup: no PT cells
  for (let t = 0; t < out.length; t++)
    for (let sp = 0; sp < out[t].length; sp++) out[t][sp] = pt[t] && pt[t][sp] ? 1 : 0;
  return out;
}
var currentPT = blankPT();

// Steering-angle lock scale (third axis): breakpoints (deg) -> lock multiplier (%)
var steeringHeader = [0, 45, 90, 180, 360]; // steering-wheel angle breakpoints (deg)
var steeringScale = [100, 100, 80, 50, 20]; // lock multiplier at each breakpoint (%)
var defaultSteeringHeader = [0, 45, 90, 180, 360];
var defaultSteeringScale = [100, 100, 80, 50, 20];

// Throttle override for the steering scale: off by default, starts at 40 % pedal, complete at 75 %
var steeringThrottleOverrideEnabled = false;
var steeringThrottleOverrideStart = 40; // pedal % where the override starts
var steeringThrottleOverrideFull = 75;  // pedal % where the steering reduction is fully cancelled

// once the document is loaded, start running the script - start with getting settings
// await doesn't seem to work well - so if settings aren't captured first, the page draws WHILE settings are being grabbed.
// this is possible a hack, but I can't think of a better way to do it(!)
document.addEventListener("DOMContentLoaded", () => {
  paintDashboardEarly(); // the saved layout first, so the page doesn't rearrange when settings land
  initStoredSettings();
});

// The dashboard layout (gauge tiles, arc or bar, lock graph) lives in this
// browser, not on the controller, so it can be drawn before /api/settings
// answers. Without this the page showed the HTML defaults, then switched to the
// gauges and graph a moment later, then swept. Which tiles a generation can show
// uses the generation this browser saw last time; initApp() redraws it all.
const LAST_GEN_KEY = "oh_lastGeneration";
function rememberGeneration(gen) {
  try { localStorage.setItem(LAST_GEN_KEY, String(gen)); } catch (e) { /* storage blocked */ }
}
function paintDashboardEarly() {
  try {
    const gen = parseInt(localStorage.getItem(LAST_GEN_KEY), 10);
    if (gen > 0) _haldexGeneration = gen;
  } catch (e) { /* storage blocked: generation 1 until settings arrive */ }
  try {
    applyGaugePrefs();
    renderLockTrace(Date.now());
    updateEngagementGauge(null, null, true); // empty arc - the intro sweep starts from here
  } catch (e) { /* initApp draws it all again */ }
}

// once settings are stored, start applying data where required
function initApp() {
  //initStoredSettings(); // old
  initTouchGuards(); // first: before any slider or long-press is used
  initNavigation();
  initDashboard();
  initModeButtons();
  initSettings();
  initExpertEditor();
  initLearn();
  initLongLearn();
  initWifiSsid();
  initWifi();
  initBle();
  initWifiSta("wifiSta");    // Diagnostics
  initWifiSta("otaWifiSta"); // OTA tab copy - gets the phone online for the GitHub check
  initBackupRestore();
  initCanTest();
  initOtaPage();
  initUpdateCheck();
  initCollapsibleCards();
  initGaugeUI();
  drawTuneChart();
  startIntroSweep(); // last: everything above is drawn; sweeps once the window has loaded and the first poll is in
}

// ===== CAN Test (Diagnostics > CAN Status, V11.00.12) =====
// Which IDs each bus is receiving (so a tick can always be traced to its frames),
// and a loop test for a unit with CHS wired to HDX: each bus sends one frame and
// the other must hear it. Refreshed once a second while Diagnostics is open.
function initCanTest() {
  const chs = document.getElementById("canIdsChassis");
  const hdx = document.getElementById("canIdsHaldex");
  const loopBtn = document.getElementById("canLoopTestBtn");
  const clearBtn = document.getElementById("canIdsClearBtn");
  const result = document.getElementById("canLoopResult");
  if (!chs || !hdx) return;

  const showIds = (el, bus) => {
    if (!bus || !Array.isArray(bus.ids) || bus.ids.length === 0) {
      el.textContent = "none";
      return;
    }
    const ids = bus.ids.slice().sort((x, y) => x.ageMs - y.ageMs); // most recent first
    el.innerHTML = ids.map((e) => `<span class="${e.ageMs > 3000 ? "old" : ""}">${e.id} ×${e.count}</span>`).join(", ") +
      (bus.moreIds ? ` <span class="old">+more</span>` : "");
  };
  const refresh = async () => {
    const d = await fetchJson("/api/cantest");
    if (!d || !Array.isArray(d.buses)) return null;
    showIds(chs, d.buses[0]);
    showIds(hdx, d.buses[1]);
    return d;
  };

  setInterval(() => {
    const page = document.getElementById("diagnostics-page");
    if (page && page.classList.contains("active")) refresh();
  }, 1000);

  if (clearBtn) clearBtn.addEventListener("click", async () => {
    await fetchJson("/api/cantest/clear", { method: "POST" });
    refresh();
  });

  if (loopBtn) loopBtn.addEventListener("click", async () => {
    loopBtn.disabled = true;
    result.hidden = false;
    result.textContent = "Testing…";
    const start = await fetchJson("/api/cantest/loop", { method: "POST" });
    if (!start || !start.ok) {
      result.textContent = (start && start.error) || "Couldn't start the test";
      loopBtn.disabled = false;
      return;
    }
    await new Promise((r) => setTimeout(r, 400));
    const d = await refresh();
    loopBtn.disabled = false;
    if (!d || !d.loop) { result.textContent = "No answer from the controller"; return; }
    const seen = d.loop.seen, sent = d.loop.sent;
    const mark = (ok) => (ok ? "✓" : "✗");
    let text = `CHS → HDX ${mark(seen & 1)}   HDX → CHS ${mark(seen & 2)}`;
    if (!(sent & 1) || !(sent & 2)) text += ` (couldn't send on ${!(sent & 1) ? "CHS" : "HDX"})`;
    if (seen & 12) text += " - a bus heard its own frame: fault";
    result.textContent = text;
  });
}

// ===== Phone touch guards (V11.00.12) =====
// 1. A scroll that starts on a slider must never move it (from SpeedPulser's
//    initSliderTouchGuard): a slider only changes on a sideways drag (> 10 px and
//    more than 1.5x the up / down move). Otherwise its input / change events are
//    stopped and the value put back. CSS gives every range touch-action: pan-y.
// 2. No long-press copy / context menu: the page uses long presses for real
//    actions (Expert PT cells, chart points). Text boxes, select, pre, code and
//    .allow-select keep it. The no-select / no-callout CSS is in style.css.
function initTouchGuards() {
  let guard = null; // { el, x, y, value, drag }
  const rangeAt = (target) => target && target.closest && target.closest('input[type="range"]');
  document.addEventListener("touchstart", (event) => {
    const el = rangeAt(event.target);
    if (!el || el.disabled) return;
    const touch = event.touches[0];
    guard = { el, x: touch.clientX, y: touch.clientY, value: el.value, drag: false };
  }, { passive: true, capture: true });
  document.addEventListener("touchmove", (event) => {
    if (!guard || guard.drag) return;
    const touch = event.touches[0];
    const dx = Math.abs(touch.clientX - guard.x);
    const dy = Math.abs(touch.clientY - guard.y);
    if (dx > 10 && dx > dy * 1.5) guard.drag = true;
  }, { passive: true, capture: true });
  const hold = (event) => {
    if (!guard || guard.drag || event.target !== guard.el) return;
    event.stopImmediatePropagation(); // no display update, no request
    guard.el.value = guard.value;
  };
  document.addEventListener("input", hold, true);
  document.addEventListener("change", hold, true);
  const end = () => {
    const ended = guard;
    if (!ended) return;
    if (!ended.drag) ended.el.value = ended.value;
    setTimeout(() => { if (guard === ended) guard = null; }, 100); // the change event comes after touchend
  };
  document.addEventListener("touchend", end, true);
  document.addEventListener("touchcancel", end, true);

  document.addEventListener("contextmenu", (event) => {
    const t = event.target;
    if (t && t.closest && t.closest('input, textarea, select, pre, code, [contenteditable], .allow-select')) return;
    event.preventDefault();
  });
}

// Collapse configuration-style cards by default so pages open compact and
// tidy (like Can2Cluster). Tap a card heading to expand/collapse it. Add the
// "no-collapse" class to any card that must stay permanently open.
function initCollapsibleCards() {
  ["basic-page", "expert-page", "settings-page", "diagnostics-page"].forEach((pageId) => {
    const page = document.getElementById(pageId);
    if (!page) return;
    page.querySelectorAll(".card").forEach((card) => {
      if (card.classList.contains("no-collapse")) return;
      const h2 = card.querySelector("h2");
      if (!h2) return;
      card.classList.add("collapsible", "collapsed");
      h2.addEventListener("click", () => card.classList.toggle("collapsed"));
    });
  });
}

// global function for getting data from the ESP
async function fetchJson(url, options) {
  try {
    const request = await fetch(url, options); // request data from ESP
    const result = await request.json(); // wait for response from ESP
    return result;
  } catch (error) {
    console.log("Error:" + error); // Catches and logs any errors
  }
}

// Volvo / SAAB generations (V10.00.0) and the CAN bus speed each one needs
const DRIVE_MODE_GENS = [50, 51, 52, 60, 61]; // Gen5 VW (MQB) + Magna (V12.00.0): the car's drive mode select is read
const MAGNA_GENS = [60, 61]; // V12.00.0 Magna TorquSplit: 60 = classic CAN, 61 = CAN FD (FD board only)
let _magnaFdBoard = false;    // FD board with both controllers up (gen 61 possible)
let _magnaPollTimer = null;
const VOLVO_SAAB_GENERATIONS = [21, 3, 31, 43, 44, 53]; // 53 = Volvo Gen5 SPC (V11.00.0), 31 = Volvo P1 (V11.00.1)
let _canSpeedKbps = 500; // speed the controller is running at (from /api/settings)

// 250 kbit/s for Volvo P2 (Pre-Facelift), 500 kbit/s for everything else (incl. 46 Land Rover) - matches the firmware
function canSpeedForGeneration(gen) {
  if (gen === 21) return 250;
  return 500;
}

// show the "new, standalone only" note and the bus speed under the generation picker
function updateVolvoSaabHint(gen) {
  const hint = document.getElementById("genVolvoSaabHint");
  if (!hint) return;
  hint.style.display = VOLVO_SAAB_GENERATIONS.includes(gen) ? "" : "none";
  // Land Rover FL2 / Evoque (V11.00.13): untested note
  const lrHint = document.getElementById("genLandRoverHint");
  if (lrHint) lrHint.style.display = gen === 46 ? "" : "none";
  const speed = document.getElementById("canSpeedKbps");
  if (speed) speed.textContent = canSpeedForGeneration(gen);

  // Volvo P1 card (V11.00.1, settings removed 2026-12-08): only for generation 31
  const p1Card = document.getElementById("volvoP1Card");
  if (p1Card) {
    if (gen === 31) {
      p1Card.style.display = "";
    } else {
      p1Card.style.display = "none";
    }
  }
  // Magna TorquSplit card (V12.00.0)
  const magnaCard = document.getElementById("magnaCard");
  if (magnaCard) magnaCard.style.display = MAGNA_GENS.includes(gen) ? "" : "none";
  const magnaSplitRow = document.getElementById("magnaSplitRow"); // V12.00.9 dashboard buttons
  if (magnaSplitRow) magnaSplitRow.style.display = MAGNA_GENS.includes(gen) ? "" : "none";
  showFactoryModes(MAGNA_GENS.includes(gen));
  if (MAGNA_GENS.includes(gen)) magnaRefresh();
  // Wheel Slip card (V11.00.12): only where the car's wheel speeds are decoded
  const slipCard = document.getElementById("wheelSlipCard");
  if (slipCard) slipCard.style.display = SLIP_GENS.includes(gen) ? "" : "none";
  // Gen 5 Lock Calibration card (V11.00.12): 0CQ / VAQ only
  const gen5Card = document.getElementById("gen5CalibrationCard");
  if (gen5Card) gen5Card.style.display = (gen === 50 || gen === 52) ? "" : "none";
  const evenCard = document.getElementById("evenLockScaleCard");
  if (evenCard) evenCard.style.display = (Number(gen) === 4 || Number(gen) === 51) ? "" : "none";
  const kugaCard = document.getElementById("kugaVariantCard");
  if (kugaCard) kugaCard.style.display = (gen === 45) ? "" : "none"; // V12.00.5: 8V41 / 9V4N tables
  const volvo21Card = document.getElementById("volvoP2G2LeverCard");
  if (volvo21Card) volvo21Card.style.display = (gen === 21) ? "" : "none"; // V12.00.5: gen 21 torque lever sign
  // Drive mode select (MQB Charisma frames): the firmware only reads it for the
  // Gen5 VW generations (isMqbDriveModeGeneration in CHS.cpp)
  const mqbDriveMode = DRIVE_MODE_GENS.includes(gen);
  ["driveModeForceBlock", "driveModeDiagCard"].forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.style.display = mqbDriveMode ? "" : "none";
  });
  // Frame Editing card: what ticked / unticked means for the P1 in Standalone
  const p1FrameHint = document.getElementById("frameEditP1Hint");
  if (p1FrameHint) {
    if (gen === 31) {
      p1FrameHint.style.display = "";
    } else {
      p1FrameHint.style.display = "none";
    }
  }
}

// The live line on the Volvo P1 card: what standalone is sending and what the module answers
function updateVolvoP1Live(data) {
  const line = document.getElementById("volvoP1Live");
  if (!line) return;
  const p1 = data.volvoP1;
  if (!p1) {
    line.textContent = "Live: --";
    return;
  }
  let answer = "no reply from the module";
  if (p1.engagementCount !== null && p1.engagementCount !== undefined) {
    answer = "module engagement " + p1.engagementCount + " of 540";
    if (typeof p1.status === "number") {
      // 0x1960000A byte 5: bit 1 set (0x2E) = the module thinks the engine is off
      const hex = "0x" + p1.status.toString(16).toUpperCase().padStart(2, "0");
      answer += ", status " + hex + ((p1.status & 0x02) ? " (sees engine OFF)" : " (sees engine running)");
    }
  }
  line.textContent =
    "Live: asking " + p1.lockPercent + " %" +
    " - torque " + p1.torque + ", pedal " + p1.pedal + ", " + p1.rpm + " rpm" +
    ", front " + p1.frontKmh.toFixed(1) + " / rear " + p1.rearKmh.toFixed(1) + " km/h" +
    " - " + answer + ".";
}

// initialise stored settings (async function)
async function initStoredSettings() {
  // initialise stored settings and parse them
  try {
    const data = await fetchJson("/api/settings");
    // values
    // 2026-12-01: no "|| 1" fallback - a unit saved as generation 0 showed "Gen1" here while it ran no
    // Gen1 frames. A value with no option leaves the box blank and says so; picking one fixes it.
    const genSelect = document.getElementById("haldexGeneration");
    genSelect.value = String(data.haldexGeneration);
    if (genSelect.value !== String(data.haldexGeneration)) {
      genSelect.selectedIndex = -1;
      showNotification("Haldex generation not set (" + data.haldexGeneration + ") - pick it in Settings", "error");
    }
    _canSpeedKbps = data.canSpeedKbps || 500;
    // V12.00.0: Magna CAN FD (61) only on the CAN FD board
    _magnaFdBoard = data.boardRev === 2 && data.canFdActive === true;
    {
      if (data.magnaBuilt === false) { // V12.00.3: firmware built without gen 60 / 61
        genSelect.querySelectorAll('option[value="60"],option[value="61"]').forEach(o => o.remove());
        _magnaFdBoard = true; // nothing to warn about
      }
      const fdOpt = genSelect.querySelector('option[value="61"]');
      if (fdOpt) fdOpt.disabled = !_magnaFdBoard && data.haldexGeneration !== 61;
      const fdHint = document.getElementById("genMagnaFdHint");
      if (fdHint) fdHint.style.display = _magnaFdBoard ? "none" : "";
      const tm = document.getElementById("magnaTorqueMode");
      if (tm && typeof data.magnaTorqueMode === "number") tm.value = String(data.magnaTorqueMode);
      magnaShowAddSettings(data);
    }
    updateVolvoSaabHint(data.haldexGeneration || 1);
    document.getElementById("tcForceModeValue").value     = data.tcForceModeValue     ?? 2;
    document.getElementById("hazardForceModeValue").value  = data.hazardForceModeValue  ?? 2;
    document.getElementById("extBtnForceModeValue").value  = data.extBtnForceModeValue  ?? 2;

    // Drive mode select: on/off and the table (older firmware has neither, so keep the defaults)
    _driveModeForce = data.driveModeForce === true;
    if (Array.isArray(data.driveModeForceValues)) {
      _driveModeForceValues = data.driveModeForceValues.slice();
    }
    const driveModeForceElem = document.getElementById("driveModeForce");
    if (driveModeForceElem) driveModeForceElem.checked = _driveModeForce;
    renderDriveModeTable();

    document.getElementById("disengageUnderSpeedRange").value =
      data.disengageUnderSpeed || 0;
    document.getElementById("disengageUnderSpeed").textContent =
      data.disengageUnderSpeed || 0;

    document.getElementById("disengageAboveSpeedRange").value =
      data.disengageAboveSpeed || 0;
    document.getElementById("disengageAboveSpeed").textContent =
      data.disengageAboveSpeed || 0;

    document.getElementById("disableThrottleRange").value =
      data.disableThrottle || 0;
    document.getElementById("disableThrottle").textContent =
      data.disableThrottle || 0;

    const ledBrightPct = Math.round((data.ledBrightness !== undefined ? data.ledBrightness : 255) / 2.55);
    document.getElementById("ledBrightnessRange").value = ledBrightPct;
    document.getElementById("ledBrightnessValue").textContent = ledBrightPct;

    showVehicleGeometry(data);

    const lockRateRange = document.getElementById("lockReleaseRateRange");
    const lockRateVal   = document.getElementById("lockReleaseRateValue");
    if (lockRateRange && data.lockReleaseRatePerSec !== undefined) {
      lockRateRange.value = data.lockReleaseRatePerSec;
      if (lockRateVal) lockRateVal.textContent = data.lockReleaseRatePerSec;
    }

    const bpkRange = document.getElementById("bpkCeilingRange");
    const bpkVal   = document.getElementById("bpkCeilingValue");
    if (bpkRange && data.bpkCeilingNm !== undefined) {
      bpkRange.value = data.bpkCeilingNm;
      if (bpkVal) bpkVal.textContent = data.bpkCeilingNm;
    }

    const esp14Range = document.getElementById("esp14MinFloorRange");
    const esp14Val   = document.getElementById("esp14MinFloorValue");
    if (esp14Range && data.esp14MinFloorPct !== undefined) {
      esp14Range.value = data.esp14MinFloorPct;
      if (esp14Val) esp14Val.textContent = data.esp14MinFloorPct;
    }

    const llNotes = document.getElementById("longLearnNotes");
    if (llNotes && typeof data.longLearnNotes === "string") llNotes.value = data.longLearnNotes;

    const lockReleaseEnabledElem = document.getElementById("lockReleaseEnabled");
    if (lockReleaseEnabledElem) {
      lockReleaseEnabledElem.checked = data.lockReleaseEnabled !== undefined ? data.lockReleaseEnabled : true;
      const container = document.getElementById("lockReleaseRateContainer");
      if (container) container.style.opacity = lockReleaseEnabledElem.checked ? "" : "0.4";
      if (lockRateRange) lockRateRange.disabled = !lockReleaseEnabledElem.checked;
    }

    if (data.forceModesPriority !== undefined) {
      document.getElementById("forceModesPriority").value = data.forceModesPriority;
    }

    document.getElementById("FW_VERSION").textContent = data.FW_VERSION || "--";
    const boardRevEl = document.getElementById("BOARD_REV");
    if (boardRevEl) boardRevEl.textContent = data.boardVersion ? `V${data.boardVersion}` : "V1.0"; // older firmware didn't send it: only V1.0 boards exist

    //document.getElementById('mode').value = data.mode || 1;

    // bools
    document.getElementById("disableController").checked =
      data.disableController || false;
    document.getElementById("isStandalone").checked =
      data.isStandalone || false;
    document.getElementById("useCANifAvailable").checked =
      data.useCANifAvailable || false;
    document.getElementById("tcForceMode").checked = data.tcForceMode || false;
    {
      const extBtnCtrlElem = document.getElementById("extButtonForceMode");
      if (extBtnCtrlElem) {
        extBtnCtrlElem.value = data.extButtonForceMode ? "1" : "0";
        const fmvRow = document.getElementById("extBtnForceModeValueRow");
        if (fmvRow) fmvRow.style.display = data.extButtonForceMode ? "" : "none";
      }
    }
    document.getElementById("hazardForceMode").checked =
      data.hazardForceMode || false;

    document.getElementById("followBrake").checked = data.followBrake || false;
    document.getElementById("invertBrake").checked = data.invertBrake || false;
    document.getElementById("followHandbrake").checked =
      data.followHandbrake || false;
    document.getElementById("invertHandbrake").checked =
      data.invertHandbrake || false;
    // Follow ABS defaults ON (V11.00.0): only an explicit false turns it off
    document.getElementById("followABS").checked = data.followABS !== false;
    const evenScale = document.getElementById("evenLockScale");
    if (evenScale) evenScale.checked = data.evenLockScale || false;
    const kuga9V4N = document.getElementById("kugaVariant9V4N");
    if (kuga9V4N) kuga9V4N.checked = data.kugaVariant9V4N || false;
    const v21Pos = document.getElementById("volvoP2G2PositiveTorque");
    if (v21Pos) v21Pos.checked = data.volvoP2G2PositiveTorque || false;

    document.getElementById("broadcastOpenHaldexOverCAN").checked =
      data.broadcastOpenHaldexOverCAN || false;
    document.getElementById("espNowEnabled").checked = data.espNowEnabled !== false;
    document.getElementById("espNowControl").checked = data.espNowControl !== false;
    showCanRelaySetting(data.canRelay ?? 0);

    document.getElementById("disableOnboardButton").checked =
      data.disableOnboardButton || false;
    document.getElementById("disableExternalButton").checked =
      data.disableExternalButton || false;

    const fixHuntingElem = document.getElementById("fixHunting");
    if (fixHuntingElem) fixHuntingElem.checked = data.fixHunting || false;

    const dangerZoneElem = document.getElementById("dangerZoneEnabled");
    if (dangerZoneElem) dangerZoneElem.checked = data.dangerZoneEnabled || false;

    const steeringScaleEnabledElem = document.getElementById("steeringScaleEnabled");
    if (steeringScaleEnabledElem) {
      steeringScaleEnabledElem.checked =
        data.steeringScaleEnabled !== undefined ? data.steeringScaleEnabled : true;
      const stbl = document.getElementById("steeringScaleTable");
      if (stbl) stbl.style.opacity = steeringScaleEnabledElem.checked ? "" : "0.4";
    }

    const canSleepElem = document.getElementById("canSleepEnabled");
    if (canSleepElem) canSleepElem.checked = data.canSleepEnabled || false;

    const canSleepAggrElem = document.getElementById("canSleepAggressive");
    if (canSleepAggrElem) canSleepAggrElem.checked = data.canSleepAggressive || false;

    const benchModeElem = document.getElementById("benchMode");
    if (benchModeElem) benchModeElem.checked = data.benchMode || false;

    const bleEnabledElem = document.getElementById("bleEnabled");
    if (bleEnabledElem) bleEnabledElem.checked = data.bleEnabled !== undefined ? data.bleEnabled : true;
    if (data.blePasskey !== undefined) {
      blePasskeyCache = data.blePasskey;
      renderBlePairing(data.bleCodeRequired);
    }

    // Aggressive implies basic - lock the basic checkbox while aggressive is on.
    if (canSleepElem && canSleepAggrElem) {
      canSleepElem.disabled = canSleepAggrElem.checked;
    }

    const lpWakeRange = document.getElementById("lpWakeThresholdFpsRange");
    const lpWakeVal   = document.getElementById("lpWakeThresholdFpsValue");
    if (lpWakeRange && data.lpWakeThresholdFps !== undefined) {
      lpWakeRange.value = data.lpWakeThresholdFps;
      if (lpWakeVal) lpWakeVal.textContent = data.lpWakeThresholdFps;
    }
    _sleepCalState = data.sleepCalState ?? 0;
    _sleepCalAvgFps = data.sleepCalAvgFps ?? 0;
    renderSleepCal();

    const analyzerModeElem = document.getElementById("analyzerMode");
    if (analyzerModeElem) analyzerModeElem.checked = data.analyzerMode || false;

    const analyzerSerialElem = document.getElementById("analyzerSerial");
    if (analyzerSerialElem) analyzerSerialElem.checked = data.analyzerSerial || false;

    const udsMqbElem = document.getElementById("liveDiagEnabled");
    if (udsMqbElem) udsMqbElem.checked = data.liveDiagEnabled || false;

    // Frame-edit gating checkboxes (per-generation)
    renderFrameBlocks(data.frameBlocks);

    // cache for banner / legend
    _tcForceModeValue     = data.tcForceModeValue     ?? 2;
    _hazardForceModeValue = data.hazardForceModeValue  ?? 2;
    _extBtnForceModeValue = data.extBtnForceModeValue  ?? 2;
    _tcForceMode = data.tcForceMode || false;
    _hazardForceMode = data.hazardForceMode || false;
    _extBtnForceMode = data.extButtonForceMode || false;
    _forceModesPriority = data.forceModesPriority ?? 0;
    _haldexGeneration = data.haldexGeneration || 1;
    rememberGeneration(_haldexGeneration);
    _isStandalone = data.isStandalone || false;
    _useCANifAvailable = data.useCANifAvailable || false;
    _disableController = data.disableController || false;
    setTimeout(() => maybeOfferSleepSetup(_haldexGeneration), 1000);

    // parse speed/throttle/lock array + PT cells, and the steering curve, from the ESP
    applyTuneFromSettings(data);
    applySteeringFromSettings(data);

    // parse the mode button
    if (data.mode !== undefined) {
      modeButton(data.mode);
    }
  } catch (error) {
    console.log("Status failed: " + error.message);
  }

  initApp(); // settings captured, now start filling up the interface
}

// refresh ongoing data
async function refreshStatus() {
  try {
    const data = await fetchJson("/api/dashboard"); // send request for basic data

    // Live frame-rate monitor for LP wake threshold tuning
    if (data.lpChassisFrameCount !== undefined && data.lpHaldexFrameCount !== undefined) {
      const now = Date.now();
      if (refreshStatus._lastFrameTime) {
        const dt = (now - refreshStatus._lastFrameTime) / 1000;
        const cFps = Math.round((data.lpChassisFrameCount - refreshStatus._lastChassis) / dt);
        const hFps = Math.round((data.lpHaldexFrameCount  - refreshStatus._lastHaldex)  / dt);
        const cEl = document.getElementById("lpChassisFrameRate");
        const hEl = document.getElementById("lpHaldexFrameRate");
        if (cEl) cEl.textContent = cFps;
        if (hEl) hEl.textContent = hFps;
      }
      refreshStatus._lastFrameTime = now;
      refreshStatus._lastChassis   = data.lpChassisFrameCount;
      refreshStatus._lastHaldex    = data.lpHaldexFrameCount;
    }

    const displayValue = (value) => (value ?? "--");
    const displayOnOff = (value) =>
      value === undefined || value === null ? "--" : value ? "On" : "Off";

    document.getElementById("speed").textContent = displayValue(data.speed);
    document.getElementById("throttle").textContent = displayValue(
      data.throttle,
    );
    document.getElementById("rpm").textContent = displayValue(data.rpm);
    document.getElementById("boost").textContent = displayValue(data.boost);
    document.getElementById("coolantTemp").textContent = displayValue(data.coolantTemp); // PQ Motor_2 / Kombi_2 (V11.00.16)
    document.getElementById("oilTemp").textContent = displayValue(data.oilTemp);

    document.getElementById("lockTarget").textContent = data.expertPT
      ? "PT " + displayValue(data.lockTarget) // V11.00.12: Expert PT area - the car's own strategy
      : displayValue(data.lockTarget);
    document.getElementById("lockActual").textContent = displayValue(
      data.lockActual,
    );
    document.getElementById("engagementFill").style.width =
      `${data.lockActual ?? 0}%`;

    // Say why lock is being held at 0% (speed / throttle cut-off), if it is.
    updateLockGateHint(data);

    // Steering-angle reduction band on the engagement bar: shows the portion of
    // the requested lock that the steering angle is holding back (cap -> request).
    {
      const redEl = document.getElementById("engagementReduction");
      const noteEl = document.getElementById("steeringReductionNote");
      const active = data.steeringScaleActive && data.lockRequested != null &&
        data.lockScaled != null && data.lockRequested > data.lockScaled;
      if (active) {
        const req = Math.min(100, Math.max(0, data.lockRequested));
        const cap = Math.min(100, Math.max(0, data.lockScaled));
        if (redEl) {
          redEl.style.display = "";
          redEl.style.left = `${cap}%`;
          redEl.style.width = `${req - cap}%`;
        }
        if (noteEl) {
          noteEl.style.display = "";
          let noteText = `Steering reduction: ${req}% \u2192 ${cap}% (\u2212${req - cap}%)`;
          // the throttle override is fading part of the steering reduction back out
          if (data.steeringThrottleOverride > 0) {
            noteText += ` - throttle override ${data.steeringThrottleOverride}%`;
          }
          noteEl.textContent = noteText;
        }
      } else {
        if (redEl) redEl.style.display = "none";
        if (noteEl) noteEl.style.display = "none";
      }
    }

    // Haldex Data card (Gen 1–4, non-UDS)
    document.getElementById("haldexEngagement").textContent = displayValue(data.haldexEngagement);
    document.getElementById("clutch1Report").textContent   = displayValue(data.clutch1Report);
    document.getElementById("clutch2Report").textContent   = displayValue(data.clutch2Report);
    document.getElementById("tempProtection").textContent  = displayOnOff(data.tempProtection);
    document.getElementById("couplingOpen").textContent    = displayOnOff(data.couplingOpen);
    document.getElementById("speedLimit").textContent      = displayOnOff(data.speedLimit);

    // V11.00.0 health bits. Generations whose feedback bits aren't known from
    // the OEM code (healthSupported false) show "--" rather than a false "Off".
    document.getElementById("limpMode").textContent        = healthOnOff(data.limpMode, data.healthSupported);
    document.getElementById("awdWarning").textContent      = healthOnOff(data.awdWarning, data.healthSupported);
    document.getElementById("tempSensorFault").textContent = healthOnOff(data.tempSensorFault, data.healthSupported);
    document.getElementById("faultStored").textContent     = healthOnOff(data.faultStored, data.healthSupported);
    document.getElementById("haldexTempC").textContent     = displayValue(data.haldexTempC);
    updateHaldexWarnings(data); // red card at the top of the dashboard when the Haldex reports a problem
    updateVolvoP1Live(data);    // live line on the Volvo P1 card

    // Per-corner slip [FL, FR, RL, RR]; null (no data / stale) shows as "--".
    {
      const slip = Array.isArray(data.slip) ? data.slip : [null, null, null, null];
      ["slipFL", "slipFR", "slipRL", "slipRR"].forEach((id, i) => {
        const el = document.getElementById(id);
        if (el) el.textContent = (slip[i] === null || slip[i] === undefined) ? "--" : slip[i];
      });
    }

    if (data.mode !== undefined) {
      modeButton(data.mode); // set the mode button - there may be external influences
    }

    const canStatus = document.getElementById("canStatus");
    const chassisOk = data.chassisCAN;
    const haldexOk = data.haldexCAN;
    // V11.00.14: two dots, so the banner stays on one line on a phone
    const canDot = (ok) => `<i class="can-dot${ok ? " ok" : ""}"></i>`;
    canStatus.innerHTML = `${canDot(chassisOk)}CHS ${canDot(haldexOk)}HDX`;
    canStatus.title = `Chassis CAN ${chassisOk ? "OK" : "no frames"}, Haldex CAN ${haldexOk ? "OK" : "no frames"}`;

    if (data.bleCodeRequired !== undefined) renderBlePairing(data.bleCodeRequired);

    const relayStatus = document.getElementById("canRelayStatus");
    if (relayStatus && data.canRelay) {
      const r = data.canRelay; // same wording as adc2can's CAN relay card
      relayStatus.textContent = !r.rate ? "" :
        `Relaying ${r.fps} frames/s` + (r.lostPerSec ? `, ${r.lostPerSec} lost/s - cap each ID's rate` : "") +
        `  |  ${r.frames} relayed, ${r.lost} lost since boot`;
    }

    const bleStatus = document.getElementById("bleStatus");
    if (bleStatus && data.bleConnected !== undefined) {
      bleStatus.textContent = data.bleConnected ? "\u2713 Phone connected" : "No phone connected";
      bleStatus.style.color = data.bleConnected ? "var(--success)" : "var(--text-dim)";
    }

    setStatusPill("diagChassisCAN", chassisOk, "Healthy", "Unhealthy");
    setStatusPill("diagHaldexCAN", haldexOk, "Healthy", "Unhealthy");

    // Bench Mode can only be switched while genuinely off-vehicle (both buses
    // silent) - on top of the firmware's own clear-on-CAN latch, this stops it
    // being flipped on by mistake while harnessed to a live car.
    const benchModeElem = document.getElementById("benchMode");
    const benchModeStatus = document.getElementById("benchModeStatus");
    const canDetected = !!(chassisOk || haldexOk);
    if (benchModeElem) benchModeElem.disabled = canDetected;
    if (benchModeStatus) {
      benchModeStatus.textContent = canDetected
        ? "Locked - CAN traffic seen, so this unit is harnessed (sleep behaves normally)"
        : "Available - no CAN on either bus";
      benchModeStatus.style.color = canDetected ? "var(--text-dim)" : "var(--success)";
    }
    document.getElementById("diagThrottle").textContent = displayValue(
      data.throttle,
    );
    document.getElementById("diagSpeed").textContent = displayValue(data.speed);
    setStatusPill("diagSteeringHealth", data.steeringHealthy, "Healthy", "Unhealthy");
    const steerAngleEl = document.getElementById("diagSteeringAngle");
    if (steerAngleEl) steerAngleEl.textContent = displayValue(data.steeringAngle);
    setStatusPill("diagAsrStatus", data.asrOn, "On", "Off");
    setStatusPill("diagTcStatus", data.tcOn, "On", "Off");
    setStatusPill("diagHazardActive", data.hazardActive, "On", "Off");
    setStatusPill("diagBrakeIn", data.brakeIn, "On", "Off");
    setStatusPill("diagBrakeOut", data.brakeOut, "On", "Off");
    setStatusPill("diagHandbrakeIn", data.handbrakeIn, "On", "Off");
    setStatusPill("diagHandbrakeOut", data.handbrakeOut, "On", "Off");
    setStatusPill("diagBrakeFromCAN", data.brakeFromCAN, "On", "Off");
    setStatusPill("diagHandbrakeFromCAN", data.handbrakeFromCAN, "On", "Off");
    setStatusPill("diagAbsBraking", data.absBraking, "On", "Off");
    document.getElementById("diagCpuUsage").textContent = displayValue(
      data.cpuUsage,
    );
    document.getElementById("diagFreeHeap").textContent = Math.round(
      data.freeHeap / 1024,
    );

    // V12.00.3: the car's VIN (read from the chassis bus, never passed to the unit)
    const carVinEl = document.getElementById("carVinLine");
    if (carVinEl) {
      carVinEl.textContent = "Car VIN: " + (data.carVin || "--");
      carVinEl.style.display = data.carVin ? "" : "none";
    }
    // V12.00.3: a Magna was found while a Haldex generation was set - the firmware switched; follow it once
    if (data.magnaSeenLater && MAGNA_GENS.includes(data.haldexGen) && data.haldexGen !== _haldexGeneration) {
      const genSelect = document.getElementById("haldexGeneration");
      if (genSelect) genSelect.value = String(data.haldexGen);
      _haldexGeneration = data.haldexGen;
      rememberGeneration(_haldexGeneration);
      updateVolvoSaabHint(_haldexGeneration);
      refreshFrameBlocks();
      showNotification("Magna TorquSplit found - generation " + data.haldexGen + " selected", "success");
    }

    document.getElementById("haldexState").textContent =
      data.haldexState === undefined || data.haldexState === null
        ? "--"
        : byteToBinary(data.haldexState);

    updateBannerSubtitle(data);
    updateDriveModeDiag(data); // Diagnostics > Drive Mode card
    // Gen50 (0CQ/MQB): state byte is Allrad_03 byte 3 (Charisma) — use gen=50 legend.
    // Gen52 (VAQ): Quersperre_03 byte 3 (Charisma, shifted up one bit) — its own layout.
    // Gen51 (0AY) and all PQ gens (1/2/4): state byte is Allrad_1 byte 0 (PQ fault flags) — use gen-specific PQ legend.
    const legendGen = _haldexGeneration;
    renderHaldexStateLegend(data.haldexState, legendGen);

    // Gen 4.1 (GM/SAAB) specific data
    const gen41Card = document.getElementById("gen41Card");
    if (data.gen41) {
      gen41Card.style.display = "";
      const sa = data.gen41.secAxle;
      const ra = data.gen41.rearAxle;

      document.getElementById("g41SecTorqueNm").textContent = displayValue(sa?.torqueNm);
      document.getElementById("g41SecClutchState").textContent = displayValue(sa?.clutchState);

      document.getElementById("g41RearMetricA").textContent = displayValue(ra?.metricA);
      document.getElementById("g41RearMetricB").textContent = displayValue(ra?.metricB);
    } else {
      gen41Card.style.display = "none";
    }

    // UDS MQB diagnostic data — replaces the standard Haldex Data card when active
    const haldexDataCard = document.getElementById("haldexDataCard");
    const udsCard = document.getElementById("udsDataCard");
    const kwpCard = document.getElementById("kwpDataCard");
    const fordCard = document.getElementById("fordDataCard");
    const magnaDataCard = document.getElementById("magnaDataCard");
    if (fordCard) fordCard.style.display = data.ford ? "" : "none";
    if (magnaDataCard) magnaDataCard.style.display = data.magna ? "" : "none";
    if (data.magna) {
      // V12.00.0 Magna TorquSplit: both halves (replaces the Haldex Data card)
      if (haldexDataCard) haldexDataCard.style.display = "none";
      if (udsCard) udsCard.style.display = "none";
      if (kwpCard) kwpCard.style.display = "none";
      const m = data.magna;
      const fix = (v, d) => (v === null || v === undefined ? "--" : Number(v).toFixed(d));
      const pairs = [["Lock", "pct", 0], ["Nm", "nm", 0], ["Pos", "position", 0], ["ActTemp", "actTemp", 1], ["ClutchTemp", "clutchTemp", 1]];
      pairs.forEach(([id, key, d]) => {
        document.getElementById("magna" + id + "L").textContent = fix(m.left?.[key], d);
        document.getElementById("magna" + id + "R").textContent = fix(m.right?.[key], d);
      });
      document.getElementById("magnaMotorA").textContent = fix(m.motorA, 2);
      document.getElementById("magnaSupplyV").textContent = fix(m.supplyV, 1);
      const st = document.getElementById("magnaDataStatus");
      if (st) {
        st.textContent = data.diagToolActive
          ? "Paused — external diagnostic tool detected"
          : (!m.liveDiag ? "Live Diagnostics is off: lock values only."
            : ((m.left?.connected || m.right?.connected) ? "" : "Connecting…"));
      }
    } else if (data.ford) {
      // Ford Kuga (gen 45) KWP live data (V11.00.10). Bar only for the 8V41 DID set (provisional
      // scale); the 9V4N shows the raw DID value.
      if (haldexDataCard) haldexDataCard.style.display = "none";
      if (udsCard) udsCard.style.display = "none";
      if (kwpCard) kwpCard.style.display = "none";
      const f = data.ford;
      const fix = (v, d) => (v === null || v === undefined ? "--" : Number(v).toFixed(d));
      const pBar = f.pressureBar !== null && f.pressureBar !== undefined;
      const sBar = f.setpointBar !== null && f.setpointBar !== undefined;
      document.getElementById("fordOilTemp").textContent = fix(f.oilTemp, 1);
      document.getElementById("fordSupplyV").textContent = fix(f.supplyV, 2);
      document.getElementById("fordPressure").textContent = pBar ? fix(f.pressureBar, 2) : fix(f.pressureRaw, 0);
      document.getElementById("fordPressureUnit").textContent = pBar ? "bar" : "raw";
      document.getElementById("fordSetpoint").textContent = sBar ? fix(f.setpointBar, 2) : fix(f.setpointRaw, 0);
      document.getElementById("fordSetpointUnit").textContent = sBar ? "bar" : "raw";
      document.getElementById("fordValveCurrent").textContent = fix(f.valveCurrent, 3);
      document.getElementById("fordPumpCurrent").textContent = fix(f.pumpCurrent, 3);
      const fordStatus = document.getElementById("fordStatus");
      if (fordStatus) {
        fordStatus.textContent = data.diagToolActive
          ? "Paused — external diagnostic tool detected"
          : (f.connected ? "Connected" + (f.variant ? " (" + f.variant + ")" : "") + " — bar scale provisional" : "Connecting…");
      }
    } else if (data.uds) {
      if (haldexDataCard) haldexDataCard.style.display = "none";
      if (kwpCard) kwpCard.style.display = "none";
      if (udsCard) {
        udsCard.style.display = "";
        document.getElementById("udsTerminalVoltage").textContent = data.uds.terminalVoltage?.toFixed(1) ?? "--";
        document.getElementById("udsModuleTemp").textContent = data.uds.moduleTemp?.toFixed(1) ?? "--";
        document.getElementById("udsClutchTemp").textContent = data.uds.clutchTemp?.toFixed(1) ?? "--";
        document.getElementById("udsCoolingFinTemp").textContent = data.uds.coolingFinTemp?.toFixed(1) ?? "--";
        document.getElementById("udsClutchCurrent").textContent = data.uds.clutchCurrent?.toFixed(3) ?? "--";
        document.getElementById("udsClutchPWM").textContent = displayValue(data.uds.clutchPWM);
        document.getElementById("udsClutchVoltage").textContent = data.uds.clutchVoltage?.toFixed(1) ?? "--";
        document.getElementById("udsClutchTorquePct").textContent = data.uds.clutchTorquePct?.toFixed(0) ?? "--";
        const axleTile = document.getElementById("udsAxleSpeedDiffTile");
        if (axleTile) axleTile.style.display = data.uds.axleSpeedDiff === undefined ? "none" : ""; // VAQ has none
        document.getElementById("udsAxleSpeedDiff").textContent = data.uds.axleSpeedDiff?.toFixed(1) ?? "--";
        const udsStatus = document.getElementById("udsStatus");
        if (udsStatus) udsStatus.textContent = data.diagToolActive ? "Paused — external diagnostic tool detected" : "";
      }
    } else if (data.kwp) {
      // Gen2/Gen4 KWP2000-over-TP2.0 live data.
      if (haldexDataCard) haldexDataCard.style.display = "none";
      if (udsCard) udsCard.style.display = "none";
      if (kwpCard) {
        kwpCard.style.display = "";
        // V11.00.10: a tile shows only when this generation reports it (Gen2 has no plate temp,
        // torque, valve or pump values in its login-free groups).
        const kwpTile = (id, value, digits) => {
          const el = document.getElementById(id);
          if (!el) return;
          const tile = el.closest(".gauge");
          if (tile) tile.style.display = value === undefined ? "none" : "";
          el.textContent = value === undefined || value === null ? "--" : Number(value).toFixed(digits);
        };
        kwpTile("kwpOilTemp", data.kwp.oilTemp, 1);
        kwpTile("kwpPlateTemp", data.kwp.plateTemp, 1);
        kwpTile("kwpSupplyVoltage", data.kwp.supplyVoltage, 2);
        kwpTile("kwpOilPressure", data.kwp.oilPressure, 0);
        kwpTile("kwpEstTorque", data.kwp.estTorque, 0);
        kwpTile("kwpClutchDuty", data.kwp.clutchDuty, 0);
        kwpTile("kwpClutchValveCurrent", data.kwp.clutchValveCurrent, 2);
        kwpTile("kwpPumpDuty", data.kwp.pumpDuty, 0);
        kwpTile("kwpPumpCurrent", data.kwp.pumpCurrent, 2);
        kwpTile("kwpVehicleSpeed", data.kwp.vehicleSpeed, 0); // V12.00.2: Gen4 groups 0B / 0C
        kwpTile("kwpSlipRpm", data.kwp.slipRpm, 0);
        kwpTile("kwpEngineRpm", data.kwp.engineRpm, 0);
        kwpTile("kwpPedal", data.kwp.pedal, 0);
        const pLabel = document.getElementById("kwpOilPressureLabel");
        if (pLabel) pLabel.textContent = data.kwp.pressureIsTarget === false ? "Oil Pressure" : "Pressure Target";
        const kwpStatus = document.getElementById("kwpStatus");
        if (kwpStatus) {
          let text = data.diagToolActive
            ? "Paused — external diagnostic tool detected"
            : (data.kwp.connected ? "Connected" : "Connecting…");
          if (!data.diagToolActive && data.kwp.connected && data.kwp.canStatus) {
            // Gen2: brake switch (group 1) + CAN status (group 7D)
            const cs = data.kwp.canStatus;
            const st = (v) => (v === null || v === undefined ? "?" : (v ? "OK" : "no comms"));
            const brake = data.kwp.brakeSwitch === null || data.kwp.brakeSwitch === undefined
              ? "?" : (data.kwp.brakeSwitch ? "pressed" : "off");
            text += " · Brake switch " + brake + " · CAN: engine " + st(cs.engine) + ", ABS " + st(cs.abs) +
              ", cluster " + st(cs.cluster) + ", steering " + st(cs.steering) +
              (data.kwp.loggedIn === false ? " · pump / valve groups locked (login refused)" : "") +
              (data.kwp.streamOn ? " · engineering stream on" :
                (data.kwp.streamStartFails >= 3 ? " · engineering stream did not start" : ""));
          }
          if (!data.diagToolActive && data.kwp.connected && data.kwp.faultLevel !== undefined) {
            // Gen4 group 05 (V12.00.2)
            text += " · Oil over-temperature " + (data.kwp.overTemp ? "YES" : "no") +
              " · Vehicle state " + (data.kwp.vehicleState ?? "?") + " · Fault level " + data.kwp.faultLevel;
          }
          kwpStatus.textContent = text;
        }
        // Gen2: a refused security key is saved on the controller - highlight it (V11.00.10)
        const lfBox = document.getElementById("kwpLoginFault");
        if (lfBox) {
          const lf = data.kwp.loginFault;
          lfBox.hidden = !lf;
          if (lf) {
            document.getElementById("kwpLoginFaultText").textContent =
              "Module answered 7F 27 " + lf.nrc + " to key " + lf.key + " for seed " + lf.seed +
              " (expected key = seed + 762B).";
          }
        }
      }
    } else {
      if (haldexDataCard) haldexDataCard.style.display = "";
      if (udsCard) udsCard.style.display = "none";
      if (kwpCard) kwpCard.style.display = "none";
    }

    // Gauge & graph views (all optional, per-tile toggled in Display Options).
    // While the intro sweep owns the strokes, park the latest values for it to
    // land on instead of drawing over the animation.
    if (introSweep.active) {
      introSweep.pending = data;
    } else {
      updateEngagementGauge(data.lockTarget ?? null, data.lockActual ?? null);
    }
    const traceNow = Date.now();
    pushLockSample(data.lockTarget, data.lockActual, traceNow, data.lockLeft, data.lockRight);
    if (gaugePrefs.trace) renderLockTrace(traceNow);
    if (!introSweep.active) updateTileGauges();
    lastDashData = data;
    if (firstStatusResolve) { firstStatusResolve(data); firstStatusResolve = null; }
    updateChartMarker();

    refreshTrace(data); // update the live trace
  } catch (error) {
    console.log("Status failed: " + error.message);
  }
}

// "00010010" for the state byte. The firmware sends it as a plain number (18), not hex
// text: reading it as hex ("18" -> 0x18) showed the wrong bits before V10.00.1.
function byteToBinary(value) {
  return ("00000000" + Number(value).toString(2)).substr(-8);
}

// Set a diagnostics value as a coloured status pill.
// null/undefined -> orange "unavailable"; truthy -> green; falsy -> red.
function setStatusPill(id, value, okText, badText, naText) {
  const el = document.getElementById(id);
  if (!el) return;
  el.classList.add("pill");
  el.classList.remove("ok", "bad", "warn");
  if (value === undefined || value === null) {
    el.classList.add("warn");
    el.textContent = naText ?? "Unavailable";
  } else if (value) {
    el.classList.add("ok");
    el.textContent = okText;
  } else {
    el.classList.add("bad");
    el.textContent = badText;
  }
}

// Update the header subtitle with current mode and any active force mode.
function updateBannerSubtitle(data) {
  const el = document.getElementById("modeStatus");
  if (!el) return;
  const modeName = MODE_NAMES[data.mode] ?? "Unknown";
  let text = modeName;

  const force = getActiveForceMode(data);
  if (force) text += ` ▸ ${force.source} ${MODE_NAMES[force.mode] ?? "Unknown"}`;
  el.textContent = text;
  el.title = text; // the pill cuts a long one short with "…"
}

// The drive mode select's force, as a banner trigger ("Sport" forcing 60:40), or null.
// The firmware works out which mode the profile forces; this only labels it.
function getDriveModeForce(data) {
  if (!_driveModeForce) return null;
  const drive = data.driveMode;
  if (!drive || !drive.seen) return null;
  if (drive.forcing === undefined || drive.forcing < 0) return null;
  return { source: driveProfileName(drive.profile), mode: drive.forcing };
}

function getActiveForceMode(data) {
  const triggers = [
    { source: "TC",  enabled: _tcForceMode,     active: data.tcOn === false,           mode: _tcForceModeValue },
    { source: "Haz", enabled: _hazardForceMode, active: data.hazardActive === true,    mode: _hazardForceModeValue },
    { source: "Ext", enabled: _extBtnForceMode, active: data.extButtonActive === true, mode: _extBtnForceModeValue },
  ];
  const priorityOrders = [
    [1, 0, 2],
    [0, 1, 2],
    [1, 2, 0],
    [0, 2, 1],
    [2, 0, 1],
    [2, 1, 0],
  ];
  const order = priorityOrders[_forceModesPriority] || priorityOrders[0];
  for (const index of order) {
    const trigger = triggers[index];
    if (trigger.enabled && trigger.active) return trigger;
  }
  return getDriveModeForce(data); // the drive mode select comes after the three buttons
}

// Render a bit-by-bit legend for the Haldex state byte, generation-aware.
// stateByte is a plain number from /api/status (not hex text).
function renderHaldexStateLegend(stateByte, gen) {
  const el = document.getElementById("haldexStateLegend");
  if (!el) return;
  if (stateByte === undefined || stateByte === null) { el.innerHTML = ""; return; }
  const val = Number(stateByte);

  if (gen === 1 || gen === 2 || gen === 4 || gen === 51) {
    // PQ (Gen 1/2/4): Allrad_1 byte 0 — fault/status flags
    const bits = [
      { bit: 0, label: "Clutch Fault",           desc: "Fehler_Allrad_Kupplung" },
      { bit: 1, label: "Over-Temp Protection",    desc: "Übertemperaturschutz" },
      { bit: 2, label: "Clutch Stiffness Fault",  desc: "Fehlerstatus_Kupplungssteifigkeit" },
      { bit: 3, label: "Coupling Fully Open",     desc: "Kupplung_komplett_offen" },
      { bit: 4, label: "Limp Mode",               desc: "Notlauf" },
      { bit: 5, label: "AWD Warning Lamp",        desc: "Allrad_Warnlampe" },
      { bit: 6, label: "Speed Limit",             desc: "Geschwindigkeitsbegrenzung" },
    ];
    let html = `<table><tr><th>Bit</th><th>Name</th><th>State</th></tr>`;
    bits.forEach(({ bit, label }) => {
      const active = (val >> bit) & 1;
      const cls = active ? "bit-active" : "bit-inactive";
      html += `<tr><td>${bit}</td><td>${label}</td><td class="${cls}">${active ? "SET" : "ok"}</td></tr>`;
    });
    html += `</table>`;
    el.innerHTML = html;
  } else if (gen === 50 || gen === 52) {
    // MQB drive mode reply (K-matrix):
    //   Gen5 Allrad_03 byte 3:     bits 0-3 ALR_Charisma_FahrPr, bits 4-5 ALR_Charisma_Status
    //   VAQ Quersperre_03 byte 3:  bit 0 Sendestatus, bits 1-4 VAQ_Charisma_FahrPr, bits 5-6 Status
    const reply = decodeCharismaReply(val, gen);
    let modeBits = "bits 0–3";
    let statusBits = "bits 4–5";
    if (gen === 52) {
      modeBits = "bits 1–4";
      statusBits = "bits 5–6";
    }
    el.innerHTML =
      `<table><tr><th>Field</th><th>Value</th></tr>` +
      `<tr><td>Drive Mode (${modeBits})</td><td>${charismaModeText(reply.mode)}</td></tr>` +
      `<tr><td>Status (${statusBits})</td><td>${CHARISMA_STATUS_NAMES[reply.status]} (${reply.status})</td></tr>` +
      `</table><p style="margin:4px 0 0;">The mode the unit is running for the car's drive mode select. See Diagnostics &gt; Drive Mode.</p>`;
  } else if (gen === 41) {
    el.innerHTML = `<em>Gen 4.1: dedicated status variables used — see Gen41 card above.</em>`;
  } else if (gen === 53) {
    // Volvo Gen5 SPC (V11.00.0): 0x126 byte 3, bits 3-4 = unit status (OEM code)
    const status = (val >> 3) & 0x03;
    let statusText = "Normal";
    if (status === 1) statusText = "Fault / torque inhibited";
    if (status === 2) statusText = "Special state (meaning unknown)";
    if (status === 3) statusText = "Unknown";
    el.innerHTML =
      `<table><tr><th>Field</th><th>Value</th></tr>` +
      `<tr><td>Status (byte 3 bits 3–4)</td><td>${statusText} (${status})</td></tr>` +
      `</table>`;
  } else if (gen === 31) {
    // Volvo P1 (V11.00.1): 0x1960000A byte 5 = status, from the V50 T5 AWD logs
    let statusText = "Not seen in the logs yet";
    if (val === 0x2e) statusText = "Ignition on, engine off";
    if (val === 0x2c || val === 0x3c) statusText = "Engine running (bit 4 meaning not known yet)";
    el.innerHTML =
      `<table><tr><th>Field</th><th>Value</th></tr>` +
      `<tr><td>Status (byte 5)</td><td>${statusText}</td></tr>` +
      `</table>`;
  } else if (gen === 45) {
    // Ford Kuga (V11.00.9): 0x260 byte 1 - the AWD module's own firmware (trackF / trackH)
    const st = (val >> 6) & 0x03;
    const stText = ["Active", "Released for ABS / ESP", "No demand / engine not running / test override", "Fault (monitor)"][st];
    el.innerHTML =
      `<table><tr><th>Field</th><th>Value</th></tr>` +
      `<tr><td>Status (byte 1 bits 6-7)</td><td>${stText}</td></tr>` +
      `<tr><td>ABS torque ceiling (bit 2)</td><td>${(val & 0x04) ? "On" : "Off"}</td></tr>` +
      `</table>`;
  } else if (gen === 46) {
    // Land Rover FL2 / Evoque (V11.00.13): 0x310 / 0x301 byte 6 bits 5-7 = status (the unit's own firmware,
    // audit_landrover #45). Bits 0-4 are the top of the commanded torque, not status. Untested on a car.
    const st = (val >> 5) & 0x07;
    const stText = [
      "Active",
      "ABS / DSC open or ramp-down",
      "Not ready (base demand off: engine not running / inhibit)",
      "Fault",
      "Temperature limit",
      "Limit flag (temperature / monitor)",
      "ABS / DSC full lock",
      "Unknown (7)",
    ][st];
    el.innerHTML =
      `<table><tr><th>Field</th><th>Value</th></tr>` +
      `<tr><td>Status (byte 6 bits 5-7)</td><td>${stText} (${st})</td></tr>` +
      `</table><p style="margin:4px 0 0;">Engagement = the torque the unit COMMANDS (byte 6-7), not a measurement - this unit puts no pressure on CAN.</p>`;
  } else if (VOLVO_SAAB_GENERATIONS.includes(gen)) {
    el.innerHTML = `<em>Volvo / SAAB: this is byte 0 of the Haldex reply, shown raw. Its bits aren't decoded yet - logs needed.</em>`;
  } else {
    el.innerHTML = "";
  }
}

// save current lock table
async function saveLockTable() {
  // send the new map data back to the ESP
  try {
    const response = await fetch("/api/tune", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        speedArray: speedHeader,
        throttleArray: throttleHeader,
        lockArray: currentLock.map((r) => r),
        lockPT: currentPT.map((r) => r),
      }),
    });

    if (response.ok) {
      rememberSavedTune();
      showNotification("Map Saved");
    } else {
      showNotification("Failed to Save", "error");
    }
  } catch (error) {
    console.error("Error saving map:", error);
  }
}

// render the steering-angle lock-scale editor (angle breakpoints + % multipliers)
function renderSteeringTable() {
  const table = document.getElementById("steeringScaleTable");
  if (!table) return;
  let angleRow = "<tr><th>Angle °</th>";
  let scaleRow = "<tr><th>Lock %</th>";
  for (let i = 0; i < steeringHeader.length; i++) {
    angleRow += `<td><input type="number" min="0" max="1000" class="steering-angle-input" data-idx="${i}" value="${steeringHeader[i]}"></td>`;
    scaleRow += `<td><input type="number" min="0" max="100" class="steering-scale-input" data-idx="${i}" value="${steeringScale[i]}"></td>`;
  }
  table.innerHTML = angleRow + "</tr>" + scaleRow + "</tr>";

  // typing in the table moves the curve straight away (still only sent on Save)
  table.querySelectorAll("input").forEach((el) => {
    el.addEventListener("input", () => {
      const i = Number(el.dataset.idx);
      if (el.classList.contains("steering-angle-input")) steeringHeader[i] = Math.max(0, Number(el.value) || 0);
      else steeringScale[i] = Math.max(0, Math.min(100, Number(el.value) || 0));
      drawSteerChart();
      updateUnsaved();
    });
  });

  // throttle override boxes under the curve
  const overrideEnabledElem = document.getElementById("steeringThrottleOverrideEnabled");
  const overrideStartElem = document.getElementById("steeringThrottleOverrideStart");
  const overrideFullElem = document.getElementById("steeringThrottleOverrideFull");
  if (overrideEnabledElem) overrideEnabledElem.checked = steeringThrottleOverrideEnabled;
  if (overrideStartElem) overrideStartElem.value = steeringThrottleOverrideStart;
  if (overrideFullElem) overrideFullElem.value = steeringThrottleOverrideFull;
  dimSteeringThrottleOverride();
  drawSteerChart();
  updateUnsaved();
}

// grey out the throttle override Start/Full boxes when the override is off
function dimSteeringThrottleOverride() {
  const overrideTable = document.getElementById("steeringThrottleOverrideTable");
  if (!overrideTable) return;
  if (steeringThrottleOverrideEnabled) {
    overrideTable.style.opacity = "";
  } else {
    overrideTable.style.opacity = "0.4";
  }
}

// read the throttle override boxes into the variables.
// Returns false (and warns) if Full % isn't above Start %.
function readSteeringThrottleOverrideInputs() {
  const overrideEnabledElem = document.getElementById("steeringThrottleOverrideEnabled");
  const overrideStartElem = document.getElementById("steeringThrottleOverrideStart");
  const overrideFullElem = document.getElementById("steeringThrottleOverrideFull");
  if (!overrideEnabledElem || !overrideStartElem || !overrideFullElem) return true; // page without the boxes

  const newStart = Math.max(0, Math.min(100, Number(overrideStartElem.value) || 0));
  const newFull = Math.max(0, Math.min(100, Number(overrideFullElem.value) || 0));
  if (newFull <= newStart) {
    showNotification("Throttle override: Full % must be above Start %", "error");
    return false;
  }
  steeringThrottleOverrideEnabled = overrideEnabledElem.checked;
  steeringThrottleOverrideStart = newStart;
  steeringThrottleOverrideFull = newFull;
  return true;
}

// the throttle override toggle saves straight away, like the other toggles
async function saveSteeringThrottleOverride() {
  if (!readSteeringThrottleOverrideInputs()) {
    // put the toggle back to how it was, since nothing was saved
    const overrideEnabledElem = document.getElementById("steeringThrottleOverrideEnabled");
    if (overrideEnabledElem) overrideEnabledElem.checked = steeringThrottleOverrideEnabled;
    return;
  }
  dimSteeringThrottleOverride();

  try {
    const response = await fetch("/api/tune", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        steeringThrottleOverrideEnabled: steeringThrottleOverrideEnabled,
        steeringThrottleOverrideStart: steeringThrottleOverrideStart,
        steeringThrottleOverrideFull: steeringThrottleOverrideFull,
      }),
    });

    if (response.ok) {
      showNotification("Throttle Override Saved");
    } else {
      showNotification("Failed to Save", "error");
    }
  } catch (error) {
    console.error("Error saving throttle override:", error);
  }
}

// save the steering-angle lock-scale curve back to the ESP
async function saveSteeringTable() {
  document.querySelectorAll(".steering-angle-input").forEach((el) => {
    steeringHeader[Number(el.dataset.idx)] = Math.max(0, Number(el.value) || 0);
  });
  document.querySelectorAll(".steering-scale-input").forEach((el) => {
    steeringScale[Number(el.dataset.idx)] = Math.max(0, Math.min(100, Number(el.value) || 0));
  });
  if (!readSteeringThrottleOverrideInputs()) return; // bad Start/Full pair - nothing saved
  dimSteeringThrottleOverride();

  try {
    const response = await fetch("/api/tune", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        steeringArray: steeringHeader,
        steeringLockScaleArray: steeringScale,
        steeringThrottleOverrideEnabled: steeringThrottleOverrideEnabled,
        steeringThrottleOverrideStart: steeringThrottleOverrideStart,
        steeringThrottleOverrideFull: steeringThrottleOverrideFull,
      }),
    });

    if (response.ok) {
      rememberSavedSteering();
      showNotification("Steering Scale Saved");
    } else {
      showNotification("Failed to Save", "error");
    }
  } catch (error) {
    console.error("Error saving steering scale:", error);
  }
}

// restore the steering-angle lock-scale curve to defaults (not yet saved)
function restoreSteeringDefaults() {
  steeringHeader = [...defaultSteeringHeader];
  steeringScale = [...defaultSteeringScale];
  steeringThrottleOverrideStart = 40; // throttle override points back to 40 / 75 (on/off left as it is)
  steeringThrottleOverrideFull = 75;
  renderSteeringTable();
}

// save individual setting immediately
async function saveSetting(key, value) {
  const settings = { [key]: value };

  try {
    const response = await fetchJson("/api/settings", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(settings),
    });

    if (!response.ok) {
      showNotification("Failed to save setting", "error");
      return false;
    }
    updateCachedSetting(key, value);
    return true;
  } catch (error) {
    console.log("Saving setting failed: " + error.message);
    showNotification("Error saving setting", "error");
    return false;
  }
}

function updateCachedSetting(key, value) {
  if (key === "tcForceModeValue") _tcForceModeValue = value;
  if (key === "hazardForceModeValue") _hazardForceModeValue = value;
  if (key === "extBtnForceModeValue") _extBtnForceModeValue = value;
  if (key === "forceModesPriority") _forceModesPriority = value;
  if (key === "tcForceMode") _tcForceMode = value;
  if (key === "hazardForceMode") _hazardForceMode = value;
  if (key === "extButtonForceMode") _extBtnForceMode = value;
  if (key === "driveModeForce") _driveModeForce = value;
}

// ---- Drive mode select (Settings > Mode Options) ---------------------------
// One row per drive profile (Comfort ... Offroad Individual), each with a drop-down
// of OpenHaldex modes plus N/A. Profile 0 ("None") isn't shown.
function renderDriveModeTable() {
  const table = document.getElementById("driveModeForceTable");
  if (!table) return;
  table.innerHTML = "";
  table.className = "drive-mode-table"; // two-column grid: profile name | drop-down
  for (let profile = 1; profile < DRIVE_PROFILE_NAMES.length; profile++) {
    const label = document.createElement("span");
    label.className = "toggle-label";
    label.textContent = DRIVE_PROFILE_NAMES[profile];
    table.appendChild(label);

    const select = document.createElement("select");
    select.className = "input-select";
    select.id = "driveModeForceValue" + profile;
    select.dataset.profile = profile; // which table entry this drop-down sets

    const notSetOption = document.createElement("option");
    notSetOption.value = DRIVE_MODE_NOT_SET;
    notSetOption.textContent = "N/A";
    select.appendChild(notSetOption);
    for (let mode = 0; mode < MODE_NAMES.length; mode++) {
      const option = document.createElement("option");
      option.value = mode;
      option.textContent = MODE_NAMES[mode];
      if (mode >= FACTORY_MODE_FIRST) option.className = "factory-mode";
      select.appendChild(option);
    }

    let value = _driveModeForceValues[profile];
    if (value === undefined || value >= MODE_NAMES.length) value = DRIVE_MODE_NOT_SET;
    select.value = value;
    select.addEventListener("change", saveDriveModeTable);
    table.appendChild(select);
  }
  showFactoryModes(_factoryModes); // the rows are new
}

// A drive mode drop-down changed: send the whole table (it's only 12 numbers)
async function saveDriveModeTable(event) {
  const select = event.target;
  const profile = parseInt(select.dataset.profile);
  const newValues = _driveModeForceValues.slice();
  while (newValues.length < DRIVE_PROFILE_NAMES.length) newValues.push(DRIVE_MODE_NOT_SET);
  newValues[profile] = parseInt(select.value);
  if (await saveSetting("driveModeForceValues", newValues)) {
    _driveModeForceValues = newValues;
  }
}

// Fill in the Diagnostics > Drive Mode card from /api/status
function updateDriveModeDiag(data) {
  const profileElem = document.getElementById("diagDriveProfile");
  if (!profileElem) return;
  const sourceElem = document.getElementById("diagDriveSource");
  const haldexRequestElem = document.getElementById("diagDriveHaldexRequest");
  const vaqRequestElem = document.getElementById("diagDriveVaqRequest");
  const haldexReportElem = document.getElementById("diagDriveHaldexReport");
  const forcingElem = document.getElementById("diagDriveForcing");

  const drive = data.driveMode;
  if (!drive) {
    // older firmware: no drive mode data at all
    profileElem.textContent = "--";
    sourceElem.textContent = "--";
    haldexRequestElem.textContent = "--";
    vaqRequestElem.textContent = "--";
    haldexReportElem.textContent = "--";
    forcingElem.textContent = "--";
    return;
  }

  if (drive.seen) {
    profileElem.textContent = driveProfileName(drive.profile) + " (" + drive.profile + ")";
  } else {
    profileElem.textContent = "Not Seen";
  }

  if (!drive.seen) {
    sourceElem.textContent = "--";
  } else if (drive.source === 7) {
    sourceElem.textContent = "Charisma_07 (0x3E8)";
  } else if (drive.source === 1) {
    sourceElem.textContent = "Charisma_01 (0x385) Engine Request";
  } else {
    sourceElem.textContent = "--";
  }

  haldexRequestElem.textContent = charismaModeText(drive.haldexRequest);
  vaqRequestElem.textContent = charismaModeText(drive.vaqRequest);

  // What the Haldex / VAQ says back, from the Haldex state byte
  const report = decodeCharismaReply(data.haldexState, _haldexGeneration);
  if (report) {
    haldexReportElem.textContent = charismaModeText(report.mode) + ", " + CHARISMA_STATUS_NAMES[report.status];
  } else {
    haldexReportElem.textContent = "--";
  }

  if (!_driveModeForce) {
    forcingElem.textContent = "Off";
  } else if (drive.forcing >= 0) {
    forcingElem.textContent = MODE_NAMES[drive.forcing] ?? "Unknown";
  } else {
    forcingElem.textContent = "No (N/A)";
  }
}

// "Sport" for a drive profile number
function driveProfileName(profile) {
  const name = DRIVE_PROFILE_NAMES[profile];
  if (name === undefined) return "Profile " + profile;
  return name;
}

// "Normal (2)" for a requested / actual Charisma mode number, "--" when there isn't one
function charismaModeText(mode) {
  if (mode === undefined || mode === null) return "--";
  return CHARISMA_MODE_NAMES[mode] + " (" + mode + ")";
}

// The mode + status the Haldex (Gen5, Allrad_03 byte 3) or VAQ (Gen52, Quersperre_03 byte 3)
// reports back to the gateway, or null for other generations / no data.
function decodeCharismaReply(stateByte, gen) {
  if (stateByte === undefined || stateByte === null) return null;
  const value = Number(stateByte);
  if (gen === 50) {
    // Allrad_03 byte 3: bits 0-3 ALR_Charisma_FahrPr, bits 4-5 ALR_Charisma_Status
    return { mode: value & 0x0F, status: (value >> 4) & 0x03 };
  }
  if (gen === 52) {
    // Quersperre_03 byte 3: bit 0 Sendestatus, bits 1-4 VAQ_Charisma_FahrPr, bits 5-6 VAQ_Charisma_Status
    return { mode: (value >> 1) & 0x0F, status: (value >> 5) & 0x03 };
  }
  return null;
}

// ---- Sleep auto-setup (offered once, Gen5) ---------------------------------
let _sleepCalState = 0; // 0 never asked, 1 armed, 2 done, 3 declined
let _sleepCalAvgFps = 0;

function renderSleepCal() {
  const el = document.getElementById("sleepCalStatus");
  if (!el) return;
  if (_sleepCalState === 1) el.textContent = "Auto-setup armed: next time the car is left, the parked bus is measured for 15 min.";
  if (_sleepCalState === 2) el.textContent = `Auto-set from the parked bus (average ${_sleepCalAvgFps} fps).`;
  el.hidden = _sleepCalState !== 1 && _sleepCalState !== 2;
}

// On page load: only if never asked. On a generation change to Gen5: always.
async function maybeOfferSleepSetup(gen, changed = false) {
  if (![50, 51, 52].includes(gen) || (!changed && _sleepCalState !== 0)) return;
  const yes = confirm("Enable CAN sleep and set it up automatically?\n\n" +
    "Next time the car is left, the controller measures the parked bus for 15 min and sets the wake threshold. Runs once.");
  if (await saveSetting("sleepCalArm", yes)) {
    _sleepCalState = yes ? 1 : 3;
    renderSleepCal();
  }
}

// ---- Frame-edit gating (Diagnostics > Frame Editing) ----------------------
// Render the per-generation editable-frame checkboxes from /api/settings data.
function renderFrameBlocks(blocks) {
  const list = document.getElementById("frameEditList");
  if (!list) return;
  if (!Array.isArray(blocks) || blocks.length === 0) {
    list.innerHTML = '<p class="hint">Not available for this generation.</p>';
    return;
  }
  list.innerHTML = "";
  blocks.forEach((b) => {
    const row = document.createElement("label");
    row.className = "toggle";
    const cb = document.createElement("input");
    cb.type = "checkbox";
    cb.checked = !!b.enabled;
    cb.dataset.bit = b.bit;
    cb.addEventListener("change", () => saveFrameEdit(b.bit, cb.checked));
    const slider = document.createElement("span");
    slider.className = "toggle-slider";
    const span = document.createElement("span");
    span.className = "toggle-label";
    span.textContent = b.name;
    row.appendChild(cb);
    row.appendChild(slider);
    row.appendChild(span);
    list.appendChild(row);
  });
}

// V11.00.10: Gen2 SecurityAccess - forget the saved key refusal so the login is tried once more.
document.addEventListener("click", async (e) => {
  if (!e.target || e.target.id !== "kwpLoginRetryBtn") return;
  try {
    const response = await fetchJson("/api/kwp/gen2login/reset", { method: "POST" });
    if (response && response.ok) showNotification("Gen2 login will be tried once more", "success");
    else showNotification("Could not reset the Gen2 login", "error");
  } catch (error) {
    showNotification("Error resetting the Gen2 login", "error");
  }
});

// Toggle a single frame-edit block for the current generation.
async function saveFrameEdit(bit, on) {
  try {
    const response = await fetchJson("/api/settings", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ frameEditBit: bit, frameEditOn: on }),
    });
    if (!response.ok) showNotification("Failed to save frame setting", "error");
  } catch (error) {
    showNotification("Error saving frame setting", "error");
  }
}

// Re-fetch settings and re-render the frame checkboxes (e.g. after a generation
// change or a reset-to-defaults).
async function refreshFrameBlocks() {
  try {
    const data = await fetchJson("/api/settings");
    renderFrameBlocks(data.frameBlocks);
  } catch (error) {
    /* leave existing list in place on error */
  }
}

// initialise navigation:
function initNavigation() {
  // setup tabs
  const tabs = document.querySelectorAll(".nav-tab");
  const pages = document.querySelectorAll(".page");

  tabs.forEach((tab) => {
    tab.addEventListener("click", () => {
      const page = tab.dataset.page;

      tabs.forEach((t) => t.classList.remove("active"));
      tab.classList.add("active");

      pages.forEach((p) => p.classList.remove("active"));
      document.getElementById(`${page}-page`).classList.add("active");
    });
  });

  // setup 'when slider changes', do this...
  const disengageUnderSpeedRange = document.getElementById(
    "disengageUnderSpeedRange",
  );
  const disengageUnderSpeed = document.getElementById("disengageUnderSpeed");
  disengageUnderSpeedRange.addEventListener("input", () => {
    disengageUnderSpeed.textContent = disengageUnderSpeedRange.value;
  });

  const disengageAboveSpeedRange = document.getElementById(
    "disengageAboveSpeedRange",
  );
  const disengageAboveSpeed = document.getElementById("disengageAboveSpeed");
  disengageAboveSpeedRange.addEventListener("input", () => {
    disengageAboveSpeed.textContent = disengageAboveSpeedRange.value;
  });
  const disableThrottleRange = document.getElementById("disableThrottleRange");
  const disableThrottle = document.getElementById("disableThrottle");
  disableThrottleRange.addEventListener("input", () => {
    disableThrottle.textContent = disableThrottleRange.value;
  });

  const ledBrightnessRange = document.getElementById("ledBrightnessRange");
  const ledBrightnessValue = document.getElementById("ledBrightnessValue");
  if (ledBrightnessRange) {
    ledBrightnessRange.addEventListener("input", () => {
      ledBrightnessValue.textContent = ledBrightnessRange.value;
    });
  }

  // LP wake threshold slider
  const lpWakeRange = document.getElementById("lpWakeThresholdFpsRange");
  const lpWakeVal   = document.getElementById("lpWakeThresholdFpsValue");
  if (lpWakeRange) {
    lpWakeRange.addEventListener("input", () => {
      if (lpWakeVal) lpWakeVal.textContent = lpWakeRange.value;
    });
    lpWakeRange.addEventListener("change", () => {
      saveSetting("lpWakeThresholdFps", parseInt(lpWakeRange.value));
    });
  }

  // Lock release rate slider (display update only — save handled in initSettings)
  const lockRateRange = document.getElementById("lockReleaseRateRange");
  const lockRateVal   = document.getElementById("lockReleaseRateValue");
  if (lockRateRange) {
    lockRateRange.addEventListener("input", () => {
      if (lockRateVal) lockRateVal.textContent = lockRateRange.value;
    });
  }
}

// initialise dashboard:
function initDashboard() {
  refreshStatus(); //
  setInterval(refreshStatus, setIntervalDuration); // request for new data every xms
  startLiveRefresh(); // faster Live Data poll, if picked in Display Options (V11.00.4)
}

// ---- Live Data Refresh (V11.00.4) ----------------------------------------
// The full /api/dashboard poll above stays at twice a second. When a faster
// rate is picked in Display Options, a second poll asks /api/live (only the
// Live Data tiles and the lock, a much smaller reply) at that rate.
let liveRefreshTimer = null;   // the running fast poll, or null when it's off
let isLiveRequestBusy = false; // true while waiting for a reply, so slow replies never pile up

function startLiveRefresh() {
  if (liveRefreshTimer !== null) {
    clearInterval(liveRefreshTimer); // stop the old rate first
    liveRefreshTimer = null;
  }
  if (gaugePrefs.liveRefreshMs < setIntervalDuration) {
    liveRefreshTimer = setInterval(refreshLiveData, gaugePrefs.liveRefreshMs);
  }
}

async function refreshLiveData() {
  if (isLiveRequestBusy) {
    return; // the last request hasn't come back yet - skip this turn
  }
  isLiveRequestBusy = true;
  try {
    const data = await fetchJson("/api/live");
    if (data) {
      const displayValue = (value) => (value ?? "--");
      document.getElementById("speed").textContent = displayValue(data.speed);
      document.getElementById("throttle").textContent = displayValue(data.throttle);
      document.getElementById("rpm").textContent = displayValue(data.rpm);
      document.getElementById("boost").textContent = displayValue(data.boost);
      document.getElementById("coolantTemp").textContent = displayValue(data.coolantTemp);
      document.getElementById("oilTemp").textContent = displayValue(data.oilTemp);
      document.getElementById("lockTarget").textContent = data.expertPT
        ? "PT " + displayValue(data.lockTarget) // V11.00.12: Expert PT area - the car's own strategy
        : displayValue(data.lockTarget);
      document.getElementById("lockActual").textContent = displayValue(data.lockActual);
      document.getElementById("engagementFill").style.width = `${data.lockActual ?? 0}%`;

      // Same drawing as the full poll; the intro sweep owns the dials while it runs.
      if (!introSweep.active) {
        updateEngagementGauge(data.lockTarget ?? null, data.lockActual ?? null);
      }
      const traceNow = Date.now();
      pushLockSample(data.lockTarget, data.lockActual, traceNow, data.lockLeft, data.lockRight);
      if (gaugePrefs.trace) renderLockTrace(traceNow);
      if (!introSweep.active) updateTileGauges();
      refreshTrace(data); // move the Expert map highlight too
    }
  } catch (error) {
    console.log("Live data failed: " + error.message);
  }
  isLiveRequestBusy = false;
}

// Factory Race / Factory Drift (V12.00.10): Magna only, in the mode buttons and every force-mode list
function showFactoryModes(on) {
  _factoryModes = on;
  document.querySelectorAll(".factory-mode").forEach((el) => {
    el.style.display = on ? "" : "none";
    el.disabled = !on; // iOS ignores a hidden option
  });
}

// initialise mode buttons
function initModeButtons() {
  const buttons = document.querySelectorAll(".mode-btn");
  buttons.forEach((btn) => {
    btn.addEventListener("click", () => {
      const mode = parseInt(btn.dataset.mode);

      // Guard: controller disabled
      if (_disableController) {
        showNotification("Controller is disabled — enable it in Controller Options before changing mode", "error");
        return;
      }

      // Guard: Stock unavailable in standalone (no chassis CAN to read from)
      if (mode === 0 && _isStandalone) {
        showNotification("Stock mode is unavailable in Standalone — no chassis CAN to read from", "error");
        return;
      }

      // Guard: the factory modes need the car's own frames
      if (mode >= FACTORY_MODE_FIRST && _isStandalone) {
        showNotification("Factory modes need the car's CAN - not available in Standalone", "error");
        return;
      }

      // Guard: Expert requires CAN data (not standalone without 'Use CAN if Available')
      if (mode === 5 && _isStandalone && !_useCANifAvailable) {
        showNotification("Expert mode requires 'Use CAN if Available' to be enabled when in Standalone", "error");
        return;
      }

      modeButton(mode); // change highlighted mode
      sendMode(mode); // send new mode to ESP
    });
  });

  async function sendMode(mode) {
    const sendData = {
      mode: mode, // send just the mode change
    };

    try {
      await fetchJson("/api/mode", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(sendData),
      });
    } catch (error) {
      console.log("Save failed: " + error.message);
    }
  }
}

// Relay CAN Frames to Gauges (V12.00.0): the switch + rate list both drive the one setting,
// canRelay 0 = off, 1..4 = the rate. Off keeps the last rate picked for the next time it's switched on.
function canRelayRows(on) {
  ["canRelay", "canRelayHint"].forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.style.display = on ? "" : "none";
  });
}

function showCanRelaySetting(value) {
  const on = document.getElementById("canRelayOn");
  const rate = document.getElementById("canRelay");
  if (!on || !rate) return;
  const v = parseInt(value) || 0;
  on.checked = v > 0;
  if (v > 0) rate.value = String(v);
  canRelayRows(v > 0);
}

function initCanRelaySetting() {
  const on = document.getElementById("canRelayOn");
  const rate = document.getElementById("canRelay");
  if (!on || !rate) return;
  on.addEventListener("change", () => {
    canRelayRows(on.checked);
    saveSetting("canRelay", on.checked ? parseInt(rate.value) : 0);
  });
  rate.addEventListener("change", () => {
    if (on.checked) saveSetting("canRelay", parseInt(rate.value));
  });
}

// initialise settings with immediate save on change
function initSettings() {
  // Selects (dropdown menus)
  const selectIds = ["haldexGeneration", "tcForceModeValue", "hazardForceModeValue", "extBtnForceModeValue", "forceModesPriority", "magnaTorqueMode"];
  initCanRelaySetting(); // canRelay: a switch + rate list (V12.00.0)
  selectIds.forEach((id) => {
    const elem = document.getElementById(id);
    if (elem) {
      elem.addEventListener("change", async () => {
        await saveSetting(id, parseInt(elem.value));
        // Generation change alters which frames are editable — refresh the list.
        if (id === "haldexGeneration") {
          _haldexGeneration = parseInt(elem.value);
          rememberGeneration(_haldexGeneration);
          updateVolvoSaabHint(_haldexGeneration);
          // Volvo P2 (Pre-Facelift) needs 250 kbit/s: the controller saves and
          // restarts ~2 s after the change, so warn and reload once it is back.
          if (canSpeedForGeneration(_haldexGeneration) !== _canSpeedKbps) {
            showNotification("CAN bus speed changing to " + canSpeedForGeneration(_haldexGeneration) + " kbit/s - controller restarting");
            setTimeout(() => location.reload(), 10000);
          }
          refreshFrameBlocks();
          // untouched vehicle geometry follows the generation (firmware): show the new figures
          fetchJson("/api/settings").then((data) => { if (data) showVehicleGeometry(data); });
          maybeOfferSleepSetup(_haldexGeneration, true); // picking Gen5 always asks again
        }
      });
    }
  });

  // Frame-edit reset-to-defaults button (Diagnostics > Frame Editing)
  {
    const feReset = document.getElementById("frameEditReset");
    if (feReset) {
      feReset.addEventListener("click", async () => {
        await saveSetting("frameEditReset", true);
        refreshFrameBlocks();
      });
    }
  }

  // Range sliders
  const rangeSliders = [
    { element: "disengageUnderSpeedRange", key: "disengageUnderSpeed", parse: parseInt },
    { element: "disengageAboveSpeedRange", key: "disengageAboveSpeed", parse: parseInt },
    { element: "disableThrottleRange",     key: "disableThrottle",     parse: parseInt },
    { element: "lockReleaseRateRange",     key: "lockReleaseRatePerSec", parse: parseFloat },
  ];
  rangeSliders.forEach(({ element, key, parse }) => {
    const elem = document.getElementById(element);
    if (elem) {
      elem.addEventListener("input", () => {
        saveSetting(key, (parse || parseInt)(elem.value));
      });
    }
  });

  ["slipWheelbaseMm", "slipTrackFrontMm", "slipTrackRearMm", "slipSteeringRatio"].forEach((id) => {
    const el = document.getElementById(id);
    if (el) {
      el.addEventListener("change", () => {
        saveSetting(id, id === "slipSteeringRatio" ? parseFloat(el.value) : parseInt(el.value));
      });
    }
  });
  const vehicleDefaultsBtn = document.getElementById("vehicleDefaultsBtn");
  if (vehicleDefaultsBtn) {
    vehicleDefaultsBtn.addEventListener("click", async () => {
      if (!(await saveSetting("vehicleDefaults", true))) return;
      const data = await fetchJson("/api/settings");
      if (data) showVehicleGeometry(data);
      showNotification("Vehicle geometry set to " + (data && data.vehicleDefaults ? data.vehicleDefaults.car : "the defaults"));
    });
  }

  // LED brightness: UI is 0-100%, firmware stores 0-255
  const ledBrightElem = document.getElementById("ledBrightnessRange");
  if (ledBrightElem) {
    ledBrightElem.addEventListener("input", () => {
      saveSetting("ledBrightness", Math.round(parseInt(ledBrightElem.value) * 2.55));
    });
  }

  // Gen5 calibration sliders: update the label live while dragging, but only
  // save on release (change) so a live car isn't streamed calibration changes.
  // Reset buttons put the slider back to the firmware default and save it,
  // in case a page scroll nudged the value.
  const bpkRange = document.getElementById("bpkCeilingRange");
  const bpkVal = document.getElementById("bpkCeilingValue");
  const bpkReset = document.getElementById("bpkCeilingResetBtn");
  if (bpkRange) {
    bpkRange.addEventListener("input", () => { if (bpkVal) bpkVal.textContent = bpkRange.value; });
    bpkRange.addEventListener("change", () => { saveSetting("bpkCeilingNm", parseInt(bpkRange.value)); });
    if (bpkReset) {
      bpkReset.addEventListener("click", () => {
        bpkRange.value = 220;
        if (bpkVal) bpkVal.textContent = "220";
        saveSetting("bpkCeilingNm", 220);
      });
    }
  }
  const esp14Range = document.getElementById("esp14MinFloorRange");
  const esp14Val = document.getElementById("esp14MinFloorValue");
  const esp14Reset = document.getElementById("esp14MinFloorResetBtn");
  if (esp14Range) {
    esp14Range.addEventListener("input", () => { if (esp14Val) esp14Val.textContent = esp14Range.value; });
    esp14Range.addEventListener("change", () => { saveSetting("esp14MinFloorPct", parseInt(esp14Range.value)); });
    if (esp14Reset) {
      esp14Reset.addEventListener("click", () => {
        esp14Range.value = 0;
        if (esp14Val) esp14Val.textContent = "0";
        saveSetting("esp14MinFloorPct", 0);
      });
    }
  }

  // Checkboxes — keep cached state in sync for mode-button guards
  const checkboxCacheMap = {
    disableController: (v) => { _disableController = v; },
    isStandalone:      (v) => { _isStandalone = v; },
    useCANifAvailable: (v) => { _useCANifAvailable = v; },
  };

  const checkboxIds = [
    "disableController",
    "isStandalone",
    "useCANifAvailable",
    "tcForceMode",
    "hazardForceMode",
    "driveModeForce",
    "followBrake",
    "invertBrake",
    "followHandbrake",
    "invertHandbrake",
    "followABS",
    "evenLockScale",
    "kugaVariant9V4N",
    "volvoP2G2PositiveTorque",
    "broadcastOpenHaldexOverCAN",
    "espNowEnabled",
    "espNowControl",
    "disableOnboardButton",
    "disableExternalButton",
    "fixHunting",
    "dangerZoneEnabled",
    "canSleepEnabled",
    "canSleepAggressive",
    "benchMode",
    "bleEnabled",
    "liveDiagEnabled",
    "lockReleaseEnabled",
    "steeringScaleEnabled",
  ];
  checkboxIds.forEach((id) => {
    const elem = document.getElementById(id);
    if (elem) {
      elem.addEventListener("change", async () => {
        // Controller Disabled is a true passthrough: on a Gen 6 unit the car's VIN reaches it again
        if (id === "disableController" && elem.checked && (_haldexGeneration === 60 || _haldexGeneration === 61) &&
            !confirm("Disable the controller?\n\nEverything passes through untouched, including the car's VIN. " +
              "If this unit came from another car, it may lock itself (component protection) until coded to this car.")) {
          elem.checked = false;
          return;
        }
        if (checkboxCacheMap[id]) checkboxCacheMap[id](elem.checked);
        await saveSetting(id, elem.checked);
        if (id === "isStandalone") refreshFrameBlocks();
      });
    }
  });

  // Ext. Control select (Press: Advance Mode / Hold: Force Mode)
  {
    const extBtnCtrlElem = document.getElementById("extButtonForceMode");
    if (extBtnCtrlElem) {
      const fmvRow = document.getElementById("extBtnForceModeValueRow");
      extBtnCtrlElem.addEventListener("change", () => {
        const isHold = extBtnCtrlElem.value === "1";
        saveSetting("extButtonForceMode", isHold);
        if (fmvRow) fmvRow.style.display = isHold ? "" : "none";
      });
    }
  }

  // Lock release: toggle slider enabled state and opacity when checkbox changes.
  const lockReleaseEnabledElem = document.getElementById("lockReleaseEnabled");
  const lockReleaseRateElem    = document.getElementById("lockReleaseRateRange");
  const lockReleaseContainer   = document.getElementById("lockReleaseRateContainer");
  if (lockReleaseEnabledElem) {
    lockReleaseEnabledElem.addEventListener("change", () => {
      const en = lockReleaseEnabledElem.checked;
      if (lockReleaseRateElem) lockReleaseRateElem.disabled = !en;
      if (lockReleaseContainer) lockReleaseContainer.style.opacity = en ? "" : "0.4";
    });
  }

  // Steering-angle scaling: dim the curve table when the feature is disabled.
  const steeringScaleEnabledElem = document.getElementById("steeringScaleEnabled");
  if (steeringScaleEnabledElem) {
    steeringScaleEnabledElem.addEventListener("change", () => {
      const stbl = document.getElementById("steeringScaleTable");
      if (stbl) stbl.style.opacity = steeringScaleEnabledElem.checked ? "" : "0.4";
    });
  }

  // CAN sleep: Aggressive implies Basic. Keep the two checkboxes in sync.
  const canSleepElem = document.getElementById("canSleepEnabled");
  const canSleepAggrElem = document.getElementById("canSleepAggressive");
  if (canSleepElem && canSleepAggrElem) {
    canSleepAggrElem.addEventListener("change", () => {
      if (canSleepAggrElem.checked && !canSleepElem.checked) {
        canSleepElem.checked = true;
        saveSetting("canSleepEnabled", true);
      }
      canSleepElem.disabled = canSleepAggrElem.checked;
    });
    canSleepElem.addEventListener("change", () => {
      if (!canSleepElem.checked && canSleepAggrElem.checked) {
        canSleepAggrElem.checked = false;
        saveSetting("canSleepAggressive", false);
        canSleepElem.disabled = false;
      }
    });
  }

  // SavvyCAN mode - mutually exclusive: WiFi and Serial cannot both be active.
  const analyzerModeElem = document.getElementById("analyzerMode");
  const analyzerSerialElem = document.getElementById("analyzerSerial");
  if (analyzerModeElem && analyzerSerialElem) {
    analyzerModeElem.addEventListener("change", () => {
      if (analyzerModeElem.checked) {
        analyzerSerialElem.checked = false;
        saveSetting("analyzerSerial", false);
      }
      saveSetting("analyzerMode", analyzerModeElem.checked);
    });
    analyzerSerialElem.addEventListener("change", () => {
      if (analyzerSerialElem.checked) {
        analyzerModeElem.checked = false;
        saveSetting("analyzerMode", false);
      }
      saveSetting("analyzerSerial", analyzerSerialElem.checked);
    });
  }
}

function modeButton(mode) {
  const buttons = document.querySelectorAll(".mode-btn");
  buttons.forEach((btn) => {
    btn.classList.toggle("active", parseInt(btn.dataset.mode) === mode);
  });

  //document.getElementById('currentMode').textContent = MODE_NAMES[mode] || 'Unknown';
}

// initialise expert editor
function initExpertEditor() {
  const mapGrid = document.getElementById("mapGrid"); // find the 'map grid'

  const cellMarker = document.createElement("div"); // create the first element (which will be a dead cell)
  cellMarker.className = "map-cellHeader";
  cellMarker.setAttribute("speed", String("100")); // make a new attribuate for column
  cellMarker.setAttribute("throttle", String("100")); // make a new attribute for row
  cellMarker.setAttribute("lock", String("na")); // make a new attribute for row
  cellMarker.textContent = String("/"); // marker for showing row/col
  mapGrid.appendChild(cellMarker); // add in the first cell

  // fill the speed axis
  for (let speed = 0; speed < arrayColumns; speed++) {
    const cellSpeedAxis = document.createElement("div");
    cellSpeedAxis.className = "map-cellHeader";
    cellSpeedAxis.min = 0;
    cellSpeedAxis.max = 300;
    cellSpeedAxis.setAttribute("speed", String(speed)); // make a new attribuate for column
    cellSpeedAxis.setAttribute("throttle", String("100")); // make a new attribute for row
    cellSpeedAxis.setAttribute("lock", String("false")); // make a new attribute for row
    cellSpeedAxis.textContent = String(speedHeader[speed]); // update the cell text with the value in currentLock

    cellSpeedAxis.addEventListener("click", () => {
      openEditValue(cellSpeedAxis);
    });

    mapGrid.appendChild(cellSpeedAxis);
  }

  for (let throttle = 0; throttle < arrayRows; throttle++) {
    // fill the throttle axis
    const cellThrottleAxis = document.createElement("div");
    cellThrottleAxis.className = "map-cellHeader";
    cellThrottleAxis.min = 0;
    cellThrottleAxis.max = 100;
    cellThrottleAxis.setAttribute("speed", String("100")); // make a new attribuate for column
    cellThrottleAxis.setAttribute("throttle", String(throttle)); // make a new attribute for row
    cellThrottleAxis.setAttribute("lock", String("false")); // make a new attribute for row
    cellThrottleAxis.textContent = String(throttleHeader[throttle]); // update the cell text with the value in currentLock

    cellThrottleAxis.addEventListener("click", () => {
      openEditValue(cellThrottleAxis);
    });

    mapGrid.appendChild(cellThrottleAxis);
    //end fill

    // fill the contents
    for (let speed = 0; speed < arrayColumns; speed++) {
      const cell = document.createElement("div");
      cell.className = "map-cell";

      cell.setAttribute("speed", String(speed)); // make a new attribuate for column
      cell.setAttribute("throttle", String(throttle)); // make a new attribute for row
      cell.setAttribute("lock", String("true")); // make a new attribute for row
      cell.min = 0;
      cell.max = 100;
      paintLockCell(cell, throttle, speed); // number + colour, or the dark PT shade

      // tap = edit the number, long press = PT on / off (V11.00.12)
      attachLongPress(cell, MAP_PT_HOLD_MS, () => {
        if (currentPT[throttle][speed]) {
          showNotification("PT cell - long-press it to bring back " + currentLock[throttle][speed] + "%");
          return;
        }
        openEditValue(cell);
      }, () => togglePT(throttle, speed));

      mapGrid.appendChild(cell);
    }
  }

  document.getElementById("cancelEdit").addEventListener("click", cancelEdit);
  document.getElementById("confirmEdit").addEventListener("click", confirmEdit);
  document.getElementById("saveMap").addEventListener("click", saveLockTable);
  document
    .getElementById("restoreDefaults")
    .addEventListener("click", restoreDefaults);
  const restoreSavedMapBtn = document.getElementById("restoreSavedMap");
  if (restoreSavedMapBtn) restoreSavedMapBtn.addEventListener("click", restoreSavedTune);
  const restoreSavedSteerBtn = document.getElementById("restoreSavedSteering");
  if (restoreSavedSteerBtn) restoreSavedSteerBtn.addEventListener("click", restoreSavedSteering);
  ["steeringThrottleOverrideStart", "steeringThrottleOverrideFull"].forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.addEventListener("input", updateUnsaved);
  });

  // hold a point on either chart, slide up / down, release to set (V11.00.12)
  initTuneChartDrag();
  initSteerChartDrag();

  // Steering-angle lock-scale editor
  renderSteeringTable();
  const saveSteerBtn = document.getElementById("saveSteeringScale");
  if (saveSteerBtn) saveSteerBtn.addEventListener("click", saveSteeringTable);
  const restoreSteerBtn = document.getElementById("restoreSteeringScale");
  if (restoreSteerBtn)
    restoreSteerBtn.addEventListener("click", restoreSteeringDefaults);
  const overrideToggle = document.getElementById("steeringThrottleOverrideEnabled");
  if (overrideToggle) overrideToggle.addEventListener("change", saveSteeringThrottleOverride);
}

// find array position from a value
function arrayIndex(value, array) {
  let position = 0;
  for (let i = 0; i < array.length; i++) {
    if (value >= array[i]) position = i;
  }
  return position;
}

// refresh live trace
function refreshTrace(data) {
  const cell = [...document.querySelectorAll(".map-cell")]; // find all the cells in the grid (as an array)

  for (i in cell) {
    cell[i].classList.remove("activeTrace"); // remove the active trace from all cells (so only the current one is highlighted)
  }

  if (
    data.speed === undefined ||
    data.speed === null ||
    data.throttle === undefined ||
    data.throttle === null
  ) {
    return;
  }

  const speed = Number(data.speed); // get the current speed from the data
  const throttle = Number(data.throttle); // get the current throttle from the data

  if (Number.isNaN(speed) || Number.isNaN(throttle)) {
    return;
  }

  const throttlePos = arrayIndex(throttle, throttleHeader); // find the position in the grid for the current throttle
  const speedPos = arrayIndex(speed, speedHeader); // find the position in the grid for the current speed

  cell[speedPos + throttlePos * throttleHeader.length].classList.add(
    "activeTrace",
  ); // find the cell in the grid and update the class to activeTrace
}

// update the cell colours
function updateCellColor(cell, value) {
  cell.classList.remove("low", "medium", "high"); // remove all colour classes

  if (value < 30) {
    cell.classList.add("low"); // if the value is less than 30, add the 'low' class
  } else if (value < 60) {
    cell.classList.add("medium"); // if the value is between 30 and 60, add the 'medium' class
  } else {
    cell.classList.add("high"); // if the value is above 60, add the 'high' class
  }
}

// tune edit
function openEditValue(cell) {
  currentEditCell = cell;
  const modal = document.getElementById("editModal");
  const modalTitle = document.getElementById("editModalTitle");
  const input = document.getElementById("editValue");

  if (cell.getAttribute("speed") === "100") {
    modalTitle.textContent = "Edit Throttle Axis";
  }

  if (cell.getAttribute("throttle") === "100") {
    modalTitle.textContent = "Edit Speed Axis";
  }

  if (cell.getAttribute("lock") === "true") {
    modalTitle.textContent = "Edit Lock %";
  }

  if (cell.getAttribute("lock") === "true") {
    input.value = currentLock[Number(cell.getAttribute("throttle"))][Number(cell.getAttribute("speed"))];
  } else {
    input.value = cell.textContent;
  }
  input.focus();
  input.select();

  modal.classList.add("active");
}

function cancelEdit() {
  document.getElementById("editModal").classList.remove("active");
  currentEditCell = null;
}

function confirmEdit() {
  if (!currentEditCell) return;

  const currentCell = document.getElementById("editValue"); // find the current edit cell

  const throttlePos = parseInt(currentEditCell.getAttribute("throttle")); // get the throttle var (position in grid)
  const speedPos = parseInt(currentEditCell.getAttribute("speed")); // get the speed var (position in grid)
  const lockTrue = currentEditCell.getAttribute("lock"); // get the lock var (position in grid)

  const value = parseInt(document.getElementById("editValue").value);

  if (speedPos === 100 && lockTrue === "false") {
    if (isNaN(value) || value < 0 || value > 100) {
      showNotification("Value must be between 0 and 100", "error");
      return;
    }
    throttleHeader[throttlePos] = Number(value);
  }
  if (throttlePos === 100 && lockTrue === "false") {
    if (isNaN(value) || value < 0) {
      showNotification("Value must be greater than 0", "error");
      return;
    }
    speedHeader[speedPos] = Number(value);
  }

  if (lockTrue === "true") {
    if (isNaN(value) || value < 0 || value > 100) {
      showNotification("Value must be between 0 and 100", "error");
      return;
    }
    currentLock[throttlePos][speedPos] = Number(value);
    paintLockCell(currentEditCell, throttlePos, speedPos);
  } else {
    currentEditCell.textContent = value;
  }

  cancelEdit();
  drawTuneChart(); // keep the 3D surface in sync with the edited cell/axis
  updateUnsaved();
}
// end tune edit

function restoreDefaults() {
  for (let throttle = 0; throttle < arrayRows; throttle++) throttleHeader[throttle] = defaultThrottleHeader[throttle];
  for (let speed = 0; speed < arrayColumns; speed++) speedHeader[speed] = defaultSpeedHeader[speed];
  currentLock = defaultLock.map((row) => row.slice());
  currentPT = blankPT(); // defaults have no PT cells
  renderMapGrid(); // axis headers too (they used to stay on the old values until a reload)
}

// ===== Expert PT cells, chart dragging, unsaved changes, Restore (V11.00.12) =====

const MAP_PT_HOLD_MS = 550; // long press on a grid cell = PT on / off
const CHART_HOLD_MS = 450;  // hold a chart point this long before it can be dragged

// Tune / steering curve from /api/settings (page load and the Restore buttons).
function applyTuneFromSettings(data) {
  if (Array.isArray(data.speedArray)) speedHeader = data.speedArray.slice();
  if (Array.isArray(data.throttleArray)) throttleHeader = data.throttleArray.slice();
  if (Array.isArray(data.lockArray)) currentLock = data.lockArray.map((row) => row.slice());
  currentPT = normalisePT(data.lockPT);
  rememberSavedTune();
}

function applySteeringFromSettings(data) {
  if (Array.isArray(data.steeringArray)) steeringHeader = data.steeringArray.slice();
  if (Array.isArray(data.steeringLockScaleArray)) steeringScale = data.steeringLockScaleArray.slice();
  // the throttle override (older firmware doesn't send it - keep the defaults)
  if (typeof data.steeringThrottleOverrideEnabled === "boolean") steeringThrottleOverrideEnabled = data.steeringThrottleOverrideEnabled;
  if (typeof data.steeringThrottleOverrideStart === "number") steeringThrottleOverrideStart = data.steeringThrottleOverrideStart;
  if (typeof data.steeringThrottleOverrideFull === "number") steeringThrottleOverrideFull = data.steeringThrottleOverrideFull;
  rememberSavedSteering();
}

// What the controller has saved, to tell when the page differs from it.
let savedTuneJson = null;
let savedSteeringJson = null;
const tuneJson = () => JSON.stringify([speedHeader, throttleHeader, currentLock, currentPT]);
function steeringJson(fromInputs) {
  const box = (id, fallback) => {
    const el = document.getElementById(id);
    return fromInputs && el ? Number(el.value) : fallback;
  };
  return JSON.stringify([steeringHeader, steeringScale,
    box("steeringThrottleOverrideStart", steeringThrottleOverrideStart),
    box("steeringThrottleOverrideFull", steeringThrottleOverrideFull)]);
}
function rememberSavedTune() { savedTuneJson = tuneJson(); updateUnsaved(); }
function rememberSavedSteering() { savedSteeringJson = steeringJson(false); updateUnsaved(); }

// Save buttons stand out and Restore is usable only while something isn't saved.
function updateUnsaved() {
  const mark = (saveId, restoreId, noteId, dirty) => {
    const save = document.getElementById(saveId);
    const restore = document.getElementById(restoreId);
    const note = document.getElementById(noteId);
    if (save) save.classList.toggle("btn-unsaved", dirty);
    if (restore) restore.disabled = !dirty;
    if (note) note.hidden = !dirty;
  };
  mark("saveMap", "restoreSavedMap", "mapUnsaved", savedTuneJson !== null && tuneJson() !== savedTuneJson);
  mark("saveSteeringScale", "restoreSavedSteering", "steeringUnsaved",
    savedSteeringJson !== null && steeringJson(true) !== savedSteeringJson);
}

// Restore = back to what's saved on the controller (not the defaults): every
// change since the last save goes - typed, long-pressed or dragged.
async function restoreSavedTune() {
  const data = await fetchJson("/api/settings");
  if (!data || !Array.isArray(data.lockArray)) {
    showNotification("Couldn't reach the controller", "error");
    return;
  }
  applyTuneFromSettings(data);
  renderMapGrid();
  showNotification("Tune restored from the controller");
}

async function restoreSavedSteering() {
  const data = await fetchJson("/api/settings");
  if (!data || !Array.isArray(data.steeringLockScaleArray)) {
    showNotification("Couldn't reach the controller", "error");
    return;
  }
  applySteeringFromSettings(data);
  renderSteeringTable(); // table, override boxes and the curve
  showNotification("Steering scale restored from the controller");
}

// Redraw every grid cell and axis header from the current state.
function renderMapGrid() {
  document.querySelectorAll("#mapGrid .map-cellHeader").forEach((header) => {
    if (header.getAttribute("lock") !== "false") return; // the corner marker
    if (header.getAttribute("throttle") === "100") header.textContent = String(speedHeader[Number(header.getAttribute("speed"))]);
    else header.textContent = String(throttleHeader[Number(header.getAttribute("throttle"))]);
  });
  document.querySelectorAll("#mapGrid .map-cell").forEach((cell) =>
    paintLockCell(cell, Number(cell.getAttribute("throttle")), Number(cell.getAttribute("speed"))));
  drawTuneChart();
  updateUnsaved();
}

// A lock cell: its number and colour, or (PT) a dark shade of that colour with
// "PT" and the kept number faded underneath.
function paintLockCell(cell, throttle, speed) {
  const value = currentLock[throttle][speed];
  updateCellColor(cell, value);
  const pt = !!currentPT[throttle][speed];
  cell.classList.toggle("pt", pt);
  if (pt) cell.innerHTML = `<span class="pt-label">PT</span><span class="pt-kept">${value}</span>`;
  else cell.textContent = String(value);
}

function togglePT(throttle, speed) {
  currentPT[throttle][speed] = currentPT[throttle][speed] ? 0 : 1;
  const cell = document.querySelector(`#mapGrid .map-cell[throttle="${throttle}"][speed="${speed}"]`);
  if (cell) paintLockCell(cell, throttle, speed);
  buzz();
  drawTuneChart();
  updateUnsaved();
}

function buzz() {
  try { if (navigator.vibrate) navigator.vibrate(30); } catch (e) { /* not supported */ }
}

// Tap / long press on one element. Moving more than 10 px before the hold
// completes is a scroll: nothing happens. The cell darkens while held.
function attachLongPress(el, holdMs, onTap, onLong) {
  let timer = null;
  let startX = 0;
  let startY = 0;
  let fired = false;
  const stop = () => {
    if (timer) { clearTimeout(timer); timer = null; }
    el.classList.remove("pressing");
  };
  el.addEventListener("pointerdown", (event) => {
    if (event.pointerType === "mouse" && event.button !== 0) return;
    fired = false;
    startX = event.clientX;
    startY = event.clientY;
    el.style.setProperty("--hold-ms", holdMs + "ms");
    el.classList.add("pressing");
    timer = setTimeout(() => {
      timer = null;
      el.classList.remove("pressing");
      fired = true;
      onLong();
    }, holdMs);
  });
  el.addEventListener("pointermove", (event) => {
    if (timer && Math.hypot(event.clientX - startX, event.clientY - startY) > 10) stop();
  });
  ["pointerup", "pointercancel", "pointerleave"].forEach((name) => el.addEventListener(name, stop));
  el.addEventListener("contextmenu", (event) => event.preventDefault()); // Android: no menu / pointer cancel mid-hold
  el.addEventListener("click", (event) => {
    if (fired) { // the long press already acted: this click is its tail
      fired = false;
      event.preventDefault();
      event.stopPropagation();
      return;
    }
    onTap();
  });
}

// The draw functions write their SVG into this child, so the touch overlay that
// attachCurveDrag puts over the chart survives every redraw (a touch whose
// target is removed from the page stops reaching our listeners).
function chartLayer(host) {
  let layer = host.querySelector(":scope > .chart-svg");
  if (!layer) {
    layer = document.createElement("div");
    layer.className = "chart-svg";
    host.prepend(layer);
  }
  return layer;
}

let dragBubble = null;
function showDragBubble(x, y, text) {
  if (!dragBubble) {
    dragBubble = document.createElement("div");
    dragBubble.className = "drag-bubble";
    document.body.appendChild(dragBubble);
  }
  dragBubble.textContent = text;
  dragBubble.style.left = x + "px";
  dragBubble.style.top = y + "px";
  dragBubble.hidden = false;
}
function hideDragBubble() { if (dragBubble) dragBubble.hidden = true; }

// Hold a point on a chart, slide up / down to change it, release to set it.
// Sliding off the chart cancels (the point snaps back). Until the hold completes
// a touch is left alone, so an up / down swipe over the chart scrolls the page;
// once it has, touchmove is cancelled so the page stays put while you drag.
// opts:
//   pick(x, y, radius) -> node {value, locked} or null  (SVG units)
//   unitsPerPct(node)  -> SVG units the finger moves for 1 %
//   show(node, value, active) -> put value in the model and redraw
//   done(node)         -> after a release that set a value (table, unsaved)
//   label(node, from, to) -> bubble text
//   lockedText(node)   -> message for a point that can't be dragged
function attachCurveDrag(host, opts) {
  host.classList.add("chart-drag");
  const overlay = document.createElement("div");
  overlay.className = "chart-touch";
  overlay.addEventListener("contextmenu", (event) => event.preventDefault()); // a long hold is ours, not the browser's
  host.appendChild(overlay);

  let grab = null; // { node, x, y, lx, ly, k, timer, armed, cancelled, from, value }
  let frame = 0;
  let lastTouchMs = 0;

  // Full screen on a phone held upright, or with rotation locked: the chart is
  // turned 90° by CSS (chart-rotated) so it still gets the long side of the
  // screen. Touches arrive in screen coordinates, so everything below works in
  // the chart's own ("local") frame: its top-left corner, its x across, its y down.
  const rotated = () => host.classList.contains("chart-rotated");
  const toLocal = (x, y) => (rotated() ? { x: y, y: window.innerWidth - x } : { x, y });
  const rectToLocal = (r) => (rotated()
    ? { left: r.top, top: window.innerWidth - r.right, width: r.height, height: r.width }
    : { left: r.left, top: r.top, width: r.width, height: r.height });

  // Where the drawing really is on screen. Full screen letterboxes it (the SVG
  // keeps its shape, centred), so work from the viewBox, not the element box.
  // A pinch zoom scales the layer, which the rect already includes.
  const svgBox = () => {
    const svg = host.querySelector("svg");
    if (!svg) return null;
    const rect = rectToLocal(svg.getBoundingClientRect());
    const vb = svg.viewBox && svg.viewBox.baseVal;
    const vbW = vb && vb.width ? vb.width : rect.width;
    const vbH = vb && vb.height ? vb.height : rect.height;
    const scale = Math.min(rect.width / vbW, rect.height / vbH) || 1; // screen px per SVG unit
    const left = rect.left + (rect.width - vbW * scale) / 2;
    const top = rect.top + (rect.height - vbH * scale) / 2;
    return { left, top, right: left + vbW * scale, bottom: top + vbH * scale, k: 1 / scale }; // k = SVG units per px
  };
  const offChart = (x, y) => { // local coordinates
    const box = svgBox();
    if (!box) return true;
    const margin = 10;
    // zoomed in, the drawing runs past the screen: the screen edge is the limit
    const vis = rectToLocal(host.getBoundingClientRect());
    const left = Math.max(box.left, vis.left), right = Math.min(box.right, vis.left + vis.width);
    const top = Math.max(box.top, vis.top), bottom = Math.min(box.bottom, vis.top + vis.height);
    return x < left - margin || x > right + margin || y < top - margin || y > bottom + margin;
  };

  // Full screen (V11.00.12, V11.00.14 rotate + zoom): a bigger chart = finer
  // steps and easier picking. On a phone it asks the browser for real full
  // screen locked sideways (Android); where that isn't possible (iPhone, rotation
  // lock) and the screen is still upright, the chart is drawn turned 90° - turn
  // the phone to the left to read it. Two fingers pinch / pan; one finger on
  // empty space pans once zoomed. Same hold / slide / release on the points.
  const isPhone = () => window.matchMedia && window.matchMedia("(pointer: coarse)").matches;
  const expanded = () => host.classList.contains("chart-expanded");
  const expandBtn = document.createElement("button");
  expandBtn.type = "button";
  expandBtn.className = "chart-expand";
  host.appendChild(expandBtn);

  let view = { z: 1, tx: 0, ty: 0 }; // pinch zoom of the drawing (full screen only)
  let gesture = null;                  // { d0, m0, z0, cx, cy } while pinching / panning
  const ZOOM_MAX = 4;
  const applyView = () => {
    const layer = host.querySelector(":scope > .chart-svg");
    if (!layer) return;
    layer.style.transform = view.z === 1 ? "" : `translate(${view.tx}px, ${view.ty}px) scale(${view.z})`;
  };
  const resetView = () => { view = { z: 1, tx: 0, ty: 0 }; gesture = null; applyView(); };

  const layout = () => {
    const rot = expanded() && isPhone() && window.innerHeight > window.innerWidth;
    host.classList.toggle("chart-rotated", rot);
    document.body.classList.toggle("chart-rotated", rot);
    host.style.width = rot ? window.innerHeight + "px" : "";
    host.style.height = rot ? window.innerWidth + "px" : "";
    host.style.left = rot ? window.innerWidth + "px" : "";
    resetView();
  };

  let openedFs = false; // this chart asked for browser full screen
  const enterFullscreen = async () => {
    const el = document.documentElement;
    const req = el.requestFullscreen || el.webkitRequestFullscreen;
    if (!isPhone() || !req || document.fullscreenElement || document.webkitFullscreenElement) return;
    try {
      await req.call(el, { navigationUI: "hide" }); // must start inside the tap
      openedFs = true;
    } catch (e) { return; } // not allowed: the CSS rotation still applies
    try {
      if (screen.orientation && screen.orientation.lock) await screen.orientation.lock("landscape");
    } catch (e) { /* no lock here: rotated by CSS while upright */ }
    layout();
  };
  const leaveFullscreen = () => {
    try { if (screen.orientation && screen.orientation.unlock) screen.orientation.unlock(); } catch (e) { /* none */ }
    if (!openedFs) return;
    openedFs = false;
    const exit = document.exitFullscreen || document.webkitExitFullscreen;
    if (exit && (document.fullscreenElement || document.webkitFullscreenElement)) {
      try { const p = exit.call(document); if (p && p.catch) p.catch(() => {}); } catch (e) { /* already out */ }
    }
  };

  const setExpanded = (on) => {
    host.classList.toggle("chart-expanded", on);
    document.body.classList.toggle("chart-open", on);
    expandBtn.textContent = on ? "✕" : "⤢";
    expandBtn.setAttribute("aria-label", on ? "Close full screen" : "Full screen");
    if (!on) leaveFullscreen();
    layout();
  };
  setExpanded(false);
  expandBtn.addEventListener("click", () => {
    const on = !expanded();
    setExpanded(on);
    if (on) enterFullscreen();
  });
  document.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && expanded()) setExpanded(false);
  });
  // Android back / swipe out of browser full screen: close the chart too
  ["fullscreenchange", "webkitfullscreenchange"].forEach((name) => document.addEventListener(name, () => {
    if (!document.fullscreenElement && !document.webkitFullscreenElement && openedFs) {
      openedFs = false;
      if (expanded()) setExpanded(false);
    } else if (expanded()) layout();
  }));
  window.addEventListener("resize", () => { if (expanded()) layout(); });
  window.addEventListener("orientationchange", () => { if (expanded()) setTimeout(layout, 250); });

  // Pinch / pan: keep the drawing point that was under the fingers under them.
  // Local coordinates; the layer's own top-left (inside the padding) is its origin.
  const layerOrigin = () => {
    const layer = host.querySelector(":scope > .chart-svg");
    return layer ? { x: layer.offsetLeft, y: layer.offsetTop, w: layer.offsetWidth, h: layer.offsetHeight } : null;
  };
  const touchesLocal = (touches) => Array.from(touches).slice(0, 2).map((t) => toLocal(t.clientX, t.clientY));
  const gestureStart = (pts) => {
    const o = layerOrigin();
    if (!o) return;
    const m = pts.length > 1 ? { x: (pts[0].x + pts[1].x) / 2, y: (pts[0].y + pts[1].y) / 2 } : pts[0];
    const d0 = pts.length > 1 ? Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y) : 0;
    gesture = {
      d0, z0: view.z,
      cx: (m.x - o.x - view.tx) / view.z, // drawing point under the fingers (unzoomed px)
      cy: (m.y - o.y - view.ty) / view.z,
    };
  };
  const gestureMove = (pts) => {
    const o = layerOrigin();
    if (!gesture || !o) return;
    const m = pts.length > 1 ? { x: (pts[0].x + pts[1].x) / 2, y: (pts[0].y + pts[1].y) / 2 } : pts[0];
    let z = gesture.z0;
    if (gesture.d0 > 20 && pts.length > 1) z = gesture.z0 * Math.hypot(pts[0].x - pts[1].x, pts[0].y - pts[1].y) / gesture.d0;
    z = Math.max(1, Math.min(ZOOM_MAX, z));
    // never pull the drawing's edge inside the screen
    const tx = Math.min(0, Math.max(o.w * (1 - z), m.x - o.x - z * gesture.cx));
    const ty = Math.min(0, Math.max(o.h * (1 - z), m.y - o.y - z * gesture.cy));
    view = { z, tx: z === 1 ? 0 : tx, ty: z === 1 ? 0 : ty };
    applyView();
  };
  const redraw = () => {
    if (frame) return;
    frame = requestAnimationFrame(() => {
      frame = 0;
      if (grab && grab.armed && !grab.cancelled) opts.show(grab.node, grab.value, true);
    });
  };

  const arm = () => {
    if (!grab) return;
    grab.timer = null;
    if (grab.node.locked) {
      showNotification(opts.lockedText(grab.node));
      grab = null;
      return;
    }
    grab.armed = true;
    buzz();
    opts.show(grab.node, grab.value, true);
    showDragBubble(grab.x, grab.y, opts.label(grab.node, grab.from, grab.value));
  };
  // x, y = screen coordinates (the bubble goes there); the maths is local
  const start = (x, y) => {
    const box = svgBox();
    if (!box) return false;
    const p = toLocal(x, y);
    const node = opts.pick((p.x - box.left) * box.k, (p.y - box.top) * box.k, 22 * box.k);
    if (!node) return false; // not on a point: an ordinary touch
    grab = { node, x, y, lx: p.x, ly: p.y, k: box.k, armed: false, cancelled: false, from: node.value, value: node.value };
    grab.timer = setTimeout(arm, CHART_HOLD_MS);
    return true;
  };
  // true = this move belongs to a drag (the page must not scroll)
  const move = (x, y) => {
    if (!grab) return false;
    if (!grab.armed) {
      if (Math.hypot(x - grab.x, y - grab.y) > 10) { // moved before the hold: a scroll
        clearTimeout(grab.timer);
        grab = null;
      }
      return false;
    }
    if (grab.cancelled) return true;
    const p = toLocal(x, y);
    if (offChart(p.x, p.y)) {
      grab.cancelled = true;
      opts.show(grab.node, grab.from, false); // snap back
      showDragBubble(x, y, "Cancelled");
      buzz();
      return true;
    }
    const value = Math.max(0, Math.min(100, Math.round(grab.from + ((grab.ly - p.y) * grab.k) / opts.unitsPerPct(grab.node))));
    if (value !== grab.value) {
      grab.value = value;
      redraw();
    }
    showDragBubble(x, y, opts.label(grab.node, grab.from, grab.value));
    return true;
  };
  const end = (keep) => {
    if (!grab) return;
    if (grab.timer) clearTimeout(grab.timer);
    const ended = grab;
    grab = null;
    if (frame) { cancelAnimationFrame(frame); frame = 0; }
    if (!ended.armed) return;
    if (ended.cancelled || !keep) {
      opts.show(ended.node, ended.from, false);
      setTimeout(hideDragBubble, ended.cancelled ? 600 : 0);
      return;
    }
    hideDragBubble();
    opts.show(ended.node, ended.value, false);
    opts.done(ended.node);
  };

  overlay.addEventListener("touchstart", (event) => {
    lastTouchMs = Date.now();
    if (event.touches.length !== 1) { // a second finger: pinch / scroll, not a drag
      end(false);
      if (expanded()) gestureStart(touchesLocal(event.touches));
      return;
    }
    gesture = null;
    const t = event.touches[0];
    if (!start(t.clientX, t.clientY) && expanded() && view.z > 1) gestureStart(touchesLocal(event.touches)); // pan
  }, { passive: true });
  overlay.addEventListener("touchmove", (event) => {
    if (gesture) {
      gestureMove(touchesLocal(event.touches));
      if (event.cancelable) event.preventDefault();
      return;
    }
    const touch = event.touches[0];
    const hadGrab = !!grab;
    if (move(touch.clientX, touch.clientY) && event.cancelable) event.preventDefault();
    // zoomed in: a swipe that began on a point (before the hold) pans instead
    if (hadGrab && !grab && expanded() && view.z > 1) gestureStart(touchesLocal(event.touches));
  }, { passive: false });
  overlay.addEventListener("touchend", (event) => {
    lastTouchMs = Date.now();
    if (gesture) { // one of two fingers lifted: carry on panning with the other
      gesture = null;
      if (event.touches.length === 1 && view.z > 1) gestureStart(touchesLocal(event.touches));
      return;
    }
    end(true);
  });
  overlay.addEventListener("touchcancel", () => { lastTouchMs = Date.now(); gesture = null; end(false); });

  // Mouse (desktop): same hold, then drag. Phones also send mouse events after a
  // touch - ignore those.
  overlay.addEventListener("mousedown", (event) => {
    if (event.button !== 0 || grab || Date.now() - lastTouchMs < 800) return;
    if (start(event.clientX, event.clientY)) event.preventDefault();
  });
  window.addEventListener("mousemove", (event) => { if (grab && Date.now() - lastTouchMs >= 800) move(event.clientX, event.clientY); });
  window.addEventListener("mouseup", () => { if (Date.now() - lastTouchMs >= 800) end(true); });
}

// Lock Map Surface: hold a grid point, slide up / down.
let tuneNodes = [];      // screen positions from the last drawTuneChart()
let tuneDragNode = null; // { r, c } while dragging - drawn bigger

function initTuneChartDrag() {
  const host = document.getElementById("tuneChart");
  if (!host) return;
  attachCurveDrag(host, {
    pick: (x, y, radius) => {
      let best = null;
      tuneNodes.forEach((n) => {
        const d = Math.hypot(n.x - x, n.y - y);
        if (d > radius) return;
        // closest wins; where two overlap (within 3 units) the one nearer the viewer wins
        if (!best || d < best.d - 3 || (Math.abs(d - best.d) <= 3 && n.depth < best.n.depth)) best = { n, d };
      });
      if (!best) return null;
      const { r, c } = best.n;
      return { r, c, value: currentLock[r][c], locked: !!currentPT[r][c] };
    },
    unitsPerPct: (node) => {
      const units = (tuneProject(node.c, node.r, 0).y - tuneProject(node.c, node.r, 100).y) / 100;
      return units > 0.05 ? units : 0.05;
    },
    show: (node, value, active) => {
      currentLock[node.r][node.c] = value;
      tuneDragNode = active ? node : null;
      drawTuneChart();
    },
    done: (node) => {
      const cell = document.querySelector(`#mapGrid .map-cell[throttle="${node.r}"][speed="${node.c}"]`);
      if (cell) paintLockCell(cell, node.r, node.c);
      updateUnsaved();
    },
    label: (node, from, to) => `${throttleHeader[node.r]}% / ${speedHeader[node.c]} km/h: ${from} → ${to}%`,
    lockedText: () => "PT cell - long-press it in the table to bring back its number",
  });
}

// Steering-angle lock scale curve: the five points evenly spaced across (each
// labelled with its angle), lock % up. The firmware blends in a straight line
// between neighbouring points, so straight lines here are exact - and the small
// angles, where most points sit, don't bunch up.
let steerNodes = [];
let steerDragIdx = -1;
let steerPlotH = 128;

function drawSteerChart() {
  const host = document.getElementById("steerChart");
  if (!host) return;
  const c = themeColors();
  const W = 340, H = 170, mL = 34, mR = 14, mT = 14, mB = 28;
  const plotW = W - mL - mR, plotH = H - mT - mB;
  steerPlotH = plotH;
  const lastIdx = Math.max(1, steeringHeader.length - 1);
  const xOf = (i) => mL + (i / lastIdx) * plotW;
  const yOf = (pct) => mT + (1 - Math.max(0, Math.min(100, pct)) / 100) * plotH;

  let svg = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="Steering-angle lock scale curve">`;
  [0, 50, 100].forEach((pct) => {
    const y = yOf(pct).toFixed(1);
    svg += `<line x1="${mL}" y1="${y}" x2="${W - mR}" y2="${y}" stroke="${c.line}" stroke-width="1"/>`;
    svg += `<text x="${mL - 6}" y="${(yOf(pct) + 3).toFixed(1)}" text-anchor="end" font-size="9" fill="${c.muted}">${pct}%</text>`;
  });

  const pts = steeringScale.map((pct, i) => `${xOf(i).toFixed(1)},${yOf(pct).toFixed(1)}`);
  if (pts.length) {
    const floorY = yOf(0).toFixed(1);
    svg += `<polygon points="${xOf(0).toFixed(1)},${floorY} ${pts.join(" ")} ${xOf(pts.length - 1).toFixed(1)},${floorY}" fill="${c.accent}" fill-opacity="0.10"/>`;
    svg += `<polyline points="${pts.join(" ")}" fill="none" stroke="${c.accent}" stroke-width="2" stroke-linejoin="round"/>`;
  }

  steerNodes = [];
  steeringHeader.forEach((angle, i) => {
    const x = xOf(i);
    const y = yOf(steeringScale[i]);
    steerNodes.push({ i, x, y });
    const active = i === steerDragIdx;
    svg += `<circle cx="${x.toFixed(1)}" cy="${y.toFixed(1)}" r="${active ? 7 : 4.5}" fill="${active ? c.accent : c.panel}" stroke="${c.accent}" stroke-width="2"/>`;
    svg += `<text x="${x.toFixed(1)}" y="${H - 10}" text-anchor="middle" font-size="9" fill="${c.muted}">${angle}°</text>`;
    if (active) svg += `<text x="${x.toFixed(1)}" y="${(y - 12).toFixed(1)}" text-anchor="middle" font-size="11" font-weight="700" fill="${c.text}">${steeringScale[i]}%</text>`;
  });
  svg += `</svg>`;
  chartLayer(host).innerHTML = svg;
}

function initSteerChartDrag() {
  const host = document.getElementById("steerChart");
  if (!host) return;
  drawSteerChart();
  attachCurveDrag(host, {
    pick: (x, y, radius) => {
      let best = null;
      steerNodes.forEach((n) => {
        const d = Math.hypot(n.x - x, n.y - y);
        if (d <= radius && (!best || d < best.d)) best = { n, d };
      });
      return best ? { i: best.n.i, value: steeringScale[best.n.i], locked: false } : null;
    },
    unitsPerPct: () => steerPlotH / 100,
    show: (node, value, active) => {
      steeringScale[node.i] = value;
      steerDragIdx = active ? node.i : -1;
      const input = document.querySelector(`.steering-scale-input[data-idx="${node.i}"]`);
      if (input) input.value = value; // the table follows the curve
      drawSteerChart();
    },
    done: () => updateUnsaved(),
    label: (node, from, to) => `${steeringHeader[node.i]}°: ${from} → ${to}%`,
    lockedText: () => "",
  });
}

// initialise Learn Haldex UI
function initLearn() {
  let learnPollInterval = null;

  const statusText    = document.getElementById("learnStatusText");
  const progressWrap  = document.getElementById("learnProgressWrap");
  const progressFill  = document.getElementById("learnProgressFill");
  const progressLabel = document.getElementById("learnProgressLabel");
  const learnTrack    = document.getElementById("learnTrack");
  const learnCFFill   = document.getElementById("learnCFFill");
  const learnEngFill  = document.getElementById("learnEngFill");
  const learnCFValue  = document.getElementById("learnCFValue");
  const learnEngValue = document.getElementById("learnEngValue");
  const btnStart      = document.getElementById("learnStart");
  const btnCancel     = document.getElementById("learnCancel");
  const btnClear      = document.getElementById("learnClear");

  function setProgress(pct) {
    progressFill.style.width = pct + "%";
    progressLabel.textContent = pct + "%";
  }

  function setTracking(cf, eng) {
    learnCFFill.style.width   = cf  + "%";
    learnEngFill.style.width  = eng + "%";
    learnCFValue.textContent  = cf;
    learnEngValue.textContent = eng;
  }

  function startPolling() {
    btnStart.style.display     = "none";
    btnCancel.style.display    = "";
    progressWrap.style.display = "";
    learnTrack.style.display   = "";
    setProgress(0);
    setTracking(0, 0);
    learnPollInterval = setInterval(pollStatus, 100);
  }

  function stopPolling() {
    clearInterval(learnPollInterval);
    learnPollInterval          = null;
    btnStart.style.display     = "";
    btnCancel.style.display    = "none";
    progressWrap.style.display = "none";
    learnTrack.style.display   = "none";
  }

  async function pollStatus() {
    const data = await fetchJson("/api/learn/status");
    if (!data) return;

    const pct = Math.min(100, Math.round(data.progress));
    setProgress(pct);
    setTracking(data.currentCF ?? 0, data.currentEng ?? 0);

    if (!data.active) {
      stopPolling();
      if (data.progress === 102) {
        // V11.00.5: CAN was fine (the tick) - the clutch just never engaged during the sweep
        statusText.textContent = "Learn finished, but the Haldex never reported any engagement - check it locks in 50:50 (no fault / limp, no missing frames), then run Learn again";
        statusText.style.color = "var(--danger)";
      } else if (data.tableValid) {
        statusText.textContent = "Learn complete \u2713 - calibration table active";
        statusText.style.color = "var(--success)";
        renderLearnChart(data.table);
      } else {
        statusText.textContent = "Learn cancelled or failed";
        statusText.style.color = "var(--warning)";
      }
    }
  }

  btnStart.addEventListener("click", async () => {
    statusText.textContent = "Learning\u2026";
    statusText.style.color = "var(--text-dim)";
    const resp = await fetchJson("/api/learn/start", { method: "POST" });
    if (!resp || !resp.ok) {
      statusText.textContent = resp && resp.error ? resp.error : "Failed to start learn";
      statusText.style.color = "var(--danger)";
      return;
    }
    startPolling();
  });

  btnCancel.addEventListener("click", async () => {
    await fetchJson("/api/learn/cancel", { method: "POST" });
    stopPolling();
    statusText.textContent = "Learn cancelled";
    statusText.style.color = "var(--warning)";
  });

  btnClear.addEventListener("click", async () => {
    await fetchJson("/api/learn/clear", { method: "POST" });
    statusText.textContent = "Learn data cleared - static factor active";
    statusText.style.color = "var(--text-dim)";
  });

  // check initial state on page load
  fetchJson("/api/learn/status").then((data) => {
    if (!data) return;
    if (data.active) {
      statusText.textContent = "Learning\u2026";
      statusText.style.color = "var(--text-dim)";
      startPolling();
    } else if (data.tableValid) {
      statusText.textContent = "Learn complete \u2713 - calibration table active";
      statusText.style.color = "var(--success)";
      renderLearnChart(data.table);
    } else {
      statusText.textContent = "No learn data - static factor active";
      statusText.style.color = "var(--text-dim)";
    }
  });
}

// ---- Long Learn (Settings > Long Learn) -----------------------------------
// Drives /api/longlearn/*: polls status while a run is active, renders the
// tracker + per-block verdicts, keeps the chassis notes on the unit, and
// exports a plain-text report. V11.00.7: "ours" = our whole standalone frame,
// "the car's" = the car's own frame passed through (or none if it doesn't send it).
const LL_PHASE_NAMES = ["Idle", "All ours (the bench bus)", "All ours - retry (0CQ: Fix Hunting / torque ceiling)", "Swapping blocks to the car's frame",
                        "Confirmation sweep", "Complete", "Cancelled", "Failed", "Unknown car IDs"];
const LL_SWEEP_KIND = ["all ours", "all ours (quick read)", "block", "confirmation", "all ours (retry)", "unknown IDs"];
const LL_FAIL = ["", "no Haldex feedback with every frame ours",
                 "with every frame ours (the bench bus) the unit did not reach a smooth full lock, even on the retry - so it isn't a missing frame: check the unit, wiring and hydraulics",
                 "the all-ours held read at 100 % was below full lock - not stable enough to judge the swaps",
                 "the car moved - Long Learn only runs with the car stopped"];
const LL_UNLISTED = ["not reached", "none seen", "no effect", "found", "together only"];
const LLST = { BRAKE_CAN: 1, HANDBRAKE_CAN: 2, ABS_CAN: 4, BRAKE_WIRE: 8, HANDBRAKE_WIRE: 16, CHASSIS: 128 };

// The 100 % read of the swap test for a block (or null)
function llSwapRead(data, bit) {
  const sw = (data.sweeps || []).find((x) => x.kind === 2 && x.bit === bit);
  return sw && Array.isArray(sw.pts) ? sw.pts[sw.pts.length - 1] : null;
}

// [text, css class] for a block
function llVerdict(data, b) {
  const read = llSwapRead(data, b.bit);
  const at = read === null ? "" : ` (${read}% with the car's)`;
  switch (b.result) {
    case 1: return ["core - ours", "core"];
    case 2: return [b.carSent === false ? `KEEP OURS - car doesn't send it${at}` : `KEEP OURS - car's frame cuts the lock${at}`, "needed"];
    case 3: return [b.carSent === false ? "car doesn't send it - not needed, off" : `car's frame OK${at}`, "removed"];
    default: return [b.core ? "core" : (data.phase === 0 ? (b.enabled ? "ours" : "car's") : "queued"), b.core ? "core" : ""];
  }
}

function llStateText(st) {
  if (!st) return "--";
  if (!(st.flags & LLST.CHASSIS)) return "no car CAN (bench)";
  const on = [];
  if (st.flags & LLST.BRAKE_CAN) on.push("brake");
  if (st.flags & LLST.HANDBRAKE_CAN) on.push("handbrake");
  if (st.flags & LLST.ABS_CAN) on.push("ABS braking");
  if (st.flags & LLST.BRAKE_WIRE) on.push("brake (wire)");
  if (st.flags & LLST.HANDBRAKE_WIRE) on.push("handbrake (wire)");
  return `${on.length ? on.join(", ") + " ON" : "brake / handbrake off"} · ${st.speed} km/h · ${st.rpm} rpm`;
}

function llUnlistedText(data) {
  const r = data.unlistedResult || 0, n = data.unlistedSeen || 0;
  const more = data.unlistedOverflow ? "+" : "";
  if (r === 0) return "--";
  if (r === 1) return "none seen";
  if (r === 2) return `${n}${more} seen - all through together: still full lock, nothing missing`;
  if (r === 3) return `${(data.unlistedHits || []).map((h) => h.id).join(", ")} cut the lock - held back from the Haldex`;
  return `${n}${more} seen - together they cut the lock, but no single one does (not narrowed down)`;
}

function llScoreText(sc) {
  if (!sc) return "--";
  const eng = sc.engageCF > 100 ? "never engaged" : `engage @CF${sc.engageCF} → ${sc.engageJump}%`;
  return `${sc.smooth ? "smooth" : "NOT smooth"} · reach ${sc.reach}% · max step ${sc.maxStep}% · ${eng}`;
}

function llFmtElapsed(sec) {
  sec = Math.max(0, Math.floor(sec || 0));
  const m = Math.floor(sec / 60), s = sec % 60;
  return `${m}m ${String(s).padStart(2, "0")}s`;
}

function initLongLearn() {
  const statusText   = document.getElementById("longLearnStatusText");
  const progressWrap = document.getElementById("longLearnProgressWrap");
  const progressFill = document.getElementById("longLearnProgressFill");
  const progressLbl  = document.getElementById("longLearnProgressLabel");
  const tracker      = document.getElementById("longLearnTracker");
  const results      = document.getElementById("longLearnResults");
  const btnStart     = document.getElementById("longLearnStart");
  const btnCancel    = document.getElementById("longLearnCancel");
  const btnClearHeld = document.getElementById("longLearnClearHeld");
  const btnExport    = document.getElementById("longLearnExport");
  const testAll      = document.getElementById("longLearnTestAll");
  const notes        = document.getElementById("longLearnNotes");
  if (!statusText || !btnStart) return;

  let pollTimer = null;

  function setText(id, v) { const e = document.getElementById(id); if (e) e.textContent = v; }

  function renderBlocks(data) {
    if (!results) return;
    const blocks = Array.isArray(data.blocks) ? data.blocks : [];
    results.innerHTML = "";
    blocks.forEach((b) => {
      const row = document.createElement("div");
      row.className = "ll-block";
      const name = document.createElement("span");
      name.className = "ll-block-name" + (b.enabled ? "" : " off");
      name.textContent = b.name;
      const tag = document.createElement("span");
      let [txt, cls] = llVerdict(data, b);
      if (data.active && data.currentBit === b.bit) { cls = "testing"; txt = "car's frame now…"; }
      tag.className = "ll-tag " + cls;
      tag.textContent = txt;
      row.appendChild(name);
      row.appendChild(tag);
      results.appendChild(row);
    });
  }

  function render(data) {
    const running = !!data.active;
    const done = !running && data.phase >= 5 && data.phase !== 8;
    btnStart.style.display  = running ? "none" : "";
    btnCancel.style.display = running ? "" : "none";
    if (btnClearHeld) btnClearHeld.style.display = !running && (data.heldBack || []).length ? "" : "none";
    if (testAll) testAll.disabled = running;

    progressWrap.style.display = running ? "" : "none";
    tracker.style.display = running || done ? "" : "none";

    const total = data.sweepTotal || 0, idx = data.sweepIdx || 0;
    progressFill.style.width = (total ? Math.min(100, Math.round((idx / total) * 100)) : 0) + "%";
    progressLbl.textContent = `${idx}/${total}`;

    setText("llPhase", LL_PHASE_NAMES[data.phase] || "--");
    setText("llSweep", total ? `${Math.min(idx + (running ? 1 : 0), total)} of ~${total}` : "--");
    let testing = "--";
    if (running && data.currentBit >= 0 && Array.isArray(data.blocks)) {
      const b = data.blocks.find((x) => x.bit === data.currentBit);
      testing = `${b ? b.name : "bit " + data.currentBit}: the car's frame`;
    } else if (running && (data.phase === 1 || data.phase === 2)) {
      testing = "every frame ours, every car ID held back";
    } else if (running && data.phase === 8) {
      testing = "letting the car's unknown IDs through";
    } else if (running && data.phase === 4) {
      testing = "final set";
    }
    setText("llTesting", testing);
    setText("llBaseline", llScoreText(data.baseline));
    const isGen5 = data.generation === 50 || data.generation === 52;
    setText("llFix", isGen5 ? `${data.fixHunting ? "on" : "off"}${data.fixHuntingSet ? " (turned on by the retry, kept)" : ""}, ceiling ${data.bpkNow} Nm` +
      (data.bpkAdjusted ? ` (was ${data.bpkStart} Nm)` : "") : "n/a (0CQ only)");
    setText("llCarState", llStateText(data.startState));
    setText("llUnlisted", llUnlistedText(data));
    setText("llElapsed", llFmtElapsed(data.elapsedS));

    const cf = data.cf ?? 0, eng = data.eng ?? 0;
    const cfFill = document.getElementById("llCFFill"), engFill = document.getElementById("llEngFill");
    if (cfFill) cfFill.style.width = cf + "%";
    if (engFill) engFill.style.width = eng + "%";
    setText("llCFValue", running ? cf + "%" : "--");
    setText("llEngValue", running ? eng + "%" : "--");

    if (running) {
      statusText.textContent = `Long Learn running — ${LL_PHASE_NAMES[data.phase] || ""}`;
      statusText.style.color = "var(--text-dim)";
    } else if (data.phase === 5) {
      const kept = (data.blocks || []).filter((b) => b.result === 2).map((b) => b.name);
      const parts = [kept.length ? `kept ours: ${kept.join(", ")}` : "no extra block needed (every non-core block's car frame is fine)"];
      if (data.unlistedResult === 3) parts.push(llUnlistedText(data));
      if (data.interaction) parts.push("BUT the final set together did not reach full lock, so every block was left ours");
      statusText.textContent = `Long Learn complete ✓ — ${parts.join("; ")}. Final: ${llScoreText(data.final)}`;
      statusText.style.color = data.final && data.final.smooth && !data.interaction ? "var(--success)" : "var(--warning)";
    } else if (data.phase === 6) {
      statusText.textContent = "Long Learn cancelled — previous blocks, Fix Hunting, torque ceiling, held-back IDs and learn table restored";
      statusText.style.color = "var(--warning)";
    } else if (data.phase === 7) {
      statusText.textContent = `Long Learn stopped — ${LL_FAIL[data.failReason] || "read failed"}. Previous settings restored`;
      statusText.style.color = "var(--danger)";
    } else {
      statusText.textContent = (data.heldBack || []).length ? `Not run yet — held back from the Haldex: ${data.heldBack.join(", ")}` : "Not run yet";
      statusText.style.color = "var(--text-dim)";
    }
    renderBlocks(data);
  }

  async function poll() {
    const data = await fetchJson("/api/longlearn/status");
    if (!data) return;
    const wasRunning = pollTimer !== null;
    render(data);
    if (!data.active && wasRunning) {
      clearInterval(pollTimer);
      pollTimer = null;
      // The run changed the mask / Fix Hunting / learn table - refresh dependents.
      refreshFrameBlocks();
      fetchJson("/api/learn/status").then((ls) => { if (ls && ls.tableValid) renderLearnChart(ls.table); });
    }
  }

  function startPolling() {
    if (pollTimer) return;
    pollTimer = setInterval(poll, 1000);
    poll();
  }

  btnStart.addEventListener("click", async () => {
    statusText.textContent = "Starting Long Learn…";
    statusText.style.color = "var(--text-dim)";
    const resp = await fetchJson("/api/longlearn/start", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ testAll: !!(testAll && testAll.checked) }),
    });
    if (!resp || !resp.ok) {
      statusText.textContent = resp && resp.error ? resp.error : "Failed to start Long Learn";
      statusText.style.color = "var(--danger)";
      return;
    }
    startPolling();
  });

  btnCancel.addEventListener("click", async () => {
    await fetchJson("/api/longlearn/cancel", { method: "POST" });
    statusText.textContent = "Cancelling…";
    statusText.style.color = "var(--warning)";
  });

  if (btnClearHeld) {
    btnClearHeld.addEventListener("click", async () => {
      const resp = await fetchJson("/api/longlearn/clearheld", { method: "POST" });
      if (resp && resp.ok) showNotification("Every car ID goes through to the Haldex again", "success");
      poll();
    });
  }

  if (notes) {
    notes.addEventListener("change", () => saveSetting("longLearnNotes", notes.value.slice(0, 200)));
  }

  if (btnExport) {
    btnExport.addEventListener("click", async () => {
      const [settings, ll, learn] = await Promise.all([
        fetchJson("/api/settings"), fetchJson("/api/longlearn/status"), fetchJson("/api/learn/status"),
      ]);
      if (!settings || !ll) { showNotification("Could not read data for export", "error"); return; }
      const txt = buildLongLearnReport(settings, ll, learn, notes ? notes.value : "");
      const gen = longLearnReportGen(settings, ll);
      const stamp = new Date().toISOString().slice(0, 19).replace(/[:T]/g, "-");
      const blob = new Blob([txt], { type: "text/plain" });
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = `openhaldex-longlearn-gen${gen}-${stamp}.txt`;
      document.body.appendChild(a);
      a.click();
      setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
    });
  }

  // initial state (and resume polling if a run is already in progress)
  fetchJson("/api/longlearn/status").then((data) => {
    if (!data) return;
    render(data);
    if (data.active) startPolling();
  });
}

// Vehicle Geometry card (V11.00.14): the figures and which car this
// generation's defaults are. Older firmware sent no vehicleDefaults.
function showVehicleGeometry(data) {
  [["slipWheelbaseMm", 2505], ["slipTrackFrontMm", 1572],
    ["slipTrackRearMm", 1543], ["slipSteeringRatio", 15.0]].forEach(([id, def]) => {
    const el = document.getElementById(id);
    const v = data[id] !== undefined ? Number(data[id]) : def;
    if (el) el.value = id === "slipSteeringRatio" ? Math.round(v * 10) / 10 : v; // a float 15.6 arrives as 15.6000003
  });
  const car = document.getElementById("vehicleDefaultsCar");
  if (car) car.textContent = data.vehicleDefaults && data.vehicleDefaults.car ? data.vehicleDefaults.car : "Audi TT Mk3";
  const btn = document.getElementById("vehicleDefaultsBtn");
  if (btn) btn.hidden = !data.vehicleDefaults; // the firmware can't do it before V11.00.14
}

// The generation a Long Learn run used (0 = no run yet: the current one).
function longLearnReportGen(settings, ll) {
  return ll && ll.generation ? ll.generation : settings.haldexGeneration;
}

// Plain-text report: car notes, the car's state, all ours, every block's
// verdict with the car's bytes vs ours, the unknown car IDs, the read log and
// the stored learn table.
function buildLongLearnReport(settings, ll, learn, notesText) {
  // the generation the run used (the blocks below are that generation's), not
  // whatever is selected now
  const runGen = longLearnReportGen(settings, ll);
  const genOpt = document.querySelector(`#haldexGeneration option[value="${runGen}"]`);
  const genName = genOpt ? genOpt.textContent : String(runGen);
  const pad = (v, n) => String(v).padEnd(n);
  const onOff = (v) => (v ? "on" : "off");
  const L = [];
  L.push("OpenHaldex-C6 Long Learn Report");
  L.push("=".repeat(60));
  L.push(`Firmware:   ${settings.FW_VERSION || "--"}`);
  L.push(`Board:      V${settings.boardVersion || "1.0"}`);
  L.push(`Exported:   ${new Date().toISOString()}`);
  L.push(`Generation: ${runGen} (${genName})` +
    (runGen !== settings.haldexGeneration ? ` - now set to ${settings.haldexGeneration}` : ""));
  L.push(`Run in:     ${ll.runStandalone ? "Standalone" : "Normal (car connected)"}`);
  L.push("");
  L.push("Chassis / car notes:");
  L.push("  " + ((notesText || "").trim() || "(none entered)").replace(/\n/g, "\n  "));
  L.push("");
  L.push("The car when the run started:");
  L.push(`  ${llStateText(ll.startState)}`);
  L.push(`  Follow Brake ${onOff(ll.followBrake)}, Follow Handbrake ${onOff(ll.followHandbrake)}, Follow ABS ${onOff(ll.followABS)}`);
  L.push(`  Fix Hunting ${onOff(ll.fixHunting)}${ll.fixHuntingSet ? " (turned on by the retry and kept)" : ""}, torque ceiling ${ll.bpkNow} Nm` +
         (ll.bpkAdjusted ? ` (was ${ll.bpkStart} Nm - raised by the retry and kept)` : ""));
  L.push("");
  L.push(`Long Learn: ${LL_PHASE_NAMES[ll.phase] || "--"}` +
         (ll.phase >= 5 && ll.phase !== 8 ? `  (${ll.sweepIdx} reads, ${llFmtElapsed(ll.elapsedS)}, test core blocks ${onOff(ll.testAll)})` : ""));
  if (ll.phase === 7) L.push(`  STOPPED: ${LL_FAIL[ll.failReason] || "read failed"}`);
  if (ll.baseline) L.push(`  1. All ours (bench bus):  ${llScoreText(ll.baseline)}`);
  if (Array.isArray(ll.refPts) && ll.refPts.some((v) => v > 0))
    L.push(`  2. All ours, quick read: ${ll.refPts.map((v, k) => `@${(ll.ptCF || [])[k]} ${v}%`).join("  ")}`);
  L.push(`  Full lock = ${ll.reachMin || 90} % or more at CF 100`);
  L.push("");
  L.push(`3. Blocks - each swapped to the car's frame on its own (mask ${ll.mask || "--"}, [x] = ours now):`);
  (ll.blocks || []).forEach((b) => {
    const [txt] = llVerdict(ll, b);
    L.push(`  [${b.enabled ? "x" : " "}] ${pad(b.name, 30)} bit ${pad(b.bit, 3)} ${pad(b.core ? "core" : "", 5)} ${txt}`);
    if (b.result === 2 || (b.result === 3 && b.carSent)) {
      if (b.carSent) L.push(`        car's:  ${b.car || "--"}`);
      L.push(`        ours:   ${b.ours || "--"}`);
      if (b.state) L.push(`        car:    ${llStateText(b.state)}`);
    }
  });
  L.push("");
  L.push(`4. Car IDs we have no block for: ${llUnlistedText(ll)}`);
  (ll.unlistedHits || []).forEach((h) => L.push(`  ${h.id}${h.car ? "  car's: " + h.car : ""}`));
  if (Array.isArray(ll.unlistedIds) && ll.unlistedIds.length) L.push(`  seen: ${ll.unlistedIds.join(" ")}${ll.unlistedOverflow ? " (+ more)" : ""}`);
  if (Array.isArray(ll.heldBack) && ll.heldBack.length) L.push(`  held back from the Haldex now: ${ll.heldBack.join(", ")}`);
  L.push("");
  if (ll.final) L.push(`5. Confirmation (final set): ${llScoreText(ll.final)}`);
  if (ll.interaction) L.push("  INTERACTION: the final set together did not reach full lock - every block left ours, all-ours table stored");
  L.push("");
  if (Array.isArray(ll.sweeps) && ll.sweeps.length) {
    L.push("Read log:");
    ll.sweeps.forEach((sw, i) => {
      let what = LL_SWEEP_KIND[sw.kind] || "?";
      if (sw.kind === 2) {
        const b = (ll.blocks || []).find((x) => x.bit === sw.bit);
        what = `car's ${b ? b.name : "bit " + sw.bit}`;
      } else if (sw.kind === 5) {
        what = `${sw.bit} unknown ID${sw.bit === 1 ? "" : "s"} through`;
      } else if (sw.kind === 4 && sw.bit === 254) {
        what = `ceiling ${sw.bpk} Nm, held at 100 %`;
      }
      if (sw.fixHunting) what += ` [FH ${sw.bpk} Nm]`;
      const pts = Array.isArray(sw.pts) ? sw.pts : null;
      const body = pts
        ? pts.map((v, k) => `@${(ll.ptCF || [])[k]} ${pad(v === 255 ? "--" : v, 4)}`).join("")
        : `reach ${pad(sw.reach, 4)} step ${pad(sw.maxStep, 3)} engage@${pad(sw.engageCF > 100 ? "--" : sw.engageCF, 3)}->${pad(sw.engageJump, 3)}`;
      let verdict = "";
      if (sw.kind === 2) verdict = sw.verdict === 2 ? "KEEP OURS" : "car's OK";
      else if (sw.kind === 5) verdict = sw.verdict ? "full lock" : "CUT";
      else if (sw.kind === 4 && sw.bit === 254) verdict = sw.verdict ? "full lock" : "short";
      else if (sw.kind !== 1) verdict = sw.verdict ? "smooth" : "NOT smooth";
      L.push(`  #${pad(i + 1, 3)} ${pad(what, 34)} ${body}${verdict ? " => " + verdict : ""}`);
    });
    L.push("");
  }
  if (learn && learn.tableValid && Array.isArray(learn.table)) {
    L.push("Stored learn table (CF% -> engagement%):");
    for (let i = 0; i < learn.table.length; i += 10) {
      L.push("  " + learn.table.slice(i, i + 10).map((v, j) => `${pad(i + j, 3)}:${pad(v, 3)}`).join(" "));
    }
  } else {
    L.push("Stored learn table: none (static factor active)");
  }
  L.push("");
  return L.join("\n");
}

// initialise WiFi SSID section
function initWifiSsid() {
  const input    = document.getElementById("wifiSsidInput");
  const status   = document.getElementById("wifiSsidStatus");
  const btnSave  = document.getElementById("wifiSsidSave");
  const btnReset = document.getElementById("wifiSsidReset");
  if (!input || !status || !btnSave || !btnReset) return;

  let defaultSsid = "OpenHaldex-C6";

  function renderStatus(ssid) {
    if (!ssid) {
      status.textContent = "--";
      status.style.color = "var(--text-dim)";
      return;
    }
    if (ssid === defaultSsid) {
      status.textContent = "Default SSID: " + ssid;
      status.style.color = "var(--text-dim)";
    } else {
      status.textContent = "\u2713 Custom SSID: " + ssid;
      status.style.color = "var(--success)";
    }
  }

  // load current SSID
  fetchJson("/api/wifi/ssid").then((data) => {
    if (!data) return;
    if (data.default) defaultSsid = data.default;
    if (data.ssid) {
      input.value = data.ssid;
      input.placeholder = data.ssid;
      renderStatus(data.ssid);
    }
  });

  // save SSID
  btnSave.addEventListener("click", async () => {
    const ssid = input.value.trim();
    if (ssid.length < 1) {
      showNotification("SSID cannot be empty", "error");
      return;
    }
    if (ssid.length > 32) {
      showNotification("SSID too long (max 32)", "error");
      return;
    }
    if (!/^[\x20-\x7E]+$/.test(ssid)) {
      showNotification("SSID must be printable ASCII", "error");
      return;
    }
    const resp = await fetchJson("/api/wifi/ssid", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ssid: ssid }),
    });
    if (!resp) { showNotification("Failed to reach device", "error"); return; }
    if (!resp.ok) {
      showNotification(resp.error || "Failed to save SSID", "error");
      return;
    }
    status.textContent = "AP restarting as \"" + resp.ssid + "\"\u2026";
    status.style.color = "var(--success)";
    showNotification("WiFi SSID saved - reconnect to AP");
  });

  // reset to factory SSID
  btnReset.addEventListener("click", async () => {
    const resp = await fetchJson("/api/wifi/ssid/reset", { method: "POST" });
    if (!resp || !resp.ok) { showNotification("Reset failed", "error"); return; }
    input.value = resp.ssid || defaultSsid;
    status.textContent = "AP restarting as \"" + (resp.ssid || defaultSsid) + "\"\u2026";
    status.style.color = "var(--text-dim)";
    showNotification("WiFi SSID reset to default - reconnect to AP");
  });
}

// Pairing line on the Bluetooth card: the code is only asked from the second phone on.
let blePasskeyCache = null;
function renderBlePairing(codeRequired) {
  const el = document.getElementById("blePairing");
  if (!el) return;
  el.textContent = codeRequired
    ? `Pairing code for another phone: ${blePasskeyCache ?? "--"}`
    : "No phone paired yet - the first phone pairs without a code.";
}

// initialise Bluetooth (DashCAN app) section
function initBle() {
  const btnForget = document.getElementById("bleForget");

  btnForget.addEventListener("click", async () => {
    const resp = await fetchJson("/api/ble/forget", { method: "POST" });
    if (!resp) {
      showNotification("No response from the controller", "error");
      return;
    }
    if (!resp.ok) {
      showNotification("Bluetooth is off - nothing to forget", "error");
      return;
    }
    showNotification("Paired phones forgotten, new pairing code - the next phone pairs without it");
    // Refresh only the pairing line. V11.00.8: this called initStoredSettings(), which
    // ends in initApp() and added every listener / timer a second time.
    const d = await fetchJson("/api/settings");
    if (d) {
      blePasskeyCache = d.blePasskey;
      renderBlePairing(d.bleCodeRequired);
    }
  });
}

// initialise WiFi password section
function initWifi() {
  const input   = document.getElementById("wifiPasswordInput");
  const toggle  = document.getElementById("wifiPasswordToggle");
  const status  = document.getElementById("wifiPasswordStatus");
  const btnSave = document.getElementById("wifiPasswordSave");
  const btnReset= document.getElementById("wifiPasswordReset");

  // show / hide password toggle
  toggle.addEventListener("click", () => {
    const isHidden = input.type === "password";
    input.type = isHidden ? "text" : "password";
    toggle.textContent = isHidden ? "\uD83D\uDE48" : "\uD83D\uDC41";
  });

  // load current status (just whether a password is set; never reveal the value)
  fetchJson("/api/wifi").then((data) => {
    if (!data) return;
    if (data.passwordSet) {
      status.textContent = "\u2713 Password set - AP is secured";
      status.style.color = "var(--success)";
    } else {
      status.textContent = "No password - AP is open";
      status.style.color = "var(--text-dim)";
    }
  });

  // save password
  btnSave.addEventListener("click", async () => {
    const pwd = input.value.trim();
    const resp = await fetchJson("/api/wifi", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ password: pwd }),
    });
    if (!resp) { showNotification("Failed to reach device", "error"); return; }
    if (!resp.ok) {
      showNotification(resp.error || "Failed to save password", "error");
      return;
    }
    input.value = "";
    if (resp.passwordSet) {
      status.textContent = "\u2713 Password set - AP restarting\u2026";
      status.style.color = "var(--success)";
      showNotification("WiFi password saved - reconnect to AP");
    } else {
      status.textContent = "No password - AP restarting as open\u2026";
      status.style.color = "var(--text-dim)";
      showNotification("WiFi password cleared");
    }
  });

  // reset to open network
  btnReset.addEventListener("click", async () => {
    const resp = await fetchJson("/api/wifi/reset", { method: "POST" });
    if (!resp || !resp.ok) { showNotification("Reset failed", "error"); return; }
    input.value = "";
    status.textContent = "No password - AP restarting as open\u2026";
    status.style.color = "var(--text-dim)";
    showNotification("WiFi reset to open network - reconnect to AP");
  });
}

// ---------------------------------------------------------------------------
// Check for Updates (guided OTA)
// The page - not the controller - fetches the release list and the .bin files
// from GitHub, then pushes each image through the same safety-gated /ota
// endpoints as a manual upload. The device validates each image itself
// (esp_ota_end for firmware, a mount for the filesystem) - no hash gate.
//
// Where the internet comes from: the intended route is bridge mode - the
// controller joins the home router (Home WiFi card, duplicated on this tab)
// and the phone sits on that same network, so it keeps its normal internet
// and can still reach the controller by LAN address. On the bare OpenHaldex
// AP most phones drop mobile data (the AP hands out no gateway, and Android
// only keeps cellular for internet until the user "accepts" the no-internet
// network), so that route is best-effort. Either way, every check starts by
// pinging the controller: there's no point fetching from GitHub if the
// device has gone to sleep or the phone has wandered off its network.
//
// Two sources are merged:
//   1. Releases/releases.json - the index tools/make_release.py writes: notes,
//      date, channel, ota flag per release.
//   2. The Releases/ folder listing from the GitHub API - so a V<x.y.z> folder
//      that has just been dropped in shows up even before the index is
//      regenerated (no notes).
// Two mirrors are tried for the index and the images. raw.githubusercontent
// is the source of truth; jsDelivr serves the same repo and gets through on
// networks that block or mangle raw.githubusercontent. Whichever answers
// first is used for the .bin downloads too.
// ---------------------------------------------------------------------------
// Release sources. The official Forbes Automotive releases are always listed.
// A fork that publishes its own releases sets UPD_FORK to its repo: the OTA tab
// then shows a "Release source" choice, and picking the official source lists
// the official releases as a way back to the official firmware. With UPD_FORK
// left null (as here) there is a single source and the selector stays hidden,
// so nothing changes on screen. The choice is kept in this browser only.
const UPD_OFFICIAL = { repo: "Forbes-Automotive/OpenHaldex-C6", label: "Forbes Automotive (official)" };
// e.g. { repo: "someone/OpenHaldex-C6", label: "someone's fork", site: "someone.github.io/OpenHaldex-C6" }
const UPD_FORK = null;
const UPD_SOURCE_KEY = "otaUpdateSource";
let updSource = UPD_FORK ? "fork" : "official";
const UPD_BRANCH = "main";
function updRepo() { return (updSource === "fork" && UPD_FORK ? UPD_FORK : UPD_OFFICIAL).repo; }
// True only on a fork build with the official source picked: installing from
// there switches back to the official firmware rather than updating the fork.
function updSwitchingToOfficial() { return !!UPD_FORK && updSource === "official"; }
function updMirrors() {
  return [
    { name: "GitHub", base: "https://raw.githubusercontent.com/" + updRepo() + "/" + UPD_BRANCH + "/Releases/" },
    { name: "jsDelivr", base: "https://cdn.jsdelivr.net/gh/" + updRepo() + "@" + UPD_BRANCH + "/Releases/" },
  ];
}
function updDirApi() { return "https://api.github.com/repos/" + updRepo() + "/contents/Releases?ref=" + UPD_BRANCH; }
// Update channel. Everything is published on one branch - main is the live
// development branch and Releases/ holds the stable-ish cut - so the channel
// changes which builds are *offered*, not where they are fetched from.
//   stable - only a higher version number than the one installed (as before)
//   latest - also the newest release itself, because its .bin files get
//            rebuilt in place when a fix lands before the next version is cut
const UPD_CHANNEL_KEY = "otaUpdateChannel";
let updChannel = "stable";
const UPD_FOLDER_RE = /^V(\d+(?:\.\d+)*)$/i;
// Mirror that last answered - the .bin downloads follow the index.
let UPD_RELEASES_BASE = updMirrors()[0].base;

// This build's partition sizes (src/partitions_4mb.csv). A partition table
// can't change over the air, so a release whose images are bigger than these
// needs a USB flash and is not offered here - e.g. 9.00.0 and older, whose
// 0xB0000 web UI image won't fit the 0x70000 space since 9.00.5 (V10.00.2,
// from PR #54). Uses the sizes in releases.json.
const UPD_APP_SLOT_BYTES = 0x1C0000;
const UPD_FS_PART_BYTES = 0x70000;
function updFitsThisLayout(release) {
  if (release.firmware.size > UPD_APP_SLOT_BYTES) {
    return false; // firmware too big for the app slot
  }
  if (release.filesystem.size > UPD_FS_PART_BYTES) {
    return false; // web UI image too big for the LittleFS space
  }
  return true;
}

// numeric compare of "x.yy.z" strings: >0 if a newer than b
function updCompareVersions(a, b) {
  const pa = String(a || "").split(".").map((n) => parseInt(n, 10) || 0);
  const pb = String(b || "").split(".").map((n) => parseInt(n, 10) || 0);
  for (let i = 0; i < Math.max(pa.length, pb.length); i++) {
    const d = (pa[i] || 0) - (pb[i] || 0);
    if (d) return d;
  }
  return 0;
}

// fetch() with a timeout - a phone that has silently lost its route can
// otherwise hang for a minute before the browser gives up.
function updFetch(url, ms, opts) {
  const ctrl = typeof AbortController === "function" ? new AbortController() : null;
  const t = ctrl ? setTimeout(() => ctrl.abort(), ms) : null;
  const o = Object.assign({ cache: "no-store" }, opts || {});
  if (ctrl) o.signal = ctrl.signal;
  return fetch(url, o).finally(() => { if (t) clearTimeout(t); });
}

function initUpdateCheck() {
  const $ = (id) => document.getElementById(id);
  const checkBtn = $("updCheckBtn"), installBtn = $("updInstallBtn"), showAll = $("updShowAll"), bridgeBtn = $("updBridgeBtn");
  const picker = $("updPicker"), sel = $("updVersion"), notes = $("updNotes"), status = $("updStatus");
  const wrap = $("updProgressWrap"), bar = $("updProgressBar"), label = $("updProgressLabel");
  if (!checkBtn || !sel) return;

  let index = null;   // merged release list: { latest, releases[] }
  let busy = false;

  const setStatus = (msg, cls) => { status.textContent = msg; status.className = "status-line" + (cls ? " " + cls : ""); };
  const setState = (msg, cls) => { const e = $("updState"); if (e) { e.textContent = msg; e.className = cls || ""; } };
  const setPct = (f, text) => {
    const p = Math.max(0, Math.min(100, Math.round(f * 100)));
    if (bar) bar.style.width = p + "%";
    if (label) label.textContent = text ? text + " " + p + "%" : p + "%";
  };
  const setStep = (id, state) => {
    document.querySelectorAll("#updSteps .ota-step").forEach((el) => {
      if (el.dataset.step === id) { el.classList.toggle("active", state === "active"); el.classList.toggle("done", state === "done"); }
    });
  };
  const resetSteps = () => document.querySelectorAll("#updSteps .ota-step").forEach((el) => el.classList.remove("active", "done"));
  const installed = () => window._otaInstalledVersion || "";
  // After a failed check the button reads "Retry" and, when the fix is the
  // bridge, a second button jumps to the Home WiFi card on this tab.
  const showRetry = (needBridge) => {
    checkBtn.textContent = "Retry";
    if (bridgeBtn) bridgeBtn.hidden = !needBridge;
  };
  const goBridge = (ev) => {
    if (ev) ev.preventDefault();
    const card = $("otaWifiStaCard");
    if (card) { card.scrollIntoView({ behavior: "smooth", block: "start" }); const i = $("otaWifiStaSsidInput"); if (i) setTimeout(() => i.focus(), 400); }
  };

  function otaCandidates() {
    if (!index || !Array.isArray(index.releases)) return [];
    return index.releases.filter((r) => r && r.ota && r.firmware && r.filesystem && updFitsThisLayout(r));
  }

  // Switching back to the official firmware: the newest stable official
  // release that fits this unit's partitions (the index's "latest" may not).
  function officialTarget() {
    const c = otaCandidates().filter((r) => r.channel !== "beta").sort((a, b) => updCompareVersions(b.version, a.version));
    return c.length ? c[0].version : "";
  }

  function renderPicker() {
    const cur = installed();
    const all = showAll && showAll.checked;
    // Switching back to the official firmware, the newest compatible official
    // release is the target; older ones stay behind "Show beta / older".
    const target = updSwitchingToOfficial() ? officialTarget() : "";
    const list = otaCandidates().filter((r) => all || (r.channel !== "beta" &&
      (updSwitchingToOfficial() ? r.version === target : updCompareVersions(r.version, cur) >= 0)));
    // Nothing extra to add on "latest": the >= 0 compare above already keeps
    // the installed version in the list, which is what makes a rebuild of it
    // installable. The channel only changes the wording and the rebuild check.
    list.sort((a, b) => updCompareVersions(b.version, a.version));
    sel.innerHTML = "";
    list.forEach((r) => {
      const o = document.createElement("option");
      o.value = r.version;
      const tags = [];
      if (r.version === index.latest) tags.push("latest");
      if (r.channel === "beta") tags.push("beta");
      if (r.unindexed) tags.push("not in index");
      const c = updCompareVersions(r.version, cur);
      if (updSwitchingToOfficial()) tags.push("official");
      else if (c === 0) tags.push("installed");
      else if (c < 0) tags.push("rollback");
      o.textContent = "v" + r.version + (tags.length ? " (" + tags.join(", ") + ")" : "");
      sel.appendChild(o);
    });
    picker.hidden = list.length === 0;
    if (!list.length) {
      // Nothing to offer. Usually that just means every published release is
      // older than what is installed, which is a rollback, not an error.
      if (!all && otaCandidates().length) {
        setStatus("Nothing newer than the installed version. Tick “Show beta / older versions” to roll back.");
      } else {
        setStatus("No installable releases listed. Use “Update from Files” below.", "error");
      }
      return;
    }
    // default to latest, else the first entry
    sel.value = list.some((r) => r.version === index.latest) ? index.latest : list[0].version;
    renderNotes();
  }

  function selected() { return otaCandidates().find((r) => r.version === sel.value) || null; }

  function renderNotes() {
    const r = selected();
    notes.textContent = r ? ((r.date ? r.date + " — " : "") + (r.notes || "")) : "";
    if (installBtn) installBtn.textContent = r && updSwitchingToOfficial() ? "Switch to official v" + r.version
      : r && updCompareVersions(r.version, installed()) < 0 ? "Roll back to v" + r.version : "Install v" + (r ? r.version : "");
  }

  // Fold the folder listing into the index. The folders are what actually
  // exists on GitHub, so a folder the index doesn't know is offered anyway
  // (without a checksum); an index entry with no folder is dropped since its
  // downloads would 404. `latest` is the newest stable, OTA-capable entry.
  function mergeSources(idx, dirs) {
    const byVer = {};
    if (idx && Array.isArray(idx.releases)) idx.releases.forEach((r) => { if (r && r.version) byVer[r.version] = r; });
    if (dirs) {
      dirs.forEach((v) => {
        if (byVer[v]) return;
        byVer[v] = {
          version: v, channel: "stable", ota: true, unindexed: true,
          notes: "Not in the release index yet - no release notes.",
          firmware: { path: "V" + v + "/firmware.bin" },
          filesystem: { path: "V" + v + "/littlefs.bin" },
        };
      });
      Object.keys(byVer).forEach((v) => { if (dirs.indexOf(v) < 0) delete byVer[v]; });
    }
    const releases = Object.keys(byVer).map((v) => byVer[v]).sort((a, b) => updCompareVersions(b.version, a.version));
    const stable = releases.filter((r) => r.ota && r.firmware && r.filesystem && r.channel !== "beta");
    return { releases: releases, latest: stable.length ? stable[0].version : (releases.length ? releases[0].version : "") };
  }

  // Release index from the first mirror that answers. Resolves {index} or
  // {reached} (HTTP-level failure: internet fine, index missing/broken) or
  // {netErr} (transport failure: no route to the internet at all).
  async function fetchIndex() {
    let reached = "", netErr = "";
    for (const m of updMirrors()) {
      let res = null;
      try {
        res = await updFetch(m.base + "releases.json", 12000, { mode: "cors" });
      } catch (e) {
        netErr = m.name + ": " + (e && e.name === "AbortError" ? "timed out" : (e && e.message ? e.message : "unreachable"));
        continue;
      }
      if (!res.ok) { reached = m.name + " answered HTTP " + res.status; continue; }
      try {
        const idx = await res.json();
        UPD_RELEASES_BASE = m.base;
        return { index: idx };
      } catch (e) {
        reached = m.name + " answered HTTP 200 but the release index is not valid JSON";
      }
    }
    return reached ? { reached: reached } : { netErr: netErr };
  }

  // V<x.y.z> folder names under Releases/ from the GitHub contents API.
  // Unauthenticated calls are rate-limited (60/h per address), so a failure
  // here is not fatal - the index alone still works.
  async function fetchFolders() {
    try {
      const res = await updFetch(updDirApi(), 12000, { mode: "cors", headers: { Accept: "application/vnd.github+json" } });
      if (!res.ok) return { reached: "GitHub API answered HTTP " + res.status };
      const arr = await res.json();
      if (!Array.isArray(arr)) return { reached: "GitHub API returned an unexpected listing" };
      const dirs = [];
      arr.forEach((e) => {
        const m = e && e.type === "dir" && UPD_FOLDER_RE.exec(e.name || "");
        if (m) dirs.push(m[1]);
      });
      return { dirs: dirs };
    } catch (e) {
      return { netErr: "GitHub API: " + (e && e.name === "AbortError" ? "timed out" : (e && e.message ? e.message : "unreachable")) };
    }
  }

  // Tailored "get online" advice, from what the controller says about its
  // own bridge link. Resolves to [message, needsBridgeSetup].
  async function offlineAdvice(detail) {
    let sta = null;
    try { sta = await fetchJson("/api/wifi/sta"); } catch (e) { /* advice below still stands */ }
    const why = detail ? " (" + detail + ")" : "";
    if (sta && sta.ssid && sta.connected) {
      return ["No internet" + why + ". The controller is on “" + sta.ssid + "”: join this phone to it, open http://" + sta.ip +
        "/ and press Retry.", false];
    }
    if (sta && sta.ssid) {
      return ["No internet" + why + ". The controller isn't connected to “" + sta.ssid + "” (out of range or wrong password). " +
        "Check Home WiFi below, then join this phone to the same network, open the address shown and press Retry.", true];
    }
    return ["No internet on the OpenHaldex WiFi" + why + ". Connect the controller to your router under Home WiFi below, join this " +
      "phone to the same network, open the address shown and press Retry. No router? Use “Update from Files”.", true];
  }

  async function check() {
    if (busy) return;
    const t0 = Date.now();
    const secs = () => ((Date.now() - t0) / 1000).toFixed(1) + " s";
    checkBtn.disabled = true;
    checkBtn.textContent = "Checking…";
    if (bridgeBtn) bridgeBtn.hidden = true;
    picker.hidden = true;
    index = null;
    const finish = (needBridge) => {
      checkBtn.textContent = needBridge === undefined ? "Check for updates" : "Retry";
      if (needBridge !== undefined) showRetry(needBridge);
      checkBtn.disabled = false;
    };

    // 1. The controller must be reachable from here before anything else.
    // Also refreshes "Installed" from the device itself so the comparison is
    // against what is really running, not whatever loadInfo() saw at page load.
    setStatus("1/2 Contacting the controller…");
    setState("Checking…");
    let info = null;
    try {
      const res = await updFetch("/ota/info", 6000);
      if (res.ok) info = await res.json();
    } catch (e) { /* unreachable - handled below */ }
    if (!info || !info.version) {
      setState("Controller unreachable", "upd-bad");
      setStatus("Can't reach the controller (gave up after " + secs() + "). Stay on the OpenHaldex WiFi, or check Home WiFi shows " +
        "Connected and you're on the address it gives. WiFi turns off after 5 min without CAN unless Bench Mode is on.", "error");
      finish(false);
      return;
    }
    window._otaInstalledVersion = info.version;
    const set = (id, v) => { const e = $(id); if (e) e.textContent = v || "--"; };
    set("updInstalled", "v" + info.version);
    set("otaFwVersion", info.version + (info.fsVersion && info.fsVersion !== "--" && info.fsVersion !== info.version ? " (web UI " + info.fsVersion + ")" : ""));

    // 2. Release index + folder listing, in parallel. Each mirror gets 12 s,
    // so a phone with no route can sit here a while - say so.
    setStatus("2/2 Contacting GitHub for the release list… (controller answered in " + secs() + "; this can take up to 30 s with no internet)");
    const [ir, fr] = await Promise.all([fetchIndex(), fetchFolders()]);

    if (!ir.index && !fr.dirs) {
      // Neither source answered. A transport failure on both means the phone
      // can't get off this network at all; an HTTP status means the internet
      // is fine and the published files are the problem.
      if (ir.reached || fr.reached) {
        setState("Release list unavailable", "upd-bad");
        setStatus("Release list unreadable: " + (ir.reached || fr.reached) + ". The published files are the problem, not this " +
          "device. Use “Update from Files”.", "error");
        finish(false);
      } else {
        setState("No internet access", "upd-bad");
        const adv = await offlineAdvice((ir.netErr || fr.netErr || "") + ", after " + secs());
        setStatus(adv[0], "error");
        finish(adv[1]);
      }
      return;
    }

    index = mergeSources(ir.index, fr.dirs);
    const cur = installed();
    const latest = index.latest || "";
    set("updLatest", latest ? "v" + latest : "--");
    const c = updCompareVersions(latest, cur);
    const srcNote = !ir.index ? " (release index unavailable - folder listing only, no release notes)"
      : !fr.dirs ? " (folder listing unavailable - " + (fr.reached || fr.netErr || "no answer") + "; showing the index only)" : "";
    const via = " Release list from " + (updSwitchingToOfficial() ? "Forbes Automotive via " : "") + updMirrors().filter((m) => m.base === UPD_RELEASES_BASE).map((m) => m.name).join("") + " in " + secs() + ".";
    if (updSwitchingToOfficial()) {
      const target = officialTarget();
      set("updLatest", target ? "v" + target : "--");
      if (!target) {
        setState("Needs a USB flash", "upd-bad");
        setStatus("No official release fits this unit's partition layout, so switching back can't be done over the air. " +
          "Use the official web installer from a computer." + srcNote + via, "error");
      } else {
        setState("Official release available", "upd-available");
        setStatus("Official Forbes Automotive v" + target + " fits this unit. Installing it switches this controller back to the " +
          "official firmware (installed: v" + cur + ")." + (target !== latest ? " Newer official releases need a USB flash." : "") +
          srcNote + via);
      }
      renderPicker();
      finish();
      return;
    }
    if (c > 0) { setState("Update available", "upd-available"); setStatus("v" + latest + " is available (installed v" + cur + ")." + srcNote + via); }
    else if (c === 0) { setState("Up to date", "upd-current"); setStatus("You are on the latest release." + srcNote + via); }
    else { setState("Ahead of release", "upd-current"); setStatus("Installed v" + cur + " is newer than the published v" + latest + "." + srcNote + via); }
    renderPicker();
    if (!updSwitchingToOfficial() && updChannel === "latest" && index.releases && index.releases.length) {
      const newest = otaCandidates().find((r) => r.version === index.latest);
      if (newest) {
        const rb = await rebuiltSinceIndexed(newest);
        if (rb.changed) {
          setState("Rebuilt since release", "upd-available");
          setStatus("v" + newest.version + " has been rebuilt since it was indexed - the published firmware is " + rb.published +
            " bytes, the release index records " + rb.indexed + ". That usually means a fix landed without the version being " +
            "bumped. Installing v" + newest.version + " again picks it up." + via);
        } else {
          setStatus("Latest build channel: could not confirm whether v" + newest.version + " has been rebuilt since release (" +
            (rb.unknown || "no comparison available") + "). Re-installing it is still the way to pick up an in-place fix." + via);
        }
      }
    }
    finish();
  }

  // Has the newest release been rebuilt in place since it was indexed?
  // releases.json records the size each .bin had when make_release.py ran, so
  // a Content-Length that disagrees is positive evidence the file changed
  // afterwards. One HEAD, no download.
  //
  // This is a one-way test. A size that matches does NOT mean the build is
  // unchanged: littlefs.bin is a fixed-size partition image, so a rebuilt
  // filesystem is always the same length, and a firmware rebuild can land on
  // the same size by chance. (On this repo today 8.00.1 and 8.00.2 match the
  // index exactly, while 8.00.3 and 9.00.0 do not - and for both of those the
  // filesystem sha differs while its size does not.) Proving the negative
  // would mean downloading both images and hashing them, which is not worth
  // doing on a check, so a match is reported as "cannot tell", never as "no".
  // Returns:
  //   {changed:true, published, indexed} - definitely rebuilt since indexing
  //   {unknown:"reason"}                 - could not tell, say so
  async function rebuiltSinceIndexed(rel) {
    const want = rel && rel.firmware && rel.firmware.size;
    if (!want || rel.unindexed) return { unknown: "this release has no indexed size to compare against" };
    const url = UPD_RELEASES_BASE + rel.firmware.path;
    let res = null;
    try {
      res = await updFetch(url, 10000, { method: "HEAD", mode: "cors" });
    } catch (e) {
      return { unknown: "the published build could not be reached" };
    }
    if (!res.ok) return { unknown: "the published build answered HTTP " + res.status };
    const len = parseInt(res.headers.get("content-length") || "0", 10);
    // Not every mirror sends Content-Length (jsDelivr may not); never guess.
    if (!len) return { unknown: "this mirror does not report a size" };
    if (len !== want) return { changed: true, published: len, indexed: want };
    return { unknown: "same size as indexed, may still be a rebuild" };
  }

  // streamed download with progress; returns a Blob and checks size when known
  async function download(rel, part, stepId) {
    const info = rel[part];
    const url =/^https?:\/\//i.test(info.path) ? info.path : UPD_RELEASES_BASE + info.path;
    setStep(stepId, "active");
    setStatus("Downloading " + part + " (v" + rel.version + ")…");
    const res = await fetch(url, { cache: "no-store", mode: "cors" });
    if (!res.ok) throw new Error("Download failed: HTTP " + res.status + " for " + info.path);
    // Progress against what the server says it is sending; the index's size
    // is only a hint (it goes stale when a .bin is rebuilt in place).
    const total = parseInt(res.headers.get("content-length") || "0", 10) || info.size || 0;
    const chunks = [];
    let got = 0;
    if (res.body && res.body.getReader) {
      const reader = res.body.getReader();
      for (;;) {
        const { done, value } = await reader.read();
        if (done) break;
        chunks.push(value);
        got += value.length;
        if (total) setPct(got / total, "Download");
      }
    } else {
      const buf = await res.arrayBuffer();
      chunks.push(new Uint8Array(buf));
      got = buf.byteLength;
    }
    const cl = parseInt(res.headers.get("content-length") || "0", 10) || 0;
    if (cl && got !== cl) throw new Error(part + " download was cut short (" + got + " of " + cl + " bytes).");
    if (!got) throw new Error(part + " download was empty.");
    setPct(1, "Download");
    setStep(stepId, "done");
    return new Blob(chunks, { type: "application/octet-stream" });
  }

  async function flash(rel, part, type, stepId) {
    setStep(stepId, "active");
    setStatus("Flashing " + part + "… do not power off.");
    setPct(0, "Flash");
    const blob = rel._blobs[part];
    await window.otaUploadBlob(type, blob, part === "filesystem" ? "littlefs.bin" : "firmware.bin", {
      onProgress: (f) => setPct(f, "Flash"),
    });
    setPct(1, "Flash");
    setStep(stepId, "done");
  }

  async function waitForReboot(rel) {
    setStep("reboot", "active");
    setStatus("Device rebooting… waiting for it to come back.");
    const t0 = Date.now();
    await new Promise((r) => setTimeout(r, 4000));
    while (Date.now() - t0 < 90000) {
      setPct((Date.now() - t0) / 90000, "Reboot");
      try {
        const res = await updFetch("/ota/info", 3000);
        if (res.ok) {
          const i = await res.json();
          setStep("reboot", "done");
          setPct(1, "Done");
          window._otaInstalledVersion = i.version;
          const set = (id, v) => { const e = $(id); if (e) e.textContent = v || "--"; };
          set("updInstalled", "v" + i.version);
          set("otaFwVersion", i.version);
          if (i.version === rel.version) {
            setState("Installed v" + i.version, "upd-current");
            setStatus("Update complete: now running v" + i.version + ". Reload the page to pick up the new web UI.", "ok");
            setTimeout(() => location.reload(), 2500);
          } else {
            setState("Rolled back", "upd-bad");
            setStatus("Came back on v" + i.version + ", not v" + rel.version + ": the new image was rolled back. Try again or use “Update from Files”.", "error");
          }
          return;
        }
      } catch (e) { /* still rebooting - AP may drop and rejoin, or the home router lease takes a moment */ }
      await new Promise((r) => setTimeout(r, 2000));
    }
    setStatus("No response within 90 s. Reconnect to the OpenHaldex WiFi and reload.", "error");
  }

  // Install sequence for a release from the list: web UI first (downloaded,
  // flashed, verified), then firmware, then wait for the reboot.
  async function runInstall(rel) {
    busy = true;
    checkBtn.disabled = true;
    if (installBtn) installBtn.disabled = true;
    sel.disabled = true;
    resetSteps();
    if (wrap) wrap.hidden = false;
    setPct(0);
    let stage = "check";
    try {
      const safe = await fetchJson("/ota/check");
      if (!safe || !safe.allowed) throw new Error("Blocked: " + ((safe && safe.reason) || "system not safe for update."));

      stage = "dlfs";
      rel._blobs.filesystem = await download(rel, "filesystem", "dlfs");
      stage = "fs";
      await flash(rel, "filesystem", "filesystem", "fs");

      // verify: the device has already remounted; check the web UI version it holds
      stage = "verify";
      setStep("verify", "active");
      setStatus("Verifying filesystem…");
      const fsi = await fetchJson("/ota/fsinfo");
      if (!fsi || !fsi.ok) throw new Error("Filesystem verification failed (" + ((fsi && fsi.error) || "not mounted") + "). Retry the update.");
      if (fsi.fsVersion && fsi.fsVersion !== "--" && fsi.fsVersion !== rel.version) {
        throw new Error("Filesystem reports v" + fsi.fsVersion + ", expected v" + rel.version + ". Retry the update.");
      }
      setStep("verify", "done");
      rel._blobs.filesystem = null;

      stage = "dlfw";
      rel._blobs.firmware = await download(rel, "firmware", "dlfw");
      stage = "fw";
      await flash(rel, "firmware", "firmware", "fw");
      rel._blobs.firmware = null;
      await waitForReboot(rel);
    } catch (e) {
      let msg = e.message;
      if (stage === "fs" || stage === "verify") {
        // The device wipes a rejected filesystem image, so the firmware keeps
        // running but this web UI is gone until littlefs.bin goes on again.
        msg += " Still running v" + installed() + " but the web UI was cleared. Press Install again or upload littlefs.bin " +
          "under “Update from Files”. If the page won't load, the controller serves a recovery page.";
      }
      setStatus(msg, "error");
      if (wrap) wrap.hidden = true;
    }
    rel._blobs = null;
    busy = false;
    checkBtn.disabled = false;
    if (installBtn) installBtn.disabled = false;
    sel.disabled = false;
  }

  function install() {
    const rel = selected();
    if (!rel || busy) return;
    const cur = installed();
    const dir = updCompareVersions(rel.version, cur);
    const what = dir < 0 ? "roll back to v" + rel.version : (dir === 0 ? "re-install v" + rel.version : "update to v" + rel.version);
    let msg = "This will " + what + " (currently v" + cur + "). Keep this page open until it reboots.";
    if (dir < 0) msg += "\n\nOlder releases may lack this update page, so updating again could need USB. Export a backup first.";
    if (dir === 0) msg += "\n\nRe-downloads whatever is published as v" + rel.version + " now. Export a backup first.";
    if (updSwitchingToOfficial()) {
      const back = UPD_FORK.site ? "open " + UPD_FORK.site + " on your phone" : "install it again with Update from Files";
      msg = "This switches the controller back to the official Forbes Automotive firmware, v" + rel.version +
        " (currently v" + cur + " from " + UPD_FORK.label + ").\n\nThe web UI is replaced first, then the firmware, then " +
        "the device reboots. Keep this page open.\n\nAfterwards the update page follows the official releases only. To go " +
        "back to " + UPD_FORK.label + " later, " + back + ". Settings normally carry over, but export a backup first.";
    }
    if (!confirm(msg + "\n\nContinue?")) return;
    rel._blobs = {};
    runInstall(rel);
  }

  // --- release source -----------------------------------------------------
  // Only shown on a fork build (UPD_FORK set); with the official repo alone
  // there is nothing to choose and the group stays hidden.
  const srcGroup = $("updSourceGroup"), srcSel = $("updSource"), srcHint = $("updSourceHint"), chanGroup = $("updChannelGroup");
  function renderSource() {
    if (srcSel) srcSel.value = updSource;
    // The update channel describes the source's own in-place rebuilds; it does
    // not apply while switching back to the official releases.
    if (chanGroup) chanGroup.hidden = updSwitchingToOfficial();
    if (!srcHint) return;
    srcHint.textContent = updSwitchingToOfficial()
      ? "Showing the official Forbes Automotive releases. Installing one switches this controller back to the official firmware."
      : "";
    srcHint.hidden = !updSwitchingToOfficial();
  }
  if (UPD_FORK && srcGroup && srcSel) {
    srcSel.innerHTML = "";
    [["fork", UPD_FORK.label + " (this firmware)"], ["official", UPD_OFFICIAL.label]].forEach(([v, t]) => {
      const o = document.createElement("option");
      o.value = v;
      o.textContent = t;
      srcSel.appendChild(o);
    });
    try {
      const saved = localStorage.getItem(UPD_SOURCE_KEY);
      if (saved === "official" || saved === "fork") updSource = saved;
    } catch (e) { /* private mode - stay on the fork */ }
    UPD_RELEASES_BASE = updMirrors()[0].base;
    srcGroup.hidden = false;
    renderSource();
    srcSel.addEventListener("change", () => {
      updSource = srcSel.value === "official" ? "official" : "fork";
      try { localStorage.setItem(UPD_SOURCE_KEY, updSource); } catch (e) { /* not fatal */ }
      UPD_RELEASES_BASE = updMirrors()[0].base;
      renderSource();
      index = null;
      picker.hidden = true;
      resetSteps();
      setState("Not checked");
      setStatus(updSwitchingToOfficial() ? "Official Forbes Automotive releases selected. Press Check for updates."
        : UPD_FORK.label + " releases selected. Press Check for updates.");
      checkBtn.textContent = "Check for updates";
      if (bridgeBtn) bridgeBtn.hidden = true;
    });
  }

  // --- update channel -----------------------------------------------------
  // Kept in localStorage rather than on the controller: nothing on the device
  // talks to GitHub (it has no internet), so this only affects this browser,
  // and opting into unreleased builds should not silently follow the device to
  // whoever opens it next.
  const chanSel = $("updChannel"), chanHint = $("updChannelHint");
  function renderChannel() {
    if (chanSel) chanSel.value = updChannel;
    if (!chanHint) return;
    if (updChannel === "latest") {
      chanHint.textContent = "Development builds: the newest release can be rebuilt under the same version number, so it stays " +
        "installable. Not fully released; keep a settings backup.";
      chanHint.hidden = false;
    } else {
      chanHint.hidden = true;
    }
  }
  try {
    const saved = localStorage.getItem(UPD_CHANNEL_KEY);
    if (saved === "latest" || saved === "stable") updChannel = saved;
  } catch (e) { /* private mode - stay on stable */ }
  renderChannel();
  if (chanSel) {
    chanSel.addEventListener("change", () => {
      updChannel = chanSel.value === "latest" ? "latest" : "stable";
      try { localStorage.setItem(UPD_CHANNEL_KEY, updChannel); } catch (e) { /* not fatal */ }
      renderChannel();
      // Re-check rather than re-label a stale result: the rebuild check only
      // runs on the latest channel, so the previous status may not apply.
      index = null;
      picker.hidden = true;
      resetSteps();
      setState("Not checked");
      setStatus(updChannel === "latest"
        ? "Latest build channel selected. Press Check for updates."
        : "Stable channel selected. Press Check for updates.");
      checkBtn.textContent = "Check for updates";
      if (bridgeBtn) bridgeBtn.hidden = true;
    });
  }

  checkBtn.addEventListener("click", check);
  if (bridgeBtn) bridgeBtn.addEventListener("click", goBridge);
  const goLink = $("updGoBridge");
  if (goLink) goLink.addEventListener("click", goBridge);
  if (installBtn) installBtn.addEventListener("click", install);
  sel.addEventListener("change", renderNotes);
  if (showAll) showAll.addEventListener("change", () => { if (index) renderPicker(); });
}

// initialise OTA page (safety-gated /ota endpoints; firmware + filesystem)
function initOtaPage() {
  const chip = (k, v, cls) => `<div class="chip ${cls || ""}"><div class="k">${k}</div><div class="v">${v}</div></div>`;

  // OTA sequence tracking: filesystem first, then firmware. Completed steps
  // persist in localStorage so the highlight survives the auto-reboot.
  const OTA_STEPS_KEY = "oh_ota_steps";
  function otaLoadDone() {
    try {
      const raw = JSON.parse(localStorage.getItem(OTA_STEPS_KEY) || "{}");
      if (!raw.ts || Date.now() - raw.ts > 15 * 60 * 1000) return [];
      return Array.isArray(raw.done) ? raw.done : [];
    } catch (e) { return []; }
  }
  function otaSaveDone(done) {
    localStorage.setItem(OTA_STEPS_KEY, JSON.stringify({ done, ts: Date.now() }));
  }
  function renderOtaSteps() {
    const sel = document.getElementById("otaType");
    const cur = sel ? sel.value : "filesystem";
    const done = otaLoadDone();
    document.querySelectorAll("#otaSteps .ota-step").forEach((el) => {
      const s = el.dataset.step;
      el.classList.toggle("done", done.includes(s));
      el.classList.toggle("active", s === cur && !done.includes(s));
    });
  }
  function otaMarkDone(type) {
    const done = otaLoadDone();
    if (!done.includes(type)) done.push(type);
    otaSaveDone(done);
    renderOtaSteps();
  }

  function loadInfo() {
    fetchJson("/ota/info").then((i) => {
      if (!i) return;
      const set = (id, v) => { const e = document.getElementById(id); if (e) e.textContent = v || "--"; };
      set("otaFwVersion", i.version + (i.fsVersion && i.fsVersion !== "--" && i.fsVersion !== i.version ? " (web UI " + i.fsVersion + ")" : ""));
      set("otaChip", (i.chipModel || "") + (i.chipRevision ? " rev " + i.chipRevision : ""));
      set("otaPartition", i.partition);
      set("otaBoard", i.board); // V12.00.0: CAN or CAN FD board ("--" on older firmware)
      set("updInstalled", "v" + i.version);
      window._otaInstalledVersion = i.version;
    });
  }

  function loadSafety() {
    const wrap = document.getElementById("otaSafety");
    if (!wrap) return;
    fetchJson("/ota/check").then((s) => {
      if (!s) { wrap.innerHTML = chip("Update", "Offline", "off"); return; }
      wrap.innerHTML =
        chip("Update", s.allowed ? "Allowed" : "Blocked", s.allowed ? "on" : "off") +
        chip("Speed", (s.speed ?? 0) + " km/h", s.speed > 0 ? "off" : "on") +
        chip("CAN", s.canInitialized ? "Ready" : "Not ready", s.canInitialized ? "on" : "off") +
        chip("Reason", s.reason || "--", s.allowed ? "" : "warn");
    });
  }

  // Upload core: POSTs a Blob to the safety-gated OTA endpoint and resolves on
  // 200 / rejects with a user-facing message otherwise. `size` lets the device
  // spot a short upload, which would otherwise leave half an image in the
  // filesystem partition.
  function otaUploadBlob(type, blob, filename, opts) {
    opts = opts || {};
    const isFs = type === "filesystem";
    const url = (isFs ? "/ota/update/fs" : "/ota/update") + "?size=" + blob.size;
    const data = new FormData();
    data.append(isFs ? "filesystem" : "firmware", blob, filename);
    return new Promise((resolve, reject) => {
      const xhr = new XMLHttpRequest();
      xhr.open("POST", url);
      xhr.withCredentials = true;
      xhr.upload.addEventListener("progress", (e) => {
        if (e.lengthComputable && opts.onProgress) opts.onProgress(e.loaded / e.total);
      });
      xhr.addEventListener("load", () => {
        if (xhr.status === 200) resolve(xhr.responseText);
        else if (xhr.status === 403) reject(new Error("Blocked: system not safe for update."));
        else if (xhr.status === 401) reject(new Error("Authentication required or failed."));
        else if (xhr.status === 400) reject(new Error(xhr.responseText || "Image rejected by device."));
        else reject(new Error("Update failed (" + xhr.status + ")."));
      });
      xhr.addEventListener("error", () => reject(new Error("Upload failed. Check connection and retry.")));
      xhr.send(data);
    });
  }
  window.otaUploadBlob = otaUploadBlob; // shared with the guided update (initUpdateCheck)
  function upload() {
    const fileInput = document.getElementById("otaBin");
    const status = document.getElementById("otaStatus");
    const btn = document.getElementById("otaUploadBtn");
    const type = (document.getElementById("otaType") || {}).value || "firmware";
    if (!fileInput || !fileInput.files.length) { status.textContent = "Pick a .bin file first."; return; }
    const file = fileInput.files[0];
    if (!file.name.toLowerCase().endsWith(".bin")) { status.textContent = "Please choose a .bin file."; return; }
    const wrap = document.getElementById("otaProgressWrap");
    const bar = document.getElementById("otaProgressBar");
    const label = document.getElementById("otaProgressLabel");
    const isFs = type === "filesystem";
    const setPct = (f) => {
      const p = Math.round(f * 100);
      if (bar) bar.style.width = p + "%";
      if (label) label.textContent = p + "%";
    };
    if (btn) btn.disabled = true;
    if (wrap) wrap.hidden = false;
    setPct(0);
    status.textContent = "Uploading " + type + "\u2026";
    otaUploadBlob(type, file, file.name, { onProgress: setPct }).then(() => {
      setPct(1);
      otaMarkDone(type);
      if (isFs) {
        // filesystem does not reboot — advance to the firmware step
        const sel = document.getElementById("otaType");
        if (sel) sel.value = "firmware";
        renderOtaSteps();
        status.textContent = "Filesystem updated. Now upload the firmware.";
        if (wrap) wrap.hidden = true;
        if (btn) btn.disabled = false;
        if (fileInput) fileInput.value = "";
      } else {
        status.textContent = "Update complete. Device rebooting\u2026";
      }
    }).catch((err) => {
      status.textContent = err.message;
      if (wrap) wrap.hidden = true;
      if (btn) btn.disabled = false;
    });
  }

  const btn = document.getElementById("otaUploadBtn");
  if (btn) btn.addEventListener("click", upload);
  const typeSel = document.getElementById("otaType");
  if (typeSel) {
    // after a filesystem upload + reboot, resume on the firmware step
    const done = otaLoadDone();
    if (done.includes("filesystem") && !done.includes("firmware")) typeSel.value = "firmware";
    typeSel.addEventListener("change", renderOtaSteps);
  }
  renderOtaSteps();
  loadInfo();
  loadSafety();
  setInterval(loadSafety, 3000);
}

// ---------------------------------------------------------------------------
// Home WiFi (bridge mode) card - PR #39 (louij2), ported. The controller joins
// a home/garage network as a station alongside its own AP. Status is polled
// because association takes a few seconds after a save or restart.
//
// The card exists twice - Diagnostics ("wifiSta…" ids) and the OTA tab
// ("otaWifiSta…"), where it's the way to get the phone online for the GitHub
// update check - so the element ids are built from a prefix.
// ---------------------------------------------------------------------------
function initWifiSta(prefix) {
  const p = prefix || "wifiSta";
  const ssidInput = document.getElementById(p + "SsidInput");
  const ssidList = document.getElementById(p + "SsidList");
  const scanBtn = document.getElementById(p + "Scan");
  const pwInput = document.getElementById(p + "PasswordInput");
  const pwToggle = document.getElementById(p + "PasswordToggle");
  const status = document.getElementById(p + "Status");
  const btnSave = document.getElementById(p + "Save");
  const btnReset = document.getElementById(p + "Reset");
  if (!ssidInput || !pwInput || !status || !btnSave || !btnReset) return;

  // Unsaved edits in either field hold the periodic refresh off the SSID box,
  // so typing is never clobbered - including after tabbing into the password.
  let userEditing = false;
  ssidInput.addEventListener("input", () => { userEditing = true; });
  pwInput.addEventListener("input", () => { userEditing = true; });

  const signalQuality = (rssi) => (rssi >= -50 ? "excellent" : rssi >= -60 ? "good" : rssi >= -70 ? "fair" : "weak");

  function renderStatus(d) {
    if (!d || !d.ssid) {
      status.textContent = "Disabled - AP only";
      status.style.color = "var(--text-dim)";
    } else if (d.connected) {
      const sig = typeof d.rssi === "number" ? " (" + signalQuality(d.rssi) + " signal, " + d.rssi + " dBm)" : "";
      status.textContent = "✓ Connected to “" + d.ssid + "”" + sig + " - reachable at http://" + d.ip + "/ and http://openhaldex.local/";
      status.style.color = "var(--success)";
    } else {
      status.textContent = "Configured for “" + d.ssid + "” - not connected (out of range, or still trying)";
      status.style.color = "var(--text-dim)";
    }
  }

  function refresh() {
    fetchJson("/api/wifi/sta").then((d) => {
      if (!d) return;
      if (!userEditing) ssidInput.value = d.ssid || "";
      renderStatus(d);
    });
  }
  refresh();
  setInterval(refresh, 5000);

  if (pwToggle) pwToggle.addEventListener("click", () => {
    const hidden = pwInput.type === "password";
    pwInput.type = hidden ? "text" : "password";
    pwToggle.textContent = hidden ? "🙈" : "👁";
  });

  // Network scan: explicit button, never automatic - the single radio leaves
  // the AP's channel for the scan. The device runs it asynchronously; poll
  // until the list is back (a few seconds).
  if (scanBtn) scanBtn.addEventListener("click", async () => {
    scanBtn.disabled = true;
    const prev = ssidInput.placeholder;
    ssidInput.placeholder = "Scanning…";
    let resp = null;
    for (let i = 0; i < 12; i++) {
      resp = await fetchJson("/api/wifi/scan");
      if (resp && !resp.scanning) break;
      await new Promise((r) => setTimeout(r, 700));
    }
    ssidInput.placeholder = prev;
    scanBtn.disabled = false;
    if (!resp || !Array.isArray(resp.networks)) { showNotification("Scan failed", "error"); return; }
    if (ssidList) {
      ssidList.innerHTML = "";
      resp.networks.forEach((n) => {
        const o = document.createElement("option");
        o.value = n.ssid;
        o.textContent = n.ssid + (n.secure ? " 🔒" : "") + " (" + n.rssi + " dBm)";
        ssidList.appendChild(o);
      });
    }
    showNotification(resp.networks.length + " network" + (resp.networks.length === 1 ? "" : "s") + " found - pick from the list");
    ssidInput.focus();
  });

  btnSave.addEventListener("click", async () => {
    const ssid = ssidInput.value.trim();
    const pwd = pwInput.value;
    if (ssid.length > 32) { showNotification("SSID too long (max 32)", "error"); return; }
    if (pwd.length > 0 && pwd.length < 8) { showNotification("Password must be at least 8 characters, or blank", "error"); return; }
    const resp = await fetchJson("/api/wifi/sta", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ssid: ssid, password: pwd }),
    });
    if (!resp) { showNotification("Failed to reach device", "error"); return; }
    if (!resp.ok) { showNotification(resp.error || "Failed to save", "error"); return; }
    userEditing = false;
    pwInput.value = "";
    if (ssid) {
      status.textContent = "Connecting to “" + ssid + "”… (the AP restarts - reconnect if you drop off)";
      status.style.color = "var(--text-dim)";
      showNotification("Home WiFi saved - connecting…");
    } else {
      status.textContent = "Disabled - AP only";
      showNotification("Bridge mode disabled");
    }
  });

  btnReset.addEventListener("click", async () => {
    const resp = await fetchJson("/api/wifi/sta/reset", { method: "POST" });
    if (!resp || !resp.ok) { showNotification("Failed to disable", "error"); return; }
    userEditing = false;
    ssidInput.value = "";
    pwInput.value = "";
    status.textContent = "Disabled - AP only";
    status.style.color = "var(--text-dim)";
    showNotification("Bridge mode disabled");
  });
}

// ---------------------------------------------------------------------------
// Backup & Restore card - PR #39 (louij2), ported and widened to everything
// this firmware's /api/settings accepts back. The device already ignores keys
// it doesn't know, so the list below is only there to keep out the entries
// that are actions or would change what the controller is doing right now
// (frame-edit commands, the SavvyCAN analyser toggles).
// ---------------------------------------------------------------------------
const BACKUP_GENERAL_KEYS = [
  "haldexGeneration", "isStandalone", "useCANifAvailable", "broadcastOpenHaldexOverCAN", "disableController",
  "espNowEnabled", "espNowControl", "canRelay",
  "disengageUnderSpeed", "disengageAboveSpeed", "disableThrottle",
  "tcForceMode", "tcForceModeValue", "hazardForceMode", "hazardForceModeValue",
  "extButtonForceMode", "extBtnForceModeValue", "forceModesPriority", "driveModeForce", "driveModeForceValues",
  "disableOnboardButton", "disableExternalButton",
  "followBrake", "invertBrake", "followHandbrake", "invertHandbrake", "followABS", "evenLockScale", "kugaVariant9V4N", "volvoP2G2PositiveTorque",
  "fixHunting", "dangerZoneEnabled", "esp14MinFloorPct", "bpkCeilingNm",
  "steeringScaleEnabled", "lockReleaseEnabled", "lockReleaseRatePerSec", "liveDiagEnabled", "ledBrightness",
  "slipWheelbaseMm", "slipTrackFrontMm", "slipTrackRearMm", "slipSteeringRatio",
  "canSleepEnabled", "canSleepAggressive", "benchMode", "lpWakeThresholdFps",
  "longLearnNotes", "bleEnabled",
  // V12.00.0 Magna TorquSplit
  "magnaTorqueMode", "magnaAddPct", "magnaThrAddOn", "magnaThrAddPct", "magnaThrAddStart",
  "magnaSplitMode", "magnaSplitPct", "magnaSplitEase", // V12.00.7 (replaced the steering add)
];

function initBackupRestore() {
  const btnExport = document.getElementById("backupExport");
  const btnImport = document.getElementById("backupImportBtn");
  const fileInput = document.getElementById("backupImportFile");
  const status = document.getElementById("backupStatus");
  const pwSection = document.getElementById("backupPwSection");
  const pwInput = document.getElementById("backupPwInput");
  const pwApply = document.getElementById("backupPwApply");
  const staPwSection = document.getElementById("backupStaPwSection");
  const staPwInput = document.getElementById("backupStaPwInput");
  const staPwApply = document.getElementById("backupStaPwApply");
  if (!btnExport || !btnImport || !fileInput || !status) return;

  const setStatus = (msg, ok) => { status.textContent = msg; status.style.color = ok ? "var(--success)" : "var(--danger)"; };
  const post = (url, body) => fetchJson(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });

  btnExport.addEventListener("click", async () => {
    setStatus("Exporting…", true);
    const [settings, ssidData, pwData, staData] = await Promise.all([
      fetchJson("/api/settings"), fetchJson("/api/wifi/ssid"), fetchJson("/api/wifi"), fetchJson("/api/wifi/sta"),
    ]);
    if (!settings) { setStatus("Export failed - couldn't reach the device", false); return; }
    // V11.00.14: frame edits of every generation in both modes, held-back IDs,
    // learn table. Older firmware has no /api/backup: the file then has only
    // settings.frameBlocks (current generation), as before.
    const extra = settings.backupLayout ? await fetchJson("/api/backup") : null;
    if (settings.backupLayout && !extra) { setStatus("Export failed - couldn't read the frame edits / learn table", false); return; }
    const stamp = new Date().toISOString();
    const saved = Object.assign({}, settings);
    delete saved.blePasskey;      // the pairing code is a password: never in a file
    delete saved.bleCodeRequired; // live state, not a setting
    const backup = {
      _product: "OpenHaldex-C6",
      _exportedAt: stamp,
      _fwVersion: settings.FW_VERSION,
      settings: saved,
      wifi: { ssid: ssidData ? ssidData.ssid : null, passwordSet: !!(pwData && pwData.passwordSet) },
      wifiSta: { ssid: staData && staData.ssid ? staData.ssid : null, passwordSet: !!(staData && staData.passwordSet) },
    };
    if (extra) backup.extra = extra; // an older page ignores it and uses settings.frameBlocks
    const blob = new Blob([JSON.stringify(backup, null, 2)], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = "openhaldex-backup-" + stamp.replace(/[:.]/g, "-") + ".json";
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000); // iOS Safari reads it after the click returns
    setStatus("Exported ✓ " + stamp, true);
    showNotification("Config exported");
  });

  btnImport.addEventListener("click", () => fileInput.click());

  fileInput.addEventListener("change", async () => {
    const file = fileInput.files[0];
    if (!file) return;
    if (pwSection) pwSection.style.display = "none";
    if (staPwSection) staPwSection.style.display = "none";
    setStatus("Reading " + file.name + "…", true);
    let backup;
    try { backup = JSON.parse(await file.text()); } catch (e) {
      setStatus("Not a valid backup file (bad JSON)", false); fileInput.value = ""; return;
    }
    const s = backup.settings || {};
    const stopWith = (msg) => { setStatus(msg, false); fileInput.value = ""; };
    if (backup._product && backup._product !== "OpenHaldex-C6") {
      stopWith("This file is a " + backup._product + " backup, not OpenHaldex-C6"); return;
    }
    if (!Array.isArray(s.throttleArray) || !Array.isArray(s.speedArray) || !Array.isArray(s.lockArray)) {
      stopWith("Backup file is missing the tune table"); return;
    }
    if (!confirm("Restore settings from " + file.name + (backup._fwVersion ? " (exported from v" + backup._fwVersion + ")" : "") +
      "?\n\nThis replaces the Expert tune, steering scale, frame edits and settings on the controller.")) { fileInput.value = ""; return; }

    // V11.00.14: every step is checked - a refused step stops the import and
    // says why, instead of reporting "Restored" over a half-done restore.
    const step = async (what, url, body) => {
      const r = await post(url, body);
      if (r && r.ok !== false) return true;
      stopWith(what + " failed: " + (r && r.error ? r.error : "no answer from the controller") +
        ". Nothing after this step was restored.");
      return false;
    };

    // What the controller has now: decides the generation order and which WiFi steps are needed.
    const [cur, curSsid, curSta] = await Promise.all([
      fetchJson("/api/settings"), fetchJson("/api/wifi/ssid"), fetchJson("/api/wifi/sta"),
    ]);
    if (!cur) { stopWith("Couldn't reach the controller"); return; }
    const newGen = typeof s.haldexGeneration === "number" ? s.haldexGeneration : cur.haldexGeneration;
    const genChanges = newGen !== cur.haldexGeneration;
    // Into or out of Volvo P2 (Pre-Facelift) the CAN speed changes and the
    // controller restarts 2 s later: that generation goes in LAST, and the
    // frame edits (they belong to the new generation's table) need a second run.
    const restartsForSpeed = genChanges && canSpeedForGeneration(newGen) !== canSpeedForGeneration(cur.haldexGeneration);

    // 1. Generation first (no restart), so the frame-edit mask lands on the right table.
    if (genChanges && !restartsForSpeed) {
      setStatus("Setting the generation…", true);
      if (!(await step("Setting the generation", "/api/settings", { haldexGeneration: newGen }))) return;
      const check = await fetchJson("/api/settings");
      if (!check || check.haldexGeneration !== newGen) {
        stopWith("This firmware doesn't know generation " + newGen + " from the backup - update the firmware first"); return;
      }
    }

    // 2. Tune table (+ steering scale if the backup has it). /api/tune checks it all before writing.
    setStatus("Restoring Expert tune…", true);
    const tune = { throttleArray: s.throttleArray, speedArray: s.speedArray, lockArray: s.lockArray };
    if (Array.isArray(s.lockPT)) tune.lockPT = normalisePT(s.lockPT); // a backup from before V11.00.12 has none: keep the unit's PT cells

    if (Array.isArray(s.steeringArray) && Array.isArray(s.steeringLockScaleArray)) {
      tune.steeringArray = s.steeringArray;
      tune.steeringLockScaleArray = s.steeringLockScaleArray;
    }
    // steering throttle override (backups from before V11.00.6 don't have it)
    if (typeof s.steeringThrottleOverrideEnabled === "boolean") {
      tune.steeringThrottleOverrideEnabled = s.steeringThrottleOverrideEnabled;
    }
    if (typeof s.steeringThrottleOverrideStart === "number" && typeof s.steeringThrottleOverrideFull === "number") {
      tune.steeringThrottleOverrideStart = s.steeringThrottleOverrideStart;
      tune.steeringThrottleOverrideFull = s.steeringThrottleOverrideFull;
    }
    if (!(await step("Restoring the Expert tune", "/api/tune", tune))) return;

    // 3. General settings (generation handled above / below).
    setStatus("Restoring settings…", true);
    const general = {};
    BACKUP_GENERAL_KEYS.forEach((k) => { if (k in s && k !== "haldexGeneration") general[k] = s[k]; });
    if (!(await step("Restoring the settings", "/api/settings", general))) return;

    // 4. Frame edits.
    //  a) V11.00.14 file + firmware: every generation's masks in both modes, the
    //     held-back IDs and the learn table in one request. They don't depend on
    //     the selected generation, so this works before a CAN-speed restart too.
    //  b) otherwise (an older file, or older firmware): the current generation,
    //     one bit at a time, as before.
    const extraOk = !!(backup.extra && cur.backupLayout);
    let extraNote = "";
    if (extraOk) {
      setStatus("Restoring frame edits and the learn table…", true);
      if (!(await step("Restoring frame edits / learn table", "/api/backup", backup.extra))) return;
    } else if (backup.extra) {
      extraNote = " This firmware can't take the other generations' frame edits, held-back IDs or learn table - update it and import again for those.";
    }
    const frameEditsLater = !extraOk && restartsForSpeed && Array.isArray(s.frameBlocks) && s.frameBlocks.length > 0;
    if (!extraOk && Array.isArray(s.frameBlocks) && !restartsForSpeed) {
      setStatus("Restoring frame edits…", true);
      for (const fb of s.frameBlocks) {
        if (typeof fb.bit === "number" && typeof fb.enabled === "boolean") {
          if (!(await step("Restoring frame edit " + fb.bit, "/api/settings", { frameEditBit: fb.bit, frameEditOn: fb.enabled }))) return;
        }
      }
    }

    // 5. WiFi names (passwords are never in the file), only where they differ:
    // a changed name restarts the WiFi, and re-sending the home WiFi name with
    // no password would wipe the password the unit already has.
    // With a CAN-speed restart coming these wait for the second run as well.
    const wifi = backup.wifi || {};
    const wifiSta = backup.wifiSta || {};
    const staChanges = !restartsForSpeed && !!wifiSta.ssid && !(curSta && curSta.ssid === wifiSta.ssid);
    const apChanges = !restartsForSpeed && !!wifi.ssid && !(curSsid && curSsid.ssid === wifi.ssid);
    if (staChanges) {
      setStatus("Setting the home WiFi name…", true);
      if (!(await step("Setting the home WiFi name", "/api/wifi/sta", { ssid: wifiSta.ssid, password: "" }))) return;
      if (apChanges) { // the WiFi restarts now (same AP name, the phone rejoins): wait for it
        setStatus("WiFi restarting - waiting for the controller…", true);
        await new Promise((r) => setTimeout(r, 2500));
        let back = false;
        for (let i = 0; i < 10 && !back; i++) {
          back = !!(await fetchJson("/api/wifi/ssid"));
          if (!back) await new Promise((r) => setTimeout(r, 1500));
        }
        if (!back) { stopWith("Settings restored, but the controller didn't come back after the WiFi restart - set the WiFi name by hand"); return; }
      }
    }
    // a new AP name drops this phone off the controller's WiFi: always the last step
    if (apChanges) setStatus("Setting the WiFi name - rejoin the controller's WiFi under its new name…", true);
    if (apChanges && !(await step("Setting the WiFi name", "/api/wifi/ssid", { ssid: wifi.ssid }))) return;

    // 6. A CAN-speed generation change last: the controller restarts on it.
    if (restartsForSpeed) {
      // writeEEP saves every 2 s: let it run once so the steps above are in flash before the restart
      setStatus("Saving before the restart…", true);
      await new Promise((r) => setTimeout(r, 3000));
      // keepLearnTable: the learn table restored in step 4 belongs to newGen - a generation change otherwise clears it
      if (!(await step("Setting the generation", "/api/settings", { haldexGeneration: newGen, keepLearnTable: extraOk }))) return;
    }

    const needsApPw = !!(apChanges && wifi.passwordSet && pwSection);
    const needsStaPw = !!(staChanges && wifiSta.passwordSet && staPwSection);
    if (needsApPw) pwSection.style.display = "";
    if (needsStaPw) staPwSection.style.display = "";
    const restartNote = restartsForSpeed
      ? " The controller is restarting for the new CAN speed - once it's back, import the same file again to finish" +
        (frameEditsLater ? " (frame edits and WiFi names)." : " (WiFi names).")
      : "";
    const doneNote = restartNote + extraNote;
    if (needsApPw || needsStaPw) {
      setStatus("Tune + settings restored ✓. Enter the password(s) below to finish." + doneNote, true);
    } else {
      setStatus("Restored ✓ - reload the page to see the new values." + doneNote, true);
      showNotification("Config imported");
    }
    fileInput.value = "";
  });

  if (pwApply) pwApply.addEventListener("click", async () => {
    const pwd = pwInput.value;
    if (pwd.length > 0 && pwd.length < 8) { setStatus("Password must be at least 8 characters (or blank for an open network)", false); return; }
    const resp = await post("/api/wifi", { password: pwd });
    if (!resp || !resp.ok) { setStatus("Failed to apply the AP password", false); return; }
    pwInput.value = "";
    pwSection.style.display = "none";
    setStatus("Restored ✓ - the AP is restarting, reconnect to WiFi…", true);
    showNotification("Config imported");
  });

  if (staPwApply) staPwApply.addEventListener("click", async () => {
    const pwd = staPwInput.value;
    if (pwd.length > 0 && pwd.length < 8) { setStatus("Home WiFi password must be at least 8 characters (or blank for an open network)", false); return; }
    const cur = await fetchJson("/api/wifi/sta");
    const ssid = cur && cur.ssid ? cur.ssid : "";
    const resp = await post("/api/wifi/sta", { ssid: ssid, password: pwd });
    if (!resp || !resp.ok) { setStatus("Failed to apply the home WiFi password", false); return; }
    staPwInput.value = "";
    staPwSection.style.display = "none";
    setStatus("Restored ✓ - connecting to home WiFi…", true);
    showNotification("Config imported");
  });
}

function showNotification(message, type = "success") {
  const notification = document.createElement("div");
  notification.textContent = message;
  notification.style.cssText = `
        position: fixed;
        top: 20px;
        left: 50%;
        transform: translateX(-50%);
        padding: 1rem 2rem;
        background: ${type === "error" ? "var(--danger)" : "var(--success)"};
        color: white;
        border-radius: 8px;
        z-index: 10000;
        font-weight: 600;
        box-shadow: 0 4px 12px rgba(0,0,0,0.3);
    `;

  document.body.appendChild(notification);

  setTimeout(() => {
    notification.style.transition = "opacity 0.3s";
    notification.style.opacity = "0";
    setTimeout(() => notification.remove(), 300);
  }, 3000);
}

/* ============================================================================
   Gauges & graphs
   ----------------------------------------------------------------------------
   Optional dial-gauge and chart views for the dashboard. Per-tile numeric vs.
   gauge choice, the engagement arc gauge, a rolling lock-response strip chart,
   the learn calibration chart and the read-only expert-map 3D surface. All
   drawn as hand-rolled SVG (no libraries) so the UI still ships from flash.
   ========================================================================= */

// Resolve the theme's CSS custom properties at runtime so string-built SVG
// (which does not honour var() in presentation attributes) still tracks the
// active theme instead of hardcoding hex.
let _themeCache = null;
function themeColors() {
  if (_themeCache) return _themeCache;
  const cs = getComputedStyle(document.documentElement);
  const v = (name, fb) => (cs.getPropertyValue(name).trim() || fb);
  _themeCache = {
    accent:  v("--accent",   "#24d1c4"),
    accent2: v("--accent-2", "#ffb02e"),
    danger:  v("--danger",   "#ff4d5e"),
    ok:      v("--ok",       "#3fd07f"),
    line:    v("--line",     "#24303b"),
    muted:   v("--muted",    "#7d8ea0"),
    text:    v("--text",     "#e6edf3"),
    panel:   v("--panel",    "#131a22"),
    panel2:  v("--panel-2",  "#182129"),
    bg:      v("--bg",       "#0b0f14"),
  };
  return _themeCache;
}

// Catalogue of tiles that can render as a dial gauge: id -> range/unit. The id
// matches the .gauge-value element the poll already writes, so the gauge reads
// its value straight from that text and needs no extra plumbing.
// Generations whose wheel speeds give per-corner slip: PQ Bremse_3 (V11.00.12) and MQB ESP_19
// (46 Land Rover: wheel speeds only give road speed, no per-corner slip - not listed, V11.00.13)
const SLIP_GENS = [1, 2, 4, 50, 51, 52, 60, 61]; // 60 = Magna classic (ESP_19), 61 = Magna CAN FD (ESC_51)
// "gens" = the generations that can fill that tile (V11.00.12); no list = every generation.
const tileForGen = (t) => !t.gens || t.gens.includes(_haldexGeneration);
const GAUGE_TILES = [
  { id: "speed",            label: "Speed",        min: 0, max: 260,  unit: "km/h" },
  { id: "throttle",         label: "Throttle",     min: 0, max: 100,  unit: "%" },
  { id: "rpm",              label: "RPM",          min: 0, max: 8000, unit: "rpm" },
  { id: "boost",            label: "Boost",        min: 0, max: 2500, unit: "mbar" },
  { id: "coolantTemp",      label: "Coolant Temp", min: 0, max: 150,  unit: "°C" },
  { id: "oilTemp",          label: "Oil Temp",     min: 0, max: 160,  unit: "°C" },
  { id: "haldexEngagement", label: "Engagement",   min: 0, max: 100,  unit: "%" },
  { id: "clutch1Report",    label: "Clutch 1",     min: 0, max: 255,  unit: "" },
  { id: "clutch2Report",    label: "Clutch 2",     min: 0, max: 255,  unit: "" },
  { id: "udsClutchTemp",    label: "Module Temp 2", min: 0, max: 150,  unit: "\u00b0C", gens: [50, 51, 52] },
  { id: "udsModuleTemp",    label: "Module Temp 1", min: 0, max: 150,  unit: "\u00b0C", gens: [50, 51, 52] },
  { id: "udsCoolingFinTemp",label: "Fin Temp",     min: 0, max: 150,  unit: "\u00b0C", gens: [50, 51, 52] },
  { id: "udsClutchCurrent", label: "Pump Cur.",    min: 0, max: 5,    unit: "A", gens: [50, 51, 52] },
  { id: "udsClutchPWM",     label: "Pump Duty",    min: 0, max: 100,  unit: "%", gens: [50, 51, 52] },
  { id: "udsClutchTorquePct", label: "Clutch Torque", min: 0, max: 100, unit: "%", gens: [50, 51, 52] },
  { id: "kwpPumpCurrent",   label: "Pump Cur.",    min: 0, max: 5,    unit: "A", gens: [2, 4] },
  { id: "magnaLockL",       label: "Left Lock",    min: 0, max: 100,  unit: "%", gens: MAGNA_GENS },
  { id: "magnaLockR",       label: "Right Lock",   min: 0, max: 100,  unit: "%", gens: MAGNA_GENS },
  { id: "magnaActTempL",    label: "Left Temp",    min: 0, max: 150,  unit: "\u00b0C", gens: MAGNA_GENS },
  { id: "magnaActTempR",    label: "Right Temp",   min: 0, max: 150,  unit: "\u00b0C", gens: MAGNA_GENS },
  { id: "magnaMotorA",      label: "Motor Cur.",   min: 0, max: 12,   unit: "A", gens: MAGNA_GENS },
  { id: "fordPumpCurrent",  label: "Pump Cur.",    min: 0, max: 7,    unit: "A", gens: [45] },
  { id: "fordValveCurrent", label: "Valve Cur.",   min: 0, max: 2,    unit: "A", gens: [45] },
  { id: "slipFL",           label: "Slip FL",      min: -50, max: 50, unit: "%", gens: SLIP_GENS },
  { id: "slipFR",           label: "Slip FR",      min: -50, max: 50, unit: "%", gens: SLIP_GENS },
  { id: "slipRL",           label: "Slip RL",      min: -50, max: 50, unit: "%", gens: SLIP_GENS },
  { id: "slipRR",           label: "Slip RR",      min: -50, max: 50, unit: "%", gens: SLIP_GENS },
];

// 270-degree dial geometry: a circle stroked over three quarters of its
// circumference, rotated so the gap sits at the bottom.
const TG_R = 40;
const TG_CIRC = 2 * Math.PI * TG_R;
const TG_ARC = TG_CIRC * 0.75;
const TG_GAP = TG_CIRC - TG_ARC;

const GAUGE_PREFS_KEY = "ohGaugePrefs";
// Showcase the feature on first load: live-data tiles and the engagement gauge
// default on, numbers everywhere else. All of it is per-tile revertible.
const GAUGE_DEFAULTS = {
  tiles: ["speed", "throttle", "rpm", "boost"],
  engagement: true,
  trace: true,
  liveRefreshMs: 500, // Live Data Refresh: 500 = same as the rest of the page (V11.00.4)
};

const LIVE_REFRESH_CHOICES = [500, 250, 200, 100]; // the rates offered in Display Options, in ms

let gaugePrefs = loadGaugePrefs();

function loadGaugePrefs() {
  try {
    const raw = localStorage.getItem(GAUGE_PREFS_KEY);
    if (raw) {
      const p = JSON.parse(raw);
      return {
        tiles: Array.isArray(p.tiles) ? p.tiles : GAUGE_DEFAULTS.tiles.slice(),
        engagement: p.engagement !== undefined ? !!p.engagement : GAUGE_DEFAULTS.engagement,
        trace: p.trace !== undefined ? !!p.trace : GAUGE_DEFAULTS.trace,
        liveRefreshMs: LIVE_REFRESH_CHOICES.includes(p.liveRefreshMs) ? p.liveRefreshMs : GAUGE_DEFAULTS.liveRefreshMs,
      };
    }
  } catch (e) {
    /* fall through to defaults */
  }
  return {
    tiles: GAUGE_DEFAULTS.tiles.slice(),
    engagement: GAUGE_DEFAULTS.engagement,
    trace: GAUGE_DEFAULTS.trace,
    liveRefreshMs: GAUGE_DEFAULTS.liveRefreshMs,
  };
}

function saveGaugePrefs() {
  try {
    localStorage.setItem(GAUGE_PREFS_KEY, JSON.stringify(gaugePrefs));
  } catch (e) {
    /* storage blocked - prefs just won't persist */
  }
}

// Inject the dial SVG (once) into a tile and remember its parts. Colours come
// from CSS classes so the DOM SVG tracks the theme via var() directly.
function ensureTileGauge(tile) {
  if (tile.querySelector(".tile-gauge")) return;
  const wrap = document.createElement("div");
  wrap.className = "tile-gauge";
  wrap.innerHTML =
    `<svg viewBox="0 0 100 100" aria-hidden="true">` +
    `<circle class="tg-track" cx="50" cy="50" r="${TG_R}" transform="rotate(135 50 50)" ` +
    `stroke-dasharray="${TG_ARC.toFixed(2)} ${TG_GAP.toFixed(2)}"/>` +
    `<circle class="tg-fill" cx="50" cy="50" r="${TG_R}" transform="rotate(135 50 50)" ` +
    `stroke-dasharray="0 ${TG_CIRC.toFixed(2)}"/>` +
    `<text class="tg-val" x="50" y="52" text-anchor="middle">--</text>` +
    `<text class="tg-unit" x="50" y="66" text-anchor="middle"></text>` +
    `<text class="tg-min" x="24" y="92" text-anchor="middle">0</text>` +
    `<text class="tg-max" x="76" y="92" text-anchor="middle">0</text>` +
    `</svg>`;
  tile.appendChild(wrap);
}

// Reflect gaugePrefs onto the DOM: toggle the .as-gauge class per tile and the
// engagement gauge / bar / trace visibility.
function applyGaugePrefs() {
  GAUGE_TILES.forEach((t) => {
    const el = document.getElementById(t.id);
    if (!el) return;
    const tile = el.closest(".gauge");
    if (!tile) return;
    ensureTileGauge(tile);
    const on = gaugePrefs.tiles.includes(t.id) && tileForGen(t);
    tile.classList.toggle("as-gauge", on);
    if (on) {
      const unitEl = tile.querySelector(".tg-unit");
      if (unitEl) unitEl.textContent = t.unit;
      const minEl = tile.querySelector(".tg-min");
      const maxEl = tile.querySelector(".tg-max");
      if (minEl) minEl.textContent = t.min;
      if (maxEl) maxEl.textContent = t.max;
    }
  });

  const gWrap = document.getElementById("engagementGaugeWrap");
  const bWrap = document.getElementById("engagementBarWrap");
  if (gWrap) gWrap.style.display = gaugePrefs.engagement ? "" : "none";
  if (bWrap) bWrap.style.display = gaugePrefs.engagement ? "none" : "";

  const tWrap = document.getElementById("lockTraceWrap");
  if (tWrap) tWrap.style.display = gaugePrefs.trace ? "" : "none";
}

// Redraw every tile currently in gauge mode from the value the poll just wrote.
function updateTileGauges() {
  GAUGE_TILES.forEach((t) => {
    const el = document.getElementById(t.id);
    if (!el) return;
    const tile = el.closest(".gauge");
    if (!tile || !tile.classList.contains("as-gauge")) return;
    const raw = parseFloat(el.textContent);
    const valEl = tile.querySelector(".tg-val");
    const fillEl = tile.querySelector(".tg-fill");
    if (!valEl || !fillEl) return;
    // Mirror any numeric test/warn highlight onto the gauge.
    const gaugeWrap = tile.querySelector(".tile-gauge");
    if (gaugeWrap) gaugeWrap.classList.toggle("warn", el.style.color === "orange");
    if (Number.isNaN(raw)) {
      valEl.textContent = "--";
      fillEl.style.strokeDasharray = `0 ${TG_CIRC.toFixed(2)}`;
      return;
    }
    valEl.textContent = el.textContent;
    // Grow a single arc from the start up to the value (do NOT animate offset,
    // which would just rotate the whole 3/4 ring instead of filling it).
    const frac = Math.max(0, Math.min(1, (raw - t.min) / (t.max - t.min || 1)));
    fillEl.style.strokeDasharray = `${(TG_ARC * frac).toFixed(2)} ${TG_CIRC.toFixed(2)}`;
  });
}

// The value a Basic-tab slider is set to, as " (20 km/h)", or "" if the
// slider isn't on the page.
function lockGateLimitText(sliderId, unit) {
  const slider = document.getElementById(sliderId);
  if (!slider || slider.value === "") {
    return "";
  }
  return " (" + slider.value + unit + ")";
}

// One reason from the dashboard's lockGateReasons list, in plain words.
function lockGateReasonText(reason) {
  if (reason === "throttle") {
    return 'throttle is below "Minimum Throttle Before Lock"' + lockGateLimitText("disableThrottleRange", "%");
  } else if (reason === "underSpeed") {
    return 'speed is below "Disengage Under Speed"' + lockGateLimitText("disengageUnderSpeedRange", " km/h");
  } else if (reason === "aboveSpeed") {
    return 'speed is above "Disengage Above Speed"' + lockGateLimitText("disengageAboveSpeedRange", " km/h");
  } else if (reason === "handbrake") {
    return 'the handbrake is on ("Follow Handbrake")';
  } else if (reason === "abs") {
    return 'the ABS is braking ("Follow ABS")';
  }
  return reason; // a reason this page doesn't know yet: show it as sent
}

// One Haldex health bit as "On" / "Off", or "--" when there's no data or this
// generation's feedback doesn't carry health bits we know (V11.00.0).
function healthOnOff(value, supported) {
  if (supported === false) {
    return "--";
  }
  if (value === undefined || value === null) {
    return "--";
  }
  if (value) {
    return "On";
  }
  return "Off";
}

// The Haldex's own warnings (V11.00.0), named in plain words. These come from
// the unit itself - over-temperature, faults, limp - and are never hidden.
function haldexWarningText(warning) {
  if (warning === "fault") {
    return "the Haldex reports a fault (clutch / pump / valve)";
  } else if (warning === "plausibility") {
    return "the Haldex reports a signal plausibility fault";
  } else if (warning === "overTemp") {
    return "over-temperature protection is active - the Haldex is pulling the clutch back to cool down";
  } else if (warning === "limp") {
    return "the Haldex is in limp mode";
  } else if (warning === "lamp") {
    return "the Haldex is asking for the AWD warning lamp";
  } else if (warning === "tempSensor") {
    return "the Haldex temperature sensor has failed";
  } else if (warning === "faultStored") {
    return "a fault is stored in the Haldex (scan it with VCDS / ODIS)";
  } else if (warning === "kugaIs9V4N") {
    return "this Kuga unit is a 9V4N - tick \"9V4N unit\" in Settings (above 71 % it opens fully)";
  } else if (warning === "kugaIs8V41") {
    return "this Kuga unit is an 8V41 - untick \"9V4N unit\" in Settings";
  }
  return warning; // a warning this page doesn't know yet: show it as sent
}

// Show or hide the red Haldex Warning card on the dashboard.
function updateHaldexWarnings(data) {
  const card = document.getElementById("haldexWarningCard");
  const text = document.getElementById("haldexWarningText");
  if (!card || !text) {
    return;
  }

  let warnings = [];
  if (Array.isArray(data.haldexWarnings)) {
    warnings = data.haldexWarnings;
  }

  if (warnings.length === 0) {
    card.hidden = true;
    text.textContent = "";
    return;
  }

  const parts = [];
  for (let i = 0; i < warnings.length; i++) {
    parts.push(haldexWarningText(warnings[i]));
  }
  let message = parts.join("; ") + ".";
  if (data.haldexTempC !== null && data.haldexTempC !== undefined) {
    message = message + " Haldex temperature " + data.haldexTempC + " °C.";
  }
  text.textContent = message.charAt(0).toUpperCase() + message.slice(1);
  card.hidden = false;
}

// Under the Haldex Engagement figures, say which speed / throttle setting is
// holding lock at 0% (V10.00.2, from PR #54). Since 9.00.0 these settings cut
// lock in every mode, force triggers included, so an old non-zero setting
// could look like "FWD in every mode". Hidden when nothing is blocking.
function updateLockGateHint(data) {
  const hint = document.getElementById("lockGateHint");
  if (!hint) {
    return;
  }

  let reasons = [];
  if (Array.isArray(data.lockGateReasons)) {
    reasons = data.lockGateReasons;
  }

  if (!data.lockGated || reasons.length === 0) {
    hint.hidden = true;
    hint.textContent = "";
    return;
  }

  const parts = [];
  let hasSpeedOrThrottleLimit = false; // only those three can be turned off on the Basic tab
  for (let i = 0; i < reasons.length; i++) {
    parts.push(lockGateReasonText(reasons[i]));
    if (reasons[i] === "throttle" || reasons[i] === "underSpeed" || reasons[i] === "aboveSpeed") {
      hasSpeedOrThrottleLimit = true;
    }
  }
  let message = "Lock is being held at 0% because " + parts.join(" and ") + ".";
  if (hasSpeedOrThrottleLimit) {
    message = message + " Set that limit to 0 on the Basic tab to turn the cut-off off.";
  }
  hint.textContent = message;
  hint.hidden = false;
}

// Semi-circular engagement gauge: the fill sweeps with ACTUAL engagement, the
// tick marks the TARGET, so the lag between them reads at a glance.
const EG_ARC_LEN = Math.PI * 80; // 180-degree track length (radius 80)
function updateEngagementGauge(target, actual, instant) {
  const fill = document.getElementById("gaugeArcFill");
  const tick = document.getElementById("gaugeTargetTick");
  const val = document.getElementById("gaugeCenterValue");
  if (!fill) return;
  const a = actual === null || actual === undefined ? 0 : Math.max(0, Math.min(100, Number(actual) || 0));
  // `instant` writes the arc without the CSS transition - used for the very
  // first draw, where the path is otherwise fully stroked and animates to
  // empty before anything has even loaded.
  if (instant) fill.style.transition = "none";
  fill.style.strokeDasharray = EG_ARC_LEN.toFixed(2);
  fill.style.strokeDashoffset = (EG_ARC_LEN * (1 - a / 100)).toFixed(2);
  if (instant) { void fill.getBoundingClientRect(); fill.style.transition = ""; }
  if (val) val.textContent = actual === null || actual === undefined ? "--" : Math.round(a);
  if (tick) {
    if (target === null || target === undefined || Number.isNaN(Number(target))) {
      tick.setAttribute("visibility", "hidden");
    } else {
      const tgt = Math.max(0, Math.min(100, Number(target)));
      tick.setAttribute("transform", `rotate(${tgt * 1.8} 100 100)`);
      tick.setAttribute("visibility", "visible");
    }
  }
}

// ---- Intro needle sweep -------------------------------------------------
// One slow, deliberate 0 -> 100 -> live sweep of the engagement arc and any
// tiles in gauge mode, like a cluster on ignition. It is the LAST thing to
// happen on page load: it waits for the window to finish loading and for the
// first dashboard poll to land, so it settles on the real value rather than
// an empty arc. While it runs, live polls are held back (the latest one is
// kept and applied at the end) so the two never fight over the same stroke.
const SWEEP_UP_MS = 900;    // 0 -> 100
const SWEEP_DOWN_MS = 800;  // 100 -> live value
const SWEEP_WAIT_MS = 4000; // give up waiting for the first poll after this
const introSweep = { active: false, pending: null };
let firstStatusResolve = null;
const firstStatus = new Promise((resolve) => { firstStatusResolve = resolve; });

function startIntroSweep() {
  introSweep.active = true; // hold the gauges still until we sweep
  const loaded = new Promise((resolve) => {
    if (document.readyState === "complete") resolve();
    else window.addEventListener("load", resolve, { once: true });
  });
  const firstOrTimeout = Promise.race([firstStatus, new Promise((r) => setTimeout(() => r(null), SWEEP_WAIT_MS))]);
  Promise.all([loaded, firstOrTimeout]).then(([, data]) => runIntroSweep(data));
}

function runIntroSweep(data) {
  const fill = document.getElementById("gaugeArcFill");
  const tick = document.getElementById("gaugeTargetTick");
  const arcOn = !!fill && gaugePrefs.engagement;

  // Tiles currently drawn as gauges, with the fraction each should land on.
  const tiles = [];
  GAUGE_TILES.forEach((t) => {
    const el = document.getElementById(t.id);
    const tile = el && el.closest(".gauge");
    if (!tile || !tile.classList.contains("as-gauge")) return;
    const fillEl = tile.querySelector(".tg-fill");
    if (!fillEl) return;
    const raw = parseFloat(el.textContent);
    const end = Number.isNaN(raw) ? 0 : Math.max(0, Math.min(1, (raw - t.min) / (t.max - t.min || 1)));
    tiles.push({ fillEl, end });
  });

  const finish = () => {
    introSweep.active = false;
    if (fill) fill.style.transition = "";
    tiles.forEach((t) => { t.fillEl.style.transition = ""; });
    const d = introSweep.pending || data || {};
    introSweep.pending = null;
    updateEngagementGauge(d.lockTarget ?? null, d.lockActual ?? null);
    updateTileGauges();
  };
  if (!arcOn && !tiles.length) { finish(); return; }

  const live = introSweep.pending || data || {};
  const a = live.lockActual === null || live.lockActual === undefined ? 0 : Math.max(0, Math.min(100, Number(live.lockActual) || 0));
  const arcEnd = a / 100;

  // Drive the strokes by hand: the CSS transition would smear every frame.
  if (arcOn) { fill.style.transition = "none"; fill.style.strokeDasharray = EG_ARC_LEN.toFixed(2); }
  if (tick) tick.setAttribute("visibility", "hidden");
  tiles.forEach((t) => { t.fillEl.style.transition = "none"; });

  const easeInOut = (x) => (x < 0.5 ? 4 * x * x * x : 1 - Math.pow(-2 * x + 2, 3) / 2);
  const paint = (frac, tileScale) => {
    if (arcOn) fill.style.strokeDashoffset = (EG_ARC_LEN * (1 - frac)).toFixed(2);
    tiles.forEach((t) => {
      const f = tileScale === null ? frac : t.end + (1 - t.end) * tileScale;
      t.fillEl.style.strokeDasharray = `${(TG_ARC * f).toFixed(2)} ${TG_CIRC.toFixed(2)}`;
    });
  };

  const t0 = performance.now();
  const frame = (now) => {
    const t = now - t0;
    if (t < SWEEP_UP_MS) {
      paint(easeInOut(t / SWEEP_UP_MS), null);
    } else if (t < SWEEP_UP_MS + SWEEP_DOWN_MS) {
      // 1 -> end, each gauge to its own value
      const k = 1 - easeInOut((t - SWEEP_UP_MS) / SWEEP_DOWN_MS);
      paint(arcEnd + (1 - arcEnd) * k, k);
    } else {
      paint(arcEnd, 0);
      finish();
      return;
    }
    requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
}

// ---- Live lock-response trace ----------------------------------------------
// Rolling time-history of lock target vs actual engagement; poll-fed so no
// extra device load. A missing value breaks its line rather than plotting 0.
const TRACE_WINDOW_MS = 15000;
const lockTrace = [];

function resetLockTrace() {
  lockTrace.length = 0;
  renderLockTrace(Date.now());
}

// left / right (V12.00.0): the Magna's two clutch halves; undefined on every other generation
let lockTraceSplit = false; // the last sample carried left / right: draw them instead of "actual"
function pushLockSample(target, actual, now, left, right) {
  const num = (v) => v !== undefined && v !== null && Number.isFinite(Number(v));
  const clamp = (v) => (num(v) ? Math.max(0, Math.min(100, Number(v))) : null);
  const split = left !== undefined || right !== undefined;
  if (split !== lockTraceSplit) {
    lockTraceSplit = split;
    lockTrace.length = 0; // generation changed: start the graph again
    const title = document.getElementById("lockTraceTitle");
    if (title) {
      title.innerHTML = split
        ? 'Lock response (last 15s) — <span class="chart-key actual">left</span> / <span class="chart-key right">right</span> vs <span class="chart-key target">target</span>'
        : 'Lock response (last 15s) — <span class="chart-key actual">actual</span> vs <span class="chart-key target">target</span>';
    }
  }
  if (!num(target) && !num(actual) && !num(left) && !num(right)) return;
  const t = clamp(target);
  const a = split ? clamp(left) : clamp(actual);
  lockTrace.push({ t: now, target: t, actual: a, right: split ? clamp(right) : null });
  const cutoff = now - TRACE_WINDOW_MS;
  let firstKept = 0;
  while (firstKept < lockTrace.length - 1 && lockTrace[firstKept + 1].t < cutoff) firstKept++;
  if (firstKept > 0) lockTrace.splice(0, firstKept);
}

function renderLockTrace(now) {
  const svg = document.getElementById("lockTraceSvg");
  if (!svg) return;
  const c = themeColors();
  const W = 320, H = 150;
  const padL = 26, padR = 6, padT = 8, padB = 18;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;
  const baseY = padT + plotH;
  const windowStart = now - TRACE_WINDOW_MS;
  const xPix = (t) => Math.max(padL, Math.min(W - padR, padL + ((t - windowStart) / TRACE_WINDOW_MS) * plotW));
  const yPix = (v) => padT + (1 - Math.max(0, Math.min(100, Number(v) || 0)) / 100) * plotH;

  let out = "";
  for (let g = 0; g <= 100; g += 25) {
    const y = yPix(g);
    out += `<line x1="${padL}" y1="${y.toFixed(1)}" x2="${W - padR}" y2="${y.toFixed(1)}" stroke="${c.line}" stroke-width="0.5"/>`;
    out += `<text x="${padL - 4}" y="${(y + 3).toFixed(1)}" fill="${c.muted}" font-size="8" text-anchor="end">${g}</text>`;
  }
  out += `<text x="${padL}" y="${H - 5}" fill="${c.muted}" font-size="8" text-anchor="start">-15s</text>`;
  out += `<text x="${W - padR}" y="${H - 5}" fill="${c.muted}" font-size="8" text-anchor="end">now</text>`;

  const pts = lockTrace;
  if (pts.length >= 2) {
    let aSeg = [];
    const flushActual = () => {
      if (aSeg.length >= 2) {
        const line = aSeg.map((p) => `${xPix(p.t).toFixed(1)},${yPix(p.actual).toFixed(1)}`).join(" ");
        const x0 = xPix(aSeg[0].t).toFixed(1);
        const xN = xPix(aSeg[aSeg.length - 1].t).toFixed(1);
        out += `<polygon points="${x0},${baseY.toFixed(1)} ${line} ${xN},${baseY.toFixed(1)}" fill="${c.accent}" fill-opacity="0.15" stroke="none"/>`;
        out += `<polyline points="${line}" fill="none" stroke="${c.accent}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>`;
      }
      aSeg = [];
    };
    for (const p of pts) {
      if (p.actual === null) { flushActual(); continue; }
      aSeg.push(p);
    }
    flushActual();

    // Magna right half (V12.00.0): a second solid line, no fill
    if (lockTraceSplit) {
      let rSeg = "";
      const flushRight = () => {
        if (rSeg.trim().split(" ").length >= 2) out += `<polyline points="${rSeg.trim()}" fill="none" stroke="${c.ok}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>`;
        rSeg = "";
      };
      for (const p of pts) {
        if (p.right === null || p.right === undefined) { flushRight(); continue; }
        rSeg += `${xPix(p.t).toFixed(1)},${yPix(p.right).toFixed(1)} `;
      }
      flushRight();
    }

    let seg = "";
    for (const p of pts) {
      if (p.target === null) {
        if (seg.trim()) { out += `<polyline points="${seg.trim()}" fill="none" stroke="${c.accent2}" stroke-width="1.5" stroke-dasharray="4 3" stroke-linejoin="round"/>`; seg = ""; }
        continue;
      }
      seg += `${xPix(p.t).toFixed(1)},${yPix(p.target).toFixed(1)} `;
    }
    if (seg.trim()) out += `<polyline points="${seg.trim()}" fill="none" stroke="${c.accent2}" stroke-width="1.5" stroke-dasharray="4 3" stroke-linejoin="round"/>`;
  }
  svg.innerHTML = out;
}

// ---- Learn Haldex calibration chart ----------------------------------------
// X = commanded correction factor (0..100%), Y = measured engagement (0..100%),
// with a 1:1 reference diagonal. Render-only from the learn table; hidden until
// the device returns one.
function renderLearnChart(table) {
  const wrap = document.getElementById("learnChartWrap");
  const svg = document.getElementById("learnChartSvg");
  if (!svg || !wrap) return;
  if (!Array.isArray(table) || table.length < 2) {
    wrap.style.display = "none";
    svg.innerHTML = "";
    return;
  }
  wrap.style.display = "";
  const c = themeColors();
  const W = 320, H = 200;
  const padL = 26, padR = 8, padT = 8, padB = 20;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;
  const n = table.length;
  const xOf = (cf) => padL + (Math.max(0, Math.min(100, cf)) / 100) * plotW;
  const yOf = (eng) => padT + (1 - Math.max(0, Math.min(100, eng)) / 100) * plotH;

  let out = "";
  for (let g = 0; g <= 100; g += 25) {
    const y = yOf(g);
    out += `<line x1="${padL}" y1="${y.toFixed(1)}" x2="${(W - padR).toFixed(1)}" y2="${y.toFixed(1)}" stroke="${c.line}" stroke-width="0.5"/>`;
    out += `<text x="${(padL - 4).toFixed(1)}" y="${(y + 3).toFixed(1)}" fill="${c.muted}" font-size="8" text-anchor="end">${g}</text>`;
    const x = xOf(g);
    out += `<text x="${x.toFixed(1)}" y="${H - 6}" fill="${c.muted}" font-size="8" text-anchor="middle">${g}</text>`;
  }
  out += `<line x1="${xOf(0).toFixed(1)}" y1="${yOf(0).toFixed(1)}" x2="${xOf(100).toFixed(1)}" y2="${yOf(100).toFixed(1)}" stroke="${c.muted}" stroke-width="1" stroke-dasharray="4 3"/>`;

  let line = "";
  for (let i = 0; i < n; i++) {
    const cf = (i / (n - 1)) * 100;
    const eng = Number(table[i]) || 0;
    line += `${xOf(cf).toFixed(1)},${yOf(eng).toFixed(1)} `;
  }
  out += `<polyline points="${line.trim()}" fill="none" stroke="${c.accent}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>`;
  svg.innerHTML = out;
}

// ---- Expert map 3D surface (read-only) -------------------------------------
// Isometric render of currentLock: speed/throttle on the ground, lock % as
// height, shaded on the editor heat ramp, with a live operating-point dot.
let tuneProject = null;

function heatRGB(frac) {
  const stops = [
    [16, 185, 129],
    [245, 158, 11],
    [220, 38, 38],
  ];
  const f = Math.min(1, Math.max(0, frac));
  const pos = f * (stops.length - 1);
  const i = Math.min(stops.length - 2, Math.floor(pos));
  const t = pos - i;
  const mix = stops[i].map((cc, k) => Math.round(cc + (stops[i + 1][k] - cc) * t));
  return `${mix[0]},${mix[1]},${mix[2]}`;
}

function fracIndex(value, header) {
  if (value <= header[0]) return 0;
  const last = header.length - 1;
  if (value >= header[last]) return last;
  for (let i = 0; i < last; i++) {
    if (value < header[i + 1]) return i + (value - header[i]) / (header[i + 1] - header[i]);
  }
  return last;
}

function drawTuneChart() {
  const host = document.getElementById("tuneChart");
  if (!host) return;
  if (!Array.isArray(currentLock) || !Array.isArray(speedHeader) || !Array.isArray(throttleHeader)) return;
  const c = themeColors();
  // V11.00.12: a PT cell is drawn on the floor (it asks for no number), in the dark shade
  const lv = (r, col) => (currentPT[r] && currentPT[r][col] ? 0 : currentLock[r][col]);
  const isPT = (r, col) => !!(currentPT[r] && currentPT[r][col]);
  const cols = speedHeader.length;
  const rows = throttleHeader.length;
  const W = 340, H = 250;
  const yaw = -30 * Math.PI / 180;
  const pitch = 26 * Math.PI / 180;
  const sinYaw = Math.sin(yaw), cosYaw = Math.cos(yaw);
  const sinPit = Math.sin(pitch), cosPit = Math.cos(pitch);
  const midC = (cols - 1) / 2, midR = (rows - 1) / 2;
  const heightUnits = (cols - 1) * 0.6;
  const camDist = (cols - 1) * 2.4;

  const world = (col, row, lock) => {
    const gx = col - midC;
    const gy = row - midR;
    const gz = (lock / 100) * heightUnits;
    const x = gx * cosYaw + gy * sinYaw;
    const y = -gx * sinYaw + gy * cosYaw;
    const up = gz * cosPit + y * sinPit;
    const depth = y * cosPit - gz * sinPit;
    const persp = camDist / (camDist + depth);
    return { x: x * persp, y: -up * persp, depth };
  };

  // Framed on the whole 0-100 % box (its 8 corners), not on the current heights,
  // so the view doesn't rescale while a point is being dragged.
  const pts = [];
  [0, 100].forEach((lock) => pts.push(world(0, 0, lock), world(cols - 1, 0, lock), world(0, rows - 1, lock), world(cols - 1, rows - 1, lock)));
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  pts.forEach((p) => {
    if (p.x < minX) minX = p.x;
    if (p.x > maxX) maxX = p.x;
    if (p.y < minY) minY = p.y;
    if (p.y > maxY) maxY = p.y;
  });
  const mX = 16, mTop = 12, mBot = 30;
  const scale = Math.min((W - 2 * mX) / (maxX - minX || 1), (H - mTop - mBot) / (maxY - minY || 1));
  const ox = (W - (maxX - minX) * scale) / 2 - minX * scale;
  const oy = mTop - minY * scale;
  tuneProject = (col, r, lock) => {
    const w = world(col, r, lock);
    return { x: ox + w.x * scale, y: oy + w.y * scale };
  };

  let svg = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="Lock map surface">`;
  const facets = [];
  for (let r = 0; r < rows - 1; r++) {
    for (let col = 0; col < cols - 1; col++) {
      const depth = (world(col, r, lv(r, col)).depth +
        world(col + 1, r, lv(r, col + 1)).depth +
        world(col, r + 1, lv(r + 1, col)).depth +
        world(col + 1, r + 1, lv(r + 1, col + 1)).depth) / 4;
      facets.push({ r, col, depth });
    }
  }
  facets.sort((a, b) => b.depth - a.depth);
  facets.forEach(({ r, col }) => {
    const corners = [[r, col], [r, col + 1], [r + 1, col + 1], [r + 1, col]];
    const poly = corners.map(([rr, cc]) => {
      const p = tuneProject(cc, rr, lv(rr, cc));
      return `${p.x.toFixed(1)},${p.y.toFixed(1)}`;
    }).join(" ");
    const avg = (lv(r, col) + lv(r, col + 1) + lv(r + 1, col) + lv(r + 1, col + 1)) / 4;
    const touchesPT = corners.some(([rr, cc]) => isPT(rr, cc));
    const fill = touchesPT ? "70,76,84" : heatRGB(avg / 100); // greyed next to a PT point
    svg += `<polygon points="${poly}" fill="rgb(${fill})" fill-opacity="0.55" stroke="rgba(0,0,0,0.7)" stroke-width="0.5" stroke-linejoin="round"/>`;
  });

  const floorPt = (col, r) => tuneProject(col, r, 0);
  const fc = {
    near: floorPt(0, rows - 1),
    right: floorPt(cols - 1, rows - 1),
    back: floorPt(cols - 1, 0),
    left: floorPt(0, 0),
  };
  const floorLine = (pa, pb) => `<line x1="${pa.x.toFixed(1)}" y1="${pa.y.toFixed(1)}" x2="${pb.x.toFixed(1)}" y2="${pb.y.toFixed(1)}" stroke="${c.muted}" stroke-width="1"/>`;
  svg += floorLine(fc.left, fc.back) + floorLine(fc.back, fc.right) + floorLine(fc.right, fc.near) + floorLine(fc.near, fc.left);

  const speedMid = tuneProject((cols - 1) / 2, rows - 1, 0);
  const throttleMid = tuneProject(cols - 1, (rows - 1) / 2, 0);
  svg += `<text x="${speedMid.x.toFixed(1)}" y="${(speedMid.y + 16).toFixed(1)}" text-anchor="middle" font-size="8" font-weight="700" fill="${c.muted}">SPEED (KM/H)</text>`;
  svg += `<text x="${(throttleMid.x + 6).toFixed(1)}" y="${(throttleMid.y + 14).toFixed(1)}" text-anchor="start" font-size="8" font-weight="700" fill="${c.muted}">THROTTLE (%)</text>`;

  // the grid points you can hold and drag (V11.00.12)
  tuneNodes = [];
  for (let r = 0; r < rows; r++) {
    for (let col = 0; col < cols; col++) {
      const p = tuneProject(col, r, lv(r, col));
      tuneNodes.push({ r, c: col, x: p.x, y: p.y, depth: world(col, r, lv(r, col)).depth });
      const active = tuneDragNode && tuneDragNode.r === r && tuneDragNode.c === col;
      if (active) {
        svg += `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="6" fill="${c.accent}" stroke="${c.text}" stroke-width="1.5"/>`;
        svg += `<text x="${p.x.toFixed(1)}" y="${(p.y - 10).toFixed(1)}" text-anchor="middle" font-size="10" font-weight="700" fill="${c.text}">${currentLock[r][col]}%</text>`;
      } else if (isPT(r, col)) {
        svg += `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="2.6" fill="rgb(70,76,84)" stroke="${c.muted}" stroke-width="0.6"/>`;
      } else {
        svg += `<circle cx="${p.x.toFixed(1)}" cy="${p.y.toFixed(1)}" r="2.2" fill="${c.text}" fill-opacity="0.35"/>`;
      }
    }
  }

  svg += `<line id="chartMarkerStem" stroke="${c.text}" stroke-width="1" stroke-dasharray="2 2" visibility="hidden"/>`;
  svg += `<circle id="chartMarker" r="4" fill="${c.danger}" stroke="${c.text}" stroke-width="1.5" visibility="hidden"/>`;
  svg += `</svg>`;
  chartLayer(host).innerHTML = svg; // keeps the drag overlay (attachCurveDrag)

  const legend = document.getElementById("tuneChartLegend");
  if (legend) {
    legend.innerHTML =
      `<div class="chart-legend-caption">Lock % (surface height &amp; colour)</div>` +
      `<div class="chart-legend-bar" style="background:linear-gradient(90deg, rgb(${heatRGB(0)}), rgb(${heatRGB(0.5)}), rgb(${heatRGB(1)}))"></div>` +
      `<div class="chart-legend-scale"><span>0</span><span>50</span><span>100</span></div>`;
  }
  updateChartMarker();
}

function updateChartMarker() {
  const marker = document.getElementById("chartMarker");
  const stem = document.getElementById("chartMarkerStem");
  if (!marker || !tuneProject || !lastDashData) return;
  const speed = Number(lastDashData.speed);
  const throttle = Number(lastDashData.throttle);
  if (Number.isNaN(speed) || Number.isNaN(throttle)) {
    marker.setAttribute("visibility", "hidden");
    if (stem) stem.setAttribute("visibility", "hidden");
    return;
  }
  const col = fracIndex(speed, speedHeader);
  const r = fracIndex(throttle, throttleHeader);
  const c0 = Math.floor(col), c1 = Math.min(speedHeader.length - 1, c0 + 1), tc = col - c0;
  const r0 = Math.floor(r), r1 = Math.min(throttleHeader.length - 1, r0 + 1), tr = r - r0;
  const lerp = (a, b, t) => a + (b - a) * t;
  const blend = (q00, q10, q01, q11) => ({
    x: lerp(lerp(q00.x, q10.x, tc), lerp(q01.x, q11.x, tc), tr),
    y: lerp(lerp(q00.y, q10.y, tc), lerp(q01.y, q11.y, tc), tr),
  });
  const corner = (cc, rr) => tuneProject(cc, rr, currentPT[rr] && currentPT[rr][cc] ? 0 : currentLock[rr][cc]);
  const top = blend(corner(c0, r0), corner(c1, r0), corner(c0, r1), corner(c1, r1));
  const floor = (cc, rr) => tuneProject(cc, rr, 0);
  const foot = blend(floor(c0, r0), floor(c1, r0), floor(c0, r1), floor(c1, r1));
  marker.setAttribute("cx", top.x.toFixed(1));
  marker.setAttribute("cy", top.y.toFixed(1));
  marker.setAttribute("visibility", "visible");
  if (stem) {
    stem.setAttribute("x1", foot.x.toFixed(1));
    stem.setAttribute("y1", foot.y.toFixed(1));
    stem.setAttribute("x2", top.x.toFixed(1));
    stem.setAttribute("y2", top.y.toFixed(1));
    stem.setAttribute("visibility", "visible");
  }
}

// Snapshot of the last poll so the 3D surface dot can move without a full poll.
let lastDashData = null;

// Build the per-tile gauge customizer and apply the saved preferences.
function initGaugeUI() {
  const host = document.getElementById("gaugeCustomizer");
  if (host) {
    host.innerHTML = "";
    GAUGE_TILES.filter(tileForGen).forEach((t) => { // only what this generation can show (V11.00.12)
      const label = document.createElement("label");
      label.className = "tile-opt";
      const cb = document.createElement("input");
      cb.type = "checkbox";
      cb.checked = gaugePrefs.tiles.includes(t.id);
      cb.addEventListener("change", () => {
        const set = new Set(gaugePrefs.tiles);
        if (cb.checked) set.add(t.id); else set.delete(t.id);
        gaugePrefs.tiles = [...set];
        saveGaugePrefs();
        applyGaugePrefs();
      });
      const span = document.createElement("span");
      span.textContent = t.label;
      label.appendChild(cb);
      label.appendChild(span);
      host.appendChild(label);
    });
  }

  const engCb = document.getElementById("optEngagementGauge");
  if (engCb) {
    engCb.checked = gaugePrefs.engagement;
    engCb.addEventListener("change", () => {
      gaugePrefs.engagement = engCb.checked;
      saveGaugePrefs();
      applyGaugePrefs();
    });
  }
  const traceCb = document.getElementById("optLockTrace");
  if (traceCb) {
    traceCb.checked = gaugePrefs.trace;
    traceCb.addEventListener("change", () => {
      gaugePrefs.trace = traceCb.checked;
      saveGaugePrefs();
      applyGaugePrefs();
    });
  }
  const liveRefreshSelect = document.getElementById("optLiveRefresh");
  if (liveRefreshSelect) {
    liveRefreshSelect.value = String(gaugePrefs.liveRefreshMs);
    liveRefreshSelect.addEventListener("change", () => {
      gaugePrefs.liveRefreshMs = Number(liveRefreshSelect.value);
      saveGaugePrefs();
      startLiveRefresh(); // switch to the new rate straight away
    });
  }

  applyGaugePrefs();
  renderLockTrace(Date.now());
  updateEngagementGauge(null, null, true); // empty arc, drawn instantly - the intro sweep starts from here
}

// ---- Fault codes (V11.00.5): read / clear the Haldex module's own codes ----
let _dtcPollTimer = null;

function dtcEscape(text) {
  return String(text || "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
}

function dtcRender(data) {
  if (!data) return;
  const proto = document.getElementById("dtcProtocol");
  const status = document.getElementById("dtcStatus");
  const list = document.getElementById("dtcList");
  const readBtn = document.getElementById("dtcReadBtn");
  const clearBtn = document.getElementById("dtcClearBtn");
  if (proto) proto.textContent = data.supported ? data.protocol : "not available for this generation";
  const busy = data.state === "busy";
  if (readBtn) readBtn.disabled = busy || !data.supported;
  if (clearBtn) clearBtn.disabled = busy || !data.supported;
  if (status) {
    if (busy) status.textContent = data.action === "clear" ? "Clearing..." : "Reading...";
    else if (data.state === "idle") status.textContent = data.supported ? "Not read yet." : "Not available for this generation yet.";
    else if (data.state === "error") status.textContent = "Failed: " + (data.message || "no answer");
    else if (data.codes && data.codes.length) status.textContent = data.codes.length + " fault code" + (data.codes.length > 1 ? "s" : "") + " stored:";
    else status.textContent = data.message || "No fault codes stored";
  }
  if (list) {
    if (data.state === "done" && data.codes && data.codes.length) {
      list.innerHTML = data.codes.map((c) =>
        '<div class="diag-item"><span class="diag-label">' + dtcEscape(c.code) + '</span><span class="diag-value">' + dtcEscape(c.detail || "") + "</span></div>").join("");
    } else if (!busy) {
      list.innerHTML = "";
    }
  }
}

async function dtcRefresh() {
  const data = await fetchJson("/api/dtc");
  dtcRender(data);
  if (data && data.state === "busy") {
    clearTimeout(_dtcPollTimer);
    _dtcPollTimer = setTimeout(dtcRefresh, 400);
  }
  return data;
}

async function dtcStart(action) {
  if (action === "clear" && !confirm("Clear the Haldex module's fault codes?")) return;
  const r = await fetchJson("/api/dtc/" + action, { method: "POST" });
  if (r && r.ok === false && r.error) showNotification(r.error, "error");
  await dtcRefresh();
  if (action === "clear") setTimeout(() => dtcStart("read"), 1500); // show what is left (some codes come straight back)
}

// ---- Magna TorquSplit card (V12.00.0) ----

function magnaHalfText(name, h) {
  if (!h || !h.present) return name + ": no reply";
  if (h.pct === null || h.pct === undefined) return name + ": open";
  return name + ": " + h.pct + " % (~" + h.nm + " Nm)";
}

function magnaRender(data) {
  const live = document.getElementById("magnaLive");
  if (live) live.textContent = data ? magnaHalfText("Left", data.left) + " \u00b7 " + magnaHalfText("Right", data.right) : "Left: -- \u00b7 Right: --";
  // V12.00.3: identification + the VINs (the unit only ever gets its own VIN, never the car's)
  const idLine = document.getElementById("magnaIdLine");
  if (idLine) {
    const t = { probing: "Unit: looking for it - nothing is sent until it answers",
                found: "Unit: found (" + (data && data.generation === 61 ? "CAN FD" : "CAN") + ")",
                needsFd: "Unit: runs CAN FD - needs the CAN FD board (nothing sent)" };
    idLine.textContent = data && t[data.id] ? t[data.id] : "Unit: --";
  }
  const vinLine = document.getElementById("magnaVinLine");
  if (vinLine) {
    if (!data) vinLine.textContent = "VIN: --";
    else {
      const l = data.vinLeft || "blank", r = data.vinRight || "blank";
      let v = (data.vinLeft && data.vinLeft === data.vinRight) ? "Unit VIN: " + data.vinLeft : "Unit VIN: L " + l + " / R " + r;
      if (data.carVin) v += " \u00b7 Car: " + data.carVin + (data.vin && data.carVin !== data.vin ? " (differs - the unit gets its own)" : "");
      if (data.id === "found" && !data.vin) v += " \u00b7 not sending a VIN (halves blank or different)";
      vinLine.textContent = v;
    }
  }
  const addNow = document.getElementById("magnaAddNow");
  const sign = (v) => (v < 0 ? "\u2212" + -v : "+" + v);
  if (addNow) addNow.textContent = data && typeof data.addLeft === "number"
    ? "Adding now: left " + sign(data.addLeft) + " %, right " + sign(data.addRight) + " % \u00b7 Lateral g: " +
      (typeof data.lateralG === "number" ? data.lateralG.toFixed(2) : "not seen")
    : "Adding now: --";
  const busy = !!(data && data.unit && data.unit.state === "busy");
  const canSwitch = !!(data && data.fdBoard) && !busy;
  ["magnaUnitReadBtn", "magnaUnitClassicBtn", "magnaUnitFdBtn"].forEach((id) => {
    const b = document.getElementById(id);
    if (b) b.disabled = !canSwitch;
  });
  const calBtn = document.getElementById("magnaCalibrateBtn");
  if (calBtn) calBtn.disabled = !data || busy;
  const fdHint = document.getElementById("magnaBusFdHint");
  if (fdHint) fdHint.style.display = data && data.fdBoard ? "none" : "";
  magnaTestRender(data);
  magnaSweepRender(data);
  const status = document.getElementById("magnaUnitStatus");
  if (status && data) {
    if (busy) status.textContent = "Working - don't switch off...";
    else status.textContent = (data.unit && data.unit.message) ? data.unit.message : "--";
  }
}

async function magnaRefresh() {
  clearTimeout(_magnaPollTimer);
  const card = document.getElementById("magnaCard");
  if (!card || card.style.display === "none") return;
  let data = null;
  try {
    data = await fetchJson("/api/magna");
  } catch (e) {
    data = null;
  }
  magnaRender(data);
  const busy = !!(data && data.unit && data.unit.state === "busy");
  _magnaPollTimer = setTimeout(magnaRefresh, _magnaSweepOn ? 250 : (busy || _magnaTestOn) ? 400 : 1000);
}

async function magnaUnitStart(action) {
  if (action === "classic" && !confirm("Set this unit to classic CAN?\n\nEngine off. Both halves restart, then Generation 6 (CAN) is selected.")) return;
  if (action === "fd" && !confirm("Set this unit back to CAN FD?\n\nEngine off. Both halves restart, then Generation 6 (CAN FD) is selected.")) return;
  if (action === "calibrate" && !confirm("Run the unit's clutch learn on both halves?\n\nCar stopped. Both clutches open while it runs (about 20 s).")) return;
  const r = await fetchJson(action === "calibrate" ? "/api/magna/calibrate" : "/api/magna/unit/" + action, { method: "POST" });
  if (r && r.ok === false && r.error) showNotification(r.error, "error");
  magnaRefresh();
  if (action === "classic" || action === "fd") magnaWatchGeneration();
}

// After a bus change the firmware picks gen 60 / 61 itself: follow it once the job ends
async function magnaWatchGeneration() {
  for (let i = 0; i < 60; i++) {
    await new Promise((res) => setTimeout(res, 1000));
    const d = await fetchJson("/api/magna").catch(() => null);
    if (!d || !d.unit || d.unit.state === "busy") continue;
    if (d.generation !== _haldexGeneration && MAGNA_GENS.includes(d.generation)) {
      const genSelect = document.getElementById("haldexGeneration");
      if (genSelect) genSelect.value = String(d.generation);
      _haldexGeneration = d.generation;
      rememberGeneration(_haldexGeneration);
      updateVolvoSaabHint(_haldexGeneration);
      refreshFrameBlocks();
    }
    return;
  }
}

// Side Test (V12.00.0): drive each clutch on its own for a demonstration. While it runs the page posts the two
// values every second (the keep-alive); the firmware drops the test 2.5 s after the last one, so closing the page,
// a sleeping phone or lost WiFi all end it. Never saved.
let _magnaTestOn = false;
let _magnaTestTimer = null;

function magnaTestValue(id) {
  const el = document.getElementById(id);
  return el ? parseInt(el.value) || 0 : 0;
}

function magnaTestButton() {
  const btn = document.getElementById("magnaTestBtn");
  if (btn) btn.textContent = _magnaTestOn ? "Stop Side Test" : "Start Side Test";
}

async function magnaTestSend() {
  if (!_magnaTestOn) return;
  const r = await fetchJson("/api/magna/test/run?left=" + magnaTestValue("magnaTestLeft") +
    "&right=" + magnaTestValue("magnaTestRight"), { method: "POST" });
  if (!r || r.ok === false) {
    magnaTestStop(false);
    showNotification(r && r.error ? r.error : "Side Test stopped - no answer", "error");
  }
}

function magnaTestStart() {
  if (!confirm("Start the Side Test?\n\nEach clutch goes to the % set here, over the mode. Car stopped or on a lift.\n" +
               "It stops when you press Stop or leave the page.")) return;
  magnaSweepStop();
  _magnaTestOn = true;
  magnaTestButton();
  magnaTestSend();
  clearInterval(_magnaTestTimer);
  _magnaTestTimer = setInterval(magnaTestSend, 1000);
}

async function magnaTestStop(tell = true) {
  const was = _magnaTestOn;
  _magnaTestOn = false;
  clearInterval(_magnaTestTimer);
  _magnaTestTimer = null;
  magnaTestButton();
  if (tell && was) await fetchJson("/api/magna/test/stop", { method: "POST" });
}

// Show what the unit reports while the test runs (status frames, per half)
function magnaTestRender(data) {
  const el = document.getElementById("magnaTestStatus");
  if (!el) return;
  if (_magnaTestOn && data && data.test && !data.test.on) magnaTestStop(false); // firmware ended it (timeout, job)
  magnaTestView(data);
  if (!_magnaTestOn || !data) { el.textContent = ""; return; }
  const half = (h) => (!h || !h.present) ? "no reply" : (h.pct === null || h.pct === undefined) ? "open" : h.pct + " %";
  el.textContent = "Running. Unit reports left " + half(data.left) + ", right " + half(data.right) + ".";
}

// Requested vs applied, per half: requested = the lock % we ask for (pinned during the test),
// applied = what the unit reports. Bars now, plus a 30 s strip chart.
const _magnaTestHist = []; // { t, rl, al, rr, ar } (null = half not heard)
const MAGNA_TEST_HIST_MS = 30000;

function magnaTestView(data) {
  const reqOf = (p) => (typeof p === "number" ? p : null);
  const actOf = (h) => (!h || !h.present) ? null : (typeof h.pct === "number" ? h.pct : 0);
  const req = data && Array.isArray(data.request) ? data.request : [];
  const rl = data ? reqOf(req[0]) : null, rr = data ? reqOf(req[1]) : null;
  const al = data ? actOf(data.left) : null, ar = data ? actOf(data.right) : null;
  [["L", rl, al], ["R", rr, ar]].forEach(([s, req, act]) => {
    const fill = document.getElementById("magnaTestAct" + s);
    const mark = document.getElementById("magnaTestReq" + s);
    const num = document.getElementById("magnaTestNum" + s);
    if (fill) fill.style.width = (act === null ? 0 : act) + "%";
    if (mark) { mark.style.left = (req === null ? 0 : req) + "%"; mark.style.display = req === null ? "none" : ""; }
    if (num) num.textContent = "req " + (req === null ? "--" : req + "%") + " \u00b7 unit " + (act === null ? "--" : act + "%");
  });
  const now = Date.now();
  if (data) _magnaTestHist.push({ t: now, rl, al, rr, ar });
  while (_magnaTestHist.length && now - _magnaTestHist[0].t > MAGNA_TEST_HIST_MS) _magnaTestHist.shift();
  magnaTestChart(now);
}

function magnaTestChart(now) {
  const svgEl = document.getElementById("magnaTestChart");
  if (!svgEl) return;
  const c = themeColors();
  const W = 320, H = 130, mL = 30, mR = 8, mT = 8, mB = 18;
  const plotW = W - mL - mR, plotH = H - mT - mB;
  const xOf = (t) => mL + (1 - (now - t) / MAGNA_TEST_HIST_MS) * plotW;
  const yOf = (p) => mT + (1 - Math.max(0, Math.min(100, p)) / 100) * plotH;
  let svg = "";
  [0, 50, 100].forEach((p) => {
    const y = yOf(p).toFixed(1);
    svg += `<line x1="${mL}" y1="${y}" x2="${W - mR}" y2="${y}" stroke="${c.line}" stroke-width="1"/>`;
    svg += `<text x="${mL - 5}" y="${(yOf(p) + 3).toFixed(1)}" text-anchor="end" font-size="9" fill="${c.muted}">${p}%</text>`;
  });
  svg += `<text x="${mL}" y="${H - 4}" font-size="9" fill="${c.muted}">-30 s</text>`;
  svg += `<text x="${W - mR}" y="${H - 4}" text-anchor="end" font-size="9" fill="${c.muted}">now</text>`;
  // one polyline per unbroken run (a half not heard breaks the line)
  const line = (key, color, dash) => {
    let run = [];
    const flush = () => {
      if (run.length > 1) svg += `<polyline points="${run.join(" ")}" fill="none" stroke="${color}" stroke-width="${dash ? 1.5 : 2.2}"` +
        (dash ? ` stroke-dasharray="4 3"` : "") + ` stroke-linejoin="round"/>`;
      run = [];
    };
    _magnaTestHist.forEach((p) => {
      if (p[key] === null) { flush(); return; }
      run.push(`${xOf(p.t).toFixed(1)},${yOf(p[key]).toFixed(1)}`);
    });
    flush();
  };
  line("rl", c.accent, true);
  line("rr", c.accent2, true);
  line("al", c.accent, false);
  line("ar", c.accent2, false);
  svgEl.innerHTML = svg;
}

function magnaTestSetSlider(id, v) {
  const el = document.getElementById(id);
  const label = document.getElementById(id + "Value");
  if (el) el.value = v;
  if (label) label.textContent = v;
}

function initMagnaTest() {
  const pair = { magnaTestLeft: "magnaTestRight", magnaTestRight: "magnaTestLeft" };
  const linked = () => { const l = document.getElementById("magnaTestLink"); return !!(l && l.checked); };
  ["magnaTestLeft", "magnaTestRight"].forEach((id) => {
    const el = document.getElementById(id);
    const label = document.getElementById(id + "Value");
    if (!el) return;
    el.addEventListener("input", () => {
      if (label) label.textContent = el.value;
      if (linked()) magnaTestSetSlider(pair[id], el.value); // Move Both Together
    });
    el.addEventListener("change", () => magnaTestSend()); // applied at once while running
  });
  const link = document.getElementById("magnaTestLink");
  if (link) link.addEventListener("change", () => {
    if (!link.checked) return;
    const l = magnaTestValue("magnaTestLeft"), r = magnaTestValue("magnaTestRight");
    const v = Math.max(l, r); // linking starts both from the higher one
    magnaTestSetSlider("magnaTestLeft", v);
    magnaTestSetSlider("magnaTestRight", v);
    magnaTestSend();
  });
  document.querySelectorAll("[data-magna-test]").forEach((b) => {
    b.addEventListener("click", () => {
      const [l, r] = b.dataset.magnaTest.split(",");
      if (l !== r && link) link.checked = false; // Left / Right only: the sides go apart
      magnaTestSetSlider("magnaTestLeft", l);
      magnaTestSetSlider("magnaTestRight", r);
      if (_magnaTestOn) magnaTestSend();
    });
  });
  const btn = document.getElementById("magnaTestBtn");
  if (btn) btn.addEventListener("click", () => (_magnaTestOn ? magnaTestStop() : magnaTestStart()));
  // leaving the page (or the phone locking) ends it straight away rather than after the 2.5 s timeout
  const leave = () => { if (_magnaTestOn) { navigator.sendBeacon && navigator.sendBeacon("/api/magna/test/stop"); magnaTestStop(false); } };
  window.addEventListener("pagehide", leave);
  document.addEventListener("visibilitychange", () => { if (document.visibilityState === "hidden") leave(); });
}

// Drift Test (V12.00.9): the firmware sweeps a simulated corner; the page only starts it, keeps it alive every
// second and shows it. Changing a setting while it runs starts a new sweep.
let _magnaSweepOn = false;
let _magnaSweepTimer = null;
const MAGNA_SWEEP_DEG_FULL = 180; // the angle bar's end

function magnaSweepBoxes() {
  const kind = document.getElementById("magnaSweepKind");
  const box = document.getElementById("magnaSweepLockBox");
  if (kind && box) box.style.display = parseInt(kind.value) <= 2 ? "" : "none"; // factory: the unit picks its own lock
}

async function magnaSweepSend(start) {
  if (!_magnaSweepOn) return;
  const opp = document.getElementById("magnaSweepOpp");
  const r = await fetchJson("/api/magna/sweep/run" + (start
    ? "?start=1&kind=" + magnaTestValue("magnaSweepKind") + "&opposite=" + (opp && opp.checked ? 1 : 0) +
      "&lock=" + magnaTestValue("magnaSweepLock") + "&seconds=" + magnaTestValue("magnaSweepSec")
    : ""), { method: "POST" }).catch(() => null);
  if (!_magnaSweepOn) return; // switched off while waiting
  if (!r || r.ok === false) {
    magnaSweepStop();
    showNotification(r && r.error ? r.error : "Drift Test stopped - no answer", "error");
  }
}

async function magnaSweepStart() {
  if (!confirm("Start the Drift Test?\n\nBoth clutches move on their own. Bench or car on a lift.\n" +
               "It stops when you switch it off or leave the page.")) { magnaSweepStop(); return; }
  await magnaTestStop();
  _magnaSweepOn = true;
  await magnaSweepSend(true);
  clearInterval(_magnaSweepTimer);
  if (!_magnaSweepOn) return;
  _magnaSweepTimer = setInterval(() => magnaSweepSend(false), 1000);
  magnaRefresh();
}

function magnaSweepStop() {
  const was = _magnaSweepOn;
  _magnaSweepOn = false;
  clearInterval(_magnaSweepTimer);
  _magnaSweepTimer = null;
  const sw = document.getElementById("magnaSweepOn");
  if (sw) sw.checked = false;
  if (was) fetchJson("/api/magna/sweep/stop", { method: "POST" }).catch(() => {});
}

function magnaSweepRender(data) {
  const s = data && data.sweep;
  const mark = document.getElementById("magnaSweepAngle");
  const num = document.getElementById("magnaSweepAngleNum");
  const status = document.getElementById("magnaSweepStatus");
  const on = !!(s && s.on);
  const deg = on ? s.steer : 0; // + = left, so left on the bar
  if (mark) mark.style.left = (50 - Math.max(-1, Math.min(1, deg / MAGNA_SWEEP_DEG_FULL)) * 50) + "%";
  if (num) num.textContent = on ? Math.abs(Math.round(deg)) + "\u00b0 " + (deg >= 0 ? "left" : "right") : "--";
  if (!status) return;
  if (!s) { status.textContent = "Side changes: --"; return; }
  const pos = (h) => (h && typeof h.position === "number" ? h.position : "--");
  status.textContent = "Side changes: " + s.swaps + " \u00b7 Lateral g: " + (on ? s.lateralG.toFixed(2) : "--") +
    " \u00b7 Actuator: left " + pos(data.left) + ", right " + pos(data.right);
}

function initMagnaSweep() {
  const sw = document.getElementById("magnaSweepOn");
  const kind = document.getElementById("magnaSweepKind");
  const opp = document.getElementById("magnaSweepOpp");
  if (!sw || !kind || !opp) return;
  sw.addEventListener("change", () => (sw.checked ? magnaSweepStart() : magnaSweepStop()));
  kind.addEventListener("change", () => { magnaSweepBoxes(); magnaSweepSend(true); });
  opp.addEventListener("change", () => magnaSweepSend(true));
  ["magnaSweepLock", "magnaSweepSec"].forEach((id) => {
    const el = document.getElementById(id);
    const label = document.getElementById(id + "Value");
    if (!el) return;
    el.addEventListener("input", () => { if (label) label.textContent = el.value; });
    el.addEventListener("change", () => magnaSweepSend(true));
  });
  magnaSweepBoxes();
  const leave = () => { if (_magnaSweepOn) { navigator.sendBeacon && navigator.sendBeacon("/api/magna/sweep/stop"); magnaSweepStop(); } };
  window.addEventListener("pagehide", leave);
  document.addEventListener("visibilitychange", () => { if (document.visibilityState === "hidden") leave(); });
}

// Add Lock (V12.00.0): sliders show the value while dragging and save on release
const MAGNA_ADD_RANGES = ["magnaAddPct", "magnaThrAddPct", "magnaThrAddStart", "magnaSplitPct"];
const MAGNA_ADD_TOGGLES = ["magnaThrAddOn", "magnaSplitEase"];
const MAGNA_SPLIT_HINTS = [
  "Moves lock to the outside wheel in a corner.",
  "Outside wheel gets more. On opposite lock it swaps sides to calm the car.",
  "As Corner +, but sharper.",
  "Keeps the outside wheel loaded in a slide, opposite lock included.",
];

function magnaAddBoxes() {
  const thr = document.getElementById("magnaThrAddOn");
  const split = document.getElementById("magnaSplitMode");
  const thrBox = document.getElementById("magnaThrAddBox");
  const splitBox = document.getElementById("magnaSplitBox");
  const splitHint = document.getElementById("magnaSplitHint");
  if (thrBox && thr) thrBox.style.display = thr.checked ? "" : "none";
  if (splitBox && split) splitBox.style.display = split.value !== "0" ? "" : "none";
  if (split) document.querySelectorAll("[data-split]").forEach((b) => b.classList.toggle("active", b.dataset.split === split.value));
  if (splitHint && split) splitHint.textContent = MAGNA_SPLIT_HINTS[parseInt(split.value)] || "";
}

function magnaShowAddSettings(data) {
  MAGNA_ADD_RANGES.forEach((id) => {
    const el = document.getElementById(id);
    const label = document.getElementById(id + "Value");
    if (el && typeof data[id] === "number") {
      el.value = data[id];
      if (label) label.textContent = data[id];
    }
  });
  MAGNA_ADD_TOGGLES.forEach((id) => {
    const el = document.getElementById(id);
    if (el && typeof data[id] === "boolean") el.checked = data[id];
  });
  const split = document.getElementById("magnaSplitMode");
  if (split && typeof data.magnaSplitMode === "number") split.value = String(data.magnaSplitMode);
  magnaAddBoxes();
}

function initMagna() {
  MAGNA_ADD_RANGES.forEach((id) => {
    const el = document.getElementById(id);
    const label = document.getElementById(id + "Value");
    if (!el) return;
    el.addEventListener("input", () => { if (label) label.textContent = el.value; });
    el.addEventListener("change", () => saveSetting(id, parseInt(el.value)));
  });
  MAGNA_ADD_TOGGLES.forEach((id) => {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener("change", () => {
      magnaAddBoxes();
      saveSetting(id, el.checked);
    });
  });
  const split = document.getElementById("magnaSplitMode");
  if (split) split.addEventListener("change", () => {
    magnaAddBoxes();
    saveSetting("magnaSplitMode", parseInt(split.value));
  });
  document.querySelectorAll("[data-split]").forEach((b) => b.addEventListener("click", () => {
    if (!split || split.value === b.dataset.split) return;
    split.value = b.dataset.split;
    split.dispatchEvent(new Event("change")); // saved by the select's own handler
  }));
  magnaAddBoxes();
  initMagnaTest();
  initMagnaSweep();
  const map = { magnaUnitReadBtn: "read", magnaUnitClassicBtn: "classic", magnaUnitFdBtn: "fd", magnaCalibrateBtn: "calibrate" };
  Object.keys(map).forEach((id) => {
    const b = document.getElementById(id);
    if (b) b.addEventListener("click", () => magnaUnitStart(map[id]));
  });
}
document.addEventListener("DOMContentLoaded", initMagna);

function initDtc() {
  const readBtn = document.getElementById("dtcReadBtn");
  const clearBtn = document.getElementById("dtcClearBtn");
  if (readBtn) readBtn.addEventListener("click", () => dtcStart("read"));
  if (clearBtn) clearBtn.addEventListener("click", () => dtcStart("clear"));
  dtcRefresh();
}
document.addEventListener("DOMContentLoaded", initDtc);
