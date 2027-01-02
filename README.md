<p align="center">
  <a href="https://forbes-automotive.com/?utm_source=github&utm_medium=readme&utm_campaign=openhaldex" target="_blank">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="/Images/FA-logo-white.png">
      <source media="(prefers-color-scheme: light)" srcset="/Images/FA-logo.png">
      <img src="/Images/FA-logo.png" width="250" alt="Forbes Automotive">
    </picture>
  </a>
</p>

# OpenHaldex — ESP32‑C6 Haldex Controller

<p align="center">

![Version](https://img.shields.io/github/v/release/Forbes-Automotive/OpenHaldex-C6)
![GitHub stars](https://img.shields.io/github/stars/Forbes-Automotive/OpenHaldex-C6)
![Last commit](https://img.shields.io/github/last-commit/Forbes-Automotive/OpenHaldex-C6)
![Platform](https://img.shields.io/badge/platform-ESP32--C6-blue)
![Hardware](https://img.shields.io/badge/hardware-Haldex%20Gen1%20%7C%20Gen2%20%7C%20Gen3%20%7C%20Gen4%20%7C%20Gen5-green)
[![Install Firmware](https://img.shields.io/badge/Install%20Firmware-Click%20Here-success?style=for-the-badge)](https://forbes-automotive.com/pages/module-software-updater)
[![Installation Manual](https://img.shields.io/badge/Installation%20Manual-PDF-blue?style=for-the-badge)](docs/OpenHaldex-C6-Installation-Manual.pdf)

</p>

OpenHaldex is an **open-source Haldex AWD controller** for Volkswagen and Audi Group vehicles using Haldex Generation 1, 2, 4 (PQ Chassis) and 5 (MQB) differentials, with GM, Ford and (new in V10) early **Volvo** and **SAAB** support. The full source and hardware files are published under the permissive **MIT License**, so anyone is free to use, modify, and redistribute them, and it incorporates MIT‑licensed upstream work — see [Licensing](#licensing).

Install is easy with the new harnesses for later PQ & MQB chassis:

**Lift seat -> Plug in -> Drive it**

**Website:** [openhaldex.com](https://openhaldex.com) is the home of the OpenHaldex Haldex controller: [check your car](https://openhaldex.com/compatibility/), [how to install it](https://openhaldex.com/install/), [update the firmware](https://openhaldex.com/updater/), [try the web UI](https://openhaldex.com/experience/) or read the [FAQ](https://openhaldex.com/faq/).

**Installation & Assembly Manual:** [read it on GitHub](docs/INSTALLATION.md) or [download the print-ready PDF](docs/OpenHaldex-C6-Installation-Manual.pdf): pinout, harness and Y-branch wiring, first setup and the DashCAN app.

**Performance doesn't need to be expensive or complicated!**

Starting from the codebase from A-Banging-Donk for Generation 1 differentials; OpenHaldexC6 has grown to adapt Generation 2, 4 and 5.  

The firmware runs on an **ESP32‑C6** and reads CAN bus messages from the vehicle, allowing the controller to modify or generate commands so the Haldex differential behaves exactly as you've configured.  

It can operate using OEM CAN signals or it is able to run in Standalone mode - which makes it perfect for conversions!

![OpenHaldex-C6 Web UI — dashboard, Basic, Expert, Learn, live data, Long Learn, diagnostics and OTA](/Images/openHaldexUI.png)

![OpenHaldex-C6 Web UI — force modes, controller options, steering scale, frame editing, live diagnostics, bridge mode and backup](/Images/openHaldexUI-2.png)

## Contents

- [Features](#features)
- [Purchase](#purchase)
- [Overview](#overview)
- [Hardware](#hardware)
- [Supported Platforms](#supported-platforms)
- [Chassis Signals (Non-VW Cars)](#chassis-signals-non-vw-cars)
- [Volvo & SAAB](#volvo--saab-early-support)
- [Magna TorquSplit (Gen6)](#magna-torqusplit-gen6)
- [Modes](#modes)
- [Expert Mode](#expert-mode)
- [Installation](#installation)
- [Firmware Installation](#firmware-installation-esp-web-tools)
- [OTA Updates (Wi‑Fi)](#ota-updates-wi-fi)
- [Status Indicators](#status-indicators)
- [Low Power Mode](#low-power-mode)
- [Home WiFi (Bridge Mode)](#home-wifi-bridge-mode)
- [Backup & Restore](#backup--restore)
- [DashCAN App (Bluetooth)](#dashcan-app-bluetooth)
- [CAN Sniffing](#can-sniffing-savvycan--gvret)
- [Live Diagnostics](#live-diagnostics)
- [Fault Codes](#fault-codes)
- [Frame Editing](#frame-editing-addingremoving-can-signals)
- [Source Code](#source-code)
- [PCB & Enclosure](#pcb--enclosure)
- [Acknowledgements](#acknowledgements)
- [Licensing](#licensing)
- [Disclaimer](#disclaimer)

## Features

- Two CAN interfaces, sitting inline between the car and the Haldex
- Preset modes (Stock, FWD, 50:50, 60:40, 75:25) plus a fully custom **Expert** mode
- Set up and tune everything from your phone over Wi‑Fi, or the DashCAN app over Bluetooth
- Force a mode from the hazards, TC button, an external button or MQB drive mode select
- Brake / handbrake outputs (or PWM for an oil cooler)
- Live data, live Haldex diagnostics and fault code read / clear (UDS, KWP2000, Ford KWP, Volvo D2)
- Haldex warnings (fault, limp, over-temperature) shown on the dashboard
- Selectable CAN frames per generation, SavvyCAN support, CAN relay to can2gauge gauges
- VW / Audi / Seat / Skoda (including the Magna TorquSplit twin-clutch unit), Vauxhall / Opel, Ford, Land Rover, Volvo and SAAB (see [Supported Platforms](#supported-platforms))
- OTA firmware updates over Wi‑Fi

![OpenHaldex-C6](/Images/BoardOverview.png)

---

## Purchase

Assembled modules are available from Forbes Automotive if you do not wish to build one yourself:

➡ **[OpenHaldex C6 Controller – Forbes Automotive](https://forbes-automotive.com/products/openhaldex-controller?utm_source=github&utm_medium=readme&utm_campaign=openhaldex)**

---

## Overview

OpenHaldex-C6 sits between your vehicle and the OEM Haldex controller. It can operate as a passthrough (OEM behaviour), and modify messages to request different amounts of differential lock.  

This is the original source of Generation 2, 4 (including GM) and 5 logic - any forks or code copied from this project is NOT the work of Forbes Automotive and therefore we cannot support other work unless it is remains part of this project.

**Supported generations:** Gen1, Gen2, Gen3 (Volvo), Gen4, Gen5 and Gen6 (Magna TorquSplit, from V12).

> [!NOTE]
> The Volvo and SAAB generations are new in V10 and standalone only for now. See [Volvo & SAAB](#volvo--saab-early-support).

> [!WARNING]
> V11 changes the bytes that set the lock on Gen1, Gen2, Gen4, Gen5 0CQ and Gen5 0AY, so the saved learned table is cleared when you update. **Run Learn Haldex again after updating to V11.** Frame-editing masks still on the old defaults move to the new ones by themselves. 11.00.4 switches the frame edits V10 had on back on in OEM mode (Gen1, Gen2, Gen4, 0CQ and 0AY; a VAQ keeps its saved choice) and clears the learn table once more on those generations: run Learn again after updating to 11.00.4.

---

## Hardware

The PCB is based around an **ESP32‑C6 Mini** (with Wi‑Fi) and has superior protection against ESD and transient voltages.  It has a built-in fuse and uses quality automotive based components for a reliable system.

Two TWAI/CAN controllers are built into the PCB along with external IO control:

- External mode button
- On‑board RGB LED
- Brake / handbrake management (for Generation 1 systems)
  *Note: some brake/handbrake outputs may require a 10k pulldown resistor on certain platforms(!)

These two high‑side drivers for brake/handbrake could be repurposed for other functions like oil coolers!

There is also a **CAN FD** version of the board, with two MCP2518FD controllers in place of the ESP32's own CAN. The same firmware runs on both boards (from 11.00.19) and works out which one it is on at power-up. The CAN FD board is needed for the Magna TorquSplit on CAN FD cars (Generation 61).

> This platform replaces the earlier Teensy (OpenHaldex T4) design to provide wireless support and on‑device configuration.

## Supported Platforms

- Generation 1 - PQ 
- Generation 2 - PQ
- Generation 4 - PQ
- Generation 4 - GM
- Generation 4 - Ford Kuga Mk1 (beta, bench-tested)
- Generation 4 - Land Rover Freelander 2 / Evoque (new, untested: built from the unit's own firmware, no car log yet)
- Generation 5 - MQB (0CQ)
- Generation 5 - PQ (0AY)
- Generation 5 - MQB (VAQ)
- Generation 6 - Magna TorquSplit `08E907554`, classic CAN (V12, not tested in a car yet)
- Generation 6 - Magna TorquSplit `08E907554`, CAN FD - CAN FD board only (V12, not tested in a car yet)
- Generation 2 - Volvo P2, pre-facelift (early support)
- Generation 3 - Volvo P2, facelift (early support)
- Generation 3 - Volvo P1, S40 / V50 AWD (early support)
- Generation 4 - Volvo P3 (bench-proven on a real unit, Standalone + OEM)
- Generation 4 - SAAB 9-3 XWD (early support)
- Generation 5 - Volvo SPC 31380867 (early support)

### Chassis Signals (Non-VW Cars)

Expert mode, the speed / throttle limits and brake / handbrake follow need speed, throttle and brake from the car. From V10 these are read on:

| Generation | Speed | Throttle | RPM | Brake | Handbrake |
|---|---|---|---|---|---|
| Generation 4 - GM (Vauxhall / Opel) | Yes | Yes | Yes | Yes | Yes |
| Generation 4 - Ford | Yes | Yes | Yes | Yes | Yes |
| Generation 4 - Volvo (P3) | Yes | Yes (scale to confirm) | Yes | Yes | Not yet |
| Generation 4 - SAAB 9-3 XWD | Yes | Not yet | Yes | Not yet | Yes |
| Generation 2 - Volvo P2 (Pre-Facelift) | 2002 cars | 2002 cars | 2002 cars | 2002 cars | Not yet |
| Generation 3 - Volvo P2 (Facelift) | Not yet | Not yet | Not yet | Not yet | Not yet |
| Generation 3 - Volvo P1 (S40 / V50) | Yes | Yes | Yes | Yes | Yes |

The Insignia, Focus RS, 2002 Volvo P2 and Volvo P1 decodes are checked against real logs; the SAAB 9-3 decode comes from a published decode; the Volvo P3 decode was proven on the bench. The pre-facelift P2 decode only covers 2002 cars for now, as Volvo moves its CAN IDs between model years.

## Volvo & SAAB (Early Support)

Pick the car under **Settings → Haldex Generation**.

| Generation | Cars | CAN bus | Status |
|---|---|---|---|
| Generation 2 - Volvo P2 (Pre-Facelift) | S60, V70, XC70, XC90 up to 2005 | **250 kbit/s** | Standalone, early |
| Generation 3 - Volvo P2 (Facelift) | S60, S60R, V70, XC70, XC90 from 2005 | 500 kbit/s | Standalone, early |
| Generation 3 - Volvo P1 (S40 / V50) | S40 / V50 AWD, 2004–2012 | 500 kbit/s | Standalone, not locking yet |
| Generation 4 - Volvo (P3) | XC60, V70, XC70, S80 | 500 kbit/s | **Standalone + OEM, bench-proven** |
| Generation 4 - SAAB 9-3 XWD | 9-3 XWD | 500 kbit/s | Standalone, early |
| Generation 5 - Volvo (SPC 31380867) | Cars with the Volvo Gen5 SPC unit | 500 kbit/s | Standalone, early |

- **Standalone only, except the P3.** In OEM mode the other Volvo / SAAB generations pass the car's frames through untouched.
- **The bus speed follows the generation.** Choosing (or leaving) the pre-facelift P2 switches both CAN buses to 250 kbit/s and restarts the controller.
- **Early means unconfirmed.** The frames and lock bytes are a starting point that still needs checking on real cars.
- **Volvo P3** works like the VAG cars: mode buttons, Expert, Learn, fault codes and the Haldex Warning card, with no fault codes or limp on the bench. Run **Learn Haldex** once after fitting. Still to do: a car test.
- **Volvo P1**: every mode except Stock shows the module the car's own frames from a real full-lock (540) reading, with torque and pedal following the lock %, so it should lock with the ignition on, standing still. There are no settings; the **Volvo P1 Lock Inputs** card shows what is sent and the module's answer. Car test pending (the 2026-11-29 logs were stock: SavvyCAN logging used to switch the controller off).

<p align="center">
  <img src="/Images/ui-volvo-saab.png" alt="Settings — Haldex Generation set to Volvo P2 (Pre-Facelift), showing the 250 kbit/s CAN bus note" width="300">
</p>

Full details are in `documents/` (P3 bench notes: `VOLVO_GEN4_BENCH_2026-11-07.md`) and every frame is decoded in `src/CAN/CANID.h`. **Want to help?** Log your car with [SavvyCAN](#can-sniffing-savvycan--gvret) and send it in.

---

## Magna TorquSplit (Gen6)

> [!NOTE]
> New in 12.00 (beta). The frames come from bench work on a real unit; not yet tested in a car.

The Magna TorquSplit (`08E907554`) is the twin-clutch rear drive unit on MQB / MQB evo performance cars. It has a separate clutch for each rear wheel, and each half reports its own status. Pick it under **Settings → Haldex Generation**:

| Generation | Cars | CAN bus | Board |
|---|---|---|---|
| Generation 6 - Magna TorquSplit (CAN) | Classic MQB, e.g. Tiguan R | 500 kbit/s classic CAN | Either board |
| Generation 6 - Magna TorquSplit (CAN FD) | MQB evo, e.g. RS3 8Y, Golf 8 R | CAN FD 500 kbit/s / 2 Mbit/s | **CAN FD board only** |

- **Lock request.** Every mode asks each clutch for the lock %. **At least the lock %** (the default) lets the unit add more lock on its own. **Exactly the lock %** pins both clutches to the lock %. 0 % opens both clutches. Stock is untouched passthrough in a car (only the car's VIN is held back), and neutral in standalone.
- **Add Lock** adds extra lock on top of the mode (never in Stock), capped at 100 %:
  - a fixed amount;
  - more with throttle, from a start throttle up to full throttle;
  - **Corner Split** moves lock to the outside wheel in a corner, the way the unit's own strategy does. **Corner +** follows the steering and speed; **Race +** is sharper; **Drift +** holds the outside wheel by measured lateral g, on opposite lock too. Strength sets how much of the factory split is used, and **Ease Inside Wheel** takes the same amount off the inside wheel. Not tested in a car yet.
- **Side Test** drives each clutch on its own (Left / Right / Both / Open, or a slider per side) to show it working, with the requested and reported lock per half. Car stopped or on a lift; it stops when you leave the page.
- **Drift Test** sweeps a simulated corner left and right by itself (bench, standalone only), on our Corner Split or the unit's own Drift / Race / Normal. It shows the steering angle, the lock per half and a count of side changes.
- **Calibration** runs the unit's own clutch learn on both halves. Stop the car first. In a car, run it once with the engine off and again with it running; standalone does both by itself.
- **Unit Bus** (CAN FD board) is for a unit moved between a classic CAN car and a CAN FD car. It reads which bus the unit is set to, switches it over, restarts both halves and then selects the matching generation. Engine off.

<p align="center">
  <img src="/Images/ui-magna-data.png" alt="Dashboard — Haldex Engagement graph with left and right lines against the target, and the TorquSplit Data card: lock, estimated torque, actuator position, actuator and clutch temperature per half, motor current and supply voltage" width="300">
  &nbsp;&nbsp;
  <img src="/Images/ui-magna-settings.png" alt="Settings — Magna TorquSplit card: lock request type, Add Lock (fixed, throttle, steering), Calibration and Unit Bus" width="300">
</p>

*Left: the dashboard draws both halves against the target, and the **TorquSplit Data** card replaces Haldex Data. Right: the **Magna TorquSplit** card under Settings.*

The Haldex Warning card checks how each half behaves:
- a half that stops sending its status;
- a half that doesn't engage when asked for 5 % or more;
- a half parked fully open with the engine running;
- fault codes that stop the unit working.

[Fault codes](#fault-codes) are read from both halves and shown as `L 3113` / `R 3313`, with what each one means. The live data is under [Live Diagnostics](#live-diagnostics).

---

## Modes

The controller provides several preset modes along with a fully customisable 'Expert' mode':

| Mode | Behaviour | LED Colour |
|-----|-----------|-----------|
| Stock | OEM behaviour | Red |
| FWD | Zero lock | Green | 
| 7525 | 25% lock | Cyan |
| 6040 | 40% lock | Magenta |
| 5050 | 100% lock | Blue |
| Expert | User‑defined lock | White |

<p align="center">
  <img src="/Images/ui-dashboard.png" alt="Dashboard — mode selection and Haldex engagement gauge" width="300">
  &nbsp;&nbsp;
  <img src="/Images/ui-live-data.png" alt="Dashboard — live speed, throttle, RPM, boost, coolant and oil temperature, and per-wheel slip" width="300">
</p>

*Dashboard: pick a mode, watch the engagement gauge follow the request (with the last 15 s of actual vs target underneath), and keep an eye on the live data and wheel slip further down the page.*

The **Live Data** card shows speed, throttle, RPM and boost, and on the PQ cars (Gen1, Gen2, Gen4 and 0AY) the engine **Coolant Temp** and **Oil Temp** read from the instrument cluster's Kombi_2 frame; cars that don't send it show `--`. It normally updates twice a second like the rest of the page. **Live Data Refresh** (Display Options, saved in the browser) speeds up just the Live Data tiles, the engagement gauge and the lock graph to 4, 5 or 10 times a second; step back down if the page gets sluggish on a busy phone.

The **Basic** tab holds the simple guards that apply to every mode — disengage below or above a speed, a minimum throttle before any lock is applied, and how quickly lock is released. They cut lock in **every** mode, force triggers included, so when one of them is holding lock at 0% the Haldex Engagement card says which one and what it's set to (e.g. *"Lock is being held at 0% because speed is below "Disengage Under Speed" (20 km/h)"*). Set that limit to 0 to turn the cut-off off:

<p align="center">
  <img src="/Images/ui-basic.png" alt="Basic tab — disengage speeds, minimum throttle and lock release rate" width="300">
</p>

---

## Expert Mode

Expert mode allows lock targets to be configured based on **speed and throttle setpoints** using a table inside the Web UI. This is true **full control** over your Haldex system. No guesswork. You tune it and it'll do exactly what you want it to do, every time.  It requires OEM CAN messages to be present for throttle/speed inputs.

![ExpertMode](/Images/expertmode.png)

*Expert mode grid configuration interface within the OpenHaldex-C6 UI.*

The rest of the **Expert** tab draws the same table as a lock-map surface, and adds an optional **Steering-Angle Lock Scale** — a five-point curve that trims the commanded lock as steering-wheel angle increases (full lock straight ahead, FWD bias in tight turns). It applies to Gen2, Gen4 and Gen5 (0CQ/VAQ) and to every mode, not just Expert:

<p align="center">
  <img src="/Images/ui-expert.png" alt="Expert tab — editor grid, lock map surface and steering-angle lock scale" width="300">
  &nbsp;&nbsp;
  <img src="/Images/ui-steering-scale.png" alt="Expert tab — steering-angle lock scale curve" width="300">
</p>

### PT (pass-through) cells

**Long-press** a cell in the Expert grid to make it **PT**. In that part of the map OpenHaldex steps aside and the car's own Haldex strategy runs, the same as Stock. The rest of the map still applies your numbers. Long-press it again to bring its number back. The number is kept underneath, faded.

- Between cells it blends. PT takes over once the operating point is mostly in PT cells (more than 55%), and hands back below 45%. It changes at most every 0.25 s, so it doesn't flicker on a boundary.
- In **Standalone** there's no car strategy to pass through, so a PT cell means 0% (no forced lock).
- On the Lock Map Surface, PT points are grey and sit on the floor. They can't be dragged.
- PT cells are saved with the tune (**Save Tune**) and are in the config backup.

From 11.00.6 the steering scale has an optional **Throttle Override** (off by default) for rally / hard driving, so the steering scale can't pull lock out under heavy acceleration or counter-steering. Below the **Start %** pedal (default 40%) the steering scale works as normal, keeping low-speed turn-in agility. Between Start % and **Full %** (default 75%) its reduction fades out in a straight line. At Full % and above it is ignored and full requested lock holds. Example: at 180° the curve gives 50%; at 57.5% pedal the override gives back half of the reduction, so 75%; at 75% pedal and above, 100%.

---

## Haldex Learning

Allow the controller to learn *your* Haldex by replacing the original methodology of approximating a lock percentage by cycling through all of the available lock percentages.  

Use the 'Learn Haldex' in the Settings page, with the car **stationary** and the engine running, and within one minute the controller will learn how to get EXACTLY the lock percentage you request.  No more approximations, just exact values.

<p align="center">
  <img src="/Images/ui-settings.png" alt="Settings — Haldex generation and the Learn Haldex card with Fix Hunting" width="300">
</p>

*Settings: pick the Haldex generation, then run **Learn Haldex**. The card reports whether a learned table is active and carries the Gen5 **Fix Hunting** toggle described below.*

### Long Learn (which frame the Haldex needs from us)

On the bench the module sends every frame the Haldex needs and it reaches full lock. In a car, the car's own frames carry its own status - brake, handbrake, gear, ABS - and one of them can hold the lock back (people were seeing ~73 %). **Long Learn** on the Settings page finds which frame that is.

"**Ours**" means OpenHaldex sends its own whole frame for that CAN ID (exactly what the bench sends) and the car's copy is held back. "**The car's**" means the car's own frame goes through untouched - or nothing, if the car doesn't send that ID.

1. **All ours** - every block ours and every car ID held back from the Haldex: the bench bus, in the car. A full 0-100 % sweep must reach **full lock (90 % or more) smoothly**. (Gen4 and Gen5 0AY go from about half straight to full lock at 100 %; that last step is normal for these units and isn't counted.) If not, it retries. On the 0CQ that means **Fix Hunting** on and, if it is still short on level, the torque ceiling (**Lock Calibration**) walked up in 40 Nm steps to the lowest value that reaches full lock - units differ in the ceiling they need; whatever works is kept. Other generations sweep once more. Still not: the run stops and says so. With the bench bus the unit can't lock, so it isn't a missing frame - check the unit, wiring and hydraulics.
2. **Quick read** - all ours at **20 / 40 / 70 / 100 %**, the reference in the report.
3. **Blocks** - each block is swapped to **the car's frame on its own**, read at the same four points (releasing to 0 % before each, since a held lock doesn't re-evaluate cleanly), then put back to ours. Below full lock at 100 % = **KEEP OURS**. Otherwise the car's frame is fine, or - if the car doesn't send it - ours isn't needed, and the block is switched off. The core (lock-control) blocks stay ours unless *Also test the core blocks* is ticked.
4. **Unknown car IDs** - every car ID OpenHaldex has no block for is let through together. Still full lock = nothing missing. Lower = one of them cuts the lock: half of them are let through, then the other half, keeping the half that cuts it, until a single ID is left (about 7 reads for 80 IDs). That ID is **held back** from the Haldex from then on and the rest re-checked (up to 4 IDs). *Let held-back IDs through* on the card undoes it.
5. **Confirmation** - kept blocks ours, the rest the car's, found IDs held back: one full sweep. Full lock and smooth = that set and its learn table are kept. If not (two frames covering for each other) every block is left ours with the step-1 table and the run is flagged as an **interaction**.

The report logs, for every block that was kept or whose car frame was seen, **the car's bytes next to ours** and **the car's state during that test** (brake, handbrake, ABS, speed, rpm), plus the state when the run started and the Follow Brake / Handbrake / ABS settings. A run started with the brake on, the handbrake up or in gear reads differently, so note how the car was in the notes box. Car stopped, engine running; a run takes about 8-12 minutes, and it stops if the car moves. Cancelling, or a failed step 1, restores the blocks, Fix Hunting, torque ceiling, held-back IDs and learn table from before the run.

Below the tracker, a **Chassis / car notes** box (saved on the unit) and **Export report (.txt)** produce a plain-text record of the car, calibration values, the recommended block set (as a checklist plus the raw mask), the full sweep log and the stored learn table — handy for sharing a known-good layout for a given chassis.

<p align="center">
  <img src="/Images/ui-long-learn.png" alt="Settings — Long Learn card with notes and report export, and the Gen 5 Lock Calibration card" width="300">
</p>

*Settings: the Long Learn card (with the core-blocks option, notes and report export) and, beneath it, the **Gen 5 Lock Calibration** card — the torque ceiling (`Lock Calibration`) and `Launch PWM Floor`. Long Learn's retry can raise the torque ceiling (and turn Fix Hunting on) when all ours is short of full lock.*

### Gen5 'Fix Hunting'

Certain Generation 5 controllers — specifically those running the **554K** variant — use a different torque model to calculate the lock request. On these units, the standard learning process will not produce accurate results. Use the **Fix Hunt** option in the Settings page to ensure the correct torque model is used.  

---

## Changing Modes

Modes can be changed using multiple interfaces:

**On‑board button**

Press the `Mode` button to cycle through modes.

**Wi‑Fi**

Use the Web UI at:

```
192.168.1.1 or openhaldex.local
```

**CAN**

See [CAN Broadcast / Change Mode](#can-broadcast--change-mode) for the required **Broadcast over CAN** setting, CAN IDs and mode byte.

**CAN — Force Mode (Hazards / TC Button)**

Two optional force mode triggers are available via. CAN signals already present on the bus:

- **Hazard lights** — activating the hazard switch will trigger a force mode command
- **TC button** — pressing the traction control button can also trigger force mode

Both are optional and can be enabled in the Settings page. They allow mode changes from OEM controls without any additional wiring.

<p align="center">
  <img src="/Images/ui-mode-options.png" alt="Settings — Mode Options (TC / hazard / external button / drive mode force modes and their priority) and Output Options (brake and handbrake follow)" width="300">
</p>

*Settings → **Mode Options**: each force-mode trigger has its own target mode, the external button can either advance or hold-to-force, the drive mode select has a mode per profile, and a priority order settles what happens when several triggers are active at once. **Output Options** underneath sets whether the Haldex follows the brake and handbrake (from the car's CAN or a switch wired to the input pin), and **Follow ABS** (on by default) opens the clutch while the ABS is braking. With Follow Handbrake on, pulling the handbrake also opens the clutch. The Invert options only flip the input wire, never the car's own CAN bit.*

### CAN — Force Mode (Drive Mode Select, MQB)

On MQB cars (Gen5 `0CQ`, Gen5 `0AY` on MQB and the VAQ), the car's own drive mode select can force a mode. Turn on **Use Drive Mode to Force Mode** under Settings → **Mode Options** and pick a mode for each drive profile. **N/A** leaves the mode alone. The defaults are:

| Drive profile | OpenHaldex mode |
|---|---|
| Comfort | Stock |
| Sport | 60:40 |
| Race | 50:50 |
| Individual | Expert |
| Normal, Offroad, Eco, Snow and the rest | N/A |

How it works:

- The gateway sends the selected profile once a second in **Charisma_07** (`0x3E8`, byte 1 bits 0–3). If a car doesn't send that frame on the Haldex's bus, the engine's requested mode in **Charisma_01** (`0x385`, byte 2) is used instead. That one can't tell Individual apart: it shows the engine setting chosen inside Individual.
- The TC button, hazards and external button still win over it. If no Charisma frame arrives for 3 seconds, the drive mode stops forcing anything.
- The header banner shows a drive mode force the same way as the others, e.g. `Expert (Sport>60:40)`.
- **Diagnostics → Drive Mode** shows the profile the car is in, which frame it was read from, the mode the car's gateway asks the Haldex and VAQ for, what the Haldex reports back (mode and status), and what is being forced.

Profile and mode numbers come from the MQB K-matrix and the [jilleb/MQB-FPA](https://github.com/jilleb/MQB-FPA) research into the gateway's drive profile data. Our own MQB logs read Individual (7) from Charisma_07.

> [!NOTE]
> Reading the drive profile has been checked against our own MQB logs. Forcing modes from it has not been driven on a car yet.

<p align="center">
  <img src="/Images/ui-drive-mode.png" alt="Diagnostics — Drive Mode card: drive profile Sport read from Charisma_07, the car asking the Haldex for Normal, the Haldex reporting Normal / Available, forcing 60:40" width="300">
</p>

*Diagnostics → **Drive Mode**: the car is in Sport (read from Charisma_07), its gateway asks the Haldex for Normal, the Haldex reports Normal / Available, and Sport is forcing 60:40.*

---

## CAN Broadcast / Change Mode

The same **Broadcast over CAN** setting enables both:

- External mode-change commands received by the controller on `0x6A0`
- OpenHaldex state broadcast from the controller on `0x6B0`

> [!NOTE]
> Enabling these features will broadcast NEW CAN IDs the system might already look for(!).  Caution should be exercised when using this feature(!). 

### Change Mode Request

**Broadcast over CAN must be enabled** in Settings, otherwise the controller will ignore the mode-change frame.

Send a standard 11-bit CAN frame to `0x6A0`. Put the required mode value in **Byte 0 / data[0]**. If sending an 8-byte frame, set unused bytes to `0x00`.

| CAN ID | Byte | Value | Mode |
|----|----|----|----|
| `0x6A0` | `0` / `data[0]` | `0x00` | Stock |
| `0x6A0` | `0` / `data[0]` | `0x01` | FWD |
| `0x6A0` | `0` / `data[0]` | `0x02` | 50:50 |
| `0x6A0` | `0` / `data[0]` | `0x03` | 60:40 |
| `0x6A0` | `0` / `data[0]` | `0x04` | 75:25 |
| `0x6A0` | `0` / `data[0]` | `0x05` | Expert |

### Broadcasted State

Default CAN ID:

```
0x6B0
```
The module broadcasts its current state on the CAN bus.  This can be used by aftermarket ECUs or FIS displays to show current status

```
data[0] = reserved 
data[1] = standalone flags (bitmask for Gen1/Gen2/Gen4/Gen5)
data[2] = processed haldex engagement (requested by firmware)
data[3] = lock target percent (actual lock, returned by differential)
data[4] = vehicle speed (kmh)
data[5] = what is forcing the mode: 0 nothing, 1 ESP off, 2 hazards, 3 external button, 4 drive mode select
data[6] = mode in use, a forced one included (0 Stock, 1 FWD, 2 50:50, 3 60:40, 4 75:25, 5 Expert, 6 Factory Race, 7 Factory Drift)
data[7] = driver's pedal value (percentage: 0...100%)
```

---

## Wi‑Fi Setup

1. Connect to the access point **OpenHaldex‑C6** (open by default).
2. Open a browser and navigate to

```
192.168.1.1 or openhaldex.local
```

3. Access the Web UI

### Connecting from a phone

**Use your phone's Wi‑Fi settings — not its Personal Hotspot / hotspot feature.** The controller is the access point: it broadcasts its own Wi‑Fi network (**OpenHaldex‑C6** by default), the same way a home router does. Your phone just joins that network like any other:

1. Phone **Settings → Wi‑Fi** → select **OpenHaldex‑C6** and connect (open network by default, no password).
2. Browse to `192.168.1.1` or `openhaldex.local`.

Do **not** turn on your phone's own Hotspot/Personal Hotspot for this — that shares *your* phone's data with other devices, which is the opposite of what's needed here and won't let the phone reach the controller.

> [!NOTE]
> The controller has no internet access and doesn't need any. Your phone will show *"Wi‑Fi has no internet access"* while connected — that's expected; dismiss it. If the phone keeps dropping the network (some Android versions do this to a Wi‑Fi with no internet), tap the warning and choose **"Stay connected"**. 

If you get stuck mid-way (e.g. the phone auto‑connects to OpenHaldex‑C6 in the background and you didn't mean to), just forget the network or reconnect — the controller keeps running normally whether or not anything is connected to it.

From the **Diagnostics** page you can:

- **Change the WiFi Name (SSID)** — set any 1–32 character printable name (e.g. `MyHaldex`, `MK7-R`). The AP restarts immediately on save.
- **Set / change the WiFi Password** — WPA2, minimum 8 characters. Leave blank for an open network.

If you are locked out or forget your password, **long-pressing the `Mode` button** will clear the WiFi password and restore the open AP. The SSID is preserved (use **Reset to Default** in the UI if you want to revert the name to `OpenHaldex-C6`).

<p align="center">
  <img src="/Images/ui-wifi.png" alt="Diagnostics — WiFi Name (SSID) and WiFi Password cards" width="300">
</p>

*Diagnostics: rename the access point and set or clear its WPA2 password.*

<p align="center">
  <img src="/Images/UIDemo.png" alt="OpenHaldex C6 Web UI" width="900" style="max-width:100%;">
</p>

If the Wi‑Fi interface becomes unresponsive:

- Long‑press the `Mode` button to clear the WiFi password and restart the AP to an open state.

> The Web UI is built on Forbes Automotive's shared dark theme (the same look used across the Can2Cluster, SpeedPulser, SpeedPulserPro, can2rpm, MQB Steering Wheel Controller and AirLift Controller firmware), so the interface and status conventions stay consistent across the whole product line. Current firmware version: **12.00.12** (beta, 2027-01-02), shown in the UI footer and at `/ota/info`. New in 12.00.12: gauges show a mode forced by ESP off, the hazards, the external button or the drive mode select. In 12.00.11: Stock and the factory modes work on a classic-CAN Magna TorquSplit in an MQB car that came with a Haldex (Standalone off). New in 12.00.10: Factory Race and Factory Drift modes for the Magna TorquSplit, also selectable from the car's drive mode. New in 12.00.9: a Magna Drift Test (a simulated corner that sweeps left and right by itself, for the bench) and Corner Split buttons on the dashboard. New in 12.00.7: the Magna TorquSplit's Add Lock has a Corner Split (Corner + / Race + / Drift +) in place of its steering add. New in 12.00.5: a "9V4N unit" setting for the Ford Kuga (its own lock table, so a 9V4N no longer opens fully above 71 %); Learn locks even when parked on the handbrake; Land Rover and Volvo SPC standalone frames completed (the Land Rover's mandatory configuration page, the SPC's network and wheel-speed frames); the handbrake frame can no longer be switched off on Gen1 / Gen2; the steering curve applies on every generation with a known steering scale (the 0AY was left out); Gen2 7H0 fault codes and live data work (it needs its own short diagnostic channel); Volvo P2 pre-facelift (Gen 21) proportional lever with a "Positive torque lever" test setting, and Volvo status bits decoded from the units' own code. New in 12.00.3: a Magna is found at start-up (also after a swap, from the Haldex generations) and only gets its own VIN, never the car's; the car's VIN is shown under the generation, and is masked (not forwarded) to the unit in every mode but Controller Disabled, which asks first when Generation 6 is picked. New in 12.00.0 - 12.00.2 (not tested in a car yet): the Magna TorquSplit twin-clutch unit (08E907554) as generation 6 (see [Magna TorquSplit](#magna-torqusplit-gen6)); one firmware for both PCBs, with the CAN FD board detected at power-up, CAN FD frames in SavvyCAN / GVRET, and the USB analyzer switched on and off without the web page; and the source tidied into folders (see [Source Code](#source-code)). It also has a Magna Side Test (drive each clutch on its own, for a demonstration), normal text sizes on phones, and Relay CAN Frames to Gauges as a switch with a rate list. Also in 12.00.1 / 12.00.2, all with Live Diagnostics on: Gen1 (02D) oil temperature in the Haldex temperature tile; Gen2 (7H0 / 1K0) oil temperature, pump current and clutch oil pressure every cycle from the unit's own engineering frames (switched on after the login, until power-off); Gen4 vehicle speed, slip, engine rpm, pedal and the oil over-temperature flag from three more measuring groups. New in 11.00.18: Volvo P1 (S40 / V50) modes send the car's own frames from a real full-lock reading, with no settings left to set, and Volvo P1 fault codes and oil temperature over Volvo D2; SavvyCAN logging no longer switches the controller off; bench self-test (hold the mode button while powering up). New in 11.00.17: Gen2 (7H0 / 1K0) live diagnostics - the level-3 login key is now actually sent (two TP2.0 frames), so the pump / valve groups 0x32 / 0x33 can show; the login never worked since 11.00.10 (not yet car-tested). New in 11.00.16: the Volvo P1 (S40 / V50) modes work in normal mode - 50:50 / 60:40 / 75:25 send the lock inputs (torque, rpm, road speed) so the module responds with the ignition on, standing still, Stock stays untouched passthrough, Follow Brake defaults on for the P1, and its steering angle is decoded (Steering Health no longer always "Unhealthy"). New in 11.00.15: every generation's lock path re-traced from its binary and fixed - Learn works in any mode with ignition only, full lock reads 100 % on every unit, the 0CQ wheel speeds no longer heat its temperature model (the lock fade / ramp change), the Kuga lock % is proportional, Gen4 lock % is a share of the clutch's capacity, the Volvo P2 / SPC frames are filled in (bench-check the units never benched). New in 11.00.14: Gen1 back to full lock (its essential frame blocks can no longer be switched off, and full lock reads 100% again), the learn table is cleared when the generation changes, vehicle geometry defaults per generation, a fuller config backup (every generation's frame edits, held-back IDs, learn table), full-screen charts that turn sideways with pinch zoom, and a cleaner one-line banner. The full change history is in [`src/ESP/Version.h`](src/ESP/Version.h).

---

## Low Power Mode

OpenHaldex C6 is designed to live on a **permanent +12 V** feed without flattening your battery. With Low Power Mode configured correctly the controller draws approximately:

| State | Current |
|---|---|
| Sleeping (car off, WiFi off, CAN quiet) | **~14 mA** |
| Awake (CAN activity detected *or* WiFi client connected) | **~50 mA** |

There are three layers of power saving. Each layer builds on the previous one and all are configured from the **Settings** page.

---

### Layer 1 — Idle AP Shutdown *(on with CAN Sleep, which is on by default)*

After **5 minutes** with no WiFi clients (a phone on the AP, a browser, or a gauge heard over ESP-NOW) and the bus below the wake threshold, the controller shuts down the WiFi AP, Bluetooth and the LED. Turning **CAN Sleep** off keeps them up permanently.

When the frame rate rises above the threshold again (car unlocked or started), WiFi comes back on its own.

---

### Layer 2 — CAN Sleep *(optional)*

Enable the **CAN Sleep** toggle in Settings. When active:

- The ESP32-C6 CPU enters **light sleep** whenever FreeRTOS is idle, cutting CPU power consumption significantly.
- The TWAI (CAN) peripheral powers down during sleep but **preserves its registers and receive queue** across cycles, so no messages are lost on wake-up.
- The CAN transceiver chips remain powered and continue listening on the bus, so the first incoming frame wakes the controller instantly.

Light sleep and the CPU clock floor are set at boot, so toggling CAN Sleep takes full effect after a restart.

This mode gives the majority of power savings for most installs and is the recommended starting point.

---

### Layer 3 — CAN Sleep (Aggressive) *(optional, builds on Layer 2)*

Enable **CAN Sleep (Aggressive)** in Settings — everything from Layer 2 remains active, plus:

- **The CAN transceiver chips are completely shut down** (standby pin asserted). This eliminates the ~10 mA standby draw per transceiver.
- The CPU minimum clock drops to **10 MHz**.
- WiFi AP transmit power is trimmed to reduce active-client current.
- Wake is **interrupt-driven**: a GPIO ISR on each CAN_RX line fires on the first bus edge and re-enables the transceivers within microseconds. 

Use Aggressive mode when the car sits unused for days at a time and you want the absolute lowest standby current (~14 mA).

---

### How to set it up

Every car idles its CAN bus at a different rate, so the wake threshold has to sit just above your car's parked rate.

**Gen5: automatic**

Selecting a Gen5 generation asks *Enable CAN sleep and set it up automatically?* (and asks again whenever you switch back to Gen5). Say yes, then just use the car. The next time it is left with no phone connected, the controller:

1. switches on CAN Sleep and CAN Sleep (Aggressive),
2. waits until the car is parked: speed 0, engine off and ignition off (`ZAS_Kl_15` in Klemmen_Status_01, `0x3C0`),
3. averages the chassis frame rate for **15 minutes**, restarting if a phone connects, the ignition comes on or the car moves,
4. sets **LP Wake Threshold** to that average **+ 300 fps** and saves it.

It runs once. Sleep stays off until it has finished, so the controller never sleeps on a wrong threshold. The Controller Options card shows *armed* or the measured average.

**Manual (any generation)**

**Step 1 — Measure your Sleeping CAN rate**

1. Park and lock the car. Wait 15 minutes or until the Chassis bus goes fully quiet.
2. Stay connected to the OpenHaldex WiFi AP — the controller will remain awake while a client is connected.
3. Open the Web UI → **Settings** and watch the **Chassis fps** and **Haldex fps** counters.
4. Note the highest reading you see while the car is asleep. Some cars go fully quiet; others keep a gateway heartbeat of several hundred fps.

**Step 2 — Set the wake threshold**

5. Set the **LP Wake Threshold (fps)** slider a few hundred above the parked reading, e.g. parked at 800 fps → **1100** (the default).

**Step 3 — Enable Sleep and Disconnect**

6. Enable **CAN Sleep** (and optionally **CAN Sleep (Aggressive)**) in Settings.
7. **Disconnect from the WiFi AP** (close the browser / forget the network).

The controller will now sleep, drawing ~14 mA, and **wake automatically whenever the CAN frame rate rises above the threshold** — i.e. when you unlock or start the car.  The LED, CAN chips and CPU are all off/reduced.

<p align="center">
  <img src="/Images/ui-controller-options.png" alt="Settings — Controller Options card: CAN Sleep, CAN Sleep (Aggressive), Bench Mode, LP Wake Threshold with the live Chassis / Haldex frame rate, plus Broadcast over CAN, SavvyCAN and Live Diagnostics toggles" width="300">
</p>

*Settings → **Controller Options**: the two CAN Sleep toggles, Bench Mode, the **LP Wake Threshold** slider (here set by the Gen5 auto-setup) and the live **Chassis / Haldex fps** readout, alongside Broadcast over CAN, the SavvyCAN outputs, Live Diagnostics and LED brightness.*

> [!NOTE]
> **Standalone mode:** with no chassis bus, the Haldex ECU itself sleeps fully, so the slider is ignored: the module wakes at a fixed 50 fps of Haldex-bus traffic.

> [!NOTE]
> **Switched-ignition installs:** if the module is already powered off with the ignition, Low Power Mode saves little and is optional.  

### Bench Mode

The board can't tell the difference between *harnessed to a car that's asleep* and *no harness at all* — both look like zero CAN traffic — so on the bench, with CAN Sleep on, the WiFi drops after five minutes mid-session. **Bench Mode** (Settings, under CAN Sleep) holds the WiFi up regardless.

It's safe to leave on by accident: the moment either bus shows real traffic in a power cycle, Bench Mode stops applying and normal sleep resumes, so it can't weaken the parked-car battery protection once the unit is actually installed. The web UI also greys the toggle out while CAN is detected, so it can't be switched on while harnessed to a live car in the first place.

---

## Home WiFi (Bridge Mode)

Optionally the controller can **also** join a home or garage WiFi network as a client (`WIFI_AP_STA`), so it's reachable at `openhaldex.local` — or its LAN address, shown on the card — from a phone or laptop that's already on that network, without switching WiFi to **OpenHaldex‑C6**. The controller's own access point keeps running either way; leave the field blank and nothing changes.

Set it up on the **Diagnostics** tab under **Home WiFi (Bridge Mode)** (the same card is repeated on the **OTA** tab, because this is also how the phone gets internet for [Check for updates](#doing-it-from-the-ota-page)): pick the network from the scan (or type a hidden one), enter its password, **Save & Apply**. The card then shows connection state and signal strength.

<p align="center">
  <img src="/Images/ui-bridge-mode.png" alt="Diagnostics — Home WiFi (Bridge Mode) card, connected to a home network and showing its LAN address" width="300">
</p>

Two things worth knowing:

- The ESP32‑C6 has **one radio** shared between its AP and the client side. A scan or a connection attempt pulls it off the AP's channel for a second or two. The controller therefore only looks for the home network for **20 s after starting**, then **once every 5 minutes** — so a saved home network can't keep interrupting the AP while the car is away from home.
- Bridge mode mostly doesn't change [Low Power Mode](#low-power-mode): with no CAN traffic and nobody using the controller, it still sleeps after five minutes (and drops off the home network). A browser that has the UI open through the router *does* count as "somebody" — it holds WiFi up the same way a phone joined to the AP does, so an update over the bridge can't be cut off. On the bench with nothing open, use Bench Mode.

Endpoints: `GET/POST /api/wifi/sta` `{ssid, password}` (empty `ssid` disables) · `POST /api/wifi/sta/reset` · `GET /api/wifi/scan` (asynchronous — poll until `scanning` is false).

---

## Backup & Restore

A firmware + filesystem reflash can wipe the settings stored on the device, and nobody wants to re-type an Expert grid. **Diagnostics → Backup & Restore** exports the Expert tune, steering-angle lock scale, every setting, the frame edits of every generation (both modes), the IDs Long Learn holds back, the learn table and the WiFi names to a JSON file, and imports them back in one go. Older backup files still import. Each step is checked; if the controller refuses one, the import stops and says why.

WiFi passwords are **write-only** on the device and are never written to the file; after an import you're prompted once for any that were set.

<p align="center">
  <img src="/Images/ui-backup-restore.png" alt="Diagnostics — Backup & Restore card with Export Config and Import Config" width="300">
</p>

The same file format works from a computer with [`tools/openhaldex_config.py`](tools/openhaldex_config.py):

```
python tools/openhaldex_config.py export backup.json
python tools/openhaldex_config.py import backup.json
python tools/openhaldex_config.py import backup.json --tune-only
```

Contributed in [PR #39](https://github.com/Forbes-Automotive/OpenHaldex-C6/pull/39) by louij2, along with Bench Mode and bridge mode.

---

## DashCAN App (Bluetooth)

The controller also talks **Bluetooth LE** to the **DashCAN** mobile app, so the basics are on the phone without joining the **OpenHaldex‑C6** WiFi — and the app can stay connected to a DashCAN interface at the same time. The web UI remains the place for everything else (Expert maps, learning, generation setup, frame editing, OTA).

**From the app:**

- **Live** — mode buttons, controller on/off, lock target / actual, speed, throttle, rpm, boost, steering angle, CAN health and Haldex warnings (temperature protection, coupling open, speed limit).
- **Settings** — the settings you change per situation: force modes (TC off / hazard lights / external button → mode), release lock on brake / handbrake, no‑lock speed and throttle window, steering‑angle lock scaling, gradual lock release and its rate, live diagnostics, LED brightness. Changes made on the web UI show up in the app and the other way round.
- **Haldex diagnostics** — oil / plate / module temperatures, supply voltage, pump current and duty (and the pressure target / torque command on Gen4), from the same [Live Diagnostics](#live-diagnostics) pollers. Needs *Live diagnostics* switched on.
- **Gauges** — `AWD Lock`, `AWD Lock Target`, `Steering` and the Haldex temperatures can be placed on the app's dashboards and in drive recordings.

**Connecting.** With Bluetooth enabled (default), the app finds the controller as `OpenHaldex‑XXXX` and connects to the first one in range by itself; it can also be picked on the app's Bluetooth screen. Live data needs no pairing. The first change from a phone pairs it once:

- the **first phone** pairs without a code (the phone at most asks you to confirm);
- after that, **every new phone needs the 6‑digit pairing code**. It is shown in the app on an already paired phone and on the web UI (**Diagnostics → Bluetooth**).

**On the controller:** **Diagnostics → Bluetooth (DashCAN App)** has the enable switch, a *phone connected* indicator, the pairing code and **Forget Paired Phones** — this removes every paired phone, makes a new code, and lets the next phone pair without one again (also forget the device in the phone's Bluetooth settings). Bluetooth follows the WiFi into [Low Power Mode](#low-power-mode): it switches off when the car is parked and comes back with it.

<p align="center">
  <img src="/Images/ui-bluetooth.png" alt="Diagnostics — Bluetooth (DashCAN App) card: Enable Bluetooth on, phone connected, pairing code for another phone, Forget Paired Phones" width="300">
</p>

*Diagnostics → **Bluetooth (DashCAN App)** with a phone connected: the pairing code shown is the one a second phone needs.*

> [!NOTE]
> Until the first phone has paired — on a new controller, or right after Forget Paired Phones — anyone within Bluetooth range could be that first phone. Pair yours straight away; if a phone you don't know got there first, use Forget Paired Phones. Firmware updates are never done over Bluetooth.

The protocol is documented in [`documents/MOBILE_APP_OPENHALDEX.md`](documents/MOBILE_APP_OPENHALDEX.md), so other apps can use it too. Endpoints: `POST /api/ble/forget`; `bleEnabled`, `blePasskey`, `bleCodeRequired` in `/api/settings`; `bleConnected`, `bleCodeRequired` in `/api/dashboard`.

---

## Installation

>[!TIP]
> ### Optional Plug & Play Harness (Recommended)
>
> Recommended for quick installation (and removal) — typically **<10 minutes** on Generation 1, 2 and 4 (8-pin).
> Harnesses are ordered separately: one harness covers Generation 1 to 4, Generation 5 has its own.
> The latest harnesses for Generation 5 (6-pin) are even simpler and you'll be experiencing your Haldex controller in less than 30 seconds:

- Lift the rear seat
- Split the factory 6-pin Haldex connector
- Install your new harness & OpenHaldexC6 Controller
- Drive it (you could put the seat back down too, if you want!)

> For Generation 1, 2 and 4 (8-pin):

- Remove original connector and install the long end of the harness onto the differential.
- Route the long end along with the original connector back into the boot floor via. the OEM grommet
- Install and secure the OpenHaldexC6 Controller to the new harness, pairing it with the original plug

For full step‑by‑step instructions see the **[OpenHaldex-C6 Installation & Assembly Manual](docs/OpenHaldex-C6-Installation-Manual.pdf)** (also on [openhaldex.com](https://openhaldex.com/docs/OpenHaldex_Installation_Guide.pdf)).

**Installation & Assembly Manual:** [docs/INSTALLATION.md](docs/INSTALLATION.md) (print-ready PDF: [docs/OpenHaldex-C6-Installation-Manual.pdf](docs/OpenHaldex-C6-Installation-Manual.pdf)): the plug pinout, making up the MX23A plug, the harness and Y-branch wiring, and first setup.

▶ **Installation demo (YouTube Short):** https://youtube.com/shorts/iUkNh9NbyKY?si=IhgqLIi0WM8wXqe9

▶ **Installation demo (YouTube Short):** https://youtu.be/Wu-u-Dz1444

> [!WARNING]
> ### Manual Wiring (No Harness)
>
> Modules sold without a harness include connector pins for manual wiring. This is a little harder and more involved than using the optional harness, but following the installation guide above it can still be completed easily. Give us a shout if you need a hand.

Gen1, Gen2 and Gen4 (8-pin):
- Chassis Connector: `1J0‑973‑714`
- Haldex Connector: `1J0‑973‑814`

Gen5 (6-pin):
- Haldex Connector — `VW 1J0‑973‑713`
- Vehicle Connector — `VW 1J0‑973‑813`

Build this as a **Y-branch** harness between the two VW 8 or 6-pin connectors, with a long tail to the MX plug.

Routing summary:

- **Permanent power (Term30) and ground must also be branched to the OpenHaldex controller**:
  - Term30 -> MX Pin 1
  - Ground -> MX Pin 2
  - Gen1, Gen2 and Gen4: the 8-pin connector has no Term30, so take Term15 (pin 1) to MX Pin 1 (the controller then runs with the ignition), or use a separate fused permanent feed
  
- Chassis CAN is taken from the Vehicle side and sent to the controller (6-pin pins shown; on the 8-pin it's pins 7 / 8):
  - Vehicle Pin 5 -> MX Pin 3 (Chassis CAN Low)
  - Vehicle Pin 6 -> MX Pin 4 (Chassis CAN High)

- Returned CAN from the controller then goes to the Haldex side (8-pin: pins 7 / 8):
  - MX Pin 5 -> Haldex Pin 5 (Haldex CAN Low)
  - MX Pin 6 -> Haldex Pin 6 (Haldex CAN High)

Generation 1, 2 and 4 (8-pin):
- Vehicle Connector — `VW 1J0‑973‑714`:

| Pin | Signal | Notes |
|----|------|------|
| 1 | Term15 | Pass-through: Vehicle → Haldex and branch to MX Pin 1 |
| 2 | Ground | Pass-through: Vehicle → Haldex and branch to MX Pin 2 |
| 3 | Brake Light | Pass-through: Vehicle → Haldex |
| 4 | Handbrake | Pass-through: Vehicle → Haldex |
| 5 | K-Line | Pass-through: Vehicle → Haldex |
| 6 | N/A | Not Used |
| 7 | Chassis Low | To MX Pin 3 (chassis side) |
| 8 | Chassis High | To MX Pin 4 (chassis side) |

- Haldex Connector — `VW 1J0‑973‑814`:

| Pin | Signal | Notes |
|----|------|------|
| 1 | Term15 | Pass-through: Vehicle → Haldex |
| 2 | Ground | Pass-through: Vehicle → Haldex and branch to MX Pin 2 |
| 3 | Brake Light | Pass-through: Vehicle → Haldex |
| 4 | Handbrake | Pass-through: Vehicle → Haldex |
| 5 | K-Line | Pass-through: Vehicle → Haldex |
| 6 | N/A | Not Used |
| 7 | Haldex CAN Low | From MX Pin 5 (Haldex side) |
| 8 | Haldex CAN High | From MX Pin 6 (Haldex side) |

![Generation 1, 2 and 4 (8-pin) Y-branch harness: pins 1 to 5 straight through, Term15 and ground spliced to MX pins 1 and 2, chassis CAN (pins 7 / 8) to MX 3 / 4, MX 5 / 6 back to Haldex pins 7 / 8](/Images/openhaldex-harness-gen1-2-4-8pin.png)

Generation 5 (6-pin):
- Vehicle Connector — `VW 1J0‑973‑813`:

| Pin | Signal | Notes |
|----|------|------|
| 1 | Term15 | Pass-through: Vehicle → Haldex |
| 2 | Ground | Pass-through: Vehicle → Haldex and branch to MX Pin 2 |
| 3 | Term30 | Pass-through: Vehicle → Haldex and branch to MX Pin 1 |
| 4 | N/A | Not used |
| 5 | Chassis Low | To MX Pin 3 (chassis side) |
| 6 | Chassis High | To MX Pin 4 (chassis side) |

- Haldex Connector — `VW 1J0‑973‑713`:

| Pin | Signal | Notes |
|----|------|------|
| 1 | Term15 | Pass-through: Vehicle → Haldex |
| 2 | Ground/MALT | Pass-through from Vehicle side |
| 3 | Term30 | Pass-through from Vehicle side |
| 4 | N/A | Not used |
| 5 | Haldex Low | From MX Pin 5 (Haldex side) |
| 6 | Haldex High | From MX Pin 6 (Haldex side) |

![Generation 5 (6-pin) Y-branch harness: pins 1, 2 and 3 straight through, Term30 and ground spliced to MX pins 1 and 2, chassis CAN (pins 5 / 6) to MX 3 / 4, MX 5 / 6 back to Haldex pins 5 / 6](/Images/openhaldex-harness-gen5-6pin.png)

### MX23A12NF Connector Pinout

| Pin | Signal | Notes |
|----|------|------|
| 1 | Vbatt | +12 V |
| 2 | Ground/MALT | Ground |
| 3 | Chassis CAN Low | To chassis/ECU side |
| 4 | Chassis CAN High | To chassis/ECU side |
| 5 | Haldex CAN Low | To Haldex differential |
| 6 | Haldex CAN High | To Haldex differential |
| 7 | Switch Mode External | +12 V to activate |
| 8 | Brake Switch In | +12 V input |
| 9 | Brake Switch Out | Gen1 / 2 differentials only |
|10 | Handbrake Switch In | +12 V input |
|11 | Handbrake Switch Out | Gen1 differentials only |

---

## Firmware Installation (ESP Web Tools)

Firmware can be installed directly from your browser using **ESP Web-Tools**.  
This is the recommended method for most users.

1. Connect the OpenHaldex-C6 controller to your computer using a **data-capable USB-C cable**.
2. Open the firmware installer page: **[Module Software Updater](https://forbes-automotive.com/pages/module-software-updater?utm_source=github&utm_medium=readme&utm_campaign=openhaldex)**
3. Click **Connect** and select the OpenHaldex serial port.
4. Click **Install** and follow the prompts.
5. Wait for the firmware to flash and the device to reboot.

> [!NOTE]
> Some USB-C cables are **power-only** and will not work for flashing.  
> If the device does not appear, try a different cable or USB port.

---

## OTA Updates (Wi‑Fi)

Once a controller is already running firmware **8.00.0 or later**, it can also be updated wirelessly over its own Wi‑Fi AP instead of by USB. This is a **two‑step process**, because the filesystem (web UI) and the firmware (application code) live on separate flash partitions and are updated independently:

1. **Step 1 — Filesystem update** (`POST /ota/update/fs`, uploads `littlefs.bin`)  
   Updates `index.html`, `app.js`, `style.css` and other web assets. From 11.00.3 most of these are stored gzipped in `littlefs.bin` (packed at build time by `tools/gzip_webui.py`), so the image is smaller and the pages load faster; the browser unpacks them, nothing changes on screen. From 11.00.4, `index.html` and `app.js` stay uncompressed so that units still on 11.00.2 or older (which look for those exact files) accept the update. The device does **not** reboot after this step — it's meant to be followed immediately by Step 2.
2. **Step 2 — Firmware update** (`POST /ota/update`, uploads `firmware.bin`)  
   Updates the application itself. The device reboots automatically once the upload finishes.

Both endpoints accept an optional `?sha256=<hex>` query parameter; when present the device hashes the upload as it arrives and refuses to activate an image that doesn't match. They need no password, but are **safety‑gated**:

- On the **bench** (no CAN detected), updates are allowed at any time.
- In the **vehicle** (CAN detected), an update is only allowed when the vehicle is stationary, both CAN buses are healthy, the controller is disabled or forced to Stock, and no Haldex temperature‑protection fault is active. `GET /ota/check` reports live pass/fail plus the reason if blocked.

After a firmware update the new image boots in a **pending‑verify** state (ESP‑IDF's rollback mechanism). It is only marked valid — cancelling the automatic rollback — once the web UI has been reached on the new image, or after 60 s of uptime; a build that crash‑loops before either point is reverted to the previous working firmware by the bootloader on the next reset, so a bad flash can't strand the car.

Other useful endpoints: `GET /ota/info` (current version, web‑UI version, chip, free heap, running partition), `GET /ota/fsinfo` (remounts the filesystem and reports the web‑UI version it holds — used to verify Step 1 before Step 2) and `GET /ota/health` (simple liveness check).

### Doing it from the OTA page

The **OTA** tab has three ways in, all ending in the same guided sequence (filesystem → verify → firmware → reboot) through the safety‑gated endpoints above. Nothing on the controller ever fetches from the internet; in every case it's the **browser** that gets the files and pushes them to the device.

**Option 1 — straight from GitHub.** The browser needs internet *while it can still reach the controller*. The reliable way to get that is [bridge mode](#home-wifi-bridge-mode): join the controller to your home/garage router (the **Home WiFi** card is repeated on the OTA tab for this), put the phone on the same network, and open the address the card shows. The phone keeps its normal internet and the controller is one hop away. On the bare **OpenHaldex‑C6** AP most phones drop mobile data, so that route is best‑effort.

1. Press **Check for updates**. The page first pings the controller — if it can't be reached you get a **Retry** and told why (wrong network, or the controller has gone to sleep). Then it fetches the release list. With no internet it reads the controller's bridge status and says exactly what to do next: join the network the controller is already on (address included), fix a configured‑but‑dropped link, or **Set up Home WiFi** (jumps to the card).
2. Pick a version. Newer stable releases are listed by default; tick **Show beta / older versions** to roll back. Rollback is allowed — the confirm warns that older releases may not have this page, so coming forward again could mean USB. Releases whose images don't fit this controller's flash layout (9.00.0 and older, from before the Bluetooth layout change) aren't listed, because they can only go on over USB.
3. **Install**. Each image is downloaded with a progress bar and uploaded, the filesystem is verified, then the firmware goes in and the page waits for the reboot.

Where the list comes from: [`Releases/releases.json`](Releases/releases.json) (notes, date, channel, `ota` flag, size and SHA‑256 per image — written by `tools/make_release.py`, which rescans every `Releases/V*/` folder; run it with `--reindex` after dropping a folder in by hand) merged with the `V*` folder listing from the GitHub API. A folder that isn't in the index yet still shows up, tagged *unverified* (no checksum, no notes); a folder deleted from GitHub disappears even if the index still lists it. `raw.githubusercontent.com` is tried first, then the jsDelivr mirror of the same repo.

**Option 2 — from files already on the phone, no internet needed.** Somewhere with signal, download `littlefs.bin` and `firmware.bin` from the newest `V…` folder under [`Releases/`](Releases/) (GitHub's **Download raw file** button). Back on the controller's WiFi, pick both files in one go — each is identified by its contents, not its name — and **Install picked files** runs the same sequence.

**Manual Upload** — the original one‑file‑at‑a‑time card: **Filesystem (web UI)** → `littlefs.bin`, then **Firmware (application)** → `firmware.bin`. The step tracker keeps its place across the reboot.

Keep the page open and the screen on during an install. While a browser is on the UI — including through the home router — the controller won't switch WiFi off for [Low Power Mode](#low-power-mode), and never while an upload is being written.

<p align="center">
  <img src="/Images/ui-ota.png" alt="OTA tab — device information, the update safety gate and the two-step filesystem / firmware uploader" width="300">
</p>

*OTA tab: the running firmware, the safety gate that has to read **Allowed** before an upload is accepted, and the two-step uploader (Filesystem first, then Firmware).*

> [!NOTE]
> USB via ESP Web‑Tools (above) remains the recommended method for a controller's **first** flash or for recovering from a failed update; OTA is for updating a controller that's already running.

> [!IMPORTANT]
> The first release with [Bluetooth](#dashcan-app-bluetooth) changes the flash layout (bigger firmware slots, smaller web‑UI partition). A partition table can't be changed over the air, so that release is installed **once over USB** with ESP Web Tools; settings are kept. It is not offered by the OTA page on older firmware. Later updates work over OTA again.

---

## Status Indicators

Throughout the Web UI — Diagnostics, CAN health, force‑mode sources, and similar live readouts — status is shown as a coloured pill or dot using a consistent convention:

| Colour | Meaning |
|---|---|
| 🟢 Green | Healthy / On / Available — the signal is present and in the expected state |
| 🔴 Red | Unhealthy / Off / Inactive — the signal is present but reporting a bad or inactive state |
| 🟠 Orange | Unavailable — no value has been received for this field (e.g. not applicable to the selected Haldex generation, or data hasn't arrived yet) |

This applies to items such as Chassis/Haldex CAN health, steering health, ASR/TC status, hazard and brake/handbrake inputs, and the OTA safety banner (`SAFE` in green / `NOT SAFE` in red). On MQB, the **Drive Mode** card underneath CAN Information shows the car's drive mode select (see [Drive Mode Select](#can--force-mode-drive-mode-select-mqb)).

On the dashboard, the **Haldex State** legend decodes the state byte for the selected generation: PQ fault flags on Gen1 / 2 / 4, and on Gen5 / VAQ the drive mode the unit is running plus its status (Starting Up / Available / Not Available / Out of Step).

From V11 each generation's own health bits are decoded as the unit's code really sets them. When the Haldex reports a fault, limp, over-temperature, AWD lamp, a temperature-sensor fault or a stored fault, a red **Haldex Warning** card appears at the top of the dashboard naming it, and the Haldex Data card shows each one as a tile next to the Haldex temperature. Diagnostics also shows **ABS Braking (CAN)**.

<p align="center">
  <img src="/Images/ui-haldex-warning.png" alt="Dashboard — red Haldex Warning card (over-temperature protection) above the Haldex Data card with the health tiles" width="300">
</p>

*Dashboard: the Haldex has pulled the clutch back to cool down, so the red Haldex Warning card names it, with the temperature and each health bit on the Haldex Data card underneath.*

<p align="center">
  <img src="/Images/ui-diagnostics.png" alt="Diagnostics tab — CAN status pills, CAN information (mode, force-mode sources, steering, ASR/TC, hazards), brake / handbrake signals and system info" width="300">
</p>

*Diagnostics: both CAN buses healthy, the decoded chassis signals (steering health and angle, ASR/TC, hazards), the brake and handbrake input/output pills, plus chip, CPU load, free heap and firmware at a glance.*

---

## CAN Sniffing (SavvyCAN / GVRET)

Adding more functionality couldn't be easier - you just need to know the feature you want and grab some CAN data to help implement it.  Using the SavvyCAN interface, you can listen to the CAN messages to see what the car is talking about...

> [Thanks to Maetro for this feature!]

Enable **Analyzer Mode** in the setup menu to capture CAN frames.

> [!WARNING]
> Since 11.00.18 the controller keeps running while Analyzer Mode is on, and the frames it sends the Haldex are logged on bus 1 next to the Haldex's replies. For a stock capture, put it in Stock first. (Before 11.00.18, Analyzer Mode switched the controller off, so every log was stock whatever mode was picked.)

> [!NOTE]
> From 11.00.19 the analyzer can be switched without the Setup page: over WiFi with `POST /api/analyzer` (`{"serial":true}` / `{"wifi":true}`, or `?serial=1`, `?wifi=1`, `?off=1`; `GET` shows the state), and over USB by sending `ANALYZER 1` to the serial lab (GVRET command `F1 7E` gives the port back to the lab). Neither is saved: a reset returns to normal. On the CAN FD board, CAN FD frames are sent as GVRET opcode 20 (`F1 14`); SavvyCAN's own FD parser mangles frames longer than 8 bytes (SavvyCAN issue #1121), so use HaldexTool or the serial lab `FDMON` for an FD capture.

### SavvyCAN Connection

1. Connect to the OpenHaldex Wi‑Fi AP
2. In Settings, enable SavvyCAN via WiFi

3. In SavvyCAN:

``` 
Open 'Connection'
```

```
Add New Device Connection → Network Connection (GVRET)
```

4. Enter:

```
IP: 192.168.1.1
Port: 23
```

5. Set CAN speed:

```
500000
```

(`250000` when Generation 2 - Volvo P2 (Pre-Facelift) is selected.)

### Serial Connection

SavvyCAN can also connect directly over USB without needing Wi‑Fi:

1. Connect the OpenHaldex controller via USB-C
2. In Settings, enable SavvyCAN via Serial
3. In SavvyCAN, add a new device connection → **Serial Connection (GVRET)**
4. Select the correct COM port and set the speed to **500000**

### Recording From a Laptop (no SavvyCAN)

[`tools/can_capture.py`](tools/can_capture.py) (contributed by Luca C) turns analyzer mode on, records each step of a test as a named phase over the same WiFi GVRET link, then turns analyzer mode off again. `analyze` lists every ID on each side (car / Haldex), names what it can from a DBC and the firmware's own ID list, flags anything unknown, and shows what appears, disappears or changes between phases:

```
python tools/can_capture.py --host 192.168.1.1 capture armed --seconds 30
python tools/can_capture.py --host 192.168.1.1 capture locked --seconds 30
python tools/can_capture.py analyze --dbc vw_pq.dbc
```

> [!WARNING]
> The controller keeps running during a capture (11.00.18 on) - pick Stock first for a stock capture. If a capture is interrupted, run `python tools/can_capture.py --host 192.168.1.1 off`.

---

## Live Diagnostics

OpenHaldex can request data from the Haldex ECU for **live measurement data** and display it in the Web UI - just like a scan tool would. This occupies the module's diagnostic channel, it is controlled by a single **Enable Live Diagnostics** toggle in Settings that is **off by default** — however if you use VCDS, ODIS or another diagnostic tool, it will automatically turn itself off until the scan tool is removed.

> [!WARNING]
> On some cars enabling Live Diagnostics can log fault codes or light dash warnings (e.g. the AWD / Haldex lamp). If you see this, switch it off - nothing else is affected.

When enabled, the controller automatically uses the correct protocol for the configured generation — there is nothing else to select.

Every value below has been traced back to where the module's own firmware gets it, either from a sensor or from one of its internal models (11.00.10). Each one is labelled for what it really is: measured, commanded or modelled.

### Gen5 (MQB `0CQ` / PQ `0AY` / `0CQ` VAQ) — UDS

Gets data from the Haldex ECU over ISO‑TP / UDS and decodes:

- Terminal (supply) voltage
- **Module temp 1 and 2**: two real temperature sensors in the control unit, on separate inputs, with one used as the other's backup. VCDS calls the second one "clutch temperature", but it isn't in the clutch pack.
- Cooling‑fin temperature: the module's thermal model, not a sensor
- Pump motor current (measured), pump PWM duty (commanded) and pump motor voltage (calculated by the module from duty, supply and current)
- Clutch torque applied (%), the same value the module sends on CAN
- Front/rear axle speed difference (not on the VAQ)

Gen5 has no pressure sensor, valve or oil‑temperature reading, so none of these is shown. The temperature scaling has also been **confirmed against VCDS** by heat‑soaking bench modules across the full range.

### Gen2 (`7H0` / `1K0`) / Gen4 (`0BR` / `0BS` / `2K0`, also `0AY907554C`) — KWP2000 over VW TP2.0

The PQ‑platform controllers are diagnosed with **KWP2000 tunnelled over VW TP2.0** rather than UDS. OpenHaldex opens the TP2.0 channel, starts a diagnostic session and reads the measuring blocks. Gen4 (confirmed against VCDS):

- Oil temperature (sensor) and clutch plate temperature (the module's model)
- Supply voltage
- Clutch pressure **target**: Gen4 reports what it is aiming for, not its pressure sensor
- Clutch torque command
- Valve duty (%) and valve current (A, measured)
- Pump duty (%) and pump motor current (A)

Gen2:

- Oil temperature and **measured** clutch oil pressure
- Supply voltage
- Brake‑light switch and CAN status (engine / ABS / cluster / steering sensor received)

- Pump motor current, valve duty and valve current. These groups sit behind the module's standard security login, which OpenHaldex does itself. If the module ever refuses the key, OpenHaldex saves that, stops trying (even after a reboot) and shows a highlighted warning with the seed and key on the card. **Allow one more try** clears it.

Raw measuring‑block bytes are also exposed.

### Ford Kuga Mk1 — Ford KWP2000

Read from the AWD module on 0x761 / 0x769 in its normal session (OpenHaldex never changes the module's session, because that would stop its normal control): oil temperature, supply voltage, measured clutch pressure, pressure target, valve current and pump motor current. The pressure readings in bar are **provisional** until checked against a gauge on a working coupling. On the newer 9V4N firmware the two pressures show as raw values, and it has no valve‑current reading.

### Magna TorquSplit (Gen6) — UDS on both halves

Lock % and estimated torque per half come from the status frames all the time. With Live Diagnostics on, OpenHaldex also reads each half over UDS (extended session, no login):

- Actuator position and actuator temperature
- Clutch temperature
- Motor current (right half only) and supply voltage

The estimated torque (Nm) uses a scale that hasn't been measured yet.

### Volvo P2 / P3 / P1 — Volvo D2

The Volvo AWD module's CAN reply carries the clutch pressure and its fault / limp state, but not its temperature. With Live Diagnostics on, OpenHaldex reads the **oil temperature** from the module over Volvo's own diagnostic protocol every 2 seconds and shows it on the Haldex temperature tile.

<p align="center">
  <img src="/Images/ui-live-diag-uds.png" alt="Dashboard — UDS Data (MQB) card for Gen5: terminal voltage, module / clutch / fin temperatures, clutch current, PWM, voltage and blockage" width="300">
  &nbsp;&nbsp;
  <img src="/Images/ui-live-diag-kwp.png" alt="Dashboard — Live Data (TP2.0) card for Gen2 / Gen4: oil and plate temperature, supply voltage, oil pressure, estimated torque, clutch duty and valve current" width="300">
</p>

*Dashboard: with Live Diagnostics enabled the standard Haldex Data card is replaced by the **UDS Data (Gen5)** card on Gen5 (left) or the **Live Data (TP2.0)** card on Gen2 / Gen4 (right).*

> [!NOTE]
> Live Diagnostics pauses while VCDS or another scan tool is connected and resumes about 4 seconds after it leaves. If a tool still will not connect, turn this setting off.  Excessive CAN traffic can cause spurious dash errors.

---

## Fault Codes

The **Fault Codes** card on the **Diagnostics** page reads and clears the Haldex module's own fault codes, the way a scan tool would. Press **Read Fault Codes** to list what's stored; **Clear Fault Codes** wipes them and reads again straight away, so anything that comes straight back shows up.

| Generation | Protocol | Codes shown as |
|---|---|---|
| Generation 1 | K-line only - use VCDS | - |
| Generation 2 (`7H0` / `1K0`), Generation 4 (`0BR`) | KWP2000 over VW TP2.0 | VAG 5-digit code + status |
| Generation 5 (`0CQ`, `0AY`, VAQ), Land Rover, Volvo SPC | UDS (ISO-TP) | SAE code + failure type, active / stored |
| Generation 6 Magna TorquSplit | UDS on both halves (CAN FD on Generation 61) | `L 3113` / `R 3313` + meaning, active / stored |
| Ford Kuga | Ford KWP2000 | SAE code + status |
| Volvo P2 (Gen2 / Gen3), Volvo P1, Volvo P3 (Gen4) | Volvo D2 over CAN, module `0x1A` | `AWD-xxxx` |
| GM, Ford Focus RS, SAAB | Not yet - diagnostic address still to find | - |

- Live Diagnostics pauses itself while a read or clear runs, so the two never talk to the module at once. A connected scan tool (VCDS / ODIS) always has priority.
- Bench-proven on the Volvo P3. The VAG generations use the same channels Live Diagnostics already uses, but haven't been read on a module yet - please report what yours shows.
- From USB, the serial lab commands `FAULTS` and `FAULTSCLR` do the same.

<p align="center">
  <img src="/Images/ui-magna-faults.png" alt="Diagnostics — Fault Codes card on a Magna TorquSplit: two stored codes, L 3113 and R 3113" width="300">
</p>

---

## Frame Editing (Adding/Removing CAN Signals)

From the **Diagnostics** page you can enable or disable OpenHaldex's editing of **individual CAN frames** for the selected Haldex generation.

- Each editable frame for the current generation is listed as a checkbox.
- **Checked** = **ours**: OpenHaldex sends its own whole frame for that ID (as standalone does) and the car's copy is held back. **Unchecked** = **the car's**: the car's own frame goes through untouched. Same rule in Normal and Standalone mode (from 11.00.7; before, a checked frame in Normal mode only had a few bytes edited).
- Changes apply immediately and are saved per generation.
- A **Reset to Defaults** button restores the generation's standard set.

This is useful for **understanding** which edited frame upsets a Haldex learn procedure or causes fault codes, for tailoring behaviour on unusual vehicles, or for adding/removing specific signals during development.

<p align="center">
  <img src="/Images/ui-frame-editing.png" alt="Diagnostics — Frame Editing (Advanced) card listing each editable CAN frame for the selected generation as a toggle, with Reset to Defaults" width="300">
</p>

> [!NOTE]
> Frame editing can apply to both 'Normal' and 'Standalone' modes and only to the currently selected generation.

---

## Source Code

The firmware is a PlatformIO project (`platformio.ini`, ESP32-C6, Arduino). The source in `src/` is grouped by job:

| Folder | What's in it |
|---|---|
| `src/CAN` | Both buses (`CAN`, `CANFD` for the CAN FD board), the chassis side (`Chassis`), the Haldex side (`Haldex`), every CAN ID (`CANID.h`) and every checksum / CRC / counter (`Checksum`) |
| `src/CAN/Standalone` | The frames OpenHaldex builds itself, one file per make (`VAG_Gen1` ... `VAG_Magna`, `Ford`, `GM`, `LandRover`, `SAAB`, `Volvo`) and the scheduler that sends them |
| `src/CAN/Diag` | Diagnostics, one file per protocol: `UDS`, `KWP_TP20` (VW Gen2 / Gen4), `Ford_KWP`, `Volvo_D2`, `Magna`, and `DTC` (the fault-code list) |
| `src/Control` | The lock calculation (`Lock`) |
| `src/ESP` | Settings storage (`EEP`, `Settings`), tasks, globals, shared definitions (`Defs.h`) and the version history (`Version.h`) |
| `src/IO` | Buttons, LED, brake / handbrake outputs, board detection |
| `src/UI` | Web server and API, Wi-Fi, Bluetooth, ESP-NOW, OTA, the SavvyCAN analyzer and the serial lab |

Everything per generation is written in one order: Gen1, Gen2, Gen4, Gen5, Magna, then Ford, GM, Land Rover, SAAB and Volvo. `include/` only holds the ESP-NOW / CAN gauge protocol headers shared with can2gauge and adc2can. The web page is in `data/`.

---

## PCB & Enclosure

Gerber files are in the **PCB** folder and enclosure designs are in the **Enclosure** folder.  You can use these to get your own units if you wish.

Pinout and functionality remain consistent across supported enclosure versions.

The V3 enclosure is a shell and base, held together by 4 × M3 × 10 button head screws that go up through the base and PCB into M3 heat-set inserts in the shell.

![OpenHaldex-C6 V3 enclosure assembly: button pin, shell, PCB, base and screws coming together](/Images/enclosure-assembly.gif)

![OpenHaldex-C6](/Images/BoardTop.png)
![OpenHaldex-C6](/Images/BoardBottom.png)

---

## Nice to Haves

- Flashing LED indicator when CAN message transmission fails

---

## Acknowledgements

- **A Banging Donk** — [Original OpenHaldex project](https://github.com/ABangingDonk/OpenHaldexT4) for Gen1 vehicles
- **Chris (meatro) — OpenHaldex‑S3** — [OpenHaldex‑S3](https://github.com/meatro/OpenHaldex-S3) (MIT). Portions of the map editor / Expert Mode, CAN View, web UI, PlatformIO structure and API control derive from this project
- **RktBox (Kile Thomson) — OpenHaldex‑Edge** — [OpenHaldex‑Edge](https://github.com/Kile-Thomson/OpenHaldex-Edge). The geometry‑compensated per‑corner slip calculation (Ackermann wheel‑radius model) and the ESP_14 **Launch PWM Floor** (`BR_Vorg_*_Min` raise) were adopted from this project
- **jilleb — MQB-FPA** — [MQB-FPA](https://github.com/jilleb/MQB-FPA). The MQB drive profile and drive mode numbers behind [Drive Mode Select](#can--force-mode-drive-mode-select-mqb) (Comfort / Normal / Sport / Offroad / Eco / Race / Individual / Snow) come from this project's reverse engineering of the gateway's drive profile (FPA) data
- **Arwid Vasilev** — PCB redesign (V1.02)
- **LVT Technologies** — OTA update integration (now deprecated, but still appreciated)

---

## Licensing

OpenHaldex‑C6 is **open source** under the permissive [MIT License](https://opensource.org/licenses/MIT). The firmware source and the hardware design files (Gerbers, schematics, PCB layouts and enclosure files) are published so you can freely build, inspect, modify, redistribute and fabricate a controller for any purpose, including commercial use, subject only to preserving the copyright and license notices.

- **Forbes Automotive original code and hardware design files** (Gen2 / Gen4 / Gen5 work, PCB Gerbers, schematics and enclosure files) — **MIT License**. See [LICENSE.md](LICENSE.md).
- **OpenHaldex‑S3 derived portions** (Chris / meatro) — **MIT**. These remain under MIT; the MIT notice must be preserved.
- **OpenHaldex‑Edge derived portions** (Rekt / Kile Thomson) — per‑corner slip geometry and Launch PWM Floor. Attribution is retained in the source and in the third‑party notices.
- **Original OpenHaldex (Gen1, ABangingDonk)**.

Full attribution and upstream license texts are recorded in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). If you redistribute source or binaries, keep the third‑party notices and license texts with the distribution.

> **In short:** use it, build it, modify it, redistribute it — that's all encouraged. Just keep the copyright and license notices intact.

---

## Disclaimer

> [!CAUTION]
> This device modifies Haldex behaviour and should only be used **off‑road or on a closed course**.
>
> The unit may behave unpredictably and could increase drivetrain wear.
>
> **Use at your own risk.** Forbes Automotive is not responsible for damages resulting from the use of this device or software.
