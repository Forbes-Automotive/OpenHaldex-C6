#pragma once
#include "ESP/Defs.h"

// Current firmware version
#define FW_VERSION "12.00.12" // also bump data/version.json ("fs")

// Hardware (PCB) version shown in System Info. One board so far; when a second
// one exists, readBoardRev() (OpenHaldexC6_defs.h, not written yet) picks it.
#define BOARD_VERSION "1.0"

/*
Version Control:

*** remember and update FW_VERSION in '_defs.h' ***

V1.00.0 - basic code for testing
V1.01.0 - added in reliable mode changing and eeprom saving
V1.02.0 - confirmed Gen1 (OEM & Standalone), Gen4 (Standalone)
V1.03.0 - confirmed Gen2, updated general codebase
V1.04.0 - added feedback for incoming brake/handbrake sensors.  Added options to invert if required
V1.05.0 - brake out GPIO mapped incorrectly - changed
V1.06.0 - added 6040 split
V1.07.0 - added OTA updates (!) Thanks to Sasha!
V1.08.0 - Sorted crash when long press / WiFi reset
V1.09.0 - revised throttle AND speed setpoints to work together with enable/disable lock - thanks to Chris!
V1.10.0 - added custom mode to allow custom lock percentage (based on speed/throttle/body)
V1.11.0 - added SavvyCAN

V2.00.0 - changed to PlatformIO / VS Code
V2.01.0 - added custom UI with:
        > 'on TC, enable 5050' checkbox & 'on ext. button hold, enable 5050' checkbox
        > expert editor with 7x7 array of speed/throttle/lock
V2.02.0 - added ECU speed stale, use ABS, confirmed TC flag (Bremse_1)
V2.03.0 - added speed at Bremse_3 and 'Restore Defaults' clearing onhaldex binary state Expert without refresh.  
V2.04.0 - added Force Mode (rather than fixing lock at 100% when TC active), changed Speed/Throttle/Lock Axis text
V2.05.0 - added Lock Target to Stock - this ensures that a % is achieved when TC/ExtBtn is enabled
V2.06.0 - added Haldex State in binary to better understand the state of the Haldex 
V2.07.0 - copied actual lock to requested lock in stock mode so it looks 'cleaner'
V2.10.0 - release
V2.10.1 - fixed the CAN health - always showed Unhealthy because it wasn't updating the flag

V3.00.0 - added support for Gen5 and Gen4 GM/SAAB Gen4 (but logged under 41 as in 4.1 since it's a variant of Gen4)
V3.00.1 - added 'Disable Onboard Button' and 'Disable External Button' options to allow disabling of the onboard button & added Learn Haldex function

V4.00.0 - added support for Gen41 dual-bus (late Insignia) - standalone frames, plus feedback decoding per GMW8762 PPEI
V4.00.1 - added low power mode to disable WiFi AP when no CAN traffic for 5+ minutes and no clients connected, to reduce power consumption when used in a parked car. WiFi restarts automatically when CAN traffic returns.
V4.00.2 - added Password Protection

V5.00.0 - added 'Fix Hunting' option to switch Motor_11 to BPK packing, which can help with hunting at partial lock on 554K controllers

V6.00.0 - added interrupt-based CAN handling, revised Hazard force mode handling, added LED brightness control, adjusted sleep configuration for low power mode 
V6.01.0 - added WiFi naming and better sleep configuration for low power mode, added 'Follow Hazard' force mode option, added 'Disable Hazard Force Mode' option to allow disabling of hazard force mode when the hazard switch is active, added 'Hazard Force Mode Source' option to select which CAN signal is used to trigger hazard force mode (Blinkmodi_02 vs GATEWAY_72)

V7.00.0 - added support for Gen5 (0AY) Haldex - a mix of Gen2 and Gen4 (but ultimately Gen5 chassis).

V8.00.0 - added support for Ford (based on example CAN data, totally untested!)
V8.00.1 - added fix for password and SSID change

V8.00.2 - added fix for TC/hazards not re-enabling stock mode

V8.00.3 - added drop-down options for adding/removing CAN signals if learn isn't 'clean'
        - when this was first developed the frames that 'changed' the Haldex response were ported to the non-standalone version
        - but there could be room for some 'additional'.  This allows the user to add additional frames to mirror standalone 
        - fixed bus recovery (would not recover...)
        - minor UI tweak so that force modes display better (single line)
        - added TP2.0 (ported from Can2Cluster) / VCDS logged (1K0 554C)
        - added new scaling for UDS - 0CQ 554C/D - proven on bench and logged with VCDS
        - minor lock tweaks on 0CQ to target 100% cleaner

V9.00.0 - shared Forbes Automotive UI theme; automatic product web-asset
          cache-nosave; OTA tab (see below).
        - Long Learn (Settings): automated frame-block learning:
          all blocks on, (Gen5) Launch PWM Floor stepped until the learn is smooth, then each
          additional block removed one at a time (any effect = kept on, else off),
          confirmation learn on the final set, live tracker, chassis notes and a
          .txt report export. Manual Learn now shares the same sweep code.
        - fixed Gen5 (0CQ VAQ, gen 52) being rejected by the settings API and
          skipped by the normal-mode frame editor (frames never ran for VAQ).
        - Reset-to-Defaults confirmed (0CQ default keeps the
          8.00.3 Motor_14/ESP_07 opt-in, not the V7 10-block set).
        - AP no longer hands out a default gateway/DNS (local-only network).
        - startSoftAP() now reports the address the AP actually came up on
          instead of a hardcoded "192.168.1.1", and logs a rejected softAPConfig.
        - OTA rollback protection now real: verifyRollbackLater() defers the
          core's auto-confirm; image confirmed once the web UI is reached or
          after 60s uptime, else the bootloader reverts on next reset.
        - fixed /ota/update/fs being captured by the /ota/update handler (route prefix
          match) - filesystem uploads went to the firmware handler; removed the
          (never-enforced) OTA basic-auth.
        - Gen2/Gen4 (PQ) handbrake now decoded from CAN: Kombi_1 (0x320) byte 1
          bit 1 (KO1_Handbremse per PQ35/46 K-matrix). Diag "Handbrake (CAN)"
          reports it for Gen2/4/51 (was Gen5 only) and Follow/Invert Handbrake
          rewrites that bit on the forwarded frame. Brake stays on Motor_2 MO2_BLS.
        - "Disengage Under/Above Speed" + "Minimum Throttle" now gate EVERY lock
          path: force-mode triggers (TC/hazard/ext button) previously bypassed
          the gate in get_lock_target_adjustment() so lock_target read 100% below
          the cut-off; Expert mode previously bypassed it entirely.
        - Ported GitHub PR #39 (louij2, "Add WiFi bridge mode, config
          backup/restore, and bench mode", written against 8.00.3):
          > Backup & Restore (Diagnostics tab + tools/openhaldex_config.py):
            export/import the Expert tune, steering scale, frame edits, all
            settings and the WiFi names as JSON. Passwords are write-only on
            the device and never in the file; import asks for them once.
            Key list widened to everything the 9.x /api/settings accepts.
          > WiFi bridge mode: optionally join a home/garage network as a STA
            alongside the AP (WIFI_AP_STA) so the controller is reachable on
            that LAN. GET/POST /api/wifi/sta, /api/wifi/sta/reset, GET
            /api/wifi/scan. Changed from the PR: the scan is asynchronous
            (a blocking scan sat inside the async_tcp task), and STA retries
            back off - 20 s of auto-reconnect after start, then one attempt
            per 5 min - so a saved home SSID can't keep pulling the single
            radio off the AP's channel while the car is away from home.
          > Bench Mode (Settings): holds WiFi up with no harness connected;
            self-clears the moment either bus shows traffic this power cycle,
            and the UI locks the toggle while CAN is detected.
          > Bug fix from the PR: "Enable CAN Sleep" only ever gated the CPU
            frequency scaling, never the WiFi shutdown in updateTriggers(),
            so switching it off did nothing visible. Now gates both.
        - OTA tab (safety-gated /ota endpoints kept): "Check for updates" from
          GitHub. An earlier attempt was dropped because phones won't keep
          mobile data on a WiFi with no internet; bridge mode fixes that by
          giving the phone a route to the internet AND the controller at the
          same time (controller on the home router, phone on the same network).
          Every check pings /ota/info first - no GitHub fetch unless the
          controller is reachable - and a no-internet result reads
          /api/wifi/sta to say exactly what to do: join the network the
          controller is already on (with its address), fix a configured-but-
          dropped link, or set one up in the Home WiFi card, which is
          duplicated on the OTA tab (initWifiSta() takes an id prefix). Retry
          button + "Set up Home WiFi" jump.
        - Release list = Releases/releases.json 
        - Rollback allowed (tick "Show
          beta / older versions"); the confirm warns that older releases may
          not have this page. Two routes only: GitHub, or "Update from Files"
          (littlefs.bin then firmware.bin, the original safety-gated upload
          card). A content-sniffing multi-file picker was tried and dropped
          as noise.
        - Check button reports each stage with elapsed time (1/2 controller,
          2/2 GitHub) so a hang is distinguishable from a dead link.
        - ROOT CAUSE of OTA never completing (firmware or filesystem): both
          upload callbacks answered "200 OK" on every non-final chunk. The
          browser took the first one as the end of the upload and closed the
          connection while the body was still streaming - AsyncTCP then used
          the freed pcb (Guru Meditation in tcp_output, Load access fault)
          and a partly-written partition was left behind. Upload callbacks
          now never send(); the outcome is recorded (first one wins) and the
          request handler sends it once the body has ended. Firmware reboot
          moved there too, after the response.
        - Filesystem OTA hardened after a failed update boot-looped a unit:
          LittleFS is unmounted before the partition is rewritten (it used to
          stay mounted underneath the write); any failure - write error,
          client gone, short body (?size= from the uploader), SHA mismatch,
          image that won't mount - erases the superblock pair so a hybrid of
          two images can never be handed to lfs (CONFIG_LITTLEFS_ASSERTS=y
          + panic-reboot = boot loop). Boot only mounts after a superblock
          sanity check, and the web server ALWAYS starts: with no usable UI
          "/" is a built-in recovery page with the two upload forms. A
          filesystem update never reboots; the firmware runs from ota_x and
          does not need the filesystem.
        - Upload-stream SHA-256 gate removed: the chip validates firmware
          (esp_ota_end) and the filesystem is validated by mounting; the gate
          only ever failed updates when a .bin was rebuilt in place without
          re-running make_release.py. GET /ota/fsdiag reports what is
          physically in the filesystem partition (superblock fields, mounted,
          files, read-back sha256) - also shown on the recovery page.
        - Low-power AP shutdown now also holds off while a browser is polling
          the UI (otaWebClientActive(): /api/dashboard, /api/wifi/sta, /ota/*
          within 30 s, or an upload in progress). Before, only stations joined
          to our own AP counted, so a phone working through the home router on
          the bench (Bench Mode off) could have WiFi cut from under it mid-OTA.
        - app.js/style.css now served with Cache-Control: no-cache (ETag
          revalidation, 304 when unchanged) instead of max-age=1y + a hand-
          bumped ?v= that kept being forgotten - phones were running a stale
          app.js against new HTML, so buttons on new cards did nothing.
        - fixed saving the Haldex generation (dropdown or backup restore)
          overwriting the saved drive mode with the generation number
          (lastMode = generation) - Gen1/41/5x then booted in FWD.

V9.00.5 - 9.00.4 (VAQ + Themes + ESP-NOW) merged with the GitHub contributor PRs:
        - #39 WiFi bridge mode / config backup tool (already ported in 9.00.4)
        - #40 CLI: accept the old _fw_version backup key (not needed by our tool)
        - #43 OTA tab: Stable / Latest build update channel (web UI only)
        - #44 Bluetooth LE for the DashCAN app (NimBLE) + lock release
          switch/rate now actually save. PARTITION CHANGE: app slots
          0x1A0000 -> 0x1C0000, LittleFS 0xB0000 -> 0x70000 (at 0x390000).
          Needs ONE USB flash from any older build - cannot go over OTA.
        - #42 Vehicle Geometry card (wheelbase / tracks / steering ratio)
          for the per-corner slip calc, persisted, in backups. Defaults TT Mk3.
        - #41 favicons, PWA manifest, home-screen icons. The six iOS splash
          screens were left out: with them the UI (~145 blocks) no longer
          fits the 0x70000 LittleFS (112 blocks) that #44 introduced.
        - ESP-NOW and BLE now run side by side on the one radio - untested
          together on hardware.

V9.00.6 - GitHub main after 9.00.5, plus a toolchain update:
        - #45 Stock no longer feeds the reported Haldex engagement back as
          the lock command (positive feedback loop that latched high lock
          until FWD / power cycle). Stock now commands zero forced lock, and
          inline Stock (base mode or force trigger) forwards frames untouched.
        - #46 when a bus goes silent (1 s health timeout), zero the latched
          inputs it feeds: speed, pedal, ESP/hazard force flags, ABS valid
          (chassis) and reported engagement (Haldex). Boot state unchanged.
        - #47 default VAG correction factor (no learn table) now matches its
          comment: CF = (target + 20) / 2, was target / 2 + 20 (+10 CF).
        - #49 line endings normalised to LF (no code change).
        - platform pioarduino 54.03.20 -> 55.03.312; "Async TCP" added to
          lib_ignore so only mathieucarbou/AsyncTCP is linked. 55.03.312
          needs PlatformIO Core >= 6.2.0 (older Core refuses the platform).
          Arduino core 3.3.12 / IDF 5.5.5. Flash 92.5% of the 0x1C0000 app
          slot; littlefs.bin fills the 0x70000 partition exactly.
        - Boot-loop fix: if NimBLEDevice::init() fails (C6 controller logs
          "ble ll env init error code:-13"), bleStart() now bails out and BLE
          stays off until reboot. Previously it carried on into getNumBonds()
          on an un-started host -> NULL mutex -> panic ~1 s after WiFi up.
          Free internal heap is logged just before BLE init.
        - Root cause of both the BLE -13 and the web UI serving broken pages:
          internal heap. Measured 23.7 KB free / 14 KB largest block before
          BLE init (IRAM +28 KB vs the pre-BLE build on the newer core, plus
          static RAM growth). Freenove WS2812 lib dropped - it hard-codes a
          256-LED RMT buffer (24 KB static) for our one LED; replaced by
          OneLed (include/OpenHaldexC6_led.h) on the core's
          rgbLedWriteOrdered(), same API/colour order/brightness behaviour.
        - debugMemory (defs.h): heap + every task's stack high-water mark,
          15 s after boot then every 60 s, to right-size task stacks.
        - Task stacks sized from debugMemory: 10 frame tasks 8000/4000 ->
          2560 (used ~250-450 B), AsyncTCP 16 KB -> 8 KB; updateTriggers
          2000 -> 3072 and broadcastOpenHaldex 1000 -> 2048 (432 / 644 B
          left - near overflow). With the LED change, BLE now starts (48 KB
          free at init) but left only 10 KB, so the web UI still died on
          page load; this frees ~44 KB more.
        - Long Learn reworked around "prove all-on, then test each static block":
          core = lock-driven blocks (frameEditLockDriven, always sent); all-on
          must give a smooth 100% sweep or the run stops; two all-on reads at
          CF 20/40/70/100 give the reference + noise threshold; each static
          block is then tested OFF ON ITS OWN at those points (was: cumulative
          removal, each block judged against a shrinking set); full
          confirmation sweep with all no-effect blocks off together, else
          everything left on (interaction flag). ~6-8 min on Gen5. Gen5
          BPK Adjust kept (hunting -> Fix Hunting + ceiling walk), result kept.
        - #51 canBusRecovery() now restarts ANY stopped controller (was only
          one it had put into bus-off recovery itself). Light sleep can power
          down the TWAI domain (sleep_allow_pd), leaving a controller stopped:
          no frames to the Haldex, and in non-aggressive low power the wake
          check never saw the car come back.
        - #51 with CAN sleep enabled, an ESP_PM_NO_LIGHT_SLEEP lock is held
          while awake; updateTriggers releases it only when the low-power
          state machine deliberately sleeps and takes it back on wake, so
          automatic light sleep can't power down CAN with the car running.

V9.00.7 - relay the car's CAN frames to gauges over ESP-NOW:
        - New "Relay CAN Frames to Gauges" setting (canRelay, default Off) under
          Controller Options: Off / every frame / each ID up to 50, 20 or 10
          per second (29-bit IDs never capped). In the backup keys.
        - Every bus-0 frame is tapped in parseCAN_chs before any brake /
          handbrake edit, so gauges see the frame as the car sent it; a
          can2gauge with power only (no CAN wire) then decodes the car.
        - Up to 24 frames per 250-byte packet, sent when full or 10 ms after
          its first frame; broadcast peer at 6 Mbit/s while relaying.
        - Shared files include/cannow_proto.h + cannow_tx.h (identical in
          can2gauge / adc2can). Relay stats in the status JSON (canRelay).
          Not yet tested on hardware.

V10.00.0 - (beta, 2026-10-18) new market: Volvo and SAAB. Every new market gets a
          new major number (V11 = MQB Evo).
        - Four new Haldex generations, standalone only for now:
            21  Generation 2 - Volvo P2 (Pre-Facelift)  250 kbit/s, 29-bit IDs
             3  Generation 3 - Volvo P2 (Facelift)      500 kbit/s, 29-bit IDs
            43  Generation 4 - Volvo (P3)               500 kbit/s, 11-bit
            44  Generation 4 - SAAB 9-3 XWD             500 kbit/s, 11-bit
          IDs, send rates, counters and the lock / "lock active" bytes are a
          starting point; the Volvo network heartbeat (bytes 6-7 swap to their
          opposite every 100 ms) matches a real Volvo trace. Static bytes are
          fixed starting values, NOT decoded yet: tune with the serial lab OVR
          command + SavvyCAN, then decode from our own logs.
        - Haldex replies decoded for all four (provisional 0-255 -> 0-100 %
          until logs give the scaling); SAAB also gives a temperature
          (0x210 byte 2 - 40) shown as haldexTempC in /api/status.
        - CAN bus speed now follows the generation: Volvo P2 Gen2 runs both
          buses at 250 kbit/s (why a P2 user saw no Haldex health at 500k).
          Changing to or from it saves the generation and restarts the
          controller ~2 s later; /api/settings reports canSpeedKbps.
        - Lock scaling for Volvo / SAAB is straight-through (100 % = the
          strongest known lock value) until Learn is run.
        - The VW chassis decoder (speed / pedal / brake from 0x280, 0x288,
          0x320 ...) is skipped on Volvo / SAAB, where those IDs mean other
          things. Inline (non-standalone) Volvo / SAAB passes frames through
          untouched.
        - Chassis decode for the non-VW cars (new OpenHaldexC6_ChassisOther.cpp),
          so Expert mode, the speed / throttle limits and brake / handbrake
          follow work on them:
            41 Insignia  speed 0x34A rear wheels /32, pedal 0x0C9 b4, RPM 0x0C9,
                         brake 0x0F1 b0 bit1, handbrake 0x1F1 b4 bit4
            42 Focus RS  speed / RPM / pedal 0x201, brake 0x205 b2 bit6,
                         handbrake 0x433 b3 bit0
            43 Volvo P3  speed 0x148, pedal 0x020, brake + RPM 0x12A (no
                         handbrake yet); from the V60 DBC, not checked on a car
            44 SAAB 9-3  RPM 0x110, speed 0x280 (four wheels), handbrake 0x380
                         (no brake / pedal yet)
            21 Volvo P2  2002 model-year IDs only: speed 0x00D28026, RPM
                         0x0032C01E, brake 0x0012C024, pedal 0x00E00020 b3
                         (19 rest .. 187 floored); checked against public 2002
                         S60 logs (IDs change by model year)
        - SAAB 0x110 bytes 1-2 are engine RPM: the "lock active" value sent
          there is 2000 rpm (comment corrected, behaviour unchanged).
          41 / 42 replayed against our own labelled logs. The VW decoder no
          longer runs on 41 / 42, where foreign frames could be misread.
        - Volvo Gen4 0x12A is EngineData: the "lock steps" are engine RPM
          values (comments corrected, behaviour unchanged).
        - Serial lab OVR now takes 29-bit IDs (override slot ID widened to
          32-bit), and no longer writes a VW CRC into SAAB's 0x110.
        - Web UI: "Generation 3 - Volvo" option (was there but rejected by the
          firmware) now works; GM option renamed "Generation 4 - GM (Vauxhall /
          Opel)" so it isn't confused with the 9-3.

V10.00.1 - (beta, 2026-10-19) the car's drive mode select can force a mode (MQB):
        - New "Use Drive Mode to Force Mode" setting (driveModeForce, default
          Off) under Mode Options, with one drop-down per drive profile.
          Defaults: Comfort = Stock, Sport = 60:40, Race = 50:50,
          Individual = Expert, everything else N/A (left alone).
        - The profile is read from Charisma_07 (0x3E8) byte 1 bits 0-3
          (CHA_Current_Mode); if a car doesn't send that, the engine request
          in Charisma_01 (0x385) byte 2 is used instead (can't see Individual).
          Our own MQB logs read 7 = Individual. Gen5 0CQ / 0AY MQB / VAQ only.
        - Lowest priority: TC / hazards / external button still win. No
          Charisma frame for 3 s = no drive mode force.
        - Profile and mode numbers from the MQB K-matrix and jilleb/MQB-FPA
          (credited in the README).
        - The header banner shows a drive mode force, e.g. "Expert (Sport>60:40)".
        - New Drive Mode card on Diagnostics: the car's profile, where it was
          read from, what the gateway asks the Haldex / VAQ for, what the
          Haldex reports back, and what's being forced.
        - Haldex state legend fixed: the web page read the state byte as hex
          text, so 0x12 showed as 0x18 on every generation. Gen5 now decodes
          Allrad_03 byte 3 as mode (bits 0-3) + status (bits 4-5) with names,
          and the VAQ (Gen52) gets its own (Quersperre_03 byte 3, bits 1-4 / 5-6).
        - Force Mode Priority now saves: the web page sent it, but the firmware
          never read it, so it was always Hazard > TC > Ext after a reload.
          Also in the backup file now.

V10.00.2 - (beta, 2026-10-21) parts of PR #54 (Luca C):
        - Dashboard says why lock is held at 0%: when Disengage Under / Above
          Speed or Minimum Throttle Before Lock is cutting lock, a line under
          Haldex Engagement names the setting and its value. Lock behaviour
          unchanged; lock_enabled() is now built on lock_gate_blocking(), and
          the dashboard sends lockGated + lockGateReasons. Uses the mode in
          use (force triggers / drive mode win), so Stock / FWD never show it.
        - OTA tab no longer offers releases that can't fit this partition
          layout (9.00.0 and older need a USB flash since 9.00.5).
        - tools/can_capture.py: record and compare CAN traffic from a laptop
          through analyzer mode (GVRET, port 23).

(2026-10-22: renumbered again. V11 = this OEM-spec rework; the MQB Evo / CAN FD
 line that was 11.00.x becomes V12.)

V11.00.0 - (beta, 2026-10-22) every generation brought in line with what the OEM
          Haldex code actually reads and reports (documents/haldex-binaries/
          CONTROL_AND_DTC_SPEC.md + leaf_trace/spec_<unit>.md), OEM and Standalone.
          Built on 10.00.2.
        - Shared:
          > OEM mode, every non-Stock mode: the job is to achieve the lock %. The
            OEM-code work confirmed which bytes do that, so the OEM defaults are
            the lock-driving blocks only: the unit's lever byte + the bench-proven
            lock-scaled wheel speeds (+ Motor_1 demand where used). Stock is
            untouched passthrough. Frames that only carry flags the unit doesn't
            need for lock (Bremse_1 ABS bits, steering, gear) pass through.
          > Direct-lever helpers lever_lock_percent() / vag_lever_byte(): Bremse_4
            byte 0 = 0x7F at 0 % (valid "open"), 0x80 + p x 1.25, the unit's own
            full value at 100 %. Before, 100 % sent 0x7F (clutch OPEN) on Gen4 and
            partial lock sent < 0x7F, which the units ignore.
          > ABS braking decoded (PQ Bremse_1 b0.2, MQB ESP_21 b7.0). New "Follow ABS"
            setting (default ON, Output Options, in backups): opens the clutch while
            the ABS is braking (new lock gate "abs") - our lock request outranks the
            unit's own ABS release, so we do it for it. Off = our lock overrules the
            ABS, and standalone sends "not braking".
          > OEM mode, Gen1/2/4/5: a brake / handbrake switch wired to our input pin
            is ORed into the car's own bit (Motor_2 / Kombi_1, ESP_05 + CRC /
            Kombi_01) when Follow Brake / Follow Handbrake is on - for cars with
            a physical switch fitted.
          > Follow Brake / Follow Handbrake (renamed from "... Input"): the bits are
            passed through in OEM mode and now put into the Standalone frames;
            Follow Handbrake also opens the clutch while the handbrake is on (new
            lock gate "handbrake"). Brake / handbrake / ABS from CAN cleared when
            the chassis bus goes quiet.
          > Haldex health decoded per generation (fault, plausibility, over-temp,
            limp, AWD lamp, temperature, temp-sensor fault, fault stored) in each
            generation's own case of parseCAN_hdx - the old shared PQ bit decode
            gave Gen1 a false "limp". Dashboard: red "Haldex Warning" card + new
            Haldex Data tiles; /api/dashboard: limpMode, awdWarning,
            tempSensorFault, faultStored, haldexTempC (all gens), healthSupported,
            haldexWarnings, absBraking. Diagnostics: "ABS Braking (CAN)".
          > "Invert Brake / Handbrake Input" now only flips the input WIRE. In OEM
            mode it used to flip the car's own CAN bit too, so the Haldex saw the
            handbrake on while it was off.
          > One-off settings upgrade (EEP.cpp migrateSettingsToV11, key "v11Mig"):
            OEM masks still on the old default move to the new one, and every
            lock-driving block is switched on in customised masks (a VAQ keeps
            its saved mask); standalone masks get the newly-needed frames switched on
            and unread frames off; saved learn table cleared on Gen1/2/4/0CQ/0AY
            because the lever changed - RUN LEARN AGAIN after updating.
        - Gen1 (02D):
          > Bremse_4 0x2A0 byte 0 torque ceiling is the lever on its own scale
            (gen1_lever_byte: 0x7F open, 0x81-0xC9, 0xFD full - 0xCA+ is already
            full on the 02D) with Motor_1 held at max demand.
          > Standalone now sends Motor_2 0x288 (fixes the permanent false "limp").
          > rpm no longer scaled with lock (pump cut off below 400 rpm): OEM passes
            the real rpm, standalone fixed 0x4E21. 50:50 loss torque 0x00.
          > 0x2C0 decoded only on ID 0x2C0, no more 255 % at raw 0x7F; bit 2 / 4
            are status (ceiling active / inputs incomplete), not faults.
          > OEM Bremse_1 edit keeps the ABS clutch-release and brake bits.
          > New blocks 4 Bremse_4, 5 Motor_2, 6 Kombi_1. Defaults OEM 0x19 (Motor_1,
            Bremse_3, Bremse_4), SA 0x3D.
            Kombi_1 handbrake now decoded from CAN on Gen1.
        - Gen2 (7H0 / 1K0):
          > Engagement read from 0x2C0 byte 1 (byte 4 is never written - it always
            showed 0 %, so Learn could never work on Gen2). Health per OEM code:
            over-temp, fault + lamp, coupling open.
          > Bremse_4 byte 0 is now the linear lever (0x7F open .. 0xFD full) - it
            was written as all zeros. Motor_1 held at full demand with loss torque
            0 (they used to cancel); OEM rpm passed through.
          > OEM edits keep the car's ABS/ESP, brake and handbrake bits and never
            lift the ABS module's own 0x2A0 limit.
          > Standalone Kombi_1 sent "handbrake pulled" all the time - now released
            (or the real handbrake with Follow Handbrake). 0x4A8 alive counter
            changes every frame; Motor_5 no longer bumps Bremse_1's counter.
          > Defaults OEM 0x31 (Motor_1 + Bremse_3 + Bremse_4), SA 0x1E7D.
        - Gen4 (0BR / 0BS / 2K):
          > Bremse_4 lever 0x7F / 0x81-0xFC / 0xFE in OEM and standalone - Expert
            100 % and forced 50:50 sent 0x7F = clutch OPEN. Learn sweeps the lever.
          > Standalone adds Motor_2, Motor_5, Bremse_5, Bremse_8, Getriebe_1 (blocks
            12-16) - a missing Motor_5 made the unit report limp by itself.
            Motor_1 clutch-pedal bit fixed; steady Motor_1 and four equal steady
            wheel speeds (real speed when chassis CAN is there).
          > Feedback: engagement 0x80-0xFD = 0-100 %, temperature (b4 - 60),
            temp-sensor fault, fault stored, real health bits.
          > Defaults OEM 0x32 (Motor_1 + Bremse_3 + Bremse_4), SA 0x1F9FF
            (Bremse_11 / Kombi_2 off).
        - Gen5 0CQ (+ VAQ where the spec allows):
          > ESP_14 Min = Max = 0-250 (exact request). Full lock used to send
            0xFB-0xFE = "no request", so the unit fell back to Motor_11.
          > OEM edits keep the car's real gear, brake pressure, ABS and handbrake
            bits; Motor_12 is a steady 2000 rpm and Motor_11 V3 b6/b7 fixed.
          > Standalone: steady 2000 rpm Motor_12, wheel speeds no longer follow
            lock, Motor_11 V3 b6/b7 fixed, ESP_02 0 g, LWI angle 0, Motor_Code_01
            factor + CRC fixed, ESP_07 counter wrap fixed; brake (ESP_05), handbrake
            (Kombi_01) and ABS (ESP_21) bits from the Follow settings / car ABS.
          > Allrad_03 status 2 and 0x17F0000F report a Haldex fault (clutch
            released) - was shown as "closed". ESP_14-accepted bit decoded
            (/api/dashboard leverAccepted). 0xFE no longer shows 101 %.
          > Defaults OEM 0x1D (ESP_19 lock-scaled wheel speeds, Motor_12, Motor_11,
            ESP_14; a VAQ keeps its saved OEM mask on upgrade). SA stays all-on: the
            0CQ only needs 0x0FE0FB5F but the VAQ shares the mask. Launch PWM Floor
            no longer used.
        - Gen5 0AY (a PQ unit, not MQB):
          > Bremse_4 lever 0x7F / 0x81-0xFC / 0xFD (0xFE = HOLD on the 0AY);
            100 % used to send 0x00, which the unit ignores.
          > Engagement on the unit's own scale (99 -> 100 snap removed);
            temperature, temp-sensor fault, fault stored decoded.
          > Standalone: steady Motor_1, equal wheel speeds, new Getriebe_1 0x440
            (block 18); Bremse_8 / Bremse_11 / Kombi_2 off (not received);
            Bremse_2 / Bremse_5 values corrected; Motor_5 counter fixed.
          > Defaults OEM 0x06 (Bremse_3 lock-scaled + Bremse_4), SA 0x6BF7F. Kombi_01 0x30B rewrite
            removed (the 0AY doesn't receive it).
        - Volvo:
          > P2 Gen3: lock via lever_lock_percent() (0..0xBC, all gates applied);
            real-car rolling counters on 0x0042406C / 0x00224024 / 0x0080401E;
            standalone adds 0x00C0402A, 0x10E24000, 0x11220028, 0x11420006 from a
            500 kbit/s S60 log (vehicle-logs-public/volvo-CAN-exploration).
            Feedback 0x1020000A decoded from the OEM signal table: byte 6 =
            measured clutch value (100 % = VOLVO_P2G3_ENGAGEMENT_FULL_SCALE, 150 -
            bench-check), byte 7 bits 6-7 fault / limp, bits 2-3 input monitors.
            Bus confirmed 500 kbit/s from the code (C1BTR 0x1641 at 20 MHz); the
            Volvo SPC (gen 53) is also 500k (FlexCAN_0, 8 MHz crystal).
            0x01A2402A content still needs a bench log.
          > NEW generation 53 - Volvo Gen5 SPC 31380867 (standalone only): lever
            0x041 bytes 6-7, feedback 0x126 torque + fault status decoded; the
            other 23 monitored frames sent as zero placeholders for OVR tuning.
          > Volvo P2 XC166 31431022: diagnostic IDs noted only - needs a capture.

V11.00.1 - (beta, 2026-10-24) Volvo P1 (S40 / V50 AWD), generation 31 - "Generation 3 -
          Volvo P1 (S40 / V50)". From Adam's 2005 V50 T5 AWD logs
          (documents/vehicle-logs/gen3/P1_V50_T5_AWD_DECODE.md). 500 kbit/s, 29-bit IDs.
        - Why the P2 choices showed no Haldex: the P1 uses none of the P2 IDs. Its AWD
          module sends one frame, 0x1960000A; the P2 decode only looked for 0x1020000A.
        - Haldex feedback: 0x1960000A byte 6 bits 0-1 + byte 7 = 10-bit engagement,
          540 = 100 % (VOLVO_P1_ENGAGEMENT_FULL_SCALE); byte 5 = status, shown on the
          dashboard legend. No fault bits found yet (health tiles show "--").
        - Standalone: all 22 frames the car puts on its high-speed bus, each a
          frame-edit block (all on), at the car's own rates. Steady bytes from a real
          30 km/h cruise frame; counters, toggles, the network heartbeat / clock
          (0x1BE0493C) and the four wheel pulse counters (0x19A00002) run like the
          car (patterns from the full C30 trace). Brake / handbrake from Follow
          Brake / Follow Handbrake. The car's VIN pages aren't sent.
        - 0x0340412E is the steering angle sensor (not the steering pump): byte 0 =
          counter + direction bit, bytes 1-2 fine rate, bytes 4-5 coarse rate, bytes
          6-7 angle, byte 3 a check byte = 0x02 - (byte 0 nibbles swapped + byte 1
          bit 7 + bytes 4-7), 0x04 with the direction bit set. Fits all 26,820
          logged frames from both cars. Standalone now works it out (wheel straight,
          not turning) instead of replaying the idle sequence. No other P1 frame has
          a check byte.
        - What drives the module (from the logs): engine torque, almost 1:1 (about
          one engagement count per torque count, 100-400 ms behind, saturating near
          540); big front wheelspin sends it to full; it never locks while stopped.
        - New "Volvo P1 Standalone" card (Settings, generation 31 only, saved and in
          backups): Lock Source (engine torque - default / wheel slip / both), Road
          Speed (5-120 km/h, default 30), Torque at 100 % (0-1000, default 600),
          Front Wheel Slip at 100 % (0-40 km/h, default 10), Reset to Defaults, and a
          live line showing the lock asked for, torque / pedal / rpm / wheel speeds
          sent and the module's engagement count. The mode buttons, Expert and Learn
          all drive it through lever_lock_percent(), as on the other units.
        - Learn / Long Learn on the P1: 600 ms per step (VOLVO_P1_LEARN_SETTLE_MS,
          other generations 400). In OEM mode they say it needs Standalone for now.
        - Wheel pulse counters (0x19A00002) follow the front / rear speeds; counters
          3-4 confirmed as the fronts from the wheelspin log.
        - Flash space: DEBUG() messages were always built in and printed - the switch
          used "#ifdef enableDebug", which is true even when enableDebug is 0. Now
          "#if enableDebug": saves flash (firmware was at 97.5 % of its slot) and
          stops the constant serial output. No partition change, OTA unaffected.
        - Flash space: Espressif's libraries rebuilt smaller with custom_sdkconfig in
          platformio.ini - no library log text, silent asserts, no error-name table,
          no crash dump (there was never a partition for one), no WiFi FTM / WPA3 /
          OWE (the home WiFi bridge can't join a WPA3-ONLY router). OpenHaldex now
          has its own PlatformIO core folder (C:/.platformio-openhaldex) because
          that rebuild happens inside the packages folder, which the other ESP32
          projects share. Same partitions, so OTA keeps working.
        - Chassis decode (OEM mode, or standalone with the car connected): speed
          0x02104136, rpm 0x0090411E, pedal + brake switch 0x0300410E, handbrake
          0x0110483C - so Expert mode and the speed / throttle limits work. DSTC off
          (0x02000026 byte 6 bit 4) drives "Use TC to Force Mode", like the VW ESP
          button, and shows on the Diagnostics ASR / TC pills.
        - OEM mode is untouched passthrough for now: Stock and the lock feedback
          work; editing frames for 50:50 / 60:40 etc. comes next.
        - Frame-edit masks: slot 5 kept spare (V12's Gen6 goes there) and P1 in slot
          6, so saved settings line up with V12. Older saves keep their choices -
          the loader now reads saves with fewer generations. Block CAN IDs are
          32-bit now (Volvo's 29-bit IDs didn't fit).

V11.00.2 - (beta, 2026-10-29) bus sleep + OTA fixes (PR #56 / #57, Luca C), and the
          Volvo P1 work from after the first car test (2026-10-25 - not in the
          published V11.00.1).
        - 0x6B0 broadcast no longer keeps the car awake (PR #56): it went out every
          200 ms on every unit, whatever "Broadcast over CAN" was set to, so with
          the car locked the drivetrain ECUs kept seeing traffic and never slept
          (seen on an Audi S1 gen 51 for hours). Now it only goes out with the
          setting on AND the Haldex heard from in the last 5 s
          (BROADCAST_HALDEX_QUIET_MS). The MQB steering wheel controller already
          needs the setting on for 0x6A0, so it's unaffected.
        - OTA safety check once per upload, not on every chunk (PR #57): one flicker
          of speed / bus fault / temp in the car aborted the firmware upload, and
          wiped the web UI on a filesystem upload (unit left on the recovery
          page). The restart at the end is still checked: if the car isn't safe
          then, the new firmware is kept and starts at the next power-on. (Known:
          the OTA page then says "Rolled back" - the message is wrong, the
          firmware is fine.)
        - Volvo P1 frame bisect: in Standalone, a P1 frame-edit block switched OFF now passes
          the CAR's own frame with that ID to the module, instead of sending nothing.
          All off = the module sees the real car; tick ours back one at a time on a
          drive to find the one it won't accept (the module ignored our lock request).
        - Gear: the rpm sent is now Road Speed x a real gear ratio (new Gear setting,
          1st 117 / 2nd 66 / 3rd 44 rpm per km/h from the V50 logs, default 2nd) and
          no longer rises with the lock. 4500 rpm at 30 km/h matched no gear - like a
          slipping clutch. VOLVO_P1_RPM_AT_ZERO / _FULL replaced by the ratios.
        - Smaller Espressif libraries (custom_sdkconfig, see V11.00.1) are really in
          use from this release: the published V11.00.1 was built with the stock
          libraries, and the smaller build stopped in esp-modbus because
          CONFIG_LWIP_MAX_SOCKETS / CONFIG_BT_NIMBLE_MAX_CONNECTIONS were -D build
          flags as well. Both moved into custom_sdkconfig, so the libraries now
          really get 8 sockets (stock 16) and 2 BLE links (stock 3) - before, only
          our own code saw those numbers. Bench-test WiFi, OTA from GitHub, BLE.

V11.00.3 - (beta, 2026-10-30) contributor merges from main (PR #58 / #60 / #61, Luca C).
        - Web UI stored gzipped (PR #58): tools/gzip_webui.py runs before the build and
          packs a gzipped copy of data/ (in the build folder - data/ itself is never
          changed) into littlefs.bin. The web server sends "index.html.gz" whenever
          "index.html" isn't there, so the UI works the same, takes less flash and
          loads faster over WiFi. version.json stays plain (the firmware reads it).
          fsUiAvailable() now accepts either form, so the recovery page doesn't
          show by mistake.
        - OTA "Release source" (PR #61): lets a fork's build offer a way back to the
          official releases. UPD_FORK is null here, so nothing changes on screen.
        - tools/can_capture.py (PR #60) now on main as well (already in this folder).

V11.00.4 - (unreleased) engine temperatures and a faster Live Data refresh.
        - Coolant Temp and Oil Temp tiles on the dashboard's Live Data card, read from
          PQ Kombi_2 (0x420): oil = byte 3 - 60 degC, coolant = byte 4 x 0.75 - 48 degC.
          Gen1 / Gen2 / Gen4 / 0AY only (the PQ cars); "--" after 2 s without the frame.
        - Live Data Refresh (Display Options): the Live Data tiles, engagement gauge and
          lock graph can update 4, 5 or 10 times a second from a new small /api/live
          reply. The rest of the dashboard stays at twice a second. Default unchanged.
        - Fix (Gen1 / Gen2, OEM mode): lock capped at ~41 % on a parked Gen1 since V11.00.0
          (worse than V10). V11 passed the car's real (idle) rpm in Motor_1 while Bremse_3
          still fakes ~13 km/h wheel speeds, so the unit read a tall gear and halved its own
          clutch request - the Bremse_4 ceiling can't add lock above that. Now Motor_1 rpm =
          fixed 0x4E21 (4872 rpm, as standalone and V10) whenever lock is wanted, engine
          running or not; 0x0021 (8 rpm, pump off - as V10 at 0 %) when no lock is wanted (FWD). RUN LEARN AGAIN on Gen1 / Gen2.
        - Fix (Gen1, OEM mode): the rpm fix alone left 50:50 at ~42 %, ~11 % on the brake and
          ~20 % after it (standalone 100 %). V11.00.0 had switched the Bremse_1 and Motor_3
          edits off on the spec's word, so the car's Bremse_1 (brake bits, 0 km/h) reached
          the 02D. Bremse_1 edit back to V10 / standalone (b1 = 0, b2 = 0, b3 = 0x0A), Motor_1
          b4 / b7 as V10, Gen1 OEM default 0x19 -> 0x1F, one-off "v1104G1" upgrade turns both
          blocks on in saved masks and clears a Gen1 learn table. ABS braking still opens the
          clutch: car's b0 bit 2 passes, Follow ABS / Handbrake read the car's original frame.
        - Fix (Gen2 / Gen4 / 0CQ / 0AY, OEM mode): same cause as Gen1 - V11.00.0 switched
          off frame edits V10 had on, on the spec's word (not bench-proven), and let the
          car's brake bits / brake pressure reach the unit. V10's blocks are back on with
          V10's bytes; V11's lever bytes stay. Defaults: Gen2 0x31 -> 0x3F (Motor_3,
          Bremse_1 V10 edit, Bremse_2), Gen4 0x32 -> 0x3F (LW_1, Bremse_1 b0 0x20 / b1 0x40,
          Bremse_2), 0CQ 0x1D -> 0xFF (Getriebe_11 gear 0, ESP_10, ESP_05 V10 'not braking',
          EPB_01), 0AY 0x06 -> 0x0F (Motor_1 V10 lock-scaled demand, LW_1). One-off
          'v1104Gx' upgrade turns them on in saved masks (a VAQ keeps its mask) and clears
          those generations' learn table. Bremse_1 / ESP_05 are now always-sent (core) blocks.
          Not car-tested on these generations yet - Gen1 was the test car.
        - Fix (OTA from V11.00.2 or older): index.html and app.js are back to plain (not
          gzipped) in littlefs.bin. Old firmware checks for those exact names and flashes the
          web UI first, so the gzipped image was rejected (500), wiped, and the unit fell to
          the recovery page.

V11.00.5 - (beta, 2026-11-07) Volvo Gen4 (P3, generation 43) rewritten from a real unit
          on the bench (31219215 AA / software 31219186 AE). documents/VOLVO_GEN4_BENCH_2026-11-07.md
        - The unit is 29-bit and uses the P2 facelift DEM's message set (it answers on
          0x1020000A); the old 11-bit V60-DBC frames (0x12A / 0x20A / 0x220 / 0x405,
          reply 0x243) got no answer at all. Gen 43 now sends the P2G3 frames.
        - New frame 0x10A2407C page 0x14 (CEM configuration, byte 7 = 0x59) every 1 s.
          Without it the unit stores fault 0x0015 ~32 s after start and goes into limp.
        - Lock inputs (bench-measured, the only frames that move the clutch):
          engine rpm 0x0080401E b2-3 (<300 = pump off = 0 %), wheel speeds 0x10004002
          (bytes 0-3 rear, 4-7 front: all 0 = stood still = full pre-lock = 100 %; at
          4000 with the front pair 150..600 faster = pressure 0x3A..0xEF = 1-99 %, slip
          capped at 600 - over ~650 the unit opens the clutch) and engine torque / pedal
          0x0062401E (positive torque or pedal pull the lock down, missing = -40 %).
        - Standalone sends only what the unit needs: those three + 0x10A2407C page 1
          and page 0x14. The other 7 P2 frames made no fault and no lock change when
          off, cold power-up included (bench). Lock 0/25/50/75/100 -> 0/37/49/74/100 %
          before Learn.
        - Feedback: byte 6 = clutch pressure, full scale 0xFF. Byte 7 bit 0 = fault /
          limp (0x8E at rest is normal, NOT limp), bits 2-3 = input monitors.
        - Frame editing: new block group for gen 43 (12 blocks, one per frame / page,
          each decoded in canID.h from the S60R DEM code, the 500k S60 log and the
          bench). OEM mode edits only Wheel Speeds, Engine Torque and Engine RPM, from
          lever_lock_percent() so the mode buttons and Learn work as on the VAG units;
          every other car frame passes untouched, Stock = untouched passthrough. In
          standalone a block turned off lets the car's own frame through (as the P1).
          The lock blocks (and in standalone the config page) are kept on at boot.
        - Brake: the ECM brake switch (0x0080401E b6 bit 3) cuts lock to 0 while moving
          (bench), so OEM mode clears it and 0x0062401E b4 bit 4 while lock is asked
          for (as the VAG Bremse_1 edit); Follow Brake writes the real state back.
        - OEM chassis decode (29-bit): engine rpm, brake switch, pedal (0.4 %/bit
          assumed), road speed (rear wheels of 0x10004002, 1/64 km/h: the AWD module's
          live data + vtl/volvo-ddd + 0x11600002 / 0x11800002 in 0.01 km/h agree), ABS
          braking (0x10004002 rear-left qualifier 1 / 2 = the unit opens its clutch -
          drives Follow ABS; OEM edit passes it only with Follow ABS on), steering angle
          from 0x11600002 b2-3 (display only, ~0.4 deg/count estimated). Wheel order
          corrected: bytes 0-1 RR, 2-3 RL, 4-5 FR, 6-7 FL. Fault 0x0012 = wheel-speed
          signal invalid (front qualifier not 3). DSTC off button: not found (the unit
          doesn't use it - needs a car log).
        - Fault codes, all generations we can talk to: new Fault Codes card on the
          Diagnostics page (Read / Clear, the list with each code's status), GET /api/dtc
          + POST /api/dtc/read | /api/dtc/clear, serial lab FAULTS / FAULTSCLR. Run by a
          new dtcTask; the live-diag pollers stand down while it runs.
          UDS 0x19 02 / 0x14 FF FF FF: Gen5 0CQ / 0AY / VAQ. KWP2000 over TP2.0
          0x18 02 FF 00 / 0x14 FF 00: Gen2 / Gen4. Volvo D2 over CAN (request 0x000FFFFE,
          reply 0x01204001, module 0x1A, AE 11 / AF 11): Volvo P2 Gen2 / Gen3 and P3 Gen4 -
          bench-proven on the P3. Gen1 = K-line (VCDS); GM / Ford / P1 / SAAB / SPC: address
          not known yet.
        - Volvo P2 / P3: the Haldex oil temperature (not in its CAN reply) is read over D2
          (A6 00 02, signed degC) every 2 s while Live Diagnostics is on, and shown on the
          Haldex temperature tile. Serial lab HTEMP prints it.
        - Learn: the result when no engagement was ever seen now says so ("the Haldex never
          reported any engagement") instead of "No Haldex CAN data recorded" - CAN was
          fine (the tick); the clutch just never engaged during the sweep.
        - Gauges over WiFi (ESP-NOW), added 2026-11-08 after the 11.00.5 beta went out (Adam:
          kept as 11.00.5, a tiny update): the status says whether 'Use CAN if Available' is
          on (flags[3] bit 1, OHX_F3_USE_CAN in the shared ohx_proto.h; same packet size, so
          older gauges just ignore it). can2gauge 0.45.3 uses it to offer Expert in
          standalone only when it's on, as this web UI does. Two new gauge commands
          (OHX_C_STANDALONE = 9, OHX_C_USE_CAN = 10; car stopped, and Standalone not during a
          learn) switch Standalone and 'Use CAN if Available' as POST /api/settings does.
          They still need 'Allow Gauges to Change Settings'. can2gauge 0.45.4 has them on its
          Haldex quick settings. Not compiled.

V11.00.6 - (beta, 2026-11-11) Throttle Override for the Steering-Angle Lock Scale (rally use)
        - Stops the steering scale pulling lock out under hard acceleration or
          counter-steering, while keeping low-speed turn-in agility. Off by default, so an
          updated unit drives exactly as before until it's turned on.
        - Below Start % pedal (default 40) the steering curve works as before. Between
          Start % and Full % (default 75) its reduction fades out in a straight line. At
          Full % and above the steering reduction is ignored and full requested lock holds.
          final scale = curve + (100 - curve) x override / 100. Example at 180 deg (curve
          50 %): 40 % pedal -> 50 %, 57.5 % -> 75 %, 75 % and up -> 100 %.
        - Works in every mode the steering scale already covers (50:50, 60:40, 75:25,
          Expert, and the same modes forced by TC / hazards / button / drive mode).
          No pedal data (chassis CAN lost) = pedal 0 = no override.
        - Settings: steeringThrottleOverrideEnabled / Start / Full, saved in EEP as
          steerThrEn / steerThrLo / steerThrHi (a bad saved pair goes back to 40 / 75).
          Read in GET /api/settings, saved with POST /api/tune (Full must be above Start,
          else 400 and nothing saved). Live status: steeringThrottleOverride (0-100 %).
        - Web UI: Throttle Override toggle + Start % / Full % in the Steering-Angle Lock
          Scale card (toggle saves at once; the boxes save with Save Steering Scale);
          the live steering-reduction note shows the override; Backup & Restore carries it.
          Web page only - not on BLE (Settings layout unchanged). Not compiled.
        - CAN interrupt in IRAM (the old "ESP_INTR_FLAG_IRAM" to-do). Writing flash (settings
          saves, OTA) switches off the chip's flash cache; the CAN interrupt lived in flash, so
          it stopped too, the CAN chip's 5-frame buffer overflowed (~3 ms on a busy 500k bus)
          and frames were lost - a settings save could drop 45-300 ms of bridging (possible
          dash lights). Now: CONFIG_TWAI_ISR_IN_IRAM=y (platformio.ini custom_sdkconfig) +
          intr_flags = LEVEL1 | IRAM (setupCAN). Frames now wait in the 512-frame queue and
          go out late instead of being lost. Does NOT make OTA safe with the car awake
          (tasks still stop for seconds). First build after this rebuilds Espressif's
          libraries (long, once). Review: documents/WEB_VS_CAN_TASK_REVIEW_2026-11-11.md.
          Not compiled.
        - Status view: steering angle now shows on Gen1 (and any other VW gen whose
          chassis bus carries LW_1 / LWI_01). /api/status only reported it for gens
          2/4/50/52 + Volvo Gen4 (the lock-scale gens), so Gen1 showed "--" / Unhealthy
          while dashCAN (BLE, no such limit) showed the angle. Now the same gens as BLE,
          plus Volvo Gen4. Display only - the steering lock scale still runs on 2/4/50/52.
          Not compiled.

V11.00.7 - (beta, 2026-11-18) Frame blocks: ours vs the car's, the same in the car as on the bench;
          Long Learn rebuilt to find the frame that holds the lock back in the field
        - One rule for every frame-edit generation (1/2/4/50/51/52, Volvo P1 + Gen4), both
          modes: a block ON = the Haldex gets OUR whole frame for that ID (the standalone
          builders) and the car's copy is held back; OFF = the car's own frame goes through
          untouched. Before, normal mode only edited a few bytes of the car's frame, some
          blocks had no edit at all (Gen4 Motor_2 / Motor_5 / Bremse_5 / Bremse_8 /
          Getriebe_1, 0AY Getriebe_1, Gen1 Motor_2 / Kombi_1) and several edits kept the
          car's brake / handbrake / ABS bits - so on / off was often the same and Long Learn
          could reach 100 % on the bench but not in the car (field reports ~73 %).
          - The frame task now runs in both modes and sends while own_frames_active()
            (standalone, or normal mode outside Stock / Learn). Stock and Controller
            Disabled stay untouched passthrough. Car IDs with no block: normal mode passes
            them, standalone holds them back (standalone in a car used to pass nothing;
            now a block switched off passes the car's frame there too, as the Volvos did).
          - getLockData()'s per-generation byte edits and VolvoGen4_editOemFrame() removed
            (now unused). lock_target comes from update_lock_target() every 100 ms with the
            release rate limit (standalone now honours Gradual Lock Release too).
          - Gen1 / Gen2 Bremse_4 lever: with the block on we always send 0x2A0, so the
            lever works on cars that don't send one (was the "V11 TODO: inject it").
            The car's own Bremse_4 ceiling is no longer kept when lower - Follow ABS still
            opens the clutch on ABS braking.
          - Gen2 Motor_3 (0x380) has no standalone builder: "ours" = not sent (the 7H0
            doesn't receive it - spec_gen2_7h0 §1).
        - Long Learn (tasks.cpp longLearnTask):
          1. All ours (every block ours, every car ID held back = the bench bus): a full
             sweep must reach LL_REACH_MIN (90 %) smoothly; if not, a retry - on the 0CQ
             Fix Hunting on, then (still short on level) the torque-ceiling walk, 40 Nm
             steps up to 500, kept; other gens sweep once more; still not -> stop:
             "not a missing frame".
          2. Quick all-ours read at CF 20/40/70/100 (must reach 90 % at 100).
          3. Each block swapped to the car's frame on its own: below 90 % at 100 = KEEP OURS,
             else block off. The car's bytes, ours and the car's state (brake / handbrake /
             ABS / speed / rpm) are captured per test.
          4. Car IDs with no block: all through together; if that cuts the lock, halve the
             group until one ID is left, hold it back (heldBackIds, saved, max 4) and
             re-check the rest.
          5. Confirmation sweep on the final set; fails -> every block ours, step-1 table,
             "interaction".
          Removed: noise threshold (the verdict is now "below 90 % at full lock"), PWM floor
          fields. Start is refused while the car is moving, and the run stops (restores,
          "car moved") above 5 km/h. New status fields, POST /api/longlearn/clearheld,
          new report (car state, Follow settings, car bytes vs ours, unknown IDs).
        - Normal mode sends our frames only while the car's bus is live (hasCANChassis),
          so a parked car's Haldex can sleep.
        - lastCANChassisTick / lastCANHaldexTick are now volatile uint32_t, "never seen" = 0
          (was signed long tested "> 0": after 24.8 days of uptime - Gen5 is on permanent
          power - the CAN health flags stayed false, and with the line above normal mode
          would have stopped sending our frames). Ponytail audit 2026-11-18 #1.
        - Gen2 / Gen4 Live Diagnostics: the Haldex's TP2.0 replies to OUR channel (0x20A
          setup, 0x300 data) are no longer forwarded to the car's bus unless a real tool is
          on it (same rule as the Gen5 UDS replies).
        - Live Diagnostics: hint + README note that it can log faults / light dash warnings
          on some cars.
        - StandaloneCAN.cpp: comments reviewed (copy-paste leftovers, wrong IDs, typos);
          Volvo / SAAB data tables and counters moved to the top of the file, the Volvo
          Gen4 scalar constants to defs.h. No byte or logic change.
          Not compiled.

V11.00.8 - (beta, 2026-11-18) Fixes from the ponytail audit (documents/PONYTAIL_AUDIT_2026-11-18.md)
        - #2 External button "Hold: force mode": releasing the button now ends it
          (modeChangeExtLongOff was never bound - one hold forced the mode until reboot).
        - #3 A cancelled Learn puts the previous learn table back (it left a half-empty table
          marked valid, which capped the lock at ~40 % and was saved). writeEEP no longer saves
          the table, masks, held-back IDs, torque ceiling or Fix Hunting while a Learn / Long
          Learn runs, so a power cut mid-run keeps the last finished state.
        - #4 Volvo Gen4: the 29-bit chassis decode (rpm, brake switch, pedal, wheel speed, ABS)
          never ran - an early "29-bit: return" came first. So Follow Brake / Follow ABS and the
          speed / throttle settings now act on a Gen4 Volvo.
        - #5 Volvo Gen4: our 0x0062401E / 0x0080401E carry the brake switch with Follow Brake on
          (they replace the car's in normal mode since V11.00.7).
        - #6 Every JSON POST answers (the mode endpoint never did - the page froze after ~6 taps);
          /api/tune checks every array before writing anything (a bad row half-saved the map).
        - #7 Analyzer (SLCAN / GVRET): a frame with DLC 9-15 no longer overruns the buffers.
        - #9 While Long Learn runs: Learn start / cancel / clear, frame-block toggles, Reset,
          generation and Standalone changes are refused (web, ESP-NOW, serial lab).
        - #10 tools/can_capture.py puts Disable Controller back after a capture.
        - #11 Web UI: Forget Paired Phones no longer runs the whole page start-up twice.
        - #13 Frame builders: the LW_1 replay counter shared with Gen2 is masked before Gen4 /
          0AY index the table with it. Gen2 Motor_3 block removed (no standalone frame to send,
          the 7H0 doesn't read 0x380). VAQ Motor_12 rpm: a steady 2000 rpm (as the 0CQ) - it was
          the frame counter scaled by the lock, a copy-paste; the 2026-09-17 VAQ bench showed rpm
          has no effect on the VAQ. NOT changed, bench check first: Gen2 Motor_1 byte 0 = 0x08
          (clutch pressed?).
        - #14 UDS poller reconnects when the generation changes or the module drops out of the
          extended session (values froze until Live Diag was toggled).
        - #15 Web server: POST bodies over 4 KB refused (413); bodies collected in a malloc buffer
          (a dropped upload leaked a String); JSON replies streamed instead of copied.
        - #16 RAM / CPU: serial logger task only with enableDebug; analyzer task idles at 100 ms
          when off (was 1 ms at priority 13); CAN relay queue + table (~7 KB) only made when the
          relay is switched on (cannow_tx.h is shared with adc2can - port it there too); OTA
          hash buffer 1 KB static -> 256 B local.
        - #17 One set of mode rules: OBD write-DID, the 0x6A0 external frame, ESP-NOW and the
          serial lab MODE all go through requestMode(); the two mode-button handlers share one
          cycleToNextMode() (button presses are now ignored while the controller is disabled).
          One generation list: isSupportedGeneration() (serial lab also allows 42 for bench work).
        - #19 platformio.ini: libraries pinned to exact versions (git ones to a commit); the
          two NimBLE role flags removed (they never did anything - NimBLE reads sdkconfig).
        - #20 readEEP opens its one namespace once (38 extra begin() calls did nothing) and the
          first-run defaults now really run on a blank unit (the check read a key that never
          existed). Unused globals removed (isMPH, mphFactor, rxtxcount, alerts_to_enable,
          tx_message_chs, stackupdateLabels, MOTOR6_counter/2, mLW_1_counter2, BRAKES4_counter2,
          ESP_02_crc, tempCounter1/2, GETRIEBE_1_array). ESPAsyncButton removed. Duplicate CAN ID
          names merged: VOLVO_P3_*29_ID -> VOLVO_G4_*_ID, NMH_Gateway -> GATEWAY_ID,
          diagnostics_5_ID -> ISO_ALLRAD_REQ, OPENHALDEX_UDS_RESPONSE_ID -> ISO_ALLRAD_RESP.
          Not compiled.

V11.00.9 - (bench, 2026-11-19) Ford Kuga Mk1 Haldex bring-up (documents/FORD_KUGA_GEN4_BENCH_2026-11-18.md)
        - Serial lab TXADD: 32 slots (was 4) and a rolling-counter option "CNT <byte> <mask>"
          (steps by the mask's lowest bit), so a whole Ford C1 frame set (24 IDs, several with
          8-bit / nibble / 0x20-step counters) can be replayed from a real car trace.
        - Serial lab TXMUTE <id> | ALL | CLR: drops the generation's own frames in
          standaloneTx() (TXADD frames are never muted) - frame-set bisecting / replacement.
        - setupCAN(): the IRAM CAN interrupt flag is only asked for when the linked framework
          libs have CONFIG_TWAI_ISR_IN_IRAM, else a compile #warning and the normal interrupt.
          A build on a PC with stale custom libs (synced sdkconfig.defaults hash hid it) made
          the controller abort() at every boot - no frames, and the Kuga Haldex pumps then.
        - NEW generation 45 "Generation 4 - Ford Kuga (Mk1)" (Ford C1, 500 kbit/s, 11-bit), from the
          bench + the AWD module's own firmware (leaf_trace/trackF_kuga_8v41.md, trackH_kuga_9v4n.md):
          > Standalone: the unit's whole receive set (0x080 0x090 0x201 0x205 0x211 0x231 0x433 0x4B0
            0x4F0 0x4F1) with a real 2007 Focus Mk2's idle bytes + counters; engine rpm only while
            lock is asked for (pump off in FWD). Brake (0x205 b2.6), handbrake (0x433 b3.0) and ABS
            (0x211 b6 bits 1-2) follow Follow Brake / Handbrake / ABS.
          > Lock lever = 0x6F1, the unit's test / EOL override: setpoint = lock % x 18048 (the unit's
            own ceiling). One frame drives both firmwares (09 HH LL HH LL). The unit latches it, so
            a release (00s) goes out whenever our frames stop (Stock / off / generation change).
          > OEM: only the 0x6F1 lever is ours by default; the car's frames pass through, with the
            brake / handbrake bits edited for Follow Brake / Handbrake. Chassis decode = the Focus RS
            IDs (rpm / speed / pedal 0x201, brake 0x205, handbrake 0x433) + ABS from 0x211.
          > Feedback 0x260: b1 bits 6-7 status, b2[3:0]:b3 clutch torque / 8 (8V41: from measured
            pressure; 9V4N: final request). b4-b7 are never data. % scale PROVISIONAL (defs.h).
          > Fault codes: Ford KWP2000 on 0x761 / 0x769 (18 00 FF 00 read, 14 FF 00 clear).
          > NOT confirmed on a coupling that builds pressure: the bench unit (a Gen3-era 5WP33501
            controller on a Volvo Gen4 coupling) commands and drives the valve but its measured
            pressure never moved.

V11.00.10 - (bench, 2026-11-20) Live Diagnostics checked against the modules' own firmware
        - Ford Kuga (gen 45) live data: Ford KWP2000 22 HH LL on 0x761 / 0x769 in the default
          session (never a session change), new "Live Data (Ford KWP)" card + the Haldex
          temperature tile. Firmware variant found from its DID set: 8V41 = oil temp 0x1943,
          measured pressure 0x1944, valve current 0x1945, pump current 0x1946, pressure target
          0x1947, supply 0x0042; 9V4N = 0x19BA / 0x1945 / 0xEE04 / 0x1946 / 0x0042 (no valve DID,
          pressures raw). Bar scale provisional (0x1947 / 1000, 0x1944 x 0.01953 - same scale per
          the unit's own conversion). Backs off 15 s after any serial-lab / web UDS request; a
          Ford tool (0x761) on the car side pauses it like the VAG pollers.
        - Gen5 UDS (leaf_trace/diag_gen5_0cq.md, diag_gen5_0ay.md - 0CQ sw7082, VAQ, 0AY sw7521/7543):
          > 0x2BE9 pump voltage is ONE byte x 0.1 V (calculated by the unit, ~back-EMF); the old LE16
            read showed ~2227 V on a 554C. 0x2BE4 fin temp offset 22757 (was 22767, 0.1 C low) - a model.
          > 0x028D is a real sensor (ADC ch15, 10 mV/C IC sensor); 0x2BF1 ("clutch temp" in VCDS) is a
            second one of the same type (ch13, the backup) - relabelled Module Temp 1 / 2.
          > 0x2BE6 = pump motor current (minus the unit's fixed +5 mA); 0x2BE7 = pump duty.
          > NEW 0x2BF3 clutch torque applied % (replaces the never-found "Blockage" tile) and
            0x2BF0 axle speed difference (0CQ / 0AY; the VAQ hasn't got it).
        - Gen4 KWP (leaf_trace/diag_gen4_0br.md - 0BR sw3016, same on 0BS / 0BR B / 2K0 / 0AY907554C):
          decode was right; labels fixed - group 3 "oil pressure" is the pressure TARGET (no group
          reports the sensor), "est. torque" = torque command, duty = valve duty, plate temp = model.
          NEW group 4: pump duty + pump motor current. Formula 0x0E = standard 0.005*a*b.
        - Gen2 KWP (leaf_trace/diag_gen2_7h0.md - 7H0, 1K0 identical): groups 1 / 2 / 7D decoded -
          supply, brake switch, oil temp, MEASURED oil pressure (the old 0x0E formula would have
          shown -188 bar), CAN status. Then SecurityAccess level 3 (27 03 / 27 04, key = seed + 0x762B,
          fixed in 7H0 + 1K0 code, checked against a 1K0 EEPROM seed/key pair) opens groups 0x32 / 0x33:
          pump motor current, valve duty, valve current. One key per channel; a single refused key
          (7F 27 35) stops the login for good - SAVED in settings (NRC + seed + key) so it survives
          reboots (3 wrong = the unit locks every level, stored in its EEPROM), shown as a highlighted
          warning on the Gen2 card with "Allow one more try" (POST /api/kwp/gen2login/reset).
          7F 27 36 / 37 = the unit's own delay: wait 15 min.

V11.00.11 - (bench, 2026-11-21) Ford Kuga (gen 45) driven through its own torque strategy - no test channel
        - The 11.00.9 / 10 lever was 0x6F1, the unit's test / EOL override. Its firmware (trackF "Pump speed
          control") skips the strategy pump demand while any 0x6F1 override is on, so the pump sat on its
          standby floor (~34.5 % duty) whatever lock was asked for - slow pump in 50/50.
        - NEW lever = the unit's normal strategy, as the car drives it (trackF "Strategy enable" /
          "Normal-path lever"): 0x201 rpm (base demand > ~401) + pedal b6 > 5 (pump demand on), 0x205
          engine torque w0 / w3 high (7000 Nm) so the demand is set by the ABS / ESP frame 0x211 b6
          field 3 torque ceiling C (b2[3:0]:b3) = lock % x 2294 (bench: 0x260 = 2294 with the pressure
          sensor at its 40 bar full scale - same unit as C). The unit makes the pressure target,
          runs the pump from target - measured and closes the loop on the valve itself.
          > Standalone: rpm 800 + pedal 40 % + 7000 Nm only while lock is asked for; FWD = rpm 0 +
            ceiling 0 -> pump off, clutch open. Follow ABS still sends field 1 (open).
          > OEM (default blocks 0x205, 0x201, 0x211 - was 0x6F1 only): the car's rpm / pedal (pedal raised
            to 40 % while locking), our torque, and the ceiling never above the car's own ESP ceiling
            (0x211 field 3 decoded -> kugaCarTorqueCeiling). Saved OEM masks from 11.00.9 / 10 (0x6F1
            only) leave no lever: reset the Kuga frame blocks to defaults.
          > 0x6F1: only a one-shot release (3 x 00s) when our frames start, to clear an override latched
            by 11.00.9 / 10; never sent after that.
          > Feedback 0x260 b2[3:0]:b3 = clutch torque from measured pressure in the ceiling's unit: lock %
            = feedback / 2294 (KUGA_FB_ZERO 0 - the old 0x0E3 was a stuck-sensor artefact).
          > Bench (sensor signal shorted to full scale while locked): pump drops to its floor, setpoint
            backs off, 0x260 = 2294 - the unit's closed loop and lock report work through this lever.
          > NOT confirmed proportional on the bench unit: the coupling leaked oil into the controller and
            its measured pressure stays ~1.4 bar (0x1944 ~ 0.05 bar/count), so its loop winds to full.

V11.00.12 - (2026-11-22) Expert PT (pass-through) cells, draggable Lock Map Surface and steering curve
        - Request from Jakub: a cell in the Expert map can be PT instead of a number - in that area of the
          map the car's own Haldex strategy has the unit, the same as Stock (car frames untouched).
          > Firmware: lockPTMask (one bit per cell, NVS "lockPT"; missing = none). lockArray keeps the
            cell's number, so clearing PT brings it back. /api/settings sends "lockPT" (7x7 of 0/1) and
            /api/tune takes it (absent = left as it is); lockArray values now clamped to 0-100 on save
            and load (was an unchecked cast).
          > Lookup: the four cells around the live point are weighed as before; PT share >= 55 % = PT
            on, <= 45 % = off, 250 ms minimum in each state (no flicking between the car's frames and
            ours on a boundary). Below that the lock blends the NUMBER cells only (re-weighted), so it
            still fades smoothly up to a PT area.
          > stock_effective() is true while Expert (selected or forced by TC / hazards / button / drive
            mode) sits in a PT area - worked out there, not in update_lock_target(), because the frame
            task stops calling that while the car's frames go through. Learn still wins. Standalone
            has no car strategy to pass through: PT = 0 % lock there.
          > /api/status: "expertPT"; the dashboard Target shows "PT"; no lock-gate reason in a PT area.
        - Web UI (Expert tab):
          > Long-press a grid cell (550 ms, the cell darkens while held) = PT on / off. A PT cell is a
            dark shade of its colour showing PT with its kept number faded underneath. Tap still edits.
          > Lock Map Surface: hold a point (450 ms), slide up / down, let go to set it; sliding off the
            chart cancels. The page only stops scrolling once the hold completes. PT points sit on the
            floor in grey and can't be dragged. The view is framed on the 0-100 % box so it doesn't
            rescale mid-drag.
          > NEW steering-angle lock scale curve under its table, same hold / slide / release; table and
            curve stay in sync.
          > NEW Restore buttons (tune, steering scale): back to what the controller has saved. Save
            buttons show "Unsaved changes" until sent. Restore Defaults now redraws the axis headers too.
          > Backups carry lockPT (web UI + tools/openhaldex_config.py); an older backup clears PT.
        - Bench / CAN status review (2026-11-22):
          > NEW CAN Test on Diagnostics > CAN Status: the IDs each bus is receiving (Bus 0 now has
            the same census as Bus 1; serial RXCLR clears both) and a Loop Test for CHS wired to HDX -
            each bus sends one marked frame (ext 0x1FFFFE5A "OHXLP") and the other must hear it. Test
            frames are swallowed before the ticks / parsers / bridge, so linked buses can't storm. The
            old check (link the lines, look for two ticks) needed the 0x6B0 broadcast always on; since
            it was fixed to need the setting AND a live Haldex, a linked pair only ever shows one tick.
          > Broadcast frame zero-initialised (its "self" bit was stack garbage = self-reception).
          > OTA: the status check refused any mode but Stock - and standalone never sits in Stock - so
            the page blocked updates in FWD. The update switches to Stock itself, so the mode no longer
            blocks; the reason text only lists what really does (moving, bus failure, over-temp).
          > Switching Standalone on while in Stock now moves to FWD (web UI, gauges, serial lab, and
            a saved Stock + standalone at boot).
          > Per-corner wheel slip on the PQ cars from Bremse_3's four wheel speeds (was MQB ESP_19 only).
          > Web UI: Display Options only list tiles this generation can fill; Gen 5 Lock Calibration
            card only on 0CQ / VAQ; LP Wake Threshold and LED Brightness sliders on their own line;
            calibration-slider thumb no longer overlaps the text; shorter helper text.
          > Charts: a full-screen button (top right) on the Lock Map Surface and the steering curve - bigger
            chart, finer steps; same hold / slide / release. The steering curve now spaces its five points
            evenly with straight lines between them (exact: the firmware blends in a straight line between
            points); the square-root angle axis bent the first segment. Wheel Slip card hidden where no
            wheel speeds are decoded, and its hint no longer says MQB only.

V11.00.13 - (2026-11-22) Audit fixes (every REA trace re-checked against the binaries), Land Rover, fault codes
        - Source: documents/haldex-binaries/leaf_trace/AUDIT_SUMMARY_2026-11-22.md + audit_<unit>.md, and the
          dtc_check_*.md read / clear checks. Not bench-tested yet. No controller identification (Adam).
        - Stock = untouched passthrough for every generation: the Follow Brake / Handbrake override no longer
          edits the car's frames in Stock (or in an Expert PT area).
        - Gen1 (02D): the 02D keeps the last Bremse_4 ceiling until power-off, so when our ceiling stops (Stock,
          controller off, block off, generation change) 3 x 0x2A0 b0 = 0x00 hand it back. With the Bremse_4
          block off, FWD sends rpm 0x0021 (the fixed 0x4E21 alone asked ~53 %). OEM default + Motor_2 (our
          260 Nm, brake bit = Follow Brake) so OEM = standalone (the car's BLS bits capped lock at ~11 %).
          Read-back 100 % = 0xC9 (the lever's own full scale; bench full lock now reads ~96 %).
        - Gen2 (7H0 / 1K0): new gen2_lever_byte() - full valve from 0xD6 (7H0) / 0xEA (1K0), so 1-99 % =
          0x81..0xE9 (1K0 exact; a 7H0 is at full lock from ~82 %), 100 % = 0xFD. Read-back uses the same
          0x80..0xEA range (was /0x7D: full lock showed ~69 % / ~86 %).
        - Ford Kuga (45): 100 % = ceiling C 1281 (was 2294 = sensor full scale; the unit's own demand tops out
          at C 1281 parked, so 56-100 % all did the same). OEM 0x211 is now built on the car's own frame - only
          C and the request field are ours, and the car's ESP open / ramp-down (field 1 / 2) passes untouched.
          9V4N DID 0x1945 shown as valve current (it has no pressure read-back); 0x260 = 0x0FF fault marker
          shows 0 % + clutch fault (was ~19 %).
        - Volvo SPC (53): 0x041 b5 bit 2 = the signal's update bit (without it the lever did nothing); the value
          is a torque CEILING (0 = none) so 0 % sends 1; full scale 0x0C80 (was 0x7FFF); feedback full 2033
          [INF]; status 1 no longer shown as limp. Fault codes: UDS 0x738 -> 0x638.
        - Volvo P2 facelift (3): engagement full scale 135 (was 150); b7 = 2 ("not ready", engine off) shown as
          coupling open, not limp.
        - 0CQ: ALR_Sta = 2 shown as coupling open only (limp / fault from 0x17F0000F b0.0). 0AY: 0x2C0 b3.7 is
          a self-test flag - no longer "Fault Stored".
        - NEW generation 46 "Land Rover (Freelander 2 / Evoque)" - untested, from the binary trace (trackG +
          audit_landrover): lever = 0x20A field 4 torque request (0..1500 = cal cap 24000 >> 4), feedback
          0x310 (FL2) / 0x301 (Evoque) commanded torque, union frame set at 20 ms (rates [GUESS - bench]),
          OEM blocks 0x20A / 0x2B5 / 0x250 on the car's own frames, fault codes UDS 0x795 -> 0x79D.
          Frame-edit masks: new LAST slot, older saves load unchanged.
        - Fault codes:
          > UDS (0CQ / 0AY / VAQ / SPC / Land Rover): only active / stored codes listed (after a clear every code
            reads "not tested since clear" and filled the list); 5.5 s after "response pending"; 2 ms STmin;
            the generation's own ID pair is set before every read / clear.
          > KWP TP2.0 (Gen2 / Gen4): the 7H0's "7F 14 78" before the clear answer is waited out (was reported
            as refused); "intermittent" only for stored-not-active codes (bit 0x20 is always set); one retry
            when a stale channel blocks the setup. Gen1 has no CAN diagnostics (K-line KWP1281).
          > Ford KWP: status text = the Kuga's own bits (0x40 active, 0x20 stored, 0x10 not tested, 0x80 lamp).
          > Volvo D2: clear sends a read first (the DEM refuses AF 11 before an AE 11); "1A 7E xx 23" (still
            working) is waited out.
        - Comments: every byte of every frame we build / decode now carries [KM <KMatrix / DBC signal>] and
          [REA <audit ref>] tags (Gen1, Gen2, Gen4, 0AY, 0CQ, VAQ, Volvo 3 / 21 / 43 / 31 / 53, Kuga, Land Rover);
          comments the audit proved wrong were corrected.


V11.00.14 - (2026-11-22) Code tidy - no behaviour change intended
        - CAN split into three files, each laid out top to bottom (statics, small helpers, setup, main code):
          > OpenHaldexC6_can.cpp - what both buses share: canInstallBus() (driver settings), setupCAN(),
            bus-off recovery, counted transmit, RX census, loop test, 0x6B0 broadcast, bus speed
          > OpenHaldexC6_CHS.cpp - Bus 0 / chassis: setupCHS(), chsDecodeChassis() = one case per generation,
            one chsDecode<Car>() per car, frames to the Haldex, our DID answers, parseCANChs()
          > OpenHaldexC6_HDX.cpp - Bus 1 / Haldex: setupHDX(), hdxDecodeFeedback() = one case per generation,
            one hdxDecode<Gen>() per unit, diagnostic reply taps, parseCANHdx()
        - OpenHaldexC6_ChassisOther.cpp / .h removed: the non-VW chassis decoders live in CHS.cpp and are picked
          by the generation switch (hasOtherCarChassisDecode() and the "skip the VW decoder" test are gone)
        - Gen 50 (0CQ) and 52 (VAQ) feedback: their own cases / functions (was one case re-testing the generation)
        - static inline -> static in the .cpp files (header helpers keep inline)
        - One naming style: camelCase for every variable / function (received_haldex_engagement ->
          receivedHaldexEngagement, lock_target -> lockTarget, parseCAN_chs -> parseCANChs ...). #define constants
          and CAN IDs stay UPPER_CASE; VW K-matrix message names (mKombi_1, mLW_1 ...) keep their K-matrix spelling.
          String literals are untouched, so web / API JSON keys, saved-setting keys and serial-lab commands are
          unchanged (one key still says "leverAccepted" for that reason).
        - "lever" renamed "lock request" everywhere (lever_lock_percent -> lockRequestPercent, gen1_lever_byte ->
          gen1LockRequestByte, LR_LEVER_20A_ID -> LR_REQUEST_20A_ID ...)
        - Lock request + feedback scaling for every generation in ONE block in defs.h with one naming pattern:
          <GEN>_REQUEST_FULL / _REQUEST_STEP / _REQUEST_FULL_BYTE / _FEEDBACK_FULL (was spread over defs.h, canID.h,
          Calculations.cpp and bare 125 / 250 / 200 / 201 / 0xFD / 0xFE in the code). vagLockRequestByte() now takes
          the generation's steps + full byte.
        - Every .cpp laid out top to bottom: includes, #defines, statics, small helpers, setup, the rest, task loops
          last (StandaloneCAN: the frame dispatchers + standaloneFramesTask now at the end; per-generation state
          moved up with the other statics). Duplicate #define OTA_PASSWORD removed.
        Also in V11.00.14 (behaviour / UI):
        - Vehicle geometry defaults per generation (one representative car each, table + sources in
          OpenHaldexC6_Settings.cpp). Untouched figures follow a generation change (web / ESP-NOW) and a unit still
          on the old Audi TT Mk3 figures moves to its generation's car at boot; typed-in figures are never changed.
          /api/settings sends vehicleDefaults {car, ...}; POST vehicleDefaults:true = "Use Defaults" button.
        - System Info board: BOARD_VERSION "1.0" sent as boardVersion (was "--": boardRev was never sent)
        - Web: full-screen chart turns sideways on an upright phone + pinch zoom; real full screen + landscape
          lock on Android
        - Web: config import checks every step, keeps the home WiFi password, only sends changed WiFi names, does a
          CAN-speed generation change last; BLE pairing code left out of the backup file; product check
        - Config backup now also carries every generation's frame-edit masks (both modes, named slots, hex),
          the Long Learn held-back IDs and the learn table: GET / POST /api/backup (backupLayout 1 in
          /api/settings). Older files still import (per-bit frame edits as before); a new file on older firmware
          restores everything else and says the extras need the update
        - Web: Drive Mode (force + diagnostics card) only for Gen5 VW (50 / 51 / 52); banner on one fixed line
          (CAN as two dots); dashboard layout drawn before the settings load; diagnostics notes under the label

        Re-released 2026-11-27 (same version number - the first 11.00.14 build gave Gen1 no lock): Gen1 (02D) back to full lock, car test, ignition only
        - Cause of "no lock in any mode, Learn included" on 11.00.14: the SAVED Gen1 frame-edit settings had a core
          block off, so the 02D got the car's own frame instead of ours (ignition only: Motor_1 rpm 0 = pump off).
          The frame code was not the cause. frameEditKeepRequired() now keeps Gen1 Motor_1 / Bremse_1 / Bremse_3 /
          Bremse_4 on in both modes (+ Motor_2 in standalone) = the V11.00.8 defaults - at boot, on config import
          and right after a block is toggled on the web page.
        - Gen1 read-back: 100 % = 198 (0xC6) again, the measured full lock. 11.00.13 had moved it to the modelled 201
          (audit F9), so full lock read 95 % and Learn never reached 100.
        - Gen1: the 11.00.13 0x2A0 "release" frames (3 x byte 0 = 0x00 when our ceiling stops) removed - not needed.
          Motor_1 rpm drops to 0x0021 only with the Bremse_4 block off AND no demand (keyed on the demand byte).
          Bremse_3 stays 12.8 km/h: the 02D's request falls at lower speeds (table 0x6062 in E216 - 1.28 km/h gave 86 %).
        - Learn table cleared when the generation changes (web / ESP-NOW) - it belongs to the unit it was learned on.
          A config import that sets a CAN-speed generation last keeps the table it just restored (keepLearnTable).

V11.00.15 - (2026-11-29, BETA) Lock-path audit fixes. Every unit's
        whole lock path traced from its binary (documents/haldex-binaries/leaf_trace/lockpath_<unit>.md + lockfix_*.md):
        - Frame-edit guard for every generation (frameEditKeepRequired): Gen1 + Motor_2 in OEM; Gen2 Motor_1 / Bremse_1 /
          Bremse_3 / Bremse_4 / Bremse_5 / LW_1 / Motor_2 both modes; Gen4 Motor_1 + Bremse_4; Kuga + 0x4B0 standalone;
          Land Rover + rpm frames standalone. Defaults: Gen1 Kombi_1 ours (Follow Handbrake decides); Gen4 OEM Bremse_3 and
          0CQ OEM ESP_19 = the car's (real slip for the units' clutch-temperature protection) - one-off "lp1127" migration.
        - Learn works in every mode (Stock / FWD / 50:50 ...), with ignition only: Kuga / Land Rover OEM get >= 800 rpm while
          lock is asked; Long Learn in Stock; a learn refuses with the reason on standalone-only generations in OEM.
          Learn tables of the generations whose request changed are cleared once (re-run Learn).
        - Gen1: 0x2A0 release frames back (the 02D holds our last ceiling - after FWD, Stock stayed open). Comments.
        - Gen2: 7H0 / 1K0 told apart by the 0x2C0 length - 7H0 lever 85 steps (82-99 % were all full), read-back full
          scale per unit (a 7H0 at full lock read ~82 %).
        - Gen4: lock % = % of the present clutch capacity (from its oil temperature): 1-99 % used to reach only 0..14000 of
          22000-32000; Bremse_4 can't ask between 14000 and capacity, so 44-99 % (cold) send the top step.
        - 0CQ: ESP_19 speeds 0 km/h, equal (the lock-scaled fake slip heated the unit's temperature model - the "ramp rate"
          effect, byte 2 down to 71 % after minutes); read-back full scale = the steady byte 2 at 100 % (the present cap).
        - VAQ: linear ESP_14 request (50 % sent 35 %); read-back full scale 200 = the measured standstill maximum.
        - Ford Kuga: engine torque is the lever (7000 Nm at every % gave the same valve command); 0 % / Follow Brake =
          0x211 field 1 (open); read-back full scale 1813 (modelled).
        - Land Rover: read-back full scale = the steady feedback at 100 % (the present cap); FL2 0x250 / 0x2B5 untouched on
          the car's copy; status 2 "not ready" shown.
        - Volvo P2 facelift (3): torque-field table, linear to the sensor's full scale (was concave, ~69 %); 0 % keeps the
          unit ready (rpm 2000, 0 Nm). Pre-facelift (21): lock % no longer in the rpm field - steady 2000 rpm, lever unknown
          until a bench.
        - Volvo SPC (53): rpm / usage mode / configuration / pedal / torque frames filled in (all-zero gave 0 % at any
          request); 100 % = 0x0C95, read-back full scale 2046. Never benched - follow lockfix_ppc_spc_frames §8.
V11.00.16 - (2026-11-29, BETA) Volvo P1 (S40 / V50, gen 31) modes in normal mode + steering health.
        From Simon's V50 logs (documents/vehicle-logs/gen3/VOLVO_P1_LOGS_2026-11-29.md):
        - Normal (OEM) mode outside Stock now sends our lock inputs - torque / pedal / brake switch, rpm, wheel speeds, road
          speed (Road Speed setting, never 0), brake pressure, handbrake, pulse counters - built from the lock % by the P1
          builders. Every other car frame (CEM pages incl. the VIN, steering, DSTC) passes. 50:50 / 60:40 / 75:25 / Expert /
          Learn now act on the P1 with the ignition on, standing still (before: OEM mask 0 = passthrough in every mode).
          Stock = untouched passthrough. Torque / rpm / both speeds can't be unticked in OEM (frameEditLockDriven 0x0F).
        - Follow Brake on by default for the P1 (picking gen 31 turns it on; one-off "p1oem16" turns it on for a saved P1
          and moves a saved OEM mask still on the old default to the new one). Switching it off keeps the brake from the module.
        - Steering angle decoded from 0x02804026 (12-bit, 2048 = straight, scale 0.25 deg/count ESTIMATED, display only) -
          Diagnostics "Steering Health" was always "Unhealthy" on the P1. Not used for the lock.
        - Settings card renamed "Volvo P1 Lock Inputs" (applies to normal mode too); frame-edit hint updated.
        Untested on a car: whether the module obeys a torque frame that isn't the ECM's (standalone never locked).
        PQ engine temperatures (2026-12-01, same 11.00.16 re-release) (customer S3 8P 2007 on 11.00.6: oil -60 C, coolant ~-40 C).
        - Coolant from the ECU's Motor_2 (0x288 byte 1, x 0.75 - 48; skipped while MO2_Status_Coolant b2.2 = not OK),
          the cluster's Kombi_2 byte 4 only while Motor_2 has none. PQ generations only (1 / 2 / 4 / 51).
        - Kombi_2 oil / coolant only count when its error bits (b0.1 oil, b0.2 coolant) are clear and the byte isn't
          0x00 / 0xFF - a missing oil sender now reads "--", not -60 C. Coolant and oil time out separately.
        - The PQ ECU doesn't broadcast oil temperature on the drivetrain bus (only Kombi_2; vw_pq.dbc Engine_7 0x588
          b7 is unscaled / unverified - not used).
        - MQB (0CQ 50 / VAQ 52): oil + coolant from the ECU's Motor_07 (0x640 b2 raw - 60, b3 x 0.75 - 48), skipped while
          its QBit (b0.1 oil, b0.2 coolant) flags a substitute value - the MQB gauges were always "--" before.
        Generation 0 after a fresh install (2026-12-01, Adam's own Gen1 module flashed with 11.00.16: no lock in any
        mode, no pump in OEM, Frame Editing "Not available for this generation"; serial lab GEN read 0).
        - Cause (since V11.00.8, when the first-boot branch in readEEP started to really run): haldexGeneration had no
          starting value, so an erased flash saved generation 0. 0 has no frame blocks - OEM passed the car's frames
          untouched (ignition only = rpm 0 = pump off) and standalone sent no Gen1 bus. The web dropdown turned 0 into
          "Gen1" (data.haldexGeneration || 1), so the page looked right.
        - haldexGeneration starts at 1; a saved generation that isn't in the list (42 = serial-lab bench) loads as Gen1
          and is saved again, so units already on 0 repair themselves at boot.
        - Web: a generation with no option leaves the box blank with an error note instead of showing Gen1.
V11.00.17 - (2026-12-03, BETA) Gen2 KWP login fix
        - kwpTp20Transact() refused any request over 5 bytes (one TP2.0 frame), so the Gen2 level-3 key
          "27 04 K3 K2 K1 K0" (6 bytes) was never sent - silently: no NRC, no log, groups 0x32 / 0x33 never
          appeared. The V11.00.10 login could not work. Longer requests are now split like the unit's own
          answers (1K0 capture): first frame 2s 00 LL + 5 bytes, then 1s + the rest (ACK wanted), 10 ms apart,
          up to 103 bytes (15 frames = the A0/A1 block size). 5 bytes or fewer = one frame, as before.
          A missing answer to the key is now logged. Key (seed + 0x762B) and address 0x0A unchanged - both right.
          Found by the 2026-12-02 flash read-back study (Gen2 + Gen4 reports, independently). Not car-tested.
V11.00.18 - (2026-12-03, not released) Volvo diagnostics + one P2 frame.
        - Volvo D2 replies are also taken on 0x01004001 and 0x00404001 while a D2 request waits for 0x01204001.
          Which unit answers where is not known - most likely the pre-facelift (21) and P1 (31) units, whose
          reply IDs we never knew. Replies are still checked for module 0x1A. HDX.cpp hdxTapDiagnosticReply.
        - Volvo P1 (31): fault-code read / clear (CB 1A AE 11 / AF 11 on 0x000FFFFE) and the oil temperature (CD 1A A6 00
          02 01, Live Diagnostics) - the same D2 requests as gens 3 / 21 / 43.
          Not tested on a P1 (module 0x1A and the reply ID are inferred). The P3 bench notes next to a fault code now
          show on gen 43 only.
        - Volvo P2 facelift (3), standalone: 0x01A2402A every 100 ms = 00 1D E0 07 80 00 80 00 - the last frame in the
          DEM's receive table we never sent. Bytes from a car capture, except b2 0xE2 -> 0xE0 so the qualifier
          (b2 bits 1-2) reads 0, the value the S60R signal monitor expects. The S60R code takes no lock action on this
          frame, so no lock change is expected; the 100 ms rate is a guess. Not on gen 43. Not tested on a unit -
          bench A/B: TXMUTE 0x01A2402A, then read faults.
        - Serial lab (bench only): raw frame bridge. MON <id..> | ALL | OFF prints received frames as
          RX,<bus>,<ms>,<id>,<dlc>,<hex> (named IDs are kept off the other bus, like the diagnostic taps); TX / TX0 sends
          one frame on Bus 1 / Bus 0. The PC then runs TP2.0 / ISO-TP / Volvo D2 / Ford KWP itself
          (REA haldex_flash_readback/hbench.py) - identification and flash read-back of a bench controller with no
          firmware change per unit. Not tested on hardware yet.
        - Bench self-test, no WiFi needed (2026-12-08, no version bump): hold the mode button while powering up.
          The LED shows red / green / blue / pink / cyan / white at full brightness, then (button let go, CHS and HDX
          wired together) the CAN loop test runs once a second: fast green blink = both directions pass, solid red =
          fail. Stays on until the next power-up; low power is held off meanwhile. The button is read before
          setupButtons() and the release waited for, so the held press doesn't also change the mode. IO.cpp
          bootSelfTestCheck() / bootSelfTestStart().
        - Volvo P1 (31) lock inputs = a real full lock, no settings (2026-12-08, no version bump). 100 % is now the
          car's own frames at a logged 540 reading (Pull-from-standstill.csv -47.11 s, no wheelspin): torque 527 /
          559 and pedal 184 scale from 0 with the lock %; rpm 4499 and wheels / road speed 38.7-39.1 km/h stay at that
          state. Before: torque 600 (above anything the car ever sent - logged max 559), 2nd-gear rpm ~1980 at
          30 km/h. The five Volvo P1 settings (Lock Source, Road Speed, Gear, Torque at 100 %, Slip at 100 %) are
          gone from the page, API, NVS and backups; the card keeps its live line, now with the module's status byte
          (0x1960000A b5: 0x2E = it sees the engine off, 0x2C / 0x3C = running).
        - SavvyCAN logging (WiFi or Serial analyzer) no longer switches the controller off (2026-12-08). It used to
          set disableController (saved, never cleared again), stop our frames and forward the car's untouched, and
          skip the Haldex feedback decode - so every logged mode test was really Stock (all of Simon's P1 "50:50 /
          standalone" logs, 2026-11-29: the module followed the car's real torque frame for frame). Now the mode
          keeps running, the readout keeps updating, the brake / handbrake outputs and ESP-NOW control keep working,
          and every frame we send the Haldex is logged on bus 1 next to its replies. Pick Stock for a stock capture.

V11.00.19 - (2026-12-12, bench-tested on the CAN FD board) CAN FD board + CAN FD analyzer, ported from the
        12.00.x "FD + OEM Spec" bench tree, so one firmware runs both PCBs and the HaldexTool (REA work) can
        drive it over USB on its own. Snapshot before: OpenHaldex-C6_fw11.00.18_pre-canfd-gvret.zip.
        - Board detection at boot (readBoardRev, IO.cpp): GPIO22 pulled up by the FD board's CAN1_CS resistor,
          or GPIO4 pulled down by an ID resistor = CAN FD board (rev 2, two MCP2518FD on SPI). Otherwise the
          original TWAI board, which runs exactly as before. FD board: no RS pins driven, no CAN RX wake
          interrupts (those pins are SPI there), the MCP2518FDs started by canFdSetup() (ACAN2517FD 2.1.16,
          polled from our receive tasks, woken by the INT pins). Bit rate = FDRATE (default 500 k x4 = 2 M data
          phase, saved), not the generation - a 250 k Volvo P2 Gen2 on the FD board needs FDRATE 250 1.
        - Every CAN send / receive now takes a bus number (CAN_BUS_0 / CAN_BUS_1) and can.cpp picks TWAI or
          MCP2518FD: canTransmit / canTransmitTimeout (counted), canSendQuiet (standalone sets, not counted,
          as before), canTransmitFd (up to 64 bytes), canReceive. The ~45 direct twai_* calls are gone.
          FD board: frames in CAN FD format or > 8 bytes never reach the classic decode; they are counted, put in
          the census / FDMON / analyzer, handed to a waiting lab UDS read, and bridged untouched (normal mode).
        - SavvyCAN / HaldexTool (GVRET), USB and WiFi:
          > CAN FD frames stream as GVRET opcode 20 (F1 14, whole length + bus bytes, trailing 00) and the host
            can send them the same way (FD board). Classic frames are unchanged. SavvyCAN's own FD receive
            parser is buggy on > 8 byte frames (its issue #1121); HaldexTool parses them correctly.
          > Analyzer queue 48 frames (was 8 - a burst of 9 frames inside 1 ms was lost), made the first time
            an analyzer is switched on. Host-sent frames go through can.cpp (they never reached the wire on the
            FD board), and a bad length byte can no longer run the parser past its buffer.
          > Switching without the web page: serial lab ANALYZER 1 hands the USB port to GVRET; GVRET F1 7E (an
            OpenHaldex extension) hands it back and the lab answers OK,ANALYZER,0. WiFi: GET / POST /api/analyzer
            ({"serial":true} or ?serial=1, ?wifi=1, ?off=1). Not saved, so a reset returns the port to the lab.
            The serial analyzer no longer calls Serial.begin() again on entry (it could drop the host's first
            bytes).
        - Serial lab: BOARD, FDSTAT, FDRATE, FDTX <bus> <id> <bytes> (up to 64, > 8 = CAN FD), FDMON 0|1|2|OFF
          (RX,<t_us>,<bus>,<id>,<ext>,<fd>,<len>,<hex> - the Magna tools' format; queued and printed by the lab
          task, so it can't split a reply line), UDSFD 0|1 (lab UDS as CAN FD frames), UDSTO <ms>.
          DIAGID now takes 29-bit IDs (up to 1FFFFFFF) and the lab's UDS request sets the 29-bit flag - before,
          a 29-bit ID was refused and the request always went out 11-bit. UDSRAW takes 8..62 bytes as a CAN FD
          single frame with UDSFD 1. Lab UDS replies are read as CAN FD frames (classic or FD format), multi-frame
          with up to 63 bytes per consecutive frame. Hex arguments longer than the command takes are refused
          (were cut short without a word).
        - /api/settings: boardRev, canFdActive; boardVersion reads "1.0 CAN FD" on the FD board.
        - Web UI: helper hints cut to one or two short lines.
        - NOT ported from the FD tree: the bench-only Gen6 tools.

V12.00.0 - (2026-12-13) Magna TorquSplit 08E907554 (twin-clutch rear drive unit) as generation 6.
        - Generation 60 = Magna on classic CAN (both boards), generation 61 = Magna on CAN FD (CAN FD board only:
          refused by the web page, /api/settings, the serial lab GEN and ESP-NOW without it). Slot FE_GEN_SPARE_60
          becomes FE_GEN_MAGNA_CAN; FE_GEN_MAGNA_FD is a new slot at the end (backup names magnaCan / magnaFd).
        - The Magna's own files are not in the public source yet; a build from the public source leaves
          generations 60 / 61 out (CAN/MagnaStub.cpp, web page hides them).
        - Standalone and in-car use; lock modes Floor (at least this much, default) and Pinned (exactly), saved as
          mgTorque; Add Lock (fixed / throttle / steering, never in Stock); fault codes for both halves; unit bus
          switch (classic <-> CAN FD); the unit's own clutch calibration; TorquSplit Data and warning cards;
          GET /api/magna; can2gauge ESP-NOW packet OHX_T_MAGNA (OhxMagna, ohx_proto.h).
        - Serial lab UDS transport moved into UDS.cpp (udsBusTransact) so the Magna jobs share it.
        - Standalone boot with Stock saved: the start-up check already ran FWD, but kept the saved mode at Stock,
          so the settings page showed Stock until a mode change. It now stores FWD too (as switching standalone on does).
        - OTA page, Device Information: Board = CAN or CAN FD (the board detected at power-up; /ota/info "board").
        - Build fix: StandaloneCAN.cpp was missing the Analyzer header (analyzerQueueFdFrame).
        Code tidy (no behaviour change - every function compiled to the same code except where code moved
        between files or a switch / test was put in order):
        - Source in folders by job (the OpenHaldexC6_ prefix dropped; include/ keeps only ohx_proto.h /
          cannow_proto.h / cannow_tx.h, shared byte-for-byte with can2gauge / adc2can):
          > src/CAN      CAN.* (both buses), CANFD.* (MCP2518FD), Chassis.cpp (was CHS), Haldex.cpp (was HDX),
                         CANID.h (was canID.h), Checksum.*, Standalone/ (was StandaloneCAN), Diag/ (was UDS.cpp, one file
                         per protocol: UDS, KWP_TP20 (VW Gen2 / Gen4), Ford_KWP, Volvo_D2, Magna, DTC = the fault-code
                         list + dtcTask; UDS.h stays the public header, DiagShared.h is internal)
          > src/Control  Lock.* (was Calculations)
          > src/ESP      Defs.h, Version.h (was ver.h), Globals.cpp, EEP.*, Settings.*, Tasks.*
          > src/IO       IO.*, LED.h
          > src/UI       API.*, WiFiSetup.* (was WiFi), Bluetooth.* (was BLE), ESPNow.*, OTA.*, Analyzer.*, SerialLab.cpp
          Includes are "Folder/File.h". tools/make_release.py, can_capture.py, the bench scripts and the README
          point at the new paths.
        - Every CAN ID in CAN/CANID.h, in generation order (moved in from CHS.cpp and defs.h, UDS.h's unused copies
          removed; the standalone GM / SAAB frames that used bare numbers have names now, e.g. GM_SEC_AXLE_TORQUE_REQ_ID).
          Chassis names follow the generation: INSIGNIA_* -> GM_*, FOCUS_* -> FORD_GEN42_*.
        - CAN/Checksum.cpp: every checksum / CRC / counter helper and the ID_SEQ tables (from globals.cpp and
          StandaloneCAN.cpp). The XOR / sum checksums written out inside the frame builders now call
          pqXorChecksum / lw1Checksum / gmSumChecksum.
        - Standalone frames one file per make in CAN/Standalone/: VAG_Gen1 / VAG_Gen2 / VAG_Gen4 / VAG_Gen5 /
          VAG_Magna / Ford / GM / LandRover / SAAB / Volvo .cpp; Standalone.cpp keeps the send helpers, the rate
          dispatchers and standaloneFramesTask; StandaloneShared.h is what the make files share.
        - Generations in one order everywhere in code: Gen1, 2, 4, 5 (0CQ, 0AY, VAQ), Magna, then Ford (Focus RS,
          Kuga), GM, Land Rover, SAAB, Volvo (P2 pre-facelift, P2 facelift, P1, P3, SPC): the standalone
          dispatchers, chsDecode* / hdxDecode* and their switches, the other generation switches, the
          generation numbers and the lock scaling block in Defs.h (each make's lock notes now sit with its
          scaling). The FE_GEN_* slots (saved) and the web page's generation list are unchanged.

        Web page tidy + Magna Side Test (same 12.00.0, 2026-12-13; snapshot before: OpenHaldex-C6_fw12.00.0_pre-ui-tidy.zip):
        - Text sizes: html text-size-adjust 100 % (Android was boosting the page ~1.2x), 14 px base, card
          sub-headings (h3) 13 px instead of the browser's 19 px bold, labels outside a switch 14 px, slider
          values 14 px, empty hint / status lines take no room, label + select rows keep the label to one line.
        - Relay CAN Frames to Gauges: a switch, with the rate list shown only while it's on (still canRelay 0..4).
        - Magna Side Test (Settings > Magna TorquSplit): drives each clutch on its own (Left / Right / Both / Open
          presets + a slider per side), a pinned lock per half over the mode, Stock and Add Lock, also in
          passthrough Stock. Live only: the page posts /api/magna/test/run every second and the firmware drops
          it 2.5 s after the last one (or on /api/magna/test/stop, leaving the page, a unit-bus / calibration
          job, a non-Magna generation, Controller Disabled). GET /api/magna has test {on, left, right}.
          Move Both Together links the two sliders; requested vs unit bars per
          half and a 30 s strip chart in the card, polled every 0.4 s while the test runs. Bench-checked
          2026-12-13: each half moves on its own, Both, release to rest.

        Gauges hold the WiFi up (same 12.00.0, 2026-12-13): the idle AP shutdown (CAN Sleep, 5 min with no
        clients) only counted phones on the AP and browsers, so a gauge on ESP-NOW lost OpenHaldex once the
        last phone left. New OHX_HELLO (include/ohx_proto.h, type 4): a gauge sends it every 2 s while it
        listens; one heard (or any gauge command) in the last 10 s counts as a client (espNowClientActive()).
        Needs the gauge side too (can2gauge / S3 dash send OHX_HELLO); older gauges still drop as before.

V12.00.1 - (2026-12-17, not built yet, not tested on hardware) Gen1 02D oil temperature.
        The 02D's only car frame (0x2C0, 2 bytes) has no temperature, but its CAN tester channel does: with
        Live Diagnostics on, gen 1 now sends 0x6C0 = 01 00 00 00 00 00 00 00 every 100 ms and the 02D streams
        0x6C1-0x6C4; 0x6C1 bytes 4-5 (s16 LE, degC) -> the Haldex temperature tile (-- after 2 s with no stream).
        Only byte 0 bit 0 is ever set: bits 1-3 are the 02D's valve / pump overrides. The 0x6C1-0x6C4 replies stay
        off Bus 0. New file CAN/Diag/TesterStream.cpp (named Gen1_Stream.cpp until 12.00.2); called from dtcTask; decode hook in CAN/Haldex.cpp.
        [REA g1_02d.bin: gate 0x101A0, temp word 0x135A2 / 0x136C6, F696 = NTC table - 100 at 0x15E7E]

V12.00.2 - (2026-12-17, not built yet, not tested on hardware) Hidden VAG live data (survey of every VAG binary).
        Gen2 7H0 / 1K0: engineering stream. With Live Diagnostics on and the level-3 login done, the KWP task sends
        10 84 + 31 BA 00 0A while 0x6C8 = 01 00 00 00 00 00 00 goes out every 20 ms (only for those few seconds), then
        reopens the channel in the usual 0x89 session. The unit then sends 0x6C9-0x6CD every cycle until power-off
        (RAM only, nothing stored). Decoded: 0x6C9 oil temperature (0.1 degC -> the Haldex temperature tile and the
        TP2.0 card), pump current (mA), valve command and set-point; 0x6CA clutch oil pressure (~0.1 bar, scale
        inferred); 0x6CB pump on; 0x6CD clutch request / target / measured. Success = 0x6C9 arriving; a failed start
        retries once a minute, three times per power-up. The 0x6C9-0x6CD frames stay off Bus 0. 0x6C8 bits 1-5 are
        live pump / valve / set-point overrides and are never set; bit 0 has no reader on 7H0 (E472.11) or 1K0
        (E3B2.11). 1K0 frame IDs are inferred to be the same: bench-check them.
        Gen4 0BR / 0BS / 2K0: KWP groups 05 (status bits incl. oil over-temperature, vehicle state, fault level),
        0B (vehicle speed, slip rpm) and 0C (vehicle speed, engine rpm, pedal) added to the poll; new tiles Vehicle
        Speed / Slip / Engine / Pedal, group 05 in the card status line. Gen4 is NEVER sent 0x6C8 (every mode there
        actuates, overrides calibration or writes EEPROM); its own 0x6C9-0x6CE need an EEPROM coding change: not used.
        Gen5 0AY / 0CQ / VAQ: their extra frames need a persistent UDS coding write: not used.
        Gen1_Stream.cpp renamed CAN/Diag/TesterStream.cpp (Gen1 + Gen2). Web cache key 20261217a.
        [REA: vag_hidden_can_data_2026-12-17 + 7h0 0x22A60 / 0x1A51C / 0x2EEEC, 1k0 0x2D3C2 / E3B2 readers,
         0BR sw3016 group handlers 0x35C24 / 0x35E10 / 0x35F0A]

V12.00.3 - (2026-12-18, BETA, not tested in a car yet) Magna identification + car VIN, public / private split.
        Snapshot before: OpenHaldex-C6_fw12.00.2_pre-magna-identify.zip.
        - The car's VIN_01 (0x6B4, MQB, classic or CAN FD format) is never forwarded to Bus 1 on any VAG generation
          (no Haldex reads it). It is still decoded for display, as is PQ 0x65F: "Car VIN" under the generation
          (/api/status carVin). A Magna gets only a VIN_01 built from its own stored VIN, read from both halves at
          every start in both modes; no VIN is sent while the halves disagree or are blank.
        - Stock masks VIN_01 too (a mask, not an edit - every other frame stays untouched). Controller Disabled is the
          one true passthrough: the car's VIN goes through and ours isn't sent; switching it on with Gen 6 picked
          asks first (component-protection risk if the unit came from another car).
        - Gen 60 / 61 selected: nothing but the unit's identification requests goes to Bus 1 until the unit has
          answered this power-up; it is then run on the bus it really uses (classic -> 60, CAN FD -> 61, or held
          if it runs CAN FD and the board can't). Nothing is held on any other generation.
        - VAG Haldex generations: a background check (Bus 1 only, up to 5 tries per start) switches the generation
          to Magna if one answers - a swap without a settings change is caught. The web page says so once.
        - Magna card: identification state, the unit's VIN per half and the car's VIN (GET /api/magna id / vinLeft /
          vinRight / carVin / heldFrames).
        - Public source: the Magna files are private (CAN/MagnaID.h present = OH_MAGNA 1). Without them
          CAN/MagnaStub.cpp stands in, generations 60 / 61 are refused and the web page hides them
          (/api/settings magnaBuilt).
        - Web cache key 20261218a.

V12.00.4 - (2026-12-19, BETA, not tested in a car yet) Volvo DEM status bits decoded from the units' own code.
        Basis: RE ch21 - the 2005 DEM (30759349 AA), the unit-5 DEM (30783131) and the S60R DEM run in an
        emulator with their real EEPROMs against every recording of Adam's / Simon's V50 (b4, b5 and b6 bits 2-7
        match 100 % of the frames).
        - Volvo P1 (0x1960000A byte 5): bits 0-1 = clutch-authority status (2 = none / engine off), bits 2-3 = the
          unit's own sensor monitors (3 = clear), bits 4-5 = fault memory (bit 0 = a code is stored: 0x3C).
          Health bits now shown: coupling open (status 2), monitor-14 fault (status 3), sensor monitor not clear,
          fault stored. The pressure value is measured pressure above the ~4 bar prefill (540 = sensor ceiling).
        - Volvo P2 facelift (0x1020000A byte 7): bit 0 = fault stored now shown; bits 2-3 described as the unit's own
          monitors (S60R: oil-temperature sensor range / monitor 5), not a missing CAN frame.
        - Volvo P2 pre-facelift (gen 21, 0x0120000A): decoded from the unit-5 binary for the first time - byte 6 =
          measured clutch pressure 0..135 (was read 0..255), byte 7 = status bits as the facelift units; health bits
          supported. CANID.h gen-21 comments now carry the unit's own message table (engine torque in 0x0042401E
          b2[1:0]:b3, engine speed in 0x0062401E b6[4:0]:b7, wheels / qualifiers in 0x00C24000, NM heartbeat 0x0107).
        - Volvo P2 pre-facelift standalone: proportional lever. 0 % = engine speed 0 (no authority); 1-99 % = 2000 rpm
          and engine torque raw 1020 -> 540; 100 % = raw 480. Wheels sent equal (0x0100) with qualifiers 3 - the old
          front-0 / rear-0x142 pattern froze the unit's reference whatever the torque. Emulated on the unit-5 program
          (own config + EEPROM): valve 0 / 750 / 937 / 1068 / 1164 / 1196 / 1212 / 1221 / 1442 mA at
          0 / 1 / 10 / 25 / 50 / 75 / 90 / 99 / 100 %, no monitor faults. Lock in the car follows the hydraulics.

V12.00.12 - (2027-01-02, BETA, not tested on hardware yet) Gauges show a forced mode.
        - ESP off, hazards, the external button or the drive mode select forcing a mode: the gauges are now told that mode and what
          forces it, over WiFi (OhxStatus mode / forcedBy) and CAN (0x6B0 bytes 6 / 5). They were told the selected mode, so they
          went on showing Stock. The selected mode itself is not changed, and comes back when the trigger ends.
        - can2gauge 1.8.1 uses forcedBy. Older gauges show the forced mode too, without the reason.
        - The web page's script is packed in the web image (main.js.gz): the image no longer fitted its partition. data/app.js is
          still the file to edit, and a few bytes named app.js stay so V11.00.2 and older accept the update.

V12.00.11 - (2027-01-02, BETA, not tested in a car yet) Generation 60: Stock, Factory Race and Factory Drift in a car that never had this unit.
        Snapshot before: OpenHaldex-C6_fw12.00.10_pre-magna-swap-stock.zip.
        - Use with Standalone off in an MQB car that came with a Haldex. A car that came with this unit is unchanged: Stock
          still passes its frames untouched.

V12.00.10 - (2027-01-01, BETA, not tested in a car yet) Generation 60 / 61: Factory Race and Factory Drift as modes.
        Snapshot before: OpenHaldex-C6_fw12.00.9_pre-factory-modes.zip.
        - The unit's own Race / Drift set, run by the car's own frames: Stock, except that the unit is told the car is in that
          drive mode. Stock itself is unchanged. Not in Standalone (the unit needs the car's real torque and lateral g).
        - In the mode buttons, the buttons on the controller, TC / hazards / external force mode and the drive mode table, so the
          car's Individual can be set to Factory Drift, for example. Hidden on every other generation. LED amber / purple.
        - Estimated clutch torque now uses the full scale seen in a car log (was 2.5x too low).
        - Web cache key 20270101b.

V12.00.9 - (2027-01-01, generation 61 bench-run over USB; web page and generation 60 not tested yet) Generation 60 / 61: Drift Test, and Corner Split buttons on the dashboard.
        Snapshot before: OpenHaldex-C6_fw12.00.8_pre-drift-test.zip.
        - Drift Test (Settings, Magna card): a simulated corner that swings left and right by itself. Runs our Drift + /
          Race + / Corner + or the unit's own Drift / Race / Normal, with or without opposite lock. Shows the steering angle,
          lateral g, lock % per side and a count of side changes. Standalone only, never saved; stops when the page closes,
          the car moves, or after 5 minutes. POST /api/magna/sweep/run | stop; /api/magna "sweep" and position per half.
        - Dashboard: Off / Corner + / Race + / Drift + buttons under the modes (the same saved setting as the Magna card).
        - Fixed: no lock when the unit woke up with a lock mode already on (50:50 stayed at 0 % until the mode went to FWD
          and back). Each half is now held open for the first half second. Stock is unchanged.
        - Web cache key 20270101a.

V12.00.8 - (2026-12-31, BETA, not tested on hardware yet) 0AY full lock, Long Learn on Gen4 / 0AY, VCDS session.
        Snapshot before: OpenHaldex-C6_fw12.00.7_pre-0ay-full-lock.zip.
        - Gen5 0AY: 100 % (50:50 too) sends Bremse_4 0xFE = the unit's whole capacity. It sent 0xFD = 14000, 44-49 % of it,
          and showed that as 100 %. 1-99 % and the read-back are now % of the capacity, as on Gen4: exact to 44 %, flat
          to 99 %, full lock at 100 %. 60:40 and 75:25 lock about 2.3x harder than before. From the unit's code
          (sw7521 / sw7543), not measured on a unit yet.
        - Long Learn could never pass on Gen4: it refuses a step over 8 % and the unit jumps from 0xFD to full at 100 %.
          That last step no longer counts on Gen4 / 0AY; 90 % at full lock is still needed.
        - Gen4 / 0AY with a Learn table: 45-99 % is held at the top proportional request (about 44 % lock, more when warm).
          The table turned all of those into full lock. Only 100 % (50:50) gives full lock.
        - New setting "Even Lock Scale" (Settings, Gen4 / 0AY only, default off; evenLockScale): 1-99 % spreads evenly over
          the range below the jump (up to about 44 % lock) with no flat part, 100 % stays full lock. 60:40 and 75:25 then
          lock less. The Learn table is not used while it is on. Web cache key 20261231b.
        - VCDS / ODIS: Live Diagnostics now stays paused for the tool's whole TP2.0 session (0x764 / 0x740), not just 4 s
          after it connects, and sends nothing on that channel once the tool has it (PQ generations).

V12.00.7 - (2026-12-31, not built or tested yet) Generation 60 / 61 Add Lock: Corner Split (Corner + / Race + / Drift +) replaces
        the steering add. Snapshot before: OpenHaldex-C6_fw12.00.6_pre-magna-corner-split.zip.
        - Moves lock to the outside wheel and, with Ease Inside Wheel (default on), takes the same amount off the inside
          one. Off by default; never in Stock. The old steering add settings are dropped, not converted.
        - Lateral acceleration is now read from the car (ESP_02 0x101); Drift + needs it.
        - /api/settings magnaSplitMode / magnaSplitPct / magnaSplitEase replace magnaSteerAdd*; addLeft / addRight can be
          negative (eased); /api/magna lateralG. Web cache key 20261231a.
        - Generation 61 in a car: the unit now keeps getting the car's real lateral acceleration outside Stock.

V12.00.6 - (2026-12-31, not built or tested yet) Serial lab: a bench test command for generation 60 / 61. Standalone only,
        off by default, never saved; nothing changes in a car or in any mode while it is off.
        Snapshot before: OpenHaldex-C6_fw12.00.5_pre-magna-drive-profile-bench.zip.

V12.00.5 - (2026-12-20, BETA, not tested in a car yet) RE cross-check fixes: Kuga 9V4N, Learn when parked, LR / SPC
        standalone frames, required blocks, 0AY steering, Gen 21 lever setting, 7H0 diagnostics. Includes V12.00.4 above
        (held on its branch until now).
        Snapshot before: OpenHaldex-C6_fw12.00.3_pre-kuga9v4n-lr-spc-learn.zip.
        - Ford Kuga: new setting "9V4N unit" (Settings, gen 45 only; default off = 8V41). A 9V4N gets its own
          lock table (C 35..2000 linear, request torque 300 Nm - our 8V41 table opened a 9V4N fully above 71 %)
          and its own 0x260 full scale (2000). Live Diagnostics' unit ID warns when the tick doesn't match the
          unit. Re-run Learn after changing it.
        - Learn (short and long) ignores Follow Brake / Follow Handbrake: a car parked on the handbrake now locks
          for the sweep. In OEM the car's brake / handbrake bits are cleared while Learn runs.
        - Land Rover FL2 / Evoque standalone: 0x405 now rotates CCF pages 1 / 2 / 5 - page 1 (b6:b7 0x05E3 FL2 /
          0x6120 Evoque, alternating) is mandatory, without it the unit opened for good after 4.5 s / ~7 s with no
          DTC. Signal-quality fields set valid on 0x2B5 / 0x250 / 0x115-125 / 0x143 / 0x150 / 0x155 / 0x101-160 /
          0x315 / 0x3EE. rpm stays 800 at 0 % (engages in 20 ms instead of 1.6 s).
        - Volvo SPC (gen 53) standalone: 0x501 carries the partial-network bits (b1 0x40, b3 0x38 - without them the
          unit stopped talking 450 ms after wake); wheel speeds 0x086 / 0x071 with update bits and valid qualifiers
          (required for lock); 0x076 / 0x081 / 0x131 / 0x155 / 0x158 / 0x161 / 0x165 / 0x171 / 0x211 update bits +
          valid qualifiers, 0x066 b6.0, 0x200 b6[7:5] = 1 (fault-free unit). 0x041 is a direct set-point, not a
          ceiling (comments). 0x126 status 1 at 0 % is standby, no longer reported as torque withheld.
        - Required blocks: Gen1 Kombi_1; Gen2 Kombi_1 (OEM default now 0x1C7D) - with the car's Kombi_1 a handbrake
          pull opened the clutch whatever Follow Handbrake said; Gen4 standalone Bremse_3 (no wheel speeds = lock 0);
          Land Rover standalone 0x405. Land Rover OEM: 0x405 can no longer be made ours (the car's pages must pass).
        - Steering curve: no generation list any more - it applies whenever fresh steering data with a confirmed
          scale is decoded (Gen5 0AY was left out before). The Volvo P1 / P3 angles (estimated scales) stay display
          only until checked on a car.
        - Gen2 7H0 diagnostics: the 7H0 never answers the standard 7-byte TP2.0 setup, so fault codes, live data and
          the level-3 login all failed on it (the 1K0 was fine). It now gets its own short channel: 0x200 "0A C0 40"
          -> 0x20A "00 D0 AA" (tester 0x740, unit 0x7AA), init A2 / 70, and KWP wrapped as K-line messages
          [80|n][1C][F1][data][sum] with no length prefix. A known 7H0 (0x2C0 DLC 8) goes straight to it; an unknown
          Gen2 unit tries the standard setup first. Emulated on the 7H0 image incl. the login - not yet on a unit.
        - Volvo P2 pre-facelift (gen 21) setting "Positive torque lever" (standalone, default off): the unit reads the
          engine torque field as SIGNED, so the default sweep (raw 1020 -> 540) is negative torque. On = raw 5 -> 480
          (positive, rising with the lock). Which one the car follows needs a car test.
        - Web cache key 20261220b.
        Re-release 2026-12-20 (same version):
        - Volvo P1: the pedal is 10-bit (byte 6 bits 1-0 + byte 7, 0.1 %/count), not byte 7 alone. The dashboard
          throttle wrapped 0-100 % three to four times per stroke, and the throttle lock curve / pedal threshold used
          that. Standalone / OEM 0x0300410E now sends all 10 bits (full = 952, the logged 540 frame); before, 0 %
          lock still sent 768 counts (77 % pedal) in byte 6.
        - Boost shows "--" (web, Bluetooth, ESP-NOW) unless a boost frame is decoded (VAG MQB Motor_04 / PQ Motor_7).
          Other cars showed a made-up 0. The Volvo P1 logs have no boost / MAP signal on the bus.
        - Volvo P1 Haldex oil temperature: no change - read over D2 (A6 00 02) with Live Diagnostics on, as since
          V11.00.18 (not yet confirmed on a P1).
*/


/*

** to do **:
        > add throttle/speed axis refresh
        > add 'ota' to match existing layout
        > add reduction in throttle/speed off
        > (done V11.00.6) move CAN into interrupt based - ESP_INTR_FLAG_IRAM
*/