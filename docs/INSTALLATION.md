# OpenHaldex-C6: Installation & Assembly Manual

The OpenHaldex-C6 is a Haldex AWD controller. It sits inline between the car and the Haldex coupling's own controller, on two separate CAN buses, and passes the car's messages through or changes them so the Haldex locks exactly as you've set it: stock, one of the preset modes, or your own Expert map. Everything is set up from a phone over WiFi. This manual takes you from the box to a working, learned Haldex: what's in the kit, the plug and its pins, fitting with the plug-and-play harness or wiring a Y-branch by hand, and the first setup.

It covers the **OpenHaldex-C6 board** (ESP32-C6) in the **V3 enclosure**, with firmware **11.00.16**.

<!-- github-only -->
> [!TIP]
> A print-ready copy of this manual is in this folder: **[OpenHaldex-C6-Installation-Manual.pdf](OpenHaldex-C6-Installation-Manual.pdf)**. The full product README, with every setting explained, is [here](../README.md).
<!-- /github-only -->

## Contents

<!-- toc -->
- [Before You Start](#before-you-start)
  - [What's in the Box](#whats-in-the-box)
  - [Tools You'll Need](#tools-youll-need)
  - [The Order of Work](#the-order-of-work)
- [How It Goes Together](#how-it-goes-together)
- [Plugs & Pins](#plugs--pins)
  - [Main Plug (12-way MX23A)](#main-plug-12-way-mx23a)
- [Making Up the Plug](#making-up-the-plug)
- [Wiring It In](#wiring-it-in)
  - [Good Practice](#good-practice)
  - [Which Connector Your Car Has](#which-connector-your-car-has)
  - [With the Plug-and-Play Harness (Recommended)](#with-the-plug-and-play-harness-recommended)
  - [Manual Wiring: 6-Pin Y-Branch (Generation 5)](#manual-wiring-6-pin-y-branch-generation-5)
  - [Manual Wiring: 8-Pin Y-Branch (Generation 1, 2 and 4)](#manual-wiring-8-pin-y-branch-generation-1-2-and-4)
  - [Optional Wiring](#optional-wiring)
- [First Power-Up & Setup](#first-power-up--setup)
  - [Connect to the Controller](#connect-to-the-controller)
  - [Setup, Step by Step](#setup-step-by-step)
  - [Modes and the LED](#modes-and-the-led)
  - [Low Power Mode](#low-power-mode)
  - [DashCAN App (Bluetooth)](#dashcan-app-bluetooth)
  - [Back It Up](#back-it-up)
- [Final Checks](#final-checks)
- [Firmware Updates](#firmware-updates)
- [Troubleshooting](#troubleshooting)
- [Specifications](#specifications)
- [Support](#support)
- [Disclaimer](#disclaimer)
<!-- /toc -->

## Before You Start

### What's in the Box

![OpenHaldex-C6 in the V3 enclosure, exploded: shell, button pin, board with the MX23A header, base and screws](../Images/manual/oh-exploded.png)

| Part | Notes |
|---|---|
| Controller | The OpenHaldex-C6 board in the V3 enclosure (shell and base, 4 × M3 screws) |
| Plug-and-play harness | Ordered separately: one harness for Generation 1 to 4 (8-pin connector), a separate harness for Generation 5 (6-pin connector). It fits between the car's own Haldex connector halves: nothing to cut |
| MX23A plug and contacts | Modules sold **without** a harness come with the plug and connector pins, to make up your own loom ([Making Up the Plug](#making-up-the-plug)) |

### Tools You'll Need

**With the plug-and-play harness:** cable ties, and whatever your car needs to reach the Haldex connector (on most cars, lifting the rear seat base).

**Wiring by hand,** add:

- The JAE CT170-14B-MX23 crimper and thin-wall automotive wire ([Making Up the Plug](#making-up-the-plug))
- Wire strippers, solder or good crimp splices, heat-shrink
- A multimeter
- The two VW connectors to build a Y-branch, if you don't want to cut the car's loom

**For setup:** a phone or laptop with WiFi. The DashCAN app (optional) gives you the everyday controls over Bluetooth.

### The Order of Work

1. Fit the controller: plug-and-play harness, or your own Y-branch.
2. Power up, join the WiFi, and pick your **Haldex Generation**.
3. Run **Learn Haldex**, with the car stationary and the engine running.
4. Generation 5: set up Low Power Mode (on the 6-pin connector the controller lives on permanent 12 V).
5. Pick a mode and drive.

## How It Goes Together

![OpenHaldex-C6 V3 enclosure coming together: button pin, shell, board, base and screws](../Images/enclosure-assembly.gif)

The OpenHaldex-C6 is one board in a two-part printed box:

- **The board** carries an ESP32-C6 (WiFi and Bluetooth), two CAN interfaces (one on the car's side, one on the Haldex side), a 1 A fuse, the brake / handbrake inputs and two high-side outputs, an on-board **Mode** button and RGB LED, and a USB-C port for flashing. The 12-way **MX23A** header is the only connection to the car.
- **The enclosure** is a shell and a base, held together by 4 × M3 × 10 button-head screws that go up through the base and the board into M3 heat-set inserts in the shell. A small printed **button pin** in the shell presses the board's Mode button.

Controllers come assembled. If you're building your own from the open-source files (Gerbers in `PCB`, enclosure in `Enclosure` on GitHub), it goes together like this:

1. **Drop the button pin** into its hole in the shell, over where the Mode button sits.

   <p align="center"><img src="../Images/manual/oh-button-pin.png" width="260" alt="The button pin goes into the shell first"> <img src="../Images/manual/oh-shell.png" width="260" alt="Lower the shell over the board"></p>

2. **Lower the shell over the board,** with the MX23A header out through the opening at the end and the USB-C port at its slot.
3. **Fit the base** underneath, and **put in the 4 × M3 × 10 screws** from below, up through the base and the board into the inserts. Snug, not tight: they're going into plastic.

   <p align="center"><img src="../Images/manual/oh-base.png" width="260" alt="Fit the base underneath"> <img src="../Images/manual/oh-screws.png" width="260" alt="4 × M3 × 10 screws up through the base and board"></p>

## Plugs & Pins

<p align="center"><img src="../Images/BoardTop.png" width="460" alt="OpenHaldex-C6 board, top: MX23A header on the left, Mode button and LED at the top, USB-C on the right"></p>

| On the board | What it is |
|---|---|
| MX23A 12-way header | The only connection to the car: power, both CAN buses, the button and brake / handbrake signals |
| **Mode** button | Press to step through the modes. **Long-press** to clear the WiFi password |
| Mode LED (RGB) | Shows the current mode in colour (see [Modes and the LED](#modes-and-the-led)) |
| USB-C | Firmware install and recovery, and SavvyCAN over serial |
| PWR LED | Board powered |

<p align="center"><img src="../Images/InstallationPins.png" width="420" alt="The board's MX23A header, looking into it: pin 1 top right, 6 top left, 7 bottom right"></p>

Every pin number in this manual is the board header's. Looking into the **header on the board** (above), pin 1 is top right, pin 6 top left and pin 7 bottom right. When you make up or check a loom, match each wire to the header pin it lands on.

### Main Plug (12-way MX23A)

![Main plug, 12-way JAE MX23A: 1 +12 V, 2 ground, 3/4 chassis CAN, 5/6 Haldex CAN, 7 external button, 8 to 11 brake and handbrake](../Images/manual/plug-main.svg)

| Pin | Signal | Connect to |
|---|---|---|
| 1 | +12 V (Vbatt) | 12 V from the Haldex connector: **permanent** (Term30) on the Generation 5 6-pin, ignition (Term15) on the Generation 1, 2 and 4 8-pin. The board has its own 1 A fuse |
| 2 | Ground | The Haldex connector's ground: the same connector the 12 V comes from |
| 3 | Chassis CAN Low | The car's side of the Haldex connector: CAN Low |
| 4 | Chassis CAN High | The car's side of the Haldex connector: CAN High |
| 5 | Haldex CAN Low | The Haldex side of the connector: CAN Low |
| 6 | Haldex CAN High | The Haldex side of the connector: CAN High |
| 7 | External mode button | Optional. A switch that gives **+12 V**: momentary (push button) or latching (on / off), see [Optional Wiring](#optional-wiring) |
| 8 | Brake switch in | Optional. **+12 V** when the brake is on |
| 9 | Brake out | To the Haldex brake input: **Generation 1 and 2 only** |
| 10 | Handbrake switch in | Optional. **+12 V** when the handbrake is on |
| 11 | Handbrake out | To the Haldex handbrake input: **Generation 1 only** |
| 12 | Not used | |

> [!IMPORTANT]
> The controller is **inline** on the CAN bus: the car's CAN goes in on pins 3 / 4 and comes back out to the Haldex on pins 5 / 6. The CAN wires must **not** also run straight through between the car and the Haldex.

- **Brake and handbrake.** On cars that send them over CAN, **Follow Brake / Follow Handbrake** use the car's own signal and pins 8 and 10 can stay empty. Wire a switch to them only where the CAN signal isn't there. **Invert Brake Input / Invert Handbrake Input** (Settings → Output Options) flip a switch that works the other way round.
- **Brake / handbrake outputs** (pins 9 and 11) are high-side drivers for the Gen1 / Gen2 differentials' wired inputs. They can be used for other jobs (an oil cooler pump, by PWM). Some platforms need a **10 kΩ pull-down resistor** on an output.

## Making Up the Plug

Only needed if you're wiring by hand. Here's the plug in loom terms: what goes in each cavity, and where it goes in the car. The Y-branch tables in [Wiring It In](#wiring-it-in) give the VW connector pins.

| Cavity | Signal | Suggested wire | Goes to in the car |
|---|---|---|---|
| 1 | +12 V | 1.25 mm² | Haldex connector, car side: Term30 (6-pin: pin 3) or Term15 (8-pin: pin 1). No extra fuse needed: the board has a 1 A fuse |
| 2 | Ground | 1.25 mm² | Ground at the Haldex connector (pin 2 on both), alongside the 12 V |
| 3 | Chassis CAN Low | 0.5 mm², twisted with 4 | Car's side of the Haldex connector, CAN Low (6-pin: pin 5; 8-pin: pin 7) |
| 4 | Chassis CAN High | 0.5 mm², twisted with 3 | Car's side, CAN High (6-pin: pin 6; 8-pin: pin 8) |
| 5 | Haldex CAN Low | 0.5 mm², twisted with 6 | Haldex side of the connector, CAN Low (6-pin: pin 5; 8-pin: pin 7) |
| 6 | Haldex CAN High | 0.5 mm², twisted with 5 | Haldex side, CAN High (6-pin: pin 6; 8-pin: pin 8) |
| 7 | External mode button | 0.5 mm² | Momentary or latching switch to +12 V (optional) |
| 8 | Brake switch in | 0.5 mm² | Brake light switch output, +12 V when braking (optional) |
| 9 | Brake out | 0.5 mm² | Haldex brake input (Gen1 / Gen2 only) |
| 10 | Handbrake switch in | 0.5 mm² | Handbrake switch, +12 V when on (optional) |
| 11 | Handbrake out | 0.5 mm² | Haldex handbrake input (Gen1 only) |
| 12 | Not used | | Leave empty |

A Generation 4 or 5 car (Haldex on CAN only) needs cavities **1 to 6**. Leave unused cavities empty. The cavity numbers are the board header's.

<!-- shared:mx23a-plugs -->
The OpenHaldex-C6 plugs into the car through a **JAE MX23A** sealed automotive connector (12 ways): the plug on your loom latches onto the header on the board. If your module came with a harness, this plug is already made up. If you're building your own loom (or extending one), this is how it's made.

#### What You Need

| Item | Part | Notes |
|---|---|---|
| Plug housing | JAE MX23A12 receptacle (cable side) | Comes with its orange **front cap** (the retainer that locks the contacts in) |
| Contacts | JAE **M23S05K351** female crimp contact, tin plated | One per wire. Takes 0.5 to 1.25 mm² (20 to 16 AWG) wire |
| Crimp tool | JAE **CT170-14B-MX23** hand crimper ("the MX crimper") | Ratcheting, two crimp sizes on one reversible crimper |
| Wire | Thin-wall automotive wire (AVSS / FLRY-B), 0.5 to 1.25 mm² | 0.5 mm² for signals and CAN, 0.85 to 1.25 mm² for the main power and ground |
| Wire strippers, small flat screwdriver or pick, multimeter | | The screwdriver is only for undoing a mistake |

#### Wire Sizes and the Crimper

The crimper has two crimp sizes, one on each end of the crimper block. The wire size is printed on the front of the block: the end marked **0.5 / 0.85** does 0.5 and 0.85 mm² wire, the end marked **1.25** does 1.25 mm². To change over, pull out the yellow retaining pin, turn the block over so the size you want faces down, line up the marks on the two halves, and push the pin back in.

| Wire | Insulation OD | Strip length | Crimper end | Crimp height (JAE spec) |
|---|---|---|---|---|
| 0.5 mm² (20 AWG) | about 1.6 mm | 3.7 to 4.3 mm | 0.5 / 0.85 | 1.075 to 1.175 mm |
| 0.85 mm² (18 AWG) | about 1.8 mm | 3.7 to 4.3 mm | 0.5 / 0.85 | 1.125 to 1.225 mm |
| 1.25 mm² (16 AWG) | about 2.1 mm | 3.7 to 4.3 mm | 1.25 | 1.225 to 1.325 mm |

> [!NOTE]
> The tool needs a firm squeeze (about 300 N) and only releases once the crimp is complete. Don't force the handles open half way: squeeze until the ratchet lets go.

#### Step 1: Strip the Wire

![A good crimp: strip length, wire barrel, insulation barrel and bell-mouth](../Images/manual/mx23a-crimp-anatomy.svg)

1. Strip **4 mm** of insulation (3.7 to 4.3 mm). Use a proper stripper so no strands are nicked or cut.
2. Keep the strands straight and together: give them a light twist if they've splayed. Throw away any end with cut or damaged strands and strip it again.

![Wire preparation: splayed, cut or nicked strands are rejects](../Images/manual/mx23a-wire-prep.svg)

#### Step 2: Crimp the Contact

1. Open the handles fully (if they won't open, squeeze until the ratchet releases).
2. Push the contact in from the front of the tool along the terminal guide, open barrels facing up into the crimper, until its tip stops.
3. Lay the stripped wire into the contact so that **the end of the insulation sits in the gap between the two barrels**: bare strands in the front (wire) barrel, insulation in the rear (insulation) barrel. The tool has no wire stop, so line it up by eye.
4. Hold the wire and contact still and squeeze the handles steadily until the ratchet releases. The crimp is done.
5. Open the handles and slide the crimped contact out.

#### Step 3: Check Every Crimp

A good crimp has all of these:

- the strand tips just poke out of the front of the wire barrel
- no insulation inside the wire barrel, and no loose strands between the two barrels
- the insulation barrel is wrapped round the insulation
- a small flare (bell-mouth) at the back edge of the wire barrel
- it passes a firm tug: the wire must not move in the contact

If one isn't right, cut it off and start again with a new contact. Contacts are single use.

#### Step 4: Fit the Contacts into the Plug

![MX23A plug: strip, crimp, insert until it clicks and tug, then push the front cap home](../Images/manual/mx23a-assembly.svg)

1. Work from the pinout table in this manual, which is numbered from the board's header. The cavity numbers are moulded on the plug housing: match them to the header, not by counting.
2. Keep the orange front cap **off** the housing for now. Push each contact in **from the wire side**, the same way up as the others, until it clicks into place.
3. Give each wire a gentle tug. A contact that pulls back out wasn't fully home: push it in again.
4. When every wire is in, fit the front cap last and push it fully home: it locks every contact in place. It only goes all the way when every contact is fully seated, so if it won't go, one of them isn't.
5. Check each pin end to end with a multimeter (continuity from the plug cavity to the far end of its wire) before plugging into the module.

> [!TIP]
> Wrong cavity? Take the front cap off, then lift the contact's locking latch through the front of the cavity with a fine pick and draw the wire out from the back. Use a new contact if the old one has been bent.

#### Step 5: Plug In

Push the plug straight onto the header on the board until the latch clicks over. To unplug, press the latch and pull the **plug**, never the wires.
<!-- /shared:mx23a-plugs -->

## Wiring It In

### Good Practice

<!-- shared:wiring-practice -->
- **Disconnect the battery** before you cut into or splice any wiring, and reconnect it last.
- **Fuse.** The OpenHaldex-C6 has its own **1 A fuse on the board**, and the Haldex connector's feed is already fused by the car, so tapping it there needs no extra fuse. If you feed pin 1 from anywhere else, fuse that feed close to where you tap in.
- **Use the right supply.** The OpenHaldex-C6 takes its 12 V from the Haldex connector, the same feed the Haldex gets. On the Generation 5 6-pin connector that's **permanent 12 V** (Term30): set up Low Power Mode so it doesn't flatten the battery. The Generation 1, 2 and 4 8-pin connector has no permanent feed, so there it runs from the ignition (Term15).
- **Ground from the same place as the power.** Take the ground from the same connector the 12 V comes from (the Haldex connector's ground pin). A clean, bare-metal chassis point works too. A poor ground is the most common cause of odd readings.
- **Splice properly.** Solder and heat-shrink, or use good-quality crimp splices. Avoid scotch-locks / T-taps: they work loose.
- **Route it safely.** Keep the loom away from ignition HT leads, coils, hot or moving parts, and tie it to existing looms. Use grommets wherever it passes through metal.
- **CAN wires.** Where there are CAN High / CAN Low wires, keep them twisted together as a pair all the way.
<!-- /shared:wiring-practice -->

### Which Connector Your Car Has

The controller goes into the Haldex's own connector, between the car and the coupling:

| Haldex | Car's connector | Covered here |
|---|---|---|
| Generation 1, 2 and 4 | 8-pin: car side `VW 1J0-973-714`, Haldex side `VW 1J0-973-814` | The Generation 1 to 4 harness, or the 8-pin Y-branch below |
| Generation 5 | 6-pin: car side `VW 1J0-973-813`, Haldex side `VW 1J0-973-713` | The Generation 5 harness, or the 6-pin Y-branch below |

> [!NOTE]
> The two harnesses are different parts and are ordered separately. Non-VW cars (GM, Ford, Volvo, SAAB): get in touch for wiring.

<!-- pagebreak -->

### With the Plug-and-Play Harness (Recommended)

Under ten minutes on Generation 1, 2 and 4, and well under that on Generation 5.

**Generation 5 (6-pin)**

1. Lift the rear seat.
2. Split the factory 6-pin Haldex connector.
3. Plug the harness in between the two halves, and plug the controller onto the harness's MX23A plug until the latch clicks.
4. Secure the controller and the harness with cable ties so nothing can rub or rattle.
5. Put the seat back down.

**Generation 1, 2 and 4 (8-pin)**

1. Remove the original connector from the differential and fit the long end of the harness onto the differential.
2. Route the long end, together with the original connector, back into the boot floor through the OEM grommet.
3. Plug the controller onto the harness, pair the harness with the original plug, and secure it all with cable ties.

Installation videos: [YouTube Short](https://youtube.com/shorts/iUkNh9NbyKY?si=IhgqLIi0WM8wXqe9) and [YouTube](https://youtu.be/Wu-u-Dz1444).

### Manual Wiring: 6-Pin Y-Branch (Generation 5)

> [!WARNING]
> This is more involved than the harness. Take your time, check every wire with a meter, and give us a shout if you need a hand.

Build a **Y-branch** between the two VW 6-pin connectors (car side `1J0-973-813`, Haldex side `1J0-973-713`), with a tail to the controller's MX23A plug:

1. **Pins 1, 2 and 3 pass straight through** from the car's connector to the Haldex connector (Term15, ground, Term30).
2. **Branch Term30 and ground to the controller:** car pin 3 (Term30) to **MX pin 1**; car pin 2 (ground) to **MX pin 2**. The controller has its own 1 A fuse on the board, so no inline fuse is needed.
3. **Chassis CAN goes to the controller:** car pin 5 (CAN Low) to **MX pin 3**, car pin 6 (CAN High) to **MX pin 4**.
4. **Haldex CAN comes back from the controller:** **MX pin 5** to Haldex pin 5 (CAN Low), **MX pin 6** to Haldex pin 6 (CAN High).
5. **Do not** join the CAN pins directly between the two VW connectors. Keep each CAN High / Low pair twisted, on both sides.

**Car side:** connector `VW 1J0-973-813`

| Pin | Signal | Goes to |
|---|---|---|
| 1 | Term15 (ignition) | Through to Haldex pin 1 |
| 2 | Ground | Through to Haldex pin 2, and branch to MX pin 2 |
| 3 | Term30 (permanent +12 V) | Through to Haldex pin 3, and branch to MX pin 1 |
| 4 | Not used | |
| 5 | Chassis CAN Low | MX pin 3 |
| 6 | Chassis CAN High | MX pin 4 |

**Haldex side:** connector `VW 1J0-973-713`

| Pin | Signal | Comes from |
|---|---|---|
| 1 | Term15 (ignition) | Car pin 1 |
| 2 | Ground | Car pin 2 |
| 3 | Term30 (permanent +12 V) | Car pin 3 |
| 4 | Not used | |
| 5 | Haldex CAN Low | MX pin 5 |
| 6 | Haldex CAN High | MX pin 6 |

![Generation 5 6-pin Y-branch: pins 1 to 3 pass through, Term30 and ground branch to MX pins 1 and 2, chassis CAN to MX 3 / 4, MX 5 / 6 back to the Haldex](../Images/openhaldex-harness-gen5-6pin.png)

### Manual Wiring: 8-Pin Y-Branch (Generation 1, 2 and 4)

> [!WARNING]
> As with the 6-pin version: take your time, check every wire with a meter, and give us a shout if you need a hand.

Build the Y-branch between the two VW 8-pin connectors (car side `1J0-973-714`, Haldex side `1J0-973-814`), with a tail to the controller's MX23A plug:

1. **Pins 1 to 5 pass straight through** from the car's connector to the Haldex connector (Term15, ground, brake light, handbrake, K-line).
2. **Power and ground to the controller:** car pin 1 (Term15) to **MX pin 1**; car pin 2 (ground) to **MX pin 2** (the board's own 1 A fuse covers it). The 8-pin connector has no permanent feed, so on Generation 1, 2 and 4 the controller runs with the ignition and Low Power Mode isn't needed. If you'd rather it stayed awake with the ignition off, feed MX pin 1 from a fused permanent +12 V instead, and take the ground from the same place.
3. **Chassis CAN goes to the controller:** car pin 7 (CAN Low) to **MX pin 3**, car pin 8 (CAN High) to **MX pin 4**.
4. **Haldex CAN comes back from the controller:** **MX pin 5** to Haldex pin 7 (CAN Low), **MX pin 6** to Haldex pin 8 (CAN High).
5. **Do not** join pins 7 and 8 directly between the two VW connectors. Keep each CAN High / Low pair twisted.

**Car side:** connector `VW 1J0-973-714`

| Pin | Signal | Goes to |
|---|---|---|
| 1 | Term15 (ignition) | Through to Haldex pin 1, and branch to MX pin 1 |
| 2 | Ground | Through to Haldex pin 2, and branch to MX pin 2 |
| 3 | Brake light | Through to Haldex pin 3 |
| 4 | Handbrake | Through to Haldex pin 4 |
| 5 | K-line | Through to Haldex pin 5 |
| 6 | Not used | |
| 7 | Chassis CAN Low | MX pin 3 |
| 8 | Chassis CAN High | MX pin 4 |

**Haldex side:** connector `VW 1J0-973-814`

| Pin | Signal | Comes from |
|---|---|---|
| 1 | Term15 (ignition) | Car pin 1 |
| 2 | Ground | Car pin 2 |
| 3 | Brake light | Car pin 3 |
| 4 | Handbrake | Car pin 4 |
| 5 | K-line | Car pin 5 |
| 6 | Not used | |
| 7 | Haldex CAN Low | MX pin 5 |
| 8 | Haldex CAN High | MX pin 6 |

![Generation 1, 2 and 4 8-pin Y-branch: pins 1 to 5 pass through, Term15 and ground branch to MX pins 1 and 2, chassis CAN (pins 7 / 8) to MX 3 / 4, MX 5 / 6 back to Haldex pins 7 / 8](../Images/openhaldex-harness-gen1-2-4-8pin.png)

To let the controller manage the brake and handbrake signals instead of passing them straight through, see [Optional Wiring](#optional-wiring).

### Optional Wiring

- **External mode button** (MX pin 7): a switch that puts **+12 V** on pin 7. Pick how it works under Settings → **Mode Options** → **Ext. Control**:
  - **Press: Advance Mode**: a momentary push button. Each press steps to the next mode.
  - **Hold: Force Mode**: forces the mode you pick for as long as pin 7 has +12 V. Use a momentary button to force it while held, or a **latching** (on / off) switch to keep it forced until you switch it off.
- **Brake / handbrake switches** (MX pins 8 and 10): only where the car doesn't send them on CAN. Each wants +12 V when the brake / handbrake is on.
- **Brake / handbrake outputs** (MX pins 9 and 11): to the Haldex's wired brake / handbrake inputs on Generation 1 (and brake on Generation 2) differentials.

## First Power-Up & Setup

### Connect to the Controller

<p align="center"><img src="../Images/ui-wifi.png" width="250" alt="Diagnostics: WiFi name and password cards"> <img src="../Images/ui-settings.png" width="250" alt="Settings: Haldex Generation and the Learn Haldex card with Fix Hunting"></p>

1. Turn the ignition on. The Mode LED lights in the colour of the current mode.
2. On your phone, go to **Settings → Wi-Fi** and join **OpenHaldex-C6** (open, no password). Don't use your phone's own hotspot: the controller is the access point.
3. Open **192.168.1.1** (or **openhaldex.local**) in the browser.
4. The phone will say the WiFi has no internet. That's expected: choose **Stay connected** if it asks.

The page has six tabs: **Dashboard**, **Basic**, **Expert**, **Settings**, **Diagnostics** and **OTA**. Settings save as you change them.

> [!TIP]
> Set a WiFi password on the **Diagnostics** tab (WiFi Password card, WPA2, 8 characters or more). You can rename the network there too. Forgotten it? **Long-press the Mode button**: the password is cleared and the network comes back open.

### Setup, Step by Step

1. **Settings → Haldex Generation:** pick your car's Haldex. Get this right first: everything else follows it.

   | Choose | For |
   |---|---|
   | Generation 1, 2 or 4 | VW / Audi / Seat / Skoda PQ cars |
   | Generation 5 (0CQ), (0CQ VAQ) or (0AY) | Gen5 units: MQB 0CQ, MQB 0CQ with the VAQ diff, or the 0AY unit |
   | Generation 4 - GM (Vauxhall / Opel) | Vauxhall / Opel Gen4 |
   | Volvo / SAAB entries | Early support, standalone only (except the Volvo P3): see the README |

   Choosing a Gen5 generation asks *Enable CAN sleep and set it up automatically?* Say **yes** (see [Low Power Mode](#low-power-mode)).

2. **Diagnostics → CAN Status:** start the engine. Both buses (Chassis and Haldex) should read healthy. If the chassis side is healthy but the Haldex isn't, the generation is usually wrong.
3. **Settings → Learn Haldex:** with the car **stationary** and the engine running, press **Learn Haldex**. It sweeps the lock from 0 to 100 % and records what your Haldex actually does, so that asking for 40 % gets you 40 %. It takes about a minute, and the card says when a learned table is active.

4. **Generation 5 only:** if the lock hunts up and down at part lock (the **554K** units do), turn on **Fix Hunting** on the Learn Haldex card and learn again.
5. **Dashboard:** pick a mode. The engagement gauge follows the request.

> [!WARNING]
> Updating to V11, and to 11.00.4, clears the learned table. **Run Learn Haldex again after a firmware update** that says so.

### Modes and the LED

| Mode | What it does | LED |
|---|---|---|
| Stock | OEM behaviour | Red |
| FWD | No lock | Green |
| 75:25 | 25 % lock | Cyan |
| 60:40 | 40 % lock | Magenta |
| 50:50 | 100 % lock | Blue |
| Expert | Your own speed / throttle lock map (Expert tab) | White |

Change modes from the Dashboard, the **Mode** button, an external button on MX pin 7, or (Settings → **Mode Options**) the hazard lights, the TC button or, on MQB, the car's drive mode select.

The **Basic** tab holds the limits that apply to every mode: disengage below or above a speed, a minimum throttle before any lock, and how quickly lock is released. When one of them is holding lock at 0 %, the Haldex Engagement card on the Dashboard says which one.

### Low Power Mode

On the Generation 5 6-pin connector the controller lives on permanent 12 V, so set this up before you leave the car. With it set up, it draws about **14 mA** asleep and **50 mA** awake.

- **Generation 5:** say yes to the automatic set-up when you pick the generation. The next time the car is parked with no phone connected, the controller turns on CAN Sleep, measures the parked bus for 15 minutes, sets the wake threshold and saves it. It does this once.
- **Generation 1, 2 and 4:** the 8-pin connector has no permanent feed, so the controller runs with the ignition and Low Power Mode isn't needed.
- **Any controller you've fed from a permanent supply yourself:** park and lock the car and wait 15 minutes, staying connected to the WiFi. Note the highest **Chassis fps** reading under Settings → **Controller Options**, set **LP Wake Threshold** a few hundred above it (the default is 1100), turn on **CAN Sleep** (and **CAN Sleep (Aggressive)** for the lowest draw), then disconnect from the WiFi.

With CAN Sleep on, the WiFi goes off 5 minutes after the car goes quiet and comes back when the car wakes. On the bench, turn on **Bench Mode** to keep it up. On an ignition feed, Low Power Mode saves little and is optional.

### DashCAN App (Bluetooth)

The controller also talks **Bluetooth LE** to the **DashCAN** phone app, so the everyday controls are on your phone without joining the OpenHaldex-C6 WiFi. The app can stay connected to a DashCAN interface at the same time. Setup (generation, Learn Haldex, Expert maps, frame editing, firmware updates) stays on the web page.

**Get the app:** **DashCAN: Lap Timer & ECU Dash**, free on the [App Store](https://apps.apple.com/us/app/dashcan-lap-timer-ecu-dash/id6476441441) (iOS / iPadOS 15.1 or later) and [Google Play](https://play.google.com/store/apps/details?id=com.ignitron_ts). OpenHaldex support is in app version **1.08.20** and later. DashCAN's own interfaces and help are at [dashcan.eu](https://www.dashcan.eu/). The phone needs Bluetooth on, and on Android the app needs the **Nearby devices** permission (Location on older Android).

<p align="center"><img src="../Images/ui-bluetooth.png" width="260" alt="Diagnostics: Bluetooth (DashCAN App) card with the enable switch, phone connected, pairing code and Forget Paired Phones"></p>

1. **Diagnostics → Bluetooth (DashCAN App):** check **Enable Bluetooth** is on (it is by default).
2. Open the DashCAN app. It finds the controller as **OpenHaldex-XXXX** and connects to the first one in range by itself, or pick it on the app's Bluetooth screen.
3. Live data needs no pairing. The first time you change something from the phone, it pairs:
   - the **first phone** pairs without a code (the phone may ask you to confirm);
   - every phone after that needs the **6-digit pairing code**, shown on the Bluetooth card and in the app on a phone that's already paired.
4. Pair your own phone straight away: until the first phone has paired, any phone in range could be that phone. If one you don't know got there first, press **Forget Paired Phones** (it removes every paired phone and makes a new code), and forget the device in your phone's Bluetooth settings too.

| In the app | What's there |
|---|---|
| **Live** | Mode buttons, controller on / off, lock target and actual, speed, throttle, rpm, boost, steering angle, CAN health and Haldex warnings |
| **Settings** | Force modes (TC off / hazards / external button), release lock on brake / handbrake, no-lock speed and throttle window, steering-angle lock scaling, gradual lock release, Live Diagnostics, LED brightness. Changes show up on the web page too, and the other way round |
| **Haldex diagnostics** | Oil / plate / module temperatures, supply voltage, pump current and duty. Needs **Enable Live Diagnostics** on |
| **Gauges** | AWD Lock, AWD Lock Target, Steering and the Haldex temperatures, for the app's dashboards and drive recordings |

Bluetooth follows the WiFi into Low Power Mode: it switches off when the car is parked and comes back when the car wakes. Firmware is never updated over Bluetooth.

### Back It Up

When it's set up, **Diagnostics → Backup & Restore → Export Config** saves your settings, Expert map and frame edits to a file on your phone (WiFi passwords are never in it). Import it after a reflash.

## Final Checks

- [ ] Controller plugged fully home on the harness / plug (latch clicked), and secured
- [ ] Harness or loom tied up, clear of the seat runners, exhaust and anything that moves
- [ ] Hand-wired: power and ground from the Haldex connector (or a fused feed with its ground alongside), CAN pairs twisted, no CAN pins joined straight through
- [ ] Correct **Haldex Generation** picked, both CAN buses healthy on the Diagnostics tab
- [ ] **Learn Haldex** run, and a learned table active
- [ ] No new warning lights on the dash; no red Haldex Warning card on the Dashboard
- [ ] On permanent 12 V (Generation 5): Low Power Mode set up (automatic set-up armed, or the wake threshold set)
- [ ] WiFi password set, and the config exported to your phone

## Firmware Updates

- **Over WiFi (OTA tab):** **Check for updates** installs straight from GitHub (put the controller on your home WiFi first in the **Home WiFi (Bridge Mode)** card, so the phone keeps its internet), or download `littlefs.bin` and `firmware.bin` from the newest `Releases/V…` folder on GitHub and use **Update from Files**: **Filesystem** first, then **Firmware**.
- **In the car,** an update is only allowed when it's safe: car stationary, both CAN buses healthy, the controller disabled or in Stock, and no Haldex temperature protection active. The **Update Safety** card on the OTA tab says why if not.
- **By USB:** a first install, or recovering from a failed update, is done from the [Forbes Automotive Firmware Updater](https://forbes-automotive.com/pages/module-software-updater) in Chrome or Edge with a data-capable USB-C cable.

Export your config first (Diagnostics → Backup & Restore): a reflash can wipe the settings. Run **Learn Haldex** again whenever the release notes say the learned table was cleared.

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| No **OpenHaldex-C6** WiFi network | Controller asleep (CAN Sleep), or renamed | Unlock the car or turn the ignition on; on the bench, turn on Bench Mode; look for your own network name |
| Phone keeps dropping the WiFi | Phone dislikes a network with no internet | Tap the warning and choose **Stay connected** |
| `openhaldex.local` won't open | Phone doesn't support `.local` names | Use **192.168.1.1** |
| Forgotten the WiFi password | | Long-press the **Mode** button |
| Chassis CAN healthy, Haldex CAN not | Wrong Haldex Generation; Haldex side not connected | Check the generation in Settings; check MX pins 5 / 6 to the Haldex side |
| Neither CAN bus healthy | No power, or CAN wired to the wrong pins | Check +12 V on MX pin 1 and ground on pin 2; check pins 3 to 6 against the tables |
| Lock stays at 0 % | A limit on the **Basic** tab is holding it | The Haldex Engagement card states the limit: change it, or set it to 0 |
| Lock isn't what you asked for | No learned table (or it was cleared by an update) | Run **Learn Haldex** again |
| Lock hunts at part lock (Gen5) | 554K unit | Turn on **Fix Hunting**, then learn again |
| Haldex runs stock in every mode | Analyzer Mode left on | Turn Analyzer Mode off |
| Red **Haldex Warning** card | The Haldex itself is reporting a fault, limp or over-temperature | Let it cool; read the fault codes on the Diagnostics tab |
| VCDS / ODIS won't connect to the Haldex | Live Diagnostics using the diagnostic channel | Turn off **Enable Live Diagnostics** in Settings |
| Odd dash warnings | A changed CAN frame the car doesn't like | Try with Live Diagnostics off; then use Frame Editing or Long Learn to find the frame |
| Battery goes flat | Low Power Mode not set up, or a phone left connected | Set up [Low Power Mode](#low-power-mode); disconnect from the WiFi when you leave |
| Controller not found for a USB flash | Charge-only cable | Try another USB-C cable, then another port |

## Specifications

| Item | Value |
|---|---|
| Supply | 12 V nominal: permanent (Term30) on the Generation 5 6-pin, ignition (Term15) on the Generation 1, 2 and 4 8-pin; 1 A fuse on the board |
| Current | About 14 mA asleep, about 50 mA awake (with Low Power Mode set up) |
| CAN | Two buses (chassis and Haldex), 500 kbit/s (250 kbit/s for the Volvo P2 pre-facelift) |
| Inputs | External mode button, brake switch, handbrake switch: +12 V active |
| Outputs | Two high-side drivers (brake / handbrake out), PWM capable |
| Controller | ESP32-C6 (WiFi and Bluetooth LE) |
| Connector | JAE MX23A 12-way header on the board (MX23A12NF); USB-C |
| Enclosure | V3 shell and base, 4 × M3 × 10 button-head screws into heat-set inserts |
| Setup | WiFi access point **OpenHaldex-C6**, 192.168.1.1 / openhaldex.local; DashCAN app over Bluetooth |
| Supported | Haldex Generation 1, 2, 4 and 5 (VW / Audi / Seat / Skoda), GM, Ford (ongoing); Volvo and SAAB early support |

## Support

<!-- shared:support -->
- **Firmware updates:** over WiFi from the module's **OTA** tab, or by USB from the [Forbes Automotive Firmware Updater](https://forbes-automotive.com/pages/module-software-updater) (Chrome or Edge on a computer).
- **Source code, releases and issues:** [Forbes-Automotive/OpenHaldex-C6 on GitHub](https://github.com/Forbes-Automotive/OpenHaldex-C6)
- **Shop and contact:** [forbes-automotive.com](https://forbes-automotive.com)

When asking for help, include the firmware version (shown in the web interface header), your car, and a photo of the wiring at the module.
<!-- /shared:support -->

## Disclaimer

<!-- shared:disclaimer -->
Forbes Automotive is not responsible for any damage or loss to your vehicle or its contents during or after fitting the OpenHaldex-C6. By using the product you confirm that you have read and understood this disclaimer and release Forbes Automotive from liability for any such damage or loss.

**Drivetrain.** The OpenHaldex-C6 changes how the Haldex coupling locks. Use it off-road or on a closed course only. It may behave unpredictably and could increase drivetrain wear. Forbes Automotive is not responsible for damage resulting from the use of this device or its software.

**Limitation of liability.** In no event shall Forbes Automotive be liable for any direct, indirect, incidental, consequential, special or punitive damages arising out of or in connection with the installation or use of the OpenHaldex-C6, whether in contract, tort, strict liability or any other legal theory.

**Off-road use.** This product is intended for off-road and motorsport use only. It is your responsibility to check that your vehicle remains legal and roadworthy where you drive it.

**Warranty.** Forbes Automotive makes no warranties, express or implied, about the product, including any warranties of merchantability or fitness for a particular purpose. Your statutory rights are not affected.

**Open source.** The firmware and web interface are open source. If you change them, you take responsibility for what your changed version does.
<!-- /shared:disclaimer -->
