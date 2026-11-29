# Spherical Robot Prototype: Complete Design Documentation

**Version documented:** chain-and-plate drive, lead-screw ballast steering, headset cameras
**Date:** 29 November 2026
**Interactive model:** https://claude.ai/artifact/WvJpZ9e6S78CENgBEwMqtp (component breakdown page)

> **Read this first.** Everything marked **[Your input]** came from you. Everything marked **[Assumed]** is my choice or estimate and must be checked before building. Nothing in this document has been built or tested. The 3D page could not be run or screenshotted in my working environment, so the figures here are 2D drawings generated from the same dimension numbers the page uses. The `.html` file you mentioned did not arrive in the chat (only images came through), so this version was built from your sketch, your photo and the earlier models in this conversation.

---

## Contents

1. [Concept in one paragraph](#1-concept-in-one-paragraph)
2. [Requirements and where each number came from](#2-requirements-and-where-each-number-came-from)
3. [Coordinate system and units](#3-coordinate-system-and-units)
4. [Overall dimensions and competition envelope](#4-overall-dimensions-and-competition-envelope)
5. [Reference images you supplied](#5-reference-images-you-supplied)
6. [Technical drawings](#6-technical-drawings)
7. [Component list with measurements](#7-component-list-with-measurements)
8. [Drive logic and numbers](#8-drive-logic-and-numbers)
9. [Steering logic and numbers](#9-steering-logic-and-numbers)
10. [Cameras and headset](#10-cameras-and-headset)
11. [Mass budget (estimate)](#11-mass-budget-estimate)
12. [Proposed assembly and disassembly](#12-proposed-assembly-and-disassembly)
13. [Problems found and open decisions](#13-problems-found-and-open-decisions)
14. [Design history](#14-design-history)
15. [How to use the interactive page](#15-how-to-use-the-interactive-page)
16. [Research references](#16-research-references)
17. [Appendix: model constants](#17-appendix-model-constants)

---

## 1. Concept in one paragraph

A 2.2 ft (26.4 in) hollow sphere rolls on the ground. Inside, two round metal plates, 15 in apart, are bolted to the shell and turn with it on bearings around a fixed centre rod. A big sprocket on each plate is driven by chain from two motors, so four motors in total, two on each side. The motors, battery, electronics and a sliding ballast are all mounted on a frame that hangs from the rod like a pendulum and does not spin. The motors push the plates, the plates turn the shell, and the hanging frame swings forward slightly until gravity balances the motor reaction. A lead-screw motor slides a heavy ballast block left and right along the axle direction. That shifts the centre of gravity sideways, the sphere leans, and because it is rolling it steers. Two webcams sit outside the shell on a fixed "headset" (ear caps on the rod ends, a band over the top, and a boom arch), one 45° ahead of the top and one 45° behind it.

```mermaid
flowchart LR
    B[Battery] --> M[4 drive motors<br/>300 rpm, 10 kg·cm each]
    M -->|chain, 7:1| S[2 big sprockets on plates]
    S --> P[2 metal plates, 15 in apart]
    P --> SH[Shell, 2.2 ft]
    SH --> G[Rolls on ground]
    B --> BM[Ballast motor + lead screw]
    BM --> BL[Ballast block slides along the axle]
    BL --> CG[Centre of gravity shifts sideways]
    CG --> L[Sphere leans]
    L --> T[Rolling sphere turns]
    B --> C[Front and back cameras]
```

---

## 2. Requirements and where each number came from

| Item | Value | Source |
|---|---|---|
| Sphere diameter | 2.2 ft = 26.4 in = 671 mm | **[Your input]** |
| Plate spacing | 15 in (381 mm), so 7.5 in (190.5 mm) each side of centre | **[Your input]** |
| Number of motors | 4, two on each side | **[Your input]** |
| Motor speed | 300 rpm | **[Your input]** |
| Motor torque | 10 kg·cm (0.981 N·m) | **[Your input]** |
| Drive method | Motors, chain, gears (sprockets) on the plates, plates bolted to shell. No ring gear on the shell | **[Your input]** (sketch) |
| Steering | Ballast block moved left and right by motor, as in the blue block in your photo | **[Your input]** (photo) |
| Cameras | Two Zebronics-style webcams, one front, one back, outside the sphere, about 45° from the top | **[Your input]** |
| External height limit | 0.5 ft (6 in) | **[Your input]**, but see the interpretation note in section 4 |
| Sprocket teeth (70 and 10), half-inch pitch chain, 7:1 ratio | | **[Assumed]** |
| Plate diameter 20 in, thickness 0.3 in | | **[Assumed]** |
| Ballast 5 kg, battery 6 kg, all other masses | | **[Assumed]** (section 11) |
| Headset and camera sizes | | **[Assumed]**, camera style from your photo |

---

## 3. Coordinate system and units

* **Origin:** centre of the sphere.
* **x:** travel direction (forward is +x).
* **y:** up.
* **z:** along the axle, from one side of the robot to the other.
* Units are **inches** in the model (the sphere radius R = 13.2 in = 335.3 mm). Millimetres are given beside them here. 1 in = 25.4 mm.
* The floor is at y = −13.2 in.

---

## 4. Overall dimensions and competition envelope

| Dimension | Inches | Millimetres |
|---|---|---|
| Shell diameter | 26.4 | 671 |
| Length, front to back (shell; cameras fit inside this silhouette) | 26.4 | 671 |
| Width across the ear caps | 32.6 | 829 |
| Height, floor to top of headset band | 28.65 | 728 |
| Highest point above the top of the shell | +2.25 | +57 |
| Farthest any part sticks out beyond the shell (camera corner) | +4.4 | +112 |
| Ear caps beyond the shell (axially) | +3.1 | +79 |
| Limit you gave | 6.0 | 152 |

> **Interpretation note.** The sphere alone is already 26.4 in tall, so a limit of 0.5 ft cannot be the total height. I read it as "nothing may stick out more than 6 in beyond the shell". With that reading the design passes: the worst case is +4.4 in. **If the rule actually means something else (for example total height above the floor, or a maximum for the headset alone), please confirm it, because the design would need to change.**

The page computes the two reach figures directly from the model geometry and shows them in the readout. The numbers above come from the same geometry worked by hand.

---

## 5. Reference images you supplied

**Photo: lead screw, ballast and plate gears.** This is the arrangement the ballast steering copies: a threaded rod across the axle direction, a blue block sliding on it, large gears on the sides, and motors at the bottom.

![Reference photo of a spherical robot interior with lead screw and blue ballast](images/ref_photo_leadscrew_ballast.png)

**Your sketch: metal plates, gears, chain, motors.** This is the drive layout used: a plate on each side, a gear on the centre rod, a chain down to motors at the bottom.

![Hand sketch of metal plates, gears, chain and motors inside a sphere](images/ref_sketch_plates_chain.png)

**Camera style.** The camera pods in the model copy this shape: a black box with a chrome lens ring and four red LEDs.

![Zebronics webcam with red LED ring](images/ref_camera_zebronics.jpg)

---

## 6. Technical drawings

These are generated from the model numbers. They are not screenshots of the 3D page.

### Figure 1: side view, looking along the axle

Shows the shell, the 20 in plate (dashed), the 70-tooth sprocket, the two motors and chains, the frame outline, ballast, battery, headset band, boom arch and both cameras. The red dashed circle is the 6 in reach limit.

![Side view](images/fig1_side_view.png)

### Figure 2: front or back view

Shows the 15 in plate spacing, the 31.6 in rod through the shell poles, ear caps, headband, motors, frame, lead screw and ballast (solid at centre, dashed at the ±3.5 in end positions).

![Front view](images/fig2_front_view.png)

### Figure 3: top view

![Top view](images/fig3_top_view.png)

### Figure 4: chain drive on one side

![Chain drive](images/fig4_chain_drive.png)

### Figure 5: headset and camera geometry

![Headset and camera geometry](images/fig5_headset_cameras.png)

### Figure 6: how the ballast leans the sphere

![Ballast steering](images/fig6_ballast_steering.png)

---

## 7. Component list with measurements

All positions are the centre unless stated. "Turns" means it rotates with the shell.

### 7.1 Parts that turn with the shell

| # | Part | Qty | Size (in) | Size (mm) | Position | Notes |
|---|---|---|---|---|---|---|
| 1 | Shell | 1 | Ø26.4 sphere | Ø671 | centre | [Assumed] polycarbonate or ABS, about 3 kg |
| 2 | Metal plates | 2 | Ø20 × 0.3 thick | Ø508 × 7.6 | z = ±7.5 | Bolted to shell through a flange ring. [Assumed] aluminium |
| 2a | Flange ring on each plate | 2 | ring radius 10.6, tube Ø0.6 | Ø538 ring | z = ±7.5 | Shell clamps to this. Shell inner radius at z = 7.5 is 10.86 in, so the plate fits |
| 2b | Plate bolts | 24 per plate | Ø0.36 × 0.6 | Ø9 × 15 | on radius 9.6 in | Bolt circle Ø19.2 in |
| 5a | Big sprockets | 2 | 70 teeth, pitch Ø11.14, 1.2 wide | Ø283, 30 wide | z = ±6.0 to ±7.2 | Fixed to the plate. Drawn solid; real ones would be thin |

### 7.2 Parts that stay still (hang from the rod)

| # | Part | Qty | Size (in) | Size (mm) | Position | Notes |
|---|---|---|---|---|---|---|
| 3 | Plate bearings | 2 | Ø2.8 × 0.8 wide | Ø71 × 20 | z = ±7.5 | Plates turn on these |
| 3 | Pole bearings | 2 | Ø3.4 × 1.0 wide | Ø86 × 25 | z = ±13.2 | Let the rod pass out through the shell poles |
| 4 | Centre rod | 1 | Ø1.2 × 31.6 long | Ø30.5 × 803 | z = −15.8 to +15.8 | Fixed. Should be hollow to pass wires. About 2 kg hollow steel |
| 5b | Motor sprockets | 4 | 10 teeth, pitch Ø1.62, 0.5 wide | Ø41 × 13 | x = ±3.2, y = −7.5 | z = ±6.05 and ±6.75 |
| 6 | Chains | 4 | ½ in pitch, about 39 in long, about 78 links | 12.7 mm pitch, about 1.0 m | z = ±6.05 and ±6.75 | Centre distance 8.15 in (207 mm). Needs a tensioner (not drawn) |
| 7 | Drive motors | 4 | Ø2.2 × 4.5 long, shaft Ø0.5 | Ø56 × 114 | x = ±3.2, y = −7.5, z = ±0.5 to ±5.0 | Two per side. Shaft reaches z = ±6.5 |
| 8 | Frame uprights | 2 | 0.4 thick trapezoid: (−4.5,−9.2), (4.5,−9.2), (4.5,−5), (1,0.9), (−1,0.9), (−4.5,−5) | 10 thick | z = ±5.4 | Hang from the rod at the top |
| 8 | Frame base plate | 1 | 10 × 14.6 × 0.4 | 254 × 371 × 10 | y = −9.2 | Top at −9.0 |
| 9 | Lead screw | 1 | Ø0.6 × 10.8 | Ø15 × 274 | y = −6.6, along z | |
| 9 | Guide rails | 2 | Ø0.3 × 10.4 | Ø7.6 × 264 | x = ±1.25, y = −6.6 | |
| 9 | Ballast motor | 1 | Ø1.8 × 1.5 | Ø46 × 38 | z = 5.45 to 6.95, y = −6.6 | Sits between the frame upright and the plate |
| 10 | Ballast block | 1 | 3.4 × 2.6 × 2.4 | 86 × 66 × 61 | y = −6.6, z = −3.5 to +3.5 | [Assumed] 5 kg. See problem 3 in section 13 |
| 11 | Battery | 1 | 3.8 × 1.2 × 7.0 | 97 × 30 × 178 | y = −8.4 | [Assumed] 6 kg. See problem 4 |
| 11 | Electronics boards | 2 | 3.0 × 0.5 × 2.0 | 76 × 13 × 51 | y = −8.1, z = ±4.3 | |

### 7.3 Headset and cameras (outside the shell, fixed to the rod)

| # | Part | Qty | Size (in) | Size (mm) | Position | Notes |
|---|---|---|---|---|---|---|
| 12 | Ear caps | 2 | Ø6.0 × 1.4 thick, red trim ring Ø4.8 | Ø152 × 36 | z = ±15.6 (faces at 14.9 and 16.3) | Fit over the rod ends |
| 12 | Headband | 1 | Half ring, centreline radius 15.0 (Ø30), tube Ø0.9 | R381, tube Ø23 | in the y–z plane, over the top | 1.8 in clear of the shell. Crest top at y = 15.45 |
| 12 | Boom arch | 1 | Radius 14.2, tube Ø0.6, 90° arc from 45° ahead to 45° behind the top | R361, tube Ø15, arc length 567 | in the x–y plane | Meets the band through a hub Ø1.4 × 1.4 at y = 14.6 |
| 13 | Cameras | 2 | 2.2 deep × 2.6 high × 2.8 wide | 56 × 66 × 71 | (±11.2, 11.2, 0), which is (±284, 284, 0) mm | Lens ring Ø1.2, glass Ø0.8, LED ring Ø1.9, four LEDs |

---

## 8. Drive logic and numbers

### 8.1 Power path

1. A motor turns its 10-tooth sprocket (pitch Ø1.62 in).
2. A chain carries that to the 70-tooth sprocket (pitch Ø11.14 in) on the plate.
3. Reduction = 70 / 10 = **7 : 1**.
4. The plate is bolted to the shell, so the shell turns at the plate speed.
5. The motor body is bolted to the hanging frame. The reaction torque pushes the frame forward, so the frame swings up and forward until gravity on the frame balances the motor torque. That swing is what lets the sphere accelerate.

All four motors get the same command. Each plate has its own motor pair, but both plates are bolted to one rigid shell, so they must turn together.

### 8.2 Speed (calculated)

| Quantity | Value |
|---|---|
| Motor no-load speed | 300 rpm = 31.4 rad/s |
| Shell no-load speed (÷ 7) | 42.9 rpm = 4.49 rad/s |
| Ground speed, no load (× R = 0.3353 m) | 1.51 m/s = 5.4 km/h = 3.4 mph |

### 8.3 Torque (calculated)

| Quantity | Value |
|---|---|
| Motor stall torque (each) | 10 kg·cm = 0.981 N·m |
| At the plate, per motor (× 7) | 6.87 N·m |
| All four, ideal | 27.5 N·m |
| All four, with 90% chain efficiency [Assumed] | 24.7 N·m |
| Equivalent push at the ground (24.7 ÷ 0.3353 m) | about 74 N |
| Chain tension at stall, per chain (0.981 N·m ÷ 0.0206 m) | about 48 N, far below the strength of a ½ in pitch chain |

I treat 300 rpm as the no-load speed and 10 kg·cm as the stall torque of each motor at its output shaft, with torque falling in a straight line as speed rises (a normal DC motor model).

### 8.4 What limits real performance

The pendulum can only push as hard as gravity on the hanging parts allows. The most torque the frame can supply is its weight times the depth of its centre of gravity:

* Using my mass estimate (section 11): about **34 N·m** at 90° of swing.
* At full motor stall (24.7 N·m) the frame swings to about **46°**.
* At steady cruise the sphere only needs to beat rolling resistance. With an assumed rolling coefficient of 0.02 and 41.7 kg, that is about 2.7 N·m, so the frame sits at about **4.6°**, each motor works at about 1.1 kg·cm, and the speed drops about 11% to roughly **1.34 m/s (4.8 km/h)**.

These are first estimates. The earlier physics model in this conversation (20 kg robot, different gearing) is not the same machine as this version.

---

## 9. Steering logic and numbers

### 9.1 How it works

```mermaid
flowchart TD
    A[Steering command: ballast position s, from −3.5 to +3.5 in] --> B[Ballast motor turns lead screw]
    B --> C[Ballast block slides to s]
    C --> D[Centre of gravity moves sideways by Δ = m_ballast × s / M_total]
    D --> E[Sphere leans by φ = atan of Δ divided by CoG depth ℓ]
    E --> F[Turn rate = v × tan φ / R]
    F --> G[Robot curves toward the lean side]
```

### 9.2 Numbers

| Quantity | Model page (20 kg, ℓ = 6 in) | My mass estimate (41.7 kg, ℓ = 3.3 in) |
|---|---|---|
| Ballast | 5 kg | 5 kg |
| CoG sideways shift per inch of ballast travel | 0.25 in (6.35 mm) | 0.12 in (3.0 mm) |
| Shift at full travel (3.5 in) | 0.875 in (22 mm) | 0.42 in (11 mm) |
| Lean at full travel | 8.3° | 7.3° |
| Turning radius at full lean, R ÷ tan φ | 2.3 m (7.5 ft) | 2.6 m (8.6 ft) |
| Turn rate at 1.34 m/s | | about 29°/s |

The lean angle stays between 7° and 8° either way because heavier robots have a deeper-hanging mass and both change together. The turn rule is the one from the Ren et al. paper you uploaded: yaw rate = v × tan(φ) / r. Note that the turn radius does not depend on speed.

### 9.3 Limit of this steering

With ballast steering alone the **tightest turn is about 2.3 to 2.6 m radius**, and the robot must be moving forward to turn at all. It cannot spin on the spot. If the competition track needs tight turns, the options are a vertical-axis direction wheel (the earlier design had one, this version does not), a longer ballast travel with a heavier ballast, or an extra steering method. See section 13.

---

## 10. Cameras and headset

### 10.1 Layout

* The rod passes out of the shell through a bearing at each pole.
* An ear cap sits over each rod end.
* A headband (half ring, radius 15 in) arcs over the top from ear cap to ear cap. It lies in the y–z plane, like a headphone band.
* A boom arch (radius 14.2 in, 90° span) sits across the band at the top and runs 45° forward and 45° back. It carries the two cameras.
* Everything on the headset is fixed to the rod. The shell spins underneath it on the pole bearings.

### 10.2 Camera placement

| Item | Value |
|---|---|
| Front camera centre | 11.2 in ahead of the centre, 11.2 in above it (284 mm, 284 mm) |
| Back camera centre | 11.2 in behind the centre, 11.2 in above it |
| Angle from vertical | 45° |
| Distance from the sphere centre | 15.84 in (402 mm) |
| Height above the floor | 24.4 in (620 mm) |
| Viewing direction | Outward, 8.6° below horizontal (the camera is pitched down 0.15 rad) |
| Camera size | 2.2 × 2.6 × 2.8 in |

The cameras are above the curve of the shell at that angle, so the forward view is not blocked by the sphere.

### 10.3 Things to know

* The headset hangs from the rod, and the rod hangs on the frame, so **the cameras tilt whenever the pendulum swings**. The picture will pitch by the frame angle (about 5° at cruise, up to about 46° at stall in my estimate). The research paper you uploaded used electronic image stabilisation for the same reason.
* The cameras sit outside the shell, so they are exposed to knocks. Competition rules on protection may matter.

---

## 11. Mass budget (estimate)

My rough estimates for aluminium plates and drawn sizes. **Please weigh real parts and replace these.**

| Part | kg |
|---|---|
| Shell | 3.0 |
| Plates, 2 × Ø20 × 0.3 in aluminium (4.2 kg each) | 8.3 |
| Big sprockets (made thin) | 2.0 |
| Motor sprockets | 0.2 |
| Chains | 2.2 |
| Centre rod, hollow steel | 2.0 |
| Bearings | 0.6 |
| Motors (4 × 1.0) | 4.0 |
| Frame (uprights and base) | 4.5 |
| Lead screw, rails, ballast motor | 1.0 |
| Ballast | 5.0 |
| Battery | 6.0 |
| Electronics | 1.0 |
| Headset | 1.5 |
| Cameras | 0.4 |
| **Total** | **about 41.7** |

* **Turning with the shell:** about 15.7 kg (38%).
* **Hanging, not turning:** about 26 kg (the headset is above the centre and pulls the effective hanging weight slightly up).
* **Centre of gravity below the sphere centre:** about 3.3 in (84 mm).
* **If the plates were steel instead of aluminium** they would weigh about 24 kg together, adding roughly 16 kg.

The page's lean readout assumes 20 kg total and a 6 in deep centre of gravity. As section 9.2 shows, the lean figure comes out about the same either way, but the speed and torque limits in section 8 depend strongly on the real mass.

---

## 12. Proposed assembly and disassembly

> **Proposed only. This is not modelled in 3D.** The earlier assembly page showed a different design (ring-gear drive) and does not apply to this one.

The plates act as bulkheads. The shell is made in three pieces that bolt to the plate flange rings:

1. **Middle band** between the plates, from z = −7.5 to +7.5 in.
2. **Two end domes**, one beyond each plate, each with a pole bearing around the rod.

Why this works: at the plate position the shell opening is 10.86 in radius, the flange ring is 10.6 in radius, so the band slides over a plate without catching.

**Assembly order**

1. Build the **core** on the rod: frame, four motors, battery, electronics, lead screw, ballast. Test the motors and the ballast slide on the bench.
2. Slide the two **plates** onto their bearings on the rod. Fit the big sprockets, motor sprockets and chains. Tension the chains.
3. Slide the **middle band** over the core, from one end of the rod, and bolt it to both plate flange rings.
4. Fit the **two end domes** (with pole bearings) and bolt them to the plate flange rings.
5. Fit the **headset**: ear caps on the rod ends, headband, boom arch, then cameras. Plug the camera cables into the pigtails coming out of the hollow rod.
6. Switch on, check both cameras, spin-test.

**Disassembly** is the reverse. Removing an end dome gives access to the chains and sprockets without opening the rest.

---

## 13. Problems found and open decisions

| # | Issue | Why it matters | Suggested next step |
|---|---|---|---|
| 1 | **Rule wording** | The 0.5 ft limit cannot be total height (the sphere is 26.4 in). I assumed "protrusion beyond the shell". | Confirm the exact rule |
| 2 | **Plates are heavy** | Ø20 in aluminium plates are about 8 kg together, steel about 24 kg. They also turn with the shell, so they must be accelerated each time the sphere speeds up. | Use lightened plates (holes, spokes) or a smaller diameter. Re-run the speed and torque estimates |
| 3 | **Ballast too small for 5 kg** | The drawn block (3.4 × 2.6 × 2.4 in, 348 cm³) holds only about 2.7 kg of steel or 3.9 kg of lead. | Make the block about 3.1 in longer in lead, or accept less ballast. Re-check steering |
| 4 | **Battery too small for 6 kg** | The drawn battery is 0.52 L, which holds roughly 1 to 1.5 kg of cells. | Either enlarge the battery space or lower the assumed battery mass |
| 5 | **No tight turns** | Ballast steering gives a turn radius of about 2.3 to 2.6 m and works only while moving. | Decide whether the track needs a direction wheel or another method |
| 6 | **Chain tension** | Chains run inside a closed sphere and the frame swings, so the chain length changes slightly | Add a spring tensioner per chain, and plan for lubrication |
| 7 | **Camera tilt** | Cameras move with the pendulum swing | Add image stabilisation, or mount cameras on a levelling arm |
| 8 | **Real masses unknown** | All speed, torque and lean numbers depend on them | Weigh parts and update section 11 |
| 9 | **Ballast speed** | I have not chosen the lead screw pitch, so the ballast speed is unknown | Choose a pitch and motor, then compute how fast it can lean the sphere |
| 10 | **Pole sealing** | The rod passes through the shell at the poles. If the competition has water or dust, those need sealing | Add lip seals to the pole bearings |
| 11 | **Assembly not modelled** | Section 12 is a plan only | Build it in the 3D page if you want it checked |

---

## 14. Design history

| Version | Drive | Steering | Notes |
|---|---|---|---|
| Rotunbot reference (from papers) | One pendulum drive | Pendulum swing and momentum wheel | Starting point |
| Hub-motor model | Shell as rotor, fixed axle | Roll angle | First model with fixed side parts |
| Ring-gear model | Ring gears inside the tyre band, pinions on four motors | Roll plus a direction wheel | Physics added (300 rpm, 10 kg·cm, 2.2 ft) |
| Assembly view | Same | Same | Split wheel plan (older design) |
| **Current** | **Chain from four motors to sprockets on two plates, no ring gear** | **Lead-screw ballast** | **Matches your photo and sketch. Headset cameras added. The direction wheel was dropped** |

---

## 15. How to use the interactive page

Open: https://claude.ai/artifact/WvJpZ9e6S78CENgBEwMqtp

| Control | What it does |
|---|---|
| Part chips (bottom) | Pick a part to isolate it. Everything else fades. Shows its role, quantity and notes |
| All parts | Back to the whole assembly |
| 3D, Front, Side, Top | Camera presets. Front looks along the travel direction, Side looks along the axle |
| Section menu | Cuts the sphere in half. **Front section** shows the plates, rod, ballast and frame. **Side section** shows the sprocket, chains and motors |
| Research | Shows the reference list |
| Explode | Pulls the parts apart |
| Ballast | Slides the ballast ±3.5 in. The red dot (centre of gravity) moves and the sphere leans. The readout shows the shift and lean |
| Zoom | Moves the camera in and out |
| Drive spin | Turns the shell, plates and sprockets to show what moves and what stays still |
| Drag in the 3D area | Orbit around the model |

The readout in the top right shows shell speed, which parts are still, the ballast position, the centre-of-gravity shift, the lean, and the headset reach beyond the shell against the 6 in limit.

Older pages, which show **earlier designs** and are kept only for history:

* Reference model: https://claude.ai/artifact/HvJo4cq3TQPZJuit3DHoHf
* Assembly view (ring-gear design): https://claude.ai/artifact/CGJe2xvtB4tJHd24qdwYVe

---

## 16. Research references

These support the idea (central axle, ballast or slider along the axle, pendulum hanging below). They do **not** support my specific numbers.

| Source | What it supports |
|---|---|
| [US patent 4,501,569, Spherical vehicle control system](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4501569) | Axle across the shell, frame hung on the axle, motor with gear or belt drive, a mass moved along the axle to shift the centre of gravity. Closest match to your sketch |
| [Moazami et al., Norma, a slider and pendulum-driven spherical robot (arXiv 1908.02243)](https://arxiv.org/abs/1908.02243v2) | A slider moving along the shaft shifts the centre of gravity sideways, and a pendulum on the same shaft rolls the ball |
| [Spherical Rolling Robots: Design, Modeling, and Control, a systematic review (arXiv 2310.02240)](https://arxiv.org/pdf/2310.02240) | Pendulum designs, main axle through the centre, low battery. Rolling torque is limited by shell size and pendulum mass |
| [US 2018/0043952, spherical mobile robot with shifting weight steering](https://patents.justia.com/patent/20180043952) | A ballast weight and ballast motor move the centre of mass to induce a turn |
| [Zhang et al., RotunBot (arXiv 2511.01288)](https://arxiv.org/pdf/2511.01288v1) | The original pendulum-driven design family |
| [MonoRollBot (arXiv 2411.04264)](https://arxiv.org/html/2411.04264v3) | A lead screw moving an internal mass |
| Ren et al., IET Cyber-Systems and Robotics 2023, DOI 10.1049/csy2.12099 (the paper you uploaded) | The turn rule yaw rate = v tan φ / r, and electronic image stabilisation for shell cameras |

---

## 17. Appendix: model constants

These are the numbers inside the 3D page. All lengths in inches.

| Constant | Value |
|---|---|
| Shell radius R | 13.2 |
| Plate z | ±7.5 |
| Plate radius | 10 |
| Plate thickness | 0.3 |
| Flange ring radius | 10.6 |
| Rod radius, length | 0.6, 31.6 |
| Pole bearing z | ±13.2 |
| Big sprocket: teeth, pitch radius, width, z | 70, 5.57, 1.2, ±6.6 |
| Motor sprocket: teeth, pitch radius, width | 10, 0.81, 0.5 |
| Motor positions | x = ±3.2, y = −7.5 |
| Motor body radius, length | 1.1, 4.5 |
| Frame upright z | ±5.4, 0.4 thick |
| Base plate | 10 × 0.4 × 14.6 at y = −9.2 |
| Lead screw y, length | −6.6, 10.8 |
| Ballast block | 3.4 × 2.6 × 2.4, travel ±3.5 |
| Battery | 3.8 × 1.2 × 7.0 at y = −8.4 |
| Headband centreline radius, tube radius | 15.0, 0.45 |
| Boom radius, tube radius | 14.2, 0.3 |
| Ear cap radius, thickness, z | 3.0, 1.4, ±15.6 |
| Camera position | (±11.2, 11.2, 0) |
| Camera size | 2.2 × 2.6 × 2.8 |
| Camera pitch | −0.15 rad (−8.6°) |
| Spin speed shown | 4.49 rad/s (43 rpm) |
| Lean estimate | CoG shift = 0.25 × ballast position, lean = atan(shift ÷ 152 mm) |
