# AI Glider | Board 1 Rev A electrical design review

**Decision · Hold the order as written. Hold flight testing.** Once the outline and connector decisions below are closed, I would order a small, instrumented bench batch. I would keep the propulsion system disconnected until the motor recovery policy is corrected and the physical output has been measured.

[Zwaliebaba/AI-glider · main · cc484c9c26342646e377e53c354c8baa7b9c397b](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b) · Stage 1 manual flight in the bought glider. The single-cell 80 cm aircraft and autopilot are later configurations. This is a read-only engineering assessment by a lead AI reviewer, six specialist agents and an independent challenge agent. No hardware was energized, no vendor was contacted and no flight approval is implied.

## What changes the decision

1. **Correct the drawing used to quote the board.** The [order note](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor/README.md#L42) calls for 46 × 36 mm. Both the PCB and the fabrication outline are **48 × 36 mm**. Confirm fit, including mated cables. Never crop or rescale the artwork.
2. **Resolve the J10 connector footprint.** The PCB provides 2.40 mm long pads where Samtec recommends 2.79 mm. Get the assembler's explicit acceptance for the specified connector or change the footprint and move nearby vias. The deviation is real. Solder joint failure is unproven.
3. **Prevent stale data from restoring thrust.** In the default configuration, the host logic resumed a 1700 µs command after fallback without a new arm action. A zero-quality indication followed by repeated valid-looking channels was enough. The specific receiver and ESC remain unknown. Preserve rapid recovery of steering while requiring fresh evidence of control and deliberate re-arming for stage 1 after confirmed loss.
4. **Prove the supply and output path together.** The motor controller's 5 V regulator (BEC) feeds the receiver, servos and U3. D1/C2 help only the processor supply. U3 is always enabled and below 4.5 V its outputs are outside TI's guaranteed operating conditions. A live processor cannot ensure a valid pulse at J1. The repository acknowledges the shared power dependency.

**Confidence is high** for file agreement, electrical connectivity, dimensions and the observed software outputs. Component margins depend on the stated assumptions. Real startup waveforms, receiver behavior, worst-case current, assembly yield and physical motor response remain unknown. No existing evidence compels a complete redesign.

## Release decisions

| Activity | Decision today | Evidence required to proceed |
|---|---|---|
| Order prototype PCB | **NO-GO as specified** | Resolve 48 mm fit, edge process, J10 land pattern and any planned pin-bias changes. Freeze an identified fabrication package. A small bench batch is reasonable after these decisions. |
| Assemble prototype | **NO-GO** | Approve exact parts and assembly preview, header process and J10. Inspect the first unit before releasing more. |
| Initial power-up | **INSUFFICIENT EVIDENCE** | No inspected unit. After unpowered checks, permit a 5 V, 100 mA limited ramp of the board alone with all loads removed. |
| Connect receiver | **INSUFFICIENT EVIDENCE** | Choose exact model and settings, verify pinout and logic levels, pass boot tests and record RF-loss behavior. |
| Connect servos | **INSUFFICIENT EVIDENCE** | Verify rail capacity, connector ratings and unloaded pulse traces first. Add one unloaded servo at a time. |
| Connect motor controller | **NO-GO for powered propulsion** | One source only. Validate off and recovery behavior on a dummy load first, then qualify actual ESC with propeller removed and propulsion isolated. |
| Controlled flight testing | **NO-GO** | Resolve loss and re-arm policy, demonstrate bounded behavior under loads and faults, verify control directions, fallback trim and manual recovery on this airframe. |
| Enable autopilot | **NO-GO** | Resolve arming, takeover and readiness rules, test failure transitions and isolate faults from future boards. Keep the current default disabled. |

## Consolidated findings by priority

P0 denotes a potentially hazardous propulsion or control outcome. P1 denotes a major functional or fabrication issue. P2 denotes a margin or verification concern. Severity describes the consequence if the fault occurs. Confidence describes the evidence. The decision table and priorities here govern where the specialist reports use different rankings.

| ID | Priority and evidence | Mechanism and consequence | Minimum corrective action and verification | PCB change |
|---|---|---|---|---|
| F1 | P0 · host confirmed, receiver conditional | Stale channels can restore pilot mode with retained arm and high throttle. The radio watchdog does not prove RF freshness. | Specify the receiver contract. Clear stage 1 arm and priming on confirmed loss, require positive recovery and new low-throttle arm sequence. Test loss, held channels and startup defaults with the actual receiver. | No |
| F2 | P0 · topology confirmed, sag conditional | Shared rail collapse removes steering. U3 can lose validity while the MCU continues PWM. A failed J9 load can do the same. | Qualify the BEC and harness with combined loads. Define acceptable single faults. If needed, isolate branches and implement a qualified output inhibit with known downstream bias. Test pulse recovery and ESC response. | Possible |
| F3 | P0 · future mode, host confirmed | Arming in AP can apply 1600 µs immediately with pilot throttle at 988 µs. Stick movement alone does not override healthy AP. | Arm only from a safe selected source. Define explicit override priority and immediate response to not-ready. Repeat AP tests with actual timing. | No for logic |
| F4 | P1 · confirmed | J6 and J1 supplies can oppose each other if the original bench sequence is followed without disconnecting the first source. | Revise the procedure and meter the harness. Power down, physically disconnect J6 supply before using BEC, check J9 as well. | No |
| F5 | P1 · confirmed | The outline conflicts with the ordering note. J10 lands depart from the vendor pattern. | Resolve both items before purchase, verify solder joints after cable mating. See manufacturing M1–M2. | Only if fit or lands change |
| F6 | P1 · confirmed configuration | Debug halt can freeze the watchdog while timers repeat old pulses. An ordinary stall takes approximately 95–109 ms from refresh to watchdog expiry. | Disconnect propulsion during debug. Remove debug freeze from release configuration and scope stall, reset and restart. | No for procedure |
| F7 | P1 · conditional | With U2 absent or late, PA4's 5 V divider can exceed allowed input limits. External ports can back-power unpowered devices. | Check power order on scope, specify UART levels and protect any exposed interface. Do not treat 100 Ω as a level translator. | Possible |
| F8 | P2 · confirmed geometry and conditional behavior | C7 has a 12.74 mm path to U3 supply. Some return paths cross plane gaps. Edge margin is 0.339 mm nominal. | Check transients at the chip and cable ends. Confirm fab tolerance. Shorten C7 loop on next layout. | If reworked |
| F9 | P2 · ROM and configuration dependent | Empty boot may drive S1 high. PA8 shares USB-C circuitry with unused DBCC pins. | Verify boot and option bytes, disable unused UCPD as documented and resolve bias without shorting ROM outputs. Scope blank and programmed boot. | Possible |
| F10 | P2 · confirmed | Slow supply indicator and serial queue diagnostics cannot bound brief brownouts or stale data age. | Verify ADC setup and reference, add drop and age detection, stress both serial ports and capture the physical rail. | Usually no |

## Reproduced motor behavior

The harness reuses the repository's [Bench helper](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/tests/supervisor_test.c#L49-L90). It calls the real logic every 5 ms, with 20 ms frames. Values below are **requested** pulse widths. No MCU timer, physical pin or motor was measured.

| Time after one zero-quality report | Input | Supervisor | Armed | Requested MOT |
|---|---|---|---|---|
| 0 ms | Already armed with 1700 µs pilot demand | Pilot | Yes | 1700 µs |
| 480 ms | Same channels, no new quality | Pilot | Yes | 1700 µs |
| 500 ms | Same | Fallback | Yes | 1000 µs |
| 1000 ms | Same | Fallback | Yes | 1000 µs |
| 1200 ms | Same | Fallback | Yes | 1000 µs |
| 1220 ms | Same, still no positive quality report | Pilot | Yes | 1700 µs |

The report time follows the previous accepted channel by 15 ms in this run. The first accepted repeat is at +1005 ms and the qualification interval is 200 ms. The table shows sampled states, not the precise transition instant. [Channel filtering](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/src/supervisor.c#L71-L85) expires the zero-quality veto after 1000 ms. [Arming and mode logic](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/src/supervisor.c#L115-L193) retain the latch when contact drops. [Existing tests](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/tests/supervisor_test.c#L203-L244) explicitly expect throttle restoration after ordinary loss and pilot mode after statistics cease. This is a safety-policy decision that the existing passing tests preserve.

Two identical channel streams can represent steady pilot commands or a receiver holding its last data. A change detector on stick positions cannot establish freshness. Require a receiver that suppresses invalid data or provides trustworthy, timely link information. Test sustained zero, a single zero, absent statistics, RF loss with continuing serial data, synthesized defaults and powered reconnection. Make post-loss motor permission independent of steering recovery. For the future AP, explicitly distinguish intentional powered return from recovery after an uncontrolled fault.

At 4300 mV for 160 ms in another host case, the low-voltage flag was set while MOT remained 1700 µs. A physical AHCT output at 4.3 V is unspecified. The [bench instruction](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor/README.md#L54-L62) saying the signal goes to zero should identify the actual 1000 µs command and separately require measured ESC stop.

## Independent challenge and adjudication

I checked the six specialist reviews against commit [cc484c9](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b). The following rankings reflect priorities for investigation. The repository provides no failure-rate data.

### Can the recovered motor command be reproduced independently?

Yes. A separate C driver bypassed the project's Bench helper, exercised the production CRSF channel encoder/parser and supervisor at 20 ms channel intervals and 5 ms decisions, and supplied decoded link statistics directly. Each run began armed at 1700 µs. At time zero the last accepted channel frame was 20 ms old. The four tests differed only in subsequent input. Results at the software output were as follows.

| Input after simulated link loss | Observed MOT command through +1700 ms |
|---|---|
| One zero-quality report, repeated identical channel frames | 1000 µs at +485 ms, **1700 µs again at +1220 ms** |
| Zero-quality reports every 100 ms, same repeated channels | 1000 µs at +485 ms and stayed there |
| One zero-quality report, then silence | 1000 µs at +485 ms and stayed there |
| Repeated channels with no link statistics at any point | 1700 µs throughout |

These counterexamples isolate the dependence on receiver behavior. The [one-second quality filter](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/src/supervisor.c#L71-L85) expires, the retained arm state survives fallback and repeated commands can satisfy the confirmation interval. The test at [lines 236–244](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/tests/supervisor_test.c#L236-L244) explicitly favors pilot recovery if statistics disappear. Preserve rapid surface recovery while separately inhibiting throttle after confirmed loss. Require positive evidence of a live link and a deliberate low-throttle re-arm for stage 1. Pure repetition is ambiguous because a pilot can intentionally hold a steady command. Qualify the receiver mode and firmware. No physical RF link or ESC was involved.

### Five first-prototype risks

1. **Wrong fit.** The 48 mm profile agrees with Gerber coordinates and exceeds the 46 mm quote by 2 mm. Documentation correction suffices if the actual envelope fits.
2. **J10 assembly.** Samtec Rev FZ Fig. 1 shows a 5.84 mm reference tail span. The PCB's 6.30 mm span allows about 0.23 mm nominal toe per side versus 0.51 mm on the Rev H 6.86 mm recommendation. This is a credible process deviation. It does not demonstrate nonfit. Secure assembler acceptance or revise the pattern and move adjacent vias. At pad 11 the proposed extension would cross a drill edge by 0.128 mm.
3. **Header assembly and harness.** J1–J9 placement uses pin 1 origins. Require a supplier overlay with actual headers and mating plugs. J9's four-pin arrangement defeats the three-pin center-positive assumption.
4. **Bench supply conflict.** The shared J1/J6 positive path is real. Backfeed requires both sources connected and able to drive. Disconnect the bench source before switching to BEC power.
5. **Unexpected boot behavior.** AN2606 Table 112 supports a ROM-driven high on PA6/S1. DS13560 Table 12 note 4 and RM0444 §7.3.16 support the missing UCPD strobe finding. PA9 affects PA8's pull-down and can be push-pull TX in ROM. A hard ground could create contention. Resolve safe DBCC bias with ST, apply the startup strobe and scope actual startup. Neither finding proves a high MOT pulse.

### Five operational risks after a nominal bench pass

1. **False recovery or undetected RF loss.** Test the exact receiver in all loss and reboot conditions above. Separately check synthesized low/high switch defaults. They can look like intentional arming.
2. **A shared supply transient defeats control.** Recalculation gives 1.424 ms to the assumed regulation floor at 20 mA and 0.936 ms at 30 mA. The 725 mV dropout bound is specified at 250 mA. Neither result predicts MCU reset. U3 and the receiver still depend on raw power. Capture actual local rails and PWM. PA4 injection during a delayed supply remains conditional.
3. **Valid-looking stale PWM during a hang.** The nominal 100.5 ms watchdog delay excludes reboot and downstream ESC response. Debug halt can extend the condition indefinitely. Measure the complete path with propulsion isolated.
4. **A valid fallback command produces unsafe travel.** The provisional S3 value of 1511 µs comes from a different airframe. Check sign, trim, mixer, linkage and authority on the aircraft actually used.
5. **Future autopilot authority.** With autopilot enabled, low pilot throttle alone can permit arming into a nonminimum autopilot command. A stick movement alone does not exit active autopilot in the present logic. Keep this stage disabled pending separate transition and takeover tests.

The evidence supports a limited instrumented prototype once the fabrication questions are closed. It does not justify flight release or prove that adding a larger capacitor would resolve the principal hazards.

## Manufacturing, assembly and procurement

**Hold the assembly release.** The files agree with the PCB geometry. Two issues need decisions before committing money. Confirm a 48 mm board fits and obtain acceptance of the J10 solder lands or revise them. These are separate from flight safety. All filenames below refer to [Board 1 at cc484c9c](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor).

### Order and assembly issues

**M1 · P1 · Confirmed.** README line 42 calls for 46 × 36 mm. Edge.Cuts and the archived outline run from X100 to 148 and Y100 to 136 in board coordinates. Order **48 × 36 mm** if fit is confirmed. The job bounds include 0.1 mm of plot stroke. Do not scale or trim the artwork. Use a labeled Rev A package and commit identifier because the Gerber job revision field reads `rev?`.

**M2 · P1 · Confirmed geometry difference, conditional solder-joint risk.** The generic J10 footprint uses 2.40 × 0.74 mm pads on 1.27 mm pitch, centered at ±1.95 mm across the rows, for a 6.30 mm outside span (PCB lines 3004–3100). [Samtec footprint Rev H, Figs. 1–2 and Table 1](https://suddendocs.samtec.com/prints/ftsh-1xx-xx-xxx-dv-xxx-footprint.pdf) recommends 2.79 × 0.74 mm pads spanning 6.86 mm. This removes 0.28 mm of toe land and about 0.11 mm at the heel per row. The solderable area is about 14% smaller. This does not prove a joint will fail. Have the assembler check lead tolerances, stencil volume and mating loads before accepting the deviation. Otherwise revise J10 and regenerate placement and production files. Inspect the first assembly under magnification and check SWD/VCP continuity after cable insertion.

- Do not simply lengthen the pads. At J10.11 the existing outer edge is X104.350. The GND via at (104.0483,107.74) with a 0.30 mm drill leaves 0.152 mm to the hole edge (PCB 3075–3078 and 13106–13110). A 6.86 mm span would put the new pad edge at X104.070, overlapping that hole by about 0.128 mm. Move nearby vias to avoid solder wicking. Recheck both rows.
- Order the specified FTSH-107-01-L-DV-K. The probe in [ST UM2910 Rev 5 §6.3](https://www.st.com/resource/en/user_manual/um2910-stlinkv3minie-debuggerprogrammer-tiny-probe-for-stm32-microcontrollers-stmicroelectronics.pdf) uses a version ending in -K-A. The -A option adds alignment pins requiring holes absent here. See [Samtec product drawing Rev FZ, Figs. 2–3](https://suddendocs.samtec.com/prints/ftsh-1xx-xx-xxx-dv-xxx-xxx-x-xx-mkt.pdf). Confirm key orientation, the intended assembly method and cable overhang at the top edge.

**M3 · P2 · Confirmed placement convention.** The J1–J9 coordinates under “Mid X” and “Mid Y” refer to pin 1. A machine treating them as body centers would be displaced by one 2.54 mm pitch for J1–J8 and 3.81 mm for J9. Use explicit through-hole assembly instructions for these nine parts and separate them from automated SMT placement if the contractor requires it. Confirm the selected square tails fit the 1.00 mm finished holes over tolerance. For example, a 0.64 mm square has a 0.905 mm diagonal before tolerance. Qualify mating contact ratings for the total incoming current and check the actual servo housings side by side.

### Production file checks

| Check | Result and action |
|---|---|
| BOM and placements | Expanded all ranges in parts.csv, checked quantities, values and full footprint IDs against the PCB. All 47 fitted references match, plus three unpopulated probe pads. Regenerated the position file with KiCad 10.0.9 using `pcb export pos --format csv --units mm`. All 47 data lines match positions.csv exactly. Only column names differ. Confirm grouped ranges import correctly or expand to individual rows. |
| Side and registration | 38 surface-mount and 9 through-hole parts on top. Negative Y in the CSV agrees with the Gerbers. Check the supplier overlay for origin shifts, rotations and mirroring. There are no dedicated footprint fiducials. Confirm panel registration and support for 1.0 mm stock with the assembler. |
| Stack and process | Job file specifies FR4, 2 layers, 1.0 mm total, 35 µm copper on each face, 0.20 mm minimum track and listed spacing. Confirm the actual 0.339 mm minimum edge margin and select a solderable finish with the fabricator. The job lists finish as None. |
| Drilling and mask | PTH file has 148 vias drilled at 0.30 mm and 28 header holes at 1.00 mm. Nominal radial rings are 0.15 and 0.35 mm respectively. NPTH file is empty by design. Front/back mask files have 169/28 flashes and the front stencil has 138. No via drills overlap fitted pads in the existing design. Confirm mask registration and via coverage, particularly near U3.19 where nominal pad-to-drill edge separation is 0.15 mm. |
| Procurement | 42 of 47 placements have no part number. D1 has a generic SS14 designation. Approve an exact vendor list, including low-current LED colors and polarity, ceramic effective capacitance, C1/C2 100 µF 16 V case height and ESR, header dimensions and ratings. Use the ordering codes in the part-number column for U2 and U3. [TI lists U3 as active](https://www.ti.com/product/SN74AHCT541/part-details/SN74AHCT541PWR). Exact supplier stock, price and lead time for the kit remain unverified. |

### First-article acceptance

On a top view with J1–J9 along the lower edge, check these orientation landmarks against the assembler’s actual package drawings. The coordinates here use KiCad Y increasing downward.

- U1 pin 1 on left near top (119.325,107.2), U2 pin 1 lower left (140.9,107.75) with tab facing top, U3 pin 1 lower left (110.075,120.4625), J10 pin 1 upper left (105.55,101.39).
- C1 positive toward bottom, C2 positive toward right. D1 cathode toward top and D2–D4 cathodes toward bottom. Check physical markings before applying power.
- Inspect solder wetting, fine-pitch bridges, all nine header joints and orientation, and continuity from each power pin to the corresponding test point. Verify the four-pin J9 harness separately. The three-pin center-positive convention does not apply there. Hold additional assembly until the first article passes electrical bring-up.

## Power integrity review

**Decision.** A regulated, single-source, current-limited bare-board prototype is a useful way to test this architecture. Do not approve installation with flight loads from the available power evidence. The board keeps energy for U1 alone. An energized processor does not establish that the receiver, output buffer and actuators can still respond.

**Scope.** [Snapshot cc484c9c](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b), [board files](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor) and [supervisor](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor). Board line numbers below refer to `supervisor.kicad_pcb`. This is a static review with conditional engineering calculations. No physical measurements were available.

### Power paths and decisions

| ID | Evidence and consequence | Smallest useful change and closure test |
|---|---|---|
| PW1 · P1 · confirmed architecture, conditional hazard | Sheet A/C/G, PCB 1198, 1223–1633, 5090–5098, 5528, 5766, 6551, 7751. J1.2 feeds J2–J8.2, J9.3 and U3.20 directly. U3.1 and .19 are grounded. D1 isolates C2 on VLOGIC for U2 only. Below 4.5 V or above 5.5 V, TI does not guarantee buffer operation. A servo short can remove all pilot authority. | Select and verify the actual BEC, wiring, servos, receiver and ESC as a set. Capture load steps at the loads and reject an out-of-range system. If the required fault envelope includes sustained shorts, isolate or limit the affected branches and provide a separately qualified control supply. A hardware change may be required. |
| PW2 · P1 · confirmed connection | Board README 58–62 adds the motor controller after powering J6. J1 and J6 are connected by direct copper. Two active supplies can drive each other even if both labels say 5 V. J9 can also backfeed the bus. D1 provides no input reversal protection for the header bus. | Change the procedure before use. Power down, disconnect the J6 source physically, then use a verified BEC as sole source. Alternatively isolate its positive lead when bench powered if the ESC allows this. Verify polarity, common ground and the absence of competing sources before applying power. No PCB change for procedural control. |
| PW3 · P1 · conditional | Sheet D, PCB 3687, 6304, 7055, 8550–8558. PA4 is TT_a. If +5 V is present with U2 off, R1/R2 drive an unloaded 2.5 V through 5 kΩ. ST limits TT inputs to VDDA + 0.3 V in operation and positive injected current to 0 mA. At a hypothetical 0.3 V clamp the source can supply (2.5 − 0.3)/5000 = 0.44 mA. No measured violation during normal startup is established. | Scope PA4 and VDDA together on fast and slow starts and recovery. C8 delays PA4, but the regulator’s typical 600 µs rise time alone proves no sequencing margin. If necessary gate the divider with a supply-valid signal or choose a qualified fail-safe sensing circuit. Check energized external RX, FC and debug links against the unpowered end’s limits. A persistent failure of U2 cannot be solved in firmware. |
| PW4 · P2 · confirmed | `target/hardware.c` 137–157, 221–224, `target/main.c` 4, 55–60, `src/supervisor.c` 18, 53, 178–202. The 4.5 V alarm is delayed and referenced to the local supply. No power interlock follows from it. | Calibrate with the internal reference and a known supply for diagnostics. Define an independent loss-of-power response with the actual ESC. Capture fast disturbances externally. Firmware alone cannot bound the behavior of an undervoltage U3. |
| PW5 · P2 · unknown margin | `parts.csv` 2–6 and board README 44–46 allow unspecified capacitors and an unqualified SS14. Hold-up depends on low-temperature ESR, capacitance, diode loss and load. | Specify minimum effective C and maximum ESR over temperature and aging, D1 manufacturer and voltage drop at the actual load. Measure VLOGIC and TP3 during the required pulse before accepting substitutes. |

J10.3 is on +3V3 (PCB 2364 onward). Use a probe configured for target voltage sensing. Externally driving +3V3 with U2 input off can violate Microchip’s VIN + 0.3 V absolute output limit. A powered MCU transmitting into an unpowered external UART may feed that device through its protection network. R15–R18 are 100 Ω and cannot be treated as isolation. Conversely, an external pull-up on an unpowered U3 output may inject through its output clamp. At 5 V via 220 Ω alone, a hypothetical 0.5 V clamp would see 20.5 mA, near or over TI’s ±20 mA absolute clamp limit. Actual external impedances are unknown. TI allows a positive input voltage independent of VCC in its absolute ratings. Do not assume there is a conventional positive clamp on U3 **inputs**.

### Current, wiring and BEC requirements

**Calculated example, not a component selection.** No servo, receiver or BEC data sufficient to bound the actual peak were found. Use the actual count on the bought glider. Two servos represent the later custom design and five represent all fitted headers. Motor winding current does not pass through J1’s BEC output.

- U1 at 64 MHz has a characterized flash benchmark of 8.6 mA typical at 25 °C with peripherals disabled. Allow 20 mA for the running processor, peripherals and LEDs in the example, and 30 mA for sensitivity analysis. Measure actual consumption. Each 1 kΩ LED path takes (3.3 − Vf)/1 kΩ. The six PWM pull-downs take 1.98 mA together while all are high and about 0.20 mA averaged at 10% duty.
- R1/R2 take 0.25 mA at 5 V. U2 quiescent current is up to 5 µA at no load under specified conditions. U3 has an additional supply-current test of up to 1.5 mA for one 3.4 V input at VCC = 5.5 V. Six coincident highs suggest a 9 mA screening allowance. This is not a guaranteed bound at all input voltages. Allow 40 mA total board current for this example and assume high-impedance external logic inputs.
- Assume 100 mA for the receiver and 0.05/0.30/1.0 A per servo at idle, moving and starting or stalled. Add any future J9 load separately. Use Ibus = Iboard + Irx + ΣIservo + IJ9. Actual motor-driven servo startup, loaded reversal, stall duration, receiver telemetry bursts and BEC foldback must be obtained or measured.

| Servo count | Idle | All moving | One stalled, others moving | Simultaneous startup or stall |
|---|---:|---:|---:|---:|
| 2 | 0.24 A | 0.74 A | 1.44 A | 2.14 A |
| 5 | 0.39 A | 1.64 A | 2.34 A | 5.14 A |

For these assumptions size the source for at least the moving load continuously and the relevant peak for its actual duration, with additional margin for temperature and tolerances. If a stall persists, either sustain it or limit the branch before the common rail collapses. Verify the header, crimp and cable ratings at the full J1 load. The project’s later 1S battery cannot directly supply 5 V. At 3.3 V cell voltage and an assumed 85% boost efficiency, 2.14 A at 5 V alone draws 3.81 A from the cell. Recheck combined motor and avionics current at minimum cell voltage.

**Voltage drop.** For a 5.00 V source with an assumed −2% tolerance and a 0.10 V transient reserve, the available resistive loss to a 4.50 V load is 0.30 V. Use the highest component minimum if greater than 4.50 V. Total allowed effective source, wiring and return resistance is 0.30/Ipeak, or 140 mΩ at 2.14 A and 58 mΩ at 5.14 A. The positive transient budget at 5.10 V is 0.40 V to U3’s 5.50 V operating limit. A 6 V BEC fails this test.

- PCB 17281–17310 contains a solid 2.70 mm wide +5 V strip overlapping the 0.4 mm tracks. At 35 µm copper, 20 °C and 17.2 nΩ·m resistivity, J1 to J6 (19.05 mm) is approximately 3.47 mΩ for the ideal strip. This omits pad holes and current crowding. A conservative illustrative full-load path through that ideal strip drops 7.4 mV at 2.14 A or 17.8 mV at 5.14 A. Distributed loads change the current in each section.
- For an illustrative 0.20 m one-way pair with 0.205 mm² conductors, loop resistance is 33.6 mΩ. Assume another 20 mΩ total for the supply contacts and 5 mΩ for board return. The resulting 62.1 mΩ including the strip drops 133 mV or 319 mV respectively. At the larger example peak, wiring alone can exhaust the budget. At the smaller peak about 78 mΩ remains for BEC droop and unmodeled losses. Measure differentially at U3 pins 20/10 and at each receiver and servo connector, including return bounce.
- C1 is near the far end of the power bus (PCB 9608 onward). At just 1 A additional demand, 100 µF ideal loses 0.5 V in 50 µs if the BEC has not responded. For a 2 A deficit for 1 ms with 0.30 V allowable loss and assumed 50 mΩ ESR, C ≥ 2 × 0.001/(0.30 − 2 × 0.05) = 10 mF. This illustrates the need for a responsive source. Adding that much capacitance without checking inrush and BEC stability is inadvisable.

### Processor supply, thermal margin and hold-up

U2.1 takes VLOGIC, U2.2 and tab are ground, U2.3 supplies +3V3 (PCB 1798–2050). C2 + C3 give 101 µF nominal input. C4 + C5 + C9 give 9.5 µF nominal output. Microchip specifies 1–22 µF ceramic output and 0–2 Ω ESR. Check the actual X7R curves at 3.3 V and temperature. Even 50% retention of C4 alone would give 2.35 µF, but that retention is an assumption. Check line and load step response on the assembled board.

**Regulation screen.** Microchip’s 3.3 V bin gives 525 mV typical and 725 mV maximum dropout at 250 mA. Using +3% output tolerance, the conservative specified headroom check is VIN ≥ 3.399 + 0.725 = 4.124 V. Lower-load dropout should be characterized separately. Assume 0.50 V for D1 and 0.01 V local losses. This leaves 4.49 V at nominal input, 0.366 V margin. At 4.50 V input it gives 3.99 V, short by 0.134 V on this conservative check. That does not establish actual dropout at 20 mA. The 0.50 V value is an example SS14 specification at 1 A and 25 °C, not a cold guarantee.

**Thermal screen.** At nominal 4.49 V input, 3.30 V output and 20 mA, P ≈ 23.8 mW. At 5.5 V input assuming no diode loss, 3.20 V output and 30 mA, P ≈ 69 mW. At 60 °C ambient, using the datasheet’s 62 °C/W four-layer reference gives 64.3 °C junction in the latter case. Even an assumed 150 °C/W gives 70.4 °C. Both estimates are below the 125 °C steady limit for these assumed loads. This two-layer assembly’s thermal resistance is unmeasured. At 250 mA the same 150 °C/W example would reach 146 °C. Do not export the full rated regulator current without recalculating.

**C2 calculation.** For a deep interruption that reverse biases D1, approximate t = Ceff × (Vstart − Vfloor − I × ESR)/I. Ignore the small C3 contribution. Assume C2 = 80 µF after −20% tolerance, ESR = 0.5 Ω, and include all leakage and parasitic loads in I. These are sensitivity cases. Vfloor = 4.124 V tests continued conservative regulation and does not predict actual processor reset.

| Vstart | Total current | Time to floor | Effective C needed for 5 ms |
|---|---:|---:|---:|
| 4.49 V | 20 mA | 1.42 ms | 281 µF |
| 4.49 V | 30 mA | 0.94 ms | 427 µF |
| 4.39 V | 30 mA | 0.67 ms | 598 µF |

A measured low-load floor of 3.50 V, if demonstrated, would give 3.92 ms at 4.49 V and 20 mA. Below regulation the MCU may continue running. ST Table 26 gives falling BOR4 at 2.70–2.90 V and power-down reset at 1.60–1.69 V. Read the actual option bytes before predicting resets. Even with ample MCU hold-up, raw U3 power has no such guarantee.

### Sag and recovery test

The 10 kΩ pair and C8 form a nominal 0.50 ms time constant. `supply_millivolts()` assumes 3.300 V reference. With ±1% resistors and ±3% reference variation alone, a nominal 4.50 V warning may switch at about 4.32–4.68 V actual. During dropout a 4.2 V bus and 3.0 V reference would display about 4.62 V. Sampling at 5 ms intervals and requiring over 100 ms of low readings can entirely miss the disturbance.

With propulsion physically disabled and the propeller removed, use a rated electronic load and current-limited source to reproduce the measured servo demand. Probe TP2, VLOGIC at C2+, TP3, NRST, receiver serial output, U3 and J1.1 with a common time reference. Trigger on the falling local U3 supply, repeat with the load edge at different PWM phases and test release overshoot. For normal loads require uninterrupted valid receiver data, no reset, 4.5–5.5 V locally at U3, all tighter external-device limits met and no unintended output pulse. Stop on abnormal current, temperature, contact heating or overshoot. Evaluate deliberate undervoltage separately with the ESC isolated and a logic analyzer as load.

If only the receiver restarts, U1 can keep active commands until the 500 ms radio timeout, plus update and PWM latency. Recovery before timeout can replace old commands without a fresh qualification cycle. Even after timeout the armed flag survives without a processor reset (`src/supervisor.c` 23–39, 115–128, 169–193). U3 can resume driving during a pulse. A truncated pulse, absent pulses and valid minimum throttle have different implications. Capture actual ESC behavior in a later controlled test. Do not infer the result from a status LED or from TP3 alone.

### Primary references

- [Microchip MCP1703A, DS20005122B](https://ww1.microchip.com/downloads/en/DeviceDoc/20005122B.pdf), pp. 3–4 electrical and thermal limits, §§5.1–5.3 stability and rise time, §6 thermal design.
- [Texas Instruments SN74AHCT541, SCLS269Q](https://www.ti.com/lit/ds/symlink/sn74ahct541.pdf), §§4.1, 4.3 and 4.5 absolute ratings, recommended range and supply current.
- [STMicroelectronics STM32G0B1, DS13560 Rev 6](https://www.st.com/resource/en/datasheet/stm32g0b1kb.pdf), PA4 pin description, Tables 22, 24, 26, 28.
- [Vishay SS14, 88746, 23 April 2020](https://www.vishay.com/docs/88746/ss12.pdf), p. 2 forward drop test conditions. Example vendor only.

## Schematic and component review

Board 1 Rev A at [cc484c9](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor). Line numbers below refer to [supervisor.kicad_sch](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor/supervisor.kicad_sch) and [hardware.c](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/target/hardware.c).

**Independent connectivity check.** I reconstructed the pin locations from the embedded symbols, instance coordinates, wires, ground symbols, global labels and no-connect markers, then compared the result with PCB pad assignments. All 168 distinct reference/pin pairs across 50 footprints matched, including the no-connects. There are 42 named nets. U2's repeated pad 2 and tab share ground. This check compares net assignments only. This independent count comes from direct source parsing. The lead also verified parity in KiCad 10.0.9.

### Findings and verification

**S1 · P1 · Confirmed design limitation, motor response unresolved.** U3 pins 1 and 19 are grounded. R9–R14 bias the six inputs, upstream of the drivers (schematic lines 65–100, 193–222). TI [SCLS269Q](https://www.ti.com/lit/ds/symlink/sn74ahct541.pdf) §§4.1, 4.3, 4.5, 6.1 guarantees logic operation at 4.5–5.5 V. At 3.3 V nominal, U1's 2.9 V minimum high and 0.4 V maximum low yield 0.9 V and 0.4 V static margins against 2.0 V and 0.8 V. Each 10 kΩ load draws about 330 µA. With U1 high impedance, even 1 µA of U3 leakage alone gives just 10 mV. Those results apply with valid rails. During a sag, U1 may continue generating armed PWM while U3 is outside specification. On recovery, U3 can pass the remainder of an existing pulse or resume the previous throttle. An anomalous pulse is plausible, its effect on the ESC is unknown. A 3.3 V input while U3 is unpowered does not by itself establish damaging input clamp current, see TI §4.5.

Before committing to the flight layout, specify the ESC behavior and ensure a defined inhibit during undervoltage and recovery. A design option is a power-qualified, reset-default disabled OE with a suitable pull-up and a defined connector-side bias. Check output behavior below minimum voltage independently, and re-enable only at a safe waveform boundary after control is validated. An OE pull-up alone gives high impedance, which may be unsafe for some loads. Rerouting the grounded enables would require a PCB change. Test J1 with a representative load and propulsion disconnected across startup, reset, interrupted high pulses, sag and recovery. Verify ESC acceptance separately.

**S2 · P2 · Calculated edge risk.** TI §4.3 specifies an input transition limit of 20 ns/V. For a reset that releases an actively high pad, a 10 kΩ pull-down and 10 pF assumed total capacitance give a 2.0 to 0.8 V fall time of 10 kΩ × 10 pF × ln(2/0.8) = 92 ns, versus 24 ns for that interval. TI lists 2 pF typical and 10 pF maximum input capacitance. ST lists 5 pF typical pad capacitance. Normal driven edges also need checking since hardware.c lines 104–107 set no drive speed. Measure at U3 with a low-capacitance probe. Adjust GPIO speed if necessary for driven transitions. For resets evaluate a slow-input-tolerant buffer or revised bias, accounting for PA8's lower drive capability and loading. This calculation does not establish a spurious pulse.

**S3 · P2 · Confirmed ROM conflict conditional on boot mode.** ST [DS13560 Rev 6](https://www.st.com/resource/en/datasheet/stm32g0b1kb.pdf) §3.5 describes empty-flash boot into system memory. [AN2606 Rev 71](https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf) §50 Table 112 pp. 271–272 note 1 identifies PA6 as SPI1 MISO and specifies a 3.3 V high after SPI DMA initialization. PA6 drives S1 through U3 pins 3/17 and R4 to J2. R10 cannot override a driven high. This concerns S1, with no demonstrated motor pulse. Flash and read back boot, NRST and brownout options with actuators removed. Observe J2 and J1 on blank boot, normal reset and recovery before connecting loads. Keep flight hardware out of ROM boot. No respin for this procedure.

**S4 · P2 · Calculated diagnostic limitation and potential pin injection.** At U1 pin 11 the 10 kΩ pair and C8 give 5 kΩ source resistance and 0.5 ms time constant. A 5→4 V step takes 0.347 ms to reach the ideal 4.5 V warning threshold. A 100 µs dip to 4 V yields only about 4.82 V equivalent. DS13560 Table 64 permits 50 kΩ at 160.5 cycles and 35 MHz. Acquisition is reasonable. However hardware.c lines 221–224 assume a fixed 3.3 V reference. With ±1% resistors and ±3% reference variation alone, a reported 4.5 V corresponds to approximately 4.32–4.68 V actual. Calibrate using VREFINT if precision matters. Treat the indicator as advisory.

PA4 is TT_a, with a VDDA + 0.3 V operating ceiling and zero permitted positive injected current (DS13560 Tables 12, 22, 24). With a failed U2 and live 5 V, the open-circuit divider presents 2.5 V against zero VDDA. Excess current is limited by the divider but positive injection is still outside specification. Scope PA4 and VDDA simultaneously during power transitions. If sequencing allows injection, isolate the sense path until power is valid or select a suitable input circuit. This may require a board change.

**S5 · P2 · Conditional external interfaces.** PB7 and PA3 have internal pull-ups enabled (hardware.c lines 192–201). DS13560 Table 24 note 2 requires internal pulls disabled when the input exceeds VDD + 0.3 V. Specify compatible 3.3 V logic on J7–J9, verify TX/RX direction, ground offset and power-off behavior. A 100 Ω resistor cannot provide level translation or guarantee isolation from an unpowered peripheral. For a 5 V source, verify the exact pin configuration and disable pulls or translate as needed. [ES0548 Rev 4](https://www.st.com/resource/en/errata_sheet/es0548-stm32g0b1xbxcxe-device-errata-stmicroelectronics.pdf) §2.12.2 flags low glitches shorter than half a bit during the latter half of a stop bit. Check receiver errors under realistic interference. §2.6.6 affects ADC calibration below 3 V on silicon A. Record the silicon revision. The §2.8.2 consecutive end-count compare issue does not match ordinary servo CCR values.

### Component verification matrix

| Reference | Implementation and requirement | Assessment |
|---|---|---|
| U1 | STM32G0B1KBT6 GP LQFP32, DS13560 Fig. 3, Tables 12, 13, 15, 55, 57–59 | Pin mapping and selected alternate functions match. Avoid substituting an N variant. |
| C5, C9, C6 | 100 nF + 4.7 µF at combined VDD/VDDA, 100 nF NRST with internal pull-up, ST Figs. 15, 27 | Correct nominal network. Verify reset release and effective capacitance. |
| U2, C3, C4 | [Microchip DS20005122B](https://ww1.microchip.com/downloads/en/DeviceDoc/20005122B.pdf) Table 3-1, §§5.1–5.2. SOT-223 pin 1 VIN, 2/tab GND, 3 VOUT. MCP1703AT-3302E/DB. 1 µF input ceramic, 4.7 µF local output plus C5/C9 | Correct pinout. Nominal 9.5 µF output within ceramic 1–22 µF, ESR 0–2 Ω. Require effective ≥1 µF after bias and tolerance. |
| C1, C2, D1 | 100 µF 16 V positive to +5V and VLOGIC respectively. SS14 SMA cathode pin 1 at VLOGIC | Direction correct. Actual ESR, surge, drop and leakage depend on supplier selection. |
| U3, C7 | TI Table 3-1, §7. SN74AHCT541PWR TSSOP20. 20 supply, 10 ground, 8/9 low, 11/12 open, 100 nF | Correct normal pinout and bypass. See S1/S2. |
| R1–R2, C8 | 10 kΩ divider, 100 nF filter on ADC_IN4 | See S4. |
| R3–R8, R9–R14 | 220 Ω series and 10 kΩ input bias | Require high-impedance loads. Ideal 5 V short through 220 Ω would demand 22.7 mA versus ±8 mA recommended drive. Never assume continuous short tolerance. |
| R15–R18 | 100 Ω UART series | See S5. |
| R19–R21, D2–D4 | PB4, PB5, PB8 source LEDs through 1 kΩ to ground | At 3.3 V and assumed forward drops of 2.0 and 3.0 V, currents are 1.3 and 0.3 mA. Specify visible low-current parts and verify blue visibility at minimum rail. |
| J1–J8 | Pin 1 signal, 2 +5 V, 3 GND. J7 receiver TX → PB7, J8 receiver RX ← PB6 | Verify harness. A reversed three-pin plug swaps ground and signal and can stress a driver. |
| J9 | 1 PA2 TX, 2 PA3 RX, 3 +5 V, 4 ground | Use a keyed or clearly marked harness. Reversal places supply on a signal. |
| J10 | [ST UM2910 Rev 5](https://www.st.com/resource/en/user_manual/um2910-stlinkv3minie-debuggerprogrammer-tiny-probe-for-stm32-microcontrollers-stmicroelectronics.pdf) §6.3 Table 4. 3 VTref, 4 SWDIO, 5/7/11 ground, 6 SWCLK, 12 NRST, 13 RX into U1, 14 TX from U1. 1/2/8/9/10 open | Electrical assignment matches SWD and VCP. Confirm physical mating and pin 1. |
| TP1–TP3 | Ground, +5 V, +3V3 | Correct. Probe C2 positive for VLOGIC. |

**U1 pin audit.** Pins 4/5 share analog and digital supplies, 6 NRST, 7/8 PA0/1 USART4 AF4, 9/10 PA2/3 USART2 AF1, 11 PA4 ADC_IN4, 13–16 PA6/7 and PB0/1 TIM3 CH1–4 AF1, 18 PA8 TIM1 CH1 AF2, 24/25 PA13/14 SWD with BOOT0 on PA14, 27 PB3 TIM1 CH2 AF1, 28/29/32 PB4/5/8 indicators, 30/31 PB6/7 USART1 AF0. Unused pins 1–3, 12, 17, 19–23 and 26 are marked open. Internal clock operation needs no crystal. These checks cover connectivity and selection. Actual oscillator tolerance, reset options, sequencing, immunity and external loading remain bench questions.

## PCB routing, power distribution and EMC

**Board 1 Rev A, commit `cc484c9c26342646e377e53c354c8baa7b9c397b`.** Geometry evidence comes from [supervisor.kicad_pcb](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor/supervisor.kicad_pcb) in `Design/board1-supervisor/`. Coordinates are absolute KiCad millimetres. I parsed pad transformations, segments, vias and filled zone polygons, measured paths by summing connected trace centreline lengths, and cross-checked both copper views in `layout.pdf`, the top rendering and the fabrication outline. Lengths omit the vertical via barrels and include traces inside pads. These are geometric measurements, not bench measurements or electromagnetic simulation.

### Decisions before fabrication

- **P1, confirmed — reconcile the outline.** The four Edge.Cuts lines (PCB lines 10583–10622) span (100,100) to (148,136). The archived `supervisor-Edge_Cuts.gm1` has the same centreline dimensions of **48 × 36 mm**. The job file's 48.1 × 36.1 mm bounds include the 0.1 mm plotting stroke. [Ordering instructions, line 42](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor/README.md#L42) specify **46 × 36 mm**. Correct the quote and fit-check the actual outline with components and mated cables. If 46 mm is mandatory, revise layout and regenerate outputs. Do not have the fabricator crop the existing copper.
- **P2, conditional — edge process.** The 0.40 mm 3.3 V track at y = 100.5386, x = 108.0925 to 122.0386 (PCB line 10978) leaves 0.3386 mm to the profile. The U2 ground tab leaves 0.450 mm. Both satisfy the 0.30 mm project rule. Confirm the maker accepts the actual nominal clearance including the chosen depanelization process. Otherwise pull both features inward, rerun checks and regenerate outputs.
- **P2, confirmed placement concern, electrical impact unverified — relocate C7 if revising the layout.** The 100 nF value agrees with [TI SCLS269Q §7.1 and Fig. 7-1](https://www.ti.com/lit/ds/symlink/sn74ahct541.pdf), but C7.1 (119.2,118.375) reaches U3.20 (110.075,114.7375) over **12.74 mm** and two vias, via the bottom supply branch (PCB lines 11098, 11250, 11266). This adds series inductance when buffer outputs switch together. Put C7 beside pin 20 on top copper with a direct supply path and short, stitched ground return. If retaining this revision, probe at U3 locally with a short spring ground or differential probe and monitor MOT and servo edges with realistic harness capacitance. Check 4.5–5.5 V at U3 during normal operation and absence of false pulses. Explicitly test excursions outside the operating range during recovery with propulsion disabled. Passing nominal DC measurements alone leaves this question open.

### Current and thermal paths

- The servo supply uses a continuous **2.70 mm** top pour at y = 128.20–130.90 with solid pad connections (PCB lines 17281–17310). The parallel 0.4 mm tracks alone understate the copper available. J1.2 to J6.2 spans 19.05 mm. Assuming 35 µm copper at 20 °C and resistivity 1.724 × 10⁻⁸ Ω·m, the uninterrupted strip estimate is 0.493 mΩ/square × 19.05/2.70 = **3.48 mΩ**. A hypothetical 3 A at the far end gives 10.4 mV and 31 mW on that strip. Holes, pad barrels, spreading, contact resistance, cables, the return path and temperature are excluded. The 1 mm drilled holes locally reduce available width. This estimate gives no connector current rating.
- Each pin 3 ground return on J1–J8 reaches front and back GND pours through thermal spokes. The lower edge offers a broad return corridor. The shared J1 power and ground contacts carry the aggregate load. Specify exact contact, lead and mating connector ratings, then measure J1-to-farthest-loaded-header differential drop, ground displacement and connector temperature under realistic simultaneous loads. No small via is in series with the main servo supply strip.
- The supply for U3 branches near J7 on B.Cu. C1 is near the far end of the supply row via J9, so it cannot eliminate cable and local inductive transients at every load. U2's grounded SOT-223 tab at (143.2,101.45) has local copper and a nearby ground via at (145.41,101.42). Thermal spreading toward the board edge is limited. Check case temperature at peak sustained dissipation in the installed fuselage.
- U2.3 to U1.4 has a **69.38 mm** detour via TP3 and the J10 area, all 0.4 mm wide. Estimated resistance is 85 mΩ, giving 4.3 mV at an illustrative 50 mA. C5.1 to U1.4 is a much better 2.08 mm, with a nearby shared ground via at (118.175,110.4). C4.1 to U2.3 is 3.37 mm. TP3 is about 45 mm of routing away from U1. Measure fast transients at C5, and use TP3 for DC checks.

### Signal integrity and environmental checks

- **P2, potential coupling.** There are 102 GND stitching vias of 0.60/0.30 mm pad/drill diameter, yet both ground fills have gaps. The projected centreline of PWM_MOTOR has about 22.3 of 36.3 mm over B.Cu ground fill. This includes the pull-down branch in the length. The remainder crosses other copper or clearances. PWM1 has 61.44 mm of total routing including a long bottom detour through the header area, and PWM4 uses five layer transitions. These facts indicate where to inspect return paths, not a proven EMC failure. In a reroute, preserve a continuous reference under faster edges, shorten PWM1, and reduce layer changes. The six 220 Ω series parts are near the outgoing plugs after 10–14 mm of buffered routing. Check ringing and pulse timing at both ends of representative cables.
- SWCLK and SWDIO run side by side for approximately 13 mm with 0.402 mm centre spacing and 0.20 mm tracks. Both cross gaps at bottom PWM5 and +5V tracks. Program and verify repeatedly using the actual ST-LINK cable and a conservative initial clock. CRSF RC_RX and RC_TX use 21.21 and 22.46 mm respectively before the connector-side segments. The top rail sense trace at y = 115.6413 runs about 0.408 mm centre-to-centre alongside PWM1 for part of its length and crosses both bottom radio signals. C8.1 is 12.71 routed mm from U1.11. Compare logged ADC results with a local scope under switching loads. Move C8 nearer the ADC in a reroute if noise warrants.
- Route long actuator cables with adjacent returns and avoid parallel runs with the receiver antenna, motor phases and future GNSS antenna. Test radio link statistics and valid frame gaps during simultaneous servo steps. Verify with a representative motor installation under an appropriate guarded test procedure before operational release. Keep high-current wiring away from future magnetic sensors.

### Mechanical checks

J1–J6 are on 3.81 mm centres. Confirm actual housings and retention with all plugs seated. J9 has four pins ordered FC_TX_PIN, FC_RX_PIN, +5V, GND. Identify this separately on the harness, as the three-pin reversal convention cannot protect it. The top-side test pads are 1.5 mm diameter on 3.5 mm centres. Verify J10 pin 1, cable overhang and probe clearance in the enclosure. No dedicated mounting holes are evident. Restrain the 1 mm PCB on an insulating support, strain-relieve cables and prevent contact with carbon structures. The nominal board volume is 1.728 cm³. At an illustrative 1.85 g/cm³ homogeneous laminate density this is about 3.2 g before accounting for copper, drilling and parts. Weigh the assembled board and harness separately before using the eventual combined-board mass allocation.

## Firmware integration and timing

Reviewed [cc484c9](https://github.com/Zwaliebaba/AI-glider/tree/cc484c9c26342646e377e53c354c8baa7b9c397b). Line references below use [H for hardware.c](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/target/hardware.c), [M for main.c](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/target/main.c) and [S for supervisor.c](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/src/supervisor.c). These results cover static checks and arithmetic. No device was programmed.

### Physical mapping

Compared pad nets in `Design/board1-supervisor/supervisor.kicad_pcb` with the GP LQFP32 pinout and alternate functions in ST DS13560 Rev 6, Fig. 3 and Tables 12, 13, 15. Pin numbers below are physical U1 pins. All six output paths use U3 with both active-low enables grounded. A match establishes routing and function selection. It does not establish receiver or load compatibility.

| Endpoint | Net path from MCU, including U3 input→output | U1 | Firmware selection | Assessment |
|---|---|---|---|---|
| J1.1 motor | PWM_MOTOR → 2→18 → BUF_MOTOR → R3 → OUT_MOTOR | 18 PA8 | AF2 TIM1_CH1, H175–186,213 | Match, see UCPD caveat |
| J2.1 S1 | PWM1 → 3→17 → BUF1 → R4 → OUT1 | 13 PA6 | AF1 TIM3_CH1, roll | Match, ROM caveat |
| J3.1 S2 | PWM2 → 4→16 → BUF2 → R5 → OUT2 | 14 PA7 | AF1 TIM3_CH2, pitch | Match |
| J4.1 S3 | PWM3 → 5→15 → BUF3 → R6 → OUT3 | 15 PB0 | AF1 TIM3_CH3, yaw | Match |
| J5.1 S4 | PWM4 → 6→14 → BUF4 → R7 → OUT4 | 16 PB1 | AF1 TIM3_CH4, CH7 | Match |
| J6.1 S5 | PWM5 → 7→13 → BUF5 → R8 → OUT5 | 27 PB3 | AF1 TIM1_CH2, CH8 | Match |
| J7.1 receiver TX | RC_RX via R16 to RC_RX_PIN | 31 PB7 | AF0 USART1_RX, pull-up | Match |
| J8.1 receiver RX | RC_TX via R15 to RC_TX_PIN | 30 PB6 | AF0 USART1_TX | Match, M46–66 sends no telemetry to radio |
| J9.1 | FC_TX via R17 to FC_TX_PIN | 9 PA2 | AF1 USART2_TX | Match, status every 20 ms nominal |
| J9.2 | FC_RX via R18 to FC_RX_PIN | 10 PA3 | AF1 USART2_RX, pull-up | Match |
| J10.13 | DEBUG_RX | 8 PA1 | AF4 USART4_RX, pull-up | Configured, unused receive |
| J10.14 | DEBUG_TX | 7 PA0 | AF4 USART4_TX | Match, polling |
| J10.4 / .6 / .12 | SWDIO / SWCLK / NRST | 24 PA13 / 25 PA14 / 6 PF2 | Reset defaults | Check NRST option |
| R1/R2/C8 | RAIL_SENSE | 11 PA4 | ADC_IN4, default analog | Match, accuracy conditional |
| R19 / R20 / R21 | LED_OK / LED_PILOT / LED_FAULT | 28 PB4 / 29 PB5 / 32 PB8 | GPIO active high, H188–190,210–218 | Match |

J1–J8 pins 2/3 and J9 pins 3/4 carry shared +5 V/GND. J10.3 senses +3V3, pins 5/7/11 ground, pins 1/2/8/9/10 open. U1.4 and .5 supply and ground. Remaining U1 pins 1–3, 12, 17, 19–23 and 26 are NC. H181–205, H212–218 and S47–57 supply the mappings. Verify reversed plug prevention and physical channel assignment with the actual airframe. The rudder-only design requires intended transmitter mixing or assignment to S3.

### Checks and required actions

**P1 · A halted debugger can leave the last motor command running.** H91–102 explicitly sets DBG_APBFZ1 bit 12 to stop IWDG during debug halt. The program does not request TIM1/TIM3 freeze. A halt after commanding throttle can therefore repeat pulses indefinitely with clocks and power intact. External debugger settings may differ. Even freezing a timer can leave a static high output. Disconnect propulsion during all debugging. Scope J1.1 with dummy loading during a halt. Exclude the debug freeze from release builds and verify the actual freeze registers. A physical power interlock remains necessary on the bench.

**P1 · Recovery from a software stall is delayed.** Ordinary hangs after watchdog initialization let timers repeat the previous command until reset, assuming clocks run. H95–101 uses the documented sequence. From M55–60, only completed updates feed the watchdog. With PR=2, RLR=200, nominal expiry is 201 × 16 / 32 kHz = 100.5 ms. DS13560 Table 46 gives 29.5–34 kHz over the wide operating range, hence about 94.6–109.0 ms from refresh before extra synchronization, reset, boot and ESC response. The IWDG does not validate commands. A faulty loop that keeps feeding it can persist. The default handlers in `target/startup.c:17–40` spin, including hard fault. Before H95 a software-started watchdog offers no coverage. Verify with a forced stall, SWD detached, capturing last pulse, NRST, first pulse and restart message. Require a disarmed restart, a bounded interruption approved for the exact ESC and no sustained positive command. Verify BOR_EN, BORF_LEV, BORR_LEV, nBOOT settings, NRST_MODE and IWDG_SW by reading FLASH_OPTR on each unit. The repository does not establish actual option bytes.

**P2 · Resolve PA8 dead-battery loading before layout release.** U1.18 MOT shares UCPD1_CC1. Its companion DBCC1/2 pins PA9 and PA10 (19/21) float. DS13560 Table 12 note 4 warns that the PA8 pull-down may depend on PA9 after reset. RM0444 §§7.3.16, 38.4.6 prescribe grounding DBCC inputs to disable dead-battery behavior and strobing SYSCFG_CFGR1.UCPD1_STROBE (bit 9) for unused UCPD. H160–186 omits clock enable for SYSCFG and the strobe. Enable that clock and strobe while UCPD is disabled before PWM setup. Resolve the physical bias with ST before hard-wiring anything. AN2606 Rev 71 Table 112 also identifies PA9 as a possible push-pull USART1_TX in system ROM. Check that the selected package and boot path avoid contention. A different bias may require a board edit. This is potential extra loading, not evidence that PA8 generates false high pulses. Check VOH, VOL and edges during cold start, blank-flash boot and reset. Keep all actuators detached until programmed, since ROM can also drive PA6 (S1).

**P2 · Timing and serial integrity require target tests.** H77–89 configures nominal 16 MHz HSI / 1 × 8 / 2 = 64 MHz. Range 1 after power reset, two flash wait states and 128 MHz VCO agree with RM0444 Table 13 and DS13560 Table 47. Disabled PLLP/Q fields retain zero reset encodings, which the divider tables mark reserved. Set legal divisors before any future use. H168–170 gives a 1 ms SysTick. H123–135,173–186 configure active-high PWM mode 1, PSC=63, ARR=19999, nominal 1 µs counts and 20 ms frames, CCR preload and TIM1 main output enabled. Timers start before pins switch to AF, so the first high may be shortened. S3 starts at 1500 µs before software requests 1511 µs. Updates can straddle timer boundaries across outputs. Capture all six during start and abrupt mode changes. Reject any pulse outside the approved device envelope or any startup pulse that actuates the ESC.

H117–121,196–205 give 8N1 with nominal BRR=152 for 421053 baud (+0.251% versus 420000), BRR=556 for 115108 (−0.080% versus 115200). Include HSI drift per DS13560 Table 44, peer clock tolerance and line loading. Use 3.3 V-compatible interfaces with documented partial-power behavior. A 26-byte frame occupies about 0.62 ms. H9–61 silently discards queue overflows and accepts RX data before clearing serial error flags. A 256-byte queue spans only 6.1 ms of continuous 420 kbaud traffic. M43–52 timestamps parsing rather than arrival. Record overflow, framing, noise and overrun counts, invalidate affected frames and bound queue age. Stress both links simultaneously while timing SysTick and update intervals. The enabled external IRQs match ST CMSIS 27/28 and `.vectors` offsets 0xAC/0xB0 in the built ELF. No explicit priority separation is configured. A sustained overload can delay processing. Host tests do not bound this latency.

For timely scheduling, an already decoded decision can wait up to about 5 ms for M55 and another 20 ms for a preloaded PWM change. From last accepted frame, strict expiry after 500 ms radio or 100 ms flight-computer silence means about 525 or 125 ms to the next changed pulse start under those assumptions. Add pulse completion, ESC recognition and mechanical delay. These are estimates, not guaranteed maximums. S71–99 ignores repeated or unready flight frames without immediate expiry. Verify short intermittent faults and deliberate mode-switch takeover in addition to complete silence.

**P2 · The 5 V indicator cannot protect against a fast sag.** H137–158 sets PCLK/2 = 32 MHz and 160.5 sampling cycles (5.02 µs) on channel 4. The 10 kΩ pair with 100 nF gives 5 kΩ and a nominal 0.50 ms time constant. H221–223 assumes 3.300 V reference. Ideal 5.0 V yields approximately 3102 counts, 4.5 V about 2792. With actual VREF=3.0 V, 4.2 V would display about 4.62 V. Opposing 1% divider errors add ±1% before ADC/reference errors. M55–60 samples every 5 ms and S173–201 waits over 100 ms and indicates low supply via LED logic only. A scope at U3 and U1 is essential. Compare ADC reports with a calibrated meter during slow rail sweeps, then separately measure short dips.

H143–155 initiates calibration but omits the correction specified in RM0444 §15.3.3 p346. Read CALFACT, increment with saturation at 0x7F and write back while enabled and idle per §15.12.15. Verify on the selected die. ES0548 §2.6.2 warns about RES resetting when CFGR1 is written after ADEN. This code already expects 12-bit resolution. Configure CFGR1 before enabling to avoid dependence on that behavior and check §2.6.6 for low VREF and relevant silicon revision. No evidence that this small correction alone resolves reference drift.

### Primary sources

- ST [DS13560 Rev 6](https://www.st.com/resource/en/datasheet/stm32g0b1kb.pdf), §§3.5, 5 and tables cited above.
- ST [RM0444 Rev 6](https://www.st.com/resource/en/reference_manual/rm0444-stm32g0x1-advanced-armbased-32bit-mcus-stmicroelectronics.pdf), FLASH_OPTR, RCC_PLLCFGR pp179–181, §§7.3.16, 8.1.1, 15.3.3, 15.12, TIM1/TIM3 PWM mode, §28, DBG_APBFZ1/2 and §38.4.6.
- ST [ES0548 Rev 4](https://www.st.com/resource/en/errata_sheet/es0548-stm32g0b1xbxcxe-device-errata-stmicroelectronics.pdf), §§2.6, 2.12 and silicon identification table.
- ST [AN2606 Rev 71](https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf), Table 112.
- ST [CMSIS device header](https://github.com/STMicroelectronics/cmsis-device-g0/blob/master/Include/stm32g0b1xx.h), retrieved SHA256 `0c6827b0a4d1405b4ce4f4f547a9d60d3ab1124b18e0377c7f76c3ef8d8e8e7f`. Cross-checked RCC enables, IRQ numbers, APB freeze bits and selected peripheral offsets against `target/registers.h`.

## Functional safety and failure analysis

**Hold flight testing.** Manual command selection is independent of the flight computer's control algorithm. It still depends on one receiver, one supervisor, one buffer and a shared electrical supply. Loss of the BEC can disable all four. This is acknowledged in the [board notes, lines 25–29](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor/README.md#L25-L29). The limits of that design must be explicit in the operating requirements.

### Evidence and conventions

All references use commit `cc484c9c26342646e377e53c354c8baa7b9c397b`. S denotes [supervisor.c](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/src/supervisor.c), H denotes [hardware.c](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/target/hardware.c), and T denotes [supervisor_test.c](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/supervisor/tests/supervisor_test.c). Numbers after letters are source lines. AP means flight computer control, disabled by default (S47–59). The only flight computer and vision results here concern their planned interfaces.

The [schematic](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/Design/board1-supervisor/supervisor.kicad_sch) connects +5V to J1–J8 pin 2, J9 pin 3, U3 pin 20 and D1's anode. U3 pins 1 and 19 are grounded. PA8 drives PWM_MOTOR through U3 pins 2 and 18, R3 and J1 pin 1. R9 biases the input. [TI SCLS269Q §4.3](https://www.ti.com/lit/ds/symlink/sn74ahct541.pdf) specifies 4.5–5.5 V operation.

Severity denotes the credible consequence **if** the stated failure occurs. P0 denotes potential dangerous propulsion or loss of control, P1 a major functional fault, P2 reduced margin. This analysis assigns no field probabilities. Wiring and control logic are observed. Equipment responses, physical fault manifestations and recovery times remain conditional until measured. In the table, *fallback* means a request for 1000 µs MOT and servo widths of 1500/1500/1511/1500/1500 µs. A request requires functional power, GPIO, buffer, ground and actuators to reach the aircraft.

### Armed stall, receiver reboot and supply recovery

Times below are relative to the **last accepted channel frame** for link expiration. Voltage thresholds can be crossed in a different order with each receiver, BEC and load. This is a conditional sequence for Stage 1.

| Event | Power, control and outputs | Consequence and observation |
|---|---|---|
| Before the stall | +5 V nominal, U1 at 3.3 V, U3 enabled, pilot armed. Timers refresh MOT and servos every 20 ms. | Record the original command and radio traffic. The pilot has command authority. |
| Stall and sag | J1 voltage drops as current rises. D1 can isolate C2 and U2 temporarily. Below 4.5 V at U3, grounded enables provide no guarantee of correct output. U1 timers can remain active on 3.3 V. | The stalled servo loses motion. Other servos and the receiver may reset. A pulse interrupted by supply collapse or recovery can have the wrong width. ESC response unknown. |
| Receiver resets while U1 survives | Channel updates stop or may contain startup defaults. A running loop still feeds the watchdog. A filtered reading below 4500 mV for more than 100 ms sets an indication only (S178–201). | New pilot input cannot pass during the interruption. The pilot light can remain on. A brief dip may leave no warning. |
| Rail recovers before link timeout | U3 regains a valid supply asynchronously to the PWM cycle. The last pilot values and arm latch can survive. No requalification if the link never expired. | An old throttle request can immediately reappear. Check the first edge at J1 against PA8 and record the ESC's actual reaction. |
| Silence lasts over 500 ms | With a functioning supervisor, fallback starts on the next update (nominally within 5 ms), then PWM preload takes up to another 20 ms to propagate. The arm latch persists (S115–127, S169–193, H123–135). | Roughly 525 ms to the start of the first minimum frame under ideal scheduling. Add pulse duration and ESC processing. No physical stop deadline can be inferred. |
| Receiver resumes after expiration | After at least 200 ms of accepted frames with no gap over 100 ms, pilot mode returns. A retained arm-high and throttle-high command may restart propulsion. | Validate actual data freshness independently. Repeated channels with no current link statistics can also qualify. |
| Alternative branch if U1 resets | Reset may truncate an active pulse. With valid U3 supply and high-impedance U1 pins, input pull-downs tend low. Application initializes MOT at 1000 µs and all servos at 1500 µs, then waiting positions. Arm memory clears (H172–186, S62–69). | No manual commands until link qualification. Record NRST, 3.3 V, the first pulses and raw receiver startup frames. A receiver-generated switch transition may prime and arm again. |

**Proposed release criterion.** During every expected in-service servo transient, maintain all selected loads within their guaranteed limits including 4.5–5.5 V at U3, with no reset or uncommanded pulse. For injected faults beyond this envelope, document the residual loss of control and demonstrate no unintended motor restart. Use a pulsed load with propulsion disabled before testing the actual controller with propeller removed. Correlate supply, PWM and serial traces. A valid 1000 µs pulse, static low, absent pulses and a disconnected or floating input require separate ESC tests. None alone proves the rotor stops.

### Failure modes and effects

| Failure and severity | Motor, surfaces and pilot authority | Detection, recovery and mitigation |
|---|---|---|
| BEC fails or J1 power lead opens · P0 | U3, receiver and servos lose supply. U1 eventually stops. ESC power stage could still be energized. No pilot path. | Monitor J1 and J6 voltage under load. Secure the harness, select a qualified supply and verify the ESC's signal-loss stop. Independent reserve power is needed if this failure must be tolerated. |
| Servo stalls or branch shorts · P0 | Affected surface blocked. Current limiting or a shared voltage dip can remove the remaining surfaces and corrupt MOT. | Measure current and both rails with a controlled electronic load. Establish combined stall margin. If one short must be contained, test branch protection before release. |
| Transient sag or rebound · P0 | Undefined U3 operation despite a live MCU. Erroneous or missing pulses possible. | Use the timeline above. Improve BEC, wiring or load isolation. If needed, use a qualified output inhibit with defined downstream levels throughout startup and shutdown. |
| D1 open or short · P0 | Open removes processor supply. Short removes isolation and lets C2 discharge into the servo bus. Neither preserves manual control through all dips. | Compare C2 and TP2 with a scope. Check D1 polarity, voltage drop and hold-up under load. Replace defective parts. |
| Capacitor open, degraded or short · P2 to P0 | Open or high ESR reduces filtering or hold-up. A short on C1, C2 or C4 can remove the supply or overload D1/U2. | Inspect polarity, measure ripple and rail resistance unpowered. Current limit on bring-up. Qualify effective capacitance and temperature range. |
| U2 output lost or input-to-output short · P0 | U1 loses power or suffers overvoltage. +5 V devices can remain on. Output state and pilot authority cannot be assured. | Measure U1 VDD and PA4 across supply ramps. Stop for excess voltage or unexpected powered-off current. Resolve partial-power paths before powered integration. |
| Ground opens or plug reversed/offset · P0 | Undefined references or return through signal wiring can affect multiple channels. A middle supply pin does not protect all misalignments. | Continuity, keyed harness where possible, strain relief and mating-view checks. Remove power before reconnecting. |
| Two BEC or bench sources connected · P1 | Current between sources can cause damage or reset all control paths. | Disconnect one positive feed before connecting another. Preserve common signal ground. Verify with a meter before applying power. |
| U3 fault, open R3 or broken signal · P0 | One channel may be low, floating or stuck. Shared U3 failure can affect all channels despite good software telemetry. | Compare U1 PWM with the actual connector under load. Verify lost-input behavior independently. No output readback exists in H212–224. |
| ESC malfunction or miscalibration · P0 | Minimum throttle or missing pulses might sustain rotation. Surfaces may still work if the BEC survives. | Confirm endpoints, loss delay and restart policy for the selected ESC. Use independent physical propulsion isolation during bench work. Replace a controller that cannot meet stop criteria. |
| U1 brownout or reset while armed · P0 | Lost or partial PWM, followed by waiting and disarmed state if application restarts. Manual path interrupted. | Read actual reset option bytes. Trigger controlled reset at different PWM phases and test receiver boot defaults. Verify no unintended restart. |
| Firmware deadlock or fault handler · P0 | Timer peripherals can repeat prior commands while pilot input is ignored until watchdog reset. | H91–102 and main.c 55–60 imply about 100 ms nominal watchdog delay at 32 kHz. Force a halt without debugger freeze and measure physical output duration over operating limits. |
| Watchdog ineffective or debugger halted · P0 | No recovery bound if the watchdog is frozen, fails or is fed by a faulty running loop. Timers may continue indefinitely. | H94 requests watchdog freeze. Never debug with live propulsion. Test feed failure and stale timer behavior separately. Consider independent command-age supervision if required. |
| Receiver reset, unplugged or RF silent · P0 | Last command held through the timeout, then Stage 1 fallback. A qualifying reconnect can restore throttle without another arm edge (T203–219). | Capture RF loss and reboot separately. Latch propulsion off on confirmed fallback and require a deliberate rearm with low throttle. Retain surface recovery. |
| Repeated stale channels or expired link statistics · P0 | Valid-looking stale commands can sustain or restore thrust without pilot control. Zero quality suppresses new frames only while fresh (S71–85, T221–243). | Require a documented receiver freshness contract. Test silence, last-value hold, intermittent and absent statistics. A nonchanging stick position is not evidence of failure. |
| Corrupt CRSF or serial overrun · P1 | CRC rejects detected corruption, leaving previous commands until expiration. A valid but wrong frame may affect commands. | crsf.c 25–50, H40–49. Count UART faults and dropped bytes, discard errored frames and replay corrupt streams. Verify timely fallback under load. |
| Wrong surface trim or sign · P0 | Commanded fallback can induce excessive turn or dive. No correction during RF loss. | Verify actual directions, end stops and safe initial trim from the chosen airframe. The 1511 µs rudder setting is provisional (supervisor/README.md 57–59). |
| Flight computer crash, reboot, frozen counter or not-ready · P1 | Stage 1 ignores AP authority. In active AP, rejected updates leave the last command valid until over 100 ms after the last accepted one. A short interruption can resume with no fallback. | S87–100, 148–158. Test interruptions shorter and longer than 100 ms and explicit not-ready. Specify immediate withdrawal policy, then qualify recovery and pilot takeover. |
| AP generates plausible but incorrect commands · P0 future | Changing counter plus ready can pass erroneous commands. Active AP ignores stick-only takeover. Pilot can switch AP off with a working link. | S102–112, 145–158. Verify the mode switch, define explicit override priority and limit actuator commands to validated travel. Require low effective throttle before arming. |
| Radio lost in pilot mode with healthy AP · P0 future | AP can take over with motor armed even when the previous switch was off. No live pilot authority. | S145–150. Verify intended policy, transition throttle and radio reacquisition. Demonstrate navigation and reserve behavior separately before enabling. |
| Flight computer electrical fault · P0 | J9 pin 3 can load the same +5 V even while AP is disabled. A fault can defeat manual control. | Test current-limited loads before integration. Isolate or protect the branch if independent operation is required. |
| Vision computer fault · P1 future | No direct Board 1 command path is shown. Bad requests may influence AP or a shared power fault may affect all systems. | Design/glider-design.md 128–135. Verify request rejection, stale-data timeout and electrical fault containment once hardware exists. |

### Two additional host checks

Both checks reused the project's Bench helper (T49–90), 5 ms decisions and 20 ms channel frames. They test software commands only.

- **Receiver-generated arm transition, Stage 1.** Starting with a fresh supervisor, feed accepted low arm and low throttle defaults for 240 ms, then arm high at low throttle for 20 ms, then 1700 µs throttle for 20 ms. Observed primed, then armed, then 1700 µs MOT. An actual receiver must be checked for synthesized defaults before live data. The logic cannot distinguish this sequence from an intentional pilot action.
- **Arming in AP mode, future stage.** With AP allowed, both links qualified and AP requesting 1600 µs, select AP while disarmed. MOT was 1000 µs. Raising the arm switch with pilot throttle at 988 µs produced 1600 µs MOT within the next 20 ms of simulated input. S115–127 checks pilot throttle alone, S188–193 uses AP throttle. Block arming outside pilot mode or require verified low effective throttle from both sources.

No physical tests were performed. These scenarios do not establish that a specific receiver will synthesize defaults or that a specific ESC will spin.

## Proposed bench acceptance plan

**None of these physical tests has been run.** Remove the propeller, physically disconnect propulsion and secure the airframe. Use a dummy load or logic analyzer in place of the ESC during fault tests. Keep people clear of linkages. Never hot-plug the programmer or actuators during these tests. Use one supply at a time. Stop for unexpected current limit after inrush, heating, rail overshoot, a reset during normal demand, an unexplained pulse or a loss of control.

Use a programmable current-limited supply, DMM, oscilloscope with short grounds or differential probes, current probe or Kelvin shunt, adjustable electronic load, logic analyzer with UART decoding, ST-LINK and the exact flight harness. Save traces with firmware hash, MCU revision, option bytes, receiver settings and power configuration. If channels are limited, repeat identical stimuli with a common trigger. Measure with respect to local grounds.

| Step | Setup and stimulus | Acceptance and stop conditions |
|---|---|---|
| 1 · Unpowered | Check outline, solder, J10 orientation, D1–D4 and C1/C2 polarity, U2 tab, shorts and reversed plugs. Meter J1.2 to J6.2 and J9.3, header grounds to TP1, C2+ to U2.1, and U2.3 to TP3. | Shared 5 V continuity is expected. Confirm no hard shorts from either supply to ground after charging, verify D1 direction and confirm harness polarity at the loose end. Investigate inconsistent results before applying power. |
| 2 · First ramp | Board only. Feed J6.2 at 5.00 V with J6.3 return, 100 mA initial limit per board README. No BEC, receiver, servos or programmer. Capture C2+, TP2, C5 and PA4 during startup. | Expect ≈5 V raw, raw minus D1 drop at C2, ≈3.3 V at TP3/C5 and ≈2.5 V at PA4 in steady state. Use 3.20–3.40 V as an initial diagnostic window under the assumed ±3% limit. Check startup versus ST input limits, including PA4 ≤ VDDA + 0.3 V and no positive injection. Investigate current-limit cycling before increasing the limit. |
| 3 · Boot and SWD | Observe blank boot on J2.1 and J1.1. Power down, fit verified J10 cable with target voltage sense only, flash and verify readback. Record BOR, boot selection, watchdog and reset options. Check cold start, NRST, watchdog and slow ramps. | Boot the application every time, stable 115200 baud console, expected LED and reset cause. With no valid radio expect 50 Hz MOT at 1000 µs after initialization. S1/S2/S4/S5 at 1500 µs and S3 at 1511 µs after the first logic update. Inspect first and last pulses separately. No above-off command accepted by the selected ESC during boot or reset. |
| 4 · UART and control | Verify electrical levels before connecting J7 TX from receiver and J8 RX into receiver. Use the actual 420000 baud CRSF setup. Check all channels and endpoints, reverse sense, unplug/reconnect and arm high at startup. | Validate decoded frames, no direction conflict, no arming from startup high, no arming with throttle above 1050 µs. Confirm steering authority returns after qualification. Record actual pulse widths, frequency error and ESC off threshold across supply and temperature. A missing pulse, static low, high impedance and 1000 µs each require their own ESC test. |
| 5 · Radio and restart | With dummy load, replay silence, zero-quality reports, repeated channels with no further statistics, receiver defaults, reconnect with throttle high and rapid receiver resets. Exercise RF loss on the chosen receiver while logging raw bytes. | For stage 1 require that sustained loss leads to a measured off state, stale data cannot restore thrust, and the agreed positive re-arm sequence is necessary after confirmed loss. Measure from last valid frame to pin and ESC response separately. The current implementation allows roughly 525 ms to the next off pulse start on silence. Reject if this exceeds the aircraft hazard budget. |
| 6 · Transient load | Begin with electronic load steps covering measured movement/reversal currents and worst rated start or stall duration. Avoid shorting a real servo. Trigger at U3.20 below 4.5 V. Repeat at several PWM phases. Probe U3.20/10, C2, C5, NRST, J7, PA8, J1.1 and a servo output. | Under normal worst load, U3 stays 4.5–5.5 V and all devices meet tighter limits. No resets, missing frames, wrong commands or hot connectors. Capture recovery overshoot. With isolated dummy outputs only, sweep controlled interruptions through 0.1, 0.5, 1, 2 and 5 ms, then longer receiver restarts within component limits. Reject unsafe pulses or uncommanded recovery. |
| 7 · Watchdog and hang | With propulsion isolated, halt a bench build while generating nonminimum PWM, then separately simulate a stalled main loop without debug freeze. Capture both timers, reset and first pulses. | Confirm debug hazard and prohibit attached debugger in operation. Check independent reset against measured LSI and programmed timeout, then disarmed restart. Include the downstream ESC hold time when assessing the total delay. |
| 8 · Actual peripherals | Power down between connections. Add one unloaded servo, then the intended set with representative loads. Before BEC use, physically remove the J6 source, test BEC standalone and verify the single supply path. Test ESC with motor disconnected where supported. Use an appropriately guarded propeller-free fixture for any required motor response check. | Independently confirm off, signal loss, truncated pulses, receiver recovery and power cycling. No spontaneous rotation, unsafe servo excursion, binding, supply collapse or corrupted frames. Repeat for the actual cable routing and low battery. Record temperatures and RF performance. |
| 9 · Later autopilot | Keep disabled until separately validated. Simulate not-ready frames, stuck and changing counters, failed computation, mode switch and stick movement, radio loss, reboot and simultaneous faults. | Prove actual pilot takeover, fresh commands, safe arming of the selected source and defined recovery. Confirm manually trimmed fallback settings for each airframe before depending on them. |

The pilot, hardware owner and test operator should review the captures and close unresolved risks before considering controlled flight. The numerical current examples in the power section illustrate sensitivity and do not set a safe load limit for unspecified hardware.

## Verification record

The review used a clean, shallow checkout of the default branch. The GitHub commit and local HEAD agreed. All 38 tracked paths were inventoried. Board 1 was the only board with fabrication files in the reviewed commit. The planned flight and vision computers lack circuits to verify. Generated artifacts and harnesses lived outside the checkout.

| Check | Result | Limits |
|---|---|---|
| Host, CMake 4.5.1 and GCC 14.2.0 | 2/2 CTest targets passed, aircraft_test and supervisor_test | A pass includes the existing restore-throttle policy. |
| Cortex-M0+ cross-build, Arm GCC 14.2.1 | Linked, 5924 B text, 0 B data, 1624 B BSS. Binary generated. | No flashing, target execution, worst-case stack measurement or timing certification. |
| Additional host scenarios | Four drivers, with traces and source in the [evidence folder](evidence/). Independent driver compared held commands after one zero-quality report, recurring zeros, silence and no statistics. | Controlled software stimuli. Receiver, ESC and physical rail responses unknown. |
| KiCad 10.0.9 and matching libraries | ERC 0 errors and 0 warnings. DRC with refill and schematic parity 0 violations, 0 unconnected pads, 0 parity issues. | The initial missing-library warnings disappeared after configuring matching libraries. Limits include 0.30 mm edge rule. The reports list ignored checks below. |
| Manufacturing comparison | All eight plotted layers, both drill files and the job file matched regenerated data after normalizing tool build suffix and timestamps. All 47 placement data rows matched. | Current generation agrees with source. Supplier interpretation, mechanical tolerances, approved parts and stock remain open. |
| Sizing script | Planned 176 g aircraft, vision enabled, 3.69–6.20 W level, 11.4–17.7 W climb, 97–162 min model estimate. | [sizing.py](https://github.com/Zwaliebaba/AI-glider/blob/cc484c9c26342646e377e53c354c8baa7b9c397b/sizing/sizing.py#L10-L27) assumes 0.6 W non-vision avionics. At 5 V this is 120 mA even with lossless conversion. Replace with measured mission-average draw and conversion losses. Use separate peak sizing. |

ERC ignored single-use global labels, four-way joins, SPICE issues and footprint filters. DRC ignored missing courtyards, track endpoints off via centers, tuning profiles, footprint filters and type-to-pad matching. These settings are documented in the saved reports. The independent physical checks therefore matter.

### Reproduction

From the repository root, run these commands in a POSIX shell. They create a temporary copy of the reviewed commit and the [supporting files](evidence/), keeping generated files outside the checkout. The evidence folder includes `run.sh`, C test drivers, `compare.py`, logs and reports. The drivers use the existing test helper and public interfaces. They print observations rather than asserting a new safety policy.

```sh
set -eu
work=$(mktemp -d)
mkdir "$work/src"
git archive cc484c9c26342646e377e53c354c8baa7b9c397b | tar -x -C "$work/src"
cp -R Review/evidence "$work/evidence"
cd "$work"
cmake -S src -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
cmake -S src -B build-arm --toolchain "$PWD/src/cmake/cortex-m0plus.cmake"
cmake --build build-arm
python3 src/sizing/sizing.py
(cd evidence && sh run.sh "$PWD/../src" > rerun.txt && diff -u traces.txt rerun.txt)
cp -R src/Design/board1-supervisor board-copy
cd board-copy
kicad-cli sch erc -o erc.txt supervisor.kicad_sch
kicad-cli pcb drc --schematic-parity --refill-zones -o drc.txt supervisor.kicad_pcb
kicad-cli pcb export gerbers -o regen/ -l F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,B.Silkscreen,F.Paste,Edge.Cuts supervisor.kicad_pcb
kicad-cli pcb export drill --excellon-separate-th -o regen/ supervisor.kicad_pcb
kicad-cli pcb export pos --format csv --units mm -o pos.csv supervisor.kicad_pcb
python3 ../evidence/compare.py
```

## Action list and final verdict

| When | Action and deliverable |
|---|---|
| Before ordering | Correct the 48 mm drawing and verify enclosure fit. Obtain written DFM acceptance for J10, 0.339 mm edge clearance, 1 mm stock and the header process. Decide the DBCC bias and whether this batch is solely for characterizing the existing supply design. Approve an exact procurement list and vendor preview. Regenerate and recheck all outputs after any change. |
| Before power-up | Label the one-source rule and replace the ambiguous test sequence. Inspect the first assembly, verify polarity, pin 1, cable and resistance, keep loads detached, set the current limit and arrange waveform capture. |
| Before powered operation | Qualify the receiver and ESC, change stage 1 motor permission, add regression tests based on the traces, verify reset options, measure power and command timing, and demonstrate safe recovery. Keep steering separate from propulsion permission. |
| Revision B if justified | Put C7 beside U3, improve return paths, provide a VLOGIC test point and improve connector keying. Add an undervoltage-safe inhibit, isolated sensing or branch protection where fault requirements or measurements demand it. Do not rely on an OE pull-up alone below the buffer's rated voltage. |
| Later stages | Check the 1S boost budget using measured demand. Protect the supervisor from J9 power faults. Establish authority, override, arming and failure rules before enabling the AP. Review each new board on its own evidence. |

### Open questions for the owner

1. Which receiver model, firmware, CRSF output mode and failsafe settings will be used? Can it prove live control after RF loss and reboot, including when telemetry disappears?
2. Which ESC/BEC, battery, servo models, count, cable lengths and connectors will be fitted? What does that ESC actually do for minimum throttle, loss of signal and signal recovery?
3. Is a positive re-arm after confirmed stage 1 loss acceptable? What maximum hold time and which individual faults must preserve steering or prevent restart? Those requirements determine whether power isolation is necessary.
4. Is 48 × 36 mm acceptable with mated plugs? Which assembler can confirm the land pattern, chosen connector variant, edge margin and parts list?

**Final judgment.** I would not order the current package unchanged. The two most immediate manufacturing risks are a dimensional misunderstanding and the J10 solder joint margin. The largest electrical risk is a common supply failure that defeats several control paths at once. The clearest software risk is renewed thrust demand from apparently fresh data. For my own prototype I would first resolve the mechanical and assembly questions, separate motor re-arming from the return of steering, and instrument the shared supply before choosing any larger redesign. A bench prototype can answer those electrical questions. Flight testing requires measured evidence that the actual aircraft can tolerate its intended loads and failure cases.
