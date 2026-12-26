# Specialist F: validation, calibration and uncertainty

Repository `/work/AI-glider` at commit `b1a6712`. Nothing inside the repository was changed.
Every probe is in `/work/realism-review/F/`.

How the numbers were obtained, in short:

- **Parameter spread.** Each uncertain number has a low and a high value (provenance table, section A). Draws are uniform and independent between them, seed 20261225. Open loop: 300 draws per airframe. Closed loop over airframe parameters: 150 draws per airframe. World and sensor constants: 100 draws per airframe. Seed study: 60 seeds. Wind tables: 30 seeds per cell.
- **Two variants.** "Trimmed" (T) re-solves the tail incidence of every drawn airframe so that it glides at the nominal trim speed with neutral elevator, as a builder does on the first flights. "As drawn" (U) leaves the tail incidence as drawn. T is the main result. U shows what the drawing alone predicts.
- **Copies of the code.** The Monte Carlo runs on copies of `aircraft.c`, `flight.cpp` and `sensors.cpp` in which the hard-coded constants can be set. At default settings the copies reproduce the repository bit for bit: 60 model derivatives to 17 digits, all 745 lines of `autopilot_test -v`, and `flight_test` (section 6.1).
- **Sampling error.** A share of 90% from 150 draws has a 95% interval of about 85% to 95%; a share of 60% from 60 seeds about 47% to 72%; a share from 30 seeds about plus or minus 18 percentage points at 50%.
- **The ranges are my judgement** unless the table says otherwise. With a triangular instead of a uniform distribution over the same ranges, every near-linear spread shrinks by a factor of 0.71. The one-at-a-time swings in section C let anyone rescale.

Literature was not opened in this session (network restricted). Every reference below is marked "from memory, unverified".

---

## 1. Verdict

1. Neither airframe is validated. Of the 73 numbers or groups of numbers that define the two airframes, the world and the sensors, none is measured on a built aircraft, 5 come from a maker, 19 follow from the design or from `sizing.py`, 4 were tuned until the model behaved, 43 are estimates without a stated source and 2 are numerical choices. `aircraft_test` compares the model with `sizing.py`, which shares its assumptions.
2. What flies under feedback is robust against that uncertainty: every `autopilot_test` check passes for 91% of 150 drawn 50 cm airframes and 97% of 150 drawn EasyStars, and the flight is lost in 3% and 0%.
3. What flies without feedback or near the stall is not: the hands-off throw (D8), the 1° fallback in wind (D1), the stall margin (D11), the full-throttle climb (D10) and the transfer to the Ranger 600 (D14) each change their answer inside the plausible spread.
4. About fifteen parameters carry about 80% or more of the variance of every observable in the spread table. Nine of them can be measured on the bench now; the others need ten flight manoeuvres that fit in the 6 kB/s log.
5. The simulator cannot be validated yet: parameters are compiled in, nothing reads a log and `Flight` writes no trajectory.

---

## 2. Findings

### F1

- **ID:** F1
- **Title:** The hands-off throw (D8) is verified at one launch speed in still air, and that point sits on the stall boundary
- **Class:** validation gap
- **Where:** `simulator/src/flight.cpp:11` (`kLaunchSpeed = 7.5`), `:50` (3° nose-up), `:67`, `:177-180` (ground rule); `simulator/tests/flight_test.cpp:45-55` (one flight, seed 1, no wind)
- **Now:** v_throw = wind + R(attitude) · (7.5, 0, 0) m/s for both airframes. "Landed" if sink < 2.0 m/s and airspeed < 10 m/s and |bank| < 35° and pitch > -25°. Without wind the gust term is zero, so the seed changes nothing and the flight is exactly symmetric.
- **Reality:** Launch speed is a pilot variable, roughly 5 to 10 m/s for a hand throw (judgement, no source). The surplus over trim speed becomes a zoom of height (V0² - V²) / 2g. Trim speeds are 5.90 and 8.16 m/s, so 7.5 m/s is 1.27 times trim for the 50 cm glider and 0.92 times trim for the EasyStar.
- **Effect:** 50 cm, calm, 7.5 m/s: the glider zooms from the hand at 1.8 m to 2.52 m, slows to 4.53 m/s (stall speed 5.10 m/s), reaches 6.76° body angle of attack (stall break at 6.47°), and touches down at 1.62 m/s sink after a peak of 1.83 m/s (limit 2.0). Soft landings out of 30 seeds:

  | Launch speed | Calm | Wind 0.3 m/s | 1 m/s | 2 m/s | 4 m/s |
  |---|---|---|---|---|---|
  | 50 cm, 5.5 to 6.5 m/s | 100% | 100% | 100% | 63 to 77% | 30 to 40% |
  | 50 cm, 7.0 m/s | 100% | 100% | 70% | 53% | 27% |
  | 50 cm, 7.5 m/s (the test) | 100% | 23% | 27% | 33% | 23% |
  | 50 cm, 8.0 m/s | 0% | 0% | 0% | 17% | 13% |
  | EasyStar, 5.5 to 6.0 m/s | 0% | 0% | 0% | 0 to 3% | 3 to 7% |
  | EasyStar, 6.5 m/s | 100% | 90% | 53% | 23% | 13% |
  | EasyStar, 7.5 m/s (the test) | 100% | 100% | 100% | 90% | 47% |
  | EasyStar, 9.0 m/s | 100% | 100% | 93% | 60% | 23% |

  In calm air the 50 cm glider lands softly for 5.0 to 7.5 m/s and crashes from 8.0 m/s (sink 2.45 m/s). The EasyStar lands softly for 6.5 to 9.5 m/s. With 0.3 m/s of wind (gusts of 0.06 m/s) the stalled 50 cm glider drops a wing to 25° within 0.4 s and hits at 2.4 to 2.7 m/s. Over the airframe spread at 7.5 m/s in calm air, 90% of 150 drawn 50 cm airframes land softly (carriers: stall blend width and C_Lmax) and 99% of EasyStars. Over the world spread, which draws the launch speed from 5.5 to 9.0 m/s, 66% and 82%.
- **Evidence:** probe. `./probe_throw a50`, `./probe_throw es`, `./probe_throw3 a50|es`, `./probe_throw2 a50 0.3 2`, `./probe_touchdown a50 throw <wind> 1 60` (output in sections 6.6 and 6.7).
- **Touches:** software verification (D8), pilot practice (D13 launch, D12 guidance)
- **Change:** Give `Flight::launch` the speed, pitch and bank as arguments, with the airframe's trim speed as default. In `flight_test` fly a grid (speed 0.9 to 1.3 times trim, pitch 0 to 10°, wind 0, 1, 2 and 4 m/s, 30 seeds) and assert a share and the touchdown sink distribution instead of one flight.
- **Test:** D8 holds if at least 95% of throws at 0.95 to 1.15 times trim speed land softly in wind up to 1 m/s. In stage 3, twenty logged hands-off throws (manoeuvre M8) give the real launch speed, pitch and touchdown sink.
- **Effort:** S
- **Confidence:** high for the numbers (deterministic, reproduced with two programs); medium for the wing drop, which depends on the stall model (lift falls from 0.95 to about 0.3 within 3°, an estimate)

### F2

- **ID:** F2
- **Title:** The 1° rudder fallback (D1) is verified in still air only; bank is a steep function of rudder angle and rigging, and in 4 m/s of wind 40% (50 cm) and 67% (EasyStar) of descents end as a crash
- **Class:** validation gap
- **Where:** `simulator/src/flight.cpp:27`, `:35-36` (1520 µs, "25 degrees of rudder at full travel"); `supervisor/src/supervisor.c:55-56` (default 1511 µs); `simulator/tests/flight_test.cpp:103-123` (seed 1, no wind); `sim/tests/aircraft_test.c:72-74`, `:148`
- **Now:** rudder = (pulse - 1500) / 500 · max_deflection = 1.0° at 1520 µs. The test passes with a steady spiral of 9.7° bank and 0.90 m/s mean sink (50 cm) and 15.7°, 1.08 m/s (EasyStar).
- **Reality:** The pulse-to-angle gain depends on horn geometry (the supervisor README says so: 1511 µs is 1° only with equal arms), and small servos centre to about ±1° at the surface (judgement). The steady bank per degree of rudder is not a design number but the ratio of fin power to dihedral effect, both estimates here.
- **Effect:** Steady state after 60 s (the same after 180 s), nominal airframes:

  | Rudder | 50 cm: bank, speed, sink | EasyStar: bank, speed, sink |
  |---|---|---|
  | 0.5° | 4.8°, 5.94 m/s, 0.86 m/s | 9.2°, 8.42, 0.88 |
  | 1° | 9.7°, 6.06, 0.89 | 15.7°, 8.90, 0.97 |
  | 2° | 21.0°, 6.63, 1.05 | 24.9°, 9.98, 1.22 |
  | 3° | 37.0°, 8.11, 1.59 | 32.7°, 11.21, 1.59 |
  | 4° | 58.2°, 11.37, 3.57 | 40.1°, 12.66, 2.12 |
  | 5° | 68.8°, 13.92, 6.04 | 47.2°, 14.29, 2.87 |

  Over the trimmed spread (300 draws): bank at 1° is 6.9 / 10.1 / 14.1° (50 cm, 5th / 50th / 95th percentile) and 9.7 / 16.5 / 28.0° (EasyStar). The smallest whole angle that ends in a spiral dive is 3 / 4 / 6° and 3 / 5 / 8°; it is 3° or less in 22% and 14% of airframes, so a rigging error of +2° on top of the 1° reaches it in one airframe out of five. Carriers for the 50 cm bank: control effectiveness 67%, outer dihedral 15%. For the EasyStar: outer dihedral 33%, wing lift slope 22%, mass 12%, control effectiveness 11%. Survival in wind, nominal airframe, 60 seeds: 50 cm 100% (calm), 100% (2 m/s), 60% (4 m/s); EasyStar 100%, 67%, 33%. Over 150 drawn airframes with the test's seed: 99 / 97 / 65% and 94 / 83 / 37%. The EasyStar spiral flies at 8.9 m/s at 1° and at 9.98 m/s at 2°, against a "crash" limit of 10 m/s that both airframes share. For comparison, the 20° circle flown by the autopilot after radio loss (D2) lands softly in 30 / 30 / 29 of 30 flights at 0 / 2 / 4 m/s (50 cm) and 30 / 30 / 27 (EasyStar).
- **Evidence:** probe. `./probe_rudder` (6.4), `python3 analyze_ol.py a50|es` (6.3), `python3 analyze_cl.py cl_seeds_<a>.csv` and `cl_mc_<a>.csv` (6.8, 6.9), `./probe_touchdown <a> fallback <wind> 1 30`, `./probe_d2 <a>` (6.7).
- **Touches:** software verification (D1, D2), pilot practice (D12: when to take over), design numbers (the fallback pulse)
- **Change:** Fly the fallback test at 0, 2 and 4 m/s with 30 seeds and at 0.5, 1, 2 and 3° and report shares and touchdown sink. Put the pulse-to-angle gain and the fallback pulse per airframe in the parameter file. Scale the 10 m/s ground rule with the airframe (for example 1.5 times trim speed).
- **Test:** Stage 3 manoeuvre M6: rudder offsets of 1, 2 and 3° held 30 s with the motor off; steady bank and speed per degree against the table above. Set the fallback pulse from the measured curve at 10 to 15° of bank.
- **Effort:** S
- **Confidence:** high for the numbers; medium for the bank per degree in reality, which rests on control effectiveness 0.55 and the dihedral model

### F3

- **ID:** F3
- **Title:** The stall margin (D11) rests on one unmeasured number, and the closed-loop tests accept airspeeds below the model's own stall speed
- **Class:** uncertain parameter
- **Where:** `sim/src/aircraft.c:27`, `:58` (`max_lift` 0.95 and 1.0), `:143-157` (stall model); `sizing/sizing.py:12-13` (`CL_MAX = 0.95`, `STALL_MARGIN = 1.25`); `flight/src/control.c:17`, `:30` (cruise 6.4 and 8.4 m/s); `simulator/tests/autopilot_test.cpp:95`, `:174`, `:260`
- **Now:** C_L = clamp(a (α - α0), ±C_Lmax), blended over 3° into 1.1 sin 2α clipped at 0.8. Stall speed of the trimmed aircraft: 5.10 m/s (50 cm, C_L 0.908 with 2.0° up elevator) and 6.61 m/s (EasyStar). Cruise is 1.255 and 1.270 times that. The tests allow a lowest speed of 0.85 - 0.06 · wind = 0.61 of cruise at 4 m/s, and 0.70 with a broken sensor.
- **Reality:** V_s = sqrt(2 m g / (ρ S C_Lmax)). For thin cambered or flat foam wings at Reynolds numbers of 30 000 to 60 000, C_Lmax lies between about 0.8 and 1.15 (Selig and others, Summary of Low-Speed Airfoil Data, 1995 to 1997; Pelletier and Mueller, Low Reynolds number aerodynamics of low-aspect-ratio thin, flat and cambered-plate wings, 2000; both from memory, unverified). Stall speed in the model is 0.80 of cruise (50 cm) and 0.79 (EasyStar), so the test floors of 0.61 and 0.70 lie below it.
- **Effect:** Stall speed 4.62 / 5.03 / 5.57 m/s (50 cm) and 5.84 / 6.38 / 7.11 m/s (EasyStar). Cruise over stall 1.149 / 1.272 / 1.386 and 1.181 / 1.316 / 1.438; below 1.2 in 24% and 8% of airframes. C_Lmax carries 80% and 71 to 74% of that variance, mass 15% and 23 to 26%. Closed loop, 50 cm: every `autopilot_test` check passes in 96% of airframes with a margin of 1.2 to 1.3 but in 50% of those below 1.15 (10 airframes); EasyStar: 100% above 1.2, 58% between 1.15 and 1.2 (12 airframes). With gusts 1.4 to 1.75 times the model's (0.28 to 0.35 of the mean wind instead of 0.20), the EasyStar with a blocked airspeed tube in 2 m/s of wind slows to 6.8 m/s while its estimate reads 9.4 to 9.6 m/s, stalls and drops a wing to 53°; that check passes in 6% of 35 such draws against 100% of 44 draws with gusts up to 1.1 times. In the nominal tests the lowest speed is 5% (50 cm, 4 m/s wind), 6% (EasyStar, blocked tube) and 10% (EasyStar, 4 m/s wind) above the stall speed.
- **Evidence:** probe. `python3 analyze_ol.py`, `python3 hard_rows.py cl_mc_<a>.csv ol_<a>_T.csv`, `python3 analyze_cl.py cl_worldB_<a>.csv world_<a>.csv`, `./probe_gust es 1.6 2 2 9.5` (6.3, 6.9, 6.10).
- **Touches:** design numbers (D11), software verification (D6, D9), D4 (cruise speed)
- **Change:** Make the test floor a multiple of the airframe's stall speed (lowest speed at least 1.05 V_s, more in a turn). Run the suite with C_Lmax at 0.80 and 1.15. Set the cruise speed as a multiple of the measured stall speed.
- **Test:** Stage 3 manoeuvre M7: stalls with the motor off, decelerating at about 0.3 m/s per second, wings level and at 20° of bank. Stall speed to ±0.3 m/s gives C_Lmax to ±12%.
- **Effort:** S
- **Confidence:** high

### F4

- **ID:** F4
- **Title:** The software checks fly one parameter set and one set of world constants; over the plausible spread the feedback scenarios hold, and gust intensity is the constant that breaks bands
- **Class:** validation gap
- **Where:** `simulator/tests/autopilot_test.cpp:269-290` (one airframe set; `holds` with seeds 1 to 5 at 0, 2 and 4 m/s; every other scenario one seed and one wind); `simulator/src/flight.cpp:95-101` (gusts); `simulator/src/sensors.cpp:19-25`, `:40-81`
- **Now:** Gusts are a first-order process with a 2 s time constant and standard deviations of 0.20, 0.20 and 0.08 of the mean wind; sensor noise, offsets and delays are single values.
- **Reality:** Each of these is an estimate with a range of a factor of 2 to 5 (table A). Over open grass in neutral conditions, standard deviations of about 0.17, 0.13 and 0.09 of the 10 m wind follow from 2.4, 1.9 and 1.25 times the friction velocity (Panofsky and Dutton, Atmospheric Turbulence, 1984; from memory, unverified); in convective weather they are larger.
- **Effect:** Share of draws in which every check of a scenario passes:

  | Study | Airframe | All `autopilot_test` scenarios pass | Band left, flight kept | Flight lost |
  |---|---|---|---|---|
  | Airframe parameters, 150 draws, test seeds | 50 cm | 90.7% | 6.0% | 3.3% |
  | Airframe parameters, 150 draws, test seeds | EasyStar | 96.7% | 3.3% | 0% |
  | World and sensor constants, 100 draws | 50 cm | 51% | 49% | 0% |
  | World and sensor constants, 100 draws | EasyStar | 60% | 39% | 1% |
  | Seeds 1 to 60, nominal | 50 cm | 96.7% | 3.3% | 0% |
  | Seeds 1 to 60, nominal | EasyStar | 100% | 0% | 0% |

  Airframe spread: level hold in calm, both rescues and flight without GNSS pass in 100% for both airframes; level hold in 4 m/s passes in 93% and 98%; height lost in the rescue is 2.3 / 2.7 / 3.4 m (50 cm) and 2.3 / 3.2 / 3.9 m (EasyStar, the worse of the two sides) against a band of 15 m (D7). World spread: no scenario of the 50 cm glider loses the flight; bands are left in level hold at 4 m/s (27%, and 22% for the EasyStar; carrier: gust intensity), level hold in calm (23%, "circle: highest height" up to 3.6 m against 3 m, carrier: barometer noise) and with a blocked airspeed tube (14% and 38%, carrier: gust intensity, see F3). Estimator errors stay inside their bands in 199 of 200 draws; the exception is an EasyStar speed error of 2.33 m/s against 2.3 m/s. Largest values over both airframes: attitude 4.4° against 6°, height 2.11 m against 2.5 m, position 6.1 m against 7 m.
- **Evidence:** probe. `./run_cl.sh mc|world ...`, `./cl <a> <samples> <out> 1 60 seeds`, `python3 analyze_cl.py` (6.8 to 6.10).
- **Touches:** software verification (D4, D5, D6, D7, D9)
- **Change:** Add a robustness target that flies the `autopilot_test` scenarios on 20 to 50 drawn parameter sets and reports shares, with a threshold (for example no lost flight and at least 85% inside the bands). Add a gust-intensity case of 0.30 of the mean wind.
- **Test:** The target itself. In stage 3, level legs in 2 to 4 m/s of wind (M9) give the gust standard deviation and time scale from airspeed minus ground speed.
- **Effort:** M
- **Confidence:** high for the shares given the ranges; the ranges are judgement

### F5

- **ID:** F5
- **Title:** The full-throttle climb that `aircraft_test` checks is an unstable equilibrium that only exact symmetry keeps alive
- **Class:** validation gap
- **Where:** `sim/tests/aircraft_test.c:84-90`, `:150`; `sim/src/aircraft.c:159-162`, `:182` (thrust along the body axis through the centre of gravity, no torque, no slipstream)
- **Now:** The test starts wings level with neutral controls and full throttle and reads 2.27 m/s (50 cm, 5.57 m/s, 27° pitch) and 4.58 m/s (EasyStar, 6.99 m/s, 43° pitch). No term breaks the symmetry, so the bank stays exactly zero.
- **Reality:** The constant term of the lateral characteristic equation is E = g [(L_β N_r - L_r N_β) cos θ0 + (L_p N_β - L_β N_p) sin θ0]; the second bracket is negative for a conventional aircraft, so a steep climb destabilises the spiral mode (Etkin and Reid, Dynamics of Flight, 1996; from memory, unverified). Real aircraft add propeller torque, slipstream on the fin and a thrust line off the centre of gravity, none of which is modelled.
- **Effect:** Spiral root in that climb: +0.40 per second (50 cm, doubles in 1.7 s) and +0.76 per second (EasyStar, 0.9 s); positive in 99% and 97% of trimmed airframes. Started from 0.001° to 5° of bank, hands off: the 50 cm glider settles at 1.30 m/s of climb, 36.6° of bank and 8.08 m/s; the EasyStar at 0.2 to 0.5 m/s, 53° and 16.4 m/s. EasyStar at 60% throttle: 2.50 m/s symmetric against 0.31 to 0.43 m/s. The 50 cm glider at 60% throttle stays within 9° of level and climbs 0.96 to 0.99 m/s. Spread of the wings-level climb: 1.30 / 2.20 / 3.09 m/s and 2.74 / 4.03 / 4.88 m/s (carriers: static thrust 49% and 69%, zero-thrust speed 43% and 19%); hands-off: 0.51 / 1.12 / 1.82 and -0.50 / 0.13 / 1.02 m/s. Under a levelling pilot script the climb is fine: 17 / 29 / 40 m and 38 / 55 / 79 m after 20 s.
- **Evidence:** probe and derivation. `./probe_climb3`, `./ol` matrices with `python3 analyze_ol.py` (6.3, 6.5).
- **Touches:** design numbers (D10), pilot practice (D12: a full-throttle climb needs active levelling), software verification (the `aircraft_test` climb band)
- **Change:** Start the climb check from 1° of bank and report both the wings-level and the hands-off value, or hold the wings level with a stated law. State in the README that the open-loop climb number assumes a levelled aircraft.
- **Test:** Stage 3 manoeuvre M2: throttle steps from level flight, hands off for 3 s, bank growth against the predicted doubling time; then levelled climbs for the climb rate.
- **Effort:** S
- **Confidence:** high that the model behaves so; medium that the real doubling time is as short, because torque, slipstream and thrust line are missing

### F6

- **ID:** F6
- **Title:** The 50 cm glider stands in for the Ranger 600 in speed only; the lateral behaviour that D1, D2, D4 and D8 rest on does not carry over to an aileron wing with little dihedral
- **Class:** validation gap
- **Where:** `Design/small-glider.md:23` ("with ailerons, elevator and rudder"), `:116` ("nearly the same speed"); `sim/src/aircraft.c:23-24` (4° and 16° dihedral, no ailerons); `sizing/sizing.py:31` ("RANGER_CHORD = 0.09 # m, a guess")
- **Now:** The stand-in is a rudder-elevator glider with 16° outer dihedral: spiral root -0.44 per second, 1° of rudder gives 9.7° of bank.
- **Reality:** The Ranger 600 Stunt has ailerons; its dihedral, wing area, tail sizes, centre of gravity and control throws are not in the repository. A wing with ailerons normally has a few degrees of dihedral.
- **Effect:** Ranger-like airframe (span 0.60 m, chord 0.09 m, 85 g, 65 mm propeller, same tail volumes and aerodynamic constants, re-trimmed to 5.90 m/s):

  | Observable | 50 cm | Ranger-like, 4° and 16° | 5° dihedral, ailerons | 3° | 1° |
  |---|---|---|---|---|---|
  | Sink, m/s | 0.855 | 0.737 | 0.729 | 0.728 | 0.728 |
  | Glide ratio | 6.83 | 7.95 | 8.04 | 8.04 | 8.05 |
  | Stall speed, m/s | 5.10 | 5.25 | 5.19 | 5.19 | 5.18 |
  | Spiral root in the glide, 1/s | -0.437 | -0.398 | +0.004 | +0.108 | +0.211 |
  | Spiral root in level cruise, 1/s | -0.244 | -0.230 | +0.135 | +0.228 | +0.321 |
  | Bank after 60 s of 5° rudder | 68.8° | 61.9° | 42.1° | 38.2° | 34.5° |
  | Full throttle, hands off: climb, m/s | 1.30 | 1.14 | -0.28 | -0.62 | -0.94 |
  | Bank after 60 s of 1° rudder | 9.7° | 8.8° | 21.8° | 28.2° | 33.3° |
  | Climb power at full throttle, W | 8.7 | 10.8 | 10.8 | 10.8 | 10.7 |
  | Power at rest, full throttle, W | 11.1 | 16.4 | 16.4 | 16.4 | 16.4 |
  | Level power at 6.4 m/s, W | 3.14 | 3.18 | 3.16 | 3.16 | 3.16 |
  | Endurance, min | 71 | 70 | 70 | 70 | 70 |

  Stall speed, level power and endurance carry over within 4% (given the same drag coefficients, which are estimates for both); the sink is 14% lower, and full-throttle power is 23% higher in the climb and 48% higher at rest because of the 65 mm propeller. The lateral numbers do not: with 5° of dihedral the 1° fallback gives 22° of bank and the spiral mode is neutral to unstable. Flown with the 50 cm controller settings (rudder only), the 5° wing leaves the bank bands in level hold, rescue (46° against 40°) and both sensor failures and does not climb on the stick; the 3° wing cannot hold a circle and loses the flight; the 1° wing cannot be flown by rudder at all. In its lateral behaviour the Ranger is closer to the EasyStar model (spiral root -0.05 and +0.05 per second, 15.7° per degree of rudder) than to its stand-in.
- **Evidence:** probe. `./ol a50 ranger.csv ranger_T.csv 0 6 retrim ranger_T.samples.csv`, `./cl a50 ranger_T.samples.csv cl_ranger.csv 0 4 mc` (6.11).
- **Touches:** design numbers and software verification (D14, and through it D1, D2, D4, D8), pilot practice (D12)
- **Change:** Buy and measure the Ranger now (`Design/small-glider.md:100` already says this can happen now) and give it its own parameter file. Until then, state in the simulator README that only speed, sink and power of the stand-in carry over.
- **Test:** Bench measurement M0 of the Ranger; then the open-loop table of section B for the measured set; then manoeuvres M5 and M6.
- **Effort:** M
- **Confidence:** high for the direction (dihedral dominates the spiral root in every draw); low for the Ranger numbers themselves, because its geometry is guessed

### F7

- **ID:** F7
- **Title:** The simulator cannot be compared with a flight: parameters are compiled in, no logged commands can be replayed and `Flight` exports nothing
- **Class:** validation gap
- **Where:** `simulator/src/flight.cpp:5-31` (constants in an anonymous namespace, `config_of`), `sim/src/aircraft.c:16-77` and `:92-113`, `:146-155` (hard-coded constants), `simulator/src/sensors.cpp:8-25`; `sim/src/glide.c:13-35`
- **Now:** Two parameter sets returned by C functions; 13 aerodynamic constants inside functions; world and sensor constants as `constexpr`. `glide` prints a trajectory for the 50 cm glider with fixed elevator, rudder and throttle. No file is read anywhere in `sim/src`, `simulator/src` or `flight/src`.
- **Reality:** Validation is the comparison of a measured response with the response of the model to the same inputs from the same initial state, and the adjustment of named parameters with stated uncertainty (Klein and Morelli, Aircraft System Identification, 2006; Jategaonkar, Flight Vehicle System Identification, 2006; both from memory, unverified).
- **Effect:** Every parameter change needs a recompile, and my Monte Carlo needed patched copies of three source files. A stage 3 log could not be used for anything but plots.
- **Evidence:** source. `grep -rn "fopen\|ifstream\|ofstream\|fstream" sim/src simulator/src flight/src supervisor/src` returns nothing; the only file output is the renderer's screenshot.
- **Touches:** software verification, design numbers (all of D1 to D14, through stage 3)
- **Change:** (1) A parameter file (key = value) for `AircraftConfig`, the 13 constants and the world and sensor constants; the two nominal sets become files that the tests read. (2) A command-line program that replays logged servo pulses and throttle from a logged initial state. (3) An export of true state, sensor values and controls in the record format of the flight log, for both airframes. (4) The estimator and controller run on a logged sensor stream on the PC. (5) A fitting harness (section D).
- **Test:** Round trip: export a simulated flight, replay its commands, and require the same trajectory to rounding; then fit a simulated log made with perturbed parameters and recover them within the reported bounds.
- **Effort:** M
- **Confidence:** high

### F8

- **ID:** F8
- **Title:** `aircraft_test` checks the model against `sizing.py`, which shares its assumptions, and the bands follow the model
- **Class:** validation gap
- **Where:** `sim/tests/aircraft_test.c:1`, `:47-48`, `:89`, `:145-151`; `sizing/sizing.py:12-17`, `:59-60`, `:70`; `sim/src/aircraft.c:27-29`, `:92-95`, `:112`, `:154`
- **Now:** Shared between the two: C_Lmax 0.95, Oswald factor 0.85, profile drag scaled with Re^-0.5 from 50 000, profile drag 0.028 "midway between the sizing script's cases" (0.022 and 0.035), parasite drag area 0.016 S (midway between 0.012 and 0.020), avionics 1.35 W (0.6 + 0.75). The glide-ratio band is [6.5, 9.3] under the label "sizing: 7.0 to 9.3"; the model gives 6.83.
- **Reality:** Agreement of two calculations that start from the same guesses checks arithmetic, not the aircraft. `sizing.py:6` says of its assumptions: "Replace them with test data."
- **Effect:** The model's glide ratio is below the sizing script's pessimistic case because the model adds tail profile drag on top of the script's whole-aircraft parasite drag: without it the glide ratio is 7.76 (sink 0.755 m/s, level power 2.89 W, endurance 77 min instead of 71). Over the trimmed spread the glide ratio is 5.86 / 6.62 / 7.49 (50 cm) and 8.08 / 9.22 / 10.83 (EasyStar), the sink 0.78 / 0.88 / 0.99 and 0.75 / 0.88 / 1.00 m/s, the endurance on the whole battery 52 / 65 / 82 and 69 / 89 / 117 min. Only 9% (50 cm) and 18% (EasyStar) of the drawn airframes pass every `aircraft_test` band, so the bands describe the nominal model and are narrower than what is known about the aircraft.
- **Evidence:** source and probe. `python3 analyze_ol.py` (bands block), `ranger_T.csv` rows `a50_tail_cd0_zero` and `a50_body_drag_zero` (6.3, 6.11).
- **Touches:** design numbers (D10, D11), software verification
- **Change:** Split `aircraft_test` into physics checks (symmetry, energy, step-size convergence), a regression of the nominal numbers, and a validation test that reads measured values when they exist. Decide whether tail drag belongs to the sizing script's parasite drag and remove the double count on one side.
- **Test:** Stage 3 manoeuvre M1 (glides at 4 to 5 trims) gives the drag polar; ten glides per trim in still air give the glide ratio to about ±5%.
- **Effort:** S
- **Confidence:** high

### F9

- **ID:** F9
- **Title:** The reason given for the tail area (D3) is a trim artefact; what limits the elevator response is the static margin, which is uncertain by a factor of four
- **Class:** uncertain parameter
- **Where:** `sim/src/aircraft.c:32` ("with less, two degrees of elevator led to a dive"), `:34`, `:66` ("trims near ... with neutral elevator"), `:26`, `:57` (`wing_ahead_of_cg`), `:202` (downwash)
- **Now:** Tail area 0.0125 m², tail incidence 1.4°, static margin 0.152 chord (50 cm) and 0.112 (EasyStar). Downwash ε = 2 C_L / (π AR).
- **Reality:** With the tail incidence fixed, a smaller tail also trims faster, so both effects add. A builder re-trims. The downwash at a tail two to three chords behind the wing lies between the value at the wing, C_L / (π AR), and the far-wake value used here, and depends on the tail height in the wake (standard lifting-line result; from memory, unverified).
- **Effect:** 50 cm, speed with 2° of down elevator. Tail incidence left at 1.4°: 7.53 m/s at 0.0125 m², 8.46 at 0.010, 9.32 at 0.009, 11.4 at 0.008, 25.8 at 0.007 (the "dive"). Tail incidence re-solved for 5.90 m/s: 7.53, 7.73, 7.87, 8.09 and 8.48 m/s; no dive down to 0.007 m² (static margin 0.072). Over the trimmed spread the static margin is 0.075 / 0.174 / 0.286 (50 cm) and 0.045 / 0.127 / 0.220 (EasyStar), and the speed with 2° of down elevator 6.44 / 7.01 / 11.71 and 9.12 / 10.18 / 19.28 m/s. With a margin below 0.08, 84% (50 cm) and 72% (EasyStar) of airframes exceed 1.5 times trim speed with 2° of down elevator; above 0.12, none of the 50 cm and 0.6% of the EasyStars. Carriers of the static margin: downwash 51%, wing lift slope 23%, centre of gravity 15%, tail lift slope 8% (50 cm); centre of gravity 27%, downwash 26%, wing lift slope 21%, tail lift slope 13% (EasyStar). The tail incidence needed for the nominal trim speed ranges from -2.4° to +3.6°, so the 1.4° is a consequence of the other guesses.
- **Evidence:** probe. `sweep_tail_a50_U.csv`, `sweep_tail_a50_T.csv`, `python3 analyze_ol.py` (6.3, 6.12).
- **Touches:** design numbers (D3), pilot practice (D12: elevator sensitivity), D4
- **Change:** Reword the comment. Treat the centre of gravity as the design variable: state the static margin the tests assume and carry a low case (0.08) and a high case (0.25) through `aircraft_test` and `autopilot_test`.
- **Test:** Bench: balance point to ±2 mm. Stage 3 manoeuvres M1 (elevator angle against trim speed) and M3 (elevator doublets) give the static margin and elevator power.
- **Effort:** S
- **Confidence:** high for the sweep; medium for the range of the downwash factor

### F10

- **ID:** F10
- **Title:** Thrust is linear in the throttle, and the controller's cruise throttle is the model's own value
- **Class:** uncertain parameter
- **Where:** `sim/src/aircraft.c:159-162`; `flight/src/control.c:20-21`, `:33-34` (`cruise_throttle` 0.33 and 0.16)
- **Now:** T = T0 · throttle · (1 - V / V0). Level flight at cruise speed needs a throttle of 0.312 (50 cm) and 0.156 (EasyStar) in the model; the controller's feed-forward values are 0.33 and 0.16.
- **Reality:** For a fixed-pitch propeller the thrust goes with the square of the speed of rotation, and a brushless controller sets roughly the speed of rotation in proportion to the throttle. With T = T0 · throttle · (throttle - V / V0) the same thrust needs a throttle of 0.71 (50 cm) and 0.56 (EasyStar); with T = T0 · throttle² · (1 - V / V0), 0.56 and 0.39 (derivation; the propeller law from memory, unverified).
- **Effect:** The stick position for cruise that a pilot learns in the simulator is roughly half the real one. The slope of thrust against throttle at cruise is 1.8 times (50 cm) and 1.2 times (EasyStar) the model's with the first law. The closed loop itself tolerates a wrong thrust level: over the airframe spread the mean level throttle is 0.21 / 0.30 / 0.47 (50 cm) and 0.11 / 0.16 / 0.23 (EasyStar), and the level-hold checks pass. Power and endurance are not affected, because power follows from thrust and speed.
- **Evidence:** derivation and probe. `./ol` level trim, `python3 analyze_cl.py cl_mc_<a>.csv` ("level: mean throttle") (6.3, 6.9).
- **Touches:** pilot practice (D12), D4 (feed-forward and throttle gain), D10
- **Change:** Add a throttle-map exponent and the static thrust curve to the parameter file; measure both on a scale.
- **Test:** Bench: static thrust, current and voltage at ten throttle settings. Stage 3 manoeuvre M2.
- **Effort:** S
- **Confidence:** medium (the direction is certain; the size depends on the motor controller)

---

## 3. Sound

- **Integration.** The fastest mode is the roll mode (time constant 0.021 s for the 50 cm glider); with a 1 ms step the product of step and root is 0.05, far inside the accuracy range of fourth-order Runge-Kutta. The repository's own step-size and energy checks pass.
- **Determinism.** Same seed, same result, bit for bit; my copies reproduce all 745 lines of `autopilot_test -v`. Results can therefore be compared exactly.
- **Geometry.** Span, chord, tail arm and tail areas within building tolerance carry less than 2% of the variance of any observable.
- **Inertia.** Radii of gyration are plausible (roll radius 0.137 and 0.150 of the span). A spread of ±30% moves only the short-period frequency (44 to 50% of its variance), the Dutch roll and the roll time constant; no decision depends on them.
- **EasyStar static thrust.** 8.0 N is consistent with momentum theory for the maker's 14 A at 11 V and an efficiency of 0.6 (8.04 N).
- **Feedback scenarios.** Level hold in calm, both rescues and flight without GNSS pass for every one of 150 drawn airframes of both types. The rescue loses 2.3 to 3.9 m against a band of 15 m (D7).
- **Radio loss with the autopilot (D2).** The 20° circle lands softly in 30 of 30 flights at 0 and 2 m/s for both airframes, and in 29 and 27 of 30 at 4 m/s.
- **Estimator.** With noise up to 4 times, offsets up to 3 times, GNSS delay of 60 to 300 ms, barometer noise up to 3 times and compass disturbance up to 5 times the model's values, the estimator errors stay inside their bands in 199 of 200 draws (D5).
- **Two statements in the documents hold.** "In simulation, 4° ends in a spiral dive" (`Design/glider-design.md:118`): 4° for both nominal airframes, 3° to 6° and 3° to 8° over the spread. The EasyStar's speed range of 8 to 13 m/s: 8.16 m/s neutral, 13.15 m/s with 10% of down elevator.

## 4. Not worth modelling yet

- **Finer geometry and inertia** (taper, products of inertia, exact tail aspect ratio): below 2% of any variance, while C_Lmax, static margin and control effectiveness each move a decision.
- **Reynolds exponent and Oswald factor in more detail:** the Oswald factor carries 26% of the glide-ratio variance of the 50 cm glider and the Reynolds exponent 10% of the EasyStar's, but the glide ratio matters only through endurance, where drive efficiency, avionics power and battery energy carry about 90% for the 50 cm glider.
- **Better sensor noise models** (temperature drift, Allan variance): no flight lost in 100 world draws for the 50 cm glider and one in 100 for the EasyStar, and that one came from gusts. Measure the real noise on the bench first.
- **Battery voltage sag:** endurance is already uncertain by ±25% from drive efficiency and avionics power.
- **Tail C_Lmax and the post-stall plate constants:** no measurable share of any variance except the outcome of the hands-off throw, which should first be made a distribution (F1).
- **A second Monte Carlo with correlated or non-uniform draws:** the responses are nearly linear (rank R² 0.9 to 0.99), so the one-at-a-time swings already tell where the variance comes from.

## 5. Leads

1. **`aircraft_test` checks the model against `sizing.py`: consistency, not validation.** Confirmed. The file's first line says so; six assumptions are shared (F8); one band was widened below the script's own range (6.5 against 7.0).
2. **Comments show values tuned to behaviour.** Confirmed and extended. Tuned by comment: tail area (`aircraft.c:32`) and tail incidence (`:34`, `:66`). Tuned without comment: the drive efficiency of 0.48 puts the climb power at 8.7 W inside the script's 7 to 10 W; the controller's cruise throttle equals the model's level throttle (F10). Corrected: the reason given for the tail area is a trim artefact (F9).
3. **Nothing can load a parameter set, replay a logged flight or export a trajectory from `Flight` without recompiling; `glide` covers only the 50 cm glider with fixed controls.** Confirmed (F7). Detail: `glide` does write a trajectory to standard output, from the bare model, not from `Flight`.
4. **Every test flies one parameter set per airframe; seeds vary only noise.** Confirmed with two corrections. The seed also sets the gust sequence, and gusts scale with the mean wind, so in calm air the seed changes nothing: the throw and fallback tests of `flight_test` are one deterministic flight each. `holds` flies seeds 1 to 5 at three winds; every other scenario has one seed and one wind. The commit message of `10f782d` reports 240 flights with 40 seeds, but that scan is not in the repository.

---

## A. Provenance table

Origin: **M** measured on a built aircraft, **K** maker's figure, **D** derived from the design or from `sizing.py`, **E** estimated without a stated source, **T** tuned until the model behaved. "Bench" marks what can be measured now without flying.

### A.1 Airframe parameters (`sim/src/aircraft.c:16-77`)

| Parameter | 50 cm | EasyStar | Origin | Plausible range (50 cm; EasyStar) and reason | Bench |
|---|---|---|---|---|---|
| Mass, kg | 0.081 | 0.76 | D (mass budget); K + D ("700 g and 60 g of our boards") | 0.075 to 0.088; 0.70 to 0.85. Glue, battery, wiring | yes |
| Inertia Ixx, Iyy, Izz, kg m² | 3.8e-4, 3.1e-4, 6.7e-4 | 0.032, 0.037, 0.065 | E | ±30%. No derivation; radii of gyration plausible | yes, pendulum |
| Span, m | 0.50 | 1.366 | D; K | ±1%; ±0.5% | yes |
| Chord, m | 0.11 | 0.205 | D; K ("28 dm²") | ±3%. Mean of a tapered wing | yes |
| Inner and outer dihedral | 4°, 16° | 4°, 8° | D; E | 2.5 to 5.5 and 12 to 20; 2 to 6 and 5 to 11. Foam wings bend and set | yes |
| Wing incidence | 2° | 2° | E | 1 to 3° | yes |
| Wing ahead of centre of gravity, m | 0.006 | 0.020 | E | 0.001 to 0.011; 0.010 to 0.030. About ±5% of the chord in balance point | yes |
| C_Lmax | 0.95 | 1.0 | E (same as `sizing.py`) | 0.80 to 1.15; 0.90 to 1.25. Low Reynolds number, unknown section | no, M7 |
| Wing profile drag at Re 50 000 | 0.028 | 0.028 | D ("midway between the sizing script's cases") | 0.022 to 0.035, the script's two cases | no, M1 |
| Body drag area, m² | 0.016 · 0.055 | 0.018 · 0.28 | D (midway); E | 0.00066 to 0.00110; 0.0035 to 0.0076 | no, M1 |
| Aileron effectiveness | none | 0.35 | E | 0.25 to 0.50. Flap theory gives 0.4 to 0.6, less with gaps | no, M5 |
| Tail arm, m | 0.25 | 0.55 | D; E | ±3% | yes |
| Horizontal tail area, m² | 0.0125 | 0.045 | T ("with less ... a dive"); E | 0.0121 to 0.0129; 0.038 to 0.052 | yes |
| Vertical tail area, m² | 0.0044 | 0.020 | E | ±3%; 0.017 to 0.023 | yes |
| Tail incidence | 1.4° | 1.4° | T ("trims near 5.9 / 8 m/s") | 0.4 to 2.4° as built; -2.4 to +3.6° needed for the nominal trim over the spread | yes, then M1 |
| Control effectiveness (elevator and rudder) | 0.55 | 0.55 | E | 0.40 to 0.70. Flap theory for 30 to 40% chord, less with gaps and low Reynolds number | no, M3, M5 |
| Largest deflection | 25° | 25° | E ("Both gliders reach 25 degrees") | 20 to 30; 12 to 28. Horn geometry | yes |
| Static thrust, N | 0.75 | 8.0 | E; D from K ("150 W, 14 A from three cells") | 0.60 to 0.90; 5.5 to 9.0 | yes, scale |
| Zero-thrust speed, m/s | 13 | 22 | E | 10 to 16; 17 to 27. Pitch speed | partly, M2 |
| Propeller diameter, m | 0.10 | 0.178 | D; K | not drawn (the Ranger has 65 mm) | yes |
| Drive efficiency | 0.48 | 0.60 | T (climb power inside the script's 7 to 10 W); E | 0.35 to 0.60; 0.45 to 0.70 | yes, static |
| Avionics power, W | 1.35 | 1.35 | D (0.6 + 0.75 in `sizing.py`) | 1.0 to 2.0; 1.0 to 2.5 | yes |

### A.2 Constants inside the flight model (`sim/src/aircraft.c:79-157`, `:202`)

| Constant | Value | Origin | Plausible range and reason |
|---|---|---|---|
| Lift slope | 2π / (1 + 2 / AR) | D (lifting line) | wing 0.85 to 1.05 times, tail 0.75 to 1.10, fin 0.75 to 1.25. Low Reynolds number, body and end effects |
| Tail aspect ratios | 4.0 and 1.8 | E | inside the slope factors |
| Wing zero-lift angle | -4° | E | -5.5 to -2.5°. Unknown camber |
| Wing pitching moment | -0.08 | E | -0.11 to -0.04 |
| Oswald factor | 0.85 wing, 0.8 tail | E (same as `sizing.py`) | 0.70 to 0.95 |
| Tail C_Lmax and profile drag | 0.8, 0.025 | E | 0.60 to 0.95; 0.018 to 0.040 |
| Reynolds scaling of profile drag | (50 000 / Re)^0.5, floor at 10 000 | D (laminar plate; same as `sizing.py`) | exponent 0.3 to 0.7 |
| Stall blend | 3° into 1.1 sin 2α clipped at 0.8; drag 1.8 sin² α | E | blend 2 to 8°, plate gain 1.0 to 1.6. Thin plates stall softly |
| Downwash at the tail | 2 C_L / (π AR) | D (far-wake value) | 0.6 to 1.2 times. Tail is 2 to 3 chords behind the wing |
| Fin height above the axis | 0.05 m for both airframes | E | not drawn; one value for two sizes |
| Wing panels, aileron span | 12, outer half | numerical choice | not drawn |
| Thrust law | T0 · throttle · (1 - V / V0), no torque, no offset | E | see F10 |

### A.3 World (`simulator/src/flight.cpp`)

| Constant | Value | Origin | Plausible range and reason |
|---|---|---|---|
| Launch speed, throw time, launch pitch | 7.5 m/s, 300 ms, 3° | E | 5.5 to 9.0 m/s. One value for two airframes (F1) |
| Servo lag | 0.04 s, first order, no rate limit, no dead band | E ("about a tenth of a second for a movement") | 0.02 to 0.10 s |
| Pulse to deflection | 500 µs for the largest deflection | E | see largest deflection |
| Fallback rudder pulse | 1520 µs (supervisor default 1511) | D from the above | 0.8 to 1.2° at 20 to 30° of travel |
| Battery energy, Wh | 3.7 and 24.4 | D (1100 mAh one cell; 2200 mAh three cells) | 3.3 to 4.2; 22 to 25.5. Usable share and age |
| Wind profile | logarithmic, roughness 0.03 m, reference 10 m | D (open grass) | roughness 0.01 to 0.1 m; not drawn |
| Gusts | time constant 2 s; 0.20, 0.20, 0.08 of the mean wind | E | 0.5 to 1.75 times; 1 to 6 s |
| Ground rule | sink < 2 m/s, airspeed < 10 m/s, bank < 35°, pitch > -25° | E | not drawn. 10 m/s is 1.69 times trim for the 50 cm glider and 1.23 times for the EasyStar |
| Step, loop periods, supply | 1 ms; 20, 5, 10, 20 ms; 5.0 V | design | not drawn |

### A.4 Sensors (`simulator/src/sensors.cpp`)

| Constant | Value | Origin | Plausible range |
|---|---|---|---|
| Gyro offset and noise | 0.5 °/s; 0.1 + 0.6 · throttle °/s | E | offset 0.5 to 3 times, noise 0.5 to 4 times |
| Accelerometer offset and noise | 0.15 m/s²; 0.05 + 0.5 · throttle m/s² | E | same factors |
| Compass offset, noise, motor field | 0.02, 0.01, 0.03 · throttle of the field | E | 0.5 to 5 times |
| Magnetic dip and declination | 67°, 2.5° | D (Netherlands) | not drawn |
| Airspeed scale error, offset, noise | 3%, 0.3 Pa, 0.5 Pa | E | 0.5 to 3 times |
| Barometer noise and wander | 1.5 Pa; 8 Pa over 300 s | E | 0.5 to 3 times |
| GNSS rate, delay | 10 Hz, 120 ms | E | 60 to 300 ms |
| GNSS wander, noise, velocity noise | 1.2 and 2.5 m over 60 s; 0.2 m; 0.08 and 0.15 m/s | E | 0.5 to 2.5 times |
| Accelerometer range | 16 g | K (sensor setting) | not drawn |

Count over the 73 values (the two airframes counted separately): measured 0; maker's 5 (EasyStar mass, span, wing area and propeller; accelerometer range); derived 19; tuned 4 (tail area, both tail incidences, drive efficiency of the 50 cm glider); estimated 43; numerical choices 2.

---

## B. Spread table

Trimmed variant (T), 300 draws per airframe, seed 20261225, uniform over the ranges of section A. p5, p50 and p95 are the 5th, 50th and 95th percentile. File: `/work/realism-review/F/spread_table.md`; source data `ol_a50_T.csv` and `ol_es_T.csv`.

| Observable | Unit | 50 cm nominal | p5 | p50 | p95 | EasyStar nominal | p5 | p50 | p95 |
|---|---|---|---|---|---|---|---|---|---|
| Trim speed, neutral controls (fixed by the re-trim) | m/s | 5.90 | 5.90 | 5.90 | 5.90 | 8.16 | 8.16 | 8.16 | 8.16 |
| Sink rate in that glide | m/s | 0.855 | 0.781 | 0.882 | 0.993 | 0.829 | 0.751 | 0.880 | 1.002 |
| Glide ratio | | 6.83 | 5.86 | 6.62 | 7.49 | 9.79 | 8.08 | 9.22 | 10.83 |
| Stall speed (C_Lmax of the trimmed aircraft) | m/s | 5.10 | 4.62 | 5.03 | 5.57 | 6.61 | 5.84 | 6.38 | 7.11 |
| Trim speed over stall speed | | 1.158 | 1.060 | 1.173 | 1.279 | 1.234 | 1.147 | 1.279 | 1.399 |
| Controller cruise speed over stall speed | | 1.255 | 1.149 | 1.272 | 1.386 | 1.270 | 1.181 | 1.316 | 1.438 |
| Static margin | chord | 0.152 | 0.075 | 0.174 | 0.286 | 0.112 | 0.045 | 0.127 | 0.220 |
| Phugoid period | s | 4.22 | 3.52 | 3.93 | 5.16 | 6.49 | 5.21 | 6.00 | 8.47 |
| Phugoid damping ratio | | 0.149 | 0.129 | 0.147 | 0.192 | 0.105 | 0.068 | 0.099 | 0.179 |
| Short-period natural frequency | rad/s | 26.7 | 21.5 | 26.6 | 33.5 | 10.6 | 8.1 | 10.4 | 12.9 |
| Short-period damping ratio | | 0.94 | 0.78 | 0.90 | 1.03 | 0.83 | 0.72 | 0.80 | 0.92 |
| Dutch-roll period | s | 0.61 | 0.53 | 0.61 | 0.69 | 1.33 | 1.14 | 1.32 | 1.54 |
| Dutch-roll damping ratio | | 0.261 | 0.220 | 0.265 | 0.313 | 0.225 | 0.196 | 0.232 | 0.268 |
| Roll time constant | s | 0.021 | 0.016 | 0.022 | 0.029 | 0.030 | 0.023 | 0.032 | 0.041 |
| Spiral root, glide (positive diverges) | 1/s | -0.437 | -0.588 | -0.429 | -0.264 | -0.050 | -0.116 | -0.044 | +0.036 |
| Spiral root, level cruise | 1/s | -0.244 | -0.381 | -0.231 | -0.086 | +0.046 | -0.017 | +0.061 | +0.135 |
| Spiral root, full-throttle climb | 1/s | +0.401 | +0.103 | +0.411 | +0.790 | +0.756 | +0.437 | +0.634 | +0.890 |
| Bank after 60 s of 1° rudder | deg | 9.7 | 6.9 | 10.1 | 14.1 | 15.7 | 9.7 | 16.5 | 28.0 |
| Airspeed after 60 s of 1° rudder | m/s | 6.06 | 5.97 | 6.05 | 6.21 | 8.90 | 8.44 | 8.93 | 10.07 |
| Bank after 60 s of 5° rudder | deg | 68.8 | 46.1 | 65.5 | 78.1 | 47.2 | 35.1 | 46.1 | 59.3 |
| Airspeed after 60 s of 5° rudder | m/s | 13.9 | 8.5 | 12.1 | 18.4 | 14.3 | 11.0 | 13.1 | 23.5 |
| Smallest whole rudder angle that ends in a spiral dive | deg | 4 | 3 | 4 | 6 | 4 | 3 | 5 | 8 |
| Full rudder: time to 45° of bank | s | 0.38 | 0.32 | 0.52 | 0.87 | 2.12 | 1.59 | 3.15 | 5.84 |
| Glide speed with 2° of down elevator | m/s | 7.53 | 6.44 | 7.01 | 11.71 | 11.35 | 9.12 | 10.18 | 19.28 |
| Glide speed with 10% of down elevator travel | m/s | 8.24 | 6.55 | 7.36 | 12.97 | 13.15 | 8.81 | 10.04 | 17.54 |
| Pitch acceleration per radian of elevator | rad/s² | 495 | 292 | 463 | 735 | 63 | 39 | 58 | 93 |
| Yaw acceleration per radian of rudder | rad/s² | 57.2 | 35.5 | 58.9 | 85.0 | 11.3 | 7.4 | 11.0 | 17.5 |
| Steady roll rate per radian of aileron | 1/s | none | | | | 4.68 | 3.55 | 4.95 | 6.52 |
| Full-throttle climb, wings level | m/s | 2.27 | 1.30 | 2.20 | 3.09 | 4.58 | 2.74 | 4.03 | 4.88 |
| Electrical power in that climb | W | 8.7 | 6.2 | 9.1 | 12.9 | 124.9 | 74.3 | 115.9 | 168.1 |
| Full throttle, hands off from 1° of bank: climb at 30 to 40 s | m/s | 1.30 | 0.51 | 1.12 | 1.82 | 0.32 | -0.50 | 0.13 | 1.02 |
| Full throttle, hands off from 1° of bank: bank at 40 s | deg | 36.6 | 13.8 | 39.9 | 53.0 | 53.1 | 36.5 | 54.4 | 64.2 |
| Throttle for level flight at cruise speed | | 0.312 | 0.247 | 0.324 | 0.473 | 0.156 | 0.135 | 0.186 | 0.262 |
| Electrical power, level at cruise speed | W | 3.14 | 2.68 | 3.46 | 4.24 | 13.78 | 12.51 | 15.78 | 20.65 |
| Endurance, level at cruise speed, whole battery | min | 71 | 52 | 65 | 82 | 106 | 69 | 89 | 117 |

Shares over the same draws: spiral mode unstable in the glide 0.3% (50 cm) and 19% (EasyStar); in level cruise 0% and 89%; in the full-throttle climb 99% and 97%. Cruise below 1.2 times stall speed: 24% and 8%. Endurance uses the whole battery; at the sizing script's usable share of 0.80 multiply by 0.8 (56 min nominal for the 50 cm glider).

As drawn, never trimmed (U), same draws:

| Observable | Unit | 50 cm p5 | p50 | p95 | EasyStar p5 | p50 | p95 |
|---|---|---|---|---|---|---|---|
| Trim speed, neutral controls | m/s | 4.95 | 6.68 | 15.44 | 6.38 | 8.98 | 26.78 |
| Sink rate in that glide | m/s | 0.72 | 1.05 | 7.44 | 0.66 | 1.03 | 16.2 |
| Glide ratio | | 1.86 | 6.07 | 7.21 | 1.02 | 8.44 | 10.38 |
| Trim speed over stall speed | | 1.006 | 1.345 | 3.040 | 1.017 | 1.426 | 4.194 |
| Bank after 60 s of 1° rudder | deg | 7.3 | 13.6 | 40.1 | tumbling | 15.0 | 40.7 |
| Smallest whole rudder angle that ends in a spiral dive | deg | 1 | 4 | 6 | 1 | 4 | 7 |
| Glide speed with 2° of down elevator | m/s | 5.13 | 8.44 | 22.48 | 6.46 | 11.24 | 27.71 |

The drawing alone does not predict the trim speed: the wing's zero-lift angle carries 32% (50 cm) and 44% (EasyStar) of that variance, the downwash, wing incidence, pitching moment and tail incidence 10 to 18% each. Every number that follows from the trim speed is meaningless until the aircraft has been trimmed in flight, which is why the main table uses the trimmed variant.

## C. Which parameters carry the variance

First-order share of the variance from the one-at-a-time swing over each range (trimmed variant), confirmed by a rank regression on the 300 draws (R² 0.9 to 0.99 unless noted).

| Observable | 50 cm | EasyStar |
|---|---|---|
| Stall speed and both stall margins | C_Lmax 80%, mass 15% | C_Lmax 71 to 74%, mass 23 to 26% |
| Sink and glide ratio | wing profile drag 32%, Oswald 27%, tail profile drag 18%, body drag 11% | body drag 48%, wing profile drag 17%, Oswald 14%, Reynolds exponent 10% |
| Static margin | downwash 51%, wing lift slope 23%, centre of gravity 15%, tail lift slope 8% | centre of gravity 27%, downwash 26%, wing lift slope 21%, tail lift slope 13% |
| Speed with 2° of down elevator | downwash 58%, centre of gravity 20%, control effectiveness 10% | centre of gravity 90% (one-sided), downwash 5% |
| Phugoid period | downwash 52%, centre of gravity 25%, wing lift slope 18% | centre of gravity 46%, downwash 26%, wing lift slope 16% |
| Short-period frequency | Iyy 50%, downwash 24%, tail lift slope 19% | Iyy 44%, tail lift slope 22%, tail area 16% |
| Dutch-roll period | fin lift slope 58%, Ixx 24%, Iyy 16% | fin lift slope 49%, Iyy 19%, fin area 17%, Ixx 14% |
| Roll time constant | Ixx 86%, wing lift slope 12% | Ixx 87%, wing lift slope 12% |
| Spiral root, glide and level | outer dihedral 85 to 89% | outer dihedral 73 to 78% |
| Spiral root, full-throttle climb | static thrust 41%, zero-thrust speed 31%, outer dihedral 20% | static thrust 64%, zero-thrust speed 18%, mass 10% |
| Bank at 1° of rudder | control effectiveness 67%, outer dihedral 15%, fin lift slope 6% | outer dihedral 33%, wing lift slope 22%, mass 12%, control effectiveness 11% |
| Smallest rudder angle for a spiral dive | control effectiveness 44%, downwash 44%, centre of gravity 11% | control effectiveness 47%, centre of gravity 21% |
| Full rudder: time to 45° | control effectiveness 40%, outer dihedral 20%, largest deflection 18% | largest deflection 60%, outer dihedral 22%, control effectiveness 16% |
| Climb rate, wings level | static thrust 49%, zero-thrust speed 43%, mass 7% | static thrust 69%, zero-thrust speed 19%, mass 12% |
| Climb power | drive efficiency 38%, static thrust 33%, zero-thrust speed 27% | static thrust 53%, drive efficiency 31%, zero-thrust speed 16% |
| Level throttle | zero-thrust speed 56%, static thrust 31% | static thrust 59%, zero-thrust speed 19%, body drag 10% |
| Level power | drive efficiency 45%, avionics power 43% | drive efficiency 58%, body drag 17% |
| Endurance | drive efficiency 34%, avionics power 33%, battery energy 22% | drive efficiency 50%, body drag 17%, battery energy 7% |
| Roll rate per aileron | none | aileron effectiveness 100% |

The parameters that matter, about fifteen: C_Lmax, mass, centre of gravity, downwash factor, the lift slopes of wing, tail and fin, control effectiveness, surface travel, outer dihedral, static thrust, zero-thrust speed, drive efficiency, avionics power, battery energy, the drag sum (wing profile, body, tail, Oswald factor), and the roll and pitch inertia. Bench-measurable now (nine): mass, centre of gravity, dihedral, surface travel, static thrust, drive efficiency at rest, avionics power, battery energy, inertia. Flight only: C_Lmax, downwash, the lift slopes, control effectiveness, zero-thrust speed, the drag sum.

## D. Validation plan for stage 3

Stage 3 logs while the pilot flies. The budget is the one in `Design/small-glider.md:77`: about 40 minutes at 6 kB/s. (That line is ambiguous: 6 kB/s for 40 minutes is 14.4 MB, which fits one 16 MB chip, not two.)

### D.1 What can be measured now, without flying (M0)

| Quantity | Method | Accuracy to aim for | Parameter |
|---|---|---|---|
| Mass, balance point | scale, balance on an edge | 1 g, 2 mm | mass, wing ahead of centre of gravity |
| Span, chords, tail areas, tail arm, dihedral, incidences | ruler, inclinometer, photograph on a grid | 1 mm, 0.2° | geometry, wing and tail incidence |
| Inertia about three axes | two-string pendulum, 20 swings each, with the battery in | 5 to 10% (the air swinging with a light wing adds a few per cent) | Ixx, Iyy, Izz |
| Surface angle against pulse width, both directions, and at the fallback pulse | protractor or photograph at seven pulse widths | 0.5° | largest deflection, fallback angle, dead band |
| Servo step response | 240 frames per second video of a step | 10 ms | servo lag, rate limit |
| Static thrust, current, voltage against throttle | scale and power meter at ten settings | 5% | static thrust, throttle map, drive efficiency at rest |
| Avionics power | supply current with the motor off | 5% | avionics power |
| Battery energy | discharge at cruise power to the cut-off | 3% | battery energy, usable share |
| Sensors at rest, motor off and on | 10-minute log on the bench | | noise, offsets, barometer wander, motor field on the compass, vibration |
| Airspeed tube | car or bicycle run against GNSS, both directions | 0.3 m/s | scale and offset |
| GNSS delay | same run: lag of GNSS speed behind integrated acceleration | 20 ms | GNSS delay |
| Hand glides over grass | video from the side | 0.5 m/s | first trim, launch speed |

All of this applies to the Ranger 600 as soon as it is bought, and to the EasyStar.

### D.2 Flight manoeuvres

| | Manoeuvre | Length and repeats | Identifies | Method |
|---|---|---|---|---|
| M1 | Steady glides, motor off, at 4 to 5 elevator trims, both directions, still air | 20 to 30 s, 10 per trim | drag sum and Oswald factor (polar); elevator angle against speed gives static margin over elevator power; neutral trim speed | regression of sink over speed against C_L²; trim curve |
| M2 | Throttle steps from level flight, then levelled climbs at 50, 75 and 100% | 10 s, 5 each | thrust against throttle and speed (static thrust, zero-thrust speed, map), drive efficiency, pitch change with power, bank growth hands off | energy balance with the polar of M1; current and voltage |
| M3 | Elevator doublets or 3-2-1-1 at two speeds | pulse 0.12 to 0.25 s (50 cm), 0.3 to 0.6 s (EasyStar); 5 each | static margin, pitch damping, elevator power (control effectiveness, tail lift slope, downwash) | output-error fit of the longitudinal model with the logged elevator replayed; inertia from M0 |
| M4 | Phugoid: speed offset, then hands off | 3 to 4 periods, 15 to 25 s, 3 times | period and damping; cross-check of the glide ratio | compare with 4.2 s and 0.15 (50 cm), 6.5 s and 0.10 (EasyStar) |
| M5 | Rudder doublets, and aileron doublets where fitted, at two speeds | pulse 0.3 s (50 cm), 0.6 s (EasyStar); 5 each | Dutch-roll period and damping (fin lift slope), rudder power, dihedral effect, roll damping, aileron effectiveness | output-error fit of the lateral model |
| M6 | Rudder offsets of 1, 2 and 3° held, motor off; repeated at cruise power | 30 s each, 3 times, from at least 60 m | steady bank and speed per degree: the direct check of D1; spiral root with power | compare with the table in F2 |
| M7 | Stalls, motor off, decelerating about 0.3 m/s per second, wings level and at 20° of bank | 5 each | C_Lmax, wing drop, height lost | lowest steady airspeed, corrected with M10 |
| M8 | Hands-off throws, motor off, sticks neutral, varied effort | 20 | launch speed, pitch and bank at release, touchdown sink: the distribution behind D8 | statistics; replay from the logged release state |
| M9 | Level legs along and across 2 to 4 m/s of wind, anemometer on the field | 60 s, 6 legs | gust standard deviation and time scale, wind profile | airspeed minus ground speed; spectrum |
| M10 | Box pattern or circles at constant throttle | 2 minutes | airspeed scale and offset in flight, wind estimate, compass calibration | least squares on the wind triangle |

Total log time is about 50 to 60 minutes, so two memory fills over four to six flights. M1, M4 and M7 need still air (early morning or evening, wind under 1 m/s): thermal sink of 0.2 m/s is a quarter of the sink rate to be measured.

### D.3 Signals, rates and accuracy inside 6 kB/s

| Record | Rate | Content | Bytes per s (with 2 bytes of framing) |
|---|---|---|---|
| Inertial | 200 Hz (the estimator period of 5 ms) | gyro and accelerometer, 6 × 16 bit | 2800 |
| Commands and mode | 50 Hz | three servo pulses, motor pulse, mode | 550 |
| Airspeed | 50 Hz | differential pressure, 16 bit | 200 |
| Barometer | 25 Hz | pressure 32 bit, temperature 16 bit | 200 |
| Compass | 10 Hz | 3 × 16 bit | 80 |
| GNSS | 10 Hz | position, velocity, time, accuracy, 26 bytes | 280 |
| Battery | 10 Hz | voltage and current | 60 |
| Estimator | 10 Hz | attitude, velocity, position, wind, flags, 30 bytes | 320 |
| **Total** | | | **about 4500 of 6000** |

The remaining 1500 bytes per second allow commands at 100 Hz for the doublet flights (the short period of the 50 cm glider is 4.2 Hz, so a timing error of 10 ms is 15° of phase). Needed accuracy: airspeed 0.3 m/s (about 1 Pa of offset at 5.5 m/s, where the dynamic pressure is 18 Pa); surface angle 0.5° from the bench calibration (the bank changes 10° per degree of rudder); attitude 1 to 2°; battery current 5%. Motor current and voltage must be logged, otherwise M2 gives no efficiency.

### D.4 What the simulator needs

1. A parameter file for each airframe with all rows of section A, and the two nominal sets as files.
2. A replay program: initial state from the log, logged servo pulses and throttle through the servo model, optional logged wind.
3. An export of true state, sensor values and controls in the log's record format, for both airframes.
4. The estimator and controller run on a logged sensor stream on the PC, compared with the logged estimator records.
5. A fitting harness: output-error cost over manoeuvre segments, Gauss-Newton on at most six parameters per manoeuvre type, parameter covariance reported.
6. A robustness target that flies the scenarios over draws from the fitted covariance (F4).

Acceptance for a validated model, as a proposal: for manoeuvres not used in the fit, simulated and measured bank, pitch, airspeed and height agree within 5°, 3°, 0.5 m/s and 2 m over 10 s of replay; the fitted parameters lie inside the ranges of section A or the range is corrected.

## E. The stand-in problem

See F6. Summary: with the same aerodynamic constants and re-trimmed to the same speed, a 60 cm, 85 g wing gives stall speed, level power and endurance within 4% of the 50 cm glider and a sink that is 14% lower (sink 0.74 against 0.86 m/s, stall 5.25 against 5.10 m/s, level power 3.18 against 3.14 W, endurance 70 against 71 min, climb power 10.8 against 8.7 W because of the 65 mm propeller). These transfers assume that the drag and lift constants, which are estimates for both, are the same. What does not transfer is everything lateral, because the stand-in has 16° of outer dihedral and no ailerons: spiral stability, bank per degree of rudder (9.7° against 22° to 33°), the fallback descent, the controller settings (rudder-only against ailerons), and with them D1, D2, D4 and D8. The EasyStar model is the closer lateral analogue. The Ranger's wing area is a guess in the repository itself (`sizing/sizing.py:31`).

---

## 6. Probes and output

Directory for everything: `/work/realism-review/F/`. `R` is `/work/AI-glider`, `B` is `/work/realism-review/build` (read only). All runs single-threaded; the longest single piece took 152 s of wall time on the shared machine.

### 6.1 Patched copies and their verification

- `make_patched.py` writes `aircraft_F.c`, `flight_F.cpp`, `sensors_F.cpp` and their `.diff` files from the repository by exact-once string replacement. `extras_F.h` holds the settable constants (`g_extras`, `g_world`).
- Build:
  ```
  gcc -std=c17 -O3 -DNDEBUG -I$R/sim/include -I. -c aircraft_F.c -o aircraft_F.o
  INC="-I. -I$R/simulator/src -I$R/sim/include -I$R/supervisor/include -I$R/flight/include"
  g++ -std=c++20 -O3 -DNDEBUG $INC -c flight_F.cpp -o flight_F.o
  g++ -std=c++20 -O3 -DNDEBUG $INC -c sensors_F.cpp -o sensors_F.o
  gcc -std=c17 -O2 -I$R/sim/include -I. ol.c aircraft_F.o -lm -o ol
  g++ -std=c++20 -O2 $INC cl.cpp flight_F.o sensors_F.o aircraft_F.o $B/supervisor/libsupervisor_logic.a $B/flight/libflight_software.a -lm -o cl
  ```
- `verify_model.c` prints 60 derivative evaluations with 17 digits from the repository library and from the copy: `cmp verify_model_lib.out verify_model_F.out` reports no difference.
- The repository's `autopilot_test.cpp` and `flight_test.cpp` compiled against the copies: `verify_autopilot_F.out` (745 lines) and `verify_flighttest_F.out` are identical to the output of the prebuilt tests.
- `python3 verify_cl.py`: `cl ... full` against `autopilot_test -v`: 691 checks, 0 differences beyond the three printed decimals.
- `ol` row 0 against the repository's parameter set: "largest relative difference 0" (last lines of `run_ol.log`).
- The repository's own tests pass unchanged: `aircraft_test` 0 failures, `flight_test` 0 failures, `autopilot_test` 0 failures.

### 6.2 Samples

`python3 params.py` (300 draws, seed 20261225) writes `samples_<a>.csv` (row 0 nominal), `oat_<a>.csv` (one row at the low and one at the high end per parameter), `world_<a>.csv` and `columns.h`. Python seeds: `random.seed("20261225-<a>-model")` and `random.seed("20261225-world")`. Izz follows Ixx + Iyy in the nominal proportion.

### 6.3 Open loop

- `./run_ol.sh` runs `./ol <a> <samples> <out> <first> <last> [retrim <samples out>]` in pieces of at most 100 rows and joins them into `ol_<a>_T.csv`, `ol_<a>_U.csv`, `ol_<a>_oat_T.csv`, `ol_<a>_oat_U.csv` and the re-trimmed sample files `ol_<a>_T.samples.csv`. Log: `run_ol.log` (pieces of 38 to 152 s).
- Per row `ol` computes: glide trim (simulated as `aircraft_test` flies it, then Newton); stall sweep of the trimmed aircraft; 8-state linearisation in the glide, in level cruise at the controller's cruise speed and in the wings-level full-throttle climb; fixed rudder of 1° and 5° for 60 s; the smallest whole rudder angle with speed above 1.5 times trim or bank above 60°; full-throttle climb wings level and from 1° of bank; level trim, power and endurance; and the values of every `aircraft_test` check.
- `python3 analyze_ol.py a50 > analyze_ol_a50.out`, `python3 analyze_ol.py es > analyze_ol_es.out`: spread tables (section B), shares, `aircraft_test` band shares, variance ranking (section C). `python3 spread_md.py > spread_table.md` joins the two tables.
- Output relied on, besides the tables:
  ```
  a50 T: spiral mode unstable in full-throttle climb: 99.3%   cruise speed below 1.2 x stall speed: 24.0%
         critical rudder histogram (deg: samples): {1: 1, 2: 2, 3: 62, 4: 134, 5: 76, 6: 22, 7: 3}
         aircraft_test bands (T): ... all checks together: 9.3%      (U: 1.7%)
  es  T: spiral mode unstable in the glide: 19.3%, level cruise: 89.3%, full-throttle climb: 96.7%
         critical rudder histogram: {1: 4, 2: 6, 3: 33, 4: 87, 5: 85, 6: 48, 7: 15, 8: 17, 99: 5}
         aircraft_test bands (T): ... all checks together: 17.7%     (U: 2.7%)
  ```
- Nominal eigenvalues, 50 cm glide: short period -25.1 ± 9.2j, phugoid -0.225 ± 1.49j, roll -47.8, Dutch roll -2.77 ± 10.25j, spiral -0.437. EasyStar glide: -8.76 ± 5.89j, -0.103 ± 0.968j, -32.9, -1.09 ± 4.73j, -0.050.

### 6.4 Rudder curve

`./probe_rudder > probe_rudder.out` (repository library): bank, airspeed and sink after 60 s and 180 s for 0.5° to 6° of rudder, both airframes. The values after 60 s and 180 s agree, so these are steady spirals. Table in F2.

### 6.5 Full-throttle climb

`./probe_climb`, `./probe_climb2`, `./probe_climb3` (repository library): time histories and the symmetry test. Result: EasyStar at full throttle from 1e-9° of bank ends at 0.64 m/s of climb, 15.3 m/s and 56.7° of bank; from 0.001° to 5°: 0.2 to 0.5 m/s, 16.4 m/s, 53°. 50 cm from 0.001° and more: 1.30 m/s, 8.08 m/s, 36.6°.

### 6.6 Throw

- `./probe_throw a50 > probe_throw_a50.out`, `./probe_throw es > probe_throw_es.out` (patched copies, 30 seeds per cell): tables in F1.
- `./probe_throw3 a50; ./probe_throw3 es` (`probe_throw3.out`): calm throw against launch speed.
  ```
  a50  7.5 | landed  | 3.40 s | 18.1 m | sink 1.62, 6.60 m/s, pitch -12.1 | top 2.52 m, lowest 4.53 m/s, alpha 6.76 | largest sink 1.83
  a50  8.0 | crashed | 3.10 s | 16.7 m | sink 2.45, 7.29 m/s, pitch -18.4 | top 2.89 m, lowest 4.35 m/s, alpha 7.15 | largest sink 2.72
  es   6.0 | crashed | 1.31 s |  7.1 m | sink 3.47 ...        es 6.5 | landed | sink 1.95        es 9.5 | landed | 31.2 m | sink 1.88        es 10.0 | crashed | sink 2.07
  ```
- `./probe_throw2 a50 0.3 2` (repository library): wing drop from -0.2° to -25.2° of bank between 1.6 s and 2.0 s at 6.5° to 7.0° body angle of attack; crash at 2.67 m/s.
- `./probe_touchdown a50 throw <wind> 1 60` (repository library): soft landings 60, 11, 15, 11, 11 of 60 at 0, 1, 2, 3, 4 m/s; EasyStar 60, 60, 54, 39, 27.

### 6.7 Fallback and radio loss in wind

- `./probe_touchdown <a> fallback <wind> 1 30`:
  ```
  a50 fallback wind 2: 30 of 30 landed softly
  a50 fallback wind 4: 16 of 30 landed softly; crashed by rule: sink>=2 m/s 14, airspeed>=10 m/s 1, bank>=35 deg 2, pitch<=-25 deg 7
  es fallback wind 2: 22 of 30 landed softly; crashed by rule: sink>=2 m/s 8, airspeed>=10 m/s 8, bank>=35 deg 0, pitch<=-25 deg 5
  es fallback wind 4: 10 of 30 landed softly; crashed by rule: sink>=2 m/s 15, airspeed>=10 m/s 15, bank>=35 deg 1, pitch<=-25 deg 7
  ```
- `./probe_d2 a50; ./probe_d2 es` (`probe_d2.out`): radio loss with the autopilot, 30 seeds: landed softly 30, 30, 29, 21 (50 cm) and 30, 30, 27, 19 (EasyStar) at 0, 2, 4, 6 m/s.

### 6.8 Seed study

`./cl <a> samples_<a>.csv cl_seeds_<a>.csv 1 60 seeds` in two pieces (`run_cl_seeds.log`), then `python3 analyze_cl.py cl_seeds_<a>.csv` (`analyze_cl_seeds_<a>.out`):
```
a50: broken_airspeed 96.7 pass / 3.3 band; fallback_w0 100, fallback_w2 100, fallback_w4 60.0; throw_w2 25.0; throw_w4 15.0; all other scenarios 100
es : all autopilot_test scenarios 100; fallback_w0 100, fallback_w2 66.7, fallback_w4 33.3; throw_w2 90.0; throw_w4 43.3
```

### 6.9 Closed loop over airframe parameters

`./run_cl.sh mc <a> ol_<a>_T.samples.csv cl_mc_<a> 0 150 25` (`run_cl_chain.log`, pieces of 97 to 130 s), then `python3 analyze_cl.py cl_mc_<a>.csv ol_<a>_T.samples.csv` (`analyze_cl_mc_<a>.out`) and `python3 hard_rows.py cl_mc_<a>.csv ol_<a>_T.csv`. The check "rudder, deg" is kept out of the verdict because it only restates the drawn surface travel.
```
a50: holds_w4 93.3/4.7/1.3/0.7 (pass/band/hard/setup)  holds_w0 100  rescues 100  radio_loss 98.7/0/1.3  broken_gnss 100
     broken_airspeed 96.7/3.3  motor_failure 99.3/0/0.7  throw_w0 90.0/0/10.0  climb_w0 100
     fallback_w0 98.7  fallback_w2 97.3  fallback_w4 64.7      autopilot_test scenarios together 90.7/6.0/3.3
     cruise/stall in [0,1.15): 10 rows, 50.0% pass; [1.15,1.2): 31 rows, 90.3%; [1.2,1.3): 52 rows, 96.2%; [1.3,..): 57 rows, 93.0%
es : holds_w4 98.0/2.0  holds_w0 100  rescues 100  radio_loss 100  broken_gnss 100  broken_airspeed 98.0/2.0  motor_failure 100
     throw_w0 99.3  climb_w0 96.7/3.3  fallback_w0 94.0/0.7/5.3  fallback_w2 83.3  fallback_w4 36.7   autopilot_test scenarios together 96.7/3.3/0
     cruise/stall in [1.15,1.2): 12 rows, 58.3% pass; above 1.2: 137 rows, 100%
```

### 6.10 World and sensor constants

`./run_cl.sh world <a> world_<a>.csv cl_worldB_<a> 0 100 34` (`run_cl_world.log`), then `python3 analyze_cl.py cl_worldB_<a>.csv world_<a>.csv` (`analyze_cl_world_<a>.out`):
```
a50: holds_w4 73/27/0  holds_w0 77/23/0  rescues 100  radio_loss 100  broken_gnss 100  broken_airspeed 86/14/0  broken_barometer 100  broken_compass 100  throw_w0 66/0/34
     autopilot_test scenarios together 51/49/0
es : holds_w4 78/22/0  holds_w0 100  broken_airspeed 61/38/1  throw_w0 82/0/18   others 100     autopilot_test scenarios together 60/39/1
es broken_airspeed largest bank: gusts x0.5-0.9 100% of 34 (median 1.2 deg); x0.9-1.1 100% of 10; x1.1-1.4 71% of 21; x1.4-1.75 6% of 35 (median 48.7 deg)
```
`./probe_gust es 1.6 2 2 9.5` (patched copies, gust intensity 1.6 times, blocked airspeed tube, 2 m/s wind, seed 11): true airspeed 6.83 m/s at 11.0 s with the estimate at 9.35 m/s; bank 1.0° at 11.6 s, 53.3° at 13.1 s. `./probe_gust a50 <g> 0 4`: largest bank in level hold 5.8°, 7.1°, 8.5°, 21.2° at 1.0, 1.2, 1.4, 1.6 times.

### 6.11 Stand-in

`ranger.csv` holds the Ranger-like rows and two drag what-ifs. `./ol a50 ranger.csv ranger_T.csv 0 6 retrim ranger_T.samples.csv`; `./cl a50 ranger_T.samples.csv cl_ranger.csv 0 4 mc`. Failed checks with the 50 cm controller settings: polyhedral row: only fallback in 4 m/s; 5° dihedral: bank bands in level hold, rescue (46.4° and 46.6°), without GNSS (15.1°) and with a blocked tube (17.9°), "stick back climbs"; 3° dihedral: "circles" fails, lowest height -29 m, flight lost with a broken sensor; 1° dihedral: the scripted climb does not reach 30 m.

### 6.12 Tail sweep

`sweep_tail_a50.csv` (tail area 0.007 to 0.016 m²), `./ol a50 sweep_tail_a50.csv sweep_tail_a50_U.csv 0 13` and the same with `retrim`: numbers in F9.

### 6.13 Not done

- The parameter draws are independent; no correlation between, for example, C_Lmax and the stall blend was tried.
- Launch pitch, bank and yaw rate at release were not varied (the patch exposes the launch speed only).
- The closed-loop Monte Carlo used the test's own seeds; seeds and parameters were not varied together.
- No literature was opened; every reference is from memory.
