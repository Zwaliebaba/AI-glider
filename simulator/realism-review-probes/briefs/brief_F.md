### Brief F: validation, calibration and uncertainty

You are a specialist in system identification and uncertainty quantification. Your subject is every parameter, the tests, the documents and the plan for stage 3.

Deliver:

- A provenance table for every parameter of both airframes and for the constants of `flight.cpp` and `sensors.cpp`: value; origin (measured, maker's figure, derived by formula, estimated, or tuned until a behaviour appeared); and a plausible range with the reason.
- Sensitivity: local derivatives and a Monte Carlo run over those ranges, a few hundred samples, for trim speed, sink, stall speed, mode time constants, the bank reached with 1° and 5° of fixed rudder, climb rate and endurance. Name the few parameters that carry most of the variance.
- Robustness of the software verification: fly the scenarios of `autopilot_test` over the same spread, with a patched copy of `flight.cpp`. Report the share that passes, and so whether today's pass is a property of the software or of one parameter set.
- A validation plan for stage 3. Manoeuvres: glides at several trims, doublets or 3-2-1-1 inputs on each axis, a phugoid release, rudder steps into a spiral, power steps, stalls. Signals, rates and accuracy, within the logging budget stated in `Design/small-glider.md`. Which parameters each manoeuvre identifies, and by which method. What the simulator needs for the comparison: parameter files, replay of logged surface commands, trajectory export for both airframes. And what can be measured now without flying: mass, centre of gravity, inertia by a swing test, control throws, static thrust and current against throttle, hand-glide tests.
- The stand-in problem. The final aircraft is the Ranger 600: 60 cm, 85 g, ailerons, a 65 mm pusher propeller. The simulator flies a dropped 50 cm rudder-elevator design in its place. Say which conclusions transfer, which do not, and what a Ranger model needs.

Leads:

- `aircraft_test` checks the model against `sizing.py`. That is consistency, not validation.
- Comments in the parameter sets show values tuned to behaviour: a tail area chosen so that 2° of elevator does not end in a dive, a tail incidence chosen for a trim speed.
- Nothing can load a parameter set, replay a logged flight or export a trajectory from `Flight` without recompiling. `glide` covers only the 50 cm glider with fixed controls.
- Every test flies one parameter set per airframe. The seeds vary only the noise.
