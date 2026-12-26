### Brief C: atmosphere, ground and launch

You are a boundary-layer meteorologist with flight-test experience. Your subject is `Flight::wind`, `step_wind`, `launch`, `step_throw` and `check_ground` in `simulator/src/flight.cpp`, and the way `aircraft_step` receives the wind.

Deliver:

- The statistics of the simulated turbulence: intensity per axis, spectrum, and time and length scales against height and airspeed. Compare them with the Dryden or von Kármán low-altitude models of MIL-HDBK-1797 and with measurements over open grassland between 2 and 120 m. These aircraft fly at 6 to 8 m/s, so a gust is a large share of the airspeed.
- What `autopilot_test` would show under a standard turbulence model: patch a copy and compare the excursions in height, speed and bank.
- Launch and landing: what a pilot who practises here would learn wrongly.
- The missing features of the atmosphere, ranked by effect.

Leads:

- Gusts are three independent first-order random processes with a time constant of 2 s at every height and airspeed, and standard deviations of 0.20·W horizontally and 0.08·W vertically, where W is the mean wind at 10 m. Intensity and scale do not change with height. The gusts are not frozen in space, so flying faster does not shorten them.
- The wind is the same over the whole aircraft, as the README says. The panel model already works with a local velocity per panel, so a gradient along the span and between wing and tail could enter there. Work out how much roll and pitch disturbance is missing for spans of 0.5 m and 1.37 m.
- The mean wind follows a logarithmic profile with a roughness length of 0.03 m, floored at 0.5 m of height, and always comes from the north. There are no shifts or lulls, no thermals or sink although the small glider sinks at less than 1 m/s, and no turbulence behind the trees, which are scenery.
- Air density is fixed at 1.225 kg/m³.
- Launch: 0.3 s of prescribed straight acceleration to 7.5 m/s of airspeed, whatever the wind, at 3° nose up, wings level and without rotation. Aerodynamics are off until release, and every throw is the same.
- Ground: the flight ends at the first touch of one of five points. There is no ground effect, slide, bounce or roll-out. "Landed" and "crashed" use the same thresholds for 81 g and for 760 g: sink below 2 m/s, airspeed below 10 m/s, bank below 35°, pitch above −25°.
