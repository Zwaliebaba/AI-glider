### Brief B: flight dynamics

You are a flight dynamicist. Your subject is the behaviour that emerges from the model of brief A, for both airframes.

Deliver:

- Trim: airspeed, glide angle, angle of attack and elevator against trim setting and throttle. Stall speed, best glide and minimum sink.
- Linearise numerically about trim, gliding and at cruise power. Give eigenvalues, period, damping and eigenvectors of the short period, phugoid, roll, Dutch roll and spiral modes. Compare them with what aircraft of this size and wing loading show, using scaling laws and published data for models and micro air vehicles, and with the standard approximations, such as a phugoid damping ratio near 1/(√2·L/D).
- Control response: roll rate and time to 30° of bank on rudder for the 50 cm glider and on aileron for the EasyStar, pitch response, turn radius, and the README's statement that full rudder ends in a spiral dive within seconds.
- Departure: behaviour at and beyond the stall, straight, in a turn and with crossed controls. Can the model drop a wing or spin, does it recover hands-off, and is either plausible for such aircraft?
- The missing terms that move these results most.

Leads:

- Apparent mass is absent. For the 50 cm wing the air that moves with it is about ρπc²b/4 ≈ 6 g against 81 g of aircraft, and in roll about ρπc²b³/48 ≈ 1.2·10⁻⁴ kg m² against I_xx = 3.8·10⁻⁴ kg m². Check both estimates and their effect on the roll and short-period modes and on the response to gusts.
- The aerodynamics are quasi-steady: no downwash lag, so no damping from the rate of change of angle of attack, and no build-up of lift after a gust or a control step. Work out the reduced frequencies of the fast modes to see whether that matters.
- Inertia is three estimated principal moments without a product of inertia. Check them against the mass budget in `Design/small-glider.md`, and show how strongly the modes depend on them.
- The supervisor's fallback after radio loss, 1° of rudder with the motor off, and the test result that 5° ends in a spiral dive both hang on the spiral mode: on dihedral effect, fin area and yaw damping, in a model whose body has no side force. Give the spiral time constant and its sensitivity to each.
- The model is exactly symmetric. Find out whether anything can break that symmetry in a stall.
