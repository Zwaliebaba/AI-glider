### Brief A: aerodynamic and propulsion model

You are an aerodynamicist for small aircraft at low Reynolds numbers. Your subject is the force and moment model itself: `coefficients()`, `derivative()`, `thrust()`, `aircraft_power()`, `aircraft_init()` and the two parameter sets in `sim/src/aircraft.c`. Whole-aircraft behaviour belongs to brief B.

Deliver:

- The model's lift curve, drag polar and pitching moment, for the wing section and for the whole aircraft, from −20° to +60° angle of attack, at the Reynolds numbers both airframes actually fly at. Set them against published measurements for comparable thin cambered foam or plate sections. Starting points: the UIUC low-speed airfoil data (Selig and others), Pelletier and Mueller on thin plates at low aspect ratio, and Selig's paper on full-envelope modelling of small radio-controlled aircraft, which builds a model of the same kind.
- Thrust and electrical power against airspeed and throttle, compared with measured data for propellers of 65 to 100 mm and of 7 inches, for example the UIUC propeller database.
- The force and moment terms that are missing or wrongly sized, each with its effect on trim speed, glide ratio, stall speed, climb rate, static margin and control power.

Leads:

- Every wing strip uses the finite-wing lift slope 2π/(1 + 2/AR) and its own C_L² induced drag. Strips do not influence each other. Compare span loading, roll damping and the order in which panels stall with lifting-line theory.
- Stall: lift is linear up to C_Lmax and then blends, over the equivalent of 3° of angle of attack, into a flat plate with C_L = 1.1 sin 2α limited to ±0.8 and an added drag of 1.8 sin²α. C_Lmax is the same for positive and negative angles, has no hysteresis and does not depend on Reynolds number. At Reynolds numbers of 30 000 to 60 000, laminar separation makes all three questionable.
- Profile drag is c_d0·(Re/50 000)^−0.5 with a floor at Re = 10 000, and does not change with angle of attack before the stall.
- The wing's pitching moment coefficient is −0.08 at every angle of attack, also when stalled. The centre of pressure does not move aft in the stall.
- Downwash at the tail is 2C_L/(πAR) from the wing's mean lift coefficient at that instant. That gives dε/dα ≈ 0.61 for the 50 cm wing and 0.46 for the EasyStar. There is no lag and no loss of dynamic pressure at the tail.
- Each tail is a single panel with aspect ratio 4.0 or 1.8 and C_Lmax 0.8 on both airframes, and the fin sits 5 cm above the centre of gravity on both. A control surface shifts the panel's angle of attack by 0.55 times its deflection up to 25°, with no loss of effectiveness at large deflection.
- The body is an isotropic drag area at the centre of gravity. It produces no side force, lift or moment, and it does not alter the wing's dihedral effect. The wing sits at the height of the centre of gravity.
- Thrust is T₀·throttle·(1 − V/V₀) along the body axis through the centre of gravity. There is no thrust-line moment (the README admits this for the EasyStar), no torque reaction, no gyroscopic moment and no slipstream. A stopped or windmilling propeller has no drag in the glide.
- The battery is a fixed store of energy. Thrust does not fall as the cell voltage sags under load or with discharge.
