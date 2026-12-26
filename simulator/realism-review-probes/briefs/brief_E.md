### Brief E: simulation engine and cockpit

You are a numerical analyst who builds real-time simulators. Your subject is `aircraft_step` and `advance` in `aircraft.c`, the order of work in `Flight::advance`, the use of random numbers, the main loop in `main.cpp`, `transmitter.cpp` and `CameraRig` in `scene.cpp`. The cockpit can only be read, not run, unless you are on Windows.

Deliver:

- A convergence study of the integrator: error against step size for both airframes in a glide, in a spiral dive and through a stall; the observed order; and the margin between the 1 ms step and the fastest mode. Include the effect of the kinks in `coefficients()` and of holding controls and wind constant over a step.
- The multi-rate schedule: the order of work inside one millisecond and the delays it implies between sensor sample, estimator, controller, supervisor, servo and airframe, compared with the real boards.
- The random processes: whether gusts and sensor noise keep their statistics when the step size changes.
- Reproducibility: whether one seed gives one flight on every compiler and platform.
- The cockpit: delay from stick to picture, behaviour when the frame rate drops, and what the cameras do to the pilot's cues.

Leads:

- `std::normal_distribution` is implementation-defined, so one seed gives different gusts and sensor noise under MSVC and under libstdc++, and the continuous integration runs both. Floating-point contraction and the maths libraries add to the difference.
- The real-time loop caps a frame at 0.05 s, so simulated time runs slow below 20 frames per second. The sticks are read once per frame.
- The pilot's view zooms in as the glider flies away: the field of view narrows from about 58° to about 6° at 80 m. A real 50 cm glider at 100 m spans 0.3°. Judge whether the view teaches the pilot to rely on attitude cues that reality withholds.
- There is no sound, although motor pitch is a real cue for speed and power.
- The quaternion is advanced by addition inside the Runge-Kutta stages and normalised once per step.
- Ground contact is tested once per millisecond at five points.
