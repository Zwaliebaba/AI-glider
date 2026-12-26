### Brief D: sensors, actuators and links

You are an avionics engineer for navigation sensors. Your subject is `simulator/src/sensors.cpp`; `step_servos`, `step_supervisor`, `step_autopilot_link` and the battery handling in `flight.cpp`; and, as the consumer, `flight/include/flight/*.h` and `flight/src/estimator.c`.

Deliver:

- A table for each sensor: the error terms that are modelled, with their values; the terms a real part has, from the datasheets of the Sensirion SDP31 and the u-blox MAX-M10S, which are chosen, and from typical parts for the inertial sensor, barometer and compass, which are not (name the parts you use); the terms that are missing; and which of those the estimator is sensitive to. Show the sensitivity by injecting the error in a patched copy and measuring the error of the attitude, height, speed and wind estimates, or the reaction of the fault detection.
- The same for the actuators: servos below 2 g and of 9 g, motor with speed controller, battery.
- Timing: the delay from stick to surface and from sensor to surface in the simulator, against what the real boards and radio link will show.
- Faults: what real failures look like, against "silent or zero".

Leads:

- Inertial sensor: it sits at the centre of gravity, so there is no lever arm. Its biases are constant during a flight. White noise that grows linearly with throttle stands in for vibration, although real vibration is narrow-band at motor speed and can alias or clip. There are no scale, alignment or cross-axis errors. The accelerometer clips at 16 g and the gyro never does. Acceleration is the difference of successive velocities, which jump at release and at touchdown.
- GNSS: 10 Hz, 0.12 s late, a slow wander (1.2 m horizontally, 2.5 m vertically, over 60 s) plus white noise, and white velocity noise of 0.08 and 0.15 m/s. The receiver's own filtering, which lags in turns, is absent. So are dropouts, degradation with bank or antenna shading, accuracy estimates and the wait for a first fix.
- Barometer: hydrostatic at sea-level density, a wander of 8 Pa over 300 s and 1.5 Pa of white noise. There is no static-pressure error from airspeed, sideslip, throttle or the airflow through the pod, although the dynamic pressure at 6 m/s is 22 Pa, the pressure of 1.8 m of height.
- Airspeed: ½ρ·max(0, u)·|V| with 3% scale error, 0.3 Pa offset and 0.5 Pa of white noise. There is no lag in the tubing, no limit on flow angle and no temperature or density error. A blocked tube reads zero.
- Compass: a unit field with 67° dip and 2.5° declination, an offset of 0.02 of the field, a throttle-proportional 0.03 on two axes and 0.01 of white noise. There is no soft-iron error, and no field from the motor current that changes direction with the wiring.
- All sensors are sampled on one clock, without jitter, lost samples or computing time in the flight computer. `flight/README.md` says the real step time has not been measured.
- Servos are a first-order lag of 40 ms without rate limit, dead band, backlash, resolution or load. Thrust follows the throttle signal at once.
- Radio: frames at 50 Hz, perfect until switched off. There is no packet loss, no varying delay and no hold behaviour of the receiver. The supply stays at 5.0 V, so the supervisor's voltage monitoring is never exercised.
- Faults: a sensor works or is silent. Nothing is stuck, drifting, noisy or intermittent.
