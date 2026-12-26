# Review D: the hand calculations that the report relies on, so that each can be repeated.
import math

print("1. Inertial noise: what the estimator assumes against what the simulator supplies (per 200 Hz sample)")
accel_assumed = 0.10 * math.sqrt(200)                 # ACCEL_NOISE 0.10 m/s per root second, estimator.c line 22
gyro_assumed = math.degrees(0.003 * math.sqrt(200))   # GYRO_NOISE 0.003 rad per root second, line 21
for throttle in (0.0, 0.3, 1.0):
    accel = 0.05 + 0.5 * throttle                     # sensors.cpp line 40
    gyro = 0.1 + 0.6 * throttle                       # sensors.cpp line 42
    print(f"   throttle {throttle:.1f}: simulator {accel:.2f} m/s2 and {gyro:.2f} deg/s; estimator assumes {accel_assumed:.2f} m/s2 and {gyro_assumed:.2f} deg/s: {accel_assumed / accel:.1f} and {gyro_assumed / gyro:.1f} times more")

print("2. What the mean of five 1 kHz samples leaves of a vibration tone, and where it appears at 200 Hz")
for hz in (100, 150, 190, 205, 250, 290, 310, 400, 450):
    gain = abs(math.sin(math.pi * hz * 5 / 1000) / (5 * math.sin(math.pi * hz / 1000)))
    alias = abs(hz - 200 * round(hz / 200))
    print(f"   {hz:3d} Hz: {100 * gain:5.1f} % left, seen at {alias:3.0f} Hz")

print("3. Pure delay as phase at the 50 cm glider's roll oscillation (2.1 Hz, out_rollmode.txt)")
for ms in (10, 13, 20, 28, 40, 60):
    print(f"   {ms:2d} ms: {360 * 2.1 * ms / 1000:4.1f} deg")

print("4. From sensor sample to the start of servo motion")
sim = (5.0, 7.5, 10.0)
parts = (("flight computer computes", 0.5, 1.0, 1.5), ("waits for its 100 Hz frame", 0.0, 5.0, 10.0), ("26 bytes at 420 000 baud", 0.62, 0.62, 0.62),
         ("supervisor looks every 5 ms", 0.0, 2.5, 5.0), ("compare value loaded at the next 20 ms period", 0.0, 10.0, 20.0), ("pulse ends, servo knows the value", 1.0, 1.5, 2.0))
low = sum(p[1] for p in parts)
mean = sum(p[2] for p in parts)
high = sum(p[3] for p in parts)
for p in parts:
    print(f"   {p[0]:46s} {p[1]:5.2f} .. {p[3]:5.2f} ms, mean {p[2]:5.2f}")
print(f"   real board, without the servo's own dead time:  {low:5.2f} .. {high:5.2f} ms, mean {mean:5.2f}")
print(f"   simulator (out_timing.txt):                     {sim[0]:5.2f} .. {sim[2]:5.2f} ms, mean {sim[1]:5.2f}")
print(f"   the real chain is later by {mean - sim[1]:.1f} ms in the mean and by up to {high - sim[2]:.1f} ms")

print("5. Tubes of the airspeed sensor: 0.2 m of 1.5 mm tube")
length, bore = 0.2, 1.5e-3
volume = length * math.pi * (bore / 2) ** 2
compliance = volume / (1.4 * 101325)
tube = 128 * 1.8e-5 * length / (math.pi * bore ** 4)
chip = 17.9 / (7.4e-6 / 60)   # 17.9 Pa drives about 7.4 ml/min through the chip (PX4's flow law)
print(f"   volume {volume * 1e6:.2f} ml; sound needs {length / 340 * 1000:.2f} ms; volume against the tube's resistance {tube * compliance * 1000:.3f} ms, against the chip's {chip * compliance * 1000:.2f} ms")

print("6. Field of the motor current at the compass (Earth's field 49 uT, of which 19 uT horizontal at 67 deg dip)")
for amps, cm, gap_mm in ((3, 2, 0), (3, 5, 0), (3, 2, 2), (3, 5, 2), (6, 5, 2)):
    single = 2e-7 * amps / (cm / 100)
    field = single if gap_mm == 0 else single * gap_mm / 1000 / (cm / 100)
    wires = "single wire" if gap_mm == 0 else f"pair {gap_mm} mm apart"
    print(f"   {amps} A, {cm} cm, {wires:16s}: {field * 1e6:5.1f} uT = {field / 49e-6:.2f} of the field, heading off by up to {math.degrees(math.atan(field / 19e-6)):4.1f} deg")
print(f"   simulator: 0.03 of the field along x at full throttle = {0.03 * 49:.1f} uT, heading off by up to {math.degrees(math.atan(0.03 / math.cos(math.radians(67)))):.1f} deg")

print("7. Propeller suction: pressure step across the disc at 0.75 N of thrust")
for mm in (100, 65):
    print(f"   {mm} mm propeller: {0.75 / (math.pi * (mm / 2000) ** 2):.0f} Pa, of which half is ahead of the disc at the disc")

print("8. Static-pressure error as height: dh = Cp * V^2 / (2 g)")
for speed in (6.4, 10.5):
    for cp in (0.2, 0.5):
        print(f"   Cp {cp}, {speed} m/s: {cp * speed * speed / (2 * 9.81):.2f} m, and {cp * speed / 9.81:.2f} m per m/s of speed change")

print("9. Share of the barometer in the height estimate (estimator.c lines 29 and 32)")
baro, gnss = 50 / 0.5 ** 2, 10 / 5.0 ** 2
print(f"   barometer {baro:.0f} per second, GNSS height {gnss:.1f} per second: {100 * baro / (baro + gnss):.1f} % barometer")

print("10. Chance that random frame loss alone reaches the supervisor's 0.5 s timeout (25 frames in a row)")
for loss in (0.1, 0.3, 0.5, 0.7):
    per_second = 50 * loss ** 25
    print(f"   {100 * loss:.0f} % lost: once in {1 / per_second:.3g} s")

print("11. A sensor board mounted 2 degrees rolled: the turn that follows when the software holds its own level")
for speed in (6.4, 10.5):
    rate = 9.81 * math.tan(math.radians(2)) / speed
    print(f"   {speed} m/s: {math.degrees(rate):.1f} deg/s, radius {speed / rate:.0f} m")

print("12. Weather and warming as barometer drift")
print(f"   1 hPa per hour = {100 / 3600:.3f} Pa/s = {100 / (1.225 * 9.81):.1f} m per hour; 1 Pa/K over 10 K = {10 / (1.225 * 9.81):.2f} m")

print("13. Battery: what the simulator may use against the sizing script")
for name, wh, watts in (("50 cm", 3.7, None), ("EasyStar", 24.4, None)):
    print(f"   {name}: {wh} Wh to the last joule in the simulator; sizing.py counts {0.8 * wh:.2f} Wh (USABLE_CHARGE 0.80)")
print(f"   one lithium cell from 4.35 V full to 3.5 V under load: thrust at full throttle falls to about {(3.5 / 4.35) ** 2:.2f} (voltage squared)")

print("14. Suction ahead of the propeller on its axis, from momentum theory (actuator disc): in flight")
print("    T = 2 rho A (V + v) v gives the induced speed v at the disc; ahead of it v(x) = v (1 - x / sqrt(x^2 + R^2));")
print("    pressure below ambient there = rho (V v(x) + v(x)^2 / 2)")
print("    thrust at full throttle from the simulator's law, static thrust times (1 - V / V0): aircraft.c lines 38-40 and 70-72")
for name, mm, speed, static, zero in (("50 cm glider, 100 mm propeller", 100, 6.4, 0.75, 13.0), ("the same with the Ranger's 65 mm propeller", 65, 6.4, 0.75, 13.0),
                                      ("EasyStar, 178 mm propeller", 178, 10.5, 8.0, 22.0)):
    thrust = static * (1 - speed / zero)
    radius = mm / 2000
    area = math.pi * radius ** 2
    k = thrust / (2 * 1.225 * area)
    v = (-speed + math.sqrt(speed * speed + 4 * k)) / 2
    line = f"   {name}, {thrust:.2f} N at {speed} m/s: v = {v:.2f} m/s;"
    for ahead_cm in (3, 5, 10, 15):
        x = ahead_cm / 100
        vx = v * (1 - x / math.sqrt(x * x + radius * radius))
        line += f" {ahead_cm} cm ahead {1.225 * (speed * vx + vx * vx / 2):.1f} Pa;"
    print(line + f" dynamic pressure of the flight {0.5 * 1.225 * speed * speed:.1f} Pa")
