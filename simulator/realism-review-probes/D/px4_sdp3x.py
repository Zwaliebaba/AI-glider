# Review D: what a Sensirion SDP3x reads behind a probe and tubes, according to the compensation
# that PX4 applies to this chip (calc_IAS_corrected in sources/px4_airspeed.cpp, model "with pitot",
# sensor model SDP3X; the constants below are copied from that function). The flight software
# under review applies none of it: it computes sqrt(2 p / 1.225) from the chip's reading.
# For a true indicated speed V this finds the reading p for which PX4 would return V, and prints
# what the uncompensated formula makes of that reading.
import math

RHO0 = 1.225

def density(pressure, celsius):
    return pressure / (287.05 * (celsius + 273.15))

def px4_ias(dp, pressure=101325.0, celsius=15.0, tube_len=0.2):
    rho = density(pressure, celsius)
    dp_corr = dp * 96600.0 / pressure
    flow = (300.805 - 300.878 / (0.00344205 * dp_corr ** 0.68698 + 1.0)) * 1.29 / rho
    flow = max(flow, 0.0)
    dp_pitot = (0.0032 * flow * flow + 0.0123 * flow + 1.0) * 1.29 / rho
    dp_tube = (flow * 0.674) / 450.0 * tube_len * rho / 1.29
    dv = 0.125 * flow
    dp_tot = dp_corr + dp_tube + dp_pitot
    return math.sqrt(2 * dp_tot / RHO0) + dv, dp_corr, dp_pitot, dp_tube, dv

def reading_for(speed, **conditions):
    low, high = 1e-6, 2000.0
    for _ in range(200):
        mid = 0.5 * (low + high)
        if px4_ias(mid, **conditions)[0] < speed:
            low = mid
        else:
            high = mid
    return 0.5 * (low + high)

print("true speed  true q   chip reads  software says   error   | parts of PX4's correction: pressure factor, probe, tube, inflow")
for name, speed in (("50 cm stall", 5.1), ("50 cm cruise", 6.4), ("EasyStar stall", 8.4), ("EasyStar cruise", 10.5), ("fast", 13.0)):
    dp = reading_for(speed)
    ias, dp_corr, dp_pitot, dp_tube, dv = px4_ias(dp)
    says = math.sqrt(2 * dp / RHO0)
    print(f"{speed:5.1f} m/s  {0.5 * RHO0 * speed * speed:6.1f} Pa  {dp:6.1f} Pa  {says:6.2f} m/s  {100 * (says / speed - 1):+6.1f} %  | x{dp_corr / dp:.3f}, +{dp_pitot:.2f} Pa, +{dp_tube:.3f} Pa, +{dv:.2f} m/s   ({name})")

print()
print("The same at 6.4 m/s for other conditions:")
for label, conditions in (("0.2 m of tube, sea level, 15 C", {}), ("0.05 m of tube", {"tube_len": 0.05}), ("0.5 m of tube", {"tube_len": 0.5}),
                          ("966 hPa (the chip's calibration pressure)", {"pressure": 96600.0}), ("30 C", {"celsius": 30.0}), ("0 C", {"celsius": 0.0})):
    dp = reading_for(6.4, **conditions)
    says = math.sqrt(2 * dp / RHO0)
    print(f"  {label:44s} chip reads {dp:5.1f} Pa, software says {says:5.2f} m/s, {100 * (says / 6.4 - 1):+5.1f} %")

print()
print("Without the probe term and without the inflow term (a wide open tube, where neither applies):")
for speed in (5.1, 6.4, 8.4):
    q = 0.5 * RHO0 * speed * speed
    dp = q * 101325.0 / 96600.0
    says = math.sqrt(2 * dp / RHO0)
    print(f"  {speed:4.1f} m/s: chip reads {dp:5.1f} Pa, software says {says:5.2f} m/s, {100 * (says / speed - 1):+5.1f} %")
