# Verifier 2, claim 8: own evaluation of calc_IAS_corrected() from the PX4 source saved by specialist D
# (D/sources/px4_airspeed.cpp), written from that C++ text, not from D's script.
import math
RHO0 = 1.225
def rho_air(p, t_c): return p / (287.05 * (t_c + 273.15))
def pitot_model(dp, p=101325.0, t=15.0, tube_len=0.2):
    rho = rho_air(p, t)
    dp_corr = dp * 96600.0 / p
    flow = max(0.0, (300.805 - 300.878 / (0.00344205 * dp_corr ** 0.68698 + 1.0)) * 1.29 / rho)
    dp_pitot = (0.0032 * flow * flow + 0.0123 * flow + 1.0) * 1.29 / rho
    dp_tube = (flow * 0.674) / 450.0 * tube_len * rho / 1.29
    dv = 0.125 * flow
    return math.sqrt(2 * (dp_corr + dp_tube + dp_pitot) / RHO0) + dv, flow, dp_pitot, dp_tube, dv
def tube_loss_model(dp, tube_len, dia_mm, t=15.0, p=101325.0):
    rho = rho_air(p, t)
    visc = (18.205 + 0.0484 * (t - 20.0)) * 1e-6
    den = math.pi * (dia_mm * 1e-3) ** 4 * rho * dp
    eps = -64.0 * tube_len * visc * 4.79e-7 * (math.sqrt(1.0 + 8.0 * dp / 59.3319) - 1.0) / den
    if abs(eps) >= 1: eps = 0
    return math.sqrt(2 * dp / (1 + eps) / RHO0), eps
print("PX4 model 'PITOT' (its reference probe, 1.5 mm tubes), sensor model SDP3X:")
for dp in (15.0, 17.9, 25.0, 30.0, 45.0):
    v, flow, dpp, dpt, dv = pitot_model(dp)
    plain = math.sqrt(2 * dp / RHO0)
    print(f"  chip reads {dp:5.1f} Pa: plain formula {plain:5.2f} m/s, PX4 {v:5.2f} m/s -> plain reads {100*(plain/v-1):+5.1f} %   (flow {flow:.2f}, probe term {dpp:.2f} Pa, tube term {dpt:.4f} Pa, inflow term {dv:.2f} m/s)")
print("PX4 model 'TUBE_PRESSURE_LOSS' (Sensirion's hose formula, same file), chip reads 25 Pa:")
for L, d in ((0.2, 1.5), (0.1, 1.5), (0.05, 1.5), (0.2, 2.0), (0.2, 2.5), (0.1, 2.5)):
    v, eps = tube_loss_model(25.0, L, d)
    plain = math.sqrt(2 * 25.0 / RHO0)
    print(f"  {L*100:4.0f} cm of {d} mm tube: eps {eps:+.3f}, plain formula reads {100*(plain/v-1):+5.1f} % in speed")
