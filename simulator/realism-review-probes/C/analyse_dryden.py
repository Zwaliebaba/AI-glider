# Probe C2 analysis: does the patched Dryden model deliver what MIL-F-8785C asks?
# usage: python3 analyse_dryden.py file.csv span
import sys, numpy as np
name, span = sys.argv[1], float(sys.argv[2])
d = np.genfromtxt(name, delimiter=',', names=True)
dt = d['t'][1] - d['t'][0]
V, Lu, Lw = d['V'].mean(), d['L_u'].mean(), d['L_w'].mean()
su, sw = d['sigma_u'].mean(), d['sigma_w'].mean()
print(f"{name}: {len(d)*dt:.0f} s, height {d['height'].mean():.1f} m, speed through the mean air {V:.2f} m/s")
print(f"  asked: sigma_u = sigma_v = {su:.3f}, sigma_w = {sw:.3f} m/s, L_u = L_v = {Lu:.1f} m, L_w = {Lw:.1f} m, L_u/V = {Lu/V:.1f} s, L_w/V = {Lw/V:.2f} s")
def welch(x, seg_s=200):
    seg = int(seg_s / dt); k = len(x) // seg; win = np.hanning(seg); p = np.zeros(seg // 2 + 1)
    for i in range(k):
        p += np.abs(np.fft.rfft((x[i*seg:(i+1)*seg] - x[i*seg:(i+1)*seg].mean()) * win))**2
    return np.fft.rfftfreq(seg, dt), p * 2 * dt / (win**2).sum() / k
def first(f, s, tau):   # one-sided, per Hz
    return 4 * s**2 * tau / (1 + (2*np.pi*f*tau)**2)
def second(f, s, tau):
    x = 2*np.pi*f*tau
    return 2 * s**2 * tau * (1 + 3*x**2) / (1 + x**2)**2
sp_mil = sw * np.sqrt(0.8 * np.cbrt(np.pi*Lw/(4*span)) * np.pi**2 / (8*span*Lw))
tp_mil = 4*span/(np.pi*V)
for axis, model in (('gust_north', lambda f: first(f, su, Lu/V)), ('gust_east', lambda f: second(f, su, Lu/V)),
                    ('gust_down', lambda f: second(f, sw, Lw/V)), ('p_gust', lambda f: first(f, sp_mil, tp_mil))):
    x = d[axis]
    fr, p = welch(x)
    row = []
    for f0 in (0.01, 0.03, 0.1, 0.3, 1.0, 3.0):
        i = np.argmin(abs(fr - f0)); band = slice(max(1, int(i*0.8)), int(i*1.25)+1)
        row.append(f"{f0:g}: {p[band].mean():.4g}/{model(fr[band]).mean():.4g}")
    unit = 'rad/s' if axis == 'p_gust' else 'm/s'
    print(f"  {axis:10s} measured sigma {x.std():.3f} {unit}; spectrum per Hz at f Hz [measured/analytic]: " + "  ".join(row))
print(f"  roll gust asked (MIL form): sigma_p = {sp_mil:.3f} rad/s = {np.degrees(sp_mil):.1f} deg/s, time constant {tp_mil:.3f} s")
