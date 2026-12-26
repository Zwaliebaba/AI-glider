# Probe C1 analysis: intensity, time scale and spectrum of a gust time series (CSV from wind_stats).
# usage: python3 analyse_gust.py file.csv W
import sys, numpy as np
name, W = sys.argv[1], float(sys.argv[2])
d = np.genfromtxt(name, delimiter=',', names=True)
dt = d['t'][1] - d['t'][0]
print(f"{name}: {len(d)} samples, {len(d)*dt:.0f} s, mean height {d['height'].mean():.1f} m, mean airspeed {d['airspeed'].mean():.2f} m/s")
for axis in ('gust_north', 'gust_east', 'gust_down'):
    x = d[axis] - d[axis].mean()
    sigma = x.std()
    # integral time scale: the autocorrelation summed up to its first zero crossing
    n = len(x)
    f = np.fft.rfft(x, 2 * n)
    r = np.fft.irfft(f * np.conj(f))[:n] / (np.arange(n, 0, -1)) / sigma**2
    zero = np.argmax(r < 0) if (r < 0).any() else n
    integral = r[:zero].sum() * dt
    efold = np.argmax(r < np.exp(-1)) * dt
    # Welch spectrum, one-sided, 100 s segments
    seg = int(100 / dt)
    k = n // seg
    win = np.hanning(seg)
    p = np.zeros(seg // 2 + 1)
    for i in range(k):
        s = x[i * seg:(i + 1) * seg] * win
        p += np.abs(np.fft.rfft(s))**2
    p *= 2 * dt / (win**2).sum() / k
    fr = np.fft.rfftfreq(seg, dt)
    row = []
    for f0 in (0.02, 0.08, 0.35, 1.0, 3.0):
        i = np.argmin(abs(fr - f0))
        band = slice(max(1, int(i * 0.8)), int(i * 1.25) + 1)
        row.append((f0, p[band].mean()))
    ou = lambda f0, s=sigma: 4 * s**2 * 2.0 / (1 + (2 * np.pi * f0 * 2.0)**2)
    print(f"  {axis:10s} sigma {sigma:.3f} m/s = {sigma/W:.3f} W   1/e time {efold:.2f} s   integral time {integral:.2f} s")
    print("     spectrum, (m/s)^2/Hz at f Hz [measured / first-order process with 2 s]: " +
          "  ".join(f"{f0:g}: {m:.4f}/{ou(f0):.4f}" for f0, m in row))
