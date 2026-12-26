"""Helpers for specialist B's probes: trim, numerical linearisation and time simulation of the
repository's flight model through libdyn.so (dyn.c, which #includes sim/src/aircraft.c unmodified)."""
import ctypes, os, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FIELDS = ["mass", "Ixx", "Iyy", "Izz", "span", "chord", "inner_dihedral", "outer_dihedral",
          "wing_incidence", "wing_ahead_of_cg", "max_lift", "wing_profile_drag", "body_drag_area",
          "aileron_effectiveness", "tail_arm", "horizontal_tail_area", "vertical_tail_area",
          "tail_incidence", "control_effectiveness", "max_deflection", "static_thrust",
          "zero_thrust_speed", "propeller_diameter", "drive_efficiency", "avionics_power"]
RHO, G = 1.225, 9.81
D8 = ctypes.c_double * 8
D4 = ctypes.c_double * 4
D3 = ctypes.c_double * 3
D25 = ctypes.c_double * 25
D16 = ctypes.c_double * 16
D15 = ctypes.c_double * 15


class Model:
    def __init__(self, which=0, lib="libdyn.so", **changes):
        self.lib = ctypes.CDLL(os.path.join(HERE, lib))
        self.lib.b_power.restype = ctypes.c_double
        self.lib.b_power.argtypes = [ctypes.c_double, ctypes.c_double]
        self.lib.b_step.argtypes = [D4, D3, ctypes.c_double, ctypes.c_int]
        self.lib.b_panel_set.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_double]
        self.lib.b_set_state_euler.argtypes = [ctypes.c_double] * 10
        buf = D25()
        self.lib.b_default_config(which, buf)
        self.cfg = dict(zip(FIELDS, list(buf)))
        self.cfg.update(changes)
        self.which = which
        self.name = "50cm" if which == 0 else "EasyStar"
        self.apply()

    def apply(self):
        self.lib.b_init(D25(*[self.cfg[f] for f in FIELDS]))

    def panel(self, i):
        out = D15()
        self.lib.b_panel_get(i, out)
        return list(out)

    def rhs(self, x, ctrl):
        out = D8()
        self.lib.b_rhs(D8(*x), D4(*ctrl), out)
        return np.array(out)

    # ---- steady straight flight: unknowns (u, w, theta), v=p=q=r=phi=0 ----
    def trim_straight(self, elevator=0.0, throttle=0.0, guess=None, aileron=0.0, rudder=0.0):
        ctrl = (elevator, rudder, throttle, aileron)
        x = np.array(guess if guess is not None else [6.0, 0.3, -0.1])

        def f(z):
            xd = self.rhs([z[0], 0, z[1], 0, 0, 0, 0, z[2]], ctrl)
            return np.array([xd[0], xd[2], xd[4]])
        z = newton(f, x)
        return None if z is None else np.array([z[0], 0, z[1], 0, 0, 0, 0, z[2]])

    # ---- general steady state of the 8 states (includes steady turns/spirals/spins) ----
    def trim_general(self, ctrl, guess):
        return newton(lambda z: self.rhs(z, ctrl), np.array(guess, float))

    def jacobian(self, x, ctrl, rel=1e-6):
        x = np.array(x, float)
        A = np.zeros((8, 8))
        for j in range(8):
            h = rel * max(1.0, abs(x[j]))
            xp, xm = x.copy(), x.copy()
            xp[j] += h
            xm[j] -= h
            A[:, j] = (self.rhs(xp, ctrl) - self.rhs(xm, ctrl)) / (2 * h)
        return A

    def control_matrix(self, x, ctrl, h=1e-5):
        B = np.zeros((8, 4))
        for j in range(4):
            cp, cm = list(ctrl), list(ctrl)
            cp[j] += h
            cm[j] -= h
            B[:, j] = (self.rhs(x, cp) - self.rhs(x, cm)) / (2 * h)
        return B

    # ---- time simulation with the model's own RK4 ----
    def set_state(self, x, height=100.0, psi=0.0):
        self.lib.b_set_state_euler(x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], psi, height)

    def step(self, ctrl, n=1, dt=0.001, wind=(0, 0, 0)):
        self.lib.b_step(D4(*ctrl), D3(*wind), dt, n)

    def state(self):
        out = D16()
        self.lib.b_get_state(out)
        o = list(out)
        return dict(pos=np.array(o[0:3]), vel=np.array(o[3:6]), vb=np.array(o[6:9]), rates=np.array(o[9:12]),
                    roll=o[12], pitch=o[13], yaw=o[14], energy=o[15], h=-o[2],
                    V=float(np.linalg.norm(o[3:6])))

    def power(self, throttle, airspeed):
        return self.lib.b_power(throttle, airspeed)


def newton(f, z, tol=1e-11, iters=80):
    z = np.array(z, float)
    n = len(z)
    for _ in range(iters):
        r = f(z)
        if np.max(np.abs(r)) < tol:
            return z
        J = np.zeros((len(r), n))
        for j in range(n):
            h = 1e-7 * max(1.0, abs(z[j]))
            zp, zm = z.copy(), z.copy()
            zp[j] += h
            zm[j] -= h
            J[:, j] = (f(zp) - f(zm)) / (2 * h)
        try:
            dz = np.linalg.solve(J, -r)
        except np.linalg.LinAlgError:
            return None
        # damped step
        lam = 1.0
        r0 = np.linalg.norm(r)
        for _ in range(30):
            zn = z + lam * dz
            rn = f(zn)
            if np.all(np.isfinite(rn)) and np.linalg.norm(rn) < r0:
                break
            lam *= 0.5
        else:
            return None
        z = zn
    r = f(z)
    return z if np.max(np.abs(r)) < 1e-8 else None


LON = [0, 2, 4, 7]   # u, w, q, theta
LAT = [1, 3, 5, 6]   # v, p, r, phi


def describe(lam):
    """period, damping ratio, time constant / time to half or double for an eigenvalue"""
    if abs(lam.imag) > 1e-9:
        wn = abs(lam)
        zeta = -lam.real / wn
        return dict(kind="osc", wn=wn, zeta=zeta, period=2 * math.pi / abs(lam.imag),
                    t_half=math.log(2) / -lam.real if lam.real != 0 else float("inf"))
    tau = -1 / lam.real if lam.real != 0 else float("inf")
    return dict(kind="real", tau=tau, t_half=math.log(2) * tau)


def modes(A):
    """split into longitudinal and lateral blocks, return eigen-decomposition of each"""
    Alon = A[np.ix_(LON, LON)]
    Alat = A[np.ix_(LAT, LAT)]
    coupling = max(np.max(np.abs(A[np.ix_(LON, LAT)])), np.max(np.abs(A[np.ix_(LAT, LON)])))
    return np.linalg.eig(Alon), np.linalg.eig(Alat), coupling


def fmt(lam):
    d = describe(lam)
    if d["kind"] == "osc":
        return (f"{lam.real:+9.4f} ± {abs(lam.imag):8.4f}j  wn={d['wn']:7.3f} rad/s  T={d['period']:7.3f} s  "
                f"zeta={d['zeta']:+.4f}  t_half={d['t_half']:+.3f} s")
    return f"{lam.real:+9.4f}              tau={d['tau']:+9.4f} s  t_half/double={d['t_half']:+9.4f} s"


def trim_speed(m, V, gamma=0.0, throttle=None, guess=(0.05, 0.0, 0.2)):
    """Steady straight flight at airspeed V. If throttle is None: flight-path angle gamma is imposed and
    (alpha, elevator, throttle) are solved. Else throttle is imposed and (alpha, elevator, gamma) solved."""
    if throttle is None:
        def f(z):
            a, de, thr = z
            xd = m.rhs([V * math.cos(a), 0, V * math.sin(a), 0, 0, 0, 0, a + gamma], (de, 0, thr, 0))
            return np.array([xd[0], xd[2], xd[4]])
        z = newton(f, guess)
        if z is None:
            return None
        a, de, thr = z
        return np.array([V * math.cos(a), 0, V * math.sin(a), 0, 0, 0, 0, a + gamma]), (de, 0.0, thr, 0.0)
    def f(z):
        a, de, gam = z
        xd = m.rhs([V * math.cos(a), 0, V * math.sin(a), 0, 0, 0, 0, a + gam], (de, 0, throttle, 0))
        return np.array([xd[0], xd[2], xd[4]])
    z = newton(f, (guess[0], guess[1], -0.1))
    if z is None:
        return None
    a, de, gam = z
    return np.array([V * math.cos(a), 0, V * math.sin(a), 0, 0, 0, 0, a + gam]), (de, 0.0, throttle, 0.0)


def classify(m, x, ctrl, verbose=True):
    """Returns dict of the five classical modes from the Jacobian at a symmetric trim."""
    A = m.jacobian(x, ctrl)
    (wl, vl), (wa, va), coup = modes(A)
    out = {"A": A, "coupling": coup}
    # longitudinal: the faster pair = short period, slower = phugoid
    idx = np.argsort(-np.abs(wl))
    out["short_period"] = [wl[idx[0]], wl[idx[1]]]
    out["phugoid"] = [wl[idx[2]], wl[idx[3]]]
    out["lon_vec"] = vl[:, idx]
    cplx = [i for i in range(4) if abs(wa[i].imag) > 1e-9]
    real = [i for i in range(4) if abs(wa[i].imag) <= 1e-9]
    if len(cplx) == 2 and len(real) == 2:
        real.sort(key=lambda i: -abs(wa[i]))
        out["dutch_roll"] = [wa[cplx[0]], wa[cplx[1]]]
        out["roll"] = wa[real[0]]
        out["spiral"] = wa[real[1]]
        out["lat_vec"] = {"dutch_roll": va[:, cplx[0]], "roll": va[:, real[0]], "spiral": va[:, real[1]]}
    else:
        out["lat_raw"] = wa
        out["lat_vecs_raw"] = va
    return out


KNOBS = ["blend_deg", "post_floor", "anti", "ixz", "torque", "side_area", "side_x", "warp_deg", "fin_deg",
         "ixx_scale", "iyy_scale", "izz_scale", "downwash_lag", "thrust_z"]
KNOB_DEFAULTS = dict(blend_deg=3.0, post_floor=0.0, anti=1.0, ixz=0.0, torque=0.0, side_area=0.0, side_x=0.0, warp_deg=0.0, fin_deg=0.0,
                     ixx_scale=1.0, iyy_scale=1.0, izz_scale=1.0, downwash_lag=0.0, thrust_z=0.0)


class Variant(Model):
    """Model built from aircraft_var.c (make_variant.py). knobs: see KNOBS."""
    def __init__(self, which=0, knobs=None, **changes):
        self.knobs = dict(KNOB_DEFAULTS)
        self.knobs.update(knobs or {})
        Model.__init__(self, which, lib="libdynvar.so", **changes)

    def apply(self):
        self.lib.b_knob.argtypes = [ctypes.c_int, ctypes.c_double]
        for i, k in enumerate(KNOBS):
            self.lib.b_knob(i, self.knobs[k])
        Model.apply(self)

    def set_knobs(self, **kw):
        self.knobs.update(kw)
        self.apply()
