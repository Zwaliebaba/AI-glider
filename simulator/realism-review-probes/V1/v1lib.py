"""Verifier 1: ctypes access to the variant flight model (libv1.so built from aircraft_v.c).
With no V_* environment variable set the library is the repository's model, bit for bit."""
import ctypes as C
import math
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
lib = C.CDLL(os.path.join(HERE, 'libv1.so'))


class Vec3(C.Structure):
    _fields_ = [('x', C.c_double), ('y', C.c_double), ('z', C.c_double)]


class Quat(C.Structure):
    _fields_ = [('w', C.c_double), ('x', C.c_double), ('y', C.c_double), ('z', C.c_double)]


class Controls(C.Structure):
    _fields_ = [('elevator', C.c_double), ('rudder', C.c_double), ('throttle', C.c_double), ('aileron', C.c_double)]


class State(C.Structure):
    _fields_ = [('position', Vec3), ('velocity', Vec3), ('attitude', Quat), ('rates', Vec3), ('energy_used', C.c_double)]


CONFIG_FIELDS = ['mass', 'inertia', 'span', 'chord', 'inner_dihedral', 'outer_dihedral', 'wing_incidence',
                 'wing_ahead_of_cg', 'max_lift', 'wing_profile_drag', 'body_drag_area', 'aileron_effectiveness',
                 'tail_arm', 'horizontal_tail_area', 'vertical_tail_area', 'tail_incidence', 'control_effectiveness',
                 'max_deflection', 'static_thrust', 'zero_thrust_speed', 'propeller_diameter', 'drive_efficiency',
                 'avionics_power']


class Config(C.Structure):
    _fields_ = [(n, Vec3 if n == 'inertia' else C.c_double) for n in CONFIG_FIELDS]


class Section(C.Structure):
    _fields_ = [(n, C.c_double) for n in ['lift_slope', 'zero_lift_angle', 'max_lift', 'profile_drag', 'induced_factor', 'pitching_moment']]


class Panel(C.Structure):
    _fields_ = [('kind', C.c_int), ('position', Vec3), ('up', Vec3), ('area', C.c_double), ('chord', C.c_double),
                ('incidence', C.c_double), ('section', Section)]


class Aircraft(C.Structure):
    _fields_ = [('config', Config), ('panels', Panel * 14), ('state', State)]


lib.aircraft_50cm_config.restype = Config
lib.aircraft_easystar_config.restype = Config
lib.aircraft_init.argtypes = [C.POINTER(Aircraft), C.POINTER(Config)]
lib.aircraft_step.argtypes = [C.POINTER(Aircraft), C.POINTER(Controls), Vec3, C.c_double]
lib.aircraft_power.argtypes = [C.POINTER(Config), C.c_double, C.c_double]
lib.aircraft_power.restype = C.c_double
lib.v1_derivative.argtypes = [C.POINTER(Aircraft), C.POINTER(State), C.POINTER(Controls), C.c_double * 3, C.c_double * 13]

RHO, G0 = 1.225, 9.81
VARS = ['V_ANTI', 'V_ANTI_F', 'V_FLATK', 'V_PSCALE', 'V_BLEND', 'V_FLOOR', 'V_WARP', 'V_FIN', 'V_T0S', 'V_V0S',
        'V_PROP', 'V_DW', 'V_TAILINC', 'V_QT', 'V_TZ', 'V_IYY', 'V_INERTIA', 'V_CG']


def set_variant(**kw):
    for v in VARS:
        os.environ.pop(v, None)
    for k, val in kw.items():
        assert k in VARS, k
        os.environ[k] = str(val)


def config(name, **over):
    c = lib.aircraft_50cm_config() if name in ('50', '50cm') else lib.aircraft_easystar_config()
    for k, v in over.items():
        if k == 'inertia':
            c.inertia = Vec3(*v)
        else:
            setattr(c, k, v)
    return c


def make(name, speed=6.0, bank_deg=0.0, pitch_deg=0.0, **over):
    c = config(name, **over) if isinstance(name, str) else name
    a = Aircraft()
    lib.aircraft_init(C.byref(a), C.byref(c))
    a.state.velocity = Vec3(speed, 0, 0)
    a.state.attitude = euler_quat(math.radians(bank_deg), math.radians(pitch_deg), 0)
    return a


def euler_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return Quat(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def quat_R(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def roll_of(q):
    return math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))


def pitch_of(q):
    return math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ctl(elevator_deg=0.0, rudder_deg=0.0, throttle=0.0, aileron_deg=0.0):
    return Controls(math.radians(elevator_deg), math.radians(rudder_deg), throttle, math.radians(aileron_deg))


def fly(a, c, seconds, dt=0.002, wind=(0, 0, 0)):
    w = Vec3(*wind)
    for _ in range(int(round(seconds / dt))):
        lib.aircraft_step(C.byref(a), C.byref(c), w, dt)


def speed(a):
    v = a.state.velocity
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def summary(a):
    s = a.state
    return dict(V=speed(a), sink=s.velocity.z, bank=math.degrees(roll_of(s.attitude)),
                pitch=math.degrees(pitch_of(s.attitude)), p=s.rates.x, q=s.rates.y, r=s.rates.z)


# ---- 8-state body-axis model: x = [u, v, w, p, q, r, phi, theta] ----
def xdot(a, x, c):
    u, v, w, p, q, r, phi, theta = x
    s = State()
    s.attitude = euler_quat(phi, theta, 0.0)
    R = quat_R(s.attitude)
    ve = R @ np.array([u, v, w])
    s.velocity = Vec3(*ve)
    s.rates = Vec3(p, q, r)
    out = (C.c_double * 13)()
    lib.v1_derivative(C.byref(a), C.byref(s), C.byref(c), (C.c_double * 3)(0, 0, 0), out)
    acc_e = np.array([out[3], out[4], out[5]])
    om = np.array([p, q, r])
    vb_dot = R.T @ acc_e - np.cross(om, np.array([u, v, w]))
    phid = p + math.tan(theta) * (q * math.sin(phi) + r * math.cos(phi))
    thd = q * math.cos(phi) - r * math.sin(phi)
    return np.array([vb_dot[0], vb_dot[1], vb_dot[2], out[10], out[11], out[12], phid, thd])


def state_of(a):
    s = a.state
    R = quat_R(s.attitude)
    vb = R.T @ np.array([s.velocity.x, s.velocity.y, s.velocity.z])
    return np.array([vb[0], vb[1], vb[2], s.rates.x, s.rates.y, s.rates.z, roll_of(s.attitude), pitch_of(s.attitude)])


def trim_straight(a, c, x0=None, iters=60):
    """Newton trim of the straight symmetric flight (u, w, theta free; v=p=q=r=phi=0)."""
    x = np.array(x0 if x0 is not None else state_of(a), float)
    x[[1, 3, 4, 5, 6]] = 0
    idx = [0, 2, 7]
    eq = [0, 2, 4]
    for _ in range(iters):
        f = xdot(a, x, c)[eq]
        if np.max(np.abs(f)) < 1e-11:
            break
        J = np.zeros((3, 3))
        for k, i in enumerate(idx):
            d = 1e-6
            xp = x.copy(); xp[i] += d
            xm = x.copy(); xm[i] -= d
            J[:, k] = (xdot(a, xp, c)[eq] - xdot(a, xm, c)[eq]) / (2 * d)
        step = np.linalg.solve(J, -f)
        lim = np.max(np.abs(step) / np.array([1.0, 0.5, 0.1]))
        if lim > 1:
            step /= lim
        x[idx] += step
    return x


def jacobian(a, x, c, d=1e-6):
    n = len(x)
    A = np.zeros((n, n))
    for i in range(n):
        xp = x.copy(); xp[i] += d
        xm = x.copy(); xm[i] -= d
        A[:, i] = (xdot(a, xp, c) - xdot(a, xm, c)) / (2 * d)
    return A


LON = [0, 2, 4, 7]
LAT = [1, 3, 5, 6]


def modes(A):
    lat = np.linalg.eigvals(A[np.ix_(LAT, LAT)])
    lon = np.linalg.eigvals(A[np.ix_(LON, LON)])
    return lon, lat


def describe_lat(lat):
    """Returns roll root, spiral root, dutch roll (omega, zeta)."""
    real = sorted([e.real for e in lat if abs(e.imag) < 1e-9])
    cx = [e for e in lat if e.imag > 1e-9]
    out = {}
    if cx:
        e = cx[0]
        out['dr_w'] = abs(e); out['dr_z'] = -e.real / abs(e)
    if real:
        out['roll'] = real[0]
        out['spiral'] = real[-1]
    return out


def flight_values(a, x):
    u, v, w = x[0], x[1], x[2]
    V = math.sqrt(u * u + v * v + w * w)
    theta = x[7]
    alpha = math.atan2(w, u)
    gamma = theta - alpha
    return dict(V=V, alpha=math.degrees(alpha), theta=math.degrees(theta), sink=-V * math.sin(gamma))


def lateral_coefficients(a, x, c):
    """Clp, Clbeta, Clr, Cnbeta, Cnr, Cnp of the whole aircraft about the trim x (per rad, p*b/2V)."""
    cfg = a.config
    V = math.sqrt(x[0] ** 2 + x[2] ** 2)
    q = 0.5 * RHO * V * V
    S, b = cfg.span * cfg.chord, cfg.span
    I = np.array([cfg.inertia.x, cfg.inertia.y, cfg.inertia.z])
    def mom(xx):
        d = xdot(a, xx, c)
        om = xx[3:6]
        return I * d[3:6] + np.cross(om, I * om)
    out = {}
    dp = 0.01
    xp = x.copy(); xp[3] += dp; xm = x.copy(); xm[3] -= dp
    dM = (mom(xp) - mom(xm)) / (2 * dp)
    out['Clp'] = dM[0] / (q * S * b) * (2 * V / b); out['Cnp'] = dM[2] / (q * S * b) * (2 * V / b)
    xp = x.copy(); xp[5] += dp; xm = x.copy(); xm[5] -= dp
    dM = (mom(xp) - mom(xm)) / (2 * dp)
    out['Clr'] = dM[0] / (q * S * b) * (2 * V / b); out['Cnr'] = dM[2] / (q * S * b) * (2 * V / b)
    db = 0.002
    xp = x.copy(); xp[1] += V * db; xm = x.copy(); xm[1] -= V * db
    dM = (mom(xp) - mom(xm)) / (2 * db)
    out['Clb'] = dM[0] / (q * S * b); out['Cnb'] = dM[2] / (q * S * b)
    return out
