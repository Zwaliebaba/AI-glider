#include "sim/aircraft.h"

#include <algorithm>

namespace sim {
namespace {

using std::numbers::pi;

double finiteLiftSlope(double aspectRatio) { return 2 * pi / (1 + 2 / aspectRatio); }

struct Coefficients {
    double lift, drag;
};

// Linear lift up to maxLift, blending into flat-plate behaviour past the stall.
Coefficients coefficients(const Section& s, double alpha, double reynolds) {
    const double linear = s.liftSlope * (alpha - s.zeroLiftAngle);
    const double plate = 1.1 * std::sin(2 * alpha);
    const double excess = (std::abs(linear) - s.maxLift) / (s.liftSlope * deg(3));
    const double stalled = std::clamp(excess, 0.0, 1.0);
    const double attached = std::clamp(linear, -s.maxLift, s.maxLift);
    const double lift = (1 - stalled) * attached + stalled * std::clamp(plate, -0.8, 0.8);

    const double scale = std::sqrt(50e3 / std::max(reynolds, 10e3));
    const double sine = std::sin(alpha);
    const double drag = s.profileDrag * scale + s.inducedFactor * lift * lift +
                        stalled * 1.8 * sine * sine;
    return {lift, drag};
}

}  // namespace

Aircraft::Aircraft(const AircraftConfig& config) : config_(config) {
    const AircraftConfig& c = config_;

    const double wingAspect = c.span / c.chord;
    const Section wing{finiteLiftSlope(wingAspect), deg(-4), c.maxLift, c.wingProfileDrag,
                       1 / (pi * wingAspect * 0.85), -0.08};
    const double width = c.span / 2 / c.panelsPerHalf;
    for (int side : {-1, 1}) {
        double y = 0, z = 0;
        for (int i = 0; i < c.panelsPerHalf; ++i) {
            const double dihedral = 2 * i < c.panelsPerHalf ? c.innerDihedral : c.outerDihedral;
            const double dy = width * std::cos(dihedral), dz = -width * std::sin(dihedral);
            panels_.push_back({{c.wingAheadOfCg, side * (y + dy / 2), z + dz / 2},
                               {0, -side * std::sin(dihedral), -std::cos(dihedral)},
                               width * c.chord, c.chord, c.wingIncidence, wing,
                               Panel::Kind::Wing});
            y += dy;
            z += dz;
        }
    }

    const auto addTail = [&](double area, double aspect, Vec3 position, Vec3 up, double incidence,
                             Panel::Kind kind) {
        const Section tail{finiteLiftSlope(aspect), 0, 0.8, 0.025, 1 / (pi * aspect * 0.8), 0};
        panels_.push_back({position, up, area, std::sqrt(area / aspect), incidence, tail, kind});
    };
    addTail(c.horizontalTailArea, 4.0, {-c.tailArm, 0, 0}, {0, 0, -1}, c.tailIncidence,
            Panel::Kind::Elevator);
    addTail(c.verticalTailArea, 1.8, {-c.tailArm, 0, -0.05}, {0, 1, 0}, 0, Panel::Kind::Rudder);
}

double Aircraft::thrust(double throttle, double airspeed) const {
    const double fade = std::max(0.0, 1 - airspeed / config_.zeroThrustSpeed);
    return config_.staticThrust * std::clamp(throttle, 0.0, 1.0) * fade;
}

double Aircraft::power(double throttle, double airspeed) const {
    const double force = thrust(throttle, airspeed);
    const double disc = pi / 4 * config_.propellerDiameter * config_.propellerDiameter;
    const double half = airspeed / 2;
    const double wake = half + std::sqrt(half * half + force / (2 * kAirDensity * disc));
    return force * wake / config_.driveEfficiency + config_.avionicsPower;
}

Aircraft::Derivative Aircraft::derivative(const State& s, const Controls& controls,
                                          Vec3 wind) const {
    const Vec3 air = s.attitude.unrotate(s.velocity - wind);
    const double airspeed = norm(air);
    const double limit = config_.maxDeflection;
    const double elevator = std::clamp(controls.elevator, -limit, limit);
    const double rudder = std::clamp(controls.rudder, -limit, limit);

    Vec3 force{thrust(controls.throttle, airspeed), 0, 0};
    force += air * (-0.5 * kAirDensity * airspeed * config_.bodyDragArea);
    Vec3 moment;

    // Wing panels come first, so their mean lift gives the downwash at the tail.
    double wingLift = 0;
    for (const Panel& p : panels_) {
        const Vec3 local = air + cross(s.rates, p.position);
        const double forward = local.x, normal = dot(local, p.up);
        const double speedSquared = forward * forward + normal * normal;
        if (speedSquared < 1e-6) continue;
        const double speed = std::sqrt(speedSquared);

        double alpha = std::atan2(-normal, forward) + p.incidence;
        if (p.kind == Panel::Kind::Elevator) {
            const double downwash = 2 * wingLift / (pi * config_.span / config_.chord);
            alpha -= downwash + config_.controlEffectiveness * elevator;
        } else if (p.kind == Panel::Kind::Rudder) {
            // Right rudder pushes the tail left, against the panel's "up" direction.
            alpha -= config_.controlEffectiveness * rudder;
        }

        const double reynolds = kAirDensity * speed * p.chord / kAirViscosity;
        const Coefficients k = coefficients(p.section, alpha, reynolds);
        if (p.kind == Panel::Kind::Wing) wingLift += k.lift / (2 * config_.panelsPerHalf);

        const double pressure = 0.5 * kAirDensity * speedSquared * p.area;
        const Vec3 along = Vec3{1, 0, 0} * (forward / speed) + p.up * (normal / speed);
        const Vec3 liftDirection = p.up * (forward / speed) - Vec3{1, 0, 0} * (normal / speed);
        const Vec3 f = liftDirection * (pressure * k.lift) - along * (pressure * k.drag);
        force += f;
        moment += cross(p.position, f);
        // Nose-up axis of the panel: for a level wing this is body +y.
        const Vec3 pitchAxis = cross(Vec3{1, 0, 0}, p.up);
        moment += pitchAxis * (pressure * p.chord * p.section.pitchingMoment);
    }

    Derivative d;
    d.velocity = s.velocity;
    d.acceleration = s.attitude.rotate(force) * (1 / config_.mass) + Vec3{0, 0, kGravity};

    const Vec3 I = config_.inertia, w = s.rates;
    const Vec3 gyro = cross(w, {I.x * w.x, I.y * w.y, I.z * w.z});
    const Vec3 net = moment - gyro;
    d.angularAcceleration = {net.x / I.x, net.y / I.y, net.z / I.z};

    const Quat q = s.attitude;
    d.attitudeRate = {0.5 * (-q.x * w.x - q.y * w.y - q.z * w.z),
                      0.5 * (q.w * w.x + q.y * w.z - q.z * w.y),
                      0.5 * (q.w * w.y - q.x * w.z + q.z * w.x),
                      0.5 * (q.w * w.z + q.x * w.y - q.y * w.x)};
    return d;
}

void Aircraft::step(const Controls& controls, Vec3 wind, double dt) {
    const auto advance = [](State s, const Derivative& d, double h) {
        s.position += d.velocity * h;
        s.velocity += d.acceleration * h;
        s.rates += d.angularAcceleration * h;
        const Quat& r = d.attitudeRate;
        s.attitude = {s.attitude.w + r.w * h, s.attitude.x + r.x * h, s.attitude.y + r.y * h,
                      s.attitude.z + r.z * h};
        return s;
    };

    // Classic fourth-order Runge-Kutta.
    const State start = state_;
    const Derivative k1 = derivative(start, controls, wind);
    const Derivative k2 = derivative(advance(start, k1, dt / 2), controls, wind);
    const Derivative k3 = derivative(advance(start, k2, dt / 2), controls, wind);
    const Derivative k4 = derivative(advance(start, k3, dt), controls, wind);

    State next = start;
    next = advance(next, k1, dt / 6);
    next = advance(next, k2, dt / 3);
    next = advance(next, k3, dt / 3);
    next = advance(next, k4, dt / 6);
    next.attitude = next.attitude.normalized();
    next.energyUsed += power(controls.throttle, norm(start.velocity - wind)) * dt;
    state_ = next;
}

}  // namespace sim
