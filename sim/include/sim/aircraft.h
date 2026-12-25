#pragma once
// Six-degree-of-freedom model of the 80 cm glider.
//
// Every lifting surface is cut into flat panels. Each panel sees its own local
// airflow, so dihedral effect, roll damping, tip stall and tail damping follow
// from geometry instead of hand-tuned stability derivatives.
//
// Frames: earth is north-east-down, body is forward-right-down. SI units.
#include <vector>

#include "sim/math.h"

namespace sim {

inline constexpr double kGravity = 9.81;
inline constexpr double kAirDensity = 1.225;
inline constexpr double kAirViscosity = 1.81e-5;

// Surface deflections in radians, throttle 0..1.
// Positive elevator pitches up. Positive rudder yaws right.
struct Controls {
    double elevator = 0;
    double rudder = 0;
    double throttle = 0;
};

struct State {
    Vec3 position;      // earth frame, m
    Vec3 velocity;      // earth frame, m/s
    Quat attitude;
    Vec3 rates;         // body frame, rad/s
    double energyUsed = 0;  // J drawn from the battery

    double altitude() const { return -position.z; }
};

struct Section {
    double liftSlope;       // per rad, finite-wing value
    double zeroLiftAngle;   // rad
    double maxLift;
    double profileDrag;     // at Reynolds number 50k, scaled with Re^-0.5
    double inducedFactor;   // induced drag = factor * CL^2
    double pitchingMoment;  // about the quarter chord
};

struct Panel {
    Vec3 position;   // quarter chord relative to the centre of gravity
    Vec3 up;         // unit normal, direction of positive lift
    double area;
    double chord;
    double incidence;
    Section section;
    enum class Kind { Wing, Elevator, Rudder } kind;
};

struct AircraftConfig {
    double mass = 0.176;
    Vec3 inertia{0.0025, 0.0032, 0.0054};  // principal moments, estimated

    double span = 0.80;
    double chord = 0.12;
    double innerDihedral = deg(4);   // root to half of each wing
    double outerDihedral = deg(16);  // upturned tips
    double wingIncidence = deg(2);
    double wingAheadOfCg = 0.012;    // quarter chord to centre of gravity
    int panelsPerHalf = 6;

    double tailArm = 0.38;
    double horizontalTailArea = 0.0136;
    double verticalTailArea = 0.0080;
    double tailIncidence = deg(1.6);   // trims near 6.9 m/s with neutral elevator
    double controlEffectiveness = 0.55;  // angle-of-attack change per deflection
    double maxDeflection = deg(25);

    double maxLift = 0.95;
    double wingProfileDrag = 0.028;   // midway between the sizing script's cases
    double bodyDragArea = 0.016 * 0.096;

    double staticThrust = 1.5;       // N at full throttle
    double zeroThrustSpeed = 14.0;   // m/s
    double propellerDiameter = 0.15;
    double driveEfficiency = 0.55;   // battery to propeller wake
    double avionicsPower = 1.35;     // W, flight and vision computers
};

class Aircraft {
public:
    explicit Aircraft(const AircraftConfig& config = {});

    // Advances by dt seconds with fixed controls and a uniform wind (earth frame).
    void step(const Controls& controls, Vec3 wind, double dt);

    State& state() { return state_; }
    const State& state() const { return state_; }
    const AircraftConfig& config() const { return config_; }

    // Electrical power drawn from the battery, W.
    double power(double throttle, double airspeed) const;

private:
    struct Derivative {
        Vec3 velocity, acceleration, angularAcceleration;
        Quat attitudeRate;
    };
    Derivative derivative(const State& s, const Controls& c, Vec3 wind) const;
    double thrust(double throttle, double airspeed) const;

    AircraftConfig config_;
    std::vector<Panel> panels_;
    State state_;
};

}  // namespace sim
