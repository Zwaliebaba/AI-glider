// Six-degree-of-freedom model of the glider.
//
// Every lifting surface is cut into flat panels. Each panel sees its own local
// airflow, so dihedral effect, roll damping, tip stall and tail damping follow
// from geometry instead of hand-tuned stability derivatives.
//
// Frames: earth is north-east-down, body is forward-right-down. SI units.
#ifndef SIM_AIRCRAFT_H
#define SIM_AIRCRAFT_H

#include "sim/math3d.h"

#define SIM_GRAVITY 9.81
#define SIM_AIR_DENSITY 1.225
#define SIM_AIR_VISCOSITY 1.81e-5

enum
{
  WingPanelsPerHalf = 6,
  PanelCount = 2 * WingPanelsPerHalf + 2 // plus horizontal and vertical tail
};

// Surface deflections in radians, throttle 0..1.
// Positive elevator pitches up. Positive rudder yaws right. Positive aileron rolls right.
typedef struct
{
  double elevator;
  double rudder;
  double throttle;
  double aileron;
} Controls;

typedef struct
{
  Vec3 position; // earth frame, m; altitude is -position.z
  Vec3 velocity; // earth frame, m/s
  Quat attitude;
  Vec3 rates;        // body frame, rad/s
  double energyUsed; // J drawn from the battery
} AircraftState;

typedef struct
{
  double mass;  // kg
  Vec3 inertia; // principal moments, kg m^2

  double span;                 // m
  double chord;                // m
  double innerDihedral;        // rad, root to half of each wing
  double outerDihedral;        // rad, upturned tips
  double wingIncidence;        // rad
  double wingTwist;            // rad, left wing minus right: a crooked glider rolls right
  double wingAheadOfCg;        // m, quarter chord to centre of gravity
  double maxLift;              // wing lift coefficient at the stall
  double wingProfileDrag;      // at Reynolds number 50k
  double bodyDragArea;         // m^2
  double aileronEffectiveness; // zero without ailerons

  double tailArm;              // m
  double horizontalTailArea;   // m^2
  double verticalTailArea;     // m^2
  double tailIncidence;        // rad
  double finAngle;             // rad, front edge to the right: a crooked glider yaws right
  double controlEffectiveness; // angle-of-attack change per deflection
  double maxDeflection;        // rad

  double staticThrust;      // N at full throttle with a full battery
  double zeroThrustSpeed;   // m/s, also at full throttle with a full battery
  double propellerDiameter; // m
  double thrustHeight;      // m, of the propeller shaft above the centre of gravity
  double driveEfficiency;   // battery to propeller wake
  double avionicsPower;     // W, flight and vision computers
  double batteryEnergy;     // J, when full
} AircraftConfig;

typedef struct
{
  double liftSlope;     // per rad, finite-wing value
  double zeroLiftAngle; // rad
  double maxLift;
  double profileDrag;    // at Reynolds number 50k, scaled with Re^-0.5
  double inducedFactor;  // induced drag = factor * CL^2
  double pitchingMoment; // about the quarter chord
} Section;

typedef enum
{
  PanelWing,
  PanelElevator,
  PanelRudder
} PanelKind;

typedef struct
{
  PanelKind kind;
  Vec3 position; // quarter chord relative to the centre of gravity
  Vec3 up;       // unit normal, direction of positive lift
  double area;
  double chord;
  double incidence;
  Section section;
} Panel;

typedef struct
{
  AircraftConfig config;
  Panel panels[PanelCount];
  AircraftState state;
} Aircraft;

// Estimated values for a 50 cm glider of our own design. It stands in for the Ranger 600 until
// that one has been measured, see Design/small-glider.md.
AircraftConfig Aircraft50cmConfig(void);

// The Multiplex EasyStar 3 that carries the first boards. Mass, span and wing area are the
// maker's; the rest is estimated. Its high-mounted motor also pitches the nose down with
// throttle.
AircraftConfig AircraftEasystarConfig(void);

// Builds the panels from the configuration. The state starts level and at rest.
void AircraftInit(Aircraft* _aircraft, const AircraftConfig* _config);

// Advances by dt seconds with fixed controls and a uniform wind (earth frame).
void AircraftStep(Aircraft* _aircraft, const Controls* _controls, Vec3 _wind, double _dt);

// Share of the energy that is left in the battery, 0..1. The motor stops when it is empty.
double AircraftBatteryLeft(const Aircraft* _aircraft);

// Voltage of one cell without a load, with this share of the energy left.
double AircraftCellVoltage(double _batteryLeft);

// Propeller speed at this throttle, as a share of its speed with a full battery.
double AircraftPropellerSpeed(double _throttle, double _batteryLeft);

// Thrust in N and electrical power in W, for a propeller speed from 0 to 1.
double AircraftThrust(const AircraftConfig* _config, double _propellerSpeed, double _airspeed);
double AircraftPower(const AircraftConfig* _config, double _propellerSpeed, double _airspeed);

#endif
