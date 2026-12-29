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
  WING_PANELS_PER_HALF = 6,
  PANEL_COUNT = 2 * WING_PANELS_PER_HALF + 2 // plus horizontal and vertical tail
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
  Vec3 rates;         // body frame, rad/s
  double energy_used; // J drawn from the battery
} AircraftState;

typedef struct
{
  double mass;  // kg
  Vec3 inertia; // principal moments, kg m^2

  double span;                  // m
  double chord;                 // m
  double inner_dihedral;        // rad, root to half of each wing
  double outer_dihedral;        // rad, upturned tips
  double wing_incidence;        // rad
  double wing_twist;            // rad, left wing minus right: a crooked glider rolls right
  double wing_ahead_of_cg;      // m, quarter chord to centre of gravity
  double max_lift;              // wing lift coefficient at the stall
  double wing_profile_drag;     // at Reynolds number 50k
  double body_drag_area;        // m^2
  double aileron_effectiveness; // zero without ailerons

  double tail_arm;              // m
  double horizontal_tail_area;  // m^2
  double vertical_tail_area;    // m^2
  double tail_incidence;        // rad
  double fin_angle;             // rad, front edge to the right: a crooked glider yaws right
  double control_effectiveness; // angle-of-attack change per deflection
  double max_deflection;        // rad

  double static_thrust;      // N at full throttle with a full battery
  double zero_thrust_speed;  // m/s, also at full throttle with a full battery
  double propeller_diameter; // m
  double thrust_height;      // m, of the propeller shaft above the centre of gravity
  double drive_efficiency;   // battery to propeller wake
  double avionics_power;     // W, flight and vision computers
  double battery_energy;     // J, when full
} AircraftConfig;

typedef struct
{
  double lift_slope;      // per rad, finite-wing value
  double zero_lift_angle; // rad
  double max_lift;
  double profile_drag;    // at Reynolds number 50k, scaled with Re^-0.5
  double induced_factor;  // induced drag = factor * CL^2
  double pitching_moment; // about the quarter chord
} Section;

typedef enum
{
  PANEL_WING,
  PANEL_ELEVATOR,
  PANEL_RUDDER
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
  Panel panels[PANEL_COUNT];
  AircraftState state;
} Aircraft;

// Estimated values for a 50 cm glider of our own design. It stands in for the Ranger 600 until
// that one has been measured, see Design/small-glider.md.
AircraftConfig aircraft_50cm_config(void);

// The Multiplex EasyStar 3 that carries the first boards. Mass, span and wing area are the
// maker's; the rest is estimated. Its high-mounted motor also pitches the nose down with
// throttle.
AircraftConfig aircraft_easystar_config(void);

// Builds the panels from the configuration. The state starts level and at rest.
void aircraft_init(Aircraft* aircraft, const AircraftConfig* config);

// Advances by dt seconds with fixed controls and a uniform wind (earth frame).
void aircraft_step(Aircraft* aircraft, const Controls* controls, Vec3 wind, double dt);

// Share of the energy that is left in the battery, 0..1. The motor stops when it is empty.
double aircraft_battery_left(const Aircraft* aircraft);

// Voltage of one cell without a load, with this share of the energy left.
double aircraft_cell_voltage(double battery_left);

// Propeller speed at this throttle, as a share of its speed with a full battery.
double aircraft_propeller_speed(double throttle, double battery_left);

// Thrust in N and electrical power in W, for a propeller speed from 0 to 1.
double aircraft_thrust(const AircraftConfig* config, double propeller_speed, double airspeed);
double aircraft_power(const AircraftConfig* config, double propeller_speed, double airspeed);

#endif
