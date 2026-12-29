#include "sim/aircraft.h"

#include <string.h>

// Typical for small propellers, as a share of the diameter. Measure it with the real motor.
static const double TORQUE_PER_THRUST = 0.07;

typedef struct
{
  double lift, drag;
} Coefficients;

typedef struct
{
  Vec3 velocity;
  Vec3 acceleration;
  Vec3 angularAcceleration;
  Quat attitudeRate;
} Derivative;

AircraftConfig Aircraft50cmConfig(void)
{
  const AircraftConfig config = {
    .mass = 0.081,
    .inertia = {0.00038, 0.00031, 0.00067},

    .span = 0.50,
    .chord = 0.11,
    .innerDihedral = DegToRad(4),
    .outerDihedral = DegToRad(16),
    .wingIncidence = DegToRad(2),
    .wingAheadOfCg = 0.006,
    .maxLift = 0.95,
    .wingProfileDrag = 0.028, // midway between the sizing script's cases
    .bodyDragArea = 0.016 * 0.055,

    .tailArm = 0.25,
    .horizontalTailArea = 0.0125, // with less, two degrees of elevator led to a dive
    .verticalTailArea = 0.0044,
    .tailIncidence = DegToRad(1.4), // trims near 5.9 m/s with neutral elevator
    .controlEffectiveness = 0.55,
    .maxDeflection = DegToRad(25),

    .staticThrust = 0.75,
    .zeroThrustSpeed = 13.0,
    .propellerDiameter = 0.065, // as on the Ranger 600
    .driveEfficiency = 0.48,
    .avionicsPower = 1.35,
    .batteryEnergy = 3.7 * 3600, // one cell of 1100 mAh, with some reserve
  };
  return config;
}

AircraftConfig AircraftEasystarConfig(void)
{
  const AircraftConfig config = {
    .mass = 0.76, // 700 g and 60 g of our boards
    .inertia = {0.032, 0.037, 0.065},

    .span = 1.366,
    .chord = 0.205, // 28 dm^2
    .innerDihedral = DegToRad(4),
    .outerDihedral = DegToRad(8),
    .wingIncidence = DegToRad(2),
    .wingAheadOfCg = 0.020,
    .maxLift = 1.0,
    .wingProfileDrag = 0.028,
    .bodyDragArea = 0.018 * 0.28,
    .aileronEffectiveness = 0.35,

    .tailArm = 0.55,
    .horizontalTailArea = 0.045,
    .verticalTailArea = 0.020,
    .tailIncidence = DegToRad(1.4), // trims near 8 m/s with neutral elevator
    .controlEffectiveness = 0.55,
    .maxDeflection = DegToRad(25),

    .staticThrust = 8.0, // 150 W, 14 A from three cells
    .zeroThrustSpeed = 22.0,
    .propellerDiameter = 0.178,
    // Full power then needs 4 degrees of elevator. The maker allows about 8 on the EasyStar II.
    .thrustHeight = 0.04,
    .driveEfficiency = 0.60,
    .avionicsPower = 1.35,
    .batteryEnergy = 24.4 * 3600, // three cells of 2200 mAh
  };
  return config;
}

static double FiniteLiftSlope(double _aspectRatio)
{
  return 2 * SIM_PI / (1 + 2 / _aspectRatio);
}

static Panel TailPanel(PanelKind _kind, double _area, double _aspectRatio, Vec3 _position, Vec3 _up, double _incidence)
{
  const Panel panel = {
    .kind = _kind,
    .position = _position,
    .up = _up,
    .area = _area,
    .chord = sqrt(_area / _aspectRatio),
    .incidence = _incidence,
    .section = {.liftSlope = FiniteLiftSlope(_aspectRatio),
                .maxLift = 0.8,
                .profileDrag = 0.025,
                .inducedFactor = 1 / (SIM_PI * _aspectRatio * 0.8)},
  };
  return panel;
}

void AircraftInit(Aircraft* _aircraft, const AircraftConfig* _config)
{
  const AircraftConfig* c = _config;
  memset(_aircraft, 0, sizeof *_aircraft);
  _aircraft->config = *c;
  _aircraft->state.attitude.w = 1;

  const double aspectRatio = c->span / c->chord;
  const Section wing = {
    .liftSlope = FiniteLiftSlope(aspectRatio),
    .zeroLiftAngle = DegToRad(-4),
    .maxLift = c->maxLift,
    .profileDrag = c->wingProfileDrag,
    .inducedFactor = 1 / (SIM_PI * aspectRatio * 0.85),
    .pitchingMoment = -0.08,
  };
  const double width = c->span / 2 / WingPanelsPerHalf;
  Panel* next = _aircraft->panels;
  for (int side = -1; side <= 1; side += 2)
  {
    double y = 0, z = 0;
    for (int i = 0; i < WingPanelsPerHalf; ++i)
    {
      const double dihedral = 2 * i < WingPanelsPerHalf ? c->innerDihedral : c->outerDihedral;
      const double dy = width * cos(dihedral), dz = -width * sin(dihedral);
      const Panel panel = {
        .kind = PanelWing,
        .position = MakeVec3(c->wingAheadOfCg, side * (y + dy / 2), z + dz / 2),
        .up = MakeVec3(0, -side * sin(dihedral), -cos(dihedral)),
        .area = width * c->chord,
        .chord = c->chord,
        .incidence = c->wingIncidence - side * c->wingTwist / 2,
        .section = wing,
      };
      *next++ = panel;
      y += dy;
      z += dz;
    }
  }
  *next++ = TailPanel(PanelElevator, c->horizontalTailArea, 4.0, MakeVec3(-c->tailArm, 0, 0), MakeVec3(0, 0, -1), c->tailIncidence);
  *next = TailPanel(PanelRudder, c->verticalTailArea, 1.8, MakeVec3(-c->tailArm, 0, -0.05), MakeVec3(0, 1, 0), -c->finAngle);
}

// Linear lift up to maxLift, then a gentle fall into flat-plate behaviour, as thin foam wings of
// this size show. The width of that fall is a guess until a real stall has been logged.
static Coefficients ComputeCoefficients(const Section* _s, double _alpha, double _reynolds)
{
  const double linear = _s->liftSlope * (_alpha - _s->zeroLiftAngle);
  const double plate = Clamp(1.1 * sin(2 * _alpha), -0.8, 0.8);
  const double excess = (fabs(linear) - _s->maxLift) / (_s->liftSlope * DegToRad(12));
  const double past = Clamp(excess, 0.0, 1.0);
  const double stalled = past * past * (3 - 2 * past);
  const double attached = Clamp(linear, -_s->maxLift, _s->maxLift);
  const double sine = sin(_alpha);

  Coefficients k;
  k.lift = (1 - stalled) * attached + stalled * plate;
  k.drag = _s->profileDrag * sqrt(50e3 / fmax(_reynolds, 10e3)) + _s->inducedFactor * k.lift * k.lift + stalled * 1.8 * sine * sine;
  return k;
}

double AircraftBatteryLeft(const Aircraft* _aircraft)
{
  return fmax(0, 1 - _aircraft->state.energyUsed / _aircraft->config.batteryEnergy);
}

// The motor turns in proportion to the voltage. This is the typical discharge curve of a lithium
// polymer cell: 4.2 V full, 3.8 V half full, 3.3 V empty.
double AircraftCellVoltage(double _left)
{
  static const double CURVE[][2] = {{0, 3.3}, {0.1, 3.6}, {0.2, 3.7}, {0.5, 3.8}, {0.8, 4.0}, {1, 4.2}};
  int i = 1;
  while (i < 5 && _left > CURVE[i][0])
    ++i;
  const double share = (_left - CURVE[i - 1][0]) / (CURVE[i][0] - CURVE[i - 1][0]);
  return CURVE[i - 1][1] + share * (CURVE[i][1] - CURVE[i - 1][1]);
}

double AircraftPropellerSpeed(double _throttle, double _batteryLeft)
{
  if (_batteryLeft <= 0)
    return 0;
  return Clamp(_throttle, 0, 1) * AircraftCellVoltage(_batteryLeft) / AircraftCellVoltage(1);
}

// Thrust grows with the square of the propeller speed and falls as the blades run out of bite.
// Turning too slowly for the airspeed, the propeller brakes. Stopped, it folds.
double AircraftThrust(const AircraftConfig* _c, double _propellerSpeed, double _airspeed)
{
  return _c->staticThrust * _propellerSpeed * (_propellerSpeed - _airspeed / _c->zeroThrustSpeed);
}

double AircraftPower(const AircraftConfig* _c, double _propellerSpeed, double _airspeed)
{
  const double force = fmax(0, AircraftThrust(_c, _propellerSpeed, _airspeed));
  const double disc = SIM_PI / 4 * _c->propellerDiameter * _c->propellerDiameter;
  const double half = _airspeed / 2;
  const double wake = half + sqrt(half * half + force / (2 * SIM_AIR_DENSITY * disc));
  return force * wake / _c->driveEfficiency + _c->avionicsPower;
}

static Derivative ComputeDerivative(const Aircraft* _aircraft, const AircraftState* _s, const Controls* _controls, double _propellerSpeed,
                                    Vec3 _wind)
{
  const AircraftConfig* c = &_aircraft->config;
  const Vec3 forwardAxis = MakeVec3(1, 0, 0);
  const Vec3 air = QuatUnrotate(_s->attitude, Vec3Sub(_s->velocity, _wind));
  const double airspeed = Vec3Norm(air);
  const double elevator = Clamp(_controls->elevator, -c->maxDeflection, c->maxDeflection);
  const double aileron = Clamp(_controls->aileron, -c->maxDeflection, c->maxDeflection);
  const double rudder = Clamp(_controls->rudder, -c->maxDeflection, c->maxDeflection);

  const double thrust = AircraftThrust(c, _propellerSpeed, air.x);
  Vec3 force = MakeVec3(thrust, 0, 0);
  force = Vec3Add(force, Vec3Scale(air, -0.5 * SIM_AIR_DENSITY * airspeed * c->bodyDragArea));
  // A shaft above the centre of gravity pushes the nose down. The propeller turns clockwise seen
  // from behind, so the glider wants to roll left.
  const double torque = TORQUE_PER_THRUST * c->propellerDiameter * fmax(0, thrust);
  Vec3 moment = MakeVec3(-torque, -c->thrustHeight * thrust, 0);

  // Wing panels come first, so their mean lift gives the downwash at the tail.
  double wingLift = 0;
  for (int i = 0; i < PanelCount; ++i)
  {
    const Panel* p = &_aircraft->panels[i];
    const Vec3 local = Vec3Add(air, Vec3Cross(_s->rates, p->position));
    const double forward = local.x, normal = Vec3Dot(local, p->up);
    const double speedSquared = forward * forward + normal * normal;
    if (speedSquared < 1e-6)
      continue;
    const double speed = sqrt(speedSquared);

    double alpha = atan2(-normal, forward) + p->incidence;
    // Ailerons span the outer half of each wing.
    if (p->kind == PanelWing && i % WingPanelsPerHalf >= WingPanelsPerHalf / 2)
    {
      alpha += (p->position.y < 0 ? 1 : -1) * c->aileronEffectiveness * aileron;
    }
    if (p->kind == PanelElevator)
    {
      const double downwash = 2 * wingLift / (SIM_PI * c->span / c->chord);
      alpha -= downwash + c->controlEffectiveness * elevator;
    }
    else if (p->kind == PanelRudder)
    {
      // Right rudder pushes the tail left, against the panel's "up" direction.
      alpha -= c->controlEffectiveness * rudder;
    }

    const double reynolds = SIM_AIR_DENSITY * speed * p->chord / SIM_AIR_VISCOSITY;
    const Coefficients k = ComputeCoefficients(&p->section, alpha, reynolds);
    if (p->kind == PanelWing)
      wingLift += k.lift / (2 * WingPanelsPerHalf);

    const double pressure = 0.5 * SIM_AIR_DENSITY * speedSquared * p->area;
    const Vec3 along = Vec3Add(Vec3Scale(forwardAxis, forward / speed), Vec3Scale(p->up, normal / speed));
    const Vec3 liftDirection = Vec3Sub(Vec3Scale(p->up, forward / speed), Vec3Scale(forwardAxis, normal / speed));
    const Vec3 f = Vec3Sub(Vec3Scale(liftDirection, pressure * k.lift), Vec3Scale(along, pressure * k.drag));
    force = Vec3Add(force, f);
    moment = Vec3Add(moment, Vec3Cross(p->position, f));
    // Nose-up axis of the panel: for a level wing this is body +y.
    const Vec3 pitchAxis = Vec3Cross(forwardAxis, p->up);
    const double pitching = pressure * p->chord * p->section.pitchingMoment;
    moment = Vec3Add(moment, Vec3Scale(pitchAxis, pitching));
  }

  const Vec3 inertia = c->inertia, w = _s->rates;
  const Vec3 momentum = MakeVec3(inertia.x * w.x, inertia.y * w.y, inertia.z * w.z);
  const Vec3 net = Vec3Sub(moment, Vec3Cross(w, momentum));
  const Quat q = _s->attitude;

  Derivative d;
  d.velocity = _s->velocity;
  d.acceleration = Vec3Add(Vec3Scale(QuatRotate(q, force), 1 / c->mass), MakeVec3(0, 0, SIM_GRAVITY));
  d.angularAcceleration = MakeVec3(net.x / inertia.x, net.y / inertia.y, net.z / inertia.z);
  d.attitudeRate.w = 0.5 * (-q.x * w.x - q.y * w.y - q.z * w.z);
  d.attitudeRate.x = 0.5 * (q.w * w.x + q.y * w.z - q.z * w.y);
  d.attitudeRate.y = 0.5 * (q.w * w.y - q.x * w.z + q.z * w.x);
  d.attitudeRate.z = 0.5 * (q.w * w.z + q.x * w.y - q.y * w.x);
  return d;
}

static AircraftState Advance(AircraftState _s, const Derivative* _d, double _h)
{
  _s.position = Vec3Add(_s.position, Vec3Scale(_d->velocity, _h));
  _s.velocity = Vec3Add(_s.velocity, Vec3Scale(_d->acceleration, _h));
  _s.rates = Vec3Add(_s.rates, Vec3Scale(_d->angularAcceleration, _h));
  _s.attitude.w += _d->attitudeRate.w * _h;
  _s.attitude.x += _d->attitudeRate.x * _h;
  _s.attitude.y += _d->attitudeRate.y * _h;
  _s.attitude.z += _d->attitudeRate.z * _h;
  return _s;
}

void AircraftStep(Aircraft* _aircraft, const Controls* _controls, Vec3 _wind, double _dt)
{
  // Classic fourth-order Runge-Kutta.
  const AircraftState start = _aircraft->state;
  const double propellerSpeed = AircraftPropellerSpeed(_controls->throttle, AircraftBatteryLeft(_aircraft));
  const Derivative k1 = ComputeDerivative(_aircraft, &start, _controls, propellerSpeed, _wind);
  const AircraftState s2 = Advance(start, &k1, _dt / 2);
  const Derivative k2 = ComputeDerivative(_aircraft, &s2, _controls, propellerSpeed, _wind);
  const AircraftState s3 = Advance(start, &k2, _dt / 2);
  const Derivative k3 = ComputeDerivative(_aircraft, &s3, _controls, propellerSpeed, _wind);
  const AircraftState s4 = Advance(start, &k3, _dt);
  const Derivative k4 = ComputeDerivative(_aircraft, &s4, _controls, propellerSpeed, _wind);

  AircraftState next = Advance(start, &k1, _dt / 6);
  next = Advance(next, &k2, _dt / 3);
  next = Advance(next, &k3, _dt / 3);
  next = Advance(next, &k4, _dt / 6);
  next.attitude = QuatNormalize(next.attitude);

  const double airspeed = Vec3Norm(Vec3Sub(start.velocity, _wind));
  next.energyUsed += AircraftPower(&_aircraft->config, propellerSpeed, airspeed) * _dt;
  _aircraft->state = next;
}
