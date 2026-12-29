// Flies the 50 cm glider with fixed controls and writes the trajectory as CSV.
//
//   glide [seconds] [elevator deg] [rudder deg] [throttle 0..1] [initial bank deg]
#include <stdio.h>
#include <stdlib.h>

#include "sim/aircraft.h"

static double Argument(int _argc, char** _argv, int _index, double _fallback)
{
  return _argc > _index ? strtod(_argv[_index], NULL) : _fallback;
}

int main(int argc, char** argv)
{
  const double seconds = Argument(argc, argv, 1, 60);
  const Controls controls = {
    .elevator = DegToRad(Argument(argc, argv, 2, 0)),
    .rudder = DegToRad(Argument(argc, argv, 3, 0)),
    .throttle = Argument(argc, argv, 4, 0),
  };

  const AircraftConfig config = Aircraft50cmConfig();
  Aircraft glider;
  AircraftInit(&glider, &config);
  glider.state.position = MakeVec3(0, 0, -100);
  glider.state.velocity = MakeVec3(6.2, 0, 0);
  glider.state.attitude = QuatFromEuler(DegToRad(Argument(argc, argv, 5, 0)), 0, 0);

  const double dt = 0.002;
  const int stepsPerRow = 50;
  printf("time_s,north_m,east_m,altitude_m,airspeed_mps,sink_mps,roll_deg,pitch_deg,yaw_deg,"
         "energy_J\n");
  for (int i = 0; i * dt <= seconds; ++i)
  {
    const AircraftState* s = &glider.state;
    if (i % stepsPerRow == 0)
    {
      printf("%g,%g,%g,%g,%g,%g,%g,%g,%g,%g\n", i * dt, s->position.x, s->position.y, -s->position.z, Vec3Norm(s->velocity), s->velocity.z,
             RadToDeg(QuatRoll(s->attitude)), RadToDeg(QuatPitch(s->attitude)), RadToDeg(QuatYaw(s->attitude)), s->energyUsed);
    }
    AircraftStep(&glider, &controls, MakeVec3(0, 0, 0), dt);
  }
  return 0;
}
