// Flies low towards trees and houses with the imitated camera, and checks that the glider turns away.
// How often it gets through a wood is measured by obstacle_study, because that takes many flights.
#include <cstring>

#include "low_flight.h"

namespace
{

const CameraQuality kNormal;

// One tree straight ahead in a picture without mistakes.
void finds_distance(double distance, double height_of_tree, float own_height, bool blocked, double bare_trunk = 0.2)
{
  constexpr double radius = 4;
  if (verbose)
  {
    std::printf("tree of %.0f m, bare up to %.0f%%, at %.0f m, from %.0f m\n", height_of_tree, 100 * bare_trunk, distance,
                static_cast<double>(own_height));
  }
  CameraQuality perfect;
  perfect.sight = perfect.trunk_sight = 200;
  perfect.missed = perfect.edge = perfect.false_alarms = 0;
  ForwardCamera camera(1);
  camera.set_quality(perfect);
  Autopilot a;
  const ControlConfig config = Control50cmConfig();
  AutopilotInit(&a, &config);
  a.estimator.aligned = true;
  a.estimator.state.position = MakeVec3f(0, 0, 1.5f - own_height); // the hand is 1.5 m above the ground
  AircraftState state{};
  state.attitude = QuatFromEuler(0, 0, 0);
  state.position = MakeVec3(0, 0, -static_cast<double>(own_height));
  const std::vector<Obstacle> trees{{Obstacle::Kind::Tree, distance, 0, height_of_tree, radius, bare_trunk}};
  for (std::uint32_t ms = 0; ms <= 100; ++ms)
    camera.step(state, trees, ms, a);
  const Sector& middle = camera.scan().sector[ScanSectors / 2];
  check("blocked straight ahead", (middle.state == SectorBlocked) == blocked);
  if (blocked)
  {
    between("starts no further than, m", static_cast<double>(middle.from), 0, 1.1 * distance);
    between("ends no closer than, m", static_cast<double>(middle.to), distance - 4, 1.35 * distance);
    // Beside the trunk there are only leaves. They must not seem further away.
    const double aside = std::atan(0.8 * radius / distance) / static_cast<double>(camera.scan().sectorWidth);
    for (const double side : {-aside, aside})
    {
      const Sector& leaves = camera.scan().sector[static_cast<std::size_t>(ScanSectors / 2 + side)];
      check("blocked beside the trunk", leaves.state == SectorBlocked);
      between("leaves start no further than, m", static_cast<double>(leaves.from), 0, 1.1 * distance);
    }
  }
  check("free at the left edge", camera.scan().sector[0].state == SectorFree);
}

void turns_away_from_a_row(double wind, double angle, unsigned seed, bool with_camera)
{
  if (verbose)
    std::printf("row of trees, wind %.0f m/s, %.0f degrees, seed %u%s\n", wind, angle, seed, with_camera ? "" : ", no camera");
  Channels sticks;
  Flight f = at_a_row(Airframe::Span50, wind, seed, with_camera ? &kNormal : nullptr, angle, sticks);
  const LowFlight log = fly_low(f, 25);
  if (!with_camera)
  {
    check("hits the trees without a camera", log.hit);
    return;
  }
  check("still flying", f.phase() == Phase::Flying && f.supervisor().mode == ModeAutopilot);
  between("detours", log.detours, 1, 60);
}

void flies_the_route_in_an_open_field()
{
  if (verbose)
    std::printf("open field\n");
  Channels sticks;
  Flight f = low_on_route(Airframe::Span50, 2, 5, sticks, &kNormal);
  const LowFlight log = fly_low(f, 180);
  check("still flying", f.phase() == Phase::Flying);
  between("waypoints reached", log.reached, 4, 10);
  // Other gusts give other numbers: 7 to 51 m in 200 flights.
  between("least room to the border, m", log.least_room, 5, 100);
}

void climbs_in_fog()
{
  if (verbose)
    std::printf("fog\n");
  Channels sticks;
  Flight f = low_on_route(Airframe::Span50, 2, 7, sticks, &kNormal);
  between("height before, m", height(f), 10, 15);
  f.camera().set_fog(true);
  fly_low(f, 50);
  between("height without a picture, m", height(f), 34, 48);
  f.camera().set_fog(false);
  fly_low(f, 60);
  between("height with a picture again, m", height(f), 9, 18);
}

void gets_through_most_woods(double wind)
{
  if (verbose)
    std::printf("woods, wind %.0f m/s\n", wind);
  constexpr int flights = 10;
  int hits = 0, reached = 0;
  double least_room = 1e9;
  for (unsigned seed = 1; seed <= flights; ++seed)
  {
    Channels sticks;
    Flight f = low_on_route(Airframe::Span50, wind, seed, sticks, &kNormal);
    f.set_obstacles(away_from(f, make_wood(seed, 20, 290, -140, 140, 10, 14)));
    const LowFlight log = fly_low(f, 90);
    hits += log.hit;
    reached += log.reached;
    least_room = std::min(least_room, log.least_room);
  }
  // Without a camera about nine of ten hit a tree in this time.
  between("hits in ten flights of 90 s", hits, 0, 4);
  between("waypoints reached", reached, 10, 100);
}

// Trying every way around takes longer than one control step may last.
void searches_in_parts()
{
  if (verbose)
    std::printf("search in parts\n");
  Estimator e;
  EstimatorInit(&e);
  e.air = MakeVec3f(6.4f, 0, 0);
  const ControlConfig config = Control50cmConfig();
  const WantedPath north{true, 0, 0, false};
  ObstacleScan scan{};
  scan.canSee = true;
  scan.sectorWidth = Radians(63) / static_cast<float>(ScanSectors);
  scan.firstBearing = -Radians(31.5f);
  for (Sector& s : scan.sector)
    s = {SectorFree, SCAN_RANGE, SCAN_RANGE, true};
  ObstacleMap field, trees;
  DetourSearch search;
  ObstaclesInit(&field);
  for (int picture = 0; picture < 4; ++picture)
    ObstaclesScan(&field, &scan);
  Detour detour{};
  check("answers at once if the way is free", DetourStart(&search, &field, nullptr, &e, &config, &north, &detour));
  check("no detour", !detour.needed && !search.busy);

  // Only the right edge of the picture is free.
  for (int i = 0; i < 28; ++i)
    scan.sector[i] = {SectorBlocked, 20, 22, true};
  ObstaclesInit(&trees);
  for (int picture = 0; picture < 4; ++picture)
    ObstaclesScan(&trees, &scan);
  Detour answers[2]{};
  for (int run = 0; run < 2; ++run)
  {
    Detour& answer = answers[run];
    ObstacleMap map = trees;
    check("needs a search", !DetourStart(&search, &map, nullptr, &e, &config, &north, &answer));
    if (run == 1)
      ObstaclesInit(&map);
    int steps = 0;
    for (bool ready = false; !ready && steps < 100; ++steps)
    {
      check("keeps the previous answer meanwhile", !answer.needed);
      const int before = search.next;
      ready = DetourContinue(&search, nullptr, &e, &answer);
      between("paths tried in one step", search.next - before, 1, DetourPathsPerStep);
    }
    between("steps", steps, 2, 5);
    check("finished", answer.needed && !search.busy);
    between("bank to the free side, degrees", static_cast<double>(Degrees(answer.bank)), 5, 31);
  }
  check("the map may change meanwhile", answers[0].bank == answers[1].bank && answers[0].freeTime == answers[1].freeTime);
}

} // namespace

int main(int count, char** arguments)
{
  verbose = count > 1 && std::strcmp(arguments[1], "-v") == 0;
  searches_in_parts();
  finds_distance(20, 15, 12, true);
  finds_distance(40, 15, 12, true);
  for (const double distance : {20.0, 30.0, 40.0})
    finds_distance(distance, 15, 12, true, 0.35);
  finds_distance(30, 6, 12, false); // it passes well above
  for (unsigned seed = 1; seed <= 4; ++seed)
  {
    turns_away_from_a_row(0, 0, seed, true);
    turns_away_from_a_row(3, 0, seed, true);
    turns_away_from_a_row(0, 30, seed, true);
  }
  turns_away_from_a_row(0, 0, 1, false);
  flies_the_route_in_an_open_field();
  climbs_in_fog();
  gets_through_most_woods(0);
  std::printf("%d failures\n", failures);
  return failures != 0;
}
