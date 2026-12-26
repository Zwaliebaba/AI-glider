#include <cstdlib>
extern double v3_launch_speed_by_airframe[2];
namespace { struct Set { Set() { if (const char *a = std::getenv("V3_LAUNCH_50")) v3_launch_speed_by_airframe[0] = std::atof(a);
                                 if (const char *b = std::getenv("V3_LAUNCH_ES")) v3_launch_speed_by_airframe[1] = std::atof(b); } } set; }
