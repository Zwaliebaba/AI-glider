// Emulates a different maths library: every call of the listed functions returns the neighbouring
// floating-point number on alternate calls. Linked with -Wl,--wrap=... (see run_repro.sh).
#include <math.h>
static unsigned n;
#define WRAP1(name, type, next) type __real_##name(type); type __wrap_##name(type x) { type r = __real_##name(x); return (++n & 1) ? next(r, (type)INFINITY) : r; }
#define WRAP2(name, type, next) type __real_##name(type, type); type __wrap_##name(type x, type y) { type r = __real_##name(x, y); return (++n & 1) ? next(r, (type)INFINITY) : r; }
WRAP1(sin, double, nextafter) WRAP1(cos, double, nextafter) WRAP1(asin, double, nextafter) WRAP1(acos, double, nextafter)
WRAP1(log, double, nextafter) WRAP1(exp, double, nextafter) WRAP2(atan2, double, nextafter)
WRAP1(sinf, float, nextafterf) WRAP1(cosf, float, nextafterf) WRAP1(tanf, float, nextafterf) WRAP1(asinf, float, nextafterf)
WRAP2(atan2f, float, nextafterf)
