// Claim 6a: the repository's autopilot_test, unchanged, run under my MIL-F-8785C Dryden gusts.
// The test's main is renamed test_main on the compiler command line; this file sets the gust model first.
//   c6_aptest <gust model 0|1> <roll gust 0|1>
#include <cstdio>
#include <cstdlib>
#include "hooks.h"
int test_main(int count, char **arguments);
int main(int count, char **arguments) {
    g_h.gust_model = count > 1 ? std::atoi(arguments[1]) : 1;
    g_h.roll_gust = count > 2 && std::atoi(arguments[2]) != 0;
    char name[] = "autopilot_test";
    char *none[] = {name, nullptr};
    return test_main(1, none);
}
