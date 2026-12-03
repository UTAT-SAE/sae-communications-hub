/*
 * test_manager.c  (TEST ONLY)
 *
 * Runs mission_manager.c against the fake PX4 in transport_sim.c and checks
 * Grant's requirements. Build and run:   make test
 */
#include "mission_manager.h"
#include "sim.h"

#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int fails = 0;

static void check(int ok, const char *what)
{
    printf("  %s  %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) fails++;
}

static void run(const char *name, int scenario, float yaw_deg, uint32_t seconds)
{
    printf("\n=== %s ===\n", name);
    sim_reset(scenario, yaw_deg);
    mission_manager_init();
    for (uint32_t t = 0; t < seconds * 1000u; t += 10) {
        sim_step(10);
        mission_manager_update();
    }
    printf("  --- checks ---\n");
}

int main(void)
{
    const sim_result_t *r;

    /* 1. Normal mission, drone pointing 30 deg (NNE) */
    run("Normal mission (nose at 30 deg)", SCEN_NORMAL, 30.0f, 200);
    r = sim_result();
    double fn = 10.0 * cos(30.0 * M_PI / 180.0);
    double fe = 10.0 * sin(30.0 * M_PI / 180.0);
    check(mission_manager_status() == 1, "mission finished");
    check(r->first_arm_ms >= 30000u, "no arming before the 30 s delay");
    check(r->arm_count == 2, "armed exactly twice (flight 1 and flight 2)");
    check(r->landings == 2, "landed twice");
    check(hypot(r->land_n[0] - fn, r->land_e[0] - fe) < 0.5,
          "landing 1 is 10 m straight ahead of the nose");
    check(hypot(r->land_n[1], r->land_e[1]) < 0.5,
          "landing 2 is back at the start point");
    check(r->uploads_ok == 1, "mission upload worked (after a lost MISSION_COUNT)");

    /* 2. Crash during flight 1 */
    run("Crash during flight 1", SCEN_CRASH_FLIGHT_1, 0.0f, 200);
    r = sim_result();
    check(mission_manager_status() == -1, "mission aborted");
    check(r->arm_count == 1, "never armed again after the crash");

    /* 3. Flight 1 lands in the wrong place (didn't finish the first half) */
    run("Flight 1 lands 3 m out", SCEN_LAND_SHORT, 0.0f, 200);
    r = sim_result();
    check(mission_manager_status() == -1, "mission aborted");
    check(r->arm_count == 1, "did not arm for flight 2");

    /* 3. No GPS fix */
    run("No GPS fix", SCEN_NO_GPS, 0.0f, 120);
    r = sim_result();
    check(r->arm_count == 0, "never armed without a GPS fix");

    printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
    return fails ? 1 : 0;
}
