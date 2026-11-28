/*
 * sim.h  (TEST ONLY)
 *
 * A fake PX4 + fake clock, used by test_manager.c to test the mission manager
 * on a laptop with no drone and no SITL.
 */
#ifndef SIM_H
#define SIM_H

#include <stdint.h>

enum {
    SCEN_NORMAL,          /* everything works (first MISSION_COUNT is dropped) */
    SCEN_CRASH_FLIGHT_1,  /* drone falls right after the first takeoff         */
    SCEN_LAND_SHORT,      /* flight 1 lands early, 3 m out (like a failsafe)  */
    SCEN_NO_GPS           /* GPS never gets a fix                              */
};

typedef struct {
    int      arm_count;         /* how many times the STM armed the drone */
    uint32_t first_arm_ms;      /* when the first arm happened            */
    int      landings;
    double   land_n[4], land_e[4];  /* landing spots, metres from start   */
    int      uploads_ok;
} sim_result_t;

void sim_reset(int scenario, float yaw_deg);
void sim_step(uint32_t dt_ms);
const sim_result_t *sim_result(void);

#endif
