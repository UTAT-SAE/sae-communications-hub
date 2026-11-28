/*
 * mission_manager.h
 *
 * The STM32 as the mission manager: after it's plugged in, it waits, uploads
 * the mission to the Cube (PX4), arms, and runs both flights by itself.
 * See the top of src/mission_manager.c for the full description.
 *
 * In main.cpp:
 *     setup():  transport_init();  mission_manager_init();
 *     loop():   mission_manager_update();
 */
#ifndef MISSION_MANAGER_H
#define MISSION_MANAGER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Call once at start-up (after transport_init). Starts the delay timer. */
void mission_manager_init(void);

/* Call over and over from the main loop. Never blocks. */
void mission_manager_update(void);

/* 0 = still running, 1 = mission finished, -1 = stopped (failure).
 * Handy for an LED. */
int mission_manager_status(void);

#ifdef __cplusplus
}
#endif

#endif /* MISSION_MANAGER_H */
