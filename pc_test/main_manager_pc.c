/*
 * main_manager_pc.c  (LAPTOP TEST VERSION, see pc_test/README.md)
 *
 * Runs the STM32 mission-manager logic on your laptop against PX4 SITL
 * (UDP port 14540). Linux / WSL only.
 */
#include "mission_manager.h"
#include "transport.h"

#include <unistd.h>

int main(void)
{
    if (transport_init() != 0) {
        return 1;
    }
    transport_log("STM32 mission manager (laptop test build), waiting for PX4...");

    mission_manager_init();
    while (1) {
        mission_manager_update();
        usleep(10000);   /* 10 ms, so we don't use 100% CPU */
    }
    return 0;
}
