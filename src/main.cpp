/*
 * main.cpp  (PlatformIO entry point)
 * Runs the mission-manager state machine forever.
 * The green LED shows what it's doing:
 *   slow blink (0.5 s) = mission running / waiting
 *   solid on           = mission finished
 *   fast blink (0.1 s) = stopped after a failure (will not arm again)
 *
 * To run one of the older programs instead, swap the includes and calls:
 *   mission_resume.h -> mission_resume_init() / mission_resume_update()
 *   arming_test.h    -> mission_resume_init_test() / mission_resume_update_test()
 */
#include <Arduino.h>
#include "transport.h"
#include "mission_manager.h"
// #include "mission_resume.h"
// #include "arming_test.h"

static uint32_t last_blink = 0;

void setup()
{
    pinMode(LED_BUILTIN, OUTPUT);
    transport_init();
    delay(1000);
    transport_log("STM32 mission manager starting (sysid 1, compid 191)");
    mission_manager_init();
}

void loop()
{
    mission_manager_update();

    int status = mission_manager_status();
    if (status == 1) {
        digitalWrite(LED_BUILTIN, HIGH);
    } else {
        uint32_t period = (status < 0) ? 100 : 500;
        if (millis() - last_blink >= period) {
            digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
            last_blink = millis();
        }
    }
}
