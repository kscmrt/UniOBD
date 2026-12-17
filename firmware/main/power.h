#pragma once

#include <stdint.h>

/* First thing in app_main: after a timer wake-up this may go straight back to
 * deep sleep. Turns bus power on when it returns. */
void power_boot(uint16_t (*battery_mv)(void));

/* A byte arrived from a host app. */
void power_activity(void);

/* Call while idle: enters deep sleep after the idle time (engine off, car battery present). */
void power_poll(void);
