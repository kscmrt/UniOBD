#pragma once

#include "elm.h"

/* ESP32 TWAI controller routed to one of the three CAN transceivers. */
void can_twai_init(void);
int can_twai_open(void *ctx, const elm_can_cfg_t *cfg);
void can_twai_close(void *ctx);
int can_twai_send(void *ctx, const elm_frame_t *f);
int can_twai_recv(void *ctx, elm_frame_t *f, uint32_t timeout_ms);
