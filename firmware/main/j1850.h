#pragma once

#include <stddef.h>
#include <stdint.h>

/* SAE J1850 PWM / VPW with the discrete driver (hardware/TASARIM.md, J1850);
 * callbacks for elm_io_t. j1850_open must be called from the task that later
 * calls send/recv: the receive interrupt runs on that task's core. */
void j1850_init(void);
int j1850_open(void *ctx, uint8_t mode, uint8_t node, uint8_t ifr);
void j1850_close(void *ctx);
int j1850_send(void *ctx, const uint8_t *frame, size_t n);
int j1850_recv(void *ctx, uint8_t *frame, size_t max, uint32_t timeout_ms);
