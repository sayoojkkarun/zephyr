/*
 * Copyright (c) 2026 Aerlync Labs Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef APP_H_
#define APP_H_

#include <stdbool.h>
#include <stdint.h>

/* Reset cause read at boot, before the watchdog test clears it. */
uint32_t app_reset_cause(void);

/* True once any safety test has failed since boot. */
bool app_fault_latched(void);

/* Forget earlier safe state reboots. Call after a clean boot. */
void app_reset_streak_clear(void);

#endif /* APP_H_ */
