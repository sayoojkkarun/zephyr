/*
 * Copyright (c) 2026 Aerlync Labs Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/safety/safety_test.h>
#include <zephyr/sys/atomic.h>

#include "app.h"

LOG_MODULE_REGISTER(app_safe_state, LOG_LEVEL_INF);

#define STREAK_MAGIC 0x5EED5AFEU
#define CAUSE_MAGIC  0xCA05E5EDU

struct reset_streak {
	uint32_t magic;
	uint32_t count;
};

/*
 * After any reset that is not a watchdog reset, the watchdog test resets the
 * chip on purpose. This record carries the cause of the first reset across
 * the second one.
 */
struct saved_cause {
	uint32_t magic;
	uint32_t cause;
};

/* Survives a reboot, so a fault that comes back on every boot ends in a halt. */
static __noinit struct reset_streak streak;

static __noinit struct saved_cause saved_cause;

static atomic_t fault_flag;
static uint32_t reset_cause;
static bool after_wdog_test;

uint32_t app_reset_cause(void)
{
	return reset_cause;
}

bool app_reset_after_wdog_test(void)
{
	return after_wdog_test;
}

bool app_fault_latched(void)
{
	return atomic_get(&fault_flag) != 0;
}

void app_reset_streak_clear(void)
{
	streak.magic = 0U;
}

/* The watchdog test clears the reset cause, so read it first. */
static int capture_reset_cause(void)
{
	uint32_t cause;

	if (hwinfo_get_reset_cause(&cause) != 0) {
		cause = 0U;
	}

	reset_cause = cause;

	/* The watchdog test uses the same check to tell its second boot from its first. */
	if (((cause & RESET_WATCHDOG) != 0U) && (saved_cause.magic == CAUSE_MAGIC)) {
		reset_cause = saved_cause.cause;
		after_wdog_test = true;
	}

	saved_cause.magic = 0U;

	/* Any other reset makes the watchdog test reset the chip later in this boot. */
	if (IS_ENABLED(CONFIG_IEC60730B_TEST_WDOG) && ((cause & RESET_WATCHDOG) == 0U)) {
		saved_cause.cause = cause;
		saved_cause.magic = CAUSE_MAGIC;
	}

	return 0;
}

SYS_INIT(capture_reset_cause, PRE_KERNEL_2, 0);

/* Still running at APPLICATION, so the watchdog test did not reset the chip in this boot. */
static int drop_saved_cause(void)
{
	saved_cause.magic = 0U;

	return 0;
}

SYS_INIT(drop_saved_cause, APPLICATION, 0);

static void on_failure(const struct safety_test_context *ctx,
		       const struct safety_test_result_record *rec)
{
	static const struct gpio_dt_spec fault_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

	atomic_set(&fault_flag, 1);

	if (!safety_test_can_log(ctx->init_level)) {
		return;
	}

	LOG_ERR("%s failed with %d after %u us", ctx->test->name, rec->error_code,
		rec->duration_us);

	/* No driver is up before POST_KERNEL. */
	if ((ctx->init_level >= SAFETY_TEST_LEVEL_POST_KERNEL) && gpio_is_ready_dt(&fault_led)) {
		(void)gpio_pin_configure_dt(&fault_led, GPIO_OUTPUT_ACTIVE);
	}
}

SAFETY_TEST_FAILURE_HOOK_DEFINE(app_fault_hook, on_failure);

static enum safety_test_action configured_action(void)
{
	if (IS_ENABLED(CONFIG_APP_SAFE_STATE_ACTION_RESET)) {
		return SAFETY_TEST_ACTION_RESET;
	}

	if (IS_ENABLED(CONFIG_APP_SAFE_STATE_ACTION_HALT)) {
		return SAFETY_TEST_ACTION_HALT;
	}

	return SAFETY_TEST_ACTION_CONTINUE;
}

static const char *action_name(enum safety_test_action action)
{
	switch (action) {
	case SAFETY_TEST_ACTION_RESET:
		return "reboot";
	case SAFETY_TEST_ACTION_CONTINUE:
		return "continue";
	default:
		return "halt";
	}
}

enum safety_test_action safety_test_safe_state(const struct safety_test_context *ctx,
					       const struct safety_test_result_record *rec)
{
	enum safety_test_action action = configured_action();

	ARG_UNUSED(rec);

	if (action == SAFETY_TEST_ACTION_RESET) {
		if (streak.magic != STREAK_MAGIC) {
			streak.magic = STREAK_MAGIC;
			streak.count = 0U;
		}

		if (streak.count >= CONFIG_APP_SAFETY_MAX_RESETS) {
			action = SAFETY_TEST_ACTION_HALT;
		} else {
			streak.count++;
		}
	}

	if (safety_test_can_log(ctx->init_level)) {
		LOG_ERR("safe state after %s: %s", ctx->test->name, action_name(action));
	}

	return action;
}
