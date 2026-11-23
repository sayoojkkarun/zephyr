/*
 * Copyright (c) 2026 Aerlync Labs Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/safety/safety_test.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <iec60730b_safety_test.h>

#include "app.h"

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

#define RUNTIME_PRIORITY K_PRIO_PREEMPT(7)
#define DEBOUNCE_MS      200U

static atomic_t inject_pending;

static const char *result_name(enum safety_test_result result)
{
	switch (result) {
	case SAFETY_TEST_RESULT_PASS:
		return "PASS";
	case SAFETY_TEST_RESULT_FAIL:
		return "FAIL";
	case SAFETY_TEST_RESULT_SKIP:
		return "SKIP";
	default:
		return "NOT-RUN";
	}
}

static const char *level_name(enum safety_test_init_level level)
{
	static const char *const names[] = {
		[SAFETY_TEST_LEVEL_EARLY] = "EARLY",
		[SAFETY_TEST_LEVEL_PRE_KERNEL_1] = "PRE_KERNEL_1",
		[SAFETY_TEST_LEVEL_PRE_KERNEL_2] = "PRE_KERNEL_2",
		[SAFETY_TEST_LEVEL_POST_KERNEL] = "POST_KERNEL",
		[SAFETY_TEST_LEVEL_APPLICATION] = "APPLICATION",
	};

	return ((size_t)level < ARRAY_SIZE(names)) ? names[level] : "unknown";
}

static const char *category_name(enum safety_test_category cat)
{
	static const char *const names[] = {
		[SAFETY_TEST_CAT_CPU] = "CPU",
		[SAFETY_TEST_CAT_RAM] = "RAM",
		[SAFETY_TEST_CAT_FLASH] = "FLASH",
		[SAFETY_TEST_CAT_CLOCK] = "CLOCK",
		[SAFETY_TEST_CAT_STACK] = "STACK",
		[SAFETY_TEST_CAT_WATCHDOG] = "WATCHDOG",
		[SAFETY_TEST_CAT_GPIO] = "GPIO",
		[SAFETY_TEST_CAT_COMM] = "COMM",
		[SAFETY_TEST_CAT_ADC] = "ADC",
		[SAFETY_TEST_CAT_OTHER] = "OTHER",
	};

	BUILD_ASSERT(ARRAY_SIZE(names) == SAFETY_TEST_CAT_COUNT, "a category has no name");

	return ((size_t)cat < ARRAY_SIZE(names)) ? names[cat] : "unknown";
}

static const char *reset_cause_name(uint32_t cause)
{
	if ((cause & RESET_WATCHDOG) != 0U) {
		return "watchdog";
	}

	if ((cause & RESET_SOFTWARE) != 0U) {
		return "software";
	}

	if ((cause & RESET_PIN) != 0U) {
		return "reset pin";
	}

	if ((cause & RESET_POR) != 0U) {
		return "power on";
	}

	return "unknown";
}

static bool print_one(const struct safety_test *test, void *user_data)
{
	struct safety_test_result_record rec;

	ARG_UNUSED(user_data);

	if (safety_test_get_result(test, &rec) != 0) {
		return true;
	}

	printk("  %-18s %-9s %-13s %-8s %5d %9u us\n", test->name, category_name(test->category),
	       level_name(test->init_level), result_name(rec.result), rec.error_code,
	       rec.duration_us);

	return true;
}

static void report_boot(void)
{
	const struct gpio_dt_spec ok_led = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
	struct safety_test_summary summary;
	bool passed = false;
	int ret;

	printk("\nsafety_test IEC60730B demo (HAL_ZEPHYR)\n");
	printk("reset cause: %s%s\n", reset_cause_name(app_reset_cause()),
	       app_reset_after_wdog_test() ? " (then the watchdog test's reset)" : "");
	printk("boot results:\n");
	printk("  %-18s %-9s %-13s %-8s %5s %12s\n", "name", "category", "level", "result", "err",
	       "time");
	safety_test_foreach(print_one, NULL);

	ret = safety_test_get_summary(&summary);
	if (ret == 0) {
		printk("boot summary: %u total, %u passed, %u failed, %u skipped, %u not run\n",
		       summary.global.total, summary.global.passed, summary.global.failed,
		       summary.global.skipped, summary.global.not_run);
	}

	ret = safety_test_boot_passed(&passed);
	if (ret != 0) {
		printk("boot chain: error %d\n", ret);
		return;
	}

	printk("boot chain: %s\n", passed ? "PASS" : "FAIL");

	if (passed) {
		app_reset_streak_clear();

		if (gpio_is_ready_dt(&ok_led)) {
			(void)gpio_pin_configure_dt(&ok_led, GPIO_OUTPUT_ACTIVE);
		}
	}
}

static void inject_pressed(const struct device *port, struct gpio_callback *cb,
			   gpio_port_pins_t pins)
{
	static uint32_t last_ms;
	uint32_t now = k_uptime_get_32();

	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	if ((now - last_ms) < DEBOUNCE_MS) {
		return;
	}

	last_ms = now;
	atomic_set(&inject_pending, 1);
}

static int inject_button_init(void)
{
	const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios);
	static struct gpio_callback cb;
	int ret;

	if (!gpio_is_ready_dt(&button)) {
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&button, GPIO_INPUT);
	if (ret < 0) {
		return ret;
	}

	ret = gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE);
	if (ret < 0) {
		return ret;
	}

	gpio_init_callback(&cb, inject_pressed, BIT(button.pin));

	return gpio_add_callback_dt(&button, &cb);
}

/* Stands in for a stray write that lands just below the guarded stack. */
static void inject_stack_fault(void)
{
	volatile uint32_t *word =
		&iec60730b_safety_stack.guard_lo[IEC60730B_SAFETY_TEST_GUARD_WORDS - 1];

	printk("injecting fault: corrupting stack guard word at %p\n", (void *)word);
	*word = ~(uint32_t)CONFIG_IEC60730B_SAFETY_TEST_STACK_GUARD_PATTERN;
}

static void runtime_loop(void *p1, void *p2, void *p3)
{
	uint32_t cycle = 0U;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		struct safety_test_stats stats;
		int ret;

		if (atomic_cas(&inject_pending, 1, 0)) {
			inject_stack_fault();
		}

		cycle++;

		ret = safety_test_run_category(UINT32_MAX, &stats);
		if (ret != 0) {
			printk("cycle %u: sweep error %d\n", cycle, ret);
		} else {
			printk("cycle %u: %u visited, %u passed, %u failed, %u skipped%s\n", cycle,
			       stats.total, stats.passed, stats.failed, stats.skipped,
			       app_fault_latched() ? ", fault latched" : "");
		}

		k_msleep(CONFIG_APP_RUNTIME_PERIOD_MS);
	}
}

int main(void)
{
	static struct k_thread runtime_thread;
	int ret;

	report_boot();

	ret = inject_button_init();
	if (ret < 0) {
		LOG_WRN("fault injection button not available: %d", ret);
	}

	/* The stack test checks the guards around this thread's stack. */
	(void)k_thread_create(&runtime_thread, iec60730b_safety_stack.stack,
			      K_KERNEL_STACK_SIZEOF(iec60730b_safety_stack.stack), runtime_loop,
			      NULL, NULL, NULL, RUNTIME_PRIORITY, 0, K_NO_WAIT);

	return 0;
}
