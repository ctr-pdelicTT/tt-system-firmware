/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/misc/bh_fwtable.h>
#include <zephyr/sys/crc.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/ztest.h>
#include <tenstorrent/msgqueue.h>
#include <tenstorrent/smc_msg.h>
#include <tenstorrent/tt_smbus_regs.h>

#include "aiclk_ppm.h"
#include "asic_state.h"
#include "chip_info.h"
#include "cm2dm_msg.h"
#include "dvfs.h"
#include "galaxy_power.h"
#include "noc2axi.h"
#include "reg_mock.h"
#include "telemetry.h"
#include "telemetry_internal.h"
#include "tensix_state_msg.h"
#include "throttler.h"

#define ASIC_ADDR 0x0a
#define PERIOD CONFIG_TT_GALAXY_POWER_NOP_PWM_PERIOD_MS

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static float test_vcore_power;
static uint32_t programmed_mhz;
static int pll_error;
static unsigned int pll_attempts;
static unsigned int writes_at_pll;

void __wrap_ReadTelemetryInternal(int64_t max_staleness, TelemetryInternalData *data)
{
	ARG_UNUSED(max_staleness);
	*data = (TelemetryInternalData){.vcore_power = test_vcore_power};
}

/* Use the Galaxy command path with the existing native_sim flash fixture. */
uint32_t __wrap_tt_bh_fwtable_get_board_type(const struct device *dev)
{
	ARG_UNUSED(dev);
	return BOARDTYPE_UBB;
}

int ProgramAiclk(uint32_t freq)
{
	pll_attempts++;
	writes_at_pll = WriteReg_fake.call_count;
	if (pll_error == 0) {
		programmed_mhz = freq;
	}
	return pll_error;
}

static void assert_register(const uint8_t expected[5])
{
	uint8_t cmd = CMFW_SMBUS_BMC_POWER_LIMIT_WRITE;
	uint8_t response[5];

	zassert_ok(i2c_write_read(i2c, ASIC_ADDR, &cmd, sizeof(cmd), response, sizeof(response)));
	zassert_mem_equal(response, expected, sizeof(response));
}

static void apply_power_limits(void)
{
	CalculateTargAiclk();
	DecreaseAiclk();
	IncreaseAiclk();
}

static void assert_broadcast(uint32_t counter)
{
	zassert_true(WriteReg_fake.call_count > 0);
	zassert_equal(WriteReg_fake.arg0_val, (uintptr_t)GetTlbWindowAddr(0, 1, 0x10));
	zassert_equal(WriteReg_fake.arg1_val, counter);
}

static void send_request(union request *request)
{
	struct response response;

	zassert_ok(msgqueue_request_push(0, request));
	process_message_queues();
	zassert_ok(msgqueue_response_pop(0, &response));
	zassert_equal(response.data[0], 0);
}

ZTEST(galaxy_power, test_full_virtual_span)
{
	struct galaxy_power_limits prev = galaxy_power_map(INT32_MAX, 800, 1350);

	zassert_equal(prev.aiclk_mhz, 1350);
	zassert_equal(prev.duty_bp, 0);
	for (int32_t khz = 1349999; khz >= 600000; khz--) {
		struct galaxy_power_limits cur = galaxy_power_map(khz, 800, 1350);

		zassert_true(cur.aiclk_mhz >= 800 && cur.aiclk_mhz < 1350);
		zassert_true(cur.duty_bp > 0 && cur.duty_bp <= 10000);
		zassert_true(cur.aiclk_mhz <= prev.aiclk_mhz && cur.duty_bp >= prev.duty_bp);
		prev = cur;
	}
	zassert_equal(galaxy_power_map(INT32_MIN, 800, 1350).duty_bp, 10000);
	zassert_equal(galaxy_power_map(900000, 900, 900).aiclk_mhz, 900);
}

ZTEST(galaxy_power, test_frequent_pwm_updates)
{
	struct galaxy_nop_pwm pwm = {.period_start_ms = -1};
	struct galaxy_power_limits limits = {0};

	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 0, true));
	for (int ms = 1; ms <= 60; ms++) {
		limits.duty_bp = ms <= 20 ? ms : 100 * ms;
		bool on = galaxy_nop_pwm_update(&pwm, &limits, ms, true);
		int slots = ms < 20 ? 0 : ms < 40 ? 1 : ms < 60 ? 8 : 12;

		zassert_equal(pwm.on_ms, slots);
		zassert_equal(on, ms % PERIOD < slots);
	}
	limits.duty_bp = 1;
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 80, true));
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 81, true));
	limits.duty_bp = 220;
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 100, true));
	zassert_equal(pwm.on_ms, 1);
}

ZTEST(galaxy_power, test_mapping_and_pwm_schedule)
{
	static const struct {
		int32_t mhz;
		uint32_t cap;
		uint16_t bp;
	} points[] = {
		{1350, 1350, 0}, {1275, 1295, 1000}, {1200, 1240, 2000},
		{1050, 1130, 4000}, {975, 1075, 5000}, {900, 1020, 6000},
		{800, 947, 7333}, {750, 910, 8000}, {700, 873, 8667}, {600, 800, 10000},
	};

	for (size_t i = 0; i < ARRAY_SIZE(points); i++) {
		struct galaxy_power_limits mapped = galaxy_power_map(points[i].mhz * 1000, 800, 1350);

		zassert_equal(mapped.aiclk_mhz, points[i].cap);
		zassert_equal(mapped.duty_bp, points[i].bp);
	}
	zassert_equal(PERIOD, 20);
	struct galaxy_nop_pwm pwm = {.period_start_ms = -1};
	struct galaxy_power_limits limits = {.duty_bp = 2500};

	for (int64_t ms = 0; ms < PERIOD; ms++) {
		zassert_equal(galaxy_nop_pwm_update(&pwm, &limits, ms, true), ms < 5);
	}

	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 20, true));
	limits.duty_bp = 5250; /* 10.5 slots rounds up to 11 ms. */
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 23, true));
	zassert_equal(pwm.on_ms, 5);
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 26, true));
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 43, true));
	zassert_equal(pwm.on_ms, 11);
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 51, true));

	/* Several periods and edges elapsed. Phase remains anchored at uptime zero. */
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 159, true));
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 160, true));
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 171, true));
	zassert_equal(pwm.period_start_ms, 160);
	limits.duty_bp = 7500;
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 192, true));
	zassert_equal(pwm.on_ms, 15); /* First pass after a skipped boundary. */
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 200, true));
	zassert_equal(pwm.on_ms, 15);
	limits.duty_bp = 0;
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 201, true));
	limits.duty_bp = 10000;
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 203, true));
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 204, false));

	limits = (struct galaxy_power_limits){.duty_bp = 6100, .failsafe = true};
	zassert_true(galaxy_nop_pwm_update(&pwm, &limits, 212, true));
	zassert_equal(pwm.on_ms, 13);
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 213, true));
}

#ifndef CONFIG_TT_GALAXY_POWER_FIXED_NOP_TEST
static void test_protection_arbitration(uint32_t fmin)
{
	zassert_ok(ThrottlerSetKernelThrottlerStopFreq(fmin));
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(1));
	test_vcore_power = 1000;

	SetGalaxyKernelThrottle(false);
	unsigned int writes = WriteReg_fake.call_count;
	BeginKernelThrottleDvfs();
	CalculateThrottlers();
	zassert_true(GetKernelThrottleStatus().effective_nops);
	zassert_equal(WriteReg_fake.call_count, writes + 1); /* Protection ON is immediate. */
	EndKernelThrottleDvfs();

	writes = WriteReg_fake.call_count;
	SetGalaxyKernelThrottle(true);
	SetGalaxyKernelThrottle(false);
	zassert_equal(WriteReg_fake.call_count, writes);
	zassert_true(GetKernelThrottleStatus().protection_nops);

	/* Release at the same DVFS pass that starts a Galaxy ON phase. */
	test_vcore_power = 0;
	BeginKernelThrottleDvfs();
	CalculateThrottlers();
	SetGalaxyKernelThrottle(true);
	EndKernelThrottleDvfs();
	zassert_false(GetKernelThrottleStatus().protection_nops);
	zassert_true(GetKernelThrottleStatus().effective_nops);
	zassert_equal(WriteReg_fake.call_count, writes);

	/* The next local trigger happens during Galaxy ON and owns the state after Galaxy OFF. */
	test_vcore_power = 1000;
	CalculateThrottlers();
	SetGalaxyKernelThrottle(false);
	zassert_true(GetKernelThrottleStatus().protection_nops);
	zassert_equal(WriteReg_fake.call_count, writes);

	/* When Galaxy holds Fmin, the original higher release threshold still prevents release. */
	zassert_ok(ThrottlerSetKernelThrottlerStopFreq(fmin + 50));
	test_vcore_power = 0;
	CalculateThrottlers();
	zassert_true(GetKernelThrottleStatus().protection_nops);
	zassert_ok(ThrottlerSetKernelThrottlerStopFreq(fmin));
	CalculateThrottlers();
	zassert_false(GetKernelThrottleStatus().effective_nops);
	zassert_equal(WriteReg_fake.call_count, writes + 1);
}

static void test_lifecycle(void)
{
	test_vcore_power = 1000;
	CalculateThrottlers();
	uint32_t counter = WriteReg_fake.arg1_val;
	unsigned int writes = WriteReg_fake.call_count;

	zassert_true(GetKernelThrottleStatus().protection_nops);
	BeginKernelThrottleReset();
	BeginKernelThrottleReset();
	SetGalaxyKernelThrottle(true);
	zassert_false(GetKernelThrottleStatus().available);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	EndKernelThrottleReset();
	zassert_equal(WriteReg_fake.call_count, writes);
	EndKernelThrottleReset();
	zassert_equal(WriteReg_fake.call_count, writes + 1);
	assert_broadcast(counter);

	struct tensix_state_msg msg = {.enable = false};

	zassert_ok(zbus_chan_pub(&tensix_state_chan, &msg, K_NO_WAIT));
	BeginKernelThrottleReset();
	EndKernelThrottleReset();
	zassert_false(GetKernelThrottleStatus().available);
	zassert_equal(WriteReg_fake.call_count, writes + 1);
	msg.enable = true;
	zassert_ok(zbus_chan_pub(&tensix_state_chan, &msg, K_NO_WAIT));
	zassert_true(GetKernelThrottleStatus().available);
	zassert_true(GetKernelThrottleStatus().protection_nops);
	zassert_equal(WriteReg_fake.call_count, writes + 2);
	assert_broadcast(counter);
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(0));
	test_vcore_power = 0;
}

/* Continue the same dynamic session with no override or timeout recovery. */
static void check_integral_retention(int32_t min_command, int32_t max_command)
{
	const int32_t ki = CONFIG_TT_GALAXY_POWER_KI;
	const int32_t floor_i = min_command - max_command;
	const int32_t saturated_i = floor_i + 15 * CONFIG_TT_GALAXY_POWER_KP;
	const int delays[] = {37, 100, 243, 1000};
	int32_t integral = galaxy_power_get_status().integral_khz;

	zassert_true(integral < 0);
	zassert_false(galaxy_power_get_limits().recovering);
	for (size_t i = 0; i < ARRAY_SIZE(delays); i++) {
		k_sleep(K_MSEC(delays[i]));
		galaxy_power_receive(190, 190);
		zassert_equal(galaxy_power_get_status().integral_khz, integral);
		zassert_equal(galaxy_power_get_status().pi_khz, max_command + integral);
	}

	/* Check the exact elapsed-time step and both directions of integration. */
	for (size_t i = 0; i < ARRAY_SIZE(delays); i++) {
		int64_t start = k_uptime_get();
		int32_t error = i % 2 ? 5 : -15;

		k_sleep(K_MSEC(delays[i]));
		galaxy_power_receive(190, 190 - error);
		integral += (int64_t)ki * error * (k_uptime_get() - start) / MSEC_PER_SEC;
		zassert_equal(galaxy_power_get_status().integral_khz, integral);
	}

	/* A constant error reaches the output rail. P already supplies part of the drop. */
	zassert_true(integral > saturated_i);
	for (int i = 0; i < 80; i++) {
		k_sleep(K_MSEC(1000));
		galaxy_power_receive(190, 205);
		struct galaxy_power_status status = galaxy_power_get_status();

		if (integral > saturated_i) {
			zassert_true(status.integral_khz < integral);
		}
		integral = status.integral_khz;
		zassert_between_inclusive(integral, saturated_i, 0);
		zassert_false(status.limits.failsafe);
	}
	zassert_equal(integral, saturated_i);
	zassert_equal(galaxy_power_get_status().pi_khz, min_command);
	zassert_equal(galaxy_power_get_limits().duty_bp, GALAXY_NOP_FULL_DUTY);

	/* The unscaled Ki * error * dt product exceeds 32 bits. */
	for (int i = 0; i < 8; i++) {
		k_sleep(K_MSEC(CONFIG_TT_GALAXY_POWER_TIMEOUT_MS - 10));
		galaxy_power_receive(0, UINT16_MAX);
		zassert_equal(galaxy_power_get_status().integral_khz, saturated_i);
		zassert_equal(galaxy_power_get_status().command_khz, min_command);
		zassert_between_inclusive(galaxy_power_get_status().integral_khz, floor_i, 0);
	}
	k_sleep(K_MSEC(100));
	galaxy_power_receive(190, 185);
	zassert_true(galaxy_power_get_status().integral_khz > saturated_i);
	zassert_true(galaxy_power_get_status().command_khz > min_command);
}

ZTEST(galaxy_power, test_bmc_dvfs_and_recovery)
{
	uint8_t sample[] = {CMFW_SMBUS_BMC_POWER_LIMIT_WRITE, 4, 187, 0, 93, 0};
	uint8_t partial[] = {CMFW_SMBUS_BMC_POWER_LIMIT_WRITE, 4, 0x99, 0, 100};
	uint8_t board_power[] = {CMFW_SMBUS_POWER_INSTANT, 0x34, 0x12, 0};
	uint8_t pec_bytes[] = {ASIC_ADDR << 1, CMFW_SMBUS_POWER_INSTANT, 0x34, 0x12};
	uint32_t fmin = GetAiclkFmin();
	uint32_t fmax = GetAiclkFmax();

	InitThrottlers();
	EnableArbMin(aiclk_arb_min_busy, true);
	SetAiclkArbMin(aiclk_arb_min_busy, fmax);
	apply_power_limits();
	zassert_equal(programmed_mhz, fmax);
	zassert_true(bh_chip_info_is_ubb());
	assert_register((uint8_t[]){4, 0, 0, 0, 0});
	zassert_equal(galaxy_power_get_limits().aiclk_mhz, UINT32_MAX);
	assert_broadcast(0);

	zassert_ok(i2c_write(i2c, sample, sizeof(sample), ASIC_ADDR));
	assert_register(sample + 1);
	uint32_t span = (fmax - fmin + CONFIG_TT_GALAXY_POWER_NOP_RANGE_MHZ) * 1000;
	uint64_t deficit = 94 * CONFIG_TT_GALAXY_POWER_KP;

	/* The first packet only contributes P. The second integrates the actual interval. */
	int64_t first_ms = k_uptime_get();

	zassert_equal(galaxy_power_get_status().integral_khz, 0);
	zassert_equal(galaxy_power_get_status().pi_khz, fmax * 1000 - deficit);
	uint32_t ceiling = fmax - (deficit * (fmax - fmin) + span / 2) / span;

	zassert_equal(galaxy_power_get_limits().aiclk_mhz, ceiling);
	zassert_equal(galaxy_power_get_limits().duty_bp, (deficit * 10000 + span / 2) / span);
	pll_error = -EBUSY;
	apply_power_limits();
	zassert_equal(GetAiclkTarg(), ceiling);
	k_sleep(K_TIMEOUT_ABS_MS((k_uptime_get() / PERIOD + 1) * PERIOD));
	apply_power_limits();
	zassert_equal(programmed_mhz, fmax);
	zassert_false(galaxy_power_get_status().actuator.floor_programmed);
	zassert_true(GetKernelThrottleStatus().galaxy_nops);
	k_sleep(K_MSEC(100));
	galaxy_power_receive(93, 187);
	int64_t expected_i = -(int64_t)94 * CONFIG_TT_GALAXY_POWER_KI *
			     (k_uptime_get() - first_ms) / MSEC_PER_SEC;

	zassert_true(expected_i < 0);
	zassert_equal(galaxy_power_get_status().integral_khz, expected_i);
	ceiling = galaxy_power_get_limits().aiclk_mhz;
	pll_error = 0;

	/* A lower original cap blocks upward I, but accepts tighter demand. */
	uint32_t thermal_cap = (fmin + ceiling) / 2U;
	SetAiclkArbMax(aiclk_arb_max_thm, thermal_cap);
	apply_power_limits();
	zassert_equal(GetAiclkTarg(), thermal_cap);
	zassert_true(galaxy_power_get_status().actuator.frequency_override);
	k_sleep(K_TIMEOUT_ABS_MS((k_uptime_get() / PERIOD + 1) * PERIOD));
	apply_power_limits();
	zassert_true(GetKernelThrottleStatus().galaxy_nops);
	zassert_false(galaxy_power_get_status().actuator.floor_programmed);
	int32_t integral = galaxy_power_get_status().integral_khz;
	int32_t command = galaxy_power_get_status().command_khz;

	k_sleep(K_MSEC(100));
	galaxy_power_receive(150, 100);
	zassert_equal(galaxy_power_get_status().integral_khz, integral);
	zassert_equal(galaxy_power_get_status().command_khz, command);
	k_sleep(K_MSEC(100));
	galaxy_power_receive(100, 140);
	zassert_true(galaxy_power_get_status().integral_khz < integral);

	SetAiclkArbMax(aiclk_arb_max_thm, fmax);
	apply_power_limits();
	zassert_false(galaxy_power_get_status().actuator.frequency_override);
	command = galaxy_power_get_status().command_khz;
	int64_t before = k_uptime_get();

	k_sleep(K_MSEC(100));
	galaxy_power_receive(UINT16_MAX, 0);
	int32_t max_release = (k_uptime_get() - before) *
			      CONFIG_TT_GALAXY_POWER_RELEASE_RATE_MHZ_PER_SEC;

	zassert_between_inclusive(galaxy_power_get_status().command_khz, command,
				  command + max_release);

	/* Legacy board telemetry and malformed Galaxy packets cannot refresh the sample. */
	board_power[3] = crc8(pec_bytes, sizeof(pec_bytes), 0x07, 0, false);
	zassert_ok(i2c_write(i2c, board_power, sizeof(board_power), ASIC_ADDR));
	zassert_equal(GetInputPower(), 0x1234 + bh_chip_info_additional_board_power());
	zassert_false(galaxy_power_get_limits().failsafe);
	k_sleep(K_MSEC(CONFIG_TT_GALAXY_POWER_TIMEOUT_MS / 2));
	zassert_ok(i2c_write(i2c, partial, sizeof(partial), ASIC_ADDR));
	assert_register(sample + 1);
	k_sleep(K_MSEC(CONFIG_TT_GALAXY_POWER_TIMEOUT_MS / 2 + 1));
	zassert_true(galaxy_power_get_limits().failsafe);
	zassert_equal(galaxy_power_get_limits().aiclk_mhz, fmin);
	zassert_equal(galaxy_power_get_limits().duty_bp,
		      CONFIG_TT_GALAXY_POWER_FAILSAFE_NOP_DUTY * 100);

	/* Timeout duty is independent of a failed PLL decrease. */
	pll_error = -EBUSY;
	unsigned int attempts = pll_attempts;
	apply_power_limits();
	zassert_equal(pll_attempts, attempts + 1);
	zassert_true(programmed_mhz > fmin);
	zassert_false(galaxy_power_get_status().actuator.floor_programmed);
	zassert_equal(galaxy_power_get_status().pwm_on_ms, 12);
	pll_error = 0;
	apply_power_limits();
	zassert_equal(programmed_mhz, fmin);
	zassert_equal(galaxy_power_get_status().pwm_on_ms, 12);
	integral = galaxy_power_get_status().integral_khz;
	bool seen_on = false;
	bool seen_off = false;

	for (int i = 0; i < 2 * PERIOD; i++) {
		apply_power_limits();
		seen_on |= GetKernelThrottleStatus().galaxy_nops;
		seen_off |= !GetKernelThrottleStatus().galaxy_nops;
		k_sleep(K_MSEC(1));
	}
	zassert_true(seen_on && seen_off);
	zassert_true(galaxy_power_get_limits().failsafe);
	zassert_equal(galaxy_power_get_status().integral_khz, integral);

	/* Low-power feedback cannot immediately remove fail-safe duty or raise AICLK. */
	command = galaxy_power_get_status().command_khz;
	galaxy_power_receive(200, 100);
	zassert_false(galaxy_power_get_limits().failsafe);
	zassert_true(galaxy_power_get_limits().recovering);
	zassert_equal(galaxy_power_get_status().command_khz, command);
	zassert_equal(galaxy_power_get_limits().aiclk_mhz, fmin);

	/* Protection takes over a partial duty. Positive error must not unwind the request. */
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(1));
	test_vcore_power = 1000;
	CalculateThrottlers();
	apply_power_limits();
	zassert_true(galaxy_power_get_status().actuator.protection_nops);
	integral = galaxy_power_get_status().integral_khz;
	k_sleep(K_MSEC(100));
	galaxy_power_receive(200, 100);
	zassert_equal(galaxy_power_get_status().integral_khz, integral);
	zassert_equal(galaxy_power_get_status().command_khz, command);
	k_sleep(K_MSEC(100));
	galaxy_power_receive(100, 101);
	zassert_true(galaxy_power_get_status().integral_khz < integral);
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(0));
	test_vcore_power = 0;
	apply_power_limits();
	zassert_true(galaxy_power_get_limits().recovering);
	zassert_false(galaxy_power_get_status().actuator.protection_nops);

	/* Saturation is tighter immediately, even while recovering. */
	galaxy_power_receive(0, UINT16_MAX);
	int32_t min_command = ((int32_t)fmin - CONFIG_TT_GALAXY_POWER_NOP_RANGE_MHZ) * 1000;

	zassert_equal(galaxy_power_get_status().command_khz, min_command);
	zassert_between_inclusive(galaxy_power_get_status().integral_khz,
				  min_command - (int32_t)fmax * 1000, 0);
	apply_power_limits();
	zassert_true(GetKernelThrottleStatus().galaxy_nops);
	unsigned int writes = WriteReg_fake.call_count;
	apply_power_limits();
	apply_power_limits();
	zassert_equal(WriteReg_fake.call_count, writes); /* full duty stays ON */

	/* Runtime host fmin still loses to the conservative ceiling, with a status bit. */
	union request request = {.characterisation_msg = {
		.command_code = TT_SMC_MSG_CHARACTERISATION,
		.submsg_ID = TT_SUB_MSG_SET_HOST_REQUESTED_FMIN,
		.submsg_data.fmin_value.value = fmin + 100,
	}};
	send_request(&request);
	apply_power_limits();
	zassert_equal(GetAiclkTarg(), fmin);
	zassert_true(galaxy_power_get_status().actuator.host_floor_conflict);
	request.characterisation_msg.submsg_data.fmin_value.value = 1;
	send_request(&request);

	/* Force and sweep retain the cap but suspend NOP PWM. */
	dvfs_enabled = true;
	zassert_ok(ForceAiclk(fmin + 100));
	zassert_equal(GetAiclkTarg(), fmin);
	zassert_true(galaxy_power_get_status().actuator.special_mode);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	integral = galaxy_power_get_status().integral_khz;
	k_sleep(K_MSEC(100));
	galaxy_power_receive(0, UINT16_MAX);
	zassert_true(galaxy_power_get_status().integral_khz >= integral);
	zassert_ok(ForceAiclk(0));
	request = (union request){.aisweep = {
		.command_code = TT_SMC_MSG_AISWEEP_START,
		.sweep_low = fmin,
		.sweep_high = fmax,
	}};
	send_request(&request);
	apply_power_limits();
	zassert_true(galaxy_power_get_status().actuator.special_mode);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	request.command_code = TT_SMC_MSG_AISWEEP_STOP;
	send_request(&request);
	SetAiclkResetSafe(true);
	zassert_equal(GetAiclkTarg(), MIN(fmin, AICLK_RESET_SAFE_FREQ));
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	SetAiclkResetSafe(false);
	zassert_equal(GetAiclkTarg(), fmin);
	zassert_true(GetKernelThrottleStatus().galaxy_nops);

	set_asic_state(A3State);
	apply_power_limits();
	zassert_true(galaxy_power_get_status().actuator.special_mode);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	set_asic_state(A0State);
	apply_power_limits();
	zassert_true(GetKernelThrottleStatus().galaxy_nops);

	test_protection_arbitration(fmin);
	test_lifecycle();

	/* Stronger last demand survives timeout. Original protection survives too. */
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(1));
	test_vcore_power = 1000;
	CalculateThrottlers();
	k_sleep(K_MSEC(CONFIG_TT_GALAXY_POWER_TIMEOUT_MS + 1));
	zassert_true(galaxy_power_get_limits().failsafe);
	zassert_equal(galaxy_power_get_limits().duty_bp, 10000);
	apply_power_limits();
	zassert_true(GetKernelThrottleStatus().protection_nops);
	galaxy_power_receive(0, UINT16_MAX);
	zassert_equal(galaxy_power_get_status().command_khz, min_command);
	zassert_false(galaxy_power_get_limits().failsafe);
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(0));

	/* Recovery releases the two restrictions together. */
	for (int i = 0; i < 25; i++) {
		k_sleep(K_MSEC(100));
		galaxy_power_receive(UINT16_MAX, 0);
		if (galaxy_power_get_limits().aiclk_mhz > fmin) {
			break;
		}
		apply_power_limits();
	}
	zassert_true(galaxy_power_get_limits().aiclk_mhz > fmin);
	pll_error = -EBUSY;
	apply_power_limits();
	zassert_true(galaxy_power_get_limits().duty_bp > 0);
	zassert_equal(programmed_mhz, fmin);
	pll_error = 0;
	apply_power_limits();
	zassert_true(programmed_mhz > fmin);
	zassert_true(galaxy_power_get_status().pwm_on_ms > 0);

	uint32_t samples = DIV_ROUND_UP(span, 100U * CONFIG_TT_GALAXY_POWER_RELEASE_RATE_MHZ_PER_SEC);

	for (uint32_t i = 0; i < samples && programmed_mhz < fmax; i++) {
		k_sleep(K_MSEC(100));
		galaxy_power_receive(UINT16_MAX, 0);
		apply_power_limits();
	}
	zassert_equal(programmed_mhz, fmax);
	zassert_false(galaxy_power_get_limits().recovering);
	zassert_equal(galaxy_power_get_limits().duty_bp, 0);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);

	/* Saturated positive P cannot unwind I under the existing anti-windup rule.
	 * Use moderate positive feedback to recover I before the midpoint test.
	 */
	zassert_equal(galaxy_power_get_status().integral_khz, -(int32_t)span);
	for (int i = 0; i < 20 && galaxy_power_get_status().integral_khz < -(int32_t)span / 3; i++) {
		int32_t previous = galaxy_power_get_status().integral_khz;

		k_sleep(K_MSEC(1000));
		galaxy_power_receive(150, 100);
		zassert_true(galaxy_power_get_status().integral_khz > previous);
	}

	/* Same tick: account for the retained integral, with no new I step. */
	int32_t midpoint = fmax * 1000 - span / 2;
	int32_t base = (int32_t)fmax * 1000 + galaxy_power_get_status().integral_khz;
	int32_t error_w = DIV_ROUND_CLOSEST(midpoint - base, CONFIG_TT_GALAXY_POWER_KP);

	galaxy_power_receive(MAX(error_w, 0), MAX(-error_w, 0));
	zassert_false(galaxy_power_get_limits().failsafe);
	zassert_between_inclusive(galaxy_power_get_limits().duty_bp, 4900, 5100);
	apply_power_limits();
	zassert_between_inclusive(programmed_mhz, (fmin + fmax) / 2 - 2, (fmin + fmax) / 2 + 2);
	int64_t boundary = (k_uptime_get() / PERIOD + 1) * PERIOD;

	for (int ms = 0; ms < PERIOD; ms++) {
		k_sleep(K_TIMEOUT_ABS_MS(boundary + ms));
		apply_power_limits();
		zassert_equal(GetKernelThrottleStatus().galaxy_nops, ms < PERIOD / 2);
	}
	galaxy_power_receive(200, 100);
	apply_power_limits();
	zassert_true(galaxy_power_get_limits().duty_bp < 4900);
	galaxy_power_receive(UINT16_MAX, 0);
	apply_power_limits();
	zassert_equal(galaxy_power_get_limits().duty_bp, 0);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	zassert_true(programmed_mhz > fmin);

	/* Integrate below virtual Fmin with the PLL deliberately held at Fmax. */
	integral = galaxy_power_get_status().integral_khz;
	base = (int32_t)fmax * 1000 + integral;
	int32_t below_floor = (int32_t)fmin * 1000 - CONFIG_TT_GALAXY_POWER_NOP_RANGE_MHZ * 500;
	int32_t excess_w = DIV_ROUND_CLOSEST(base - below_floor, CONFIG_TT_GALAXY_POWER_KP);

	zassert_true(excess_w > 0);
	pll_error = -EBUSY;
	galaxy_power_receive(0, excess_w);
	apply_power_limits();
	zassert_equal(programmed_mhz, fmax);
	zassert_false(galaxy_power_get_status().actuator.floor_programmed);
	zassert_true(galaxy_power_get_status().command_khz < (int32_t)fmin * 1000);
	uint16_t prior_duty = galaxy_power_get_limits().duty_bp;

	k_sleep(K_MSEC(100));
	galaxy_power_receive(0, excess_w);
	zassert_true(galaxy_power_get_status().integral_khz < integral);
	zassert_true(galaxy_power_get_limits().duty_bp > prior_duty);
	pll_error = 0;
	check_integral_retention(min_command, (int32_t)fmax * 1000);
}

#else

#define FIXED_DUTY_BP (CONFIG_TT_GALAXY_POWER_FIXED_NOP_TEST_DUTY * 100U)
#define FIXED_ON_MS DIV_ROUND_CLOSEST(FIXED_DUTY_BP * PERIOD, GALAXY_NOP_FULL_DUTY)

static void wait_for_phase(uint8_t phase)
{
	int64_t now = k_uptime_get();

	k_sleep(K_TIMEOUT_ABS_MS(now - now % PERIOD + PERIOD + phase));
	zassert_equal(k_uptime_get() % PERIOD, phase);
}

static void assert_fixed_status(uint32_t target, bool have_sample)
{
	struct galaxy_power_status status = galaxy_power_get_status();

	zassert_equal(GetAiclkTarg(), target);
	zassert_equal(status.actuator.original_mhz, target);
	zassert_equal(status.limits.aiclk_mhz, UINT32_MAX);
	zassert_equal(status.limits.duty_bp, FIXED_DUTY_BP);
	zassert_equal(status.pwm_on_ms, FIXED_ON_MS);
	zassert_equal(status.have_sample, have_sample);
	zassert_false(status.limits.failsafe);
	zassert_false(status.limits.recovering);
	zassert_false(status.actuator.frequency_override);
	zassert_false(status.actuator.host_floor_conflict);
	zassert_true(status.actuator.pwm_available);
	zassert_equal(status.pi_khz, 0);
	zassert_equal(status.command_khz, 0);
	zassert_equal(status.integral_khz, 0);
}

ZTEST(galaxy_power, test_fixed_nop_validation)
{
	const uint32_t fmin = GetAiclkFmin();
	const uint32_t fmax = GetAiclkFmax();
	const uint32_t limited = fmin + (fmax - fmin) / 2;
	const bool starts_on = FIXED_ON_MS != 0;
	uint8_t sample[] = {CMFW_SMBUS_BMC_POWER_LIMIT_WRITE, 4, 0xff, 0xff, 0, 0};

	zassert_equal(PERIOD, 20);
	InitThrottlers();
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(0));
	EnableArbMin(aiclk_arb_min_busy, true);
	SetAiclkArbMin(aiclk_arb_min_busy, fmax);
	assert_register((uint8_t[]){4, 0, 0, 0, 0});

	/* Evaluate every slot across two periods before receiving any packet. */
	wait_for_phase(0);
	int64_t start = k_uptime_get();

	for (int ms = 0; ms < 2 * PERIOD; ms++) {
		apply_power_limits();
		zassert_equal(GetKernelThrottleStatus().galaxy_nops, ms % PERIOD < FIXED_ON_MS);
		k_sleep(K_TIMEOUT_ABS_MS(start + ms + 1));
	}
	assert_fixed_status(fmax, false);
	zassert_equal(GetNOPOnAccumulatedTime(), 2 * FIXED_ON_MS);
	zassert_equal(GetStartNOPCount(), FIXED_ON_MS == 0 ? 0 : (FIXED_ON_MS == PERIOD ? 1 : 2));
	zassert_equal(programmed_mhz, fmax);
	zassert_false(galaxy_power_get_status().actuator.floor_programmed);

	/* Exercise the runtime telemetry encoder at a known phase. */
	apply_power_limits();
	zassert_ok(init_telemetry());
	zassert_equal(GetTelemetryTag(TAG_GALAXY_PI_KHZ), 0);
	zassert_equal(GetTelemetryTag(TAG_GALAXY_COMMAND_KHZ), 0);
	zassert_equal(GetTelemetryTag(TAG_GALAXY_AICLK), fmax << 16);
	zassert_equal(GetTelemetryTag(TAG_GALAXY_PWM),
		      FIXED_DUTY_BP | (FIXED_ON_MS << 16) | (PERIOD << 24));
	zassert_equal(GetTelemetryTag(TAG_GALAXY_POWER_STATE),
		      BIT(GALAXY_POWER_STATE_FIXED_NOP_TEST_BIT) | BIT(7) |
		      (starts_on ? BIT(5) | BIT(6) : 0));

	/* Change clock down and up in the same ON slot, with no NOP edge at either PLL call. */
	unsigned int writes = WriteReg_fake.call_count;
	unsigned int attempts = pll_attempts;

	SetAiclkArbMin(aiclk_arb_min_busy, fmin);
	apply_power_limits();
	zassert_equal(programmed_mhz, fmin);
	zassert_true(galaxy_power_get_status().actuator.floor_programmed);
	zassert_equal(writes_at_pll, writes);
	zassert_equal(WriteReg_fake.call_count, writes);
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	SetAiclkArbMin(aiclk_arb_min_busy, fmax);
	apply_power_limits();
	zassert_equal(programmed_mhz, fmax);
	zassert_equal(pll_attempts, attempts + 2);
	zassert_equal(writes_at_pll, writes);
	zassert_equal(WriteReg_fake.call_count, writes);
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	/* Keep an original arbiter active while sending an extreme sample and letting it expire. */
	EnableArbMax(aiclk_arb_max_fmax, true);
	SetAiclkArbMax(aiclk_arb_max_fmax, limited);
	zassert_ok(i2c_write(i2c, sample, sizeof(sample), ASIC_ADDR));
	assert_register(sample + 1);
	apply_power_limits();
	assert_fixed_status(limited, true);
	k_sleep(K_MSEC(CONFIG_TT_GALAXY_POWER_TIMEOUT_MS + 1));
	apply_power_limits();
	assert_fixed_status(limited, true);
	zassert_equal(programmed_mhz, limited);
	zassert_ok(init_telemetry());
	zassert_equal(GetTelemetryTag(TAG_GALAXY_AICLK), limited << 16);
	zassert_equal(GetTelemetryTag(TAG_GALAXY_POWER_STATE) & (BIT(0) | BIT(1) | BIT(2) | BIT(3)),
		      BIT(0));

	sample[2] = 0;
	sample[3] = 0;
	sample[4] = 0xff;
	sample[5] = 0xff;
	zassert_ok(i2c_write(i2c, sample, sizeof(sample), ASIC_ADDR));
	assert_register(sample + 1);
	apply_power_limits();
	assert_fixed_status(limited, true);

	/* Both nested NoC/reset guards block writes and resume at the current PWM phase. */
	wait_for_phase(0);
	apply_power_limits();
	BeginKernelThrottleReset();
	BeginKernelThrottleReset();
	writes = WriteReg_fake.call_count;
	apply_power_limits();
	zassert_false(GetKernelThrottleStatus().available);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	zassert_equal(galaxy_power_get_status().pwm_on_ms, 0);
	EndKernelThrottleReset();
	zassert_equal(WriteReg_fake.call_count, writes);
	EndKernelThrottleReset();
	zassert_equal(WriteReg_fake.call_count, writes + 1);
	assert_broadcast(2 * GetStartNOPCount());
	apply_power_limits();
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	/* Model the guarded clock-gate notification and hardware-state update. */
	struct tensix_state_msg msg = {.enable = false};

	BeginKernelThrottleReset();
	zassert_ok(zbus_chan_pub(&tensix_state_chan, &msg, K_NO_WAIT));
	SetKernelThrottleTensixEnabled(false);
	EndKernelThrottleReset();
	writes = WriteReg_fake.call_count;
	apply_power_limits();
	zassert_equal(WriteReg_fake.call_count, writes);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	msg.enable = true;
	BeginKernelThrottleReset();
	zassert_ok(zbus_chan_pub(&tensix_state_chan, &msg, K_NO_WAIT));
	SetKernelThrottleTensixEnabled(true);
	EndKernelThrottleReset();
	apply_power_limits();
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	set_asic_state(A3State);
	apply_power_limits();
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	set_asic_state(A0State);
	apply_power_limits();
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	SetAiclkResetSafe(true);
	zassert_equal(GetAiclkTarg(), MIN(AICLK_RESET_SAFE_FREQ, limited));
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	SetAiclkResetSafe(false);
	zassert_equal(GetAiclkTarg(), limited);
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	dvfs_enabled = true;
	zassert_ok(ForceAiclk(fmax));
	zassert_equal(GetAiclkTarg(), fmax);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	zassert_ok(ForceAiclk(0));
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	union request request = {.aisweep = {
		.command_code = TT_SMC_MSG_AISWEEP_START,
		.sweep_low = limited,
		.sweep_high = limited,
	}};

	send_request(&request);
	apply_power_limits();
	zassert_equal(GetAiclkTarg(), limited);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	request.command_code = TT_SMC_MSG_AISWEEP_STOP;
	send_request(&request);
	apply_power_limits();
	zassert_equal(GetKernelThrottleStatus().galaxy_nops, starts_on);

	/* A real local protection request spans the fixed-mode OFF phase. */
	SetAiclkArbMin(aiclk_arb_min_busy, fmin);
	apply_power_limits();
	zassert_equal(GetAiclkTarg(), fmin);
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(1));
	test_vcore_power = 1000;
	CalculateThrottlers();
	zassert_true(GetKernelThrottleStatus().protection_nops);
	if (FIXED_ON_MS < PERIOD) {
		wait_for_phase(FIXED_ON_MS);
		writes = WriteReg_fake.call_count;
		apply_power_limits();
		zassert_false(GetKernelThrottleStatus().galaxy_nops);
		zassert_true(GetKernelThrottleStatus().effective_nops);
		zassert_equal(WriteReg_fake.call_count, writes);
		zassert_ok(init_telemetry());
		zassert_equal(GetTelemetryTag(TAG_GALAXY_POWER_STATE) & (BIT(4) | BIT(5) | BIT(6)),
			      BIT(4) | BIT(6));
	}
	zassert_ok(ThrottlerSetKernelThrottlerEnabled(0));
	dvfs_enabled = false;
}
#endif

ZTEST_SUITE(galaxy_power, NULL, NULL, NULL, NULL, NULL);
