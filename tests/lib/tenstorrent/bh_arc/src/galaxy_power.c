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

ZTEST(galaxy_power, test_mapping_and_pwm_schedule)
{
	const int32_t fmin = 800000;
	const int32_t range = CONFIG_TT_GALAXY_POWER_NOP_RANGE_MHZ * 1000;

	zassert_equal(galaxy_nop_duty_from_output(fmin + 200000, fmin), 0);
	zassert_equal(galaxy_nop_duty_from_output(fmin, fmin), 0);
	zassert_equal(galaxy_nop_duty_from_output(fmin - range / 10, fmin), 1000);
	zassert_equal(galaxy_nop_duty_from_output(fmin - range / 4, fmin), 2500);
	zassert_equal(galaxy_nop_duty_from_output(fmin - range / 2, fmin), 5000);
	zassert_equal(galaxy_nop_duty_from_output(fmin - range * 3 / 4, fmin), 7500);
	zassert_equal(galaxy_nop_duty_from_output(fmin - range, fmin), 10000);
	zassert_equal(galaxy_nop_duty_from_output(fmin - range - 100000, fmin), 10000);

	zassert_equal(PERIOD, 20);
	struct galaxy_nop_pwm pwm = {.period_start_ms = -1};
	struct galaxy_power_limits limits = {.duty_bp = 2500};

	for (int64_t ms = 0; ms < PERIOD; ms++) {
		zassert_equal(galaxy_nop_pwm_update(&pwm, &limits, ms, true), ms < 5);
	}

	limits.duty_bp = 5250; /* 10.5 slots rounds up to 11 ms. */
	limits.requested_ms = 23;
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
	limits.requested_ms = 184;
	zassert_false(galaxy_nop_pwm_update(&pwm, &limits, 192, true));
	zassert_equal(pwm.on_ms, 11); /* Request arrived after the skipped boundary. */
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
	uint32_t ceiling = (fmax * 1000 - 94 * CONFIG_TT_GALAXY_POWER_KP) / 1000;

	zassert_equal(galaxy_power_get_limits().aiclk_mhz, ceiling);
	zassert_equal(galaxy_power_get_limits().duty_bp, 0);
	apply_power_limits();
	zassert_equal(GetAiclkTarg(), ceiling);
	k_sleep(K_MSEC(100));
	galaxy_power_receive(93, 187);
	zassert_true(galaxy_power_get_status().integral_khz < 0);
	ceiling = galaxy_power_get_limits().aiclk_mhz;

	/* A lower original cap blocks upward I and leakage, but accepts tighter demand. */
	uint32_t thermal_cap = (fmin + ceiling) / 2U;
	SetAiclkArbMax(aiclk_arb_max_thm, thermal_cap);
	apply_power_limits();
	zassert_equal(GetAiclkTarg(), thermal_cap);
	zassert_true(galaxy_power_get_status().actuator.frequency_override);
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

	/* A failed PLL decrease must not arm PWM. The next pass retries it. */
	pll_error = -EBUSY;
	unsigned int attempts = pll_attempts;
	apply_power_limits();
	zassert_equal(pll_attempts, attempts + 1);
	zassert_true(programmed_mhz > fmin);
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	zassert_equal(galaxy_power_get_status().pwm_on_ms, 0);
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

	/* Recovery releases NOP before the first increase. A failed increase is retried. */
	for (int i = 0; i < 25; i++) {
		k_sleep(K_MSEC(100));
		galaxy_power_receive(UINT16_MAX, 0);
		if (galaxy_power_get_limits().aiclk_mhz > fmin) {
			break;
		}
		apply_power_limits();
	}
	zassert_true(galaxy_power_get_limits().aiclk_mhz > fmin);
	SetGalaxyKernelThrottle(true);
	writes = WriteReg_fake.call_count;
	pll_error = -EBUSY;
	apply_power_limits();
	zassert_false(GetKernelThrottleStatus().galaxy_nops);
	zassert_equal(writes_at_pll, writes + 1);
	zassert_equal(programmed_mhz, fmin);
	pll_error = 0;
	apply_power_limits();
	zassert_true(programmed_mhz > fmin);
	writes = WriteReg_fake.call_count;
	apply_power_limits();
	zassert_equal(WriteReg_fake.call_count, writes); /* zero duty stays OFF */
}

ZTEST_SUITE(galaxy_power, NULL, NULL, NULL, NULL, NULL);
