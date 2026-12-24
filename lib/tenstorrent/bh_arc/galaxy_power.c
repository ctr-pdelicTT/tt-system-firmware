/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "galaxy_power.h"
#include "aiclk_ppm.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#define KHZ_PER_MHZ 1000
#define NOP_RANGE_KHZ (CONFIG_TT_GALAXY_POWER_NOP_RANGE_MHZ * KHZ_PER_MHZ)

static struct k_spinlock power_lock;
static struct {
	bool have_sample;
	bool recovering;
	int64_t received_ms;
	int64_t command_ms;
	int32_t integral_khz;
	int32_t pi_khz;
	int32_t command_khz;
	struct galaxy_power_actuator actuator;
	struct galaxy_nop_pwm pwm;
} power = {.pwm.period_start_ms = -1};

uint16_t galaxy_nop_duty_from_output(int32_t output_khz, int32_t fmin_khz)
{
	uint32_t deficit = CLAMP(fmin_khz - output_khz, 0, NOP_RANGE_KHZ);

	return ((uint64_t)deficit * GALAXY_NOP_FULL_DUTY + NOP_RANGE_KHZ / 2) / NOP_RANGE_KHZ;
}

static bool sample_expired(int64_t now_ms)
{
	return power.have_sample && now_ms - power.received_ms >= CONFIG_TT_GALAXY_POWER_TIMEOUT_MS;
}

static int32_t failsafe_command(int32_t fmin_khz)
{
	int32_t deficit_khz = NOP_RANGE_KHZ * CONFIG_TT_GALAXY_POWER_FAILSAFE_NOP_DUTY / 100;

	/* Retain stronger Galaxy demand across a communications outage. */
	return MIN(power.command_khz, fmin_khz - deficit_khz);
}

void galaxy_power_receive(uint16_t target_power_w, uint16_t measured_power_w)
{
	k_spinlock_key_t key = k_spin_lock(&power_lock);
	int64_t now_ms = k_uptime_get();
	int32_t previous_command = power.command_khz;
	int64_t elapsed_ms = power.have_sample ? now_ms - power.received_ms : 0;
	int32_t fmin_khz = GetAiclkFmin() * KHZ_PER_MHZ;
	int32_t max_khz = MAX(GetAiclkFmax() * KHZ_PER_MHZ, (uint32_t)fmin_khz);
	int32_t min_khz = fmin_khz - NOP_RANGE_KHZ;

	if (sample_expired(now_ms)) {
		power.command_khz = failsafe_command(fmin_khz);
		/* Seed at the fail-safe command before applying the new proportional correction.
		 * A high first reading can tighten immediately; relaxation starts on later samples.
		 */
		power.integral_khz = power.command_khz - max_khz;
		power.recovering = true;
		elapsed_ms = 0;
	}

	int32_t error_w = (int32_t)target_power_w - measured_power_w;
	int64_t base = max_khz + (int64_t)CONFIG_TT_GALAXY_POWER_KP * error_w;
	bool stronger = power.have_sample &&
			(power.actuator.frequency_override ||
			 (power.actuator.protection_nops && power.command_khz > min_khz));
	int64_t leaked = power.integral_khz;
	int64_t step = (int64_t)CONFIG_TT_GALAXY_POWER_KI * error_w * elapsed_ms / MSEC_PER_SEC;
	int32_t lower_rail = min_khz;

	if (stronger) {
		step = MIN(step, 0);
	} else {
		leaked = leaked * CONFIG_TT_GALAXY_POWER_LEAK_MS /
			 (CONFIG_TT_GALAXY_POWER_LEAK_MS + elapsed_ms);
	}

	if (power.have_sample && power.actuator.special_mode) {
		step = MAX(step, 0);
	} else if (power.have_sample && !power.actuator.floor_programmed) {
		/* Do not advance NOP integration while the PLL still has to reach Fmin. */
		lower_rail = MAX(min_khz, MIN(fmin_khz, power.command_khz));
	}

	if (step < 0) {
		step = MAX(step, MIN(0, lower_rail - base - leaked));
	} else {
		step = MIN(step, MAX(0, max_khz - base - leaked));
	}

	power.integral_khz = CLAMP(leaked + step, min_khz - max_khz, 0);
	power.pi_khz = CLAMP(base + power.integral_khz, min_khz, max_khz);

	int32_t next = power.pi_khz;

	if (stronger) {
		next = MIN(next, power.command_khz);
		power.recovering = true;
	} else if (power.recovering) {
		/* kHz per ms equals MHz per second. Limit only upward movement. */
		int64_t ceiling = power.command_khz +
			elapsed_ms * CONFIG_TT_GALAXY_POWER_RELEASE_RATE_MHZ_PER_SEC;

		next = MIN(next, ceiling);
		if (next > power.command_khz && next == power.pi_khz) {
			power.recovering = false;
		}
	}

	if (!power.have_sample || next != previous_command) {
		power.command_ms = now_ms;
	}
	power.command_khz = next;
	power.received_ms = now_ms;
	power.have_sample = true;

	k_spin_unlock(&power_lock, key);
}

static struct galaxy_power_limits get_limits(int64_t now_ms)
{
	struct galaxy_power_limits limits = {.aiclk_mhz = UINT32_MAX};

	if (power.have_sample) {
		int32_t fmin_khz = GetAiclkFmin() * KHZ_PER_MHZ;
		int32_t command = power.command_khz;

		limits.failsafe = sample_expired(now_ms);
		if (limits.failsafe) {
			command = failsafe_command(fmin_khz);
		}
		limits.aiclk_mhz = MAX(command, fmin_khz) / KHZ_PER_MHZ;
		limits.duty_bp = galaxy_nop_duty_from_output(command, fmin_khz);
		limits.recovering = !limits.failsafe && power.recovering;
		limits.requested_ms = power.command_ms;
	}

	return limits;
}

struct galaxy_power_limits galaxy_power_get_limits(void)
{
	k_spinlock_key_t key = k_spin_lock(&power_lock);
	struct galaxy_power_limits limits = get_limits(k_uptime_get());

	k_spin_unlock(&power_lock, key);
	return limits;
}

struct galaxy_power_status galaxy_power_get_status(void)
{
	k_spinlock_key_t key = k_spin_lock(&power_lock);
	struct galaxy_power_status status = {
		.limits = get_limits(k_uptime_get()),
		.actuator = power.actuator,
		.pi_khz = power.pi_khz,
		.command_khz = power.command_khz,
		.integral_khz = power.integral_khz,
		.pwm_on_ms = power.pwm.on_ms,
	};

	if (status.limits.failsafe) {
		status.command_khz = failsafe_command(GetAiclkFmin() * KHZ_PER_MHZ);
	}
	k_spin_unlock(&power_lock, key);
	return status;
}

bool galaxy_nop_pwm_update(struct galaxy_nop_pwm *pwm, const struct galaxy_power_limits *limits,
			   int64_t now_ms, bool available)
{
	const uint8_t period = CONFIG_TT_GALAXY_POWER_NOP_PWM_PERIOD_MS;
	uint8_t phase = now_ms % period;
	int64_t start = now_ms - phase;
	uint32_t scaled = limits->duty_bp * period;

	/* Normal duty rounds to the nearest 1 ms slot (ties upward).
	 * Round fail-safe up so the configured minimum survives quantization.
	 */
	uint8_t slots = limits->failsafe ? DIV_ROUND_UP(scaled, GALAXY_NOP_FULL_DUTY)
					: (scaled + GALAXY_NOP_FULL_DUTY / 2) / GALAXY_NOP_FULL_DUTY;

	if (!available) {
		pwm->on_ms = 0;
		pwm->period_start_ms = -1;
		return false;
	}

	/* Endpoints and fail-safe take effect for the current phase immediately.
	 * A partial request received after the current boundary waits for the next one,
	 * even if the worker skipped the boundary. Never replay an earlier edge.
	 */
	if (limits->failsafe || limits->duty_bp == 0 || limits->duty_bp == GALAXY_NOP_FULL_DUTY ||
	    (start != pwm->period_start_ms && limits->requested_ms <= start)) {
		pwm->on_ms = slots;
	}
	pwm->period_start_ms = start;
	return phase < pwm->on_ms;
}

bool galaxy_power_update_actuator(const struct galaxy_power_limits *limits,
				  const struct galaxy_power_actuator *actuator, int64_t now_ms)
{
	k_spinlock_key_t key = k_spin_lock(&power_lock);

	power.actuator = *actuator;
	if (power.have_sample &&
	    (actuator->frequency_override ||
	     (actuator->protection_nops && limits->duty_bp < GALAXY_NOP_FULL_DUTY))) {
		power.recovering = true;
	}

	bool on = galaxy_nop_pwm_update(&power.pwm, limits, now_ms,
					actuator->pwm_available && actuator->floor_programmed &&
					limits->aiclk_mhz == GetAiclkFmin());

	k_spin_unlock(&power_lock, key);
	return on;
}
