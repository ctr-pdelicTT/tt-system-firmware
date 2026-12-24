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
	int32_t timeout_cap_khz; /* Zero outside timeout recovery. */
	int32_t integral_khz;
	int32_t pi_khz;
	int32_t command_khz;
	struct galaxy_power_actuator actuator;
	struct galaxy_nop_pwm pwm;
} power = {.pwm.period_start_ms = -1};

struct galaxy_power_limits galaxy_power_map(int32_t command_khz, uint32_t fmin_mhz,
					    uint32_t fmax_mhz)
{
	fmax_mhz = MAX(fmax_mhz, fmin_mhz);
	uint32_t physical = fmax_mhz - fmin_mhz;
	uint32_t span = physical * KHZ_PER_MHZ + NOP_RANGE_KHZ;
	int64_t deficit = (int64_t)fmax_mhz * KHZ_PER_MHZ - command_khz;
	uint64_t demand = CLAMP(deficit, 0, (int64_t)span);

	/* Quantize independently from the same fraction. Even a sub-unit demand
	 * must be visible to both actuators when there is physical headroom.
	 */
	uint32_t drop = (demand * physical + span / 2) / span;
	uint32_t duty = (demand * GALAXY_NOP_FULL_DUTY + span / 2) / span;

	return (struct galaxy_power_limits){
		.aiclk_mhz = fmax_mhz - (demand && physical ? MAX(drop, 1U) : 0U),
		.duty_bp = demand ? MAX(duty, 1U) : 0U,
	};
}

static bool sample_expired(int64_t now_ms)
{
	return power.have_sample && now_ms - power.received_ms >= CONFIG_TT_GALAXY_POWER_TIMEOUT_MS;
}

static int32_t failsafe_command(int32_t min_khz, int32_t max_khz)
{
	/* Invert the full-span PWM mapping. Keep any stronger existing command. */
	int64_t span = max_khz - min_khz;
	int32_t drop = DIV_ROUND_UP(span * CONFIG_TT_GALAXY_POWER_FAILSAFE_NOP_DUTY, 100);

	return MIN(power.command_khz, max_khz - drop);
}

void galaxy_power_receive(uint16_t target_power_w, uint16_t measured_power_w)
{
	k_spinlock_key_t key = k_spin_lock(&power_lock);

	if (IS_ENABLED(CONFIG_TT_GALAXY_POWER_FIXED_NOP_TEST)) {
		/* Retain the packet-received diagnostic without feeding the PI. */
		power.have_sample = true;
		k_spin_unlock(&power_lock, key);
		return;
	}

	int64_t now_ms = k_uptime_get();
	int64_t elapsed_ms = power.have_sample ? now_ms - power.received_ms : 0;
	int32_t fmin_khz = GetAiclkFmin() * KHZ_PER_MHZ;
	int32_t max_khz = MAX(GetAiclkFmax() * KHZ_PER_MHZ, (uint32_t)fmin_khz);
	int32_t min_khz = fmin_khz - NOP_RANGE_KHZ;

	if (sample_expired(now_ms)) {
		power.command_khz = failsafe_command(min_khz, max_khz);
		power.timeout_cap_khz = fmin_khz;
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
	/* E7 retains the integral between samples. LEAK_MS is configuration-only. */
	const int64_t integral = power.integral_khz;
	int64_t step = (int64_t)CONFIG_TT_GALAXY_POWER_KI * error_w * elapsed_ms / MSEC_PER_SEC;

	if (stronger) {
		step = MIN(step, 0);
	}

	if (power.have_sample && power.actuator.special_mode) {
		step = MAX(step, 0);
	}

	if (step < 0) {
		step = MAX(step, MIN(0, min_khz - base - integral));
	} else {
		step = MIN(step, MAX(0, max_khz - base - integral));
	}

	power.integral_khz = CLAMP(integral + step, min_khz - max_khz, 0);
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

	/* The timeout also imposed a physical Fmin ceiling. Release that extra
	 * ceiling from Fmin without a jump on the first fresh sample.
	 */
	if (power.timeout_cap_khz && !stronger) {
		int64_t cap = power.timeout_cap_khz +
			elapsed_ms * CONFIG_TT_GALAXY_POWER_RELEASE_RATE_MHZ_PER_SEC;

		power.timeout_cap_khz = cap >= max_khz ? 0 : (int32_t)cap;
	}
	power.command_khz = next;
	power.received_ms = now_ms;
	power.have_sample = true;

	k_spin_unlock(&power_lock, key);
}

static struct galaxy_power_limits get_limits(int64_t now_ms, int32_t *effective_khz)
{
	struct galaxy_power_limits limits = {.aiclk_mhz = UINT32_MAX};

#ifdef CONFIG_TT_GALAXY_POWER_FIXED_NOP_TEST
	limits.duty_bp = CONFIG_TT_GALAXY_POWER_FIXED_NOP_TEST_DUTY *
			 (GALAXY_NOP_FULL_DUTY / 100U);
#else
	if (power.have_sample) {
		uint32_t fmin = GetAiclkFmin();
		uint32_t fmax = MAX(GetAiclkFmax(), fmin);
		bool stale = sample_expired(now_ms);
		int32_t command = power.command_khz;

		if (stale) {
			command = failsafe_command((int32_t)fmin * KHZ_PER_MHZ - NOP_RANGE_KHZ,
						   fmax * KHZ_PER_MHZ);
		}
		limits = galaxy_power_map(command, fmin, fmax);
		limits.failsafe = stale;
		limits.recovering = !stale && (power.recovering || power.timeout_cap_khz);
		if (stale) {
			limits.aiclk_mhz = fmin;
		} else if (power.timeout_cap_khz) {
			limits.aiclk_mhz = MIN(limits.aiclk_mhz,
					       (uint32_t)power.timeout_cap_khz / KHZ_PER_MHZ);
		}
		if (effective_khz) {
			*effective_khz = command;
		}
	}
#endif

	return limits;
}

struct galaxy_power_limits galaxy_power_get_limits(void)
{
	k_spinlock_key_t key = k_spin_lock(&power_lock);
	struct galaxy_power_limits limits = get_limits(k_uptime_get(), NULL);

	k_spin_unlock(&power_lock, key);
	return limits;
}

struct galaxy_power_status galaxy_power_get_status(void)
{
	k_spinlock_key_t key = k_spin_lock(&power_lock);
	struct galaxy_power_status status = {
		.actuator = power.actuator,
		.have_sample = power.have_sample,
		.pi_khz = power.pi_khz,
		.command_khz = power.command_khz,
		.integral_khz = power.integral_khz,
		.pwm_on_ms = power.pwm.on_ms,
	};

	status.limits = get_limits(k_uptime_get(), &status.command_khz);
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

	/* Latch the latest demand on the first worker pass of each period.
	 * New samples must not keep moving the eligibility deadline forward.
	 */
	if (limits->duty_bp && !slots) {
		slots = 1;
	}
	if (limits->failsafe || limits->duty_bp == 0 || limits->duty_bp == GALAXY_NOP_FULL_DUTY ||
	    start != pwm->period_start_ms) {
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
	const bool fixed_test = IS_ENABLED(CONFIG_TT_GALAXY_POWER_FIXED_NOP_TEST);

	if (!fixed_test && power.have_sample &&
	    (actuator->frequency_override ||
	     (actuator->protection_nops && limits->duty_bp < GALAXY_NOP_FULL_DUTY))) {
		power.recovering = true;
	}

	bool on = galaxy_nop_pwm_update(&power.pwm, limits, now_ms, actuator->pwm_available);

	k_spin_unlock(&power_lock, key);
	return on;
}
