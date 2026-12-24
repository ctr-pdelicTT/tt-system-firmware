/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef GALAXY_POWER_H
#define GALAXY_POWER_H

#include <stdbool.h>
#include <stdint.h>

#define GALAXY_NOP_FULL_DUTY 10000U /* basis points */

struct galaxy_power_limits {
	uint32_t aiclk_mhz; /* UINT32_MAX when the ceiling is inactive */
	uint16_t duty_bp;
	bool failsafe;
	bool recovering;
};

struct galaxy_power_actuator {
	uint32_t original_mhz;
	bool frequency_override;
	bool protection_nops;
	bool pwm_available;
	bool floor_programmed; /* Diagnostic only. */
	bool special_mode;
	bool host_floor_conflict;
};

struct galaxy_nop_pwm {
	int64_t period_start_ms;
	uint8_t on_ms;
};

struct galaxy_power_status {
	struct galaxy_power_limits limits;
	struct galaxy_power_actuator actuator;
	bool have_sample;
	int32_t pi_khz;
	int32_t command_khz;
	int32_t integral_khz;
	uint8_t pwm_on_ms;
};

/* Each complete BMC write supplies one pair in watts per ASIC. */
void galaxy_power_receive(uint16_t target_power_w, uint16_t measured_power_w);
struct galaxy_power_limits galaxy_power_get_limits(void);
struct galaxy_power_status galaxy_power_get_status(void);
bool galaxy_power_update_actuator(const struct galaxy_power_limits *limits,
				  const struct galaxy_power_actuator *actuator, int64_t now_ms);
struct galaxy_power_limits galaxy_power_map(int32_t command_khz, uint32_t fmin_mhz,
					    uint32_t fmax_mhz);
bool galaxy_nop_pwm_update(struct galaxy_nop_pwm *pwm, const struct galaxy_power_limits *limits,
			   int64_t now_ms, bool available);

#endif /* GALAXY_POWER_H */
