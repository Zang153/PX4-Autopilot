#pragma once

#include <stdint.h>

namespace mc_uav_delta
{

inline constexpr uint32_t POLICY_NATIVE_RATE_HZ = 100;
inline constexpr uint32_t MAX_NATIVE_DIVIDER = 32;

enum class SchedulerMode : uint8_t {
	Sample = 0,
	Timer = 1,
};

struct ScheduleConfig {
	uint32_t policy_rate_hz{0};
	uint32_t period_us{0};
	uint8_t imu_divider{1};
	uint8_t native_divider{1};
};

inline bool makeScheduleConfig(int32_t gyro_rate_hz, int32_t requested_policy_hz, SchedulerMode mode,
			       ScheduleConfig &config)
{
	const int32_t policy_rate_hz = requested_policy_hz == 0 ? gyro_rate_hz : requested_policy_hz;

	if (gyro_rate_hz <= 0 || policy_rate_hz <= 0 || policy_rate_hz > gyro_rate_hz
	    || policy_rate_hz % static_cast<int32_t>(POLICY_NATIVE_RATE_HZ) != 0) {
		return false;
	}

	const uint32_t native_divider = static_cast<uint32_t>(policy_rate_hz) / POLICY_NATIVE_RATE_HZ;

	if (native_divider == 0 || native_divider > MAX_NATIVE_DIVIDER) {
		return false;
	}

	uint32_t imu_divider = 1;

	if (mode == SchedulerMode::Sample) {
		if (gyro_rate_hz % policy_rate_hz != 0) {
			return false;
		}

		imu_divider = static_cast<uint32_t>(gyro_rate_hz) / static_cast<uint32_t>(policy_rate_hz);

	} else if (mode != SchedulerMode::Timer) {
		return false;
	}

	if (imu_divider == 0 || imu_divider > UINT8_MAX) {
		return false;
	}

	config.policy_rate_hz = static_cast<uint32_t>(policy_rate_hz);
	config.period_us = 1000000U / config.policy_rate_hz;
	config.imu_divider = static_cast<uint8_t>(imu_divider);
	config.native_divider = static_cast<uint8_t>(native_divider);
	return true;
}

} // namespace mc_uav_delta
