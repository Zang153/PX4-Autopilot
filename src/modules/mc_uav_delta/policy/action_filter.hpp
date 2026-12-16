#pragma once

#include "observation.hpp"
#include "scheduling.hpp"

namespace mc_uav_delta
{

class ActionMovingAverage
{
public:
	bool configure(uint32_t window)
	{
		if (window == 0 || window > MAX_NATIVE_DIVIDER) {
			return false;
		}

		_window = window;
		reset();
		return true;
	}

	void reset()
	{
		_initialized = false;
		_next = 0;

		for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
			_sum[i] = 0.0f;

			for (uint32_t j = 0; j < MAX_NATIVE_DIVIDER; ++j) {
				_history[j][i] = 0.0f;
			}
		}
	}

	void push(const float (&raw)[POLICY_ACTION_DIM], float (&filtered)[POLICY_ACTION_DIM])
	{
		if (!_initialized) {
			for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
				_sum[i] = raw[i] * _window;

				for (uint32_t j = 0; j < MAX_NATIVE_DIVIDER; ++j) {
					_history[j][i] = raw[i];
				}
			}

			_initialized = true;

		} else {
			for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
				_sum[i] += raw[i] - _history[_next][i];
				_history[_next][i] = raw[i];
			}

			_next = (_next + 1) % _window;
		}

		for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
			filtered[i] = _sum[i] / _window;
		}
	}

private:
	float _history[MAX_NATIVE_DIVIDER][POLICY_ACTION_DIM] {};
	float _sum[POLICY_ACTION_DIM] {};
	uint32_t _window{1};
	uint32_t _next{0};
	bool _initialized{false};
};

} // namespace mc_uav_delta
