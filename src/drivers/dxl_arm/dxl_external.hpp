#pragma once

#include <math.h>
#include <stdint.h>

namespace dxl
{

class ExternalCommandGate
{
public:
	static constexpr uint8_t MODE_POSITION = 0;
	static constexpr uint8_t MODE_HOLD = 1;

	void setAuthorized(bool authorized)
	{
		_authorized = authorized;

		if (!authorized) {
			_active = false;
			_last_command_us = 0;
		}
	}

	bool authorized() const { return _authorized; }
	bool active() const { return _active; }

	bool onCommand(uint64_t now_us, uint8_t mode, const float q_in[3], float q_min, float q_max,
		       float q_target_out[3])
	{
		if (!_authorized) {
			return false;
		}

		if (mode == MODE_HOLD) {
			_active = false;
			_last_command_us = now_us;
			return true;
		}

		if (mode != MODE_POSITION) {
			return false;
		}

		for (uint8_t i = 0; i < 3; ++i) {
			if (!isfinite(q_in[i])) {
				return false;
			}
		}

		for (uint8_t i = 0; i < 3; ++i) {
			float v = q_in[i];

			if (v < q_min) {
				v = q_min;

			} else if (v > q_max) {
				v = q_max;
			}

			q_target_out[i] = v;
		}

		_active = true;
		_last_command_us = now_us;
		return true;
	}

	bool checkTimeout(uint64_t now_us, uint64_t timeout_us)
	{
		if (!_authorized || !_active || _last_command_us == 0) {
			return false;
		}

		if (now_us >= _last_command_us && (now_us - _last_command_us) > timeout_us) {
			_active = false;
			return true;
		}

		return false;
	}

private:
	bool _authorized{false};
	bool _active{false};
	uint64_t _last_command_us{0};
};

} // namespace dxl
