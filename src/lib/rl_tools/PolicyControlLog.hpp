#pragma once

#include <crc32.h>
#include <mathlib/math/Limits.hpp>
#include <stdio.h>
#include <string.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/policy_control.h>

class PolicyControlLog
{
public:
	explicit PolicyControlLog(orb_id_t topic) : _publication(topic)
	{
		_publication.advertise();
	}

	void beginCycle() { ++_sample.run_sequence; }

	uint32_t checkpointCrc() const { return _sample.checkpoint_crc32; }

	// Called only during initialization, on the same open file used to load and test the policy.
	bool identifyCheckpoint(FILE *file)
	{
		uint8_t buffer[256];
		uint32_t crc = 0;
		_sample.checkpoint_crc_valid = false;

		if (fseek(file, 0, SEEK_SET) != 0) {
			return false;
		}

		size_t size;

		while ((size = fread(buffer, 1, sizeof(buffer), file)) > 0) {
			crc = crc32part(buffer, size, crc);
		}

		_sample.checkpoint_crc_valid = !ferror(file) && feof(file);
		_sample.checkpoint_crc32 = crc;
		return _sample.checkpoint_crc_valid;
	}

	void resetIntervals()
	{
		++_sample.reset_sequence;
		_last_control = 0;
		_last_native = 0;
		_sample.native_interval_us = 0;
	}

	void setArmSample(uint64_t timestamp_sample, uint32_t sequence)
	{
		_sample.arm_timestamp_sample = timestamp_sample;
		_sample.arm_sequence = sequence;
	}

	template<typename Status>
	void publish(uint64_t cycle, uint64_t gyro_sample, uint64_t start, uint64_t end, uint64_t command, bool active,
		     const Status &status, const float (&action)[4], const float (&rates)[3], const float (&reference)[3])
	{
		_sample.timestamp = cycle;
		_sample.timestamp_sample = gyro_sample;
		_sample.inference_start = start;
		_sample.inference_end = end;
		_sample.command_timestamp = command;
		_sample.active = active;
		_sample.native_step = status.step_type == Status::NATIVE;
		_sample.timing_bias = status.timing_bias.MAGNITUDE;
		_sample.timing_jitter = status.timing_jitter.MAGNITUDE;
		_sample.control_interval_us = interval(cycle, _last_control);
		_last_control = cycle;
		++_sample.control_sequence;

		if (_sample.native_step) {
			++_sample.native_sequence;
			_sample.native_interval_us = interval(cycle, _last_native);
			_last_native = cycle;
		}

		memcpy(_sample.action, action, sizeof(_sample.action));
		memcpy(_sample.angular_velocity, rates, sizeof(_sample.angular_velocity));
		memcpy(_sample.reference_position, reference, sizeof(_sample.reference_position));
		_publication.publish(_sample);
	}

private:
	static uint32_t interval(uint64_t now, uint64_t previous)
	{
		return previous == 0 ? 0 : static_cast<uint32_t>(math::min(now - previous, static_cast<uint64_t>(UINT32_MAX)));
	}

	uORB::Publication<policy_control_s> _publication;
	policy_control_s _sample{};
	uint64_t _last_control{0};
	uint64_t _last_native{0};
};
