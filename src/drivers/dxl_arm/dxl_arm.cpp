#include "dxl_arm.hpp"

#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

ModuleBase::Descriptor DxlArm::desc{task_spawn, custom_command, print_usage};

DxlArm::DxlArm() : ModuleParams(nullptr)
{
	_delta_arm_state_pub.advertise();
	_dxl_arm_status_pub.advertise();
}

DxlArm::~DxlArm()
{
	closePort();
}

int DxlArm::run_trampoline(int argc, char *argv[])
{
	return ModuleBase::run_trampoline_impl(desc, [](int, char **) -> ModuleBase * {
		return new DxlArm();
	}, argc, argv);
}

int DxlArm::task_spawn(int argc, char *argv[])
{
	const int task_id = px4_task_spawn_cmd("dxl_arm", SCHED_DEFAULT, SCHED_PRIORITY_SLOW_DRIVER, 4000,
					       (px4_main_t)&run_trampoline, argv);

	if (task_id < 0) {
		desc.task_id = -1;
		PX4_ERR("Failed to spawn task");
		return PX4_ERROR;
	}

	desc.task_id = task_id;
	return PX4_OK;
}

int DxlArm::submitBenchOp(BenchOp op, int32_t target_baud, int32_t rtd)
{
	if (_bench_state.load() != BENCH_IDLE) {
		PX4_ERR("dxl_arm bench operation already in progress");
		return PX4_ERROR;
	}

	_bench_op = op;
	_bench_target_baud = target_baud;
	_bench_rtd = rtd;
	_bench_result = BenchResult{};
	_bench_state.store(BENCH_PENDING);

	const hrt_abstime start = hrt_absolute_time();

	while (_bench_state.load() != BENCH_DONE) {
		if (hrt_elapsed_time(&start) > 6000000) {
			PX4_ERR("dxl_arm bench operation timed out");
			_bench_state.store(BENCH_IDLE);
			return PX4_ERROR;
		}

		px4_usleep(10000);
	}

	const BenchResult result = _bench_result;
	_bench_state.store(BENCH_IDLE);

	for (uint8_t i = 0; i < 3; ++i) {
		const BenchServoInfo &s = result.servos[i];

		if (s.ok) {
			PX4_INFO("ID %u: OK @ %ld | baud=%ld(code %u), rtd=%u (%u us), op_mode=%u, prof_acc=%lu, prof_vel=%lu, err=0x%02x",
				 static_cast<unsigned>(s.id),
				 static_cast<long>(s.found_baud),
				 static_cast<long>(dxl::codeToBaud(s.baud_code)),
				 static_cast<unsigned>(s.baud_code),
				 static_cast<unsigned>(s.rtd),
				 static_cast<unsigned>(s.rtd) * 2u,
				 static_cast<unsigned>(s.op_mode),
				 static_cast<unsigned long>(s.prof_acc),
				 static_cast<unsigned long>(s.prof_vel),
				 static_cast<unsigned>(s.dxl_error));

		} else {
			PX4_ERR("ID %u: NO RESPONSE", static_cast<unsigned>(s.id));
		}
	}

	if (result.message[0] != '\0') {
		if (result.overall_ok) {
			PX4_INFO("%s", result.message);

		} else {
			PX4_ERR("%s", result.message);
		}
	}

	return result.overall_ok ? PX4_OK : PX4_ERROR;
}

int DxlArm::custom_command(int argc, char *argv[])
{
	DxlArm *instance = get_instance<DxlArm>(desc);

	if (instance == nullptr) {
		PX4_ERR("dxl_arm is not running");
		return PX4_ERROR;
	}

	if (strcmp(argv[0], "center") == 0) {
		instance->_requested_command.store(Command::CENTER);
		return PX4_OK;
	}

	if (strcmp(argv[0], "raise") == 0) {
		instance->_requested_command.store(Command::RAISE);
		return PX4_OK;
	}

	if (strcmp(argv[0], "down") == 0) {
		instance->_requested_command.store(Command::DOWN);
		return PX4_OK;
	}

	if (strcmp(argv[0], "random") == 0) {
		instance->_requested_command.store(Command::RANDOM);
		return PX4_OK;
	}

	if (strcmp(argv[0], "hold") == 0) {
		instance->_requested_command.store(Command::HOLD);
		return PX4_OK;
	}

	if (strcmp(argv[0], "external") == 0) {
		instance->_requested_command.store(Command::EXTERNAL);
		return PX4_OK;
	}

	if (strcmp(argv[0], "probe") == 0) {
		int32_t target_baud = 0;

		if (argc >= 2) {
			target_baud = static_cast<int32_t>(strtol(argv[1], nullptr, 10));
			uint8_t code = 0;

			if (!dxl::baudToCode(target_baud, code)) {
				PX4_ERR("Unsupported baud %ld (use 57600, 115200, or 1000000)",
					static_cast<long>(target_baud));
				return PX4_ERROR;
			}
		}

		return instance->submitBenchOp(BENCH_OP_PROBE, target_baud, -1);
	}

	if (strcmp(argv[0], "set_baud") == 0) {
		if (argc < 2) {
			PX4_ERR("Usage: dxl_arm set_baud <57600|115200|1000000> [rtd 0..254]");
			return PX4_ERROR;
		}

		const int32_t target_baud = static_cast<int32_t>(strtol(argv[1], nullptr, 10));
		uint8_t code = 0;

		if (!dxl::baudToCode(target_baud, code)) {
			PX4_ERR("Unsupported baud %ld (use 57600, 115200, or 1000000)",
				static_cast<long>(target_baud));
			return PX4_ERROR;
		}

		int32_t rtd = -1;

		if (argc >= 3) {
			char *endptr = nullptr;
			const long parsed_rtd = strtol(argv[2], &endptr, 10);

			if (endptr == argv[2] || *endptr != '\0' || parsed_rtd < 0 || parsed_rtd > 254) {
				PX4_ERR("Invalid return delay time %s (use 0..254)", argv[2]);
				return PX4_ERROR;
			}

			rtd = static_cast<int32_t>(parsed_rtd);
		}

		return instance->submitBenchOp(BENCH_OP_SET_BAUD, target_baud, rtd);
	}

	return print_usage("unknown command");
}

int DxlArm::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Dynamixel Protocol 2.0 driver and joint-space Delta arm motion controller for the 7-Nano TELEM1 port.
Feedback is published as delta_arm_state in the training joint convention. CH7 up starts the fixed 60 s random trajectory from home.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("dxl_arm", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("center", "Write zero angle directly");
	PRINT_MODULE_USAGE_COMMAND_DESCR("raise", "Write the configured upward angle directly");
	PRINT_MODULE_USAGE_COMMAND_DESCR("down", "Write the configured downward angle directly");
	PRINT_MODULE_USAGE_COMMAND_DESCR("random", "Play the fixed 60 s trajectory once from home");
	PRINT_MODULE_USAGE_COMMAND_DESCR("hold", "Stop the trajectory and keep the current target");
	PRINT_MODULE_USAGE_COMMAND_DESCR("external", "Authorize external delta_arm_command inputs");
	PRINT_MODULE_USAGE_COMMAND_DESCR("probe", "Probe servo EEPROM/profile registers [57600|115200|1000000]");
	PRINT_MODULE_USAGE_COMMAND_DESCR("set_baud", "Bench EEPROM baud change <57600|115200|1000000> [rtd 0..254]");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return PX4_OK;
}

bool DxlArm::validConfiguration() const
{
	const int id1 = _param_id1.get();
	const int id2 = _param_id2.get();
	const int id3 = _param_id3.get();

	if (id1 < 1 || id1 > 253 || id2 < 1 || id2 > 253 || id3 < 1 || id3 > 253
	    || id1 == id2 || id1 == id3 || id2 == id3) {
		return false;
	}

	if (direction(0) * direction(0) != 1 || direction(1) * direction(1) != 1
	    || direction(2) * direction(2) != 1) {
		return false;
	}

	return _param_q_min.get() < 0.0f && _param_q_max.get() > 0.0f
	       && _param_feedback_rate.get() > 0 && _param_command_rate.get() > 0;
}

int DxlArm::servoId(uint8_t index) const
{
	return index == 0 ? _param_id1.get() : index == 1 ? _param_id2.get() : _param_id3.get();
}

int DxlArm::zeroCount(uint8_t index) const
{
	return index == 0 ? _param_zero1.get() : index == 1 ? _param_zero2.get() : _param_zero3.get();
}

int DxlArm::direction(uint8_t index) const
{
	return index == 0 ? _param_sign1.get() : index == 1 ? _param_sign2.get() : _param_sign3.get();
}

bool DxlArm::configureBaud(int32_t baud)
{
	if (_fd < 0) {
		return false;
	}

	speed_t speed;

	switch (baud) {
	case 57600: speed = B57600; break;
	case 115200: speed = B115200; break;
	case 1000000: speed = B1000000; break;
	default:
		PX4_ERR("Unsupported baud rate %ld", static_cast<long>(baud));
		return false;
	}

	termios options{};

	if (tcgetattr(_fd, &options) != 0) {
		PX4_ERR("tcgetattr failed");
		return false;
	}

	options.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF);
	options.c_oflag &= ~OPOST;
	options.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	options.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
	options.c_cflag |= CS8 | CREAD | CLOCAL;

	if (cfsetispeed(&options, speed) != 0 || cfsetospeed(&options, speed) != 0
	    || tcsetattr(_fd, TCSADRAIN, &options) != 0) {
		PX4_ERR("Failed to configure serial port baud %ld", static_cast<long>(baud));
		return false;
	}

	tcflush(_fd, TCIOFLUSH);
	_active_baud = baud;
	return true;
}

bool DxlArm::openPort()
{
	if (!validConfiguration()) {
		PX4_ERR("Invalid IDs, directions, joint limits or rates");
		return false;
	}

	_fd = ::open("/dev/ttyS5", O_RDWR | O_NOCTTY | O_NONBLOCK);

	if (_fd < 0) {
		PX4_ERR("Failed to open /dev/ttyS5 (errno=%d)", errno);
		return false;
	}

	if (!configureBaud(_param_baud.get())) {
		closePort();
		return false;
	}

	return true;
}

void DxlArm::closePort()
{
	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}
}

bool DxlArm::writeAll(const uint8_t *data, size_t length, uint32_t timeout_us)
{
	size_t written = 0;
	hrt_abstime start = hrt_absolute_time();

	while (written < length) {
		const ssize_t result = ::write(_fd, data + written, length - written);

		if (result > 0) {
			written += result;
			continue;
		}

		if (result < 0 && errno == EINTR) {
			continue;
		}

		if (result < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
			return false;
		}

		const uint64_t elapsed = hrt_elapsed_time(&start);

		if (elapsed >= timeout_us) {
			return false;
		}

		pollfd pfd{.fd = _fd, .events = POLLOUT, .revents = 0};
		const int remaining_ms = static_cast<int>((timeout_us - elapsed + 999) / 1000);

		if (::poll(&pfd, 1, remaining_ms) < 0 && errno != EINTR) {
			return false;
		}
	}

	return true;
}

int DxlArm::exchange(const uint8_t *request, size_t request_length, dxl::StatusPacket replies[3],
		     uint32_t timeout_us)
{
	tcflush(_fd, TCIFLUSH);

	if (!writeAll(request, request_length, timeout_us)) {
		return -1;
	}

	uint8_t buffer[256] {};
	size_t total = 0;
	int count = 0;
	hrt_abstime start = hrt_absolute_time();

	while (hrt_elapsed_time(&start) < timeout_us && total < sizeof(buffer)) {
		const uint64_t elapsed = hrt_elapsed_time(&start);
		pollfd pfd{.fd = _fd, .events = POLLIN, .revents = 0};
		const int remaining_ms = static_cast<int>((timeout_us - elapsed + 999) / 1000);
		const int result = ::poll(&pfd, 1, remaining_ms);

		if (result < 0) {
			if (errno == EINTR) {
				continue;
			}

			return -1;
		}

		if (result == 0 || !(pfd.revents & POLLIN)) {
			continue;
		}

		const ssize_t bytes = ::read(_fd, buffer + total, sizeof(buffer) - total);

		if (bytes < 0) {
			if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
				continue;
			}

			return -1;
		}

		if (bytes == 0) {
			continue;
		}

		total += bytes;
		size_t offset = 0;
		dxl::StatusPacket parsed[3] {};
		const size_t parsed_count = dxl::parseStatusPackets(buffer, total, parsed, 3, offset);

		for (size_t i = 0; i < parsed_count; ++i) {
			bool duplicate = false;

			for (int j = 0; j < count; ++j) {
				duplicate |= replies[j].id == parsed[i].id;
			}

			if (!duplicate && count < 3) {
				replies[count++] = parsed[i];
			}
		}

		if (offset > 0) {
			memmove(buffer, buffer + offset, total - offset);
			total -= offset;
		}

		if (count == 3) {
			return count;
		}
	}

	return count;
}

bool DxlArm::exchangeOne(uint8_t expected_id, const uint8_t *request, size_t request_length,
			 dxl::StatusPacket &reply, uint32_t timeout_us)
{
	tcflush(_fd, TCIFLUSH);

	if (!writeAll(request, request_length, timeout_us)) {
		return false;
	}

	uint8_t buffer[128] {};
	size_t total = 0;
	hrt_abstime start = hrt_absolute_time();

	while (hrt_elapsed_time(&start) < timeout_us && total < sizeof(buffer)) {
		const uint64_t elapsed = hrt_elapsed_time(&start);
		pollfd pfd{.fd = _fd, .events = POLLIN, .revents = 0};
		const int remaining_ms = static_cast<int>((timeout_us - elapsed + 999) / 1000);
		const int result = ::poll(&pfd, 1, remaining_ms);

		if (result < 0) {
			if (errno == EINTR) {
				continue;
			}

			return false;
		}

		if (result == 0 || !(pfd.revents & POLLIN)) {
			continue;
		}

		const ssize_t bytes = ::read(_fd, buffer + total, sizeof(buffer) - total);

		if (bytes < 0) {
			if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
				continue;
			}

			return false;
		}

		if (bytes == 0) {
			continue;
		}

		total += bytes;
		size_t offset = 0;
		dxl::StatusPacket parsed[3] {};
		const size_t parsed_count = dxl::parseStatusPackets(buffer, total, parsed, 3, offset);

		for (size_t i = 0; i < parsed_count; ++i) {
			if (parsed[i].id == expected_id) {
				reply = parsed[i];
				return true;
			}
		}

		if (offset > 0) {
			memmove(buffer, buffer + offset, total - offset);
			total -= offset;
		}
	}

	return false;
}

bool DxlArm::readServoRegs(uint8_t id, uint16_t address, uint16_t len, uint8_t *data_out,
			   uint8_t &dxl_error, int retries)
{
	if (len == 0 || len > 16 || data_out == nullptr) {
		return false;
	}

	uint8_t request[24] {};
	const size_t length = dxl::buildRead(id, address, len, request, sizeof(request));

	if (length == 0) {
		return false;
	}

	for (int attempt = 0; attempt < retries; ++attempt) {
		dxl::StatusPacket reply{};

		if (exchangeOne(id, request, length, reply, 30000) && reply.param_len == len) {
			dxl_error = reply.error;
			memcpy(data_out, reply.params, len);
			return true;
		}

		px4_usleep(3000);
	}

	return false;
}

bool DxlArm::writeServoUint8(uint8_t id, uint16_t address, uint8_t value, uint8_t &dxl_error,
			     bool require_reply, int retries)
{
	uint8_t request[24] {};
	const size_t length = dxl::buildWriteUint8(id, address, value, request, sizeof(request));

	if (length == 0) {
		return false;
	}

	if (!require_reply) {
		tcflush(_fd, TCIFLUSH);
		return writeAll(request, length, 30000);
	}

	for (int attempt = 0; attempt < retries; ++attempt) {
		dxl::StatusPacket reply{};

		if (exchangeOne(id, request, length, reply, 30000)) {
			dxl_error = reply.error;
			return true;
		}

		px4_usleep(5000);
	}

	return false;
}

bool DxlArm::probeServo(uint8_t id, BenchServoInfo &info)
{
	info = BenchServoInfo{};
	info.id = id;

	uint8_t cfg[4] {};
	uint8_t err1 = 0;

	if (!readServoRegs(id, dxl::BAUD_RATE_ADDRESS, 4, cfg, err1, 2)) {
		return false;
	}

	uint8_t prof[8] {};
	uint8_t err2 = 0;
	const bool prof_ok = readServoRegs(id, dxl::PROFILE_ACCELERATION_ADDRESS, 8, prof, err2, 2);

	info.ok = true;
	info.found_baud = _active_baud;
	info.dxl_error = static_cast<uint8_t>(err1 | err2);
	info.baud_code = cfg[0];
	info.rtd = cfg[1];
	info.op_mode = cfg[3];

	if (prof_ok) {
		info.prof_acc = dxl::decodeUint32(prof, 4);
		info.prof_vel = dxl::decodeUint32(prof + 4, 4);
	}

	return true;
}

void DxlArm::executeBenchOp()
{
	if (_bench_state.load() != BENCH_PENDING) {
		return;
	}

	static constexpr int32_t kCandidateBauds[3] = {57600, 115200, 1000000};
	const int32_t saved_baud = _active_baud;
	uint8_t ids[3];

	for (uint8_t i = 0; i < 3; ++i) {
		ids[i] = static_cast<uint8_t>(servoId(i));
		_bench_result.servos[i].id = ids[i];
	}

	if (_bench_op == BENCH_OP_PROBE) {
		bool all_ok = true;

		if (_bench_target_baud > 0) {
			if (configureBaud(_bench_target_baud)) {
				px4_usleep(20000);

				for (uint8_t i = 0; i < 3; ++i) {
					all_ok &= probeServo(ids[i], _bench_result.servos[i]);
				}

			} else {
				all_ok = false;
			}

			configureBaud(saved_baud);

		} else {
			for (uint8_t i = 0; i < 3; ++i) {
				probeServo(ids[i], _bench_result.servos[i]);
			}

			for (int b = 0; b < 3; ++b) {
				const int32_t baud = kCandidateBauds[b];

				if (baud == saved_baud) {
					continue;
				}

				bool any_missing = false;

				for (uint8_t i = 0; i < 3; ++i) {
					any_missing |= !_bench_result.servos[i].ok;
				}

				if (!any_missing) {
					break;
				}

				if (configureBaud(baud)) {
					px4_usleep(20000);

					for (uint8_t i = 0; i < 3; ++i) {
						if (!_bench_result.servos[i].ok) {
							probeServo(ids[i], _bench_result.servos[i]);
						}
					}
				}
			}

			configureBaud(saved_baud);

			for (uint8_t i = 0; i < 3; ++i) {
				all_ok &= _bench_result.servos[i].ok;
			}
		}

		_bench_result.overall_ok = all_ok;
		snprintf(_bench_result.message, sizeof(_bench_result.message),
			 all_ok ? "probe complete (active baud=%ld)" : "probe incomplete: missing servo(s)",
			 static_cast<long>(_active_baud));
		_bench_state.store(BENCH_DONE);
		return;
	}

	if (_bench_op == BENCH_OP_SET_BAUD) {
		vehicle_status_s vs{};

		if (_vehicle_status_sub.copy(&vs) && vs.arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
			_bench_result.overall_ok = false;
			snprintf(_bench_result.message, sizeof(_bench_result.message),
				 "Refused: vehicle is armed");
			_bench_state.store(BENCH_DONE);
			return;
		}

		const int32_t target_baud = _bench_target_baud;
		const int32_t rtd = _bench_rtd;
		uint8_t target_code = 0;

		if (!dxl::baudToCode(target_baud, target_code)) {
			_bench_result.overall_ok = false;
			snprintf(_bench_result.message, sizeof(_bench_result.message),
				 "Unsupported target baud %ld", static_cast<long>(target_baud));
			_bench_state.store(BENCH_DONE);
			return;
		}

		// Pre-check: locate all 3 servos before writing any EEPROM register.
		bool found_at_old[3] {};
		bool found_at_target[3] {};
		bool any_old = false;
		bool any_target = false;

		for (uint8_t i = 0; i < 3; ++i) {
			if (probeServo(ids[i], _bench_result.servos[i])) {
				found_at_old[i] = true;
				any_old = true;
			}
		}

		if (target_baud != saved_baud) {
			bool missing = false;

			for (uint8_t i = 0; i < 3; ++i) {
				missing |= !found_at_old[i];
			}

			if (missing && configureBaud(target_baud)) {
				px4_usleep(20000);

				for (uint8_t i = 0; i < 3; ++i) {
					if (!found_at_old[i] && probeServo(ids[i], _bench_result.servos[i])) {
						found_at_target[i] = true;
						any_target = true;
					}
				}
			}
		}

		for (uint8_t i = 0; i < 3; ++i) {
			if (!found_at_old[i] && !found_at_target[i]) {
				configureBaud(saved_baud);
				_bench_result.overall_ok = false;
				snprintf(_bench_result.message, sizeof(_bench_result.message),
					 "Aborted before write: ID %u not found at %ld or %ld",
					 static_cast<unsigned>(ids[i]),
					 static_cast<long>(saved_baud),
					 static_cast<long>(target_baud));
				_bench_state.store(BENCH_DONE);
				return;
			}
		}

		// Write servos located at saved_baud.
		if (any_old) {
			configureBaud(saved_baud);
			px4_usleep(20000);

			for (uint8_t i = 0; i < 3; ++i) {
				if (!found_at_old[i]) {
					continue;
				}

				uint8_t dxl_err = 0;
				writeServoUint8(ids[i], dxl::TORQUE_ENABLE_ADDRESS, 0, dxl_err, false, 1);
				px4_usleep(20000);
				_torque_ready = false;

				if (rtd >= 0) {
					writeServoUint8(ids[i], dxl::RETURN_DELAY_TIME_ADDRESS,
							static_cast<uint8_t>(rtd), dxl_err, false, 1);
					px4_usleep(25000);
				}

				if (target_baud != saved_baud) {
					writeServoUint8(ids[i], dxl::BAUD_RATE_ADDRESS,
							target_code, dxl_err, false, 1);
					px4_usleep(30000);
				}
			}
		}

		configureBaud(target_baud);
		px4_usleep(50000);

		// Update RTD for servos that were already at target_baud.
		if (any_target && rtd >= 0) {
			for (uint8_t i = 0; i < 3; ++i) {
				if (!found_at_target[i]) {
					continue;
				}

				uint8_t dxl_err = 0;
				writeServoUint8(ids[i], dxl::TORQUE_ENABLE_ADDRESS, 0, dxl_err, false, 1);
				px4_usleep(20000);
				_torque_ready = false;

				writeServoUint8(ids[i], dxl::RETURN_DELAY_TIME_ADDRESS,
						static_cast<uint8_t>(rtd), dxl_err, false, 1);
				px4_usleep(25000);
			}
		}

		// Verify all 3 servos at target_baud.
		bool verified = true;

		for (uint8_t i = 0; i < 3; ++i) {
			BenchServoInfo &s = _bench_result.servos[i];
			const bool ok = probeServo(ids[i], s);
			const bool rtd_ok = (rtd < 0) || (s.rtd == static_cast<uint8_t>(rtd));
			verified &= ok && s.dxl_error == 0 && s.baud_code == target_code && rtd_ok;
		}

		_read_errors = 0;
		_write_errors = 0;
		_feedback_sequence = 0;
		_feedback_period_us = 0;
		_last_valid_feedback = 0;
		_feedback_valid = false;
		_torque_ready = false;

		_bench_result.overall_ok = verified;
		snprintf(_bench_result.message, sizeof(_bench_result.message),
			 verified ? "set_baud OK: active baud=%ld (save DXL_ARM_BAUD after testing)"
				  : "set_baud VERIFY FAILED at active baud=%ld",
			 static_cast<long>(_active_baud));
		_bench_state.store(BENCH_DONE);
		return;
	}

	_bench_result.overall_ok = false;
	_bench_state.store(BENCH_DONE);
}

bool DxlArm::readFeedback()
{
	uint8_t ids[3];

	for (uint8_t i = 0; i < 3; ++i) {
		ids[i] = static_cast<uint8_t>(servoId(i));
	}

	uint8_t request[32] {};
	const size_t request_length = dxl::buildSyncRead(ids, dxl::PRESENT_POSITION_ADDRESS, 4,
				      request, sizeof(request));
	const hrt_abstime start = hrt_absolute_time();
	dxl::StatusPacket replies[3] {};
	const int count = exchange(request, request_length, replies, 30000);
	_read_latency_us = hrt_elapsed_time(&start);
	bool valid = count == 3;
	int32_t raw[3] {};
	uint8_t errors[3] {};
	bool seen[3] {};

	for (int i = 0; i < count; ++i) {
		for (uint8_t joint = 0; joint < 3; ++joint) {
			if (replies[i].id == ids[joint]) {
				seen[joint] = replies[i].param_len == 4;
				errors[joint] = replies[i].error;
				raw[joint] = static_cast<int32_t>(dxl::decodeUint32(replies[i].params, 4));
				valid &= seen[joint] && errors[joint] == 0 && raw[joint] >= 0 && raw[joint] <= 4095;
			}
		}
	}

	for (uint8_t i = 0; i < 3; ++i) {
		valid &= seen[i];
	}

	const hrt_abstime now = hrt_absolute_time();

	if (!valid) {
		++_read_errors;
		_feedback_valid = false;
		_torque_ready = false;
		return false;
	}

	if (_last_valid_feedback > 0) {
		_feedback_period_us = now - _last_valid_feedback;
	}

	for (uint8_t i = 0; i < 3; ++i) {
		_raw_positions[i] = raw[i];
		_dxl_errors[i] = errors[i];
		_q_actual[i] = dxl::countsToRadians(raw[i], zeroCount(i), direction(i));
	}

	_feedback_valid = true;
	_last_valid_feedback = now;
	return true;
}

bool DxlArm::writeGoals(const float positions[3])
{
	uint8_t ids[3];
	int32_t raw[3];

	for (uint8_t i = 0; i < 3; ++i) {
		ids[i] = servoId(i);
		const float limited = fminf(_param_q_max.get(), fmaxf(_param_q_min.get(), positions[i]));
		raw[i] = dxl::radiansToCounts(limited, zeroCount(i), direction(i));
		raw[i] = raw[i] < 0 ? 0 : raw[i] > 4095 ? 4095 : raw[i];
	}

	uint8_t request[48] {};
	const size_t length = dxl::buildSyncWritePositions(ids, raw, request, sizeof(request));

	if (!writeAll(request, length, 30000)) {
		++_write_errors;
		_torque_ready = false;
		return false;
	}

	return true;
}

bool DxlArm::setTorque(bool enabled)
{
	uint8_t ids[3];

	for (uint8_t i = 0; i < 3; ++i) {
		ids[i] = servoId(i);
	}

	uint8_t request[32] {};
	const size_t length = dxl::buildSyncWriteTorque(ids, enabled, request, sizeof(request));
	return writeAll(request, length, 30000);
}

bool DxlArm::ensureTorque()
{
	if (_torque_ready) {
		return true;
	}

	if (!setTorque(true)) {
		++_write_errors;
		_torque_ready = false;
		return false;
	}

	_torque_ready = true;
	return true;
}

void DxlArm::publishFeedback(bool valid, hrt_abstime timestamp)
{
	delta_arm_state_s state{};
	state.timestamp = hrt_absolute_time();
	state.timestamp_sample = timestamp;
	state.sequence = ++_feedback_sequence;
	state.valid = valid;

	if (valid) {
		for (uint8_t i = 0; i < 3; ++i) {
			state.q_actual[i] = _q_actual[i];
		}
	}

	_delta_arm_state_pub.publish(state);
}

void DxlArm::publishStatus(hrt_abstime timestamp)
{
	dxl_arm_status_s status{};
	status.timestamp = timestamp;
	if (_external_gate.authorized() && _external_gate.active()) {
		status.state = dxl_arm_status_s::STATE_EXTERNAL;

	} else if (_random_trajectory.active()) {
		status.state = dxl_arm_status_s::STATE_RANDOM;

	} else if (_external_gate.authorized()) {
		status.state = dxl_arm_status_s::STATE_HOLD;

	} else {
		status.state = static_cast<uint8_t>(_command_mode);
	}
	status.torque_initialized = _torque_ready;
	status.feedback_valid = _feedback_valid;
	status.trajectory_active = _random_trajectory.active();
	status.trajectory_sample = _random_trajectory.sampleIndex();
	status.rc_mode = static_cast<uint8_t>(_rc_mode);
	status.feedback_sequence = _feedback_sequence;
	status.feedback_period_us = _feedback_period_us;
	status.read_latency_us = _read_latency_us;
	status.read_errors = _read_errors;
	status.write_errors = _write_errors;

	for (uint8_t i = 0; i < 3; ++i) {
		status.raw_position[i] = _raw_positions[i];
		status.q_actual[i] = _q_actual[i];
		status.q_target[i] = _q_target[i];
		status.dxl_error[i] = _dxl_errors[i];
	}

	_dxl_arm_status_pub.publish(status);
}

void DxlArm::updateRc(hrt_abstime timestamp)
{
	auto invalidate = [&](bool revoke_external) {
		_rc_mode = dxl::RcMode::UNKNOWN;

		if (revoke_external) {
			_external_gate.setAuthorized(false);
		}
	};

	if (_param_rc_channel.get() <= 0) {
		invalidate(false);
		return;
	}

	if (_input_rc_sub.update(&_input_rc)) {
		_input_rc_seen = true;
	}

	if (!_input_rc_seen || timestamp - _input_rc.timestamp_last_signal >= 500000
	    || _input_rc.rc_lost || _input_rc.rc_failsafe) {
		invalidate(true);
		return;
	}

	const int channel = _param_rc_channel.get();

	if (channel <= 0 || channel > _input_rc.channel_count || channel > input_rc_s::RC_INPUT_MAX_CHANNELS) {
		invalidate(true);
		return;
	}

	const dxl::RcMode mode = dxl::rcModeFromChannel(_input_rc.values[channel - 1]);

	if (mode == dxl::RcMode::UNKNOWN) {
		invalidate(true);
		return;
	}

	if (mode == _rc_mode) {
		return;
	}

	_rc_mode = mode;

	switch (mode) {
	case dxl::RcMode::CENTER:
		requestCommand(Command::CENTER);
		break;

	case dxl::RcMode::UP:
		requestCommand(_param_up_mode.get() == 0 ? Command::RANDOM : Command::EXTERNAL);
		break;

	case dxl::RcMode::DOWN:
		requestCommand(Command::DOWN);
		break;

	case dxl::RcMode::UNKNOWN:
		break;
	}
}

bool DxlArm::requestCommand(Command command)
{
	if (command != Command::EXTERNAL) {
		_external_gate.setAuthorized(false);
	}

	if (command == Command::RANDOM) {
		if (!_random_trajectory.start(hrt_absolute_time())) {
			return false;
		}

		for (uint8_t i = 0; i < 3; ++i) {
			_q_target[i] = dxl::RANDOM_TRAJECTORY_Q[0][i];
		}

		_command_mode = dxl::RcMode::UP;
		_torque_requested = true;
		_next_command = 0;
		PX4_INFO("Random trajectory started: 3001 samples at 50 Hz");
		return true;
	}

	if (_random_trajectory.active()) {
		_random_trajectory.stop();
		PX4_INFO("Random trajectory stopped");
	}

	if (command == Command::HOLD) {
		_command_mode = dxl::RcMode::UNKNOWN;
		_torque_requested = true;
		return true;
	}

	if (command == Command::EXTERNAL) {
		const bool was_authorized = _external_gate.authorized();
		_external_gate.setAuthorized(true);
		_command_mode = dxl::RcMode::UP;
		_torque_requested = true;
		if (!was_authorized) {
			PX4_INFO("External Delta arm command mode authorized");
		}
		return true;
	}

	dxl::RcMode mode = dxl::RcMode::UNKNOWN;

	switch (command) {
	case Command::CENTER:
		mode = dxl::RcMode::CENTER;
		break;

	case Command::RAISE:
		mode = dxl::RcMode::UP;
		break;

	case Command::DOWN:
		mode = dxl::RcMode::DOWN;
		break;

	default:
		return false;
	}

	float angle = 0.0f;

	if (!dxl::angleForMode(mode, _param_q_min.get(), _param_q_max.get(), angle)) {
		return false;
	}

	for (uint8_t i = 0; i < 3; ++i) {
		_q_target[i] = angle;
	}

	_command_mode = mode;
	_torque_requested = true;
	return true;
}

void DxlArm::updateExternalCommand(hrt_abstime timestamp)
{
	delta_arm_command_s cmd{};

	while (_delta_arm_command_sub.update(&cmd)) {
		_external_gate.onCommand(timestamp, cmd.mode, cmd.q_target, _param_q_min.get(), _param_q_max.get(), _q_target);
	}

	const hrt_abstime timeout_us = static_cast<hrt_abstime>(_param_ext_timeout.get()) * 1000;
	_external_gate.checkTimeout(timestamp, timeout_us);
}

void DxlArm::processRequests()
{
	const int command = _requested_command.load();

	if (command != Command::NONE) {
		_requested_command.store(Command::NONE);
		requestCommand(static_cast<Command>(command));
	}
}

void DxlArm::run()
{
	if (!openPort()) {
		return;
	}

	requestCommand(Command::DOWN);
	PX4_INFO("Dynamixel driver running on TELEM1 (baud=%ld)", static_cast<long>(_active_baud));

	hrt_abstime now = hrt_absolute_time();
	hrt_abstime next_feedback = now;
	hrt_abstime next_status = now;

	while (!should_exit()) {
		if (_bench_state.load() == BENCH_PENDING) {
			executeBenchOp();
			next_feedback = hrt_absolute_time();
			_next_command = next_feedback;
			continue;
		}

		now = hrt_absolute_time();

		if (_parameter_update_sub.updated()) {
			updateParams();
		}

		updateRc(now);

		if (now >= next_feedback) {
			const bool valid = readFeedback();
			const hrt_abstime fb_now = hrt_absolute_time();
			publishFeedback(valid, fb_now);
			const hrt_abstime fb_period = 1000000 / _param_feedback_rate.get();

			if (next_feedback == 0 || fb_now >= next_feedback + fb_period) {
				next_feedback = fb_now + fb_period;

			} else {
				next_feedback += fb_period;
			}
		}

		processRequests();
		now = hrt_absolute_time();
		updateExternalCommand(now);

		if (_random_trajectory.active()) {
			_random_trajectory.update(now, _q_target);

			if (!_random_trajectory.active()) {
				_command_mode = dxl::RcMode::UNKNOWN;
				PX4_INFO("Random trajectory complete; holding the final target");
			}
		}

		if (_torque_requested && ensureTorque() && now >= _next_command) {
			writeGoals(_q_target);
			const hrt_abstime period = 1000000 / _param_command_rate.get();

			if (_next_command == 0 || now >= _next_command + period) {
				_next_command = now + period;

			} else {
				_next_command += period;
			}
		}

		if (now >= next_status) {
			publishStatus(now);
			next_status = now + 100000;
		}

		px4_usleep(1000);
	}

	closePort();
}

const char *DxlArm::stateName() const
{
	if (_external_gate.authorized() && _external_gate.active()) {
		return "external";
	}

	if (_random_trajectory.active()) {
		return "random";
	}

	if (_external_gate.authorized()) {
		return "hold";
	}

	switch (_command_mode) {
	case dxl::RcMode::UNKNOWN: return "hold";
	case dxl::RcMode::UP: return "raise";
	case dxl::RcMode::CENTER: return "center";
	case dxl::RcMode::DOWN: return "down";
	}

	return "unknown";
}

int DxlArm::print_status()
{
	PX4_INFO("state: %s, baud: %ld, feedback: %s, torque: %s", stateName(),
		 static_cast<long>(_active_baud), _feedback_valid ? "valid" : "invalid",
		 _torque_ready ? "enabled" : "not initialized");
	PX4_INFO("trajectory sample: %lu", (unsigned long)_random_trajectory.sampleIndex());
	PX4_INFO("sequence: %lu, period: %lu us, read latency: %lu us", (unsigned long)_feedback_sequence,
		 (unsigned long)_feedback_period_us, (unsigned long)_read_latency_us);
	PX4_INFO("read errors: %lu, write errors: %lu, RC mode: %d", (unsigned long)_read_errors,
		 (unsigned long)_write_errors, static_cast<int>(_rc_mode));
	PX4_INFO("external: %s, active: %s", _external_gate.authorized() ? "authorized" : "blocked",
		 _external_gate.active() ? "yes" : "no");
	return PX4_OK;
}

extern "C" __EXPORT int dxl_arm_main(int argc, char *argv[])
{
	return ModuleBase::main(DxlArm::desc, argc, argv);
}
