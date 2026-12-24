#pragma once

#include "dxl_external.hpp"
#include "dxl_protocol.hpp"
#include "dxl_rc.hpp"
#include "dxl_trajectory.hpp"

#include <px4_platform_common/atomic.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>

#include <drivers/drv_hrt.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/delta_arm_command.h>
#include <uORB/topics/delta_arm_state.h>
#include <uORB/topics/dxl_arm_status.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_status.h>

class DxlArm : public ModuleBase, public ModuleParams
{
public:
	DxlArm();
	~DxlArm() override;

	static Descriptor desc;
	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	static int run_trampoline(int argc, char *argv[]);

	void run() override;
	int print_status() override;

private:
	enum Command : int {
		NONE = 0,
		CENTER = 1,
		RAISE = 2,
		DOWN = 3,
		HOLD = 4,
		RANDOM = 5,
		EXTERNAL = 6,
	};

	enum BenchOp : int {
		BENCH_OP_NONE = 0,
		BENCH_OP_PROBE = 1,
		BENCH_OP_SET_BAUD = 2,
	};

	enum BenchState : int {
		BENCH_IDLE = 0,
		BENCH_PENDING = 1,
		BENCH_DONE = 2,
	};

	struct BenchServoInfo {
		bool ok{false};
		uint8_t id{0};
		int32_t found_baud{0};
		uint8_t dxl_error{0};
		uint8_t baud_code{0};
		uint8_t rtd{0};
		uint8_t op_mode{0};
		uint32_t prof_acc{0};
		uint32_t prof_vel{0};
	};

	struct BenchResult {
		BenchServoInfo servos[3] {};
		bool overall_ok{false};
		char message[96] {};
	};

	bool openPort();
	bool configureBaud(int32_t baud);
	void closePort();
	bool validConfiguration() const;
	int servoId(uint8_t index) const;
	int zeroCount(uint8_t index) const;
	int direction(uint8_t index) const;

	bool writeAll(const uint8_t *data, size_t length, uint32_t timeout_us);
	int exchange(const uint8_t *request, size_t request_length, dxl::StatusPacket replies[3],
		     uint32_t timeout_us);
	bool exchangeOne(uint8_t expected_id, const uint8_t *request, size_t request_length,
			 dxl::StatusPacket &reply, uint32_t timeout_us);
	bool readServoRegs(uint8_t id, uint16_t address, uint16_t len, uint8_t *data_out,
			   uint8_t &dxl_error, int retries = 3);
	bool writeServoUint8(uint8_t id, uint16_t address, uint8_t value, uint8_t &dxl_error,
			     bool require_reply = true, int retries = 3);
	bool probeServo(uint8_t id, BenchServoInfo &info);
	void executeBenchOp();
	int submitBenchOp(BenchOp op, int32_t target_baud, int32_t rtd);

	bool readFeedback();
	bool writeGoals(const float positions[3]);
	bool setTorque(bool enabled);
	bool ensureTorque();

	void publishFeedback(bool valid, hrt_abstime timestamp);
	void publishStatus(hrt_abstime timestamp);
	void updateRc(hrt_abstime timestamp);
	void updateExternalCommand(hrt_abstime timestamp);
	void processRequests();
	bool requestCommand(Command command);
	const char *stateName() const;

	int _fd{-1};
	int32_t _active_baud{57600};
	px4::atomic<int> _requested_command{Command::NONE};

	px4::atomic<int> _bench_state{BENCH_IDLE};
	BenchOp _bench_op{BENCH_OP_NONE};
	int32_t _bench_target_baud{0};
	int32_t _bench_rtd{-1};
	BenchResult _bench_result{};

	float _q_actual[3] {};
	float _q_target[3] {};
	int32_t _raw_positions[3] {};
	bool _feedback_valid{false};
	bool _torque_ready{false};
	bool _torque_requested{false};
	uint32_t _feedback_sequence{0};
	uint32_t _read_latency_us{0};
	uint32_t _feedback_period_us{0};
	uint32_t _read_errors{0};
	uint32_t _write_errors{0};
	uint8_t _dxl_errors[3] {};
	hrt_abstime _last_valid_feedback{0};

	input_rc_s _input_rc{};
	bool _input_rc_seen{false};
	dxl::RcMode _rc_mode{dxl::RcMode::UNKNOWN};
	dxl::RcMode _command_mode{dxl::RcMode::UNKNOWN};
	dxl::RandomTrajectory _random_trajectory;
	dxl::ExternalCommandGate _external_gate;
	hrt_abstime _next_command{0};

	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	uORB::Subscription _delta_arm_command_sub{ORB_ID(delta_arm_command)};
	uORB::Subscription _input_rc_sub{ORB_ID(input_rc)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Publication<delta_arm_state_s> _delta_arm_state_pub{ORB_ID(delta_arm_state)};
	uORB::Publication<dxl_arm_status_s> _dxl_arm_status_pub{ORB_ID(dxl_arm_status)};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::DXL_ARM_BAUD>) _param_baud,
		(ParamInt<px4::params::DXL_ID1>) _param_id1,
		(ParamInt<px4::params::DXL_ID2>) _param_id2,
		(ParamInt<px4::params::DXL_ID3>) _param_id3,
		(ParamInt<px4::params::DXL_ZERO1>) _param_zero1,
		(ParamInt<px4::params::DXL_ZERO2>) _param_zero2,
		(ParamInt<px4::params::DXL_ZERO3>) _param_zero3,
		(ParamInt<px4::params::DXL_SIGN1>) _param_sign1,
		(ParamInt<px4::params::DXL_SIGN2>) _param_sign2,
		(ParamInt<px4::params::DXL_SIGN3>) _param_sign3,
		(ParamFloat<px4::params::DXL_Q_MIN>) _param_q_min,
		(ParamFloat<px4::params::DXL_Q_MAX>) _param_q_max,
		(ParamInt<px4::params::DXL_FB_HZ>) _param_feedback_rate,
		(ParamInt<px4::params::DXL_CMD_HZ>) _param_command_rate,
		(ParamInt<px4::params::DXL_RC_CHANNEL>) _param_rc_channel,
		(ParamInt<px4::params::DXL_UP_MODE>) _param_up_mode,
		(ParamInt<px4::params::DXL_EXT_TIMEOUT>) _param_ext_timeout
	)
};
