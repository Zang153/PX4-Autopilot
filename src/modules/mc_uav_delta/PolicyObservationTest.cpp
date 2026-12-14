#include <gtest/gtest.h>

#include <rl_tools/operations/cpu.h>
#include <rl_tools/nn/layers/dense/operations_generic.h>
#include <rl_tools/nn/layers/gru/operations_generic.h>
#include <rl_tools/nn_models/sequential/operations_generic.h>

#include "policy/observation.hpp"
#undef OK
#include "policy/policy.hpp"
#include "policy/executor.hpp"
#include "policy/scheduling.hpp"
#include "policy/action_filter.hpp"

#include <math.h>

using namespace mc_uav_delta;

TEST(PolicyObservationTest, NetworkContract)
{
	EXPECT_EQ(policy::TYPE::INPUT_SHAPE::LAST, 25u);
	EXPECT_EQ(policy::TYPE::OUTPUT_SHAPE::LAST, 4u);
	EXPECT_EQ(policy::layer_2::CONFIG::ACTIVATION_FUNCTION,
		  rl_tools::nn::activation_functions::ActivationFunction::TANH);
}

TEST(PolicyObservationTest, IdentityObservationAndRawDelta)
{
	UavState state{};
	state.attitude[0] = 1.0f;
	UavTarget target{};
	const float previous_action[POLICY_ACTION_DIM] = {0.1f, -0.2f, 0.3f, -0.4f};
	const float q_actual[DELTA_OBSERVATION_DIM] = {-4.0f, 2.0f, 8.0f};

	const auto observation = buildPolicyObservation(state, target, previous_action, q_actual);
	float flattened[POLICY_OBSERVATION_DIM];
	flattenObservation(observation, previous_action, flattened);

	const float expected_rotation[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};

	for (int i = 0; i < 3; ++i) {
		EXPECT_FLOAT_EQ(flattened[i], 0.0f);
		EXPECT_FLOAT_EQ(flattened[12 + i], 0.0f);
		EXPECT_FLOAT_EQ(flattened[15 + i], 0.0f);
	}

	for (int i = 0; i < 9; ++i) {
		EXPECT_FLOAT_EQ(flattened[3 + i], expected_rotation[i]);
	}

	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(flattened[18 + i], previous_action[i]);
	}

	for (uint32_t i = 0; i < DELTA_OBSERVATION_DIM; ++i) {
		EXPECT_FLOAT_EQ(flattened[22 + i], q_actual[i]);
	}
}

TEST(PolicyObservationTest, TargetYawRotationAndRaptorClipping)
{
	constexpr float pi = 3.14159265358979323846f;
	UavState state{};
	state.position[0] = 2.0f;
	state.linear_velocity[0] = 2.0f;
	state.attitude[0] = 1.0f;
	state.angular_velocity[0] = 0.1f;
	state.angular_velocity[1] = 0.2f;
	state.angular_velocity[2] = 0.3f;
	UavTarget target{};
	target.yaw = pi / 2.0f;
	const float previous_action[POLICY_ACTION_DIM] = {};
	const float q_actual[DELTA_OBSERVATION_DIM] = {};

	const auto observation = buildPolicyObservation(state, target, previous_action, q_actual);

	EXPECT_NEAR(observation.position[0], 0.0f, 1e-6f);
	EXPECT_NEAR(observation.position[1], 0.5f, 1e-6f);
	EXPECT_NEAR(observation.position[2], 0.0f, 1e-6f);
	EXPECT_NEAR(observation.linear_velocity[0], 0.0f, 1e-6f);
	EXPECT_NEAR(observation.linear_velocity[1], 1.0f, 1e-6f);
	EXPECT_NEAR(observation.linear_velocity[2], 0.0f, 1e-6f);
	EXPECT_NEAR(observation.orientation[0], sqrtf(0.5f), 1e-6f);
	EXPECT_NEAR(observation.orientation[1], 0.0f, 1e-6f);
	EXPECT_NEAR(observation.orientation[2], 0.0f, 1e-6f);
	EXPECT_NEAR(observation.orientation[3], sqrtf(0.5f), 1e-6f);
	EXPECT_FLOAT_EQ(observation.angular_velocity[0], 0.1f);
	EXPECT_FLOAT_EQ(observation.angular_velocity[1], -0.2f);
	EXPECT_FLOAT_EQ(observation.angular_velocity[2], -0.3f);
}

TEST(PolicyObservationTest, ActionHistoryAverageAndNativeReset)
{
	ActionHistory history;
	history.setMode(PreviousActionMode::RunningMean);
	history.reset();
	EXPECT_EQ(history.mode(), PreviousActionMode::RunningMean);
	const float first[POLICY_ACTION_DIM] = {1.0f, 0.0f, -1.0f, 0.5f};
	const float second[POLICY_ACTION_DIM] = {0.0f, 1.0f, 0.0f, -0.5f};
	const float third[POLICY_ACTION_DIM] = {1.0f, 1.0f, 1.0f, 1.0f};

	history.update(first);
	EXPECT_EQ(history.stepsSinceNative(), 0u);
	history.complete(false);
	history.update(second);
	EXPECT_EQ(history.stepsSinceNative(), 1u);
	EXPECT_FLOAT_EQ(history.mean()[0], 0.5f);
	EXPECT_FLOAT_EQ(history.mean()[1], 0.5f);
	EXPECT_FLOAT_EQ(history.mean()[2], -0.5f);
	EXPECT_FLOAT_EQ(history.mean()[3], 0.0f);

	history.complete(false);
	history.update(third);
	EXPECT_NEAR(history.mean()[0], 2.0f / 3.0f, 1e-6f);
	EXPECT_NEAR(history.mean()[1], 2.0f / 3.0f, 1e-6f);
	EXPECT_NEAR(history.mean()[2], 0.0f, 1e-6f);
	EXPECT_NEAR(history.mean()[3], 1.0f / 3.0f, 1e-6f);

	history.complete(true);
	EXPECT_EQ(history.stepsSinceNative(), 0u);
	history.update(second);
	EXPECT_FLOAT_EQ(history.mean()[0], second[0]);
	EXPECT_FLOAT_EQ(history.mean()[1], second[1]);
	EXPECT_FLOAT_EQ(history.mean()[2], second[2]);
	EXPECT_FLOAT_EQ(history.mean()[3], second[3]);

	history.reset();
	EXPECT_EQ(history.stepsSinceNative(), 0u);

	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], 0.0f);
	}
}

TEST(PolicyObservationTest, ActionHistoryHoldNativeLocksAcrossIntermediateSteps)
{
	ActionHistory history;
	EXPECT_EQ(history.mode(), PreviousActionMode::HoldNative);
	history.reset();

	const float zero[POLICY_ACTION_DIM] = {0.0f, 0.0f, 0.0f, 0.0f};
	const float native0[POLICY_ACTION_DIM] = {0.2f, -0.4f, 0.6f, -0.8f};
	const float inter1[POLICY_ACTION_DIM] = {0.9f, 0.9f, -0.9f, 0.9f};
	const float inter2[POLICY_ACTION_DIM] = {-0.7f, 0.5f, 0.3f, -0.1f};
	const float inter3[POLICY_ACTION_DIM] = {1.0f, -1.0f, 1.0f, -1.0f};
	const float native1[POLICY_ACTION_DIM] = {-0.25f, 0.5f, -0.75f, 0.125f};

	// Step k=0 (NATIVE): sees reset zeros.
	history.update(zero);
	EXPECT_EQ(history.stepsSinceNative(), 0u);
	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], 0.0f);
	}
	history.complete(true);
	EXPECT_EQ(history.stepsSinceNative(), 0u);

	// Step k=1 (INTERMEDIATE #1): latches native0 (k=0's output).
	history.update(native0);
	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], native0[i]);
	}
	history.complete(false);

	// Steps k=2, 3 (INTERMEDIATE #2, #3) and k=4 (next NATIVE): ignore inter1..3 and keep native0 locked.
	history.update(inter1);
	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], native0[i]);
	}
	history.complete(false);

	history.update(inter2);
	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], native0[i]);
	}
	history.complete(false);

	history.update(inter3);
	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], native0[i]);
	}
	history.complete(true);
	EXPECT_EQ(history.stepsSinceNative(), 0u);

	// Step k=5 (INTERMEDIATE #1 of window 2): latches native1 (k=4's output).
	history.update(native1);
	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], native1[i]);
	}

	// Reset zeroes the held action while preserving the configured mode.
	history.reset();
	EXPECT_EQ(history.mode(), PreviousActionMode::HoldNative);
	for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
		EXPECT_FLOAT_EQ(history.mean()[i], 0.0f);
	}
}

TEST(PolicyObservationTest, PolicyExecutorHoldNativeEndToEnd)
{
	using DEVICE = rl_tools::devices::DefaultCPU;
	using TI = typename DEVICE::index_t;
	using RNG = typename DEVICE::SPEC::RANDOM::ENGINE<>;
	using ACTOR_BATCH = policy::TYPE::template CHANGE_BATCH_SIZE<TI, 1>;
	using POLICY = typename ACTOR_BATCH::template CHANGE_CAPABILITY<rl_tools::nn::capability::Forward<false, false>>;
	using TYPE_POLICY = typename POLICY::TYPE_POLICY;
	using SPEC = PolicyExecutorSpecification<TYPE_POLICY, TI, uint64_t, POLICY,
	      2500000ULL, 10000000ULL, true, 4, true,
	      rl_tools::inference::executor::WarningLevelsDefault<TYPE_POLICY>, false>;

	static PolicyExecutor<SPEC> exec;
	static POLICY net;
	DEVICE device;
	RNG rng;
	rl_tools::init(device, rng, 0);
	rl_tools::init_weights(device, net, rng);

	exec.action_history.setMode(PreviousActionMode::HoldNative);
	exec.executor.force_sync_native = 4;
	exec.executor.force_sync_native_initialized = true;
	reset(device, exec, net, rng);

	UavState state{};
	state.attitude[0] = 1.0f;
	UavTarget target{};
	const float q_actual[DELTA_OBSERVATION_DIM] = {0.2f, 0.2f, 0.2f};
	float prev_action[POLICY_ACTION_DIM] = {};
	float latched_native[POLICY_ACTION_DIM] = {};

	for (uint64_t step = 0; step < 9; ++step) {
		// Vary angular velocity so intermediate outputs genuinely differ from native outputs.
		state.angular_velocity[0] = 0.1f * static_cast<float>(step);
		const auto obs = buildPolicyObservation(state, target, prev_action, q_actual);
		PolicyAction out{};
		const auto status = control(device, exec, (step + 1) * 2500000ULL, net, obs, out, rng);
		ASSERT_EQ(status.source, decltype(status.source)::CONTROL);

		for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
			const float fed = rl_tools::get(device, exec.executor.observation, 0, 18 + i);
			EXPECT_FLOAT_EQ(fed, latched_native[i]) << "step=" << step << " dim=" << i;
		}

		const bool is_native = (step % 4) == 0;
		EXPECT_EQ(status.step_type == decltype(status.step_type)::NATIVE, is_native);

		if (is_native) {
			for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
				latched_native[i] = out.action[i];
			}
		}

		for (uint32_t i = 0; i < POLICY_ACTION_DIM; ++i) {
			prev_action[i] = out.action[i];
		}
	}
}

TEST(ScheduleConfigTest, SampleModeComputesTwoStageDividers)
{
	struct Expected {
		int gyro;
		int policy;
		int imu_divider;
		int native_divider;
		int period_us;
	};
	const Expected cases[] = {
		{400, 400, 1, 4, 2500},
		{400, 200, 2, 2, 5000},
		{400, 100, 4, 1, 10000},
		{800, 100, 8, 1, 10000},
	};

	for (const auto &expected : cases) {
		ScheduleConfig config{};
		ASSERT_TRUE(makeScheduleConfig(expected.gyro, expected.policy, SchedulerMode::Sample, config));
		EXPECT_EQ(config.policy_rate_hz, expected.policy);
		EXPECT_EQ(config.imu_divider, expected.imu_divider);
		EXPECT_EQ(config.native_divider, expected.native_divider);
		EXPECT_EQ(config.period_us, expected.period_us);
	}
}

TEST(ScheduleConfigTest, ZeroPolicyRateFollowsGyro)
{
	ScheduleConfig config{};
	ASSERT_TRUE(makeScheduleConfig(500, 0, SchedulerMode::Sample, config));
	EXPECT_EQ(config.policy_rate_hz, 500);
	EXPECT_EQ(config.imu_divider, 1);
	EXPECT_EQ(config.native_divider, 5);
	EXPECT_EQ(config.period_us, 2000);
}

TEST(ScheduleConfigTest, TimerModeAllowsNonIntegralGyroRatio)
{
	ScheduleConfig config{};
	ASSERT_TRUE(makeScheduleConfig(500, 200, SchedulerMode::Timer, config));
	EXPECT_EQ(config.policy_rate_hz, 200);
	EXPECT_EQ(config.imu_divider, 1);
	EXPECT_EQ(config.native_divider, 2);
	EXPECT_EQ(config.period_us, 5000);
}

TEST(ScheduleConfigTest, RejectsInvalidRates)
{
	ScheduleConfig config{};
	EXPECT_FALSE(makeScheduleConfig(500, 200, SchedulerMode::Sample, config));
	EXPECT_FALSE(makeScheduleConfig(100, 200, SchedulerMode::Timer, config));
	EXPECT_FALSE(makeScheduleConfig(400, 150, SchedulerMode::Sample, config));
	EXPECT_FALSE(makeScheduleConfig(400, 150, SchedulerMode::Timer, config));
	EXPECT_FALSE(makeScheduleConfig(0, 100, SchedulerMode::Sample, config));
	EXPECT_FALSE(makeScheduleConfig(400, 330, SchedulerMode::Timer, config));
}

TEST(ActionMovingAverageTest, FourStepWindowPrefillsAndRotates)
{
	ActionMovingAverage filter;
	ASSERT_TRUE(filter.configure(4));
	const float first[POLICY_ACTION_DIM] = {1, 2, 3, 4};
	const float second[POLICY_ACTION_DIM] = {3, 4, 5, 6};
	const float third[POLICY_ACTION_DIM] = {-1, 0, 1, 2};
	const float fourth[POLICY_ACTION_DIM] = {0, 2, 4, 6};
	const float fifth[POLICY_ACTION_DIM] = {1, 1, 1, 1};
	float output[POLICY_ACTION_DIM] {};

	filter.push(first, output);

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(output[i], first[i]);
	}

	filter.push(second, output);
	filter.push(third, output);
	filter.push(fourth, output);
	const float expected_fourth[POLICY_ACTION_DIM] = {0.75f, 2.0f, 3.25f, 4.5f};

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(output[i], expected_fourth[i]);
	}

	filter.push(fifth, output);
	const float expected_fifth[POLICY_ACTION_DIM] = {0.75f, 1.75f, 2.75f, 3.75f};

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(output[i], expected_fifth[i]);
	}
}

TEST(ActionMovingAverageTest, TwoStepWindowAveragesConsecutiveActions)
{
	ActionMovingAverage filter;
	ASSERT_TRUE(filter.configure(2));
	const float first[POLICY_ACTION_DIM] = {1, 0, -1, 0.5f};
	const float second[POLICY_ACTION_DIM] = {0, 1, 0, -0.5f};
	const float third[POLICY_ACTION_DIM] = {1, 1, 1, 1};
	float output[POLICY_ACTION_DIM] {};

	filter.push(first, output);
	filter.push(second, output);
	const float expected_second[POLICY_ACTION_DIM] = {0.5f, 0.5f, -0.5f, 0};

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(output[i], expected_second[i]);
	}

	filter.push(third, output);
	const float expected_third[POLICY_ACTION_DIM] = {0.5f, 1, 0.5f, 0.25f};

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(output[i], expected_third[i]);
	}
}

TEST(ActionMovingAverageTest, OneStepWindowPassesThroughAndResetPrefills)
{
	ActionMovingAverage filter;
	ASSERT_TRUE(filter.configure(1));
	const float first[POLICY_ACTION_DIM] = {1, 2, 3, 4};
	const float second[POLICY_ACTION_DIM] = {-1, -2, -3, -4};
	float output[POLICY_ACTION_DIM] {};

	filter.push(first, output);
	filter.push(second, output);

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(output[i], second[i]);
	}

	filter.reset();
	filter.push(first, output);

	for (int i = 0; i < 4; ++i) {
		EXPECT_FLOAT_EQ(output[i], first[i]);
	}
}

TEST(PolicyObservationTest, DeltaValidityAndFreshness)
{
	const float valid[DELTA_OBSERVATION_DIM] = {-10.0f, 0.0f, 10.0f};
	EXPECT_TRUE(finiteDeltaAngles(valid));

	const float with_nan[DELTA_OBSERVATION_DIM] = {0.0f, NAN, 0.0f};
	EXPECT_FALSE(finiteDeltaAngles(with_nan));

	const float with_infinity[DELTA_OBSERVATION_DIM] = {0.0f, INFINITY, 0.0f};
	EXPECT_FALSE(finiteDeltaAngles(with_infinity));

	EXPECT_TRUE(deltaStateIsStale(false, false, 1000, 900, 100));
	EXPECT_TRUE(deltaStateIsStale(true, false, 1000, 900, 100));
	EXPECT_FALSE(deltaStateIsStale(true, true, 1000, 900, 100));
	EXPECT_FALSE(deltaStateIsStale(true, true, 1000, 950, 50));
	EXPECT_TRUE(deltaStateIsStale(true, true, 1001, 950, 50));
	EXPECT_TRUE(deltaStateIsStale(true, true, 900, 950, 50));
}
