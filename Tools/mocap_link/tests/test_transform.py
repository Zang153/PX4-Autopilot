import math

import numpy as np
import pytest

from mocap_link.models import PoseSample
from mocap_link.transform import convert_pose, position_residual, yaw_degrees_wxyz


def sample(position=(1, 2, 3), quaternion=(0, 0, 0, 1)):
    return PoseSample(
        sensor=0,
        source_time_us=123456,
        position_flu=tuple(float(v) for v in position),
        orientation_xyzw=tuple(float(v) for v in quaternion),
        arrival_monotonic_ns=1_000_000_000,
        received_wall_time_us=1_700_000_000_000_000,
    )


def test_identity_flu_pose_becomes_ned_frd():
    converted = convert_pose(sample())
    assert converted.position == (1.0, -2.0, -3.0)
    assert converted.orientation_wxyz == (1.0, 0.0, -0.0, -0.0)
    assert converted.source_time_us == 123456
    assert math.isnan(converted.velocity[0])


def test_flu_quaternion_matches_existing_matrix_convention():
    angle = math.pi / 2
    converted = convert_pose(sample(quaternion=(0, 0, math.sin(angle / 2), math.cos(angle / 2))))
    np.testing.assert_allclose(converted.orientation_wxyz, (math.cos(angle / 2), 0, 0, -math.sin(angle / 2)), atol=1e-12)


@pytest.mark.parametrize("quaternion", [(0, 0, 0, 0), (math.nan, 0, 0, 1)])
def test_invalid_quaternion_is_rejected(quaternion):
    with pytest.raises(ValueError):
        convert_pose(sample(quaternion=quaternion))


def test_non_finite_position_is_rejected():
    with pytest.raises(ValueError):
        convert_pose(sample(position=(1, math.inf, 3)))


def test_residual_rotates_lever_arm_into_ned():
    # EKF yaw +90 degrees maps body-forward to NED-east.
    ekf_q = (math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4))
    residual = position_residual(
        mocap_position=(1.0, 1.0, 0.0),
        ekf_position=(0.0, 0.0, 0.0),
        ekf_orientation_wxyz=ekf_q,
        lever_arm_frd_m=(0.1, 0.0, 0.0),
    )
    np.testing.assert_allclose(residual, (1.0, 0.9, 0.0), atol=1e-12)


def test_yaw_is_read_from_wxyz_quaternion():
    assert yaw_degrees_wxyz((math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4))) == pytest.approx(90.0)
