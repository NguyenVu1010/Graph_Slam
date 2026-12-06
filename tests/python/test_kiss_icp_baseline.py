"""PF-04 KISS-ICP wrapper: frame conversion, scan end time, TUM writing (no kiss-icp needed)."""

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from kiss_icp_baseline import lidar_to_body, main, scan_from_msg, write_tum_ns
from mss_eval.ate import ate, read_tum_stamps_ns
from mss_eval.tum import read_tum
from mss_sim.bag_io import CloudArrays, arrays_to_cloud


def _se3(rotvec: np.ndarray, p: np.ndarray) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    t[:3, 3] = p
    return t


def _body_track(n: int = 50) -> np.ndarray:
    """T_w_b along a turning, climbing path (K, 4, 4)."""
    k = np.arange(n, dtype=np.float64)
    return np.stack(
        [
            _se3(
                np.array([0.01 * i, -0.02 * i, 0.05 * i]),
                np.array([0.3 * i, np.sin(0.1 * i), 0.01 * i]),
            )
            for i in k
        ]
    )


# The sim robot's extrinsic: LiDAR 0.51 m from the IMU, 2 deg pitch (config/sim/warehouse.yaml).
T_B_L = _se3(np.array([0.0, np.deg2rad(2.0), 0.0]), np.array([0.10, 0.0, 0.50]))


def test_lidar_to_body_recovers_body_track() -> None:
    T_w_b = _body_track()  # noqa: N806
    # What a LiDAR odometry reports: LiDAR poses relative to the first LiDAR pose.
    T_w_l = T_w_b @ T_B_L  # noqa: N806
    T_l0_lk = np.linalg.inv(T_w_l[0]) @ T_w_l  # noqa: N806
    got = lidar_to_body(T_l0_lk, T_B_L)
    want = np.linalg.inv(T_w_b[0]) @ T_w_b  # w := body at scan 0
    np.testing.assert_allclose(got, want, atol=1e-12)


def test_lidar_poses_without_conversion_differ() -> None:
    """The lever arm does not cancel under the SE(3) fit: skipping the conversion is visible."""
    T_w_b = _body_track()  # noqa: N806
    T_w_l = T_w_b @ T_B_L  # noqa: N806
    T_l0_lk = np.linalg.inv(T_w_l[0]) @ T_w_l  # noqa: N806
    body = lidar_to_body(T_l0_lk, T_B_L)
    assert np.max(np.abs(T_l0_lk[:, :3, 3] - body[:, :3, 3])) > 0.1


def test_tum_round_trip_keeps_ns_and_pose(tmp_path: Path) -> None:
    T_w_b = _body_track(12)  # noqa: N806
    stamps = [1_700_000_000_123_456_789 + 100_000_000 * i for i in range(12)]
    path = tmp_path / "est.tum"
    write_tum_ns(path, stamps, T_w_b)
    np.testing.assert_array_equal(read_tum_stamps_ns(path), np.asarray(stamps, dtype=np.int64))
    traj = read_tum(path)
    np.testing.assert_allclose(traj.p, T_w_b[:, :3, 3], atol=1e-12)
    rot = Rotation.from_quat(traj.q_xyzw).as_matrix()  # file order x y z w
    np.testing.assert_allclose(rot, T_w_b[:, :3, :3], atol=1e-12)
    assert ate(path, path).rmse_m == pytest.approx(0.0, abs=1e-12)


def _cloud(t_ns: np.ndarray, xyz: np.ndarray, stamp: int) -> object:
    n = len(t_ns)
    arrays = CloudArrays(
        xyz.astype(np.float32),
        np.zeros(n, np.float32),
        t_ns.astype(np.uint32),
        np.zeros(n, np.uint16),
        1,
        n,
    )
    return arrays_to_cloud(arrays, stamp, "lidar_link")


def test_scan_end_time_and_nan_points() -> None:
    xyz = np.array([[1.0, 0, 0], [np.nan, 0, 0], [0, 2.0, 0], [0, 0, 3.0]])
    t = np.array([0, 99_000_000, 40_000_000, 60_000_000])
    scan = scan_from_msg(_cloud(t, xyz, 5_000_000_000))
    assert scan is not None
    # The NaN point carries the largest offset: the end time is taken over the kept points.
    assert scan.t_end_ns == 5_060_000_000
    assert scan.xyz.shape == (3, 3)
    np.testing.assert_allclose(scan.t_s, [0.0, 0.04, 0.06])


def test_all_nan_scan_is_skipped() -> None:
    xyz = np.full((2, 3), np.nan)
    assert scan_from_msg(_cloud(np.array([0, 1]), xyz, 0)) is None


def test_cli_rejects_bad_ranges(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as e:
        main(["bag", "--out", "x", "--min-range-m", "5", "--max-range-m", "1"])
    assert e.value.code == 2
    assert "min-range" in capsys.readouterr().err
