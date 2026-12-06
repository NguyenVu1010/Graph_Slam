"""PF-04 baseline: KISS-ICP (LiDAR-only odometry) on a bridged bag, scored like ``mss_bench``.

KISS-ICP (Vizzo et al., RA-L 2023, https://github.com/PRBonn/kiss-icp, MIT) is an eval-only
dependency (ADR-035): it is never linked into core, never imported by ``eval/`` and never runs in
the default CI. Install it next to the repo's tools, pinned::

  python -m pip install "kiss-icp==1.3.0"      # or: pip install -e ".[baseline]"

Usage (``PYTHONPATH=eval:sim:tools``)::

  python tools/kiss_icp_baseline.py <bag_dir> --out results/<run-id>/kiss_icp [--gt gt.tum]
      [--topic /lidar/points] [--min-range-m 0.5] [--max-range-m 100] [--voxel-m V]
      [--no-deskew] [--threads N]

What it compares: KISS-ICP has no IMU, no wheel odometry, no GNSS and no loop closure. Its
trajectory is set against our online ``est.tum`` (and ``kf_opt.tum``) on the same bag; every
report states that it is LiDAR-only odometry.

Inputs: a bridged bag (``<recording>/bag``, the canonical topics of ADR-011 section 6): clouds on
``--topic`` with ``x y z`` in frame ``l`` and the per-point offset ``t`` (uint32 ns from
``header.stamp``), and ``/tf_static`` with the ``* -> lidar_link`` transform ``T_b_l`` (the
geometry of the data, as the bridge uses it, not the pipeline's believed value).

Frames and time (docs/conventions.md):
  - KISS-ICP returns ``T_l0_lk``: LiDAR at scan k in the LiDAR frame of the first scan. The body
    trajectory is ``T_w_b(k) = T_b_l * T_l0_lk * T_b_l^-1`` with ``w`` := body at the first scan.
    The SE(3) fit of ``mss_eval.ate`` removes the choice of ``w``; the lever arm does not cancel,
    which is why the conversion is needed (``p_b_l`` = 0.51 m on the sim robot).
  - KISS-ICP 1.3.0 deskews every point to the last point of the scan
    (``Preprocessing.cpp``: ``exp((s - 1) * omega)`` with ``s`` in [0, 1] over the frame's own
    stamps), so pose k is stamped ``header.stamp + max(t)`` over the points it was given: the scan
    end time, the same key ``mss_bench`` stamps ``est.tum`` with (``merge_order.hpp``).
  - Stamps stay int64 ns and are printed from integers (no float round trip).

Writes only under ``--out``:
  - ``est.tum``          one line per registered scan, ``T_w_b`` (TUM, quaternion x y z w);
  - ``kiss_icp.json``    KISS-ICP version and config, ``T_b_l``, scan counts, wall time and, with
                         ``--gt``, ``ate_rmse_m``, ``n_pairs``, ``rpe10_m``, ``rpe50_m`` (the
                         explorer's translation RPE on the same SE(3)-aligned pairs).
Prints ``kiss_icp.json`` as one JSON line. Exit 0 on success, 2 on error (reason on stderr).
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import dataclass
from importlib import metadata
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from mss_eval.ate import align
from mss_explorer.metrics import rpe_t
from mss_sim.bag_io import BagReader, cloud_to_arrays, stamp_ns
from mss_sim.bridge import t_b_l_from_tf

KISS_ICP_VERSION = "1.3.0"  # the version these numbers and the deskew note were checked with
_NS_PER_S = 1_000_000_000
_TF_STATIC = "/tf_static"


@dataclass(frozen=True)
class Scan:
    """One cloud ready for KISS-ICP: finite points (frame l, m) and per-point time [s]."""

    t_end_ns: int  # header.stamp + max(t) over the kept points
    xyz: np.ndarray  # (N, 3) float64
    t_s: np.ndarray  # (N,) float64, offsets from header.stamp


def scan_from_msg(msg: Any) -> Scan | None:
    """Finite points and offsets of a PointCloud2; ``None`` when no finite point is left.

    A cloud without the ``t`` field is an error: deskewing needs it ("run the bridge first")."""
    arrays = cloud_to_arrays(msg)
    if arrays.t_ns is None:
        raise ValueError("cloud has no per-point 't' field (run the bridge first)")
    ok = np.all(np.isfinite(arrays.xyz), axis=1)
    if not np.any(ok):
        return None
    t_ns = arrays.t_ns[ok].astype(np.int64)
    return Scan(
        t_end_ns=stamp_ns(msg.header) + int(t_ns.max()),
        xyz=arrays.xyz[ok].astype(np.float64),
        t_s=t_ns.astype(np.float64) * 1e-9,
    )


def lidar_to_body(T_l0_lk: np.ndarray, T_b_l: np.ndarray) -> np.ndarray:  # noqa: N803
    """``T_w_b(k) = T_b_l T_l0_lk T_b_l^-1`` for a (K, 4, 4) stack; ``w`` = body at scan 0."""
    return T_b_l @ T_l0_lk @ np.linalg.inv(T_b_l)


def _stamp_text(ns: int) -> str:
    sec, nsec = divmod(abs(int(ns)), _NS_PER_S)
    return f"{'-' if ns < 0 else ''}{sec}.{nsec:09d}"


def write_tum_ns(path: Path, t_ns: list[int], T_w_b: np.ndarray) -> None:  # noqa: N803
    """TUM file ``t x y z qx qy qz qw``; ``t`` printed from int ns, quaternion in file order."""
    q_xyzw = Rotation.from_matrix(T_w_b[:, :3, :3]).as_quat()  # scipy order: x y z w
    lines = ["# t x y z qx qy qz qw"]
    for ns, T, q in zip(t_ns, T_w_b, q_xyzw, strict=True):  # noqa: N806
        p = T[:3, 3]
        vals = " ".join(f"{v:.17g}" for v in (*p, *q))
        lines.append(f"{_stamp_text(ns)} {vals}")
    path.write_text("\n".join(lines) + "\n")


def _kiss(args: argparse.Namespace) -> tuple[Any, dict[str, Any], str]:
    try:
        from kiss_icp.config import load_config
        from kiss_icp.kiss_icp import KissICP
    except ModuleNotFoundError as e:
        msg = f"kiss-icp is not installed ({e}); pip install 'kiss-icp=={KISS_ICP_VERSION}'"
        raise RuntimeError(msg) from e
    version = metadata.version("kiss-icp")
    cfg = load_config(None)
    cfg.data.min_range = args.min_range_m
    cfg.data.max_range = args.max_range_m
    cfg.data.deskew = not args.no_deskew
    # load_config derived voxel_size from the default max_range; derive it again (KISS-ICP rule
    # max_range / 100) unless given.
    cfg.mapping.voxel_size = args.voxel_m if args.voxel_m else args.max_range_m / 100.0
    cfg.registration.max_num_threads = args.threads
    return KissICP(config=cfg), cfg.model_dump(exclude={"out_dir"}), version


def run(args: argparse.Namespace) -> dict[str, Any]:
    odom, cfg, version = _kiss(args)
    if version != KISS_ICP_VERSION:
        print(
            f"kiss_icp_baseline: warning: kiss-icp {version}, checked with {KISS_ICP_VERSION}",
            file=sys.stderr,
        )
    t_b_l: np.ndarray | None = None
    stamps: list[int] = []
    poses: list[np.ndarray] = []
    n_msgs = n_empty = 0
    wall0 = time.monotonic()
    with BagReader(args.bag) as bag:
        if _TF_STATIC in bag.topics():
            tf = (m for _, _, m in bag.messages([_TF_STATIC]))
            t_b_l, _ = t_b_l_from_tf(tf)
        else:
            raise ValueError(f"{args.bag}: no {_TF_STATIC}, T_b_l unknown")
        for _, _, msg in bag.messages([args.topic]):
            n_msgs += 1
            scan = scan_from_msg(msg)
            if scan is None:
                n_empty += 1
                continue
            stamps_s = scan.t_s if np.ptp(scan.t_s) > 0.0 else np.empty(0)
            odom.register_frame(scan.xyz, stamps_s)
            stamps.append(scan.t_end_ns)
            poses.append(np.array(odom.last_pose, dtype=np.float64))
    wall_s = time.monotonic() - wall0
    if not poses:
        raise ValueError(f"{args.bag}: no usable cloud on {args.topic}")
    order = np.argsort(np.asarray(stamps), kind="stable")  # bag log order is not stamp order
    T_w_b = lidar_to_body(np.stack(poses)[order], t_b_l)  # noqa: N806
    args.out.mkdir(parents=True, exist_ok=True)
    est = args.out / "est.tum"
    write_tum_ns(est, [stamps[i] for i in order], T_w_b)
    report: dict[str, Any] = {
        "method": "KISS-ICP (LiDAR-only odometry: no IMU, no wheel, no GNSS, no loop closure)",
        "kiss_icp_version": version,
        "config": cfg,
        "bag": str(args.bag),
        "topic": args.topic,
        "T_b_l": t_b_l.tolist(),
        "n_clouds": n_msgs,
        "n_empty_clouds": n_empty,
        "n_poses": len(poses),
        "wall_s": wall_s,
        "scan_ms_mean": 1000.0 * wall_s / len(poses),
    }
    if args.gt is not None:
        al = align(est, args.gt)
        err = np.linalg.norm(al.gt - al.est_aligned, axis=1)
        report.update(
            gt=str(args.gt),
            ate_rmse_m=float(np.sqrt(np.mean(err * err))),
            n_pairs=len(al.gt),
            n_unmatched=al.n_unmatched,
            rpe10_m=rpe_t(al.est_aligned, al.gt, 10.0),
            rpe50_m=rpe_t(al.est_aligned, al.gt, 50.0),
        )
    (args.out / "kiss_icp.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("bag", type=Path, help="bridged bag directory (<recording>/bag)")
    parser.add_argument("--out", type=Path, required=True, help="results/<run-id>/kiss_icp")
    parser.add_argument("--gt", type=Path, help="gt.tum (T_w_b) to score against")
    parser.add_argument("--topic", default="/lidar/points")
    # 0.5 m = the sim profile's and config/default.yaml's min range (the robot body).
    parser.add_argument("--min-range-m", type=float, default=0.5)
    parser.add_argument("--max-range-m", type=float, default=100.0)  # KISS-ICP default
    parser.add_argument("--voxel-m", type=float, help="default: max_range_m / 100 (KISS-ICP)")
    parser.add_argument("--no-deskew", action="store_true")
    parser.add_argument("--threads", type=int, default=0, help="0 = automatic (KISS-ICP)")
    args = parser.parse_args(argv)
    if args.min_range_m < 0.0 or args.max_range_m <= args.min_range_m:
        parser.error("need 0 <= --min-range-m < --max-range-m")
    if args.voxel_m is not None and args.voxel_m <= 0.0:
        parser.error("--voxel-m must be > 0")
    try:
        report = run(args)
    except (OSError, ValueError, KeyError, RuntimeError) as e:
        print(f"kiss_icp_baseline: error: {e}", file=sys.stderr)
        return 2
    print(json.dumps({k: v for k, v in report.items() if k not in ("config", "T_b_l")}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
