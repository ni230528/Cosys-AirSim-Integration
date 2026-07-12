# Task 3 — LiDAR & Point Cloud
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent))  # cho `from common...`

from common.client import connect_multirotor, DEFAULT_IP, DEFAULT_PORT
from common.logutil import get_logger
from common.paths import task_log_dir, ROOT
from common.sensors import get_points

DIST_BINS_M = [0, 10, 25, 50, 100]  # bin khoảng cách để xem giãn tia theo range


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Capture LiDAR point cloud (Task 3).")
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--vehicle", default="Drone1")
    p.add_argument("--lidar", default="LidarMain")
    p.add_argument("--frames", type=int, default=20, help="số frame đo points/sec")
    p.add_argument("--out-dir", default=str(ROOT / "Data" / "lidar"))
    p.add_argument("--log-dir", default=str(task_log_dir(3)))
    return p.parse_args()


def density_by_range(pts: np.ndarray, log) -> None:
    dist = np.linalg.norm(pts, axis=1)
    for lo, hi in zip(DIST_BINS_M[:-1], DIST_BINS_M[1:]):
        n = int(((dist >= lo) & (dist < hi)).sum())
        log.info("Mật độ %2d-%3d m: %6d điểm", lo, hi, n)


def save_views(pts: np.ndarray, out_dir: Path) -> None:
    dist = np.linalg.norm(pts, axis=1)
    fig = plt.figure(figsize=(13, 5.5))
    ax1 = fig.add_subplot(121, projection="3d")     # góc phối cảnh
    ax1.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=dist, s=0.4, cmap="viridis")
    ax1.set_xlabel("X (m)", labelpad=12)
    ax1.set_ylabel("Y (m)", labelpad=12)
    ax1.set_zlabel("Z (m)", labelpad=8)
    ax1.locator_params(nbins=5)                     # ít tick -> số dãn ra
    ax1.tick_params(pad=4)
    ax2 = fig.add_subplot(122)                       # nhìn từ trên (X-Y)
    sc = ax2.scatter(pts[:, 0], pts[:, 1], c=dist, s=0.4, cmap="viridis")
    ax2.set_xlabel("X (m)"); ax2.set_ylabel("Y (m)"); ax2.set_aspect("equal")
    ax2.locator_params(nbins=6)
    fig.colorbar(sc, ax=ax2, label="khoảng cách (m)")
    fig.tight_layout(pad=2.5)
    fig.savefig(str(out_dir / "task3_pointcloud.png"), dpi=130)
    plt.close(fig)


def main() -> int:
    args = parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    log = get_logger("capture_lidar", args.log_dir, "capture_lidar.log")
    log.info("=== Task 3: capture LiDAR ===")
    log.info("vehicle=%s lidar=%s frames=%d", args.vehicle, args.lidar, args.frames)

    client = None
    try:
        client = connect_multirotor(ip=args.ip, port=args.port)
        log.info("confirmConnection OK")

        vehicles = client.listVehicles()          # vehicle sai tên -> RPC lỗi
        if args.vehicle not in vehicles:
            log.error("Vehicle '%s' không có %s.", args.vehicle, vehicles)
            return 1

        pts, data = get_points(client, args.lidar, args.vehicle)
        if pts.shape[0] == 0:                      # edge case: point cloud rỗng
            log.error("Point cloud RỖNG — LiDAR '%s' chưa bật / không có vật trong tầm.", args.lidar)
            return 1

        log.info("Điểm/scan: %d | time_stamp: %s", pts.shape[0], data.time_stamp)
        density_by_range(pts, log)
        save_views(pts, out_dir)
        log.info("Lưu point cloud -> %s", out_dir)

        t0 = time.perf_counter()                   # đo points/sec thực nhận
        total = 0
        for _ in range(args.frames):
            p, _ = get_points(client, args.lidar, args.vehicle)
            total += p.shape[0]
        dt = time.perf_counter() - t0
        log.info("Points/sec: %.0f (%d điểm / %.2f s, %d frame)", total / dt, total, dt, args.frames)
        log.info("KẾT QUẢ: OK")
        return 0

    except (RuntimeError, ImportError) as exc:
        log.error("THẤT BẠI: %s", exc)
        return 1
    except Exception as exc:
        log.error("LỖI (%s): %s", type(exc).__name__, exc)
        return 1


if __name__ == "__main__":
    sys.exit(main())
