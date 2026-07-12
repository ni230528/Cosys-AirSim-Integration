# Task 4 — Sensor Noise Simulation
import argparse
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent))  # cho `from common...`

from common.client import connect_multirotor, DEFAULT_IP, DEFAULT_PORT
from common.logutil import get_logger
from common.paths import task_log_dir, ROOT
from common.sensors import decode_rgb, decode_depth, get_points   # helper chung

DEPTH_CLIP_M = 100.0


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="So sánh noisy vs clean (Task 4).")
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--vehicle", default="Drone1")
    p.add_argument("--lidar", default="LidarMain")
    p.add_argument("--seed", type=int, default=42, help="seed noise LiDAR (tái lập)")
    p.add_argument("--range-noise-std", type=float, default=0.3, help="range noise std (m)") # xê dịch mỗi điểm lidar ngẫu nhiên với độ lệch 0.3m
    p.add_argument("--drop-prob", type=float, default=0.15, help="dropout LiDAR") # khả năng % mất điểm laser 
    p.add_argument("--amplify", type=int, default=15, help="khuếch đại panel |Δ|")
    p.add_argument("--out-dir", default=str(ROOT / "Data" / "images"))
    p.add_argument("--log-dir", default=str(task_log_dir(4)))
    return p.parse_args()


def add_lidar_noise(pts, rng, range_std, drop_prob):
    """Range noise + dropout (rng có seed -> tái lập). Trả (noisy, n_dropped, keep_mask)."""
    dist = np.linalg.norm(pts, axis=1)
    scale = np.where(dist > 1e-6, (dist + rng.normal(0, range_std, dist.shape)) / dist, 1.0)
    noisy = pts * scale[:, None]
    keep = rng.random(pts.shape[0]) > drop_prob
    return noisy[keep], int((~keep).sum()), keep


def save_img_pair(clean, noisy, title, path, cmap=None, amplify=15):
    """3 panel: clean · noisy · |Δ|."""
    diff = np.abs(clean.astype(np.float32) - noisy.astype(np.float32))
    fig, ax = plt.subplots(1, 3, figsize=(15, 5))
    ax[0].imshow(clean, cmap=cmap); ax[0].set_title("clean")
    ax[1].imshow(noisy, cmap=cmap); ax[1].set_title("noisy")
    if cmap is None:                                    # RGB: khuếch đại rồi hiện
        ax[2].imshow(np.clip(diff * amplify, 0, 255).astype(np.uint8))
        ax[2].set_title(f"|Δ| (×{amplify})")
    else:                                               # depth: heatmap tự co giãn
        im = ax[2].imshow(diff, cmap="inferno"); ax[2].set_title("|Δ| (m)")
        fig.colorbar(im, ax=ax[2], fraction=0.046)
    for a in ax:
        a.axis("off")
    fig.suptitle(title); fig.tight_layout()
    fig.savefig(path, dpi=120); plt.close(fig)


def save_lidar_pair(clean, noisy, dropped, path):
    """3 panel: clean · noisy · điểm mất đỏ."""
    fig, ax = plt.subplots(1, 3, figsize=(16, 5.5))
    for a, pts, t in ((ax[0], clean, "clean"), (ax[1], noisy, "noisy")):
        d = np.linalg.norm(pts, axis=1)
        a.scatter(pts[:, 0], pts[:, 1], c=d, s=0.4, cmap="viridis")
        a.set_title(t)
    ax[2].scatter(clean[:, 0], clean[:, 1], c="lightgray", s=0.3)
    if dropped.shape[0] > 0:
        ax[2].scatter(dropped[:, 0], dropped[:, 1], c="red", s=2)
    ax[2].set_title("điểm mất (đỏ)")
    for a in ax:
        a.set_xlabel("X (m)"); a.set_ylabel("Y (m)"); a.set_aspect("equal"); a.locator_params(nbins=6)
    fig.suptitle("LiDAR clean/noisy/mất")
    fig.tight_layout(); fig.savefig(path, dpi=120); plt.close(fig)


def main() -> int:
    args = parse_args()
    out_dir = Path(args.out_dir); out_dir.mkdir(parents=True, exist_ok=True)
    log = get_logger("compare_sensors", args.log_dir, "compare_sensors.log")
    log.info("=== Task 4: noise clean vs noisy ===")
    log.info("SEED=%d | range_std=%.3f m | drop_prob=%.3f", args.seed, args.range_noise_std, args.drop_prob)

    import cosysairsim as airsim
    client = None
    try:
        client = connect_multirotor(ip=args.ip, port=args.port)
        log.info("confirmConnection OK")
        vehicles = client.listVehicles()
        if args.vehicle not in vehicles:
            log.error("Vehicle '%s' không có %s.", args.vehicle, vehicles)
            return 1

        # --- camera: clean vs noisy (NoiseSettings render bởi sim) ---
        reqs = [
            airsim.ImageRequest("cam_clean", airsim.ImageType.Scene, False, False),
            airsim.ImageRequest("cam_noisy", airsim.ImageType.Scene, False, False),
            airsim.ImageRequest("cam_clean", airsim.ImageType.DepthPlanar, True, False),
            airsim.ImageRequest("cam_noisy", airsim.ImageType.DepthPlanar, True, False),
        ]
        resp = client.simGetImages(reqs, vehicle_name=args.vehicle)
        if not resp or len(resp) < 4 or resp[0].height == 0:
            log.error("Thiếu ảnh — kiểm cam_clean/cam_noisy (settings.task4).")
            return 1
        rgb_c, rgb_n = decode_rgb(resp[0]), decode_rgb(resp[1])
        dep_c, dep_n = decode_depth(airsim, resp[2]), decode_depth(airsim, resp[3])

        rgb_diff = float(np.abs(rgb_c.astype(np.int16) - rgb_n.astype(np.int16)).mean())
        dep_diff = float(np.abs(np.clip(dep_c, 0, DEPTH_CLIP_M) - np.clip(dep_n, 0, DEPTH_CLIP_M)).mean())
        log.info("RGB |Δ|: %.2f/255", rgb_diff)
        log.info("Depth |Δ|: %.3f m", dep_diff)

        save_img_pair(rgb_c, rgb_n, "RGB clean/noisy", str(out_dir / "task4_rgb_compare.png"),
                      amplify=args.amplify)
        save_img_pair(np.clip(dep_c, 0, DEPTH_CLIP_M), np.clip(dep_n, 0, DEPTH_CLIP_M),
                      "Depth clean/noisy", str(out_dir / "task4_depth_compare.png"), cmap="plasma")

        # --- LiDAR: clean (sim) vs noisy (post-noise Python, có seed) ---
        pts, _ = get_points(client, args.lidar, args.vehicle)
        if pts.shape[0] == 0:
            log.error("Point cloud rỗng — bỏ LiDAR.")
        else:
            rng = np.random.default_rng(args.seed)
            noisy_pts, n_drop, keep = add_lidar_noise(pts, rng, args.range_noise_std, args.drop_prob)
            log.info("LiDAR: %d -> %d (mất %d, %.1f%%), std %.3f m",
                     pts.shape[0], noisy_pts.shape[0], n_drop, 100.0 * n_drop / pts.shape[0],
                     args.range_noise_std)
            save_lidar_pair(pts, noisy_pts, pts[~keep], str(out_dir / "task4_lidar_compare.png"))

        log.info("Lưu ảnh -> %s", out_dir)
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
