# Task 2 — RGB & Depth Camera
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
from common.sensors import decode_rgb, decode_depth

DEPTH_CLIP_M = 100.0  # clip depth khi vẽ (m)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Capture RGB + depth (Task 2).")
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--vehicle", default="Drone1")
    p.add_argument("--camera", default="front_center")
    p.add_argument("--frames", type=int, default=30, help="số frame đo FPS")
    p.add_argument("--timeout", type=float, default=180.0,
                   help="giới hạn mỗi lệnh RPC (s) — tránh treo mãi nếu render kẹt (mặc định 180)")
    p.add_argument("--out-dir", default=str(ROOT / "Data" / "images"))
    p.add_argument("--log-dir", default=str(task_log_dir(2)))
    return p.parse_args()


def save_depth_views(depth: np.ndarray, out_dir: Path) -> None:
    norm = np.clip(depth, 0, DEPTH_CLIP_M) / DEPTH_CLIP_M
    plt.imsave(str(out_dir / "task2_depth_gray.png"), norm, cmap="gray")
    plt.imsave(str(out_dir / "task2_depth_color.png"), norm, cmap="plasma")


def main() -> int:
    args = parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    log = get_logger("capture_images", args.log_dir, "capture_images.log")
    log.info("=== Task 2: capture RGB + depth ===")
    log.info("vehicle=%s camera=%s frames=%d", args.vehicle, args.camera, args.frames)

    import cosysairsim as airsim  # ImageType: Scene=0, DepthPlanar=1 (verify từ package)
    client = None
    try:
        client = connect_multirotor(ip=args.ip, port=args.port, timeout_s=args.timeout)
        log.info("confirmConnection OK")

        vehicles = client.listVehicles()          # vehicle sai tên -> simGetImages CRASH sim
        if args.vehicle not in vehicles:
            log.error("Vehicle '%s' không có %s (nạp settings.task2 + restart?)", args.vehicle, vehicles)
            return 1

        reqs = [
            airsim.ImageRequest(args.camera, airsim.ImageType.Scene, False, False),
            airsim.ImageRequest(args.camera, airsim.ImageType.DepthPlanar, True, False),
        ]

        # Khung hình ĐẦU sau Play chậm (compile shader) + treo nếu editor ở nền (UE bóp ga).
        # Tắt "Use Less CPU when in Background" và chờ "Compiling Shaders" về 0 trước khi chụp.
        log.info("Chụp khung đầu (có thể chậm do compile shader / editor phải ở foreground)...")
        resp = client.simGetImages(reqs, vehicle_name=args.vehicle)
        if not resp or len(resp) < 2 or resp[0].height == 0:
            log.error("Thiếu/ảnh rỗng. Kiểm camera '%s'.", args.camera)
            return 1

        rgb = decode_rgb(resp[0])
        depth = decode_depth(airsim, resp[1])
        log.info("RGB shape=%s | Depth shape=%s (min=%.2f max=%.2f m)",
                 rgb.shape, depth.shape, float(depth.min()), float(depth.max()))

        plt.imsave(str(out_dir / "task2_rgb.png"), rgb)
        save_depth_views(depth, out_dir)
        log.info("Lưu 3 ảnh -> %s", out_dir)

        t0 = time.perf_counter()                    # đo FPS trên request kép
        for _ in range(args.frames):
            client.simGetImages(reqs, vehicle_name=args.vehicle)
        dt = time.perf_counter() - t0
        log.info("FPS (RGB %dx%d + depth %dx%d): %.2f fps | %.1f ms/frame",
                 resp[0].width, resp[0].height, resp[1].width, resp[1].height,
                 args.frames / dt, dt / args.frames * 1000)
        log.info("KẾT QUẢ: OK")
        return 0

    except (RuntimeError, ImportError) as exc:
        log.error("THẤT BẠI: %s", exc)
        return 1
    except Exception as exc:
        log.error("LỖI (%s): %s", type(exc).__name__, exc)
        if "timeout" in str(exc).lower() or "timed out" in str(exc).lower():
            log.error("Có vẻ simGetImages bị KẸT RENDER (không phải lỗi code). Cách xử lý:")
            log.error(" 1) Chờ 'Compiling Shaders' (góc dưới-phải editor) về 0 rồi mới chụp.")
            log.error(" 2) Dùng settings NHẸ chỉ 1 camera: install_settings.py Configs/variants/settings.task2.json rồi restart editor.")
            log.error(" 3) Giữ cửa sổ UE thấy được, chạy lại. Tăng --timeout nếu máy chậm.")
        return 1


if __name__ == "__main__":
    sys.exit(main())
