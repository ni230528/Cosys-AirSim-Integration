# Task 5 — Waypoint Navigation (Python API)
import argparse
import json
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
from common.ned import ned_z_from_altitude, altitude_from_ned_z, distance_3d
from common.paths import task_log_dir, ROOT
from common.sensors import get_points, decode_rgb, decode_depth

REACH_THRESHOLD_M = 5.0     # coi là "đã tới" khi khoảng cách tới waypoint nhỏ hơn (<) ngưỡng này (m)
WAYPOINT_TIMEOUT_S = 40.0    # bỏ qua waypoint nếu quá thời gian này (s)
TAKEOFF_TIMEOUT_S = 20.0
POLL_INTERVAL_S = 0.2        # chu kỳ poll vị trí khi bay tới waypoint (s)
SETTLE_S = 1.0              # chờ drone ổn định (sau hover) trước khi đo vị trí (s)
PATH_RGBA = [0.15, 0.6, 1.0, 0.35]   # xanh MỜ (alpha thấp) cho đường bay demo trong world
WP_RGBA = [0.1, 0.9, 0.2, 1.0]       # chấm waypoint (đặc)
DEPTH_CLIP_M = 100.0                  # clip depth khi vẽ colormap (m)
LIDAR_ORIGIN_EPS_M = 1e-3             # điểm cách gốc < 1mm coi là tia KHÔNG dội về (Cosys đặt tại gốc)
INTERRUPT_HOLD_S = 5.0                 # ấn Enter khi đang bay -> hover tại chỗ (s) rồi bay về điểm đầu
RETURN_VELOCITY_MPS = 3.0             # vận tốc bay về điểm đầu A khi bị ngắt (m/s)

try:                                   # msvcrt: đọc phím KHÔNG chặn — chỉ có trên Windows
    import msvcrt
    def enter_pressed() -> bool:
        """True nếu vừa ấn Enter (poll không chặn); rút hết ký tự đang chờ trong buffer."""
        hit = False
        while msvcrt.kbhit():
            if msvcrt.getch() in (b"\r", b"\n"):
                hit = True
        return hit
except ImportError:                    # ngoài Windows: tắt tính năng ngắt bằng Enter
    def enter_pressed() -> bool:
        return False


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Waypoint navigation từ JSON (Task 5).")
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--vehicle", default="Drone1")
    p.add_argument("--lidar", default="LidarMain", help="tên LiDAR để log sensor mỗi waypoint")
    p.add_argument("--camera", default="front_center", help="camera chụp RGB/depth mỗi waypoint")
    p.add_argument("--preview", action="store_true", help="chỉ vẽ đường bay để xem trước, KHÔNG cất cánh")
    p.add_argument("--no-draw", action="store_true", help="tắt vẽ đường bay minh hoạ trong world")
    p.add_argument("--no-capture", action="store_true", help="tắt chụp ảnh RGB/depth mỗi waypoint")
    p.add_argument("--no-lidar", action="store_true", help="tắt lưu point cloud LiDAR mỗi waypoint")
    p.add_argument("--hold", action="store_true", help="sau mission: hover chờ để chụp tay (Enter=chụp, q=hạ cánh)")
    p.add_argument("--mission", default=str(ROOT / "Configs" / "waypoints" / "mission_01.json"))
    p.add_argument("--out-dir", default=str(task_log_dir(5)))
    p.add_argument("--img-dir", default=str(ROOT / "Data" / "images"))
    p.add_argument("--lidar-dir", default=str(ROOT / "Data" / "lidar"))
    p.add_argument("--log-dir", default=str(task_log_dir(5)))
    return p.parse_args()


def load_waypoints(path: Path):
    """Đọc mission JSON -> (tên mission, list waypoint chuẩn hoá NED)."""
    mission = json.loads(path.read_text(encoding="utf-8"))
    default_v = float(mission.get("default_velocity_mps", 5.0))
    wps = []
    for i, w in enumerate(mission.get("waypoints", [])):
        z = float(w["z"]) if "z" in w else ned_z_from_altitude(float(w["alt_m"]))  # alt dương-lên -> z NED âm
        wps.append({
            "name": w.get("name", f"wp{i+1}"),
            "x": float(w["x"]), "y": float(w["y"]), "z": z,       # NED (m)
            "velocity": float(w.get("velocity_mps", default_v)),
            "hold_s": float(w.get("hold_s", 0.0)),                # số giây đứng tại waypoint
        })
    return mission.get("mission_name", path.stem), wps


def read_pose(client, vehicle: str):
    """(x,y,z) NED (m) từ state — dùng để đo sai số vị trí."""
    pos = client.getMultirotorState(vehicle_name=vehicle).kinematics_estimated.position
    return (pos.x_val, pos.y_val, pos.z_val)


def read_gps(client, vehicle: str):
    """GPS (lat, lon, alt) tại waypoint — 1 phần 'sensor data' log mỗi điểm."""
    try:
        gp = client.getMultirotorState(vehicle_name=vehicle).gps_location
        return (round(gp.latitude, 7), round(gp.longitude, 7), round(gp.altitude, 2))
    except Exception:
        return None


def capture_lidar_at_waypoint(client, lidar, vehicle, wp_name, lidar_dir: Path, log):
    """Chụp point cloud LiDAR tại waypoint -> PNG (nhìn từ trên) + .npy raw. Trả về (số điểm THẬT dội về, list file)."""
    try:
        pts, _ = get_points(client, lidar, vehicle)
    except Exception as exc:
        log.warning("%s: đọc LiDAR '%s' lỗi (%s).", wp_name, lidar, exc)
        return 0, []
    if pts.shape[0] == 0:                             # edge case: point cloud rỗng
        log.warning("%s: point cloud RỖNG (LiDAR '%s'?).", wp_name, lidar)
        return 0, []
    npy_path = lidar_dir / f"task5_{wp_name}_lidar.npy"
    png_path = lidar_dir / f"task5_{wp_name}_lidar.png"
    np.save(str(npy_path), pts)                       # raw (N,3) NED mét
    dist = np.linalg.norm(pts, axis=1)
    n_real = int((dist > LIDAR_ORIGIN_EPS_M).sum())   # tia dội về = điểm thật (khác gốc)
    n_lost = pts.shape[0] - n_real                    # 8192 tia trừ đi số không dội về
    fig, ax = plt.subplots(figsize=(6, 6))            # nhìn từ trên X-Y, màu theo range
    sc = ax.scatter(pts[:, 0], pts[:, 1], c=dist, s=0.4, cmap="viridis")
    ax.set_xlabel("X = Bắc (m)"); ax.set_ylabel("Y = Đông (m)"); ax.set_aspect("equal")
    ax.set_title(f"LiDAR @ {wp_name} (thật {n_real}/{pts.shape[0]} tia)")
    fig.colorbar(sc, ax=ax, label="khoảng cách (m)")
    fig.tight_layout()
    fig.savefig(str(png_path), dpi=120); plt.close(fig)
    log.info("   lidar: %s (thật %d / %d tia, %d không dội về)", png_path.name, n_real, pts.shape[0], n_lost)
    return n_real, [str(npy_path), str(png_path)]


def draw_path(airsim, client, start_ned, waypoints, log) -> None:
    """Vẽ đường bay mờ + chấm/nhãn waypoint trong world (hiện lúc Play) — cho demo video."""
    client.simFlushPersistentMarkers()              # xoá đường của lần chạy trước, tránh chồng
    wp_pts = [airsim.Vector3r(w["x"], w["y"], w["z"]) for w in waypoints]
    strip = [airsim.Vector3r(*start_ned)] + wp_pts  # từ điểm cất cánh nối qua các waypoint
    client.simPlotLineStrip(strip, color_rgba=PATH_RGBA, thickness=8.0, is_persistent=True)
    client.simPlotPoints(wp_pts, color_rgba=WP_RGBA, size=18.0, is_persistent=True)
    client.simPlotStrings([w["name"] for w in waypoints], wp_pts, scale=1.5,
                          color_rgba=[1.0, 1.0, 1.0, 1.0], duration=1000.0)
    log.info("Đã vẽ đường bay demo (%d đoạn) trong world.", len(waypoints))


def capture_at_waypoint(airsim, client, camera, vehicle, wp_name, img_dir: Path, log):
    """Chụp RGB + depth tại waypoint (nhìn vật cản) -> 2 PNG. Trả về list đường dẫn ảnh."""
    reqs = [
        airsim.ImageRequest(camera, airsim.ImageType.Scene, False, False),       # Scene=0
        airsim.ImageRequest(camera, airsim.ImageType.DepthPlanar, True, False),  # DepthPlanar=1, float
    ]
    resp = client.simGetImages(reqs, vehicle_name=vehicle)
    if not resp or len(resp) < 2 or resp[0].height == 0:   # edge case: ảnh rỗng
        log.warning("%s: ảnh rỗng, bỏ chụp (camera '%s'?).", wp_name, camera)
        return []
    rgb = decode_rgb(resp[0])
    depth = decode_depth(airsim, resp[1])
    rgb_path = img_dir / f"task5_{wp_name}_rgb.png"
    depth_path = img_dir / f"task5_{wp_name}_depth.png"
    plt.imsave(str(rgb_path), rgb)
    plt.imsave(str(depth_path), np.clip(depth, 0, DEPTH_CLIP_M) / DEPTH_CLIP_M, cmap="plasma")
    log.info("   ảnh: %s (rgb %dx%d) + depth", rgb_path.name, resp[0].width, resp[0].height)
    return [str(rgb_path), str(depth_path)]


def manual_capture_loop(airsim, client, camera, vehicle, img_dir: Path, log) -> int:
    """Hover chờ: Enter=chụp 1 shot (đánh số), 'q'=thoát. Trả về số ảnh đã chụp tay."""
    client.hoverAsync(vehicle).join()               # giữ tại chỗ trong lúc chờ nhập
    log.info("HOLD: đang hover. Enter=chụp tay, gõ 'q' rồi Enter=hạ cánh.")
    idx = 0
    while True:
        try:
            cmd = input("[hold] Enter=chụp / q=hạ cánh: ").strip().lower()
        except EOFError:                             # chạy không tương tác -> thoát an toàn
            break
        if cmd == "q":
            break
        idx += 1
        capture_at_waypoint(airsim, client, camera, vehicle, f"manual_{idx:03d}", img_dir, log)
    log.info("HOLD xong: %d ảnh chụp tay.", idx)
    return idx


def hold_position(client, vehicle, seconds, label, log):
    """Hover giữ nguyên tại chỗ trong `seconds` giây (đứng tại waypoint / khi bị ngắt)."""
    if seconds <= 0:
        return
    log.info("   %s: giữ tại chỗ %.1fs", label, seconds)
    client.hoverAsync(vehicle).join()
    time.sleep(seconds)


def fly_waypoint(client, wp, vehicle, log):
    """Bay tới 1 waypoint bằng poll chủ động: dừng khi tới ngưỡng, quá timeout, hoặc ấn Enter (ngắt)."""
    tgt = (wp["x"], wp["y"], wp["z"])
    t0 = time.perf_counter()
    # phát lệnh bay (NED, Z âm = lên cao) — KHÔNG join, tự poll khoảng cách tới đích
    client.moveToPositionAsync(
        wp["x"], wp["y"], wp["z"], wp["velocity"],
        timeout_sec=WAYPOINT_TIMEOUT_S, vehicle_name=vehicle,
    )
    reached = False
    interrupted = False
    while True:
        if enter_pressed():                         # người dùng ấn Enter giữa đường -> ngắt
            interrupted = True
            break
        err = distance_3d(read_pose(client, vehicle), tgt)
        if err < REACH_THRESHOLD_M:                 # tới ngưỡng -> dừng, sang waypoint kế
            reached = True
            break
        if time.perf_counter() - t0 > WAYPOINT_TIMEOUT_S:  # edge case: quá thời gian -> bỏ waypoint
            break
        time.sleep(POLL_INTERVAL_S)

    client.cancelLastTask(vehicle)                  # huỷ lệnh move đang chạy
    client.hoverAsync(vehicle).join()               # giữ tại chỗ, tránh trôi khi đo/log
    time.sleep(SETTLE_S)
    dt = time.perf_counter() - t0
    actual = read_pose(client, vehicle)             # vị trí đã ổn định -> đo sai số cuối
    err = distance_3d(actual, tgt)
    status = "NGẮT" if interrupted else ("TỚI" if reached else "MISS/TIMEOUT")
    log.info("%s | đích NED=(%.1f,%.1f,%.1f) cao=%.1fm | thực=(%.2f,%.2f,%.2f) | sai số=%.3f m | %.2fs | %s",
             wp["name"], wp["x"], wp["y"], wp["z"], altitude_from_ned_z(wp["z"]),
             actual[0], actual[1], actual[2], err, dt, status)
    return {"name": wp["name"], "target": tgt, "actual": actual,
            "error_m": round(err, 3), "time_s": round(dt, 2), "reached": reached,
            "interrupted": interrupted}


def save_trajectory(mission_name, results, out_dir: Path, log) -> None:
    """Vẽ quỹ đạo dự kiến (waypoint) vs vị trí thực đến — minh chứng kỹ thuật."""
    tx = [r["target"][0] for r in results]; ty = [r["target"][1] for r in results]
    ax_ = [r["actual"][0] for r in results]; ay = [r["actual"][1] for r in results]
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.plot(tx, ty, "o--", color="tab:blue", label="waypoint dự kiến")
    ax.plot(ax_, ay, "x-", color="tab:red", label="vị trí thực đến")
    for r in results:
        ax.annotate(r["name"], (r["target"][0], r["target"][1]), textcoords="offset points", xytext=(6, 6))
    ax.set_xlabel("X = Bắc (m)"); ax.set_ylabel("Y = Đông (m)")
    ax.set_title(f"Quỹ đạo mission: {mission_name}")
    ax.set_aspect("equal"); ax.grid(True, alpha=0.3); ax.legend()
    fig.tight_layout()
    out = out_dir / "task5_trajectory.png"
    fig.savefig(str(out), dpi=130)
    plt.close(fig)
    log.info("Lưu quỹ đạo -> %s", out)


def main() -> int:
    args = parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    img_dir = Path(args.img_dir)
    img_dir.mkdir(parents=True, exist_ok=True)
    lidar_dir = Path(args.lidar_dir)
    lidar_dir.mkdir(parents=True, exist_ok=True)
    log = get_logger("waypoint_navigation", args.log_dir, "waypoint_navigation.log")
    log.info("=== Task 5: waypoint navigation ===")

    mission_path = Path(args.mission)
    if not mission_path.exists():
        alt = ROOT / args.mission            # path tương đối không thấy từ CWD -> thử neo theo ROOT repo
        if alt.exists():
            mission_path = alt
        else:
            log.error("Không thấy mission JSON: %s (cũng thử %s)", mission_path, alt)
            return 1
    mission_name, waypoints = load_waypoints(mission_path)
    if not waypoints:                                # edge case: mission rỗng
        log.error("Mission '%s' không có waypoint nào.", mission_name)
        return 1
    log.info("Mission '%s' | %d waypoint | reach<%.1fm, timeout/wp=%.0fs",
             mission_name, len(waypoints), REACH_THRESHOLD_M, WAYPOINT_TIMEOUT_S)

    import cosysairsim as airsim  # cho Vector3r (vẽ đường) + ImageRequest (chụp ảnh)
    client = None
    api_control_on = False
    armed = False
    try:
        client = connect_multirotor(ip=args.ip, port=args.port)
        log.info("confirmConnection OK")
        if args.vehicle not in client.listVehicles():
            log.error("Vehicle '%s' không có %s.", args.vehicle, client.listVehicles())
            return 1

        if args.preview:                              # xem trước: chỉ vẽ, KHÔNG bay
            log.info("PREVIEW: vẽ đường bay để xem trước, không cất cánh.")
            for w in waypoints:
                log.info("  %s: NED=(%.1f,%.1f,%.1f) cao=%.1fm v=%.1f m/s hold=%.0fs",
                         w["name"], w["x"], w["y"], w["z"], altitude_from_ned_z(w["z"]),
                         w["velocity"], w.get("hold_s", 0.0))
            draw_path(airsim, client, read_pose(client, args.vehicle), waypoints, log)
            log.info("Đã vẽ trong viewport. Enter=thoát & GIỮ đường, 'q'=thoát & XOÁ đường.")
            try:
                cmd = input("[preview] Enter=giữ / q=xoá: ").strip().lower()
            except EOFError:
                cmd = ""
            if cmd == "q":
                client.simFlushPersistentMarkers()    # xoá đường waypoint đã vẽ
                log.info("Đã xoá đường bay preview.")
            return 0

        client.enableApiControl(True, args.vehicle)
        api_control_on = True
        client.armDisarm(True, args.vehicle)
        armed = True
        log.info("Takeoff...")
        client.takeoffAsync(timeout_sec=TAKEOFF_TIMEOUT_S, vehicle_name=args.vehicle).join()
        home = read_pose(client, args.vehicle)        # A = vị trí ban đầu (sau takeoff) để quay về khi ngắt
        log.info("Mẹo: ấn Enter khi đang bay -> hover %.0fs tại chỗ rồi bay về điểm đầu A.", INTERRUPT_HOLD_S)

        if not args.no_draw:                          # vẽ đường bay minh hoạ cho demo
            draw_path(airsim, client, home, waypoints, log)

        results = []
        interrupted = False
        mission_t0 = time.perf_counter()
        for wp in waypoints:
            r = fly_waypoint(client, wp, args.vehicle, log)
            r["gps"] = read_gps(client, args.vehicle)            # sensor data tại waypoint
            r["lidar_points"], r["lidar_files"] = (0, []) if args.no_lidar else \
                capture_lidar_at_waypoint(client, args.lidar, args.vehicle, wp["name"], lidar_dir, log)
            log.info("   gps=%s lidar_points(thật)=%d", r["gps"], r["lidar_points"])
            r["images"] = [] if args.no_capture else capture_at_waypoint(
                airsim, client, args.camera, args.vehicle, wp["name"], img_dir, log)
            results.append(r)
            if r.get("interrupted"):                  # Enter giữa đường -> ngắt mission, về A
                interrupted = True
                break
            hold_position(client, args.vehicle, wp.get("hold_s", 0.0), wp["name"], log)  # đứng tại waypoint

        if interrupted:                               # hover 5s tại chỗ rồi bay về vị trí ban đầu A
            hold_position(client, args.vehicle, INTERRUPT_HOLD_S, "NGẮT", log)
            log.info("Bay về vị trí ban đầu A=(%.2f,%.2f,%.2f)...", home[0], home[1], home[2])
            client.moveToPositionAsync(home[0], home[1], home[2], RETURN_VELOCITY_MPS,
                                       vehicle_name=args.vehicle).join()
            back = read_pose(client, args.vehicle)
            log.info("Đã về A | thực=(%.2f,%.2f,%.2f) | sai số=%.3f m",
                     back[0], back[1], back[2], distance_3d(back, home))
        mission_time = time.perf_counter() - mission_t0

        errs = [r["error_m"] for r in results]
        reached = sum(1 for r in results if r["reached"])
        num_imgs = sum(len(r.get("images", [])) for r in results)
        num_pcd = sum(1 for r in results if r.get("lidar_files"))
        log.info("--- TỔNG KẾT ---")
        log.info("Waypoint tới: %d/%d | sai số mean=%.3f max=%.3f min=%.3f m | mission=%.2f s | %d ảnh | %d point cloud",
                 reached, len(results), float(np.mean(errs)), float(np.max(errs)),
                 float(np.min(errs)), mission_time, num_imgs, num_pcd)

        save_trajectory(mission_name, results, out_dir, log)
        summary = {"mission": mission_name, "num_waypoints": len(results),
                   "reached": reached, "mission_time_s": round(mission_time, 2),
                   "error_mean_m": round(float(np.mean(errs)), 3),
                   "error_max_m": round(float(np.max(errs)), 3),
                   "num_images": num_imgs, "num_pointclouds": num_pcd,
                   "reach_threshold_m": REACH_THRESHOLD_M, "interrupted": interrupted,
                   "waypoints": results}
        (out_dir / "task5_mission.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        log.info("Lưu mission log -> %s", out_dir / "task5_mission.json")

        if args.hold:                                 # chế độ chụp tay theo ý muốn trước khi hạ cánh
            manual_capture_loop(airsim, client, args.camera, args.vehicle, img_dir, log)

        log.info("KẾT QUẢ: OK")
        return 0

    except (RuntimeError, ImportError) as exc:
        log.error("THẤT BẠI: %s", exc)
        return 1
    except Exception as exc:
        log.error("LỖI (%s): %s", type(exc).__name__, exc)
        return 1
    finally:                                          # LUÔN hạ an toàn để sim không kẹt
        if client is not None and api_control_on:
            try:
                log.info("Hạ cánh an toàn...")
                client.landAsync(vehicle_name=args.vehicle).join()
                if armed:
                    client.armDisarm(False, args.vehicle)
                client.enableApiControl(False, args.vehicle)
            except Exception as exc:
                log.error("cleanup lỗi: %s", exc)


if __name__ == "__main__":
    sys.exit(main())
