import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # cho `from common...`

from common.client import connect_multirotor, DEFAULT_IP, DEFAULT_PORT
from common.logutil import get_logger
from common.ned import ned_z_from_altitude, distance_3d
from common.paths import ROOT

REACH_M = 1.5           # coi là "đã tới" khi khoảng cách < ngưỡng (m)
WP_TIMEOUT_S = 30.0     # bỏ điểm nếu quá thời gian (s)
POLL_S = 0.2            # chu kỳ poll vị trí + phím (s)
TAKEOFF_TIMEOUT_S = 20.0
PATH_RGBA = [0.15, 0.6, 1.0, 0.5]     # màu đường bay (line strip) vẽ trong world
CORNER_RGBA = [0.1, 0.9, 0.2, 1.0]    # màu chấm 4 góc
waypoint_hold_value = 5


try:                    # msvcrt: đọc phím KHÔNG chặn (Windows)
    import msvcrt
    def poll_key():
        """Trả 'q' nếu vừa ấn q; raise KeyboardInterrupt nếu Ctrl+C; '' nếu không có phím."""
        key = ""
        while msvcrt.kbhit():
            ch = msvcrt.getch()
            if ch == b"\x03":            # Ctrl+C bị getch nuốt -> phát lại thành KeyboardInterrupt
                raise KeyboardInterrupt
            if ch.lower() == b"q":
                key = "q"
        return key
except ImportError:                       # ngoài Windows: tắt phím 'q' (Ctrl+C vẫn hoạt động)
    def poll_key():
        return ""


def parse_args():
    p = argparse.ArgumentParser(description="Bay hình vuông 4 điểm (chỉ bay + dừng, không cảm biến).")
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--vehicle", default="Drone1")
    p.add_argument("--side", type=float, default=10.0, help="cạnh hình vuông (m)")
    p.add_argument("--alt", type=float, default=10.0, help="độ cao bay (m, dương lên)")
    p.add_argument("--hold", type=float, default=waypoint_hold_value, help="giây dừng tại mỗi điểm")
    p.add_argument("--velocity", type=float, default=3.0, help="vận tốc bay (m/s)")
    p.add_argument("--laps", type=int, default=1, help="số vòng vuông (0 = lặp vô hạn tới khi q/Ctrl+C)")
    p.add_argument("--preview", action="store_true", help="chỉ vẽ trước hình vuông trong world, KHÔNG cất cánh")
    p.add_argument("--no-draw", action="store_true", help="không vẽ đường bay minh hoạ khi bay")
    p.add_argument("--log-dir", default=str(ROOT / "Data" / "Logs" / "square"))
    return p.parse_args()


def read_pos(client, vehicle):
    p = client.getMultirotorState(vehicle_name=vehicle).kinematics_estimated.position
    return (p.x_val, p.y_val, p.z_val)


def fly_to(client, target, velocity, vehicle):
    """Bay tới target (poll vị trí + phím q). Trả 'reached'|'timeout'|'q'."""
    client.moveToPositionAsync(target[0], target[1], target[2], velocity,
                               timeout_sec=WP_TIMEOUT_S, vehicle_name=vehicle)
    t0 = time.perf_counter()
    while True:
        if poll_key() == "q":                # ấn q -> huỷ lệnh, báo về main để bay về A
            client.cancelLastTask(vehicle)
            return "q"
        if distance_3d(read_pos(client, vehicle), target) < REACH_M:
            return "reached"
        if time.perf_counter() - t0 > WP_TIMEOUT_S:
            return "timeout"
        time.sleep(POLL_S)


def hold_here(client, seconds, vehicle):
    """Hover đứng yên `seconds` giây (poll phím q). Trả 'q' nếu ngắt, else 'done'."""
    client.hoverAsync(vehicle).join()
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < seconds:
        if poll_key() == "q":
            return "q"
        time.sleep(POLL_S)
    return "done"


def fly_and_hold(client, name, wp, args, vehicle, log):
    """Bay tới 1 điểm rồi dừng. Trả 'q' nếu người dùng ấn q, else 'ok'."""
    log.info("-> %s: bay tới NED=(%.1f,%.1f,%.1f)", name, wp[0], wp[1], wp[2])
    st = fly_to(client, wp, args.velocity, vehicle)
    if st == "q":
        return "q"
    err = distance_3d(read_pos(client, vehicle), wp)
    log.info("   %s: %s (sai số %.2f m) -> dừng %.0fs", name,
             "TỚI" if st == "reached" else "TIMEOUT", err, args.hold)
    return "q" if hold_here(client, args.hold, vehicle) == "q" else "ok"


def safe_land(client, vehicle):
    """Hạ cánh + disarm + trả quyền (hạ cánh bình thường / Ctrl+C lần 1)."""
    client.cancelLastTask(vehicle)
    client.landAsync(vehicle_name=vehicle).join()
    client.armDisarm(False, vehicle)
    client.enableApiControl(False, vehicle)


def draw_square(airsim, client, corners, log):
    """Vẽ hình vuông (đường A->B->C->D->A + 4 chấm góc + nhãn) trong world để xem trước đường bay."""
    client.simFlushPersistentMarkers()                       # xoá đường lần vẽ trước, tránh chồng
    names = [c[0] for c in corners]
    pts = [airsim.Vector3r(c[1][0], c[1][1], c[1][2]) for c in corners]
    client.simPlotLineStrip(pts + [pts[0]], color_rgba=PATH_RGBA, thickness=8.0, is_persistent=True)  # đóng vòng
    client.simPlotPoints(pts, color_rgba=CORNER_RGBA, size=18.0, is_persistent=True)
    client.simPlotStrings(names, pts, scale=1.5, color_rgba=[1.0, 1.0, 1.0, 1.0], duration=1000.0)
    log.info("Đã vẽ hình vuông (4 góc + đường) trong world.")


def main():
    args = parse_args()
    Path(args.log_dir).mkdir(parents=True, exist_ok=True)
    log = get_logger("fly_square", args.log_dir, "square_flight.log")
    log.info("=== Bay hình vuông 4 điểm (chỉ bay + dừng) ===")
    log.info("cạnh=%.0fm cao=%.0fm dừng=%.0fs v=%.1f laps=%s | q=về A rồi hạ, Ctrl+C=hạ tại chỗ, Ctrl+C x2=tắt máy khẩn cấp",
             args.side, args.alt, args.hold, args.velocity, args.laps if args.laps else "vô hạn")

    z = ned_z_from_altitude(args.alt)         # cao dương -> z NED âm
    A = (0.0, 0.0, z)
    B = (args.side, 0.0, z)
    C = (args.side, args.side, z)
    D = (0.0, args.side, z)
    corners = [("A", A), ("B", B), ("C", C), ("D", D)]

    import cosysairsim as airsim              # cho Vector3r (vẽ đường bay trong world)
    client = None
    cleaned = False
    v = args.vehicle
    try:
        client = connect_multirotor(ip=args.ip, port=args.port)
        log.info("confirmConnection OK")
        if v not in client.listVehicles():
            log.error("Vehicle '%s' không có %s.", v, client.listVehicles())
            return 1

        if args.preview:                         # chỉ vẽ trước hình vuông, KHÔNG cất cánh
            log.info("PREVIEW: vẽ trước hình vuông, KHÔNG cất cánh.")
            for name, wp in corners:
                log.info("  %s: NED=(%.1f,%.1f,%.1f) cao=%.1fm", name, wp[0], wp[1], wp[2], args.alt)
            draw_square(airsim, client, corners, log)
            log.info("Đã vẽ trong viewport. Enter=giữ đường & thoát, 'q'=xoá đường & thoát.")
            try:
                cmd = input("[preview] Enter=giữ / q=xoá: ").strip().lower()
            except EOFError:
                cmd = ""
            if cmd == "q":
                client.simFlushPersistentMarkers()
                log.info("Đã xoá đường preview.")
            return 0

        client.enableApiControl(True, v)
        client.armDisarm(True, v)
        log.info("Takeoff...")
        client.takeoffAsync(timeout_sec=TAKEOFF_TIMEOUT_S, vehicle_name=v).join()

        if not args.no_draw:                     # vẽ hình vuông minh hoạ trong world khi bay
            draw_square(airsim, client, corners, log)

        aborted = False
        # bay lên độ cao tại A rồi đi hình vuông A -> B -> C -> D -> A
        if fly_and_hold(client, "A (lên %.0fm)" % args.alt, A, args, v, log) == "q":
            aborted = True

        lap = 0
        while not aborted and (args.laps == 0 or lap < args.laps):
            lap += 1
            log.info("--- vòng %d ---", lap)
            for name, wp in (("B", B), ("C", C), ("D", D), ("A (đóng hình vuông)", A)):
                if fly_and_hold(client, name, wp, args, v, log) == "q":
                    aborted = True
                    break

        if aborted:                            # q -> bay về vị trí ban đầu A rồi hạ cánh
            log.info("q -> DỪNG, bay về vị trí ban đầu A=(0.0,0.0,%.1f)...", z)
            client.moveToPositionAsync(A[0], A[1], A[2], args.velocity, vehicle_name=v).join()

        log.info("Hạ cánh...")
        safe_land(client, v)
        cleaned = True
        log.info("KẾT QUẢ: OK")
        return 0

    except KeyboardInterrupt:
        # Ctrl+C lần 1 -> hạ cánh TẠI CHỖ; Ctrl+C lần 2 (khi đang hạ) -> tắt máy khẩn cấp
        if client is None:
            return 1
        log.info("Ctrl+C -> HẠ CÁNH TẠI CHỖ. (Ctrl+C lần nữa = TẮT MÁY KHẨN CẤP)")
        try:
            safe_land(client, v)
            cleaned = True
        except KeyboardInterrupt:
            log.info("Ctrl+C (2) -> TẮT MÁY KHẨN CẤP: disarm ngay, động cơ dừng.")
            try:
                client.armDisarm(False, v)          # cắt động cơ tức thì
                client.enableApiControl(False, v)
            except Exception:
                pass
            cleaned = True
        except Exception as exc:
            log.error("Lỗi khi hạ cánh: %s", exc)
        return 0

    except (RuntimeError, ImportError) as exc:
        log.error("THẤT BẠI: %s", exc)
        return 1
    except Exception as exc:
        log.error("LỖI (%s): %s", type(exc).__name__, exc)
        return 1
    finally:
        if client is not None and not cleaned:      # lưới an toàn nếu thoát bất thường
            try:
                client.armDisarm(False, v)
                client.enableApiControl(False, v)
            except Exception:
                pass


if __name__ == "__main__":
    sys.exit(main())
