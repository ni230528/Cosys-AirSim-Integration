# Task 1 — Cosys AirSim Setup & Architecture
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # cho `from common...`

from common.client import connect_multirotor, measure_rpc_latency, DEFAULT_IP, DEFAULT_PORT
from common.logutil import get_logger
from common.ned import altitude_from_ned_z
from common.paths import task_log_dir


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Test kết nối RPC (Task 1).")
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--port", type=int, default=DEFAULT_PORT)
    p.add_argument("--vehicle", default="Drone1", help="tên vehicle")
    p.add_argument("--samples", type=int, default=20, help="số mẫu đo độ trễ")
    p.add_argument("--observe", action="store_true",
                   help="chỉ đọc state + đo độ trễ, KHÔNG chiếm quyền điều khiển "
                        "(để chạy song song khi UAV đang được script khác điều khiển bay)")
    p.add_argument("--log-dir", default=str(task_log_dir(1)))
    return p.parse_args()


def main() -> int:
    args = parse_args()
    log = get_logger("connect_test", args.log_dir, "connect_test.log")
    log.info("=== Task 1: connect test ===")
    log.info("ip=%s port=%d vehicle=%s samples=%d", args.ip, args.port, args.vehicle, args.samples)

    client = None
    api_control_on = False
    try:
        client = connect_multirotor(ip=args.ip, port=args.port)
        log.info("confirmConnection OK")

        vehicles = client.listVehicles()          # check tên vehicle trước
        log.info("Vehicles: %s", vehicles)
        if args.vehicle not in vehicles:
            log.error("Vehicle '%s' không có. Có: %s", args.vehicle, vehicles)
            return 1

        if not args.observe:                       # observe: KHÔNG chiếm quyền (chạy song song lúc drone đang bay)
            client.enableApiControl(True, args.vehicle)
            api_control_on = True
        else:
            log.info("Chế độ OBSERVE: không chiếm quyền điều khiển (đọc state + đo độ trễ).")
        state = client.getMultirotorState(vehicle_name=args.vehicle)  # đọc được kể cả khi không control
        pos = state.kinematics_estimated.position  # NED (m)
        log.info("NED (m): x=%.3f y=%.3f z=%.3f | cao=%.3f m",
                 pos.x_val, pos.y_val, pos.z_val, altitude_from_ned_z(pos.z_val))

        lat = measure_rpc_latency(client, args.vehicle, args.samples)
        log.info("Độ trễ RPC %d mẫu: mean=%.3f min=%.3f max=%.3f ms",
                 lat["samples"], lat["mean_ms"], lat["min_ms"], lat["max_ms"])
        log.info("KẾT QUẢ: OK")
        return 0

    except (RuntimeError, ImportError) as exc:
        log.error("THẤT BẠI: %s", exc)
        return 1
    except Exception as exc:
        log.error("LỖI (%s): %s", type(exc).__name__, exc)
        return 1
    finally:
        if client is not None and api_control_on:  # chỉ trả quyền nếu đã bật
            try:
                client.enableApiControl(False, args.vehicle)
            except Exception as exc:
                log.error("cleanup lỗi: %s", exc)


if __name__ == "__main__":
    sys.exit(main())
