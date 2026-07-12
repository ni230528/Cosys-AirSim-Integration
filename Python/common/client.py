
import time
from statistics import mean
from typing import Any, Dict

DEFAULT_IP = "127.0.0.1"
DEFAULT_PORT = 41451


def _import_airsim():
    try:
        import cosysairsim as airsim  # Cosys đổi tên từ `airsim`
        return airsim
    except ImportError as exc:
        raise ImportError(
            "Chưa cài client: pip install -r requirements.txt. Chi tiết: %s" % exc
        ) from exc


def connect_multirotor(ip: str = DEFAULT_IP, port: int = DEFAULT_PORT, timeout_s: float = None):
    """Tạo client + confirmConnection. Ném RuntimeError rõ nếu cầu RPC không thông.

    timeout_s: giới hạn mỗi lệnh RPC (giây). Mặc định None = giữ 3600s của AirSim
    (thực tế = treo mãi). Script chụp ảnh nên đặt vài phút để lỗi rõ thay vì treo câm.
    """
    airsim = _import_airsim()
    if timeout_s is None:
        client = airsim.MultirotorClient(ip=ip, port=port)
    else:
        client = airsim.MultirotorClient(ip=ip, port=port, timeout_value=timeout_s)
    try:
        client.confirmConnection()
    except Exception as exc:
        raise RuntimeError(
            "Không kết nối RPC %s:%d — sim đã Play chưa? (%s)" % (ip, port, exc)
        ) from exc
    return client


def measure_rpc_latency(client, vehicle_name: str = "", samples: int = 20) -> Dict[str, Any]:
    """Đo độ trễ round-trip RPC (ms) qua getMultirotorState() — số đo nấc 4 cho Q1."""
    latencies_ms = []
    for _ in range(samples):
        t0 = time.perf_counter()
        client.getMultirotorState(vehicle_name=vehicle_name)
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)
    return {
        "samples": samples,
        "mean_ms": round(mean(latencies_ms), 3),
        "min_ms": round(min(latencies_ms), 3),
        "max_ms": round(max(latencies_ms), 3),
    }
