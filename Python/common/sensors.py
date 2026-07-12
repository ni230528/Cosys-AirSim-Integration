"""Giải mã dữ liệu cảm biến AirSim: ảnh RGB/depth + point cloud LiDAR.

Hàm dùng CHUNG cho capture_images (T2), capture_lidar (T3), compare_sensors (T4).
Để các script task KHÔNG import lẫn nhau — chỉ phụ thuộc module chung này.
"""
import numpy as np


def decode_rgb(resp) -> np.ndarray:
    """ImageResponse (Scene) -> mảng RGB (H, W, 3) uint8."""
    buf = np.frombuffer(resp.image_data_uint8, dtype=np.uint8)
    ch = buf.size // (resp.height * resp.width)   # 3 (RGB) hoặc 4 (RGBA)
    return buf.reshape(resp.height, resp.width, ch)[:, :, :3]  # bỏ alpha nếu có


def decode_depth(airsim, resp) -> np.ndarray:
    """ImageResponse (DepthPlanar, pixels_as_float) -> mảng (H, W) đơn vị MÉT."""
    return np.array(airsim.list_to_2d_float_array(resp.image_data_float, resp.width, resp.height))


def get_points(client, lidar: str, vehicle: str):
    """getLidarData -> (điểm (N, 3) hệ NED mét, LidarData). (0,3) rỗng nếu không có điểm."""
    data = client.getLidarData(lidar_name=lidar, vehicle_name=vehicle)
    pts = np.array(data.point_cloud, dtype=np.float32)  # point_cloud là mảng phẳng [x,y,z,...]
    if pts.size < 3:                                     # edge case: point cloud rỗng
        return np.empty((0, 3), dtype=np.float32), data
    return pts.reshape(-1, 3), data
