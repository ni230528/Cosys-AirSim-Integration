import math
from typing import Tuple


def ned_z_from_altitude(alt_m: float) -> float:
    """Độ cao (m, dương lên) -> Z trong NED (âm). "Lên 10 m" => -10."""
    return -alt_m


def altitude_from_ned_z(z_ned: float) -> float:
    """Z trong NED -> độ cao (m, dương lên)."""
    return -z_ned


def distance_3d(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    """Khoảng cách Euclid (m) giữa hai điểm NED — dùng cho reach threshold Task 5."""
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)
