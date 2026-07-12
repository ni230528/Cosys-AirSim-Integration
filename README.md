# Cosys-AirSim — Mô phỏng cảm biến & điều hướng UAV

Nền thử nghiệm UAV trên **Cosys-AirSim + Unreal Engine 5**, gồm 5 mô-đun: kết nối RPC, camera (RGB + độ sâu), LiDAR, nhiễu cảm biến, và điều hướng waypoint. Toàn bộ điều khiển bằng Python qua API.

## 1. Yêu cầu

- **Unreal Engine 5.5** (Cosys-AirSim chỉ hỗ trợ đúng 5.5)
- **Visual Studio 2022** (toolchain C++ để build plugin)
- **Python ≥ 3.7** (đã chạy tốt trên 3.14)
- Các gói Python: `pip install -r requirements.txt`

## 2. Cấu trúc

```
UnrealProject/     Dự án UE (Blocks 5.5) + plugin AirSim  → build & Play
Python/            5 script chính + common/ (mã dùng chung)
  install_settings.py   cài settings.json đúng chỗ
Configs/
  variants/        settings.json theo từng mô-đun (settings.task<N>.json)
  waypoints/       danh sách điểm đích (mission_*.json)
Data/              log + ảnh + point cloud xuất ra
```

## 3. Cài đặt & chạy mô phỏng

```bash
# 1) Cài gói Python
pip install -r requirements.txt

# 2) Mở UnrealProject/Blocks.uproject bằng UE 5.5 (lần đầu sẽ tự build plugin ~15–40')
#    hoặc build bằng dòng lệnh rồi mở UnrealEditor.

# 3) Cài settings cho mô-đun muốn chạy, rồi RESTART editor và bấm Play
python Python/install_settings.py Configs/variants/settings.task1.json
```

> ⚠ AirSim đọc `settings.json` **lúc editor khởi động** → sau khi đổi settings phải **đóng hẳn editor rồi mở lại + Play**. Với camera, chờ "Compiling Shaders" (góc dưới-phải) về 0 trước khi chụp.

## 4. Chạy từng mô-đun

Mở một terminal khác (giữ editor đang Play):

```bash
python Python/connect_test.py          # Mô-đun 1: kiểm tra kết nối + đo độ trễ RPC
python Python/capture_images.py        # Mô-đun 2: chụp ảnh màu + ảnh độ sâu, đo FPS
python Python/capture_lidar.py         # Mô-đun 3: thu point cloud + đo mật độ điểm
python Python/compare_sensors.py       # Mô-đun 4: so sánh dữ liệu sạch vs nhiễu (seed cố định)
python Python/waypoint_navigation.py   # Mô-đun 5: bay tự động qua chuỗi waypoint
```

Mỗi script đều có `--help` để xem tham số (đường dẫn config, output, seed, timeout…).

**Vài lựa chọn của `waypoint_navigation.py`:**

```bash
python Python/waypoint_navigation.py --mission Configs/waypoints/mission_02.json  # đổi lộ trình
python Python/waypoint_navigation.py --hold        # waypoint cuối hover chờ chụp tay (Enter=chụp, q=hạ)
python Python/waypoint_navigation.py --no-capture  # không tự chụp ảnh mỗi waypoint
python Python/waypoint_navigation.py --no-lidar    # không thu LiDAR
python Python/waypoint_navigation.py --no-draw     # không vẽ đường minh họa trong thế giới ảo
```

## 5. Kết quả xuất ra

- Ảnh: `Data/images/`
- Point cloud: `Data/lidar/`
- Log (có timestamp, đơn vị): `Data/Logs/task_<N>/`
