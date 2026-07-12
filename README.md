# Mặc định: bay + TỰ ĐỘNG chụp RGB/depth mỗi waypoint → land +lidar
python Python/waypoint_navigation.py

# Bay + tự chụp + waypoint cuối hover chờ CHỤP TAY (Enter=chụp, q=hạ cánh)
python Python/waypoint_navigation.py --hold

# Bay, KHÔNG tự chụp, xong hover cho chụp tay 
python Python/waypoint_navigation.py --no-capture --hold

# bay khong lidar
python Python/waypoint_navigation.py --no-lidar

# Bay + log vị trí
python Python/waypoint_navigation.py --no-capture --no-lidar

# Bay nhưng không vẽ đường minh hoạ trong world
python Python/waypoint_navigation.py --no-draw

python Python/waypoint_navigation.py --mission Configs/waypoints/mission_02.json