# Cài settings.task<N>.json vào chỗ AirSim đọc (tự xử lý OneDrive-redirect Documents)
import argparse
import shutil
import sys
from pathlib import Path

for _s in (sys.stdout, sys.stderr):  # console Windows cp1252 -> ép UTF-8
    try:
        _s.reconfigure(encoding="utf-8")
    except (AttributeError, ValueError):
        pass

sys.path.insert(0, str(Path(__file__).resolve().parent))  # cho `from common...`

from common.paths import airsim_settings_target, ROOT


def main() -> int:
    p = argparse.ArgumentParser(description="Copy settings.task<N>.json -> chỗ AirSim đọc thật.")
    p.add_argument("settings", help="đường dẫn file settings.task<N>.json cần cài")
    args = p.parse_args()

    src = Path(args.settings)
    if not src.exists():
        src = ROOT / args.settings   # thử theo gốc project nếu không thấy theo CWD
    if not src.exists():
        print("Không thấy file:", args.settings, "(thử cả theo gốc project)")
        return 1

    dst = airsim_settings_target()
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists():
        shutil.copy(dst, dst.with_name("settings.bak.json"))  # backup bản cũ
    shutil.copy(src, dst)

    print("Đã cài:", src.name, "->", dst)
    print("⚠ Đóng editor rồi mở lại để nạp settings mới.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
