from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]  # common -> Python -> root


def task_log_dir(task_num: int) -> Path:
    return ROOT / "Data" / "Logs" / f"task_{task_num}"


def airsim_settings_target() -> Path:
    """Nơi AirSim đọc settings.json thật — đọc Documents từ registry (xử lý OneDrive redirect)."""
    import os
    import winreg
    key = r"Software\Microsoft\Windows\CurrentVersion\Explorer\User Shell Folders"
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER, key) as k:
        docs = os.path.expandvars(winreg.QueryValueEx(k, "Personal")[0])
    return Path(docs) / "AirSim" / "settings.json"
