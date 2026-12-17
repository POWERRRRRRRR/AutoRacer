"""Display preflight shared by RC field preparation and the ROS launch guard."""
import os
from pathlib import Path
import subprocess


def check_display():
    """Require an accessible X11/XWayland desktop before opening RC devices."""
    if not os.environ.get("DISPLAY"):
        raise ValueError("无法打开定位地图（RViz），未启动设备。请在车载图形桌面的终端重新准备。")
    if os.environ.get("QT_QPA_PLATFORM", "xcb") not in ("", "xcb"):
        raise ValueError("定位地图（RViz）无法显示，未启动设备。请检查桌面图形设置（Qt xcb）。")
    # A stale DISPLAY, missing X authority or a hung server must not block the
    # operator indefinitely. Keep native Xlib errors outside the owner process.
    try:
        subprocess.run(
            ["/usr/bin/python3", "-I", "-B", "-S", str(Path(__file__).resolve())],
            check=True, timeout=3, stdin=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise ValueError("定位地图（RViz）连接桌面失败，未启动设备。请检查显示权限和图形支持（GLX）。") from exc


if __name__ == "__main__":
    import ctypes as c

    x11 = c.CDLL("libX11.so.6")
    x11.XOpenDisplay.restype = c.c_void_p
    display = c.c_void_p(x11.XOpenDisplay(None))
    if not display:
        raise SystemExit(1)
    try:
        fields = [c.c_int() for _ in range(3)]
        if not x11.XQueryExtension(display, b"GLX", *(c.byref(field) for field in fields)):
            raise SystemExit(1)
    finally:
        x11.XCloseDisplay(display)
