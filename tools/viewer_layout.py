#!/usr/bin/env python3
"""Arrange the sim's windows on one screen: the MuJoCo 3D viewer top-left, the match manager panel (:8092) under
it, and the referee panel (:8090) down the right-hand side.

    +--------------------------+-----------+
    |                          |           |
    |   MuJoCo viewer (16:9)   |  referee  |
    |                          |   panel   |
    +--------------------------+  (:8090)  |
    |  match manager (:8092)   |           |
    +--------------------------+-----------+

`./robocup_sim up` runs this by itself when it opens the viewer and the referee (role all, or sim without
--no-match; skip it with --no-layout). Run it by hand to re-arrange the windows:

    python3 tools/viewer_layout.py                 # wait for the viewer and the panels, then arrange
    python3 tools/viewer_layout.py --split 0.6     # viewer column 60% of the screen width

X11 only (also XWayland, e.g. GNOME on Wayland). Needs no extra packages: the viewer is moved with libX11 (EWMH
_NET_MOVERESIZE_WINDOW), and the panels open as app windows of a Chromium-family browser (Chrome, Chromium, Edge,
Brave) with their own profile under ~/.cache/robocup_sim/layout/. With no such browser the viewer is still placed
and the panel URLs are printed. Python 3.10+, standard library only.

Sim in a container with no browser (sharing the host's X display)? `up` still places the viewer; run this script
on the host as well to open and place the panels (the container's ports must be reachable from the host, e.g.
--network host).

Re-running it re-arranges panels already open instead of opening them again.
"""
from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import html
import os
import re
import shutil
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

BROWSERS = ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "microsoft-edge",
            "brave-browser")


def log(msg: str) -> None:
    print(f"[layout] {msg}", flush=True)


# ------------------------------------------------------------------ X11 via ctypes
class XClientMessageEvent(ctypes.Structure):
    _fields_ = [("type", ctypes.c_int), ("serial", ctypes.c_ulong), ("send_event", ctypes.c_int),
                ("display", ctypes.c_void_p), ("window", ctypes.c_ulong), ("message_type", ctypes.c_ulong),
                ("format", ctypes.c_int), ("data", ctypes.c_long * 5)]


class XEvent(ctypes.Union):
    _fields_ = [("xclient", XClientMessageEvent), ("pad", ctypes.c_long * 24)]


class X11:
    ClientMessage = 33
    SubstructureRedirectMask = 1 << 20
    SubstructureNotifyMask = 1 << 19

    def __init__(self, display: str | None):
        lib = ctypes.util.find_library("X11") or "libX11.so.6"
        self.x = x = ctypes.cdll.LoadLibrary(lib)
        x.XOpenDisplay.restype = ctypes.c_void_p
        x.XOpenDisplay.argtypes = [ctypes.c_char_p]
        x.XDefaultRootWindow.restype = ctypes.c_ulong
        x.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        x.XInternAtom.restype = ctypes.c_ulong
        x.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        x.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong),
                                 ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong)),
                                 ctypes.POINTER(ctypes.c_uint)]
        x.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_char_p)]
        x.XFree.argtypes = [ctypes.c_void_p]
        x.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long,
                                 ctypes.POINTER(XEvent)]
        x.XFlush.argtypes = [ctypes.c_void_p]
        x.XGetWindowProperty.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_ulong, ctypes.c_long,
                                         ctypes.c_long, ctypes.c_int, ctypes.c_ulong,
                                         ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_int),
                                         ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_ulong),
                                         ctypes.POINTER(ctypes.c_void_p)]
        x.XDisplayWidth.argtypes = x.XDisplayHeight.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.d = x.XOpenDisplay(display.encode() if display else None)
        if not self.d:
            raise RuntimeError(f"cannot open X display {display or os.environ.get('DISPLAY')!r}")
        self.root = x.XDefaultRootWindow(self.d)

    def atom(self, name: str) -> int:
        return self.x.XInternAtom(self.d, name.encode(), 0)

    def _card_prop(self, win: int, name: str, count: int) -> list[int] | None:
        typ, fmt, n, after = ctypes.c_ulong(), ctypes.c_int(), ctypes.c_ulong(), ctypes.c_ulong()
        data = ctypes.c_void_p()
        ok = self.x.XGetWindowProperty(self.d, win, self.atom(name), 0, count, 0, 0, ctypes.byref(typ),
                                       ctypes.byref(fmt), ctypes.byref(n), ctypes.byref(after), ctypes.byref(data))
        if ok != 0 or not data.value:
            return None
        vals = None
        if fmt.value == 32 and n.value >= count:
            v = ctypes.cast(data, ctypes.POINTER(ctypes.c_long))
            vals = [v[i] for i in range(count)]
        self.x.XFree(data)
        return vals

    def title(self, win: int) -> str:
        """_NET_WM_NAME (UTF-8), else WM_NAME."""
        typ, fmt, n, after = ctypes.c_ulong(), ctypes.c_int(), ctypes.c_ulong(), ctypes.c_ulong()
        data = ctypes.c_void_p()
        ok = self.x.XGetWindowProperty(self.d, win, self.atom("_NET_WM_NAME"), 0, 256, 0, self.atom("UTF8_STRING"),
                                       ctypes.byref(typ), ctypes.byref(fmt), ctypes.byref(n), ctypes.byref(after),
                                       ctypes.byref(data))
        if ok == 0 and data.value:
            text = ctypes.string_at(data.value, n.value).decode("utf-8", "replace") if fmt.value == 8 else ""
            self.x.XFree(data)
            if text:
                return text
        name = ctypes.c_char_p()
        if self.x.XFetchName(self.d, win, ctypes.byref(name)) and name.value:
            text = name.value.decode("utf-8", "replace")
            self.x.XFree(name)
            return text
        return ""

    def is_client(self, win: int) -> bool:
        """A managed top-level client window: the window manager has set WM_STATE on it."""
        typ, fmt, n, after = ctypes.c_ulong(), ctypes.c_int(), ctypes.c_ulong(), ctypes.c_ulong()
        data = ctypes.c_void_p()
        ok = self.x.XGetWindowProperty(self.d, win, self.atom("WM_STATE"), 0, 1, 0, 0, ctypes.byref(typ),
                                       ctypes.byref(fmt), ctypes.byref(n), ctypes.byref(after), ctypes.byref(data))
        if data.value:
            self.x.XFree(data)
        return ok == 0 and typ.value != 0

    def frame_extents(self, win: int) -> tuple[int, int, int, int]:
        """Window-manager decoration sizes (left, right, top, bottom); 0s if the WM doesn't say."""
        v = self._card_prop(win, "_NET_FRAME_EXTENTS", 4)
        return (v[0], v[1], v[2], v[3]) if v else (0, 0, 0, 0)

    def workarea(self) -> tuple[int, int, int, int]:
        """The desktop minus panels (_NET_WORKAREA of desktop 0), else the whole screen."""
        v = self._card_prop(self.root, "_NET_WORKAREA", 4)
        if v and v[2] > 0 and v[3] > 0:
            return v[0], v[1], v[2], v[3]
        return 0, 0, self.x.XDisplayWidth(self.d, 0), self.x.XDisplayHeight(self.d, 0)

    def wm_class(self, win: int) -> tuple[str, ...]:
        """WM_CLASS (instance, class)."""
        typ, fmt, n, after = ctypes.c_ulong(), ctypes.c_int(), ctypes.c_ulong(), ctypes.c_ulong()
        data = ctypes.c_void_p()
        ok = self.x.XGetWindowProperty(self.d, win, self.atom("WM_CLASS"), 0, 64, 0, 0, ctypes.byref(typ),
                                       ctypes.byref(fmt), ctypes.byref(n), ctypes.byref(after), ctypes.byref(data))
        if ok != 0 or not data.value:
            return ()
        raw = ctypes.string_at(data.value, n.value) if fmt.value == 8 else b""
        self.x.XFree(data)
        return tuple(p.decode("utf-8", "replace") for p in raw.split(b"\0") if p)

    def find(self, prefix: str, win: int | None = None, depth: int = 0, wm_class: str | None = None) -> int | None:
        """First client window whose WM_CLASS class is wm_class or whose title starts with prefix."""
        win = self.root if win is None else win
        if win != self.root and self.is_client(win):  # (frame windows copy the title but have no WM_STATE)
            if (wm_class and wm_class in self.wm_class(win)[1:]) or (prefix and self.title(win).startswith(prefix)):
                return win
        if depth >= 6:
            return None
        root, parent = ctypes.c_ulong(), ctypes.c_ulong()
        kids, n = ctypes.POINTER(ctypes.c_ulong)(), ctypes.c_uint()
        if not self.x.XQueryTree(self.d, win, ctypes.byref(root), ctypes.byref(parent), ctypes.byref(kids),
                                 ctypes.byref(n)):
            return None
        children = [kids[i] for i in range(n.value)]
        if kids:
            self.x.XFree(kids)
        for c in children:
            hit = self.find(prefix, c, depth + 1, wm_class)
            if hit:
                return hit
        return None

    def _send(self, win: int, message: str, data: list[int]) -> None:
        ev = XEvent()
        ev.xclient.type = self.ClientMessage
        ev.xclient.send_event = 1
        ev.xclient.display = self.d
        ev.xclient.window = win
        ev.xclient.message_type = self.atom(message)
        ev.xclient.format = 32
        for i, v in enumerate(data[:5]):
            ev.xclient.data[i] = v
        self.x.XSendEvent(self.d, self.root, 0, self.SubstructureRedirectMask | self.SubstructureNotifyMask,
                          ctypes.byref(ev))
        self.x.XFlush(self.d)

    def move_resize(self, win: int, x: int, y: int, w: int, h: int) -> None:
        """Fit the window, decorations included, into the cell x/y/w/h: un-maximise, then EWMH move/resize
        (NorthWest gravity: x/y place the frame, w/h size the client; source = pager)."""
        self._send(win, "_NET_WM_STATE", [0, self.atom("_NET_WM_STATE_MAXIMIZED_VERT"),
                                          self.atom("_NET_WM_STATE_MAXIMIZED_HORZ"), 2, 0])
        el, er, et, eb = self.frame_extents(win)
        self._send(win, "_NET_MOVERESIZE_WINDOW",
                   [1 | (0xF << 8) | (2 << 12), x, y, max(100, w - el - er), max(100, h - et - eb)])


# ------------------------------------------------------------------ helpers
def wait_url(url: str, until: float) -> bool:
    while time.monotonic() < until:
        try:
            with urllib.request.urlopen(url, timeout=1.0):
                return True
        except OSError:
            time.sleep(0.5)
    return False


def page_title(url: str) -> str | None:
    """The page's <title>: the browser window is found by it."""
    try:
        with urllib.request.urlopen(url, timeout=2.0) as r:
            m = re.search(rb"<title>(.*?)</title>", r.read(65536), re.S | re.I)
        return html.unescape(m.group(1).decode("utf-8", "replace")).strip() if m else None
    except OSError:
        return None


def panel_class(name: str) -> str:
    """The WM_CLASS the panel windows are opened with: found by it even when the page title changes (e.g. the
    browser translated the page)."""
    return f"robocup_sim_{name}"


def place(xd: "X11", name: str, prefix: str, geom: tuple[int, int, int, int], until: float,
          wm_class: str | None = None) -> bool:
    """Wait for the window (by WM_CLASS, else title prefix), then fit it into geom (twice: some WMs re-place a new
    window)."""
    win = None
    while time.monotonic() < until and not win:
        win = xd.find(prefix, wm_class=wm_class)
        if not win:
            time.sleep(0.5)
    if not win:
        log(f"{name}: no window titled {prefix!r} appeared")
        return False
    for _ in range(2):
        time.sleep(1.0)
        xd.move_resize(win, *geom)
    x, y, w, h = geom
    log(f"{name}: {w}x{h}+{x}+{y}")
    return True


def find_browser(name: str | None) -> str | None:
    for b in ([name] if name else BROWSERS):
        path = shutil.which(b)
        if path:
            return path
    return None


def open_app(browser: str, name: str, url: str, geom: tuple[int, int, int, int], scale: float) -> None:
    x, y, w, h = geom
    profile = Path.home() / ".cache/robocup_sim/layout" / name  # own profile: a separate window at this geometry
    profile.mkdir(parents=True, exist_ok=True)
    cmd = [browser, "--ozone-platform=x11", f"--user-data-dir={profile}", "--no-first-run",
           "--no-default-browser-check", "--disable-session-crashed-bubble", f"--class={panel_class(name)}",
           f"--app={url}",
           f"--window-position={x},{y}", f"--window-size={w},{h}", f"--force-device-scale-factor={scale}"]
    subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     start_new_session=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--display", default=None, help="X display (default $DISPLAY)")
    ap.add_argument("--referee-url", default="http://127.0.0.1:8090")
    ap.add_argument("--manager-url", default="http://127.0.0.1:8092")
    ap.add_argument("--split", type=float, default=0.625,
                    help="viewer column width as a fraction of the screen (default 0.625: 1200 px of 1920)")
    ap.add_argument("--scale", type=float, default=0.8, help="panel zoom (browser device scale factor)")
    ap.add_argument("--browser", default=None, help=f"browser command (default: first of {', '.join(BROWSERS)})")
    ap.add_argument("--no-panels", action="store_true", help="only place the viewer")
    ap.add_argument("--timeout", type=float, default=90.0, help="seconds to wait for the viewer and the panels")
    a = ap.parse_args()

    try:
        xd = X11(a.display)
    except (OSError, RuntimeError) as e:
        log(f"no X11 display, nothing to arrange ({e})")
        return 0
    ax, ay, aw, ah = xd.workarea()
    left = int(aw * a.split)
    view_h = min(ah - 200, left * 9 // 16)  # 16:9 viewer, leaving at least 200 px for the match manager
    geoms = {"viewer": (ax, ay, left, view_h), "manager": (ax, ay + view_h, left, ah - view_h),
             "referee": (ax + left, ay, aw - left, ah)}
    until = time.monotonic() + a.timeout

    place(xd, "viewer", "MuJoCo", geoms["viewer"], until)

    if a.no_panels:
        return 0
    browser = find_browser(a.browser)
    for name, url in (("referee", a.referee_url), ("manager", a.manager_url)):
        if not wait_url(url, max(until, time.monotonic() + 15)):
            log(f"{name} panel {url} not answering; skipped")
            continue
        title = page_title(url) or ""
        if xd.find(title, wm_class=panel_class(name)):
            log(f"{name}: already open, re-arranging")
        elif browser:
            open_app(browser, name, url, geoms[name], a.scale)
        else:
            log(f"{name}: no Chromium-family browser here; open {url} by hand (or run this script where one is)")
            continue
        place(xd, name, title, geoms[name], time.monotonic() + 20, wm_class=panel_class(name))
    return 0


if __name__ == "__main__":
    sys.exit(main())
