#!/usr/bin/env python3
"""Ставить вікна Gazebo і RViz поруч: Gazebo — ліва половина робочої області, RViz — права.

Для запису відео (scripts/video_flight1.sh, video_flight2.sh). Працює через libX11 (ctypes),
без wmctrl/xdotool; на Wayland — з вікнами XWayland (Gazebo і RViz запускаються з
QT_QPA_PLATFORM=xcb, див. scripts/env.sh). Робоча область — з _NET_WORKAREA (екран без панелі
й доку GNOME; на 1280x800 — 1210x773). Максимізоване вікно спершу «розмаксимізовується».
Чекає на вікна до --timeout с, потім завершується.

    scripts/arrange_windows.py                 # за робочою областю менеджера вікон
    scripts/arrange_windows.py --area 0,0,1280,800 --timeout 300
"""
import argparse
import ctypes
import ctypes.util
import sys
import time

TITLES = {"gazebo": ("Gazebo Sim",), "rviz": ("RViz",)}


class X11:
    def __init__(self):
        lib = ctypes.util.find_library("X11")
        if not lib:
            raise RuntimeError("libX11 не знайдено")
        self.x = ctypes.cdll.LoadLibrary(lib)
        self.x.XOpenDisplay.restype = ctypes.c_void_p
        self.x.XDefaultRootWindow.restype = ctypes.c_ulong
        self.x.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        self.x.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong),
                                      ctypes.POINTER(ctypes.c_ulong),
                                      ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong)),
                                      ctypes.POINTER(ctypes.c_uint)]
        self.x.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_char_p)]
        self.x.XMoveResizeWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_int,
                                             ctypes.c_uint, ctypes.c_uint]
        self.x.XFlush.argtypes = [ctypes.c_void_p]
        self.x.XInternAtom.restype = ctypes.c_ulong
        self.x.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        self.x.XGetWindowProperty.argtypes = [
            ctypes.c_void_p, ctypes.c_ulong, ctypes.c_ulong, ctypes.c_long, ctypes.c_long, ctypes.c_int,
            ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_ulong),
            ctypes.POINTER(ctypes.POINTER(ctypes.c_long))]
        self.x.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long,
                                      ctypes.c_void_p]
        self.x.XFree.argtypes = [ctypes.c_void_p]
        self.dpy = self.x.XOpenDisplay(None)
        if not self.dpy:
            raise RuntimeError("немає доступу до X-дисплея (DISPLAY)")
        self.root = self.x.XDefaultRootWindow(self.dpy)

    def windows(self, win=None):
        """Усі вікна дерева з назвами: [(id, назва)]."""
        win = self.root if win is None else win
        root, parent = ctypes.c_ulong(), ctypes.c_ulong()
        children, count = ctypes.POINTER(ctypes.c_ulong)(), ctypes.c_uint()
        if not self.x.XQueryTree(self.dpy, win, ctypes.byref(root), ctypes.byref(parent),
                                 ctypes.byref(children), ctypes.byref(count)):
            return []
        ids = [children[i] for i in range(count.value)]
        if children:
            self.x.XFree(children)
        found = []
        for wid in ids:
            name = ctypes.c_char_p()
            if self.x.XFetchName(self.dpy, wid, ctypes.byref(name)) and name.value:
                found.append((wid, name.value.decode("utf-8", "replace")))
            found.extend(self.windows(wid))
        return found

    def atom(self, name):
        return self.x.XInternAtom(self.dpy, name.encode(), 0)

    def workarea(self):
        """(x, y, ширина, висота) робочої області або None."""
        typ, fmt, n, rest = ctypes.c_ulong(), ctypes.c_int(), ctypes.c_ulong(), ctypes.c_ulong()
        data = ctypes.POINTER(ctypes.c_long)()
        ok = self.x.XGetWindowProperty(self.dpy, self.root, self.atom("_NET_WORKAREA"), 0, 4, 0, 0,
                                       ctypes.byref(typ), ctypes.byref(fmt), ctypes.byref(n),
                                       ctypes.byref(rest), ctypes.byref(data))
        if ok != 0 or n.value < 4 or not data:
            return None
        area = tuple(int(data[i]) for i in range(4))
        self.x.XFree(data)
        return area

    def unmaximize(self, wid):
        """Запит до менеджера вікон: прибрати _NET_WM_STATE_MAXIMIZED_HORZ/VERT (EWMH)."""
        class ClientMessage(ctypes.Structure):
            _fields_ = [("type", ctypes.c_int), ("serial", ctypes.c_ulong), ("send_event", ctypes.c_int),
                        ("display", ctypes.c_void_p), ("window", ctypes.c_ulong),
                        ("message_type", ctypes.c_ulong), ("format", ctypes.c_int),
                        ("data", ctypes.c_long * 5), ("pad", ctypes.c_long * 24)]
        ev = ClientMessage(type=33, send_event=1, window=wid, message_type=self.atom("_NET_WM_STATE"),
                           format=32)
        ev.data[0] = 0  # _NET_WM_STATE_REMOVE
        ev.data[1] = self.atom("_NET_WM_STATE_MAXIMIZED_HORZ")
        ev.data[2] = self.atom("_NET_WM_STATE_MAXIMIZED_VERT")
        ev.data[3] = 1
        mask = (1 << 19) | (1 << 20)  # SubstructureNotify | SubstructureRedirect
        self.x.XSendEvent(self.dpy, self.root, 0, mask, ctypes.byref(ev))
        self.x.XFlush(self.dpy)

    def move_resize(self, wid, x, y, w, h):
        self.unmaximize(wid)
        time.sleep(0.5)
        self.x.XMoveResizeWindow(self.dpy, wid, x, y, w, h)
        self.x.XFlush(self.dpy)


def find(windows, titles):
    for wid, name in windows:
        if any(t in name for t in titles):
            return wid, name
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--area", default="", help="x,y,ширина,висота; типово _NET_WORKAREA або 0,0,1280,800")
    ap.add_argument("--title-bar", type=int, default=37, help="висота заголовка вікна, px")
    ap.add_argument("--timeout", type=float, default=300.0, help="скільки чекати на вікна, с")
    a = ap.parse_args()
    x11 = X11()
    area = tuple(int(v) for v in a.area.split(",")) if a.area else (x11.workarea() or (0, 0, 1280, 800))
    ax, ay, aw, ah = area
    half, h = aw // 2, ah - a.title_bar  # розмір вмісту вікна; заголовок додає менеджер вікон
    places = {"gazebo": (ax, ay, half, h), "rviz": (ax + half, ay, aw - half, h)}
    print(f"[arrange_windows] робоча область {area}", flush=True)
    done, deadline = {}, time.monotonic() + a.timeout
    while time.monotonic() < deadline and len(done) < len(places):
        wins = x11.windows()
        for key, titles in TITLES.items():
            hit = find(wins, titles)
            if hit and key not in done:
                time.sleep(3.0)  # дати вікну домалюватися, інакше менеджер вікон перекриє розміри
                x11.move_resize(hit[0], *places[key])
                done[key] = hit
                print(f"[arrange_windows] {hit[1]!r} -> {places[key]}", flush=True)
        time.sleep(1.0)
    # Повтор через кілька секунд: Qt іноді відновлює власну геометрію після першого показу.
    time.sleep(5.0)
    for key, (wid, _) in done.items():
        x11.move_resize(wid, *places[key])
    missing = sorted(set(places) - set(done))
    if missing:
        print(f"[arrange_windows] не знайдено вікон: {', '.join(missing)}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
