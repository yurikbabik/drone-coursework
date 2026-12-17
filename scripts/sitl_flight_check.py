#!/usr/bin/env python3
"""Польотна перевірка стабільності ArduPilot SITL (без ROS): зліт, висіння, посадка.

Підключається до MAVProxy-виходу ardupilot_sitl (типово udp:127.0.0.1:14550).
Кроки: GUIDED -> arm -> takeoff на --alt м -> висіння --hover с (час симуляції)
-> LAND -> очікування disarm. Тайм-аути рахуються в часі симуляції (time_boot_ms),
тому перевірка коректна й при RTF < 1; загальна межа реального часу --wall-timeout.

Критерії «стабільно» (можна змінити аргументами):
  * висота досягнута (>= 90 % цілі) за --climb-timeout с симуляції;
  * під час висіння: СКВ висоти <= --max-alt-std, горизонтальний дрейф <= --max-drift,
    максимальний крен/тангаж <= --max-tilt градусів;
  * посадка і disarm за --land-timeout с симуляції.
Код виходу 0 — перевірку пройдено, 1 — ні, 2 — немає зв'язку/збій до зльоту.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time

from pymavlink import mavutil

EARTH_R = 6378137.0  # м


class Vehicle:
    def __init__(self, url: str, wall_timeout: float):
        self.m = mavutil.mavlink_connection(url, source_system=250)
        self.deadline = time.monotonic() + wall_timeout
        self.sim_ms = 0
        self.rel_alt = None
        self.pos_ne = None
        self.origin = None
        self.att = (0.0, 0.0)
        self.armed = False
        self.mode = ""
        self.texts: list[str] = []

    def check_wall(self):
        if time.monotonic() > self.deadline:
            raise TimeoutError("перевищено межу реального часу --wall-timeout")

    def pump(self, timeout: float = 1.0):
        """Обробляє одне повідомлення й оновлює стан."""
        self.check_wall()
        msg = self.m.recv_match(blocking=True, timeout=timeout)
        if msg is None:
            return None
        t = msg.get_type()
        if hasattr(msg, "time_boot_ms"):
            self.sim_ms = max(self.sim_ms, msg.time_boot_ms)
        if t == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.mode = mavutil.mode_string_v10(msg)
        elif t == "GLOBAL_POSITION_INT":
            self.rel_alt = msg.relative_alt / 1000.0
            # Горизонтальна позиція з GLOBAL_POSITION_INT (LOCAL_POSITION_NED через
            # MAVProxy приходить нерегулярно): локальна проєкція lat/lon у метри.
            lat, lon = msg.lat * 1e-7, msg.lon * 1e-7
            if self.origin is None:
                self.origin = (lat, lon)
            self.pos_ne = (
                math.radians(lat - self.origin[0]) * EARTH_R,
                math.radians(lon - self.origin[1]) * EARTH_R * math.cos(math.radians(lat)),
            )
        elif t == "ATTITUDE":
            self.att = (math.degrees(msg.roll), math.degrees(msg.pitch))
        elif t == "STATUSTEXT":
            self.texts.append(msg.text)
        return msg

    def sim_s(self) -> float:
        return self.sim_ms / 1000.0

    def wait(self, cond, sim_timeout: float, what: str, every=None) -> bool:
        start = self.sim_s()
        while self.sim_s() - start < sim_timeout:
            self.pump()
            if every:
                every()
            if cond():
                return True
        print(f"  ✗ тайм-аут ({sim_timeout:.0f} с симуляції): {what}")
        return False

    def request_streams(self, hz: int = 10):
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, hz, 1)

    def set_mode(self, mode: str):
        self.m.set_mode(self.m.mode_mapping()[mode])

    def arm(self):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                     1, 0, 0, 0, 0, 0, 0)

    def takeoff(self, alt: float):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                                     0, 0, 0, 0, 0, 0, alt)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--url", default="udp:127.0.0.1:14550")
    ap.add_argument("--alt", type=float, default=1.5)
    ap.add_argument("--hover", type=float, default=15.0, help="Висіння, с симуляції")
    ap.add_argument("--climb-timeout", type=float, default=30.0)
    ap.add_argument("--land-timeout", type=float, default=40.0)
    ap.add_argument("--arm-timeout", type=float, default=120.0, help="Очікування готовності, с сим.")
    ap.add_argument("--wall-timeout", type=float, default=1800.0)
    ap.add_argument("--max-alt-std", type=float, default=0.10)
    ap.add_argument("--max-drift", type=float, default=0.50)
    ap.add_argument("--max-tilt", type=float, default=10.0)
    ap.add_argument("--json", help="Зберегти результат у JSON-файл")
    args = ap.parse_args()

    v = Vehicle(args.url, args.wall_timeout)
    result = {"passed": False}
    wall0 = time.monotonic()
    try:
        print(f"Підключення до {args.url} ...")
        if v.m.wait_heartbeat(timeout=60) is None:
            print("  ✗ немає HEARTBEAT"); return 2
        v.request_streams()
        if not v.wait(lambda: v.rel_alt is not None, 30, "телеметрія"):
            return 2
        sim0 = v.sim_s()

        # Готовність: повторюємо GUIDED + arm, доки не заармиться (EKF/GPS можуть ще сходитися).
        print("GUIDED + arm ...")
        last_try = -10.0

        def try_arm():
            nonlocal last_try
            if v.sim_s() - last_try >= 3.0 and not v.armed:
                last_try = v.sim_s()
                v.set_mode("GUIDED")
                v.arm()
        if not v.wait(lambda: v.armed and v.mode == "GUIDED", args.arm_timeout, "arm у GUIDED",
                      every=try_arm):
            print("  повідомлення ArduPilot:", " | ".join(v.texts[-6:]))
            return 2
        t_armed = v.sim_s()
        print(f"  ✓ armed через {t_armed - sim0:.1f} с симуляції")

        print(f"Зліт на {args.alt} м ...")
        v.takeoff(args.alt)
        ok_climb = v.wait(lambda: v.rel_alt >= 0.9 * args.alt, args.climb_timeout, "набір висоти")
        t_climb = v.sim_s() - t_armed
        result.update(climb_ok=ok_climb, climb_s=round(t_climb, 2))
        if not ok_climb:
            raise RuntimeError("зліт не вдався")
        print(f"  ✓ висота {v.rel_alt:.2f} м за {t_climb:.1f} с симуляції")

        print(f"Висіння {args.hover} с симуляції ...")
        alts, ne, tilts = [], [], []
        t0 = v.sim_s()
        wall_h0 = time.monotonic()
        while v.sim_s() - t0 < args.hover:
            msg = v.pump()
            if msg is None:
                continue
            if msg.get_type() == "GLOBAL_POSITION_INT":
                alts.append(v.rel_alt)
                ne.append(v.pos_ne)
            elif msg.get_type() == "ATTITUDE":
                tilts.append(max(abs(v.att[0]), abs(v.att[1])))
            if not v.armed:
                raise RuntimeError("неочікуване роззброєння під час висіння")
        rtf_hover = args.hover / max(time.monotonic() - wall_h0, 1e-6)
        n0 = ne[0]
        drift = max(math.hypot(n - n0[0], e - n0[1]) for n, e in ne)
        alt_std = statistics.pstdev(alts)
        result.update(
            hover_alt_mean=round(statistics.fmean(alts), 3), hover_alt_std=round(alt_std, 3),
            hover_drift_m=round(drift, 3), hover_max_tilt_deg=round(max(tilts), 2),
            rtf_during_hover=round(rtf_hover, 3), samples=len(alts), pos_samples=len(ne),
            pos_unique=len({(round(n, 3), round(e, 3)) for n, e in ne}),
        )
        print(f"  висота {result['hover_alt_mean']:.2f} м, СКВ {alt_std:.3f} м, дрейф {drift:.3f} м, "
              f"макс. нахил {max(tilts):.1f}°, RTF під час висіння {rtf_hover:.2f}")

        print("LAND ...")
        v.set_mode("LAND")
        t_land0 = v.sim_s()
        ok_land = v.wait(lambda: not v.armed, args.land_timeout, "посадка і disarm")
        result.update(land_ok=ok_land, land_s=round(v.sim_s() - t_land0, 2))
        if ok_land:
            print(f"  ✓ сів і роззброївся за {result['land_s']:.1f} с симуляції")

        result["passed"] = bool(
            ok_climb and ok_land and alt_std <= args.max_alt_std and drift <= args.max_drift
            and max(tilts) <= args.max_tilt
        )
    except (RuntimeError, TimeoutError) as exc:
        print(f"  ✗ {exc}")
        result["error"] = str(exc)
        try:
            v.set_mode("LAND")
        except Exception:  # noqa: BLE001 — найкраща спроба безпечно завершити
            pass
    finally:
        result["wall_s"] = round(time.monotonic() - wall0, 1)
        result["ap_messages"] = v.texts[-10:]
        if args.json:
            with open(args.json, "w", encoding="utf-8") as f:
                json.dump(result, f, ensure_ascii=False, indent=2)

    print("РЕЗУЛЬТАТ:", "СТАБІЛЬНО (пройдено)" if result["passed"] else "НЕ ПРОЙДЕНО")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
