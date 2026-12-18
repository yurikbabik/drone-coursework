# Т1: базовий запуск (пробний запуск перед відео, 2026-12-18)

Команда (як `scripts/video_flight1.sh`, але без маршруту):

    scripts/run_mission.sh --background video:=true scenario:=T2_route mode:=hover run_id:=T1_hover_20261218_103700

- `check_topics.sh` — вивід `scripts/check_topics.sh`. Запущено, коли дрон ще стояв на землі
  (стан CHECK_READINESS / ARMING).
- `services_tf.txt` — сервіси `/ap/v1/*`, список вузлів, TF під час зависання (стан HOVERING) і дерево кадрів.
- `summary.json`, `events.csv` — з `log/runs/T1_hover_20261218_103700/` (mission_logger).
  `trajectory.csv` у режимі hover порожній: логер не записує траєкторію.

Повний журнал запуску лишився локально: `log/mission_20261218_103706.log` (не в git).
