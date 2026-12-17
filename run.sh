#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

IMAGE=uav-nav:jazzy
CONTAINER=uav-nav

in_container() {
  docker run --rm -v "$PWD":/ws "$IMAGE" "$@"
}

require_workspace() {
  [ -f install/local_setup.bash ] || { echo "Спершу виконайте: ./run.sh build" >&2; exit 1; }
}

case "${1:-help}" in
  build)
    docker build -f docker/Dockerfile --target runtime -t "$IMAGE" .
    in_container colcon build --packages-select uav_nav_interfaces uav_nav uav_nav_bringup
    ;;
  test)
    in_container python3 -m pytest src/uav_nav/test -q -p no:cacheprovider \
      --cov=src/uav_nav/uav_nav/core --cov-report=term-missing
    ;;
  start)
    require_workspace
    shift
    docker run --rm --init --name "$CONTAINER" --shm-size 1g \
      -v "$PWD":/ws -p 127.0.0.1:6080:6080 "$IMAGE" scripts/mission.sh "$@"
    ;;
  obstacle)
    docker exec "$CONTAINER" /bin/bash /entrypoint.sh ros2 topic pub --once -w 1 /clicked_point \
      geometry_msgs/msg/PointStamped \
      "{header: {frame_id: map}, point: {x: ${2:?вкажіть X}, y: ${3:?вкажіть Y}}}"
    ;;
  check)
    docker exec "$CONTAINER" /bin/bash /entrypoint.sh python3 scripts/check_system.py
    ;;
  stop)
    docker stop "$CONTAINER"
    ;;
  experiments)
    for name in t2_baseline t3_static t4_dynamic t6_unreachable; do
      "$0" start "$name" || true
    done
    for run in $(seq "${REPEATS:-3}"); do
      for mode in off single converge; do
        "$0" start "t5_smoothing_$mode" "--name=t5_smoothing_${mode}_$run"
      done
    done
    ;;
  report)
    in_container python3 scripts/make_report.py
    in_container python3 scripts/compare_algorithms.py
    ;;
  shell)
    docker exec -it "$CONTAINER" /bin/bash /entrypoint.sh bash
    ;;
  *)
    cat <<'HELP'
Використання: ./run.sh <команда>
  build                       зібрати Docker-образ і пакети ROS 2
  test                        модульні тести з покриттям
  start [сценарій] [--gui] [--record] [--name=каталог]
                              запустити місію; --gui відкриває Gazebo та RViz
                              на http://localhost:6080/vnc.html, --record пише відео
  check                       перевірити теми, сервіси й TF запущеної системи (T1)
  obstacle X Y                додати перешкоду під час польоту, координати карти, м
  stop                        зупинити систему
  experiments                 виконати сценарії T2-T5
  report                      побудувати таблиці та графіки
Сценарії: src/uav_nav_bringup/config/scenarios/*.yaml
HELP
    ;;
esac
