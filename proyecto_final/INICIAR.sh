#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ ${FORKBOT_CLEAN_ENV:-0} != 1 ]]; then
    exec env -i HOME="$HOME" USER="${USER:-$(id -un)}" \
        PATH=/usr/local/bin:/usr/bin:/bin LANG="${LANG:-C.UTF-8}" \
        DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" \
        WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" \
        DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
        TERM="${TERM:-xterm}" FORKBOT_CLEAN_ENV=1 \
        bash --noprofile --norc "$ROOT/INICIAR.sh" "$@"
fi
mode=v2; rviz=true; record=true; graph=false; validar=0
for arg in "$@"; do
    case "$arg" in
        v1|v2) mode="$arg" ;;
        --rviz) rviz=true ;;
        --record) record=true ;;
        --sin-rviz) rviz=false ;;
        --sin-bag) record=false ;;
        --grafo) graph=true ;;
        --validar) validar=1 ;;
        *) echo "Uso: bash INICIAR.sh [v1|v2] [--sin-rviz] [--sin-bag] [--grafo] [--validar]"; exit 2 ;;
    esac
done
[[ -f /opt/ros/lyrical/setup.bash ]] || { echo 'No se encontro ROS 2 Lyrical'; exit 1; }
set +u
source /opt/ros/lyrical/setup.bash
set -u
cd "$ROOT/workspace"
# Only builds this isolated workspace, never ~/ros2_ws or the earlier V2.
colcon build --symlink-install --packages-select forkbot_final
set +u
source "$ROOT/workspace/install/local_setup.bash"
set -u
prefix=$(ros2 pkg prefix forkbot_final)
[[ "$prefix" == "$ROOT/workspace/install/forkbot_final" ]] || { echo "Paquete incorrecto: $prefix"; exit 1; }
export ROS_DOMAIN_ID=$((80 + $$ % 20))
export GZ_PARTITION="forkbot_consolidado_${mode}_$$"
export GZ_IP=127.0.0.1
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_SOFTWARE=1
export FORKBOT_MODE="$mode"
export FORKBOT_VALIDAR="$validar"
if [[ "$validar" == 1 && "$mode" != v2 ]]; then echo "Validacion fisica requiere v2"; exit 2; fi
export FORKBOT_RESULTS_DIR="$ROOT/resultados/${mode}_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$FORKBOT_RESULTS_DIR"
{
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
    echo "GZ_PARTITION=$GZ_PARTITION"
    echo "GZ_IP=$GZ_IP"
    echo "Paquete=$prefix"
} | tee "$FORKBOT_RESULTS_DIR/entorno.txt"
echo "Resultados: $FORKBOT_RESULTS_DIR"
echo "Para terminar: Ctrl+C en esta terminal."
if [[ "$mode" == v1 ]]; then launch=final.launch.py; else launch=warehouse.launch.py; fi
# Ctrl+C cierra el launch y permite guardar metadata y resumen de la corrida.
trap ':' INT
set +e
ros2 launch forkbot_final "$launch" auto:=true rviz:="$rviz" record:="$record" graph:="$graph" bag_dir:="$FORKBOT_RESULTS_DIR/rosbag" > >(tee "$FORKBOT_RESULTS_DIR/terminal.log") 2>&1
status=$?
if [[ -f "$FORKBOT_RESULTS_DIR/rosbag/metadata.yaml" ]]; then
    ros2 bag info "$FORKBOT_RESULTS_DIR/rosbag" > "$FORKBOT_RESULTS_DIR/rosbag_info.txt"
fi
if [[ -f "$FORKBOT_RESULTS_DIR/rosgraph.dot" ]] && command -v dot >/dev/null; then
    dot -Tpng "$FORKBOT_RESULTS_DIR/rosgraph.dot" -o "$FORKBOT_RESULTS_DIR/rosgraph.png"
fi
python3 "$ROOT/RESUMEN.py" "$FORKBOT_RESULTS_DIR"
echo "Evidencias guardadas: $FORKBOT_RESULTS_DIR"
if [[ "$validar" == 1 ]]; then
    python3 "$ROOT/ACEPTACION.py" "$FORKBOT_RESULTS_DIR"
    valid_status=$?
    if [[ "$valid_status" != 0 ]]; then exit "$valid_status"; fi
fi
exit "$status"
