#!/usr/bin/env bash
# Executar no contentor com rede isolada, /bag só de leitura e /resultados gravável.
set -euo pipefail

bag=${1:-/bag}
saida=${2:-/resultados/teste_ros}
offset=774.603397827
ate=${ROS_TEST_UNTIL_NS:-1796049588710000000}
taxa=${ROS_TEST_RATE:-0.5}
mkdir "$saida"
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
pids=()
iniciar() {
    env --default-signal=INT,TERM setsid "$@" &
    pid=$!
    pids+=("$pid")
}
parar() {
    local i pid
    for ((i=${#pids[@]}-1; i>=0; i--)); do
        pid=${pids[i]}
        kill -INT -- "-$pid" 2>/dev/null || true
    done
    for _ in {1..30}; do
        local ativos=0
        for pid in "${pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then ativos=1; fi
        done
        if (( ! ativos )); then break; fi
        sleep .1
    done
    for pid in "${pids[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
}
trap parar EXIT

iniciar ros2 run lidar_percecao percecao --ros-args --params-file /workspace/ros2_ws/src/lidar_percecao/config/percecao.yaml \
    -p passo:=3 -p publicar_grelha:=true -p entrada_reliable:=true -p entrada_depth:=100 \
    -p "saida_jsonl:=$saida/resultados_ros.jsonl" >"$saida/percecao.log" 2>&1
iniciar ros2 run lidar_percecao visualizacao >"$saida/visualizacao.log" 2>&1
iniciar ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=127.0.0.1 "capabilities:=['connectionGraph']" \
    >"$saida/foxglove.log" 2>&1
export DISPLAY=:98
iniciar Xvfb "$DISPLAY" -screen 0 1280x900x24 -ac >"$saida/xvfb.log" 2>&1
for _ in {1..30}; do
    if [[ -S /tmp/.X11-unix/X98 ]]; then break; fi
    sleep .1
done
iniciar rviz2 --fullscreen -d /workspace/config/lidar.rviz >"$saida/rviz.log" 2>&1
rviz=$pid
iniciar ros2 bag record -s mcap -o "$saida/bag_processado" /tf_static /lidar_percecao/perfil \
    /lidar_percecao/resultados /lidar_percecao/marcadores /lidar_percecao/grelha \
    >"$saida/gravacao.log" 2>&1
iniciar python /workspace/tests/verificar_ros.py "$bag" "$saida/verificacao.json" --offset "$offset" --ate "$ate"
verificador=$pid
for _ in {1..50}; do
    if grep -q 'Perceção ativa' "$saida/percecao.log" && grep -q 'Stereo is NOT SUPPORTED' "$saida/rviz.log"; then break; fi
    sleep .12
done

ros2 bag play "$bag" --start-offset "$offset" --playback-until-nsec "$ate" \
    --rate "$taxa" --delay 1 --disable-keyboard-controls --wait-for-all-acked 1500 \
    --topics /left_laser/laserscan >"$saida/replay.log" 2>&1
wait "$verificador"
kill -0 "$rviz"
ros2 topic info --verbose /lidar_percecao/marcadores >"$saida/rviz_subscricao.txt"
grep -q -E '^Node name: rviz' "$saida/rviz_subscricao.txt"
ffmpeg -hide_banner -loglevel error -f x11grab -video_size 1280x900 -i "$DISPLAY" -frames:v 1 -threads 1 "$saida/rviz.png"
python /workspace/tests/verificar_foxglove.py >"$saida/foxglove_websocket.json"
parar
trap - EXIT
ros2 bag info "$saida/bag_processado" >"$saida/bag_processado_info.txt"
