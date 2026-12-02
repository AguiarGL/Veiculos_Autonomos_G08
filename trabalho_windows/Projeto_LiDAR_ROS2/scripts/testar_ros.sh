#!/usr/bin/env bash
# Executar em Ubuntu com Docker, dentro da pasta do projeto.
set -euo pipefail
cd "$(dirname "$0")/.."
trap 'docker compose --profile replay down' EXIT
docker compose build
for intervalo in video_1 video_2; do
  export INTERVALO="$intervalo"
  export OUTPUT_DIR="./resultados/ros_${intervalo}_$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$OUTPUT_DIR"
  docker compose --profile replay up -d
  codigo=$(docker wait "$(docker compose ps -q verificar)")
  docker compose logs --no-color > "$OUTPUT_DIR/compose.log"
  docker compose --profile replay down
  if [ "$codigo" != "0" ]; then
    echo "Falhou: $intervalo. Consultar $OUTPUT_DIR/compose.log" >&2
    exit 1
  fi
  echo "ROS aprovado: $intervalo. Evidência em $OUTPUT_DIR"
done
