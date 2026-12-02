#!/bin/bash
set -e

cd "$(dirname "$0")"

echo "=== Gravacao LiDAR ATLASCAR2 ==="

lsblk -o NAME,SIZE,TRAN,LABEL,MOUNTPOINTS

read -rp "Caminho de montagem do SSD externo: " SSD

if ! mountpoint -q "$SSD"; then
    echo "ERRO: O disco indicado nao esta montado."
    exit 1
fi

df -h "$SSD"

read -rp "Confirmas que este e o SSD externo? (s/n): " CONFIRMA

if [ "$CONFIRMA" != "s" ]; then
    exit 1
fi

mkdir -p "$SSD/ATLASCAR2/lidar_esquerdo"

export DATA_DIR="$SSD/ATLASCAR2/lidar_esquerdo"

echo "Destino da gravacao: $DATA_DIR"
echo "Pressiona Ctrl+C para terminar."

docker compose run --rm --no-deps gravador

echo "Ficheiros gravados:"
ls -lht "$DATA_DIR"
