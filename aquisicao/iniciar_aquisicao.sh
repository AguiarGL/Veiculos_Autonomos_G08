#!/bin/bash
set -e

cd "$(dirname "$0")"

echo "=== ATLASCAR2 - LiDAR esquerdo ==="

echo "A verificar a ligação ao sensor..."

if ! timeout 3 bash -c 'true < /dev/tcp/192.168.0.5/2111'; then
    echo "ERRO: LiDAR inacessível."
    echo "Verificar alimentação, Ethernet e IP."
    exit 1
fi

echo "Ligação TCP estabelecida."

docker compose up -d --no-build \
    driver geometria processamento

echo "A verificar a receção de dados..."

docker compose run --rm --no-deps driver \
    timeout 15s ros2 topic echo --once \
    /left_laser/laserscan --no-arr

echo "Aquisição iniciada."
