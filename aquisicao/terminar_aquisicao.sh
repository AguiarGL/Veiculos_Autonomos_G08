#!/bin/bash
set -e

cd "$(dirname "$0")"

echo "A terminar os serviços..."

docker compose --profile "*" down --remove-orphans

echo "Contentores ativos:"
docker ps

echo "Aquisição terminada."
