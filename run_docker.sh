#!/bin/bash

set -e

cd "$(dirname "$0")"

if [ ! -f "delsys_bridge/Godot_v4.3-stable_linux.x86_64" ]; then
    echo "ERRORE: Godot non trovato."
    echo "Devi mettere Godot qui:"
    echo "  delsys_bridge/Godot_v4.3-stable_linux.x86_64"
    exit 1
fi

chmod +x delsys_bridge/Godot_v4.3-stable_linux.x86_64

xhost +local:docker

docker compose build
docker compose run --rm delsys-demo

