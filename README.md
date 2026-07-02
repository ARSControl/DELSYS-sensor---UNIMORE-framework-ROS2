# Delsys Unimore Drone Demo

Dockerized ROS 2, Delsys, and Godot demo for streaming Delsys EMG/IMU signals into a drone visualization.

## PREREQUIREMENT: Docker installed

## Public Setup
1. Copy `.env.example` to `.env` and fill `DELSYS_API_KEY` and `DELSYS_API_LICENSE` (the original script .ev.example is hidden, copy using: `cp .env.example .env` and modify using `nano .env` or `code .env`.
2. Copy `config/sensors.example.json` to `config/sensors.json` and fill each Delsys sensor GUID prefix, logical `sensor_id`, and `role`.
3. Build the Docker image:
   ```bash
   make build
   ```
4. Build the mounted ROS 2 workspace once:
   ```bash
   make ros-build
   ```
5. Start the application:
   ```bash
   make up
   ```

The Docker image downloads the official Godot 4.3 Linux binary during image build. No local Godot executable is required.

### WSL2 / WSLg note
On WSL2 with WSLg, the PyQt launcher and Godot can run without a separate Windows X server, but WSLg may not expose the X11 window-manager properties used to dock the Godot window into the PyQt panel. In that case the launcher disables docking automatically and Godot opens as a separate window. Set `GODOT_DOCKING=0` to force this behavior, or use a full external X11 server/window manager if embedded docking is required.

## Useful Commands
- `make shell`: open an interactive shell in the runtime container.
- `make logs`: follow the Compose service logs.
- `make down`: stop the service.
- `make clean`: remove the service and ROS build volumes.

## Publication Notes
Real `.env` and `config/sensors.json` files are ignored. Confirm that the Delsys SDK binaries in `delsys_bridge/resources/` can be redistributed before publishing this repository publicly.
