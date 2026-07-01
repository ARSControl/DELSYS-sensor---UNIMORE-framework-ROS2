# AGENTS.md

## Repository Structure
- `docker/` contains the ROS/Godot runtime image definition.
- `docker-compose.yml` runs the source-mounted application and stores ROS build artifacts in named volumes.
- `delsys_bridge/` contains the Delsys API integration, hardware socket bridge, and calibration state.
- `ros2_ws/` contains ROS 2 packages for custom interfaces, EMG processing, IMU processing, and drone control.
- `drone-game/` contains the Godot project and Godot-native assets.
- `public/images/` contains application-facing images used by the Python UI and documentation.
- `config/` contains tracked examples only. Real local hardware config files are ignored.

## Docker And Make Workflow
- Build the runtime image with `make build`.
- Build the mounted ROS workspace with `make ros-build`.
- Start the application with `make up`.
- Use `make shell` for an interactive container and `make logs` for service logs.
- Use `make clean` only when you intentionally want to remove Compose volumes, including ROS build outputs.

## Secrets And Local Config
- Never commit `.env`.
- Copy `.env.example` to `.env` and fill `DELSYS_API_KEY` and `DELSYS_API_LICENSE`.
- Never commit `config/sensors.json`.
- Copy `config/sensors.example.json` to `config/sensors.json` and enter each Delsys sensor GUID prefix, logical `sensor_id`, and `role` (`EMG` or `IMU`).
- Do not hardcode Delsys credentials or sensor GUIDs in Python, ROS launch files, or Docker files.

## Subsystem Notes
- `delsys_bridge/delsys_connector_socket_ros.py` scans Delsys sensors, maps channels using `config/sensors.json`, and streams JSON frames to ROS socket servers.
- `delsys_bridge/AeroPy/TrignoBase.py` validates the Delsys base using environment credentials.
- `ros2_ws/src/emg_processing` listens on TCP 9002 and publishes normalized `/emgX` topics.
- `ros2_ws/src/imu_processing` listens on TCP 9001 and publishes `/accxX` through `/gyrozX` topics.
- `ros2_ws/src/drone_controller` listens on TCP 9003 and publishes `/drone/cmd_vel` for Godot through rosbridge.
- `drone_launcher.py` coordinates ROS nodes, Delsys bridge startup, the PyQt HUD, and the Godot process.

## Files To Treat Carefully
- Do not touch `delsys_bridge/mvc_config.json` unless the user explicitly asks; it is calibration data.
- Do not move Godot project assets out of `drone-game/`.
- Confirm publication rights before sharing `delsys_bridge/resources/`, because it contains Delsys SDK binaries.
