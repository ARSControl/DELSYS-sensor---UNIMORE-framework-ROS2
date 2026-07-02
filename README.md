# Delsys Unimore Drone Demo

Dockerized ROS 2, Delsys, and Godot demo for streaming Delsys EMG/IMU signals into a drone visualization.

## PREREQUIREMENT: Docker installed

## Public Setup
1. Copy `.env.example` to `.env` and fill `DELSYS_API_KEY` and `DELSYS_API_LICENSE` (the original script .ev.example is hidden, copy using: `cp .env.example .env` and modify using `nano .env` or `code .env`.
2. Copy `config/sensors.example.json` to `config/sensors.json` and fill each Delsys sensor GUID prefix, logical `sensor_id`, and `role`.
3. Add the Delsys Linux runtime libraries from the Delsys deployment package. If you have `DelsysLinuxDeploymentPackage_2_9_6_1086.zip` in the repository root, extract only the runtime files:
   ```bash
   python3 - <<'PY'
   from pathlib import Path
   from zipfile import ZipFile

   zip_path = Path("DelsysLinuxDeploymentPackage_2_9_6_1086.zip")
   resources = Path("delsys_bridge/resources")
   files = {
       "DelsysLinuxDeploymentPackage_2_9_6_1086/Delsys Linux/TrignoUSB/TrignoCentro.so": resources / "TrignoCentro.so",
       "DelsysLinuxDeploymentPackage_2_9_6_1086/Delsys Linux/TrignoUSB/USBDrivers/libSiUSBXp.so": resources / "libSiUSBXp.so",
       "DelsysLinuxDeploymentPackage_2_9_6_1086/Python-Examples/Console-Demo/resources/libnserial.so": resources / "libnserial.so",
   }
   with ZipFile(zip_path) as z:
       for src, dst in files.items():
           dst.write_bytes(z.read(src))
           dst.chmod(0o755)
   PY
   ```
4. Build the Docker image:
   ```bash
   make build
   ```
5. Build the mounted ROS 2 workspace once:
   ```bash
   make ros-build
   ```
6. Start the application:
   ```bash
   make up
   ```

The Docker image downloads the official Godot 4.3 Linux binary during image build. No local Godot executable is required.

## Useful Commands
- `make shell`: open an interactive shell in the runtime container.
- `make logs`: follow the Compose service logs.
- `make down`: stop the service.
- `make clean`: remove the service and ROS build volumes.

## Publication Notes
Real `.env` and `config/sensors.json` files are ignored. Confirm that the Delsys SDK binaries in `delsys_bridge/resources/` can be redistributed before publishing this repository publicly.
