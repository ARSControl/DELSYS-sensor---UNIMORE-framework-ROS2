modify line 24:
# Mapping dictionary: links the unique hardware GUID of each Delsys sensor to a logical ID (Sticker number)

in delsys_bridge/delsys_connector_ros.py line 24

in delsys_bridge/AeroPy/TrignoBase.py insert key and license 

download godot

GODOT_BIN     = os.path.join(BRIDGE_DIR, "Godot_v4.3-stable_linux.x86_64")
BRIDGE_DIR    = os.path.join(DELSYS_DIR, "delsys_bridge")
DELSYS_DIR    = os.path.join(HOME, "delsys-unimore")
HOME          = os.path.expanduser("~")
GODOT_PROJECT_DIR = os.path.join(DELSYS_DIR, "drone-game")
