extends Node
 
# -------------------------------------------------------
# ROSBridge — connette Godot a ROS2 via WebSocket
# Si sottoscrive a /drone/cmd_vel (geometry_msgs/Twist)
# e chiama drone.set_ros_velocity() ad ogni messaggio
# -------------------------------------------------------

var socket = WebSocketPeer.new()
var drone_node: CharacterBody3D
var connected = false

const WS_URL = "ws://127.0.0.1:9090"

func _ready():
	# Query the scene tree to cache the active drone instance handle
	drone_node = get_tree().current_scene.get_node_or_null("drone")
	if drone_node == null:
		push_warning("ROSBridge: 'drone' target instance node could NOT be discovered inside the scene tree!")
	
	_connect_to_rosbridge()
 
func _connect_to_rosbridge():
	var err = socket.connect_to_url(WS_URL)
	if err != OK:
		push_error("ROSBridge: Failed to initialize WebSocket connection interface: " + str(err))
		return
	print("ROSBridge: Attempting network link establish handshake with: ", WS_URL)
 
func _process(_delta):
	socket.poll()
	var state = socket.get_ready_state()
 
	match state:
		WebSocketPeer.STATE_OPEN:
			if not connected:
				connected = true
				print("ROSBridge: WebSocket link pipeline successfully established!")
				_subscribe_cmd_vel()
				_subscribe_game_over()
				_subscribe_game_reset()
				# Advertise score telemetry capabilities over the rosbridge server interface
				var advertise = {"op": "advertise", "topic": "/score", "type": "std_msgs/Int32"}
				socket.send_text(JSON.stringify(advertise))
			# Read all incoming data packets available on the current pipeline buffer queue
			while socket.get_available_packet_count() > 0:
				var packet = socket.get_packet()
				var json_str = packet.get_string_from_utf8()
				_handle_message(json_str)
 
		WebSocketPeer.STATE_CLOSED:
			if connected:
				connected = false
				print("ROSBridge: Network pipe disconnected. Attempting automatic reconnection sequence in 2.0 s...")
				await get_tree().create_timer(2.0).timeout
				_connect_to_rosbridge()

func _subscribe_cmd_vel():
	var msg = {"op": "subscribe", "topic": "/drone/cmd_vel", "type": "geometry_msgs/Twist"}
	socket.send_text(JSON.stringify(msg))
	print("ROSBridge: Subscription command broadcast targeted to topic /drone/cmd_vel")

func _subscribe_game_over():
	var msg = {"op": "subscribe", "topic": "/game_over", "type": "std_msgs/Bool"} 
	socket.send_text(JSON.stringify(msg))
	
func _subscribe_game_reset():
	var msg = {"op": "subscribe", "topic": "/game_reset", "type": "std_msgs/Bool"}
	socket.send_text(JSON.stringify(msg))
	print("ROSBridge: Subscription command broadcast targeted to topic /game_reset")
	
func _handle_message(json_str: String):
	var json = JSON.new()
	if json.parse(json_str) != OK:
		return
 
	var data = json.get_data()
	if typeof(data) != TYPE_DICTIONARY or not data.has("topic"):
		return
	var topic = data.get("topic", "")
	var msg_data = data.get("msg", {})
	
	if topic == "/drone/cmd_vel":
		var twist = data["msg"]
		var linear  = twist.get("linear",  {})
		var angular = twist.get("angular", {})
	 
		var lx = float(linear.get("x",  0.0))
		var ly = float(linear.get("y",  0.0))
		var lz = float(linear.get("z",  0.0))
		var az = float(angular.get("z", 0.0))
	 
		if drone_node and drone_node.has_method("set_ros_velocity"):
			drone_node.set_ros_velocity(lx, ly, lz, az)
	elif topic == "/game_over": 
		var raw = msg_data.get("data", false) 
		if raw == true or str(raw) == "true" or raw == "True": 
			print("ROSBridge: Remote session GAME OVER command frame parsed!")
			if get_tree().current_scene.has_method("game_over"): 
				get_tree().current_scene.game_over() 

	elif topic == "/game_reset":
		print("ROSBridge: Global environment system RESET signal received!")
		# Flush stale motion packets accumulated on the buffer to prevent erratic drone jumps upon spawn
		while socket.get_available_packet_count() > 0:
			socket.get_packet()
		
		if get_tree().current_scene.has_method("restart_game"):
			get_tree().current_scene.restart_game()
		
func publish_score(score: int):
	if not connected:
		return
	var msg = {"op": "publish", "topic": "/score", "type": "std_msgs/Int32","msg": {"data": score}}
	socket.send_text(JSON.stringify(msg))
