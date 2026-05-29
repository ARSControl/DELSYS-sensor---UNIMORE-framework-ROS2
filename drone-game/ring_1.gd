extends CSGTorus3D

# State Flags & Reference
var interaction_done := false
var drone_inside : CharacterBody3D = null
var last_y_local := 0.0  

# Detection Threshold Boundaries
var THRESHOLD_CENTER = inner_radius - 0.75 
var EDGE_THRESHOLD = outer_radius + 1 

# Previous Frame Telemetry Registers
var last_z_world := 0.0
var last_x_world := 0.0
var last_y_world := 0.0

var drone_node : CharacterBody3D = null
signal past_drone # Signal emitted to trigger new ring spawn routines

func setup_ring(radius: float):
	inner_radius = radius
	outer_radius = radius + 0.5 # Fixed thickness of 0.5 meters
	# Recalculate dynamic tracking thresholds after updating the mesh radius
	THRESHOLD_CENTER = inner_radius - 0.75
	EDGE_THRESHOLD = outer_radius + 1.0
	
func _ready():
	# Query scene tree at initialization to cache drone object reference
	drone_node = get_tree().current_scene.find_child("drone", true, false) # Cerca il drone nella scena all'avvio
	apply_color(Color(1.0, 0.55, 0.0)) # Arancione
	$AreaPassaggio.body_entered.connect(_on_entered)
	$AreaPassaggio.body_exited.connect(_on_exited)
	print("Ring Ready: Target tracking axis mapped to Local Y framework")
	print("Target Plane Z-Coordinate: ", global_position.z)
	print("Calculated Thresholds -> Center: ", THRESHOLD_CENTER, " | Border: ", EDGE_THRESHOLD)
	
func _on_entered(body):
	if body.name.to_lower() == "drone" and not interaction_done:
		drone_inside = body
		# Register initial contact local Y coordinate position entry
		last_y_local = to_local(body.get_visual_center()).y
		print("Drone in! Start local Y-axis monitoring...")

func _on_exited(body):
	if body == drone_inside:
		drone_inside = null
		print("Drone exited checkpoint area")

func _process(_delta):
	if not drone_node or interaction_done:
		return
		
	var green = drone_node.get_visual_center() 
	var current_z = green.z
	# Checkpoint boundary reference corresponds to global Z spatial plane coordinate
	var finish_z = global_position.z
		
	# Check if the plane boundary threshold was breached during this frame step (supports bidirectional crossings)
	if last_z_world > finish_z and current_z <= finish_z or last_z_world < finish_z and current_z >= finish_z:
		
		# HIGH PRECISION INTERPOLATION CALCULATION 
		# Determine proximity delta from previous frame relative to crossing timeline
		var distance_z_total = last_z_world - current_z
		var how_missed = last_z_world - finish_z
		var t = how_missed / distance_z_total # Linear trajectory completion ratio between frames
		
		# Extrapolate exact spatial intersection (X, Y) vectors precisely at the Z boundary crossing plane
		var x_exact = lerp(last_x_world, green.x, t)
		var y_exact= lerp(last_y_world, green.y, t)
			
		# Compute physical distance deviation relative to the fixed center point of the ring
		var ring_center = Vector2(global_position.x, global_position.y)
		var drone_esatto = Vector2(x_exact, y_exact)
		var final_dist = drone_esatto.distance_to(ring_center)
			
		_pass_currency(Vector3(x_exact, y_exact, finish_z), final_dist)
		emit_signal("past_drone") # Signal generation node to cycle tracking track array
		
	# Cache absolute positional registries to process next frame delta
	last_z_world = current_z
	last_x_world = green.x
	last_y_world = green.y

func _pass_currency(green_world_pos: Vector3, dist: float):
	interaction_done = true
	
	print("      ")
	print("=== CROSSING INTERSECTION DETECTED ===")
	print("RADIAL DISTANCE FROM CENTER: ", dist, " meters")
	
	# Extract localized component deviations to pinpoint pilot steering drift errors
	var local_pos = to_local(green_world_pos)
	print("SCOSTAMENTO LATERALE (X locale): ", local_pos.x)
	print("SCOSTAMENTO LATERALE (Y locale): ", local_pos.y)
	print("SCOSTAMENTO VERTICALE (Z locale): ", local_pos.z)
	
	if dist <= THRESHOLD_CENTER:
		_score(Color.GREEN, 1)
		print("PERFORMANCE SCORING: >>> GREEN CLEAN PASS <<< (Excellent Target Accuracy)")
	elif dist <= EDGE_THRESHOLD:
		_score(Color.RED, -1)
		print("PERFORMANCE SCORING: >>> RED BORDER HIT <<< (Collision with Ring Obstacle)")
	else:
		interaction_done = true # Keep lock state flag verified 
		print("PERFORMANCE SCORING: >>> OUT OF BOUNDS <<< (Missed Target Area, Retry)")
	print("======================================")

func _score(color: Color, points: int):
	apply_color(color)
	# Safely cascade hierarchy queries up to the central world instance script
	var scene = get_tree().current_scene
	if points == 1 and scene.has_method("add_point"):
		scene.add_point()
	elif points == -1 and scene.has_method("add_error"):
		scene.add_error()

func apply_color(new_color: Color):
	var mat = StandardMaterial3D.new()
	mat.albedo_color = new_color
	# Attach material override instance onto the CSGTorus3D geometry mesh
	self.material = mat

func send_score_to_ros(points: int):
	var ros = get_tree().root.get_node_or_null("ROSBridge")
	if ros == null:
		print("ROSBridge network pipeline handler NOT discovered!")
		return   
	ros.publish("/score", { "DataType": "SCORE", "Value": 1 })
