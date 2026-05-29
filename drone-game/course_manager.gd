extends Node3D

# Configurable Scene Dependencies
@export var ring_scene: PackedScene
@export var distance_between_rings: float = 20.0 # Inter-ring distance gap spanning across the local Z axis
var position_z_next_ring = -30.0 # Initial absolute tracking anchor coordinates for the very first ring entry

func _ready():
	# Procedurally instantiate the first 5 rings to populate the tracking course runway at startup
	for i in range(5):
		add_new_ring()

func add_new_ring():
	var new = ring_scene.instantiate()
	add_child(new)
	# Connect the crossing event signal to handle endless track generation pipelines
	new.past_drone.connect(_on_ring_surpassed)
	# Randomize radial sizing bounds to diversify obstacle maneuvering difficulty
	var raggio_casuale = randf_range(2.0, 4.0)
	new.setup_ring(raggio_casuale)
	# Procedurally scatter ring positions along horizontal (X) and vertical (Y) coordinate frames
	var x_random = randf_range(-5.0, 5.0)
	var y_random = randf_range(1.0, 6.0)
	# Assign structural global coordinate vectors and rotate the mesh to look down the flight corridor
	new.global_position = Vector3(x_random, y_random, position_z_next_ring)
	new.rotation_degrees = Vector3(90, 0, 0)
	# Push the placement boundary target systematically backward along the negative Z flight path axis
	position_z_next_ring -= distance_between_rings
	
	print("Procedural Track: Instantiated target ring with custom radius: ", raggio_casuale)

func _on_ring_surpassed():
	add_new_ring()
	
func _on_drone_overcomes_ring():
	add_new_ring() # Dynamically sequences a fresh obstacle element onto the back of the queue row

func reset_course():
	print("CourseManager: Initiating environment teardown and flight path regeneration...")
	
	# Purge all old active ring node elements currently living inside the script tree hierarchy branch
	for child in get_children():
		child.queue_free()
		
	# Reset baseline longitudinal coordinate step tracking matrices
	position_z_next_ring = -30.0
	
	# Yield execution state until the active engine frame loop concludes. 
	# This guarantees that stale instances are garbage-collected prior to spawning fresh geometry objects.
	await get_tree().process_frame
	
	# Populates the refreshed level area with a pristine configuration array of 5 tracking rings
	for i in range(5):
		add_new_ring()
		
