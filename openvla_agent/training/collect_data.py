import carla
import cv2
import json
import os
import random
import time
import numpy as np

# Import BehaviorAgent
from agents.navigation.behavior_agent import BehaviorAgent

# Create the directory that stores the collected data
os.makedirs("carla_dataset/images", exist_ok=True)

# ==========================================
# 1. Connect to CARLA & Setup Map
# ==========================================
client = carla.Client('localhost', 2000)
client.set_timeout(60.0)

# Map to collect data on (change to Town01, Town02, Town03, etc.)
TARGET_MAP = 'Town1'
world = client.load_world(TARGET_MAP)
active_map_name = world.get_map().name.split('/')[-1]
print(f"Active Map Loaded: {active_map_name}")

# Synchronous Mode (10 FPS)
settings = world.get_settings()
settings.synchronous_mode = True
settings.fixed_delta_seconds = 0.1  # 10 FPS
world.apply_settings(settings)

tm = client.get_trafficmanager(8000)
tm.set_synchronous_mode(True)

# ==========================================
# 2. Spawn Vehicle & Setup BehaviorAgent
# ==========================================
bp_lib = world.get_blueprint_library()
vehicle_bp = bp_lib.filter('vehicle.tesla.model3')[0]

spawn_points = world.get_map().get_spawn_points()
start_spawn = random.choice(spawn_points)
vehicle = world.spawn_actor(vehicle_bp, start_spawn)

# Use BehaviorAgent instead of plain Autopilot so the car follows the planned route and avoids buildings
agent = BehaviorAgent(vehicle, behavior='normal')
destination = random.choice(spawn_points).location
agent.set_destination(destination)

# Camera (256x256 Matching OpenVLA Standard)
cam_bp = bp_lib.find('sensor.camera.rgb')
cam_bp.set_attribute('image_size_x', '256')
cam_bp.set_attribute('image_size_y', '256')
cam_bp.set_attribute('fov', '90')

cam_transform = carla.Transform(carla.Location(x=1.5, z=1.4))
camera = world.spawn_actor(cam_bp, cam_transform, attach_to=vehicle)

latest_image = None

def camera_callback(image):
    global latest_image
    arr = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((image.height, image.width, 4))
    latest_image = arr[:, :, :3][:, :, ::-1]  # BGRA -> RGB

camera.listen(camera_callback)

# ==========================================
# 3. Helper Functions for OpenVLA Mapping
# ==========================================
def determine_instruction(incoming_cmd, steer, throttle, brake):
    """
    Build the language instruction from both the high-level planner command
    and the vehicle's actual behavior (steer/brake).
    """
    # 1. Check for a slow-down/stop command first
    if brake > 0.3:
        return "stop the vehicle safely"
    
    # 2. Take the turn command from the route planner (RoadOption)
    cmd_str = str(incoming_cmd)
    if "Left" in cmd_str:
        return "turn left at the intersection"
    elif "Right" in cmd_str:
        return "turn right at the intersection"
    elif "Straight" in cmd_str:
        return "go straight through the intersection"
    
    # 3. Otherwise, infer from the actual steering value when driving in a normal lane
    if steer < -0.10:
        return "turn left following the lane curve"
    elif steer > 0.10:
        return "turn right following the lane curve"
    else:
        return "drive forward staying in the center of the lane"

def map_carla_to_7dof_action(ctrl):
    """
    Convert a CARLA control (throttle, steer, brake) into an OpenVLA 7-DoF action vector:
    [x, y, z, roll, pitch, yaw, grasp]
    """
    forward_x = float(ctrl.throttle - ctrl.brake)
    yaw_steer = float(ctrl.steer)
    
    return [
        forward_x,  # x (Forward/Backward)
        0.0,        # y (Lateral)
        0.0,        # z (Vertical)
        0.0,        # Roll
        0.0,        # Pitch
        yaw_steer,  # Yaw / Steering angle
        0.0         # Grasp (Unused)
    ]

# ==========================================
# 4. Main Data Collection Loop
# ==========================================
MAX_FRAMES = 15000
data_log = []

print(f"Starting Data Collection on map [{active_map_name}] ({MAX_FRAMES} frames)...")

frame_count = 0
try:
    while frame_count < MAX_FRAMES:
        world.tick()
        if latest_image is None:
            continue

        # Check whether the destination has been reached; if so, pick a new one
        if agent.done():
            new_dest = random.choice(spawn_points).location
            agent.set_destination(new_dest)
            print("--> Destination reached. Set new route target.")

        control = agent.run_step()
        vehicle.apply_control(control)

        # Get the next high-level command from the planner (e.g., RoadOption.LEFT, RoadOption.RIGHT)
        try:
            incoming_cmd = agent._local_planner._waypoint_queue[0][1]
        except (IndexError, AttributeError):
            incoming_cmd = "LANE_FOLLOW"

        img_name = f"frame_{frame_count:05d}.jpg"
        
        # Save the image
        cv2.imwrite(f"carla_dataset/images/{img_name}", cv2.cvtColor(latest_image, cv2.COLOR_RGB2BGR))

        # Build the instruction and the action vector
        instruction = determine_instruction(incoming_cmd, control.steer, control.throttle, control.brake)
        action_vector = map_carla_to_7dof_action(control)

        data_log.append({
            "frame_id": frame_count,
            "image": img_name,
            "instruction": instruction,
            "action": action_vector,
            "carla_raw_control": {
                "throttle": float(control.throttle),
                "steer": float(control.steer),
                "brake": float(control.brake)
            }
        })

        frame_count += 1

        if frame_count % 500 == 0:
            print(f"[{active_map_name}] Frame {frame_count}/{MAX_FRAMES} | Steer: {control.steer:.2f} | Cmd: {instruction}")

        if frame_count % 3000 == 0 and frame_count < MAX_FRAMES:
            new_spawn = random.choice(spawn_points)
            vehicle.set_transform(new_spawn)
            agent.set_destination(random.choice(spawn_points).location)
            print("--> Periodic respawn triggered for dataset diversity.")

except KeyboardInterrupt:
    print("\nManual stop triggered. Saving collected frames...")

finally:
    map_dir = os.path.join("carla_dataset", active_map_name)
    images_dir = os.path.join(map_dir, "images")
    os.makedirs(images_dir, exist_ok=True)
    output_dataset = {
        "metadata": {
            "map_name": active_map_name,
            "total_frames": frame_count,
            "fps": 10
        },
        "data_log": data_log
    }

    json_path = os.path.join(map_dir, "data.json")
    with open("carla_dataset/data.json", "w") as f:
        json.dump(output_dataset, f, indent=2)

    camera.destroy()
    vehicle.destroy()

    settings.synchronous_mode = False
    world.apply_settings(settings)

    print(f"Finished! Total frames saved: {frame_count} on map: {active_map_name}")
    print(f"Saved to: {map_dir}")
