import torch
from transformers import AutoModelForVision2Seq, AutoProcessor
from PIL import Image
import json
import numpy as np, carla
from agents.navigation.behavior_agent import BehaviorAgent
from agents.navigation.local_planner import RoadOption
from srunner.autoagents.autonomous_agent import AutonomousAgent
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
try:
    import cv2
except Exception:
    cv2 = None

def get_entry_point():
    return "OpenvlaAgent"

class OpenvlaAgent(AutonomousAgent):   
    def setup(self, path_to_conf_file):
        cfg = json.load(open(path_to_conf_file)) if path_to_conf_file else {}
        self.vla_weight = cfg.get("vla_weight", 0.5)
        self.infer_every = cfg.get("infer_every", 2)      # เรียกโมเดลทุก N tick
        self.video_path = cfg.get("video_path")           # None = ไม่อัดวิดีโอ
        self._vehicle = None
        self._nav = None
        self._step = 0
        self._action = np.zeros(7)
        self._prev_steer = 0.0
        self._cmd = RoadOption.LANEFOLLOW
        self._writer = None
        ckpt_path = cfg.get("ckpt_path", "/home/porramin.sae/openvla/runs/openvla-7b+carla_rlds_dataset+b16+lr-0.0001+lora-r32+dropout-0.0--image_aug")
        self.processor = AutoProcessor.from_pretrained(ckpt_path, trust_remote_code=True)
        self.vla = AutoModelForVision2Seq.from_pretrained(
            ckpt_path, attn_implementation="flash_attention_2",
            torch_dtype=torch.bfloat16, low_cpu_mem_usage=True,
            trust_remote_code=True).to("cuda")
        with open(f"{ckpt_path}/dataset_statistics.json") as f:
            self.vla.norm_stats = json.load(f)
        print("Model ready")

    def sensors(self):
        s = [{"type": "sensor.camera.rgb", "x": 1.5, "y": 0.0, "z": 1.4,
              "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
              "width": 256, "height": 256, "fov": 90, "id": "cam_model"}]
        if self.video_path:
            s.append({"type": "sensor.camera.rgb", "x": 1.5, "y": 0.0, "z": 1.4,
                      "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                      "width": 1280, "height": 720, "fov": 100, "id": "cam_disp"})
        return s

    # ---------- helpers ----------
    def _instruction(self):
        return {RoadOption.LEFT: "turn left at the intersection",
                RoadOption.RIGHT: "turn right at the intersection",
                RoadOption.STRAIGHT: "go straight through the intersection"
                }.get(self._cmd, "drive forward staying in the center of the lane")

    def _query(self, rgb):
        img = Image.fromarray(np.ascontiguousarray(rgb))
        prompt = f"In: What action should the robot take to {self._instruction()}?\nOut:"
        inputs = self.processor(prompt, img).to("cuda", dtype=torch.bfloat16)
        with torch.inference_mode():
            action = self.vla.predict_action(**inputs, unnorm_key="carla_rlds_dataset", do_sample=False)
        return np.asarray(action)

    def _lane_center_steer(self, lookahead=8.0):
        tf = self._vehicle.get_transform()
        wp = CarlaDataProvider.get_map().get_waypoint(
            tf.location, project_to_road=True, lane_type=carla.LaneType.Driving)
        target = wp.next(lookahead)[0].transform.location
        fwd, to_t = tf.get_forward_vector(), target - tf.location
        ang = np.arctan2(fwd.x * to_t.y - fwd.y * to_t.x, fwd.x * to_t.x + fwd.y * to_t.y)
        return float(np.clip(ang / np.radians(70), -1.0, 1.0))

    def _safety_brake(self, speed_kmh):
        v = self._vehicle
        if v.is_at_traffic_light():
            if v.get_traffic_light().get_state() in (carla.TrafficLightState.Red,
                                                     carla.TrafficLightState.Yellow):
                return True, 1.0
        world = CarlaDataProvider.get_world()
        loc = v.get_location()
        nearby = [a for a in list(world.get_actors().filter("*vehicle*")) +
                  list(world.get_actors().filter("*walker*"))
                  if a.id != v.id and a.get_location().distance(loc) < 30]
        max_dist = max(8.0, speed_kmh * 0.5)
        try:
            found, _, dist = self._nav._vehicle_obstacle_detected(nearby, max_dist)
        except Exception:
            return False, 0.0
        if found:
            return True, (1.0 if dist < 6.0 else min(1.0, (max_dist - dist) / max_dist + 0.3))
        return False, 0.0

    # ---------- main step ----------
    def run_step(self, input_data, timestamp):
        if self._vehicle is None:
            self._vehicle = None
            for a in CarlaDataProvider.get_world().get_actors().filter("vehicle.*"):
                if a.attributes.get("role_name") == "hero":
                    self._vehicle = a
                    break
            if self._vehicle is None:
                return carla.VehicleControl()
            self._nav = BehaviorAgent(self._vehicle, behavior="normal")
            spawns = CarlaDataProvider.get_map().get_spawn_points()
            self._nav.set_destination(spawns[np.random.randint(len(spawns))].location)

        bgra = input_data["cam_model"][1]
        rgb = bgra[:, :, :3][:, :, ::-1]

        try:
            self._cmd = self._nav._local_planner._waypoint_queue[0][1]
        except (IndexError, AttributeError):
            self._cmd = RoadOption.LANEFOLLOW
        if self._nav.done():
            spawns = CarlaDataProvider.get_map().get_spawn_points()
            self._nav.set_destination(spawns[np.random.randint(len(spawns))].location)
        nav_ctrl = self._nav.run_step()

        if self._step % self.infer_every == 0:
            try:
                self._action = self._query(rgb)
            except Exception:
                import traceback
                traceback.print_exc()
        self._step += 1

        a = self._action
        vla_steer = float(np.clip(a[5] * 1.8, -1.0, 1.0))
        vla_throttle = float(np.clip(0.30 + a[0] * 0.08, 0.15, 0.55))
        steer = self.vla_weight * vla_steer + (1 - self.vla_weight) * self._lane_center_steer()

        vel = self._vehicle.get_velocity()
        speed = 3.6 * float(np.sqrt(vel.x**2 + vel.y**2 + vel.z**2))
        target = 25.0 if abs(steer) > 0.3 else 35.0
        throttle = vla_throttle if speed < target else 0.0
        brake = 0.3 if speed > target + 8 else 0.0

        stop, b = self._safety_brake(speed)
        if stop:
            throttle, brake = 0.0, b
        self._prev_steer = 0.4 * steer + 0.6 * self._prev_steer

        c = carla.VehicleControl()
        c.steer, c.throttle, c.brake = self._prev_steer, throttle, brake
        if nav_ctrl.brake > 0.0 or nav_ctrl.throttle == 0.0:
            c.throttle, c.brake = 0.0, max(c.brake, nav_ctrl.brake)

        if self.video_path and cv2 is not None and "cam_disp" in input_data:
            frame = input_data["cam_disp"][1][:, :, :3].copy()
            if self._writer is None:
                self._writer = cv2.VideoWriter(self.video_path,
                    cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (frame.shape[1], frame.shape[0]))
            cv2.putText(frame, f"T:{c.throttle:.2f} S:{c.steer:.2f} B:{c.brake:.2f}",
                        (30, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            self._writer.write(frame)
        return c

    def destroy(self):
        if self._writer is not None:
            self._writer.release()