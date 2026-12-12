import json
import os
import numpy as np
import tensorflow as tf
import tensorflow_datasets as tfds
from PIL import Image

class CarlaRldsDataset(tfds.core.GeneratorBasedBuilder):
    VERSION = tfds.core.Version('1.0.0')
    RELEASE_NOTES = {'1.0.0': 'CARLA driving dataset with metadata and behavior-based actions for OpenVLA.'}

    def _info(self) -> tfds.core.DatasetInfo:
        return tfds.core.DatasetInfo(
            builder=self,
            description="CARLA Autonomous Driving Dataset formatted for RLDS.",
            features=tfds.features.FeaturesDict({
                'steps': tfds.features.Dataset({
                    'observation': tfds.features.FeaturesDict({
                        'image_primary': tfds.features.Image(
                            shape=(256, 256, 3),
                            dtype=np.uint8,
                            doc='Front camera image from CARLA (256x256)'
                        ),
                    }),
                    'action': tfds.features.Tensor(
                        shape=(7,),
                        dtype=np.float32,
                        doc='Action vector: [x, y, z, roll, pitch, yaw, grasp]'
                    ),
                    'discount': tfds.features.Scalar(dtype=np.float32),
                    'reward': tfds.features.Scalar(dtype=np.float32),
                    'is_first': tfds.features.Scalar(dtype=np.bool_),
                    'is_last': tfds.features.Scalar(dtype=np.bool_),
                    'is_terminal': tfds.features.Scalar(dtype=np.bool_),
                    'language_instruction': tfds.features.Text(),
                }),
                'episode_metadata': tfds.features.FeaturesDict({
                    'file_path': tfds.features.Text(),
                    'map_name': tfds.features.Text(),
                }),
            })
        )

    def _split_generators(self, dl_manager):
        return {
            'train': self._generate_examples(data_root="carla_dataset"),
        }

    def _generate_examples(self, data_root):
        if not os.path.exists(data_root):
            raise FileNotFoundError(f"Directory '{data_root}' not found. Please create it and add town subdirectories.")

        # Dynamically scan all map folders (Town01, Town02, ...)
        town_folders = sorted([
            d for d in os.listdir(data_root) 
            if os.path.isdir(os.path.join(data_root, d))
        ])

        ep_idx = 0
        for town_name in town_folders:
            town_path = os.path.join(data_root, town_name)
            json_path = os.path.join(town_path, "data.json")
            img_dir = os.path.join(town_path, "images")

            # Skip incomplete folders
            if not os.path.exists(json_path) or not os.path.exists(img_dir):
                print(f"Skipping {town_name}: Missing data.json or images directory.")
                continue

            with open(json_path, 'r') as f:
                raw_data = json.load(f)

            if isinstance(raw_data, dict) and "data_log" in raw_data:
                data_log = raw_data["data_log"]
                map_name = raw_data.get("metadata", {}).get("map_name", town_name)
            else:
                data_log = raw_data
                map_name = town_name

            episode_steps = []
            total_frames = len(data_log)

            for idx, item in enumerate(data_log):
                img_path = os.path.join(img_dir, item["image"])
                
                if not os.path.exists(img_path):
                    continue
                    
                image = Image.open(img_path).convert("RGB")
                img_np = np.array(image, dtype=np.uint8)
                action_7dof = np.array(item["action"], dtype=np.float32)

                is_first = (idx == 0)
                is_last = (idx == total_frames - 1)

                episode_steps.append({
                    'observation': {
                        'image_primary': img_np,
                    },
                    'action': action_7dof,
                    'discount': 1.0,
                    'reward': 0.0,
                    'is_first': is_first,
                    'is_last': is_last,
                    'is_terminal': is_last,
                    'language_instruction': item["instruction"],
                })

            # Save each map as a separate episode, in order
            yield f'episode_{ep_idx}', {
                'steps': episode_steps,
                'episode_metadata': {
                    'file_path': json_path,
                    'map_name': map_name
                }
            }
            print(f"Successfully processed {map_name} ({total_frames} steps) as episode_{ep_idx}")
            ep_idx += 1

if __name__ == "__main__":
    output_dir = "rlds_datasets/carla_dataset/1.0.0"
    os.makedirs(output_dir, exist_ok=True)
    builder = CarlaRldsDataset(data_dir="rlds_datasets")
    builder.download_and_prepare()
    print(f"\nSuccessfully converted CARLA dataset to RLDS at: {output_dir}")
