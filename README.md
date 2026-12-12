# STADSUNT's reimplementation of TARGET's scenario parser.

## TODO
- [x] Create the types.
- [x] Create the engine.
- [x] Integrate PyYAML.
- [x] Implement set_actor_behavior
- [x] Feed the configuration into ParsedScenario
- [x] Integrate argparse.
- [x] Implement "Any" enumeration in case a constraint is not specified.
- [x] BUG: The spawn points are reported to collide with some object, and so vehicles cannot be spawned. Might need to do some next iteration with the waypoints if all generated waypoints are not possible.
- [x] BUG: Rewrite the set_X functions so that it returns the new bahvior tree instead of the new scenario. The current version creates a recursion loop.
- [x] Integrate carla-simulator/scenario_runner
- [ ] Include launch options to allow for ease of usage.
- [ ] Test the systems.

## DSL Difference
- Road signs can now be a list.
- Road lane count is now independent of road type. (int)
- Road marker is now independent of road type.
- Things not specified no longer have a default, instead allowing anything in that category.

## Usage
target SCENARIO_YAML_FILE CARLA_MAP_NAME OPENDRIVE_MAP_XODR_FILE

then run scenario runner as you normally would. In my case, it was this two-line command:
```
uv run python -c 'import carla; client = carla.Client(); client.reload_world()'
uv run scenario_runner/src/scenario_runner/scenario_runner.py --scenario ParsedScenario --additionalScenario src/target/parsed_scenario.py --configFile target-rule-1.yaml.xml
```
The first line is to reset the map, since the scenario breaks for some reason. The second line is to run the actual scenario runner (do mind where scenario_runner.py is on your machine.) while providing the scenario file through the `--additionalScenario` flag, and the rest should be self-descriptive.

### flags (Not created yet)
- --carla-port: Changes the CARLA port. (Default: 2000)
- --output OUTPUT: Prints the xml file to the output file instead of the standard output.

## Dependencies
Installation script included at `install_dependencies.sh`.
All tools are expected to be in the same directory.
You can pass the options as flags to the program to indicate alternate executable locations. 
- curl (Not included in the install script.)
- tar (Also not included in the install script.)
- uv
- Python 3.12
- CARLA 0.9.16
- CARLA 0.9.16's agents folder
- carla-simulator/scenario_runner:0.9.16
Then please initialize the dependencies as packages yourself using `uv init {DIRECTORY_NAME}` and adding their dependencies.
I will add it to the shell script later.

## Installation
After installing all the dependencies correctly, run `uv tool install .`.

## NOTES
This project uses a vendored version of Stefan Urban's OpenDRIVE parser. It is inside the src/target/opendriveparser directory.

## Prepare OpenVLA 
clone from https://github.com/openvla/openvla
Prepare for environment openvla
conda create -n openvla python=3.10 -y
conda activate openvla
conda install pytorch torchvision torchaudio pytorch-cuda=12.4 -c pytorch -c nvidia -y
- PyTorch 2.2.0
- torchvision 0.17.0
- transformers 4.40.1
- tokenizers 0.19.1
- timm 0.9.10
- flash-attn 2.5.5
- py_trees 
- numpy 1.26.4
- networkx 2.8.8
- shapely 2.0.7
- psutil 7.2.2
- xmlschema 1.0.18
- ephem 4.2.1
- tabulate 0.10.0
- cv2 4.7.0
- matplotlib 3.10.9
- six 1.17.0
- antlr4 
- graphviz 0.21
- simple_watchdog_timer

## Collect data (CARLA required)
Start the CARLA server, then run:
- python collect_data.py
The script records camera images together with the control values `[throttle, steer, brake]` and saves them to `data.json`.

## Convert the dataset (CARLA not required)
The CARLA server does not need to be running for this step.
- python convert_carla_to_rlds.py
This converts `data.json` and the recorded images into the RLDS format used by OpenVLA.

## Register the dataset in `configs.py`
Add the dataset structure to `OXE_DATASET_CONFIGS` under the key `"carla_rlds_dataset"`
(for example, as a `CARLA_RLDS_DATASET_CONFIG` entry).

## Register the mixture in `mixtures.py`
Add a `"carla_mixture"` entry so the data loader reads from `carla_rlds_dataset`
with a sampling weight of `1.0`:
python
"carla_mixture": [
    ("carla_rlds_dataset", 1.0),
],

## Run the training model
Launch the LoRA fine-tuning script, as shown below. Note that we are using a single A100 GPU for fine-tuning the model.
WANDB_MODE=offline PYTHONPATH="" PYTHONNOUSERSITE=1 \
/$HOME/.conda/envs/openvla/bin/python -m torch.distributed.run \
  --standalone --nnodes 1 --nproc-per-node 1 vla-scripts/finetune.py \
  --vla_path "openvla/openvla-7b" \
  --data_root_dir "./rlds_datasets" \
  --dataset_name "carla_mixture" \
  --run_root_dir "./runs" \
  --adapter_tmp_dir "./adapter-tmp" \
  --batch_size 4 \
  --grad_accumulation_steps 4 \
  --learning_rate 5e-4 \
  --max_steps 25000 \
  --lora_rank 32

## Run the Openvla Agent with scenario_runner
Start CARLA, then Scenario Runner in the same machine / job (they talk over `localhost:2000`):
- terminal 1
- ./CarlaUE4.sh -RenderOffScreen -nosound

- terminal 2
- conda activate openvla
- unset PYTHONPATH http_proxy https_proxy HTTP_PROXY HTTPS_PROXY
- export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1     # when the machine has no internet
- cd scenario_runner
- python scenario_runner.py \
  --route srunner/data/routes_town10.xml --route-id 0 \
  --reloadWorld --sync --timeout 120 \
  --agent /path/to/openvla_agent.py \
  --agentConfig /path/to/config.json

