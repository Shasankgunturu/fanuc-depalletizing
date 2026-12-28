# FANUC carton depalletizing

A FANUC CRX-10iA/L moves five cartons between pallets in Gazebo. SAM 3 finds the cartons, Qwen3-VL chooses the next pick and MoveIt 2 plans the motion.

[Technical report](REPORT.md) · [PDF](Shasank_Gunturu_Technical_Report.pdf)

## Videos

The [edited demo](https://drive.google.com/file/d/1jnV1lLp9yMYZAmBWdMpQ4GrHarsiymRR/view?usp=sharing) shows carton detection, Qwen’s picks and the robot’s motion in both layouts. The [Google Drive folder](https://drive.google.com/drive/folders/1k5kiNc1qiq5RExSyBv1ngsJZUk8W422a?usp=sharing) contains the two unedited Gazebo recordings. Each shows all five transfers from start to finish.

- [Arrangement A](https://drive.google.com/file/d/1mjKI4O53RJeOermCUSwTFVsM2PQTcLbY/view?usp=sharing) — one stack of two cartons and three single cartons.
- [Arrangement B](https://drive.google.com/file/d/109NSBk2UP7j6iV-0SrPn5cZJN8ZWeStl/view?usp=sharing) — two stacks of two and one single carton, all rotated 90°.

## Build

Use Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, `python3-vcstool`, `python3-colcon-common-extensions` and `python3-rosdep`. Run from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
sudo rosdep init  # Skip if already initialized
rosdep update
vcs import src < dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## Start Gazebo and RViz

```bash
ros2 launch depalletize_bringup workcell.launch.py simulation:=gazebo arrangement:=a
```

Wait for `Loaded 7 collision objects`. Gazebo starts with five cartons. MoveIt gets their poses from the camera. `include_cartons:=true` loads their configured poses into MoveIt for preview instead. For headless use, add `gui:=false rviz:=false`.

Restart with `arrangement:=b` for the second layout. To change a layout, edit [scene.yaml](src/depalletize_description/config/scene.yaml) and rebuild. Use five unique names, centre coordinates in metres and yaw in radians. Keep cartons upright in aligned stacks.

## Run both models on Lightning

Request [SAM 3 access](https://huggingface.co/facebook/sam3). In a new terminal, set up the Lightning client once. Use a read-only Hugging Face token with model access when prompted for the teamspace secret. Skip secret creation if `HF_TOKEN` already exists.

```bash
python3 -m venv .venv
.venv/bin/pip install lightning-sdk==2026.12.23
.venv/bin/lightning login
export LIGHTNING_TEAMSPACE=your-teamspace
.venv/bin/lightning secret create --name HF_TOKEN --teamspace "$LIGHTNING_TEAMSPACE"
```

Start one billed L4 for both models. Startup can take several minutes. The script saves the teamspace, endpoint URLs and access token in `.env`. Keep this file private and retain it for restarts.

```bash
./inference.sh start
./inference.sh status
source .env
source install/setup.bash
ros2 run depalletize_control transfer --ros-args -p use_sim_time:=true -p count:=5
```

The camera sends the source crop to SAM 3 and the numbered crop with grasp data to Qwen. Depth stays local. Closing Gazebo does not stop the GPU. **Run `./inference.sh stop` when finished.**

## Self-hosted alternative

Run each server in a separate Python environment. For SAM 3, install PyTorch and torchvision, then run:

```bash
python -m pip install transformers==5.3.0 fastapi uvicorn pillow
hf auth login
python -m uvicorn sam3_server:app --app-dir src/depalletize_control --port 8000
```

For Qwen, use a GPU host:

```bash
python -m pip install vllm==0.11.2
vllm serve Qwen/Qwen3-VL-8B-Instruct-FP8 --host 127.0.0.1 --port 8001 \
  --max-model-len 4096 --max-num-seqs 1 --gpu-memory-utilization 0.85 --enforce-eager
```

For local servers, use these addresses instead of `source .env`:

```bash
source install/setup.bash
export SAM3_URL=http://127.0.0.1:8000
export QWEN_URL=http://127.0.0.1:8001
ros2 run depalletize_control transfer --ros-args -p use_sim_time:=true -p backend:=sam3_qwen -p count:=5
```

For remote servers, use authenticated HTTPS base URLs without `/v1` or `/infer` and set `QWEN_TOKEN` and `SAM3_TOKEN` for the proxy.

## Inspect without moving

With the model URLs set, run this before the transfer:

```bash
ros2 run depalletize_control inspect_camera --ros-args -p use_sim_time:=true -p backend:=sam3_qwen -p output:=/tmp/cartons
```

Open `/tmp/cartons/detections.png` and `detections.json`. Add `-p update_scene:=true` to show the detected boxes in RViz.

Both commands also accept `-p backend:=sam3` to pick the highest eligible SAM 3 detection or `-p backend:=depth` to find separated upright cartons by height without either model. Start each transfer with a fresh simulation.

Robot model: [FANUC](https://github.com/FANUC-CORPORATION/fanuc_description). Suction adapts [vacuum-sorting-cell](https://github.com/Das2905/vacuum-sorting-cell) under the MIT license in [vacuum.py](src/depalletize_control/depalletize_control/libs/vacuum.py).
