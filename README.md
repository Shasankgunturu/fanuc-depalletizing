# FANUC carton depalletizing

ROS 2 Jazzy, Gazebo Harmonic and MoveIt 2 on Ubuntu 24.04. The CRX-10iA/L
uses a fixed overhead RGB-D camera and a simulated 90 mm suction cup.
[Technical report](REPORT.md) · [Demo](demo.mp4)

## Build

Install ROS 2 Jazzy, `python3-vcstool`, `python3-colcon-common-extensions`
and `python3-rosdep`. Run from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
sudo rosdep init  # Only if rosdep is not already initialized
rosdep update
vcs import src < dependencies.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## Run in Gazebo

```bash
ros2 launch depalletize_bringup workcell.launch.py simulation:=gazebo arrangement:=a include_cartons:=false
```

Use `arrangement:=b` for the second stack. Edit `src/depalletize_description/config/scene.yaml`
for custom stacks; rebuild after editing. Each arrangement needs five uniquely
named cartons with centre `[x, y, z]` in metres and `yaw` in radians. Keep the
`a` key: inspection and transfer load it by default.
`include_cartons:=false` leaves carton collision geometry to the camera. For
headless use add `gui:=false rviz:=false`.

Wait for `Loaded 7 collision objects` before transferring. In a second terminal,
inspect without moving, then run one transfer:

```bash
source install/setup.bash
ros2 run depalletize_control inspect_camera --ros-args -p use_sim_time:=true -p output:=/tmp/cartons
ros2 run depalletize_control transfer --ros-args -p use_sim_time:=true -p backend:=depth -p count:=1
```

`depth` is the offline baseline for separated upright cartons. Inspection saves
RGB-D, an annotated image and pose JSON. Add `-p update_scene:=true` to preview
observed boxes in MoveIt. Transfer updates the scene itself. Start each run
with an empty destination. Use `-p count:=5` to request the full sequence.
If planning, contact or release fails, stop and restart the simulation before a new run.

## SAM 3 and Qwen

On the inference host, use a separate Python environment with PyTorch and
torchvision. Obtain [SAM 3 access](https://huggingface.co/facebook/sam3), then run:

```bash
python -m pip install transformers==5.3.0 fastapi uvicorn pillow
hf auth login
python -m uvicorn sam3_server:app --app-dir src/depalletize_control --port 8000
```

For Qwen, use a separate Python environment on the inference host:

```bash
python -m pip install vllm==0.11.2
vllm serve Qwen/Qwen3-VL-8B-Instruct-FP8 --host 127.0.0.1 --port 8001 \
  --max-model-len 4096 --max-num-seqs 1 --gpu-memory-utilization 0.85 --enforce-eager
```

For local inference, set the base URLs in the ROS terminal (without `/v1`):

```bash
export SAM3_URL=http://127.0.0.1:8000
export QWEN_URL=http://127.0.0.1:8001
```

For remote inference use
an authenticated HTTPS proxy and export `SAM3_TOKEN` and `QWEN_TOKEN` as endpoint
bearer tokens. Do not send the Hugging Face token to the ROS client. The local
SAM server has no authentication. Start services before inspection.

Run the full sequence in a fresh simulation:

```bash
ros2 run depalletize_control transfer --ros-args -p use_sim_time:=true -p backend:=sam3_qwen -p count:=5
```

`sam3_qwen` sends a numbered RGB crop and eligible heights and clearances to Qwen.
Use `-p backend:=sam3` for segmentation and geometric selection without Qwen.
Both backends also work with `inspect_camera`.
`camera.source_crop` is `[left, top, width, height]` in pixels. Update it if the
camera changes. Remote compute is billed separately; stop deployments after use.

The arm is from [FANUC](https://github.com/FANUC-CORPORATION/fanuc_description).
Contact-triggered suction adapts [Das2905/vacuum-sorting-cell](https://github.com/Das2905/vacuum-sorting-cell)
(MIT notice in `libs/vacuum.py`). It models attachment, not vacuum pressure.
