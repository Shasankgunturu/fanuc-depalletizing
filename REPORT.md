# Camera-guided carton transfer

The FANUC CRX-10iA/L transferred all five cartons in each of two Gazebo runs using SAM 3 and Qwen3-VL. Both runs started with an empty destination. The [video](demo.mp4) shows the overhead camera, the selection returned for each frame and the resulting motion. Motion plays at 4× the recorded camera rate; inference waits are omitted.

## Workcell

`depalletize_description` defines the arm, pedestal, suction cup, floor, four walls, two pallets and overhead RGB-D camera. `depalletize_bringup` starts Gazebo Harmonic, ROS 2 Jazzy controllers, the camera bridge and MoveIt 2. `depalletize_control` reads the camera, selects a carton, updates the planning scene and executes the transfer.

Each carton measures 200 × 300 × 400 mm and weighs 5 kg. Arrangement A has one two-high stack and three single cartons. B rotates the cartons by 90° and has two two-high stacks and one single carton. The launch file reads their initial positions and yaw angles from `scene.yaml` to build the simulation. With `include_cartons:=false`, MoveIt starts with only the floor, walls and pallets as world objects. The pedestal is part of the robot model. The picker uses known dimensions and pallet locations, not configured carton poses.

## From pixels to a grasp

The controller captures registered RGB and depth frames with the arm clear of the pallet. It projects depth through the camera intrinsics and transforms the points into the world frame before cropping. SAM 3 receives the source RGB crop and the prompt `carton box`. No tape or markers are required.

For each mask, the controller fits a horizontal surface using depth samples and a 5 mm inlier tolerance. It fits a rotated rectangle to the largest connected surface, compares its sides with the known carton faces and estimates yaw and centre. The size error must be within 35 mm and coverage at least 78%. It discards centres outside the pallet and duplicates within 120 mm. These checks reject extra masks such as narrow side strips.

The grasp is vertical at the top-face centre. A distance transform measures the radius available inside the observed surface, accounting for pixel rounding. The 45 mm cup radius plus 5 mm margin must fit. Only faces within 25 mm of the highest observed top are offered to the model. Other detected cartons remain obstacles.

## Pick selection

`Qwen/Qwen3-VL-8B-Instruct-FP8` receives the numbered crop and each eligible ID's height and clearance in millimetres. Its response is constrained to an eligible ID and a short reason. IDs apply to one frame only. Qwen ranks choices; it does not supply coordinates or control the arm.

In early tests without the height restriction, the model chose a lower carton in four of five stacked scenes. The geometric check now enforces the layer order. In A, only ID 3 qualified on the first frame. In B, two cartons qualified at 940 mm. Qwen chose ID 3 with 95 mm clearance over ID 2 with 94 mm. MoveIt still checks the path independently.

SAM 3 ran locally through Transformers 5.3.0. Qwen ran through vLLM on a Lightning L4. A 0.70 confidence cutoff missed an isolated carton that scored 0.637. The final runs used a fixed 0.45 cutoff with the same geometry checks.

## Motion and suction

Before each pick, the controller checks that the observed column heights account for the remaining cartons. MoveIt receives oriented boxes for visible cartons and occupied space beneath raised boxes. This represents support below a stack without claiming to know the hidden poses. Previously placed boxes stay in the scene.

MoveIt computes an elbow-up approach and plans to it with OMPL. The controller then requests collision-checked Cartesian segments at 5 mm spacing. It permits contact only between the cup and target for the pick and restores that collision rule afterwards. Gazebo cup contact identifies the physical carton. A detachable joint holds it, and MoveIt attaches the corresponding collision box to the gripper.

An earlier diagonal carry in B returned only 12% of the requested path. The controller rejected it. When a neighboring stack reaches the payload's travel height, the arm now moves straight toward the aisle before rotating. It carries the carton upright, aligns its short edge with the destination X axis and releases 5 mm above the pallet. The five slots omit the far corner because of arm reach. After retreat, the controller records the placed box, returns home and takes another image before the next pick.

## Results

Each row is one completed five-carton run. The depth baseline uses connected depth regions and geometric selection without either model. During the runs, an external recorder checked MoveIt's attached and world objects after attachment and release. After each run, Gazebo carton centres were matched to the nearest planned slot centre. All five matches were distinct in every run. The errors below are 3D placement distances, not detection errors.

| Selection | Layout | Placed | Mean error | Max error |
| --- | --- | ---: | ---: | ---: |
| SAM 3 + Qwen | A | 5/5 | 2.81 mm | 3.52 mm |
| SAM 3 + Qwen | B | 5/5 | 2.28 mm | 3.83 mm |
| Depth | A | 5/5 | 2.88 mm | 3.46 mm |
| Depth | B | 5/5 | 2.29 mm | 3.83 mm |

These runs demonstrate the full loop on two layouts. They do not establish a success rate or an accuracy advantage for Qwen. The main benefit of separating selection from motion is that the model can choose between exposed cartons while geometry and planning determine whether the choice can be executed.

## Limits

The tested layouts use upright cartons in aligned columns, with visible top faces and enough space for a vertical approach. The source crop and destination grid are specific to this workcell. The controller stops on incomplete stack observations, rejected paths or failed suction. It does not rearrange obstructed stacks. The camera is simulated, and the joint holds a 5 kg simulated load without modeling seal leakage, cardboard deformation or vacuum pressure. Physical handling would require separate gripper and load testing.
