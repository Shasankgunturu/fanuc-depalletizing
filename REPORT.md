# Camera-guided carton transfer

A FANUC CRX-10iA/L moves five cartons from one pallet to another. A fixed RGB-D camera measures the cartons. SAM 3 finds them, Qwen3-VL chooses a pick and MoveIt 2 plans the motion.

## Workcell

The ROS 2 Jazzy project has three packages. `depalletize_description` defines the robot, pedestal, vacuum cup, camera, floor, four walls and two pallets. `depalletize_bringup` starts Gazebo Harmonic, the controllers and MoveIt. `depalletize_control` handles perception, planning and suction.

Each carton measures 200 × 300 × 400 mm and weighs 5 kg. Layout A has one two-high stack and three single cartons. Layout B has two two-high stacks and one single carton, all rotated 90°. The configured poses set up Gazebo. The controller measures poses from the camera before each pick.

![Detected tops in layouts A and B](images/detections.png)

*Layout A (left) and B (right). Green outlines mark exposed tops. The red numbers identify cartons in this frame only.*

## Detection and selection

SAM 3 uses the prompt “carton box” and a confidence threshold of 0.45. The controller converts depth pixels to world coordinates, finds a horizontal surface in each mask and fits a rectangle to estimate centre and yaw. It rejects duplicate detections and faces that do not match the carton dimensions or show less than 78% coverage.

The 90 mm cup needs a clear radius of 50 mm, including a 5 mm margin. Only cartons within 25 mm of the highest top qualify. Qwen3-VL-8B-Instruct receives the numbered image, heights and clearances. It returns an eligible ID and a reason. The controller uses the measured centre as the grasp point.

In A, only carton 3 qualified for the first pick. In B, cartons 2 and 3 were both 940 mm above the floor. Qwen chose carton 3 with 95 mm clearance over carton 2 with 94 mm.

## Picking and placement

The controller checks that the observed stack heights account for the remaining cartons. MoveIt represents visible cartons as boxes and treats the space below raised cartons as occupied. The floor, walls, pedestal, pallets and placed cartons remain in the collision model.

MoveIt plans an approach above the target. The arm descends vertically. Contact with one carton activates a detachable joint in Gazebo, and MoveIt attaches the corresponding box to the gripper. The controller checks Cartesian paths in 5 mm steps and rejects partial paths.

![Picking, carrying and final placement in layout B](images/transfer.jpg)

*Layout B, left to right: cup contact, a carton in transit and the destination after five transfers.*

Turning beside another stack can swing the carton into its neighbour. If the lifted carton does not clear the stack, the arm moves towards the aisle before turning. It aligns the short edge with the destination X axis and releases 5 mm above the pallet.

The destination uses five slots in a three-column, two-row grid. The far corner is outside the arm’s reach. The arm retreats and returns home before the next camera capture.

## Results

Both runs used SAM 3 and Qwen3-VL. Each carton finished in a distinct slot. Placement error is the distance from the final carton centre in Gazebo to its planned slot centre.

| Layout | Placed | Mean error | Maximum error |
| --- | ---: | ---: | ---: |
| A | 5/5 | 2.81 mm | 3.52 mm |
| B | 5/5 | 2.28 mm | 3.83 mm |

[GitHub repository](https://github.com/Shasankgunturu/fanuc-depalletizing) · [Edited demo](https://drive.google.com/file/d/1jnV1lLp9yMYZAmBWdMpQ4GrHarsiymRR/view?usp=sharing) · [Raw recordings](https://drive.google.com/drive/folders/1k5kiNc1qiq5RExSyBv1ngsJZUk8W422a?usp=sharing) · [Arrangement A](https://drive.google.com/file/d/1mjKI4O53RJeOermCUSwTFVsM2PQTcLbY/view?usp=sharing) · [Arrangement B](https://drive.google.com/file/d/109NSBk2UP7j6iV-0SrPn5cZJN8ZWeStl/view?usp=sharing)

## Scope

The same controller cleared both layouts without a fixed pick order. The tested layouts use upright cartons in aligned stacks with visible top faces. The destination starts empty. The gripper holds the simulated load with a joint; the simulation does not measure vacuum pressure or seal quality.
