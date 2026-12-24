# Smart Warehouse Digital Twin — Gazebo Harmonic + ROS 2 Jazzy (`AGV-EB300`)

Fully enclosed **30 m × 20 m × 8 m** industrial logistics warehouse digital twin styled after your uploaded images:
- **Orange & matte-black AGV mobile manipulator** with glowing cyan-blue bumper LED strips, front cargo deck, 270° GPU LiDAR, RGB-D camera, IMU, and your **exact untouched EB300 6-DOF robotic arm + EBG-20 gripper** real CAD STLs (re-styled in white & black).
- **6 royal-blue / safety-orange pallet rack rows** (3–4 levels, wooden Euro pallets, kraft/blue/orange boxes), **3.0 m aisles**, **Office/Mezzanine**, **Packaging Conveyors**, **Inbound Receiving shutters**, **Front Delivery Zone** immediately behind the East roll-up shutter door, **Personnel exit door**, **AGV Home/Charging dock**, **covered steel roof + trusses + LED high-bay fixtures**, and **yellow/green floor markings**.
- Existing `gazebo_eb300/` files were left **100% untouched**.

> **Note on AGV STL files:** No separate AGV STL files were present in this workspace (only the 9 EB300 arm/gripper STLs). The chassis is built procedurally in `models/agv_eb300/model.sdf` matching your reference image. If you have custom AGV STLs later, drop them into `models/agv_eb300/meshes/` and swap the `<visual>` mesh URIs in `models/agv_eb300/model.sdf`.

---

## Stage 1 — Launch Enclosed Warehouse World + Dashboard (Ubuntu 24.04 / WSL2)
```bash
cd /mnt/c/Users/dhanu/Desktop/porfolio/gazebo_warehouse_agv
chmod +x launch_warehouse.sh
python3 scripts/warehouse_mission_bridge.py --test fk   # Optional offline FK/IK check (< 0.001 mm error)
./launch_warehouse.sh
```
This opens Gazebo Harmonic (`worlds/smart_warehouse.sdf`), the live HTTP bridge (`http://localhost:8770`), and the Warehouse Management Dashboard (`http://localhost:8095/dashboard.html`).

---

## Stage 2 — ROS 2 Jazzy + `ros_gz_bridge` + SLAM Toolbox / Nav2
```bash
cd /mnt/c/Users/dhanu/Desktop/porfolio/gazebo_warehouse_agv/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# Mapping mode (SLAM Toolbox):
ros2 launch warehouse_agv_pkg warehouse_nav_launch.py use_slam:=true use_nav2:=false

# Navigation mode (after saving map.yaml with map_saver_cli):
ros2 launch warehouse_agv_pkg warehouse_nav_launch.py use_slam:=false use_nav2:=true map:=/path/to/warehouse_map.yaml
```

---

## Stage 3 — Full 12-Step Autonomous Pickup & Delivery Workflow
Physical gripping uses Gazebo Harmonic `DetachableJoint` (`/model/agv_eb300/attach_target_box_1` & `detach_target_box_1`) — **zero teleporting**. The box's 36 mm top grip rail mates directly inside the real EBG-20 jaws (`48 mm` open → `36 mm` hold).

Run via ROS 2 Jazzy node:
```bash
source /opt/ros/jazzy/setup.bash
source /mnt/c/Users/dhanu/Desktop/porfolio/gazebo_warehouse_agv/ros2_ws/install/setup.bash
ros2 run warehouse_agv_pkg warehouse_mission_node
```
Or click **▶ Start Mission** in the Warehouse Management Dashboard (`dashboard.html`)!

---

## Key File Map
- `worlds/smart_warehouse.sdf` — Complete enclosed 30 m × 20 m × 8 m SDF world
- `models/agv_eb300/` — Differential-drive AGV + EB300 6-DOF arm (`model.sdf`, `agv_eb300.urdf`, 9 untouched STLs)
- `models/storage_rack/`, `euro_pallet/`, `cardboard_box_*`, `target_pickup_box/`, `pickup_station/`, `delivery_platform/`, `conveyor_line/`, `agv_charging_dock/`
- `config/` — `ros_gz_bridge.yaml`, `slam_params.yaml`, `nav2_params.yaml`
- `ros2_ws/src/warehouse_agv_pkg/` — ROS 2 Jazzy launch & 12-step mission node
- `scripts/warehouse_mission_bridge.py` — Standalone Gazebo bridge + FK/IK checker + HTTP API
- `dashboard.html` — Live Warehouse Management Dashboard
