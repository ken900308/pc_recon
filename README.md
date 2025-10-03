# Stretch3 Dynamic Reconstruction System

A real-time 3D reconstruction system for the Stretch3 robot using MASt3R-SLAM with ROS2 integration and Unity visualization.

## 📋 Table of Contents
- [Codebase Overview](#codebase-overview)
- [System Architecture](#system-architecture)
- [System Workflow](#system-workflow)
- [Multi-Process Architecture](#multi-process-architecture)
- [Data Flow](#data-flow)
- [System Startup Guide](#system-startup-guide)
- [Dependencies](#dependencies)
- [Troubleshooting](#troubleshooting)

## 🔍 Codebase Overview

This project integrates **MASt3R-SLAM** (Real-Time Dense SLAM with 3D Reconstruction Priors) with **ROS2** for real-time operation on the Stretch3 robot platform. The system captures RGB-D data from the robot's RealSense camera, performs dense 3D reconstruction, and publishes the results for visualization in Unity.

### Key Components

#### 1. **MASt3R-SLAM Core** (`MASt3R-SLAM/`)
The foundation SLAM system providing dense reconstruction capabilities:

- **`mast3r_slam/`** - Core SLAM modules
  - `config.py` - Configuration management system
  - `frame.py` - Frame data structures (Mode, Frame, SharedStates, SharedKeyframes)
  - `tracker.py` - Frontend visual tracker with Sim3 pose optimization
  - `global_opt.py` - Backend global optimization using FactorGraph
  - `visualization.py` - 3D visualization using OpenGL/GLFW
  - `mast3r_utils.py` - MASt3R model inference utilities
  - `dataloader.py` - Dataset loaders (TUM, EuRoC, ETH3D, RealSense)
  - `retrieval_database.py` - Loop closure detection database
  - `geometry.py` - Geometric transformations and projections
  - `nonlinear_optimizer.py` - Non-linear optimization solvers

- **`main_mast3r.py`** - Offline SLAM for pre-recorded datasets
- **`mast3r_slam_visual_ros2_improved.py`** - **Real-time ROS2 SLAM node** (main interface)
- **`launch_mast3r_visual_ros2_v1.sh`** - Launch script with visualization control
- **`config/`** - Configuration files
  - `base.yaml` - Base SLAM parameters
  - `calib.yaml` - Camera calibration settings
  - `intrinsics.yaml` - Camera intrinsic parameters

#### 2. **ROS2 Integration** (`ros node for stretch3/`)
Custom ROS2 nodes for Stretch3 robot integration:

- **`pc2_to_map.py`** - Transforms point clouds from MASt3R frame to map frame
- **`auto_anchor_from_pointcloud.py`** - Automatic spatial anchoring between coordinate frames
- **`launch_unity_publisher.sh`** - Launch Unity visualization publisher

#### 3. **Docker Environment** (`docker/`)
Containerized development and deployment environment:

- **`docker-compose.yml`** - Container orchestration configuration
  - GPU support (NVIDIA CUDA)
  - X11 forwarding for GUI
  - ROS2 Humble environment
  - RealSense device access
  
- **`dockerfile`** - Docker image definition with all dependencies
- **`run_mast3r.sh`** - Container setup and initialization script
- **`run_python_enhanced.sh`** - Enhanced Python execution wrapper

#### 4. **Utilities**
- **`start_rosbridge.sh`** - ROS2 bridge server for WebSocket communication

### Technology Stack

- **Deep Learning**: MASt3R (ViT-Large) for dense correspondence
- **SLAM Backend**: LieTorch for Lie group optimization (Sim3)
- **Visualization**: OpenGL, GLFW, ImGui
- **ROS2**: Humble distribution
- **Hardware**: Intel RealSense D435i camera
- **Container**: Docker with NVIDIA GPU support

## 🏗️ System Architecture

```
┌─────────────────────────────────────────────────────────────────────┐
│                      Stretch3 Dynamic Reconstruction                │
└─────────────────────────────────────────────────────────────────────┘
                                    │
                    ┌───────────────┴───────────────┐
                    │                               │
         ┌──────────▼──────────┐       ┌───────────▼──────────┐
         │  Stretch3 Robot     │       │  Docker Container    │
         │  (Hardware Side)    │       │  (Processing Side)   │
         └──────────┬──────────┘       └───────────┬──────────┘
                    │                               │
         ┌──────────▼──────────┐       ┌───────────▼──────────┐
         │ RealSense D435i     │       │ MASt3R-SLAM System   │
         │ - RGB Stream        ├──ROS2─▶ - Frame Processing   │
         │ - Camera Info       │       │ - Tracking           │
         │ - IMU Data          │       │ - Optimization       │
         └─────────────────────┘       │ - Reconstruction     │
                                       └───────────┬──────────┘
         ┌─────────────────────┐                  │
         │ Coordinate Frames   │       ┌──────────▼──────────┐
         │ - map (base)        │◀──────│ Point Cloud Output  │
         │ - camera_frame      │       │ - /mast3r/pointcloud│
         │ - mast3r_map        │       └──────────┬──────────┘
         └──────────┬──────────┘                  │
                    │                             │
         ┌──────────▼──────────┐       ┌──────────▼──────────┐
         │ Transform Nodes     │       │ Unity Visualization │
         │ - pc2_to_map        │◀──────│ - Real-time 3D View │
         │ - auto_anchor       │       │ - Mesh Rendering    │
         └─────────────────────┘       └─────────────────────┘
```

### Component Hierarchy

```
MASt3R-SLAM/
├── Core Modules
│   ├── Frontend (Tracking)
│   │   ├── Frame Management
│   │   ├── Feature Matching
│   │   └── Pose Tracking (Sim3)
│   │
│   ├── Backend (Optimization)
│   │   ├── Factor Graph
│   │   ├── Global Optimization
│   │   └── Loop Closure Detection
│   │
│   └── Visualization
│       ├── OpenGL Renderer
│       ├── ImGui Interface
│       └── Point Cloud Display
│
├── ROS2 Integration
│   ├── Image Subscriber
│   ├── CameraInfo Subscriber
│   ├── PointCloud Publisher
│   └── Transform Broadcaster
│
└── Data Management
    ├── Shared Memory (Keyframes)
    ├── Shared States
    └── Periodic PLY Export
```

## 🔄 System Workflow

### 1. SLAM Pipeline

```
Camera Images → ROS2 Node → Short FIFO Buffer (deque maxlen=3)
                                      ↓
                              Processing Thread
                                      ↓
                    ┌─────────────────┴─────────────────┐
                    │                                   │
            [INIT Mode]                         [TRACKING Mode]
                    │                                   │
      MASt3R Monocular Inference              FrameTracker.track()
                    │                                   │
      Initialize First Keyframe            ├─ Feature Matching (MASt3R)
                    │                      ├─ Pose Optimization (Sim3)
                    │                      ├─ Point Map Update
                    └──────────────────────┤ 
                                           └─ Keyframe Selection
                                                       │
                                           ┌───────────┴────────────┐
                                           │                        │
                                  [BACKEND Process]         [RELOC Mode]
                                           │                        │
                                   FactorGraph              Relocalization
                                           │                        │
                            ├─ Graph Construction            (On Tracking Lost)
                            ├─ Loop Closure Detection               │
                            ├─ Bundle Adjustment                    │
                            └─ Global Optimization ─────────────────┘
                                           │
                                      Save PLY Files
                                    (Every 5 seconds)
```

### 2. Frame Processing Flow

```python
# Detailed Processing Steps

1. Image Capture
   ├─ Subscribe to /camera/camera/color/image_raw
   ├─ Rotate 90° clockwise (for vertical camera)
   └─ Normalize to [0, 1] range

2. Buffer Management (Short FIFO)
   ├─ Append to deque (maxlen=3)
   ├─ Auto-drop oldest if buffer full
   └─ FPS throttling (configurable max_fps)

3. Frame Creation
   ├─ Resize to MASt3R size (512x512)
   ├─ Create Frame object with timestamp
   └─ Initialize pose (Sim3)

4. Mode-Based Processing
   │
   ├─ INIT: First frame
   │   ├─ MASt3R monocular inference
   │   ├─ Generate initial 3D points
   │   ├─ Add to keyframes
   │   └─ Transition to TRACKING
   │
   ├─ TRACKING: Normal operation
   │   ├─ Match with last keyframe
   │   ├─ Optimize camera pose
   │   ├─ Update point map
   │   ├─ Check keyframe criteria
   │   └─ Queue backend optimization
   │
   └─ RELOC: Recovery mode
       ├─ MASt3R inference on current frame
       ├─ Database retrieval
       ├─ Relocalization attempt
       └─ Return to TRACKING if successful

5. Keyframe Management
   ├─ Add new keyframe (if selected)
   ├─ Update shared keyframe storage
   └─ Trigger global optimization

6. Periodic Save
   ├─ Check time interval (5 seconds)
   ├─ Lock keyframes for safety
   ├─ Export to PLY with timestamp
   └─ Log save location
```

### 3. Tracking Process Details

```
FrameTracker.track(frame):
    │
    ├─ 1. Feature Matching
    │     ├─ Extract MASt3R features (frame & keyframe)
    │     ├─ Asymmetric matching (frame → keyframe)
    │     ├─ Confidence filtering (C_conf, Q_conf)
    │     └─ Match fraction check (min_match_frac)
    │
    ├─ 2. Pose Optimization
    │     │
    │     ├─ Without Calibration:
    │     │   └─ opt_pose_ray_dist_sim3()
    │     │       ├─ Point-to-ray distance
    │     │       ├─ Gauss-Newton solver
    │     │       └─ Sim3 pose update
    │     │
    │     └─ With Calibration:
    │         └─ opt_pose_calib_sim3()
    │             ├─ Reprojection error
    │             ├─ Depth consistency
    │             └─ Calibrated optimization
    │
    ├─ 3. Point Map Update
    │     ├─ Transform keyframe points to current
    │     ├─ Filter by confidence
    │     └─ Update with filtering mode:
    │         ├─ weighted_pointmap (default)
    │         ├─ recent
    │         ├─ first
    │         └─ best_score
    │
    └─ 4. Keyframe Decision
          ├─ Compute match fraction
          ├─ Compute unique feature fraction
          ├─ Threshold check (match_frac_thresh)
          └─ Return: (add_keyframe, match_info, try_reloc)
```

## 🔀 Multi-Process Architecture

The system uses Python multiprocessing for parallel execution:

```
┌─────────────────────────────────────────────────────────────────┐
│                         Main Process                            │
│                   (ROS2 SLAM Node)                              │
├─────────────────────────────────────────────────────────────────┤
│                                                                 │
│  ┌─────────────────┐         ┌──────────────────┐               │
│  │ ROS2 Subscribers│         │  Image Buffer    │               │
│  │                 │         │  (deque maxlen=3)│               │
│  │ - image_raw     ├────────▶│                  │               │
│  │ - camera_info   │         │  Thread-safe     │               │
│  └─────────────────┘         └────────┬─────────┘               │
│                                       │                         │
│                              ┌────────▼─────────┐               │
│                              │ Processing Thread│               │
│                              │                  │               │
│                              │ - Frame Creation │               │
│                              │ - Tracking       │               │
│                              │ - Keyframe Mgmt  │               │
│                              └────────┬─────────┘               │
│                                       │                         │
│              ┌────────────────────────┼────────────────────┐    │
│              │                        │                    │    │
│              │                        │                    │    │
└──────────────┼────────────────────────┼────────────────────┼────┘
               │                        │                    │
               │                        │                    │
     ┌─────────▼─────────┐   ┌──────────▼───────┐  ┌────────▼────────┐
     │  Subprocess 1     │   │  Shared Memory   │  │  Subprocess 2   │
     │  Backend Process  │   │                  │  │  Visualization  │
     ├───────────────────┤   ├──────────────────┤  ├─────────────────┤
     │                   │   │                  │  │                 │
     │ run_backend()     │◀─▶│ SharedKeyframes  │◀─▶│ run_visualization│
     │                   │   │                  │  │   _cpu()        │
     │ - FactorGraph     │   │ SharedStates     │  │                 │
     │ - Global Opt      │   │                  │  │ - OpenGL Window │
     │ - Loop Closure    │   │ Locks & Queues   │  │ - ImGui UI      │
     │ - Retrieval DB    │   │                  │  │ - Point Cloud   │
     │                   │   │                  │  │ - Frustums      │
     └───────────────────┘   └──────────────────┘  └─────────────────┘
             │                                              │
             │                                              │
             └──────────────┬───────────────────────────────┘
                            │
                    ┌───────▼────────┐
                    │ Periodic Save  │
                    │                │
                    │ logs/*.ply     │
                    │ (Every 5s)     │
                    └────────────────┘
```

### Process Communication

```python
# Inter-process Communication Mechanisms

1. Shared Memory
   ├─ SharedKeyframes
   │   ├─ T_WC (Camera poses)
   │   ├─ X_canon (3D points)
   │   ├─ C (Confidence maps)
   │   └─ feat, pos (Features)
   │
   └─ SharedStates
       ├─ Current frame data
       ├─ Mode (INIT/TRACKING/RELOC)
       ├─ Optimization task queue
       └─ Relocation semaphore

2. Queues (Manager.Queue)
   ├─ main2viz: Main → Visualization
   │   └─ Window messages
   │
   └─ viz2main: Visualization → Main
       └─ User control (pause/terminate)

3. Locks (Manager.RLock)
   ├─ keyframes.lock: Protect keyframe access
   ├─ states.lock: Protect state updates
   └─ save_lock: Prevent save reentrancy

4. Synchronization
   ├─ Mode flags: Control state machine
   ├─ Task lists: Queue optimization jobs
   └─ Semaphores: Count pending operations
```

### CPU-Only Visualization

To avoid CUDA memory conflicts between processes:

```python
def _run_visualization_cpu(cfg, states, keyframes, main2viz, viz2main):
    """
    Visualization runs in CPU-only mode to prevent cross-process 
    CUDA memory issues.
    """
    import os
    os.environ["CUDA_VISIBLE_DEVICES"] = ""  # Hide GPU from subprocess
    
    from mast3r_slam.visualization import run_visualization
    run_visualization(cfg, states, keyframes, main2viz, viz2main)
```

## 📊 Data Flow

### 1. Image Data Flow

```
RealSense D435i Camera (Stretch3 Robot)
        │
        │ ROS2 Topics
        │ - /camera/camera/color/image_raw (sensor_msgs/Image)
        │ - /camera/camera/color/camera_info (sensor_msgs/CameraInfo)
        │
        ▼
┌───────────────────────────────────────────┐
│  MASt3R SLAM Node (Docker Container)      │
│                                           │
│  1. Image Callback                        │
│     ├─ Convert to CV format               │
│     ├─ Rotate 90° clockwise               │
│     ├─ Normalize [0, 1]                   │
│     └─ Push to deque buffer               │
│                                           │
│  2. Processing Thread                     │
│     ├─ Pop from deque (FIFO)              │
│     ├─ Resize to 512x512                  │
│     ├─ Create Frame object                │
│     └─ Process (track/optimize)           │
│                                           │
│  3. Keyframe Storage                      │
│     ├─ SharedKeyframes (multiproc)        │
│     ├─ 3D points + confidence             │
│     └─ Camera poses (Sim3)                │
│                                           │
│  4. Point Cloud Publishing                │
│     ├─ Convert to sensor_msgs/PointCloud2 │
│     └─ Publish to /mast3r/pointcloud      │
│                                           │
└───────────────┬───────────────────────────┘
                │
                │ ROS2 Topics
                │
        ┌───────┴───────┐
        │               │
        ▼               ▼
┌───────────────┐  ┌──────────────────┐
│ pc2_to_map    │  │ Unity Publisher  │
│               │  │                  │
│ Transform PC  │  │ WebSocket Stream │
│ to map frame  │  │ for Unity Viz    │
└───────┬───────┘  └──────────────────┘
        │
        ▼
┌──────────────────────┐
│ auto_anchor          │
│                      │
│ Align mast3r_map     │
│ with robot map frame │
└──────────────────────┘
```

### 2. Coordinate Frame Transformations

```
Coordinate Frames Hierarchy:

map (world frame - Stretch3 base)
 │
 ├─ base_link (robot base)
 │   │
 │   └─ camera_link (RealSense mount)
 │       │
 │       └─ camera_color_optical_frame (RGB sensor)
 │
 └─ mast3r_map (MASt3R reconstruction frame)
     │
     └─ Dynamically aligned via auto_anchor


Transform Chain:
┌──────────────────────────────────────────────────────────┐
│ Point Cloud Processing                                   │
├──────────────────────────────────────────────────────────┤
│                                                          │
│  1. MASt3R Output                                        │
│     Frame: mast3r_map (arbitrary SLAM origin)            │
│     ├─ Point coordinates: (x, y, z) in mast3r_map        │
│     └─ Colors: (r, g, b) from camera                     │
│                                                          │
│  2. pc2_to_map.py                                        │
│     Input:  /mast3r/pointcloud (mast3r_map frame)        │
│     Output: /mast3r/pointcloud_in_map (map frame)        │
│     ├─ Lookup transform: mast3r_map → map                │
│     └─ Apply transformation to all points                │
│                                                          │
│  3. auto_anchor_from_pointcloud.py                       │
│     ├─ Monitor camera pose: camera_color_optical_frame   │
│     ├─ Compute anchor: map ↔ mast3r_map                  │
│     ├─ Publish static transform                          │
│     └─ Fallback to latest if lost                        │
│                                                          │
└──────────────────────────────────────────────────────────┘
```

### 3. File Output Flow

```
Periodic Save (Every 5 seconds):

Processing Thread
        │
        ├─ Check interval (5s elapsed?)
        │
        ├─ Acquire save_lock (non-blocking)
        │
        ├─ Acquire keyframes_lock
        │   │
        │   └─ Create keyframes snapshot
        │
        ├─ Generate filename with timestamp
        │   Example: stretch3_slam_partial_1234567890.123.ply
        │
        ├─ Export PLY file
        │   ├─ Point positions (x, y, z)
        │   ├─ Colors (r, g, b)
        │   └─ Confidence filtering (C_conf > 0.7)
        │
        └─ Save to logs/ directory
            └─ logs/stretch3_slam_partial_*.ply

Final Save (On shutdown):
        └─ stretch3_slam_final.ply
```

## 🚀 System Startup Guide

Follow these steps to launch the complete Stretch3 Dynamic Reconstruction system:

### Prerequisites

- **Hardware**: Stretch3 robot with RealSense D435i camera
- **Software**: 
  - Docker with NVIDIA GPU support
  - ROS2 Humble
  - X11 forwarding configured
- **Network**: Both computers (processing and Stretch3) on same network

### Step-by-Step Startup

#### **Step 1: Start Docker Container**

On the processing computer (with GPU):

```bash
cd /path/to/Strethc3_Dynamic_Reconstruction/docker
./run_mast3r.sh
```

**What this does:**
- Builds/starts the Docker container with GPU support
- Installs all dependencies (MASt3R, ROS2, etc.)
- Mounts necessary volumes (logs, datasets, code)
- Sets up X11 forwarding for GUI
- Container stays running in background

**Expected output:**
```
>>> Fixing GUI Resources for MASt3R-SLAM
✓ in3d resources copied
✓ MASt3R-SLAM resources copied
>>> Installing dependencies...
✓ Installation complete
```

#### **Step 2: Enter Container and Open Two Terminals**

Open two terminal windows and enter the container:

**Terminal 1 (SLAM):**
```bash
docker exec -it mast3r_git bash
```

**Terminal 2 (Unity Publisher):**
```bash
docker exec -it mast3r_git bash
```

#### **Step 3: Launch MASt3R-SLAM with Visualization**

In **Terminal 1**:

```bash
cd /workspace/MASt3R-SLAM
./launch_mast3r_visual_ros2_v1.sh --viz
```

**Parameters:**
- `--viz`: Enable OpenGL visualization window
- `--no-viz`: Disable visualization (headless mode)
- `--fps <N>`: Set maximum processing FPS (default: 15)
- `--save-as <name>`: Set output filename prefix

**Expected output:**
```
🚀 Starting MASt3R-SLAM with Visualization for Stretch3 Robot
====================================================
📋 Configuration:
  • Visualization: ENABLED (CPU-only)
  • Max FPS: 15.0
  • Save prefix: stretch3_slam
  • Device: cuda:0
  • Image topic: /camera/camera/color/image_raw
  • Camera info: /camera/camera/color/camera_info

✅ MASt3R model loaded
⏳ Waiting for camera intrinsics...
📐 Camera intrinsics received!
🚀 SLAM fully initialized!
```

**The visualization window should appear showing:**
- 3D point cloud reconstruction
- Camera frustums (green = current, red = keyframes)
- Keyframe connections
- Current/keyframe images in GUI panel

#### **Step 4: Launch Unity Point Cloud Publisher**

In **Terminal 2**:

```bash
cd /workspace/MASt3R-SLAM
source launch_unity_publisher.sh
```

**What this does:**
- Starts ROS2 bridge server (WebSocket)
- Publishes point clouds for Unity visualization
- Enables remote visualization

**Expected output:**
```
Starting Unity point cloud publisher...
[INFO] [rosbridge_server]: Rosbridge WebSocket server started on port 9090
```

#### **Step 5: Start Stretch3 Robot System**

On the **Stretch3 robot computer**:

```bash
# Follow the startup procedure from:
# https://github.com/hrc-pme/stretch3

# This typically includes:
# 1. Robot hardware initialization
# 2. Camera drivers (RealSense)
# 3. Base ROS2 nodes
```

**Verify camera is publishing:**
```bash
ros2 topic list | grep camera
ros2 topic hz /camera/camera/color/image_raw
```

Expected: ~30 Hz image stream

#### **Step 6: Launch Transform Nodes**

Still on the **Stretch3 robot computer**, open two more terminals.

**Terminal A - Point Cloud Transform:**

```bash
cd /path/to/Strethc3_Dynamic_Reconstruction/ros\ node\ for\ stretch3/

python3 pc2_to_map.py --ros-args \
  -p input_topic:=/mast3r/pointcloud \
  -p output_topic:=/mast3r/pointcloud_in_map \
  -p cloud_frame:=mast3r_map \
  -p world_frame:=map
```

**What this does:**
- Subscribes to MASt3R point cloud output
- Transforms from `mast3r_map` frame to robot `map` frame
- Publishes transformed point cloud

**Expected output:**
```
[INFO] Point cloud transformer initialized
[INFO] Waiting for transform: mast3r_map → map
[INFO] Transform acquired, processing point clouds...
```

**Terminal B - Automatic Anchor:**

```bash
cd /path/to/Strethc3_Dynamic_Reconstruction/ros\ node\ for\ stretch3/

python3 auto_anchor_from_pointcloud.py --ros-args \
  -p world_frame:=map \
  -p camera_frame:=camera_color_optical_frame \
  -p mast3r_frame:=mast3r_map \
  -p fallback_to_latest:=true
```

**What this does:**
- Automatically computes and maintains transform between `map` and `mast3r_map`
- Uses camera pose and point cloud data for alignment
- Fallback to last known transform if tracking is lost
- Publishes static transform for coordinate alignment

**Expected output:**
```
[INFO] Auto anchor node initialized
[INFO] Monitoring frames: map, camera_color_optical_frame, mast3r_map
[INFO] Anchor computed and published
[INFO] Fallback mode: enabled
```

### Verification

After all steps, verify the system is working:

```bash
# Check all topics are publishing
ros2 topic list

# Expected topics:
# /camera/camera/color/image_raw
# /camera/camera/color/camera_info
# /mast3r/pointcloud
# /mast3r/pointcloud_in_map

# Check point cloud rate
ros2 topic hz /mast3r/pointcloud_in_map

# Check transform tree
ros2 run tf2_tools view_frames
# Should show: map → mast3r_map → camera frames

# Monitor SLAM status (in Docker container)
# Watch the visualization window and terminal output
# Should see:
# - New keyframes being added
# - FPS statistics
# - Periodic saves to logs/
```

### System Status Indicators

**Healthy Operation:**
```
Terminal 1 (SLAM):
📊 Stats: 450 images received, 442 processed (98.2%), 8 dropped (1.8%), 
         23 keyframes, Effective FPS: 14.8, Last save: 3.2s ago

Terminal 2 (Unity):
[INFO] [rosbridge_server]: Client connected

Terminal A (Transform):
[INFO] Transformed point cloud: 245678 points

Terminal B (Anchor):
[INFO] Anchor stable, transform published
```

**Troubleshooting:**
- No visualization window: Check X11 forwarding (`echo $DISPLAY`, `xhost +local:docker`)
- No images received: Verify camera topics on Stretch3
- Transform errors: Check TF tree, restart auto_anchor node
- Low FPS: Reduce `--fps` parameter or disable visualization

### Shutdown Procedure

**Graceful shutdown:**

1. Press `Ctrl+C` in SLAM terminal (Terminal 1)
   - Wait for final save: `stretch3_slam_final.ply`

2. Press `Ctrl+C` in Unity publisher (Terminal 2)

3. Stop transform nodes (Terminals A & B)

4. Stop Stretch3 robot system

5. Exit Docker container:
   ```bash
   exit  # In both terminal windows
   ```

6. Stop container (optional):
   ```bash
   docker stop mast3r_git
   ```

**Output files location:**
```
MASt3R-SLAM/logs/
├── stretch3_slam_partial_1234567890.123.ply
├── stretch3_slam_partial_1234567895.456.ply
├── ...
└── stretch3_slam_final.ply
```

## 📦 Dependencies

### Core Dependencies

```yaml
Python: 3.10+
PyTorch: 2.5.1 with CUDA 11.8/12.1/12.4
ROS2: Humble

Key Libraries:
  - lietorch: Lie group optimization
  - mast3r: Dense correspondence model
  - dust3r: Geometric utilities
  - in3d: 3D visualization framework
  - moderngl: OpenGL bindings
  - imgui: GUI interface
  - opencv-python: Image processing
  - pyrealsense2: RealSense camera driver
  - cv_bridge: ROS2-OpenCV bridge
```

### Installation

All dependencies are automatically installed when running `./run_mast3r.sh`. For manual installation, see `MASt3R-SLAM/README.md`.

## 🔧 Troubleshooting

### Common Issues

#### 1. **Visualization Window Not Appearing**

**Symptoms:** SLAM runs but no OpenGL window appears

**Solutions:**
```bash
# Check DISPLAY variable
echo $DISPLAY  # Should output :0 or :1

# Enable X11 forwarding
xhost +local:docker

# Verify OpenGL support in container
docker exec -it mast3r_git glxinfo | grep "OpenGL version"

# Check container DISPLAY variable
docker exec -it mast3r_git bash -c "echo \$DISPLAY"
```

If still not working, run in headless mode:
```bash
./launch_mast3r_visual_ros2_v1.sh --no-viz
```

#### 2. **No Images Received**

**Symptoms:** "⏳ Waiting for images..." message persists

**Solutions:**
```bash
# On Stretch3 robot, verify camera is publishing
ros2 topic list | grep camera
ros2 topic echo /camera/camera/color/image_raw --once

# Check ROS_DOMAIN_ID matches
echo $ROS_DOMAIN_ID  # Should be same on both computers (default: 0)

# Verify network connectivity
ros2 node list  # Should see nodes from both computers
```

#### 3. **Transform Errors**

**Symptoms:** "Transform not found: mast3r_map → map"

**Solutions:**
```bash
# Check if auto_anchor is running
ros2 node list | grep auto_anchor

# Verify TF tree
ros2 run tf2_tools view_frames
evince frames.pdf

# Restart auto_anchor with verbose logging
python3 auto_anchor_from_pointcloud.py --ros-args \
  -p world_frame:=map \
  -p camera_frame:=camera_color_optical_frame \
  -p mast3r_frame:=mast3r_map \
  -p fallback_to_latest:=true \
  --log-level debug
```

#### 4. **Low FPS / Processing Lag**

**Symptoms:** FPS < 10, high dropped frame count

**Solutions:**
```bash
# Reduce max FPS
./launch_mast3r_visual_ros2_v1.sh --viz --fps 10

# Disable visualization for better performance
./launch_mast3r_visual_ros2_v1.sh --no-viz

# Check GPU utilization
nvidia-smi

# Reduce image resolution (in code, modify img_size parameter)
```

#### 5. **CUDA Out of Memory**

**Symptoms:** "CUDA out of memory" errors

**Solutions:**
```bash
# Clear CUDA cache
python3 -c "import torch; torch.cuda.empty_cache()"

# Restart container to reset GPU memory
docker restart mast3r_git

# Reduce buffer size (edit mast3r_slam_visual_ros2_improved.py)
# Change: self.image_buffer = deque(maxlen=3)
# To:     self.image_buffer = deque(maxlen=1)
```

#### 6. **Container Won't Start**

**Symptoms:** Docker errors during startup

**Solutions:**
```bash
# Check NVIDIA Docker runtime
docker run --rm --gpus all nvidia/cuda:11.8.0-base-ubuntu22.04 nvidia-smi

# Rebuild container
cd docker/
docker-compose down
docker-compose build --no-cache
docker-compose up -d

# Check logs
docker logs mast3r_git
```

### Logs and Debugging

```bash
# SLAM logs
docker exec -it mast3r_git bash
cd /workspace/MASt3R-SLAM/logs
ls -lh *.ply  # Check saved reconstructions

# ROS2 logs
ros2 topic list -v  # Verbose topic info
ros2 node info /mast3r_slam_node  # Node details
ros2 doctor  # System health check

# Container logs
docker logs mast3r_git
docker exec -it mast3r_git bash
# Inside container:
nvidia-smi
python3 --version
ros2 --version
```

## 📚 References

- **MASt3R-SLAM**: [Paper](https://arxiv.org/abs/2412.12392) | [Project Page](https://edexheim.github.io/mast3r-slam/)
- **Stretch3 Robot**: [GitHub](https://github.com/hrc-pme/stretch3)
- **ROS2 Humble**: [Documentation](https://docs.ros.org/en/humble/)

## 📄 License

This project integrates multiple open-source components. Please refer to individual component licenses:
- MASt3R-SLAM: See `MASt3R-SLAM/LICENSE.md`
- Stretch3: See Stretch3 repository

## 🤝 Contributing

For issues and contributions related to:
- MASt3R-SLAM core: See [MASt3R-SLAM repository](https://github.com/rmurai0610/MASt3R-SLAM)
- Stretch3 integration: Open issues in this repository
- Robot system: See [Stretch3 repository](https://github.com/hrc-pme/stretch3)

## 📧 Contact

For questions or support, please open an issue in the respective repository.

---

**Last Updated:** 2025-10-03  
**System Version:** v1.0  
**ROS2 Distribution:** Humble  
**Docker Base:** Ubuntu 22.04 + CUDA 11.8
