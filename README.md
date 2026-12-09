# Mocap

ROS 2 drivers for [OptiTrack](https://optitrack.com/) and [Qualisys](https://www.qualisys.com/) motion capture systems. They publish rigid body poses as `geometry_msgs/msg/PoseStamped` topics:

- `natnet_ros2_node`: OptiTrack, through a NatNet server (Motive)
- `qualisys_ros2_node`: Qualisys, through the QTM real-time server

**Features:**

- Automatic rigid body discovery - no manual topic configuration needed
- Supports both multicast and unicast streaming modes
- Cross-architecture - includes pre-built NatNet SDK libraries for both AMD64 and ARM64; the Qualisys SDK is built from source

## Tested Platforms

| Ubuntu | ROS 2 |
|---|---|
| 22.04 (Jammy) | Humble |
| 24.04 (Noble) | Jazzy |

The [OptiTrack NatNet SDK](https://optitrack.com/support/downloads?cat=developer-tools#natnet-sdk) v4.4 shared libraries are bundled in the `vendor/` directory for both AMD64 and ARM64, and the [Qualisys C++ SDK](https://github.com/qualisys/qualisys_cpp_sdk) sources in `vendor/qualisys_cpp_sdk`: no separate installation is required.

## Building

```bash
# Clone into your colcon workspace
cd ~/colcon_ws/src
git clone -b feature/natnet44 https://github.com/SaxionMechatronics/mocap.git

# Build
cd ~/colcon_ws
colcon build --packages-select mocap
source install/setup.bash
```

## Usage

```bash
ros2 run mocap natnet_ros2_node
```

### With custom parameters

```bash
ros2 run mocap natnet_ros2_node --ros-args \
  -p serverIP:=192.168.1.100 \
  -p clientIP:=192.168.1.50 \
  -p serverType:=multicast
```

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `serverIP` | `string` | `192.168.1.245` | IP address of the NatNet server (machine running Motive) |
| `clientIP` | `string` | `192.168.1.136` | IP address of the local machine running this node |
| `serverType` | `string` | `multicast` | Streaming mode: `multicast` or `unicast` |
| `multicastAddress` | `string` | `239.255.42.99` | Multicast group address (only used when `serverType` is `multicast`) |
| `serverCommandPort` | `int` | `1510` | NatNet command port |
| `serverDataPort` | `int` | `1511` | NatNet data port |
| `global_frame` | `string` | `world` | Frame ID set in the `header.frame_id` of every published message |

## Published Topics

For each rigid body defined on the NatNet server, the node publishes:

| Topic | Type | Description |
|---|---|---|
| `<rigid_body_name>/pose` | `geometry_msgs/msg/PoseStamped` | 6-DoF pose (position + orientation) of the rigid body |

Topic names are derived directly from the rigid body names configured in Motive. For example, a rigid body named `drone` produces a topic at `drone/pose`.

## Qualisys

```bash
ros2 run mocap qualisys_ros2_node --ros-args -p serverIP:=192.168.1.100
```

| Parameter | Type | Default | Description |
|---|---|---|---|
| `serverIP` | `string` | `192.168.1.245` | IP address of the machine running QTM |
| `basePort` | `int` | `22222` | QTM real-time server base port |
| `udpPort` | `int` | `6734` | Local port QTM streams frames to over UDP; `0` streams over the TCP connection instead |
| `global_frame` | `string` | `world` | Frame ID set in the `header.frame_id` of every published message |

It publishes `<rigid_body_name>/pose` for each 6DOF body defined in QTM, like the OptiTrack node; characters not allowed in topic names become `_`. Positions are converted from mm to m.

- A body QTM is not tracking is not published (no stale poses).
- The node reconnects when QTM restarts or the connection drops, and reloads the bodies when they change in QTM.
- QTM must be capturing (or playing back a file in real time) for frames to arrive.

## Network Setup

1. Ensure the machine running this node is on the **same subnet** as the mocap server (Motive or QTM).
2. OptiTrack: in Motive, verify that **Data Streaming** is enabled and the streaming settings (IP, ports, multicast/unicast) match the node parameters.
3. OptiTrack: if using multicast, confirm that your network infrastructure allows multicast traffic on the configured address.
4. Qualisys: the node connects to QTM over TCP (`basePort`), and QTM sends frames back to `udpPort` on this machine: allow it through the firewall.
