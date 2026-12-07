# Connecting to an OutdoorNav robot

`connect_robot.sh` configures the current shell to talk to a robot over either Zenoh (`rmw_zenoh_cpp`) or Cyclone DDS (`rmw_cyclonedds_cpp`). Choose one middleware below; the robot and the remote PC must use the same implementation and the same `ROS_DOMAIN_ID` (default `0`).

> **Note:** Zenoh is the preferred and default middleware for OutdoorNav. Cyclone DDS is provided as an alternative and has not yet been tested with OutdoorNav.

The commands below assume the workspace is `~/onav_ws` and this repository is at
`~/onav_ws/src/onav-app/api`. The source and launch commands use full paths so they
can be run from any working directory.

**One-time setup on the remote PC:**

Install ROS 2 Jazzy, then install `gettext-base` (`envsubst`), `iproute2`, and the RMW package for the middleware in use:

```bash
sudo apt update
sudo apt install -y gettext-base iproute2 ros-jazzy-rmw-zenoh-cpp ros-jazzy-rmw-cyclonedds-cpp
```

To choose the middleware interactively, pass the robot address first; the connector asks you to select Zenoh or Cyclone DDS and prompts for a hostname if needed:

```bash
export ROS_DOMAIN_ID=0  # Replace 0 with the robot's system.ros2.domain_id.
source ~/onav_ws/src/onav-app/api/middleware/connect_robot.sh <robot-ip> [robot-hostname]
```

To be prompted for middleware, IP address, and hostname, run it without arguments:

```bash
export ROS_DOMAIN_ID=0  # Replace 0 with the robot's system.ros2.domain_id.
source ~/onav_ws/src/onav-app/api/middleware/connect_robot.sh
```

Select `1` for Zenoh or `2` for Cyclone DDS. For automation, pass `zenoh` or `cyclone_dds` as the first argument instead:

```bash
export ROS_DOMAIN_ID=0  # Replace 0 with the robot's system.ros2.domain_id.
source ~/onav_ws/src/onav-app/api/middleware/connect_robot.sh <zenoh|cyclone_dds> <robot-ip> [robot-hostname]
```

## Zenoh (preferred)

<details open>
<summary>Show Zenoh setup</summary>
<br>

For wireless or routed networks, `rmw_zenoh_cpp` routes traffic through one TCP connection to the robot's Zenoh router. This is the default in the OutdoorNav `robot.yaml` templates.

### On the Robot

Set `system.ros2.middleware.implementation` in `/etc/clearpath/robot.yaml`. The robot service will restart on saving the file:

```yaml
system:
  ros2:
    domain_id: 0
    middleware:
      implementation: rmw_zenoh_cpp
```

The robot must run a Zenoh router listening on TCP port 7447 (normally started by the robot services). Confirm it is listening on all interfaces, and allow the port through any firewall:

```bash
ss -tlnp | grep 7447          # expect *:7447, not 127.0.0.1:7447
```

### On the Remote PC: direct Zenoh connection

Use this when the PC can directly reach the robot's network address. Source the script because it sets environment variables in the current shell:

```bash
export ROS_DOMAIN_ID=0  # Replace 0 with the robot's system.ros2.domain_id.
source ~/onav_ws/src/onav-app/api/middleware/connect_robot.sh zenoh <robot-ip> [robot-hostname]
```

The connector reuses a hostname already known to the system; if none is found, it prompts for one and adds it to `/etc/hosts` (with a sudo prompt). If that hostname already maps to another IP, it stops and asks you to resolve the conflict before connecting.

### On the Remote PC: SSH-tunneled Zenoh connection

Use this when the PC can SSH to a host that can reach the robot's Zenoh router, but the PC cannot directly reach the robot network. The defaults match the rooftop robot: SSH port `1122`, and router `192.168.131.1:7447`.

```bash
export ROS_DOMAIN_ID=0  # Replace 0 with the robot's system.ros2.domain_id.
source ~/onav_ws/src/onav-app/api/middleware/connect_robot.sh zenoh --ssh-tunnel robot@cpr-rooftop
```

The script opens a local forward at `127.0.0.1:7447` and configures Zenoh to use it. The SSH host must be able to reach the robot's router at `192.168.131.1:7447`. SSH key authentication is recommended; with password authentication, SSH prompts while establishing the tunnel.

Override defaults if needed; use another local port if port `7447` is already occupied:

```bash
export ROS_DOMAIN_ID=0  # Replace 0 with the robot's system.ros2.domain_id.
source ~/onav_ws/src/onav-app/api/middleware/connect_robot.sh zenoh --ssh-tunnel robot@cpr-rooftop \
  --ssh-port 1122 --router-ip 192.168.131.1 --local-port 17447
```

Close the managed tunnel in the same shell after finishing:

```bash
cpr_zenoh_tunnel_stop
```

### Zenoh troubleshooting

- **Empty topic list or namespace detection fails:** confirm the robot's router is listening on port 7447 and reachable from the PC.
- **Topics appear but displays stay empty:** check `env | grep RMW_`; both hosts must use `rmw_zenoh_cpp`.
- **Partial topic list with `Unable to connect to any locator of scouted peer [tcp/127.0.0.1:*]` warnings:** the session is in `peer` mode. It must be in `client` mode because the robot's nodes listen only on loopback and are reached through the router.

</details>

## Cyclone DDS (alternative)

<details>
<summary>Show Cyclone DDS setup</summary>
<br>

Use Cyclone DDS only if both the robot and remote PC are configured for it. It is not compatible with the Zenoh setup and does not use the robot's Zenoh router. Cyclone DDS cannot be used through the SSH tunnel; the PC must have a direct route to the robot.

### On the Robot

Install the RMW implementation:

```bash
sudo apt install -y ros-jazzy-rmw-cyclonedds-cpp
```

Copy the robot Cyclone profile, [robot_cyclonedds.xml](robot_cyclonedds.xml), from the remote PC to the robot, then install it as `/etc/clearpath/cyclonedds.xml`:

```bash
# On the remote PC
scp ~/onav_ws/src/onav-app/api/middleware/robot_cyclonedds.xml robot@<robot-ip>:/tmp/cyclonedds.xml

# On the robot
sudo cp /tmp/cyclonedds.xml /etc/clearpath/cyclonedds.xml
```

The profile binds to the robot address `192.168.131.1`. If the remote PC reaches the robot through a different robot address, edit `NetworkInterface address` in `/etc/clearpath/cyclonedds.xml` to match.

Then set the middleware and profile in `/etc/clearpath/robot.yaml`. The robot service will restart on saving the file:

```yaml
system:
  ros2:
    domain_id: 0
    middleware:
      implementation: rmw_cyclonedds_cpp
      profile: /etc/clearpath/cyclonedds.xml
```

Confirm that both variables are set:

```bash
grep -E 'RMW_IMPLEMENTATION|CYCLONEDDS_URI' /etc/clearpath/setup.bash
```

### On the Remote PC: direct Cyclone DDS connection

Use the same `ROS_DOMAIN_ID` as the robot. For each session, pass the robot's IP address; the connector selects the local route interface, renders `cyclonedds.xml.in`, and detects the namespace:

```bash
export ROS_DOMAIN_ID=0  # Replace 0 with the robot's system.ros2.domain_id.
source ~/onav_ws/src/onav-app/api/middleware/connect_robot.sh cyclone_dds <robot-ip>
```

The connector configures the remote PC only. Its profile uses unicast peer discovery, but data still flows directly between DDS participants. The network and firewalls must allow bidirectional DDS UDP traffic between the robot and PC; opening one port is not sufficient. Multicast is not required. The PC profile binds to the local address used to reach the robot, so re-source the connector if that address changes (for example, after a VPN reconnect). Over a VPN, datagrams are limited to 1400 bytes to avoid IP fragmentation. If these requirements cannot be met, use Zenoh instead.

### Cyclone DDS troubleshooting

- **`could not determine the local IPv4 address`:** the PC has no IPv4 route to the robot address; check `ip -4 route get <robot-ip>`.
- **`Failed to find a free participant index`:** raise `MaxAutoParticipantIndex` in the robot's Cyclone configuration.
- **Robot topics are listed but maps or point clouds never arrive:** confirm `MaxMessageSize` is set in the robot's Cyclone configuration, since the robot sends them.
- **Namespace detection fails:** confirm the robot's `NetworkInterface address` is the address the PC uses to reach the robot, and that both hosts use `rmw_cyclonedds_cpp` with the same domain ID.

</details>

## After connecting

Both middleware options configure the current shell. The script:

- resolves the robot address and adds `<ip> <hostname>` to `/etc/hosts` if missing (needs sudo; skip with `ROBOT_PIN_HOST=0`),
- generates the middleware config into `~/.cache/clearpath_remote/` from `zenoh_session.json5.in` or `cyclonedds.xml.in`,
- exports `RMW_IMPLEMENTATION` plus `ZENOH_SESSION_CONFIG_URI` or `CYCLONEDDS_URI`, and clears stale DDS discovery variables,
- for SSH-tunneled Zenoh, runs an SSH ControlMaster in the background,
- detects the robot namespace from the topic list and exports `ROBOT_NAMESPACE`.

## Visualization

Visualize OutdoorNav data from a remote PC with RViz2 or Foxglove. RViz2 uses the
ROS middleware connection configured above; Foxglove connects to a Foxglove
WebSocket bridge.

### RViz2

Install RViz2 on a PC with ROS 2 Jazzy:

```bash
sudo apt install ros-jazzy-rviz2
```

Connect with [Zenoh](#zenoh-preferred) (direct or SSH-tunneled) or
[Cyclone DDS](#cyclone-dds-alternative) above. The robot and PC must use the same
middleware and `ROS_DOMAIN_ID`.

After sourcing the connector, launch RViz2 in the same shell:

```bash
ros2 launch ~/onav_ws/src/onav-app/api/rviz/rviz_navigation.launch.py namespace:=$ROBOT_NAMESPACE
```

The launch file loads [outdoornav.rviz](../rviz/outdoornav.rviz) by default and
applies the detected robot namespace. No ROS package build is needed to launch
this file by path. Override the config with `rviz_config:=/path/to/config.rviz`.

### Foxglove

Install [Foxglove Desktop](https://foxglove.dev/download). Foxglove connects to
the robot's Foxglove WebSocket bridge, not directly to Zenoh or Cyclone DDS.

OutdoorNav starts its Foxglove bridge on port `8780` in
`docker/launch/onav_ui.launch.py`. Confirm it is running and reachable from the
SSH host:

```bash
ssh -p 1122 robot@cpr-rooftop "ss -ltn | grep ':8780'"
```

For a direct connection, choose **Open connection** -> **Foxglove WebSocket** and
connect to `ws://<robot-ip>:8780`.

#### Tunnel the robot's Foxglove bridge

If the PC cannot reach the robot's bridge directly, open an SSH tunnel on the
remote PC and keep the terminal running:

```bash
ssh -p 1122 -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8780:192.168.131.1:8780 robot@cpr-rooftop
```

In Foxglove Desktop, choose **Open connection** -> **Foxglove WebSocket**, enter `ws://127.0.0.1:8780`, and connect. Close the tunnel with `Ctrl+C` in its terminal when finished.

This option does not require ROS on the PC or a separate Zenoh tunnel. The SSH host must be able to reach `192.168.131.1:8780`; a bridge listening only on robot loopback would instead need a forwarding destination of `127.0.0.1:8780`. No additional externally forwarded port is needed if SSH TCP forwarding is permitted.

### Troubleshooting

- `could not determine namespace`: wrong middleware or domain ID, or the robot is unreachable (Zenoh: port 7447; Cyclone DDS: UDP).
- `already maps to ... in /etc/hosts`: fix the conflicting entry in `/etc/hosts`.
- Use a new shell per robot, since the script exports environment variables.
