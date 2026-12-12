# TCMS - Train Control and Monitoring System

ROS2 vehicle-side service, packaged as one Docker image. Manual, remote and autonomous controllers connect over
ZeroMQ/TCP using the small ROS-free `tcms` Python SDK. Architecture and safety model: [docs/architecture.md](docs/architecture.md).

## Quick start

The only requirement is Docker (with Compose v2).

```bash
docker compose up -d --build     # build the image and start the service
docker compose ps                # STATUS should show "Up"
docker compose logs -f           # follow the logs
docker compose down              # stop
```

The service listens on `tcp://localhost:5555` (requests, commands) and `:5556` (vehicle state, sensors).
It runs with `vehicle.backend: mock`, so no simulator or vehicle is needed.

Try it with the example controller (any machine that can reach the ports, no ROS2 needed):

```bash
pip install ./packages/tcms                  # the SDK; needs only pyzmq + msgpack
python examples/manual_control.py            # or: docker compose exec tcms python3 /ws/examples/manual_control.py
```

## Client SDK

```python
from tcms import TCMSClient

tcms = TCMSClient("tcp://localhost:5555")
tcms.connect()
if tcms.request_control("MANUAL"):
    tcms.send_command({"traction": 0.4, "brake": 0.0, "direction": "FORWARD"})  # stays active until changed
tcms.subscribe("VEHICLE_STATE", callback=on_vehicle_state)
tcms.sensors.subscribe("FRONT_CAMERA", callback=on_front_camera)
```

Each `subscribe` starts its own thread and runs your callback there, so keep callbacks short and thread-safe.
Send commands and control requests from one thread. A command stays active until you send a new one, release control
or trigger an emergency stop; **there is no command timeout, so a controller that crashes or loses its connection leaves the
last command running**. `tcms.emergency_stop()` works for any client at any time.

## Configuration

Edit [packages/tcms_core/config/tcms.yaml](packages/tcms_core/config/tcms.yaml) and restart (`docker compose restart`);
the file is mounted into the container, no rebuild needed. Code changes need `docker compose up -d --build`.

* `log_level`: `debug` shows e.g. every command the VCU receives (without `-d`, `docker compose up` prints the logs in your terminal)
* `vehicle.backend`: `mock` | `gazebo` | `physical`
* `sensors`: one entry per sensor, each runs as its own ROS2 node in its own process
* `vcu`: `state_timeout_s`, `safe_brake`, `max_speed_mps`

## Gazebo or a real vehicle

TCMS and the simulator/vehicle drivers talk over ROS2 (DDS), so the container needs host networking:

```bash
docker compose -f compose.yaml -f compose.host.yaml up -d
```

On Linux (including the vehicle computer) this works out of the box. On Docker Desktop, enable host networking in its
settings first. Then set `vehicle.backend: gazebo` and the sensor `source_topic`s in the config. The Gazebo topic interface
in `vehicle/gazebo.py` is an assumption; adapt it to the simulation. Cameras, CAN adapters etc. are passed into the container
with `devices:` / `group_add:` in `compose.yaml`.

## Vehicle computer

Same image, same compose files:

```bash
sudo systemctl enable docker          # Docker starts at boot
docker compose -f compose.yaml -f compose.host.yaml up -d
```

`restart: unless-stopped` brings TCMS back after a crash or reboot. Docker is only the packaging: the vehicle still needs an
independent hardware deadman/emergency brake.

## Project layout

```
Dockerfile, compose.yaml, compose.host.yaml, docker/    image, run configuration, entrypoint
packages/
  tcms/               client SDK + wire protocol (pyzmq, msgpack; NO ROS2)
  tcms_interfaces/    ROS2 msgs/srvs
  tcms_core/          ROS2 nodes + ROS-free logic
    tcms_core/
      control/        core.py (control rules: who drives, limits, safe fallback), vcu_node.py   [Node 1]
      gateway/        server.py (ZeroMQ), gateway_node.py (ZeroMQ <-> ROS2 bridge)
      vehicle/        mock.py, gazebo.py, physical.py (the vehicles), adapter_node.py
      monitoring/     health.py, monitor_node.py                                    [Node 2]
      sensors/        manager.py (starts/restarts sensor processes), camera_node.py, imu_node.py   [Node 3, 4, ...]
      ros/            topic names, QoS, message conversions
      config.py       loads the YAML file named by $TCMS_CONFIG
    config/tcms.yaml  launch/tcms.launch.py
examples/             client examples
tests/                ROS-free tests (pytest)
```

## Tests

The logic is ROS-free, so the tests need no ROS2 and no Docker:

```bash
pip install pytest pyyaml pyzmq msgpack numpy opencv-python-headless
python -m pytest
```
