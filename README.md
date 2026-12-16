# TCMS - Train Control and Monitoring System

ROS2 vehicle-side service, packaged as one Docker image. Manual, remote and autonomous controllers connect over
ZeroMQ/TCP using the small ROS-free `tcms` Python SDK.

## Quick start

The only requirement is Docker.

```bash
docker compose build --no-cache # build the image
docker compose up --abort-on-container-exit # start the service

# special command to build only the soruce code (ignore if you are not directly working with tcms)
sudo docker compose build --build-arg PKGS_CACHEBUST=2 
```

The service listens on `tcp://localhost:5555` (requests, commands) and `:5556` (vehicle state, sensors).

Try it with the example controller (any machine that can reach the ports, no ROS2 needed):

```bash
pip install ./packages/tcms                  # the SDK; needs only pyzmq + msgpack
python examples/manual_control.py            # or: docker compose exec tcms python3 /ws/examples/manual_control.py
```

## Configuration

Edit [packages/tcms_core/config/tcms.yaml](packages/tcms_core/config/tcms.yaml) and restart (`docker compose restart`);
the file is mounted into the container, no rebuild needed.

* `log_level`: `debug` shows e.g. every command the VCU receives (without `-d`, `docker compose up` prints the logs in your terminal)
* `vehicle.backend`: `mock` | `gazebo` | `physical`
* `sensors`: one entry per sensor, each runs as its own ROS2 node in its own process


