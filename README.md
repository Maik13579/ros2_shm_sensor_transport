# ROS 2 Shared Memory Sensor Transport

Shared-memory transport for ROS 2 images, compressed images, and point clouds
between C++ and Python processes on the same Linux host. Small ROS messages
carry sensor metadata; the bulk data travels through a shared-memory ring.

The transport uses [ros2_shm_transport](https://github.com/Maik13579/ros2_shm_transport)
for allocation, ring storage, synchronization, snapshot validation, and payload
copies. That repository is included as the top-level `ros2_shm_transport`
submodule. Each package declares normal ROS package dependencies on the core;
applications can also use an independently installed core.

## Packages

| Package | Purpose |
| --- | --- |
| [shm_sensor_transport_interfaces](shm_sensor_transport_interfaces/README.md) | Sensor layout messages containing a generic SHM payload descriptor |
| [shm_sensor_transport](shm_sensor_transport/README.md) | C++ sensor adapters and composable relay nodes |
| [shm_sensor_transport_py](shm_sensor_transport_py/README.md) | Python sensor adapters and ROS, NumPy, OpenCV, and Open3D loaders |
| [image_transport_shm](image_transport_shm/README.md) | `shm` plugin for `image_transport` |
| [point_cloud_transport_shm](point_cloud_transport_shm/README.md) | `shm` plugin for `point_cloud_transport` |
| [adapted_image_transport](adapted_image_transport/README.md) | Image type adapters |
| [adapted_point_cloud_transport](adapted_point_cloud_transport/README.md) | Point-cloud type adapters |
| [shm_sensor_transport_rviz](shm_sensor_transport_rviz/README.md) | RViz image and point-cloud displays |
| [shm_sensor_transport_test](shm_sensor_transport_test/README.md) | Sensor interoperability fixtures and benchmark tools |

## Data flow

```mermaid
flowchart LR
    Sensor[Sensor message] --> Adapter[Sensor publisher adapter]
    Adapter -->|data bytes| Ring[(Publisher-owned SHM ring)]
    Adapter -->|sensor layout + ShmPayload| Topic[ROS metadata topic]
    Topic --> Subscriber[Sensor subscriber adapter]
    Ring -->|validate and copy| Subscriber
    Subscriber --> Output[Sensor message or loaded array]
```

Direct publishers accept ordinary `sensor_msgs/msg/Image`, `CompressedImage`, or
`PointCloud2` messages. Subscribers reconstruct those messages or pass owned
bytes to a selected loader. Compressed images retain their format and compressed
bytes without recompression.

Relay components add SHM publication to existing sensor topics. Loading a driver
and relay in the same component container with intra-process communication
avoids sending the input payload through DDS between those components.

## Metadata and ownership

The metadata topic for `/camera/image_raw` is `/camera/image_raw/_shm`.
`ShmImage`, `ShmCompressedImage`, and `ShmPointCloud2` contain a
`shm_transport_interfaces/msg/ShmPayload payload` field alongside their sensor
layout. The descriptor identifies one exact snapshot.

Every publisher owns a separate, uniquely named ring, including publishers on
the same topic. Ring slots have finite retention: overwritten snapshots are
dropped. Subscribers receive owned copies that remain valid after slot reuse or
publisher shutdown. Processes must share the same `/dev/shm` namespace and
normally run under the same user.

## Benchmarks

[BENCHMARK.md](BENCHMARK.md) describes the image benchmark, its measurement
method, and measured results for different payload sizes and subscriber counts.

## License and maintainer

Apache License 2.0. See [LICENSE](LICENSE).

Maintainer: Maik Knof.
