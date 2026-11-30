# shm_sensor_transport_test

Sensor interoperability fixtures, a composable C++ image publisher, and an image
benchmark runner for the shared-memory sensor transport packages.

## Sensor exchange fixtures

The fixtures exchange Image, CompressedImage, and PointCloud2 messages between
independent C++ and Python endpoints, checking sensor metadata and payload bytes.
A relay fixture exercises a C++ image source, composable relay, and Python loader.

## Image benchmark

All seven columns use a **C++ publisher**. Py and C++ identify the subscriber
language:

| Column | Publishing path | Subscribers |
| --- | --- | --- |
| Normal Py | Standard ROS image publisher | Separate Python processes |
| SHM Py (Relay) | Standard publisher → colocated SHM relay | Separate Python processes |
| SHM Py | Direct SHM publisher | Separate Python processes |
| Normal C++ | Standard ROS image publisher | Separate C++ processes |
| SHM C++ (Relay) | Standard publisher → colocated SHM relay | Separate C++ processes |
| SHM C++ | Direct SHM publisher | Separate C++ processes |
| IPC | Standard publisher, intra-process communication | C++ nodes in the publisher process |

Every subscriber receives a normal image message and checks deterministic payload
bytes. The SHM paths use eight slots of the configured payload size. The relay
shares a component container with the source and uses intra-process communication.
IPC publishes a `std::unique_ptr<Image>` and delivers `Image::ConstSharedPtr` to
each subscriber. The benchmark verifies both message and payload pointer identity
for every IPC delivery, including runs with multiple subscribers.

Each phase publishes three unmeasured warm-up messages, waits one second, and
then starts the measured stream. Initialization, warm-up messages, and the pause
are excluded from latency, delivery counts, and the CPU measurement window.

```bash
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 --subscribers 1 \
  --json-output results.json
```

`--warmup-frames` defaults to `3`; `--warmup-pause` defaults to `1.0` seconds.
`--subscribers N` creates N subscriber processes in the first six phases and N
subscriber nodes in the IPC process. `--json-output` optionally saves all phase
summaries. Slot retention is finite, and best-effort delivery counts must be read
alongside latency and CPU.

Current measurements and measurement details are in [BENCHMARK.md](../BENCHMARK.md).
