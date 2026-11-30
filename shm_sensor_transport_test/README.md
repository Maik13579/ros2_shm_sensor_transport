# shm_sensor_transport_test

Sensor interoperability fixtures, a composable C++ image publisher, and an image
benchmark runner for the shared-memory sensor transport packages.

## Sensor exchange fixtures

The fixtures exchange Image, CompressedImage, and PointCloud2 messages between
independent C++ and Python endpoints, checking sensor metadata and payload bytes.
A relay fixture exercises a C++ image source, composable relay, and Python loader.

## Image benchmark

The runner compares normal ROS image reception and shared-memory reception in
separate Python subscriber processes. Both paths produce `sensor_msgs.msg.Image`
and validate deterministic payload bytes.

Each phase publishes three unmeasured warm-up messages, waits one second, and
then starts the measured stream. Initialization, warm-up messages, and the pause
are excluded from latency, delivery counts, and the CPU measurement window.

```bash
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 --subscribers 1
```

`--warmup-frames` defaults to `3`; `--warmup-pause` defaults to `1.0` seconds.
`--subscribers N` creates N separate Python worker processes. Slot retention is
finite, and best-effort delivery counts must be read alongside latency and CPU.

Current measurements and measurement details are in [BENCHMARK.md](../BENCHMARK.md).
