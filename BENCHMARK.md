# Benchmarks

Measured on 2026-11-30 with a 12th Gen Intel(R) Core(TM) i5-12500H, ROS 2 Jazzy,
Python 3.12.3, Fast DDS (`rmw_fastrtps_cpp`), and Release builds.
Sensor packages: `1.0.0`. Shared-memory core: `c469077`.

## Measurement method

Each phase publishes **three warm-up messages**, waits **one second**, then starts
the measured stream. Warm-up messages have separate frame identifiers and are
excluded from frame counts, validation counts, and latency statistics. The CPU
and wall-time window begins at the publisher's measurement-start marker and ends
when the phase completes; initialization, warm-up, and the pause are excluded.
CPU totals cover the benchmark parent and its C++ and Python child processes.
CPU consumed before the measurement window is subtracted from those totals.

The two phases run sequentially:

- **Normal:** a C++ component publishes `sensor_msgs/Image` over ROS, and separate
  Python processes subscribe directly.
- **SHM:** the publisher and `ShmImageRelayComponent` share a component container
  with intra-process communication enabled. Separate Python processes reconstruct
  `sensor_msgs.msg.Image` using `ShmSubscriber` and `RosImageLoader`.

Both paths use best-effort sensor QoS. Latency describes received frames only;
read delivery counts and throughput alongside latency and CPU. Dropped frames
reduce subscriber work. Byte `i` in frame `n` is `(n + i) % 251`; every received
frame is checked at deterministic sentinel positions.

Each scenario was run three times. Table cells are medians of the three per-run
measurements, including the per-run minimum and maximum latency. CPU percentage
can exceed 100% when several cores are active. RSS values are process high-water
marks and can include warm-up allocations; child RSS is a maximum, not a sum.
These fixed-rate scenarios do not measure maximum sustainable throughput.

[Per-run measurements](shm_sensor_transport_test/benchmarks/2026-11-30.json)
contain the measurements used below.

## 1 MiB, 120 Hz, 1 Subscriber Process

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal | SHM |
| --- | ---: | ---: |
| Subscribers | 1 | 1 |
| Expected delivered frames | 600 | 600 |
| Received frames | 90 | 600 |
| Valid frames | 90 / 90 | 600 / 600 |
| Mean latency | 1.392 ms | 0.762 ms |
| Median latency | 1.321 ms | 0.710 ms |
| Min latency | 1.032 ms | 0.423 ms |
| Max latency | 1.996 ms | 1.778 ms |
| Receive rate | 23.6 fps | 120.2 fps |
| Receive throughput | 23.6 MiB/s | 120.2 MiB/s |
| Wall throughput | 11.9 MiB/s | 107.2 MiB/s |
| CPU time / wall time | 1.076 s / 6.588 s | 1.164 s / 5.597 s |
| CPU percent | 15.3% | 20.8% |
| Max RSS, benchmark process | 74,432 KiB | 74,940 KiB |
| Max RSS, child processes | 81,548 KiB | 88,252 KiB |

Across three SHM runs: **1,800 / 1,800** requested deliveries arrived; all passed payload validation.

## 1 MiB, 120 Hz, 2 Subscriber Processes

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 \
  --timeout 30 --subscribers 2 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal | SHM |
| --- | ---: | ---: |
| Subscribers | 2 | 2 |
| Expected delivered frames | 1200 | 1200 |
| Received frames | 116 | 1200 |
| Valid frames | 116 / 116 | 1200 / 1200 |
| Mean latency | 1.570 ms | 0.761 ms |
| Median latency | 1.529 ms | 0.713 ms |
| Min latency | 1.145 ms | 0.424 ms |
| Max latency | 2.863 ms | 2.114 ms |
| Receive rate | 29.0 fps | 240.5 fps |
| Receive throughput | 29.0 MiB/s | 240.5 MiB/s |
| Wall throughput | 17.6 MiB/s | 214.4 MiB/s |
| CPU time / wall time | 1.388 s / 7.589 s | 1.557 s / 5.597 s |
| CPU percent | 19.9% | 27.8% |
| Max RSS, benchmark process | 74,832 KiB | 75,452 KiB |
| Max RSS, child processes | 81,752 KiB | 87,564 KiB |

Across three SHM runs: **3,600 / 3,600** requested deliveries arrived; all passed payload validation.

## 1 MiB, 120 Hz, 3 Subscriber Processes

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 \
  --timeout 30 --subscribers 3 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal | SHM |
| --- | ---: | ---: |
| Subscribers | 3 | 3 |
| Expected delivered frames | 1800 | 1800 |
| Received frames | 265 | 1800 |
| Valid frames | 265 / 265 | 1800 / 1800 |
| Mean latency | 1.610 ms | 0.795 ms |
| Median latency | 1.550 ms | 0.752 ms |
| Min latency | 1.129 ms | 0.448 ms |
| Max latency | 3.112 ms | 2.087 ms |
| Receive rate | 53.4 fps | 360.7 fps |
| Receive throughput | 53.4 MiB/s | 360.7 MiB/s |
| Wall throughput | 40.2 MiB/s | 321.4 MiB/s |
| CPU time / wall time | 1.747 s / 6.590 s | 2.046 s / 5.600 s |
| CPU percent | 26.5% | 36.5% |
| Max RSS, benchmark process | 74,936 KiB | 75,424 KiB |
| Max RSS, child processes | 81,860 KiB | 88,748 KiB |

Across three SHM runs: **5,400 / 5,400** requested deliveries arrived; all passed payload validation.

## 1 MiB, 60 Hz, 1 Subscriber Process

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 300 --payload-size 1048576 --rate-hz 60 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal | SHM |
| --- | ---: | ---: |
| Subscribers | 1 | 1 |
| Expected delivered frames | 300 | 300 |
| Received frames | 26 | 300 |
| Valid frames | 26 / 26 | 300 / 300 |
| Mean latency | 1.447 ms | 0.829 ms |
| Median latency | 1.393 ms | 0.750 ms |
| Min latency | 1.223 ms | 0.459 ms |
| Max latency | 1.991 ms | 1.803 ms |
| Receive rate | 5.3 fps | 60.2 fps |
| Receive throughput | 5.3 MiB/s | 60.2 MiB/s |
| Wall throughput | 4.0 MiB/s | 53.8 MiB/s |
| CPU time / wall time | 0.569 s / 6.565 s | 0.640 s / 5.572 s |
| CPU percent | 8.7% | 11.5% |
| Max RSS, benchmark process | 74,416 KiB | 75,068 KiB |
| Max RSS, child processes | 81,480 KiB | 87,368 KiB |

Across three SHM runs: **900 / 900** requested deliveries arrived; all passed payload validation.

## 256 KiB, 240 Hz, 1 Subscriber Process

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 1200 --payload-size 262144 --rate-hz 240 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal | SHM |
| --- | ---: | ---: |
| Subscribers | 1 | 1 |
| Expected delivered frames | 1200 | 1200 |
| Received frames | 1200 | 1200 |
| Valid frames | 1200 / 1200 | 1200 / 1200 |
| Mean latency | 0.547 ms | 0.458 ms |
| Median latency | 0.531 ms | 0.444 ms |
| Min latency | 0.326 ms | 0.196 ms |
| Max latency | 1.033 ms | 0.850 ms |
| Receive rate | 240.2 fps | 240.2 fps |
| Receive throughput | 60.1 MiB/s | 60.1 MiB/s |
| Wall throughput | 53.6 MiB/s | 53.5 MiB/s |
| CPU time / wall time | 1.362 s / 5.601 s | 1.139 s / 5.607 s |
| CPU percent | 24.3% | 20.3% |
| Max RSS, benchmark process | 74,492 KiB | 75,088 KiB |
| Max RSS, child processes | 78,648 KiB | 79,704 KiB |

Across three SHM runs: **3,600 / 3,600** requested deliveries arrived; all passed payload validation.

## 4 MiB, 30 Hz, 1 Subscriber Process

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 150 --payload-size 4194304 --rate-hz 30 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal | SHM |
| --- | ---: | ---: |
| Subscribers | 1 | 1 |
| Expected delivered frames | 150 | 150 |
| Received frames | 13 | 150 |
| Valid frames | 13 / 13 | 150 / 150 |
| Mean latency | 5.107 ms | 1.594 ms |
| Median latency | 4.879 ms | 1.504 ms |
| Min latency | 4.636 ms | 1.190 ms |
| Max latency | 5.669 ms | 3.995 ms |
| Receive rate | 3.0 fps | 30.2 fps |
| Receive throughput | 11.8 MiB/s | 120.9 MiB/s |
| Wall throughput | 6.9 MiB/s | 108.6 MiB/s |
| CPU time / wall time | 0.925 s / 7.515 s | 0.880 s / 5.525 s |
| CPU percent | 12.3% | 15.9% |
| Max RSS, benchmark process | 74,532 KiB | 74,868 KiB |
| Max RSS, child processes | 99,168 KiB | 122,068 KiB |

Across three SHM runs: **450 / 450** requested deliveries arrived; all passed payload validation.
