# Benchmarks

Measured on 2026-11-30 with a 12th Gen Intel(R) Core(TM) i5-12500H, ROS 2 Jazzy,
Python 3.12.3, Fast DDS (`rmw_fastrtps_cpp`), and Release builds.
Sensor packages: `1.0.0`. Shared-memory core: `707b982`.

## Measurement method

Each phase publishes **three warm-up messages**, waits **one second**, then starts
the measured stream. Warm-up messages have separate frame identifiers and are
excluded from frame counts, validation counts, and latency statistics. The CPU
and wall-time window begins at the publisher's measurement-start marker and ends
when the phase completes; initialization, warm-up, and the pause are excluded.
CPU totals cover the benchmark parent and its C++ and Python child processes.
CPU consumed before the measurement window is subtracted from those totals.

Seven phases run sequentially, with a **C++ publisher in every phase**:

| Column | Publisher | Subscribers |
| --- | --- | --- |
| Normal Py | Standard ROS image publisher | Separate Python processes |
| SHM Py (Relay) | Standard publisher → colocated SHM relay | Separate Python processes |
| SHM Py | Direct SHM publisher | Separate Python processes |
| Normal C++ | Standard ROS image publisher | Separate C++ processes |
| SHM C++ (Relay) | Standard publisher → colocated SHM relay | Separate C++ processes |
| SHM C++ | Direct SHM publisher | Separate C++ processes |
| IPC | Standard publisher with intra-process communication | C++ nodes in the publisher process |

The relay shares a component container with the source, using intra-process
communication. Both SHM publishing paths use eight slots, each sized for one
payload. Python SHM subscribers reconstruct `sensor_msgs.msg.Image` through
`ShmSubscriber` and `RosImageLoader`; C++ SHM subscribers use `ShmImageSubscriber`.
IPC publishes a `std::unique_ptr<Image>` and uses `Image::ConstSharedPtr`
subscriptions. Its pointer row counts deliveries with both the same message
address and the same payload address as the source. Multiple IPC subscribers
share the immutable image; the other six phases use separate subscriber processes.

The publisher fills the payload before taking its timestamp. Latency runs from
that timestamp to the subscriber callback, after message reconstruction and
before sentinel checks. Payload generation is excluded from latency and included
in CPU totals. CPU and wall time include draining results and shutting down the
phase after the stream. Expected frames equals stream frames multiplied by
subscriber count. Receive rate and throughput count all subscriber deliveries
together, counting logical payload bytes even when IPC shares one image. These
figures describe fixed-rate traffic, not a request/response round trip.

All paths use best-effort, volatile QoS. Standard image subscriptions keep five
samples; SHM metadata keeps one. Latency describes received frames only;
read delivery counts and throughput alongside latency and CPU. Dropped frames
reduce subscriber work. Byte `i` in frame `n` is `(n + i) % 251`; every received
frame is checked at deterministic sentinel positions.

Each scenario was run three times. Table cells are medians of the three per-run
measurements, including the per-run minimum and maximum latency. CPU percentage
can exceed 100% when several cores are active. These fixed-rate scenarios do not
measure maximum sustainable throughput.

[Per-run measurements](shm_sensor_transport_test/benchmarks/2026-11-30.json)
contain the measurements used below.

## 1 MiB, 120 Hz, 1 Subscriber

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal Py | SHM Py (Relay) | SHM Py | Normal C++ | SHM C++ (Relay) | SHM C++ | IPC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Subscribers | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| Expected frames | 600 | 600 | 600 | 600 | 600 | 600 | 600 |
| Received frames | 153 | 600 | 600 | 158 | 600 | 600 | 600 |
| Valid frames | 153 / 153 | 600 / 600 | 600 / 600 | 158 / 158 | 600 / 600 | 600 / 600 | 600 / 600 |
| IPC pointer matches | — | — | — | — | — | — | 600 / 600 |
| Mean latency | 2.549 ms | 1.423 ms | 1.299 ms | 1.031 ms | 0.865 ms | 0.768 ms | 0.073 ms |
| Median latency | 2.523 ms | 1.398 ms | 1.255 ms | 1.014 ms | 0.856 ms | 0.766 ms | 0.074 ms |
| Min latency | 1.354 ms | 0.627 ms | 0.513 ms | 0.450 ms | 0.374 ms | 0.299 ms | 0.008 ms |
| Max latency | 4.030 ms | 2.877 ms | 3.154 ms | 1.755 ms | 1.937 ms | 1.604 ms | 0.194 ms |
| Receive rate | 31.4 fps | 120.2 fps | 120.3 fps | 31.8 fps | 120.2 fps | 120.2 fps | 120.2 fps |
| Receive throughput | 31.4 MiB/s | 120.2 MiB/s | 120.3 MiB/s | 31.8 MiB/s | 120.2 MiB/s | 120.2 MiB/s | 120.2 MiB/s |
| Wall throughput | 23.2 MiB/s | 106.9 MiB/s | 107.2 MiB/s | 24.0 MiB/s | 107.0 MiB/s | 107.1 MiB/s | 117.4 MiB/s |
| CPU time | 1.926 s | 2.054 s | 1.950 s | 1.462 s | 1.386 s | 1.429 s | 0.624 s |
| Wall time | 6.597 s | 5.612 s | 5.600 s | 6.597 s | 5.607 s | 5.602 s | 5.112 s |
| CPU percent | 29.2% | 36.6% | 34.8% | 22.2% | 24.7% | 25.5% | 12.2% |

## 1 MiB, 120 Hz, 2 Subscribers

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 \
  --timeout 30 --subscribers 2 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal Py | SHM Py (Relay) | SHM Py | Normal C++ | SHM C++ (Relay) | SHM C++ | IPC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Subscribers | 2 | 2 | 2 | 2 | 2 | 2 | 2 |
| Expected frames | 1200 | 1200 | 1200 | 1200 | 1200 | 1200 | 1200 |
| Received frames | 463 | 1200 | 1200 | 352 | 1200 | 1200 | 1200 |
| Valid frames | 463 / 463 | 1200 / 1200 | 1200 / 1200 | 352 / 352 | 1200 / 1200 | 1200 / 1200 | 1200 / 1200 |
| IPC pointer matches | — | — | — | — | — | — | 1200 / 1200 |
| Mean latency | 2.641 ms | 1.507 ms | 1.421 ms | 1.237 ms | 0.915 ms | 0.765 ms | 0.094 ms |
| Median latency | 2.556 ms | 1.470 ms | 1.392 ms | 1.197 ms | 0.894 ms | 0.756 ms | 0.091 ms |
| Min latency | 1.440 ms | 0.595 ms | 0.511 ms | 0.494 ms | 0.367 ms | 0.287 ms | 0.014 ms |
| Max latency | 4.589 ms | 3.258 ms | 2.847 ms | 2.672 ms | 2.025 ms | 1.699 ms | 0.319 ms |
| Receive rate | 93.1 fps | 240.5 fps | 240.5 fps | 71.0 fps | 240.4 fps | 240.4 fps | 240.4 fps |
| Receive throughput | 93.1 MiB/s | 240.5 MiB/s | 240.5 MiB/s | 71.0 MiB/s | 240.4 MiB/s | 240.4 MiB/s | 240.4 MiB/s |
| Wall throughput | 70.2 MiB/s | 213.8 MiB/s | 214.3 MiB/s | 53.3 MiB/s | 213.9 MiB/s | 213.5 MiB/s | 234.7 MiB/s |
| CPU time | 3.156 s | 3.045 s | 3.103 s | 1.765 s | 1.737 s | 1.725 s | 0.645 s |
| Wall time | 6.598 s | 5.613 s | 5.599 s | 6.599 s | 5.611 s | 5.622 s | 5.114 s |
| CPU percent | 47.8% | 54.3% | 55.4% | 26.7% | 30.9% | 30.7% | 12.6% |

## 1 MiB, 120 Hz, 3 Subscribers

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 600 --payload-size 1048576 --rate-hz 120 \
  --timeout 30 --subscribers 3 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal Py | SHM Py (Relay) | SHM Py | Normal C++ | SHM C++ (Relay) | SHM C++ | IPC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Subscribers | 3 | 3 | 3 | 3 | 3 | 3 | 3 |
| Expected frames | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 | 1800 |
| Received frames | 781 | 1800 | 1800 | 766 | 1800 | 1800 | 1800 |
| Valid frames | 781 / 781 | 1800 / 1800 | 1800 / 1800 | 766 / 766 | 1800 / 1800 | 1800 / 1800 | 1800 / 1800 |
| IPC pointer matches | — | — | — | — | — | — | 1800 / 1800 |
| Mean latency | 2.949 ms | 1.640 ms | 1.494 ms | 1.293 ms | 0.912 ms | 0.779 ms | 0.101 ms |
| Median latency | 2.843 ms | 1.614 ms | 1.465 ms | 1.254 ms | 0.906 ms | 0.769 ms | 0.104 ms |
| Min latency | 1.429 ms | 0.635 ms | 0.564 ms | 0.437 ms | 0.351 ms | 0.283 ms | 0.013 ms |
| Max latency | 6.933 ms | 3.634 ms | 4.199 ms | 2.718 ms | 1.964 ms | 1.697 ms | 0.286 ms |
| Receive rate | 157.5 fps | 360.7 fps | 360.7 fps | 153.7 fps | 360.6 fps | 360.6 fps | 360.7 fps |
| Receive throughput | 157.5 MiB/s | 360.7 MiB/s | 360.7 MiB/s | 153.7 MiB/s | 360.6 MiB/s | 360.6 MiB/s | 360.7 MiB/s |
| Wall throughput | 118.4 MiB/s | 321.0 MiB/s | 321.6 MiB/s | 116.1 MiB/s | 320.8 MiB/s | 321.7 MiB/s | 351.8 MiB/s |
| CPU time | 4.494 s | 4.411 s | 4.284 s | 2.250 s | 2.055 s | 1.999 s | 0.670 s |
| Wall time | 6.597 s | 5.607 s | 5.598 s | 6.598 s | 5.612 s | 5.594 s | 5.116 s |
| CPU percent | 68.1% | 78.7% | 76.5% | 34.1% | 36.6% | 35.7% | 13.1% |

## 1 MiB, 60 Hz, 1 Subscriber

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 300 --payload-size 1048576 --rate-hz 60 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal Py | SHM Py (Relay) | SHM Py | Normal C++ | SHM C++ (Relay) | SHM C++ | IPC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Subscribers | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| Expected frames | 300 | 300 | 300 | 300 | 300 | 300 | 300 |
| Received frames | 80 | 300 | 300 | 86 | 300 | 300 | 300 |
| Valid frames | 80 / 80 | 300 / 300 | 300 / 300 | 86 / 86 | 300 / 300 | 300 / 300 | 300 / 300 |
| IPC pointer matches | — | — | — | — | — | — | 300 / 300 |
| Mean latency | 2.504 ms | 1.538 ms | 1.563 ms | 1.238 ms | 0.924 ms | 0.769 ms | 0.090 ms |
| Median latency | 2.477 ms | 1.522 ms | 1.521 ms | 1.185 ms | 0.924 ms | 0.751 ms | 0.093 ms |
| Min latency | 1.444 ms | 0.676 ms | 0.657 ms | 0.497 ms | 0.384 ms | 0.328 ms | 0.029 ms |
| Max latency | 3.451 ms | 3.157 ms | 3.177 ms | 2.164 ms | 1.886 ms | 1.791 ms | 0.184 ms |
| Receive rate | 16.6 fps | 60.2 fps | 60.2 fps | 17.6 fps | 60.2 fps | 60.2 fps | 60.2 fps |
| Receive throughput | 16.6 MiB/s | 60.2 MiB/s | 60.2 MiB/s | 17.6 MiB/s | 60.2 MiB/s | 60.2 MiB/s | 60.2 MiB/s |
| Wall throughput | 12.2 MiB/s | 53.7 MiB/s | 53.8 MiB/s | 13.1 MiB/s | 53.7 MiB/s | 53.8 MiB/s | 58.7 MiB/s |
| CPU time | 1.124 s | 1.126 s | 1.252 s | 0.862 s | 0.802 s | 0.706 s | 0.325 s |
| Wall time | 6.575 s | 5.583 s | 5.575 s | 6.573 s | 5.584 s | 5.572 s | 5.113 s |
| CPU percent | 17.1% | 20.2% | 22.4% | 13.1% | 14.4% | 12.7% | 6.3% |

## 256 KiB, 240 Hz, 1 Subscriber

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 1200 --payload-size 262144 --rate-hz 240 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal Py | SHM Py (Relay) | SHM Py | Normal C++ | SHM C++ (Relay) | SHM C++ | IPC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Subscribers | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| Expected frames | 1200 | 1200 | 1200 | 1200 | 1200 | 1200 | 1200 |
| Received frames | 1200 | 1200 | 1200 | 1200 | 1200 | 1200 | 1200 |
| Valid frames | 1200 / 1200 | 1200 / 1200 | 1200 / 1200 | 1200 / 1200 | 1200 / 1200 | 1200 / 1200 | 1200 / 1200 |
| IPC pointer matches | — | — | — | — | — | — | 1200 / 1200 |
| Mean latency | 0.893 ms | 0.778 ms | 0.698 ms | 0.432 ms | 0.488 ms | 0.398 ms | 0.045 ms |
| Median latency | 0.857 ms | 0.760 ms | 0.666 ms | 0.417 ms | 0.478 ms | 0.392 ms | 0.038 ms |
| Min latency | 0.379 ms | 0.249 ms | 0.215 ms | 0.123 ms | 0.141 ms | 0.085 ms | 0.003 ms |
| Max latency | 1.828 ms | 1.622 ms | 1.524 ms | 1.052 ms | 0.967 ms | 0.902 ms | 0.213 ms |
| Receive rate | 240.2 fps | 240.2 fps | 240.3 fps | 240.2 fps | 240.2 fps | 240.2 fps | 240.2 fps |
| Receive throughput | 60.1 MiB/s | 60.1 MiB/s | 60.1 MiB/s | 60.0 MiB/s | 60.1 MiB/s | 60.1 MiB/s | 60.1 MiB/s |
| Wall throughput | 53.5 MiB/s | 53.4 MiB/s | 53.5 MiB/s | 53.5 MiB/s | 53.4 MiB/s | 53.5 MiB/s | 58.7 MiB/s |
| CPU time | 2.248 s | 2.014 s | 1.901 s | 1.259 s | 1.335 s | 1.169 s | 0.434 s |
| Wall time | 5.608 s | 5.620 s | 5.609 s | 5.609 s | 5.620 s | 5.609 s | 5.111 s |
| CPU percent | 40.1% | 35.8% | 33.9% | 22.4% | 23.7% | 20.8% | 8.5% |

## 4 MiB, 30 Hz, 1 Subscriber

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
ROS_LOG_DIR=/root/ros2_ws/log/shm_benchmark \
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shm_sensor_transport_test benchmark_image_transport \
  --frames 150 --payload-size 4194304 --rate-hz 30 \
  --timeout 30 --subscribers 1 --warmup-frames 3 --warmup-pause 1.0
```

| Metric | Normal Py | SHM Py (Relay) | SHM Py | Normal C++ | SHM C++ (Relay) | SHM C++ | IPC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Subscribers | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| Expected frames | 150 | 150 | 150 | 150 | 150 | 150 | 150 |
| Received frames | 37 | 150 | 150 | 34 | 150 | 150 | 150 |
| Valid frames | 37 / 37 | 150 / 150 | 150 / 150 | 34 / 34 | 150 / 150 | 150 / 150 | 150 / 150 |
| IPC pointer matches | — | — | — | — | — | — | 150 / 150 |
| Mean latency | 8.566 ms | 3.465 ms | 3.143 ms | 3.734 ms | 2.285 ms | 2.003 ms | 0.106 ms |
| Median latency | 8.413 ms | 3.205 ms | 2.938 ms | 3.828 ms | 2.116 ms | 1.887 ms | 0.110 ms |
| Min latency | 6.227 ms | 1.560 ms | 1.421 ms | 2.035 ms | 0.976 ms | 0.890 ms | 0.037 ms |
| Max latency | 12.416 ms | 6.799 ms | 6.521 ms | 6.365 ms | 6.002 ms | 4.395 ms | 0.259 ms |
| Receive rate | 8.9 fps | 30.2 fps | 30.2 fps | 7.4 fps | 30.2 fps | 30.2 fps | 30.2 fps |
| Receive throughput | 35.6 MiB/s | 120.8 MiB/s | 121.0 MiB/s | 29.8 MiB/s | 120.9 MiB/s | 120.9 MiB/s | 120.8 MiB/s |
| Wall throughput | 17.4 MiB/s | 108.3 MiB/s | 108.6 MiB/s | 20.8 MiB/s | 108.4 MiB/s | 108.6 MiB/s | 117.3 MiB/s |
| CPU time | 1.613 s | 1.520 s | 1.415 s | 1.225 s | 1.121 s | 1.065 s | 0.563 s |
| Wall time | 6.532 s | 5.541 s | 5.526 s | 6.526 s | 5.536 s | 5.527 s | 5.114 s |
| CPU percent | 24.1% | 27.4% | 25.6% | 18.8% | 20.2% | 19.3% | 11.0% |
