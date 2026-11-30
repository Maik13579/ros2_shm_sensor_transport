# Copyright 2026 Maik Knof
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from __future__ import annotations

import argparse
import ctypes
import errno
import json
import os
import resource
import statistics
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import launch
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessIO
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

from shm_sensor_transport_py import ShmSubscriber
from shm_sensor_transport_py.loaders import RosImageLoader


IMAGE_TOPIC = '/benchmark/image_raw'


@dataclass
class ResourceSample:
    """CPU and memory counters captured before or after one benchmark phase."""

    monotonic: float
    user_seconds: float
    system_seconds: float
    self_max_rss_kib: int
    children_max_rss_kib: int
    live_child_cpu_seconds: float = 0.0


@dataclass
class PhaseMetrics:
    """Computed resource counters for one benchmark phase."""

    wall_seconds: float
    cpu_seconds: float
    cpu_percent: float
    self_max_rss_kib: int
    children_max_rss_kib: int


@dataclass
class SubscriberResult:
    """Measurements returned by one subscriber worker process."""

    latencies_ms: list[float]
    receive_times: list[float]
    valid_samples: list[bool]
    valid_frames: int
    first_receive_time: float | None
    last_receive_time: float | None


@dataclass
class PhaseSummary:
    """Display-ready benchmark measurements for one phase."""

    subscriber_count: int
    expected_frames: int | None
    received_frames: int
    valid_frames: int
    mean_latency_ms: float
    median_latency_ms: float
    min_latency_ms: float
    max_latency_ms: float
    receive_rate_fps: float
    receive_throughput_mib_s: float
    wall_throughput_mib_s: float
    cpu_seconds: float
    wall_seconds: float
    cpu_percent: float
    self_max_rss_kib: int
    children_max_rss_kib: int


class BenchmarkSubscriber(Node):
    """Measure one benchmark phase and validate each received payload."""

    def __init__(
        self,
        mode: str,
        subscriber_index: int,
        frame_count: int,
        payload_size: int,
        rate_hz: float,
    ) -> None:
        super().__init__(f'shm_sensor_transport_{mode}_benchmark_subscriber_{subscriber_index}')
        self._mode = mode
        self._subscriber_index = subscriber_index
        self._frame_count = frame_count
        self._payload_size = payload_size
        self._expected_receive_window = (frame_count / max(1.0, rate_hz)) + 1.0
        self.latencies_ms = []
        self.receive_times = []
        self.valid_samples = []
        self.valid_frames = 0
        self.first_receive_time = None
        self.last_receive_time = None
        if mode == 'normal':
            self._subscription = self.create_subscription(
                Image,
                IMAGE_TOPIC,
                self._on_normal_image,
                qos_profile_sensor_data,
            )
        elif mode == 'shm':
            self._subscription = ShmSubscriber(
                node=self,
                topic=IMAGE_TOPIC,
                loader=RosImageLoader(),
                callback=self._on_shm_image,
            )
        else:
            raise ValueError(f'unknown benchmark mode: {mode}')

    def complete(self) -> bool:
        if len(self.latencies_ms) >= self._frame_count:
            return True
        if self.first_receive_time is None:
            return False
        return (time.monotonic() - self.first_receive_time) >= self._expected_receive_window

    def _on_normal_image(self, msg: Image) -> None:
        self._record(msg.header, msg.data)

    def _on_shm_image(self, msg: Image, _meta) -> None:
        self._record(msg.header, msg.data)

    def _record(self, header, payload) -> None:
        try:
            sequence = int(header.frame_id)
        except ValueError:
            return

        now_ns = self.get_clock().now().nanoseconds
        sent_ns = Time.from_msg(header.stamp).nanoseconds
        now_monotonic = time.monotonic()
        if self.first_receive_time is None:
            self.first_receive_time = now_monotonic
        self.last_receive_time = now_monotonic
        self.latencies_ms.append((now_ns - sent_ns) / 1_000_000.0)
        self.receive_times.append(now_monotonic)
        valid = payload_matches_sequence(payload, sequence, self._payload_size)
        self.valid_samples.append(valid)
        if valid:
            self.valid_frames += 1


def payload_matches_sequence(payload, sequence: int, payload_size: int) -> bool:
    if len(payload) != payload_size:
        return False
    if payload_size == 0:
        return True
    # Full-payload comparison would allocate another large bytes object per frame.
    # These deterministic sentinels keep validation meaningful without dominating the benchmark.
    offsets = {0, payload_size // 4, payload_size // 2, (payload_size * 3) // 4, payload_size - 1}
    return all(payload[offset] == ((sequence + offset) % 251) for offset in offsets)


def make_container(mode: str, frame_count: int, payload_size: int, rate_hz: float,
                   warmup_frames: int = 3, warmup_pause: float = 1.0):
    nodes = [
        ComposableNode(
            package='shm_sensor_transport_test',
            plugin='shm_sensor_transport_test::BenchmarkImagePublisherComponent',
            name=f'{mode}_benchmark_image_publisher',
            parameters=[{
                'topic': IMAGE_TOPIC,
                'frames': frame_count,
                'payload_size': payload_size,
                'rate_hz': rate_hz,
                'start_delay_sec': 1.5,
                'warmup_frames': warmup_frames,
                'warmup_pause_sec': warmup_pause,
            }],
            extra_arguments=[{'use_intra_process_comms': True}],
        )
    ]
    if mode == 'shm':
        nodes.append(
            ComposableNode(
                package='shm_sensor_transport',
                plugin='shm_sensor_transport::ShmImageRelayComponent',
                name='benchmark_shm_image_relay',
                parameters=[{
                    'common.input_topic': IMAGE_TOPIC,
                    'common.name_prefix': 'ros2_shm_benchmark_image',
                    'common.slot_count': 8,
                    'common.slot_size_bytes': payload_size,
                    'common.publish_status': False,
                }],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        )

    return ComposableNodeContainer(
        name=f'{mode}_benchmark_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=nodes,
        output='screen',
    )


_clock_getcpuclockid = ctypes.CDLL(None).clock_getcpuclockid
_clock_getcpuclockid.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
_clock_getcpuclockid.restype = ctypes.c_int


def live_child_cpu_seconds() -> float:
    """Read CPU clocks of live descendants, which getrusage excludes until reaping."""
    seen = {os.getpid()}
    pending = [os.getpid()]
    total = 0.0
    while pending:
        parent = pending.pop()
        children = set()
        for task in Path(f'/proc/{parent}/task').glob('*'):
            try:
                children.update(int(pid) for pid in (task / 'children').read_text().split())
            except FileNotFoundError:
                continue
        for pid in children - seen:
            seen.add(pid)
            pending.append(pid)
            clock_id = ctypes.c_int()
            error = _clock_getcpuclockid(pid, ctypes.byref(clock_id))
            if error == errno.ESRCH:
                continue
            if error:
                raise OSError(error, os.strerror(error))
            try:
                total += time.clock_gettime(clock_id.value)
            except ProcessLookupError:
                continue
    return total


def sample_resources() -> ResourceSample:
    self_usage = resource.getrusage(resource.RUSAGE_SELF)
    child_usage = resource.getrusage(resource.RUSAGE_CHILDREN)
    return ResourceSample(
        monotonic=time.monotonic(),
        user_seconds=self_usage.ru_utime + child_usage.ru_utime,
        system_seconds=self_usage.ru_stime + child_usage.ru_stime,
        self_max_rss_kib=self_usage.ru_maxrss,
        children_max_rss_kib=child_usage.ru_maxrss,
        live_child_cpu_seconds=live_child_cpu_seconds(),
    )


def diff_resources(before: ResourceSample, after: ResourceSample) -> PhaseMetrics:
    wall_seconds = max(0.000001, after.monotonic - before.monotonic)
    cpu_seconds = (
        (after.user_seconds - before.user_seconds) +
        (after.system_seconds - before.system_seconds) +
        after.live_child_cpu_seconds - before.live_child_cpu_seconds
    )
    return PhaseMetrics(
        wall_seconds=wall_seconds,
        cpu_seconds=cpu_seconds,
        cpu_percent=(cpu_seconds / wall_seconds) * 100.0,
        self_max_rss_kib=after.self_max_rss_kib,
        children_max_rss_kib=after.children_max_rss_kib,
    )


def make_subscriber_command(
    mode: str,
    subscriber_index: int,
    frame_count: int,
    payload_size: int,
    rate_hz: float,
    timeout: float,
) -> list[str]:
    """Build a command line for one isolated Python subscriber process."""
    return [
        sys.executable,
        __file__,
        '--subscriber-worker',
        '--mode', mode,
        '--subscriber-index', str(subscriber_index),
        '--frames', str(frame_count),
        '--payload-size', str(payload_size),
        '--rate-hz', str(rate_hz),
        '--timeout', str(timeout),
    ]


def start_subscriber_workers(
    mode: str,
    subscriber_count: int,
    frame_count: int,
    payload_size: int,
    rate_hz: float,
    timeout: float,
) -> list[subprocess.Popen]:
    env = os.environ.copy()
    env.setdefault('PYTHONUNBUFFERED', '1')
    return [
        subprocess.Popen(
            make_subscriber_command(
                mode,
                index,
                frame_count,
                payload_size,
                rate_hz,
                timeout,
            ),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
        )
        for index in range(subscriber_count)
    ]


def terminate_subscriber_workers(processes: list[subprocess.Popen]) -> None:
    for process in processes:
        if process.poll() is None:
            process.terminate()
    deadline = time.monotonic() + 2.0
    for process in processes:
        if process.poll() is None:
            remaining = max(0.0, deadline - time.monotonic())
            try:
                process.wait(timeout=remaining)
            except subprocess.TimeoutExpired:
                process.kill()


def parse_subscriber_results(processes: list[subprocess.Popen]) -> list[SubscriberResult]:
    results = []
    for index, process in enumerate(processes):
        stdout, stderr = process.communicate(timeout=2.0)
        if process.returncode != 0:
            raise RuntimeError(
                f'subscriber worker {index} failed with code {process.returncode}:\n{stderr}'
            )
        json_lines = [line for line in stdout.splitlines() if line.startswith('{')]
        if not json_lines:
            raise RuntimeError(
                f'subscriber worker {index} did not return JSON:\n{stdout}\n{stderr}')
        data = json.loads(json_lines[-1])
        results.append(
            SubscriberResult(
                latencies_ms=data['latencies_ms'],
                receive_times=data['receive_times'],
                valid_samples=data['valid_samples'],
                valid_frames=data['valid_frames'],
                first_receive_time=data['first_receive_time'],
                last_receive_time=data['last_receive_time'],
            )
        )
    return results


def run_launch_phase(
    container,
    mode: str,
    subscriber_count: int,
    frame_count: int,
    payload_size: int,
    rate_hz: float,
    timeout: float,
) -> tuple[PhaseMetrics, list[SubscriberResult]]:
    launch_service = launch.LaunchService()
    starts = []
    output_buffer = ['']

    def measurement_started(event):
        output_buffer[0] = (output_buffer[0] + event.text.decode(errors='replace'))[-1024:]
        if not starts and 'SHM_BENCHMARK_MEASUREMENT_START ' in output_buffer[0]:
            starts.append(sample_resources())

    marker_handler = RegisterEventHandler(OnProcessIO(
        target_action=container, on_stdout=measurement_started))
    launch_service.include_launch_description(launch.LaunchDescription([marker_handler, container]))
    subscriber_processes = start_subscriber_workers(
        mode,
        subscriber_count,
        frame_count,
        payload_size,
        rate_hz,
        timeout,
    )
    done = threading.Event()

    def spin_until_done() -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and any(
            process.poll() is None for process in subscriber_processes
        ):
            time.sleep(0.02)
        done.set()
        launch_service.shutdown()

    spin_thread = threading.Thread(target=spin_until_done, daemon=True)
    spin_thread.start()
    try:
        launch_service.run()
    finally:
        done.set()
        spin_thread.join(timeout=5.0)
        terminate_subscriber_workers(subscriber_processes)
    subscriber_results = parse_subscriber_results(subscriber_processes)
    if not starts:
        raise RuntimeError('Publisher did not announce the measurement start')
    metrics = diff_resources(starts[0], sample_resources())
    return metrics, subscriber_results


def summarize_phase(
    subscriber_results: list[SubscriberResult], frame_count: int, payload_size: int,
    metrics: PhaseMetrics,
) -> PhaseSummary:
    pairs = [
        (latency, receive_time, valid)
        for result in subscriber_results
        for latency, receive_time, valid in zip(
            result.latencies_ms, result.receive_times, result.valid_samples)
    ]
    samples = [latency for latency, _, _ in pairs]
    receive_times = [received for _, received, _ in pairs]
    span = max(0.000001, max(receive_times) - min(receive_times)) if receive_times else 0.0
    received_mib = len(samples) * payload_size / (1024.0 * 1024.0)
    return PhaseSummary(
        subscriber_count=len(subscriber_results),
        expected_frames=frame_count * len(subscriber_results),
        received_frames=len(samples),
        valid_frames=sum(1 for _, _, valid in pairs if valid),
        mean_latency_ms=statistics.mean(samples) if samples else 0.0,
        median_latency_ms=statistics.median(samples) if samples else 0.0,
        min_latency_ms=min(samples) if samples else 0.0,
        max_latency_ms=max(samples) if samples else 0.0,
        receive_rate_fps=len(samples) / span if span else 0.0,
        receive_throughput_mib_s=received_mib / span if span else 0.0,
        wall_throughput_mib_s=received_mib / metrics.wall_seconds,
        cpu_seconds=metrics.cpu_seconds,
        wall_seconds=metrics.wall_seconds,
        cpu_percent=metrics.cpu_percent,
        self_max_rss_kib=metrics.self_max_rss_kib,
        children_max_rss_kib=metrics.children_max_rss_kib,
    )


def print_summary_table(normal: PhaseSummary, shm: PhaseSummary) -> None:
    rows = [
        ('Subscribers', lambda s: str(s.subscriber_count)),
        ('Expected delivered frames', lambda s: str(s.expected_frames)),
        ('Received frames', lambda s: str(s.received_frames)),
        ('Valid frames', lambda s: f'{s.valid_frames} / {s.received_frames}'),
        ('Mean latency', lambda s: f'{s.mean_latency_ms:.3f} ms'),
        ('Median latency', lambda s: f'{s.median_latency_ms:.3f} ms'),
        ('Min latency', lambda s: f'{s.min_latency_ms:.3f} ms'),
        ('Max latency', lambda s: f'{s.max_latency_ms:.3f} ms'),
        ('Receive rate', lambda s: f'{s.receive_rate_fps:.1f} fps'),
        ('Receive throughput', lambda s: f'{s.receive_throughput_mib_s:.1f} MiB/s'),
        ('Wall throughput', lambda s: f'{s.wall_throughput_mib_s:.1f} MiB/s'),
        ('CPU time / wall time', lambda s: f'{s.cpu_seconds:.3f} s / {s.wall_seconds:.3f} s'),
        ('CPU percent', lambda s: f'{s.cpu_percent:.1f}%'),
        ('Max RSS, benchmark process', lambda s: f'{s.self_max_rss_kib} KiB'),
        ('Max RSS, child processes', lambda s: f'{s.children_max_rss_kib} KiB'),
    ]
    print('\n| Metric | Normal | SHM |')
    print('| --- | ---: | ---: |')
    for label, render in rows:
        print(f'| {label} | {render(normal)} | {render(shm)} |')
    print()


def run_subscriber_worker(args) -> None:
    rclpy.init()
    try:
        subscriber = BenchmarkSubscriber(
            args.mode,
            args.subscriber_index,
            args.frames,
            args.payload_size,
            args.rate_hz,
        )
        executor = SingleThreadedExecutor()
        executor.add_node(subscriber)
        deadline = time.monotonic() + args.timeout
        try:
            while rclpy.ok() and time.monotonic() < deadline and not subscriber.complete():
                executor.spin_once(timeout_sec=0.02)
        finally:
            executor.remove_node(subscriber)
            subscriber.destroy_node()
        print(json.dumps({
            'latencies_ms': subscriber.latencies_ms,
            'receive_times': subscriber.receive_times,
            'valid_samples': subscriber.valid_samples,
            'valid_frames': subscriber.valid_frames,
            'first_receive_time': subscriber.first_receive_time,
            'last_receive_time': subscriber.last_receive_time,
        }))
    finally:
        rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=120)
    parser.add_argument('--payload-size', type=int, default=1024 * 1024)
    parser.add_argument('--rate-hz', type=float, default=120.0)
    parser.add_argument('--timeout', type=float, default=20.0)
    parser.add_argument('--subscribers', type=int, default=1)
    parser.add_argument('--warmup-frames', type=int, default=3)
    parser.add_argument('--warmup-pause', type=float, default=1.0)
    parser.add_argument('--subscriber-worker', action='store_true')
    parser.add_argument('--mode', choices=['normal', 'shm'], default='normal')
    parser.add_argument('--subscriber-index', type=int, default=0)
    args = parser.parse_args()
    if args.subscriber_worker:
        run_subscriber_worker(args)
        return
    if args.subscribers < 1:
        parser.error('--subscribers must be at least 1')
    if args.warmup_frames < 0 or args.warmup_pause < 0:
        parser.error('warm-up count and pause must be nonnegative')

    os.environ.setdefault('ROS_LOG_DIR', str(Path.cwd() / 'log/shm_benchmark'))
    normal_metrics, normal_results = run_launch_phase(
        make_container('normal', args.frames, args.payload_size, args.rate_hz,
                       args.warmup_frames, args.warmup_pause),
        'normal',
        args.subscribers,
        args.frames,
        args.payload_size,
        args.rate_hz,
        args.timeout,
    )
    normal_summary = summarize_phase(
        normal_results,
        args.frames,
        args.payload_size,
        normal_metrics,
    )

    shm_metrics, shm_results = run_launch_phase(
        make_container('shm', args.frames, args.payload_size, args.rate_hz,
                       args.warmup_frames, args.warmup_pause),
        'shm',
        args.subscribers,
        args.frames,
        args.payload_size,
        args.rate_hz,
        args.timeout,
    )
    shm_summary = summarize_phase(
        shm_results,
        args.frames,
        args.payload_size,
        shm_metrics,
    )
    print_summary_table(normal_summary, shm_summary)


if __name__ == '__main__':
    main()
