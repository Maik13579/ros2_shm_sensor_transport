# Copyright 2026 Maik Knof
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


"""Exercise warm-up sequencing and exclusion from the measurement window."""

import json
import re
import subprocess
import sys
import time

import pytest

from shm_sensor_transport_test import benchmark_image_transport as benchmark


@pytest.mark.parametrize('subscribers', [1, 3])
def test_three_warmup_messages_precede_measurement(tmp_path, subscribers):
    json_output = tmp_path / 'results.json'
    start = time.monotonic()
    result = subprocess.run([
        sys.executable, benchmark.__file__, '--frames', '8', '--payload-size', '4096',
        '--rate-hz', '40', '--timeout', '15', '--warmup-frames', '3', '--warmup-pause', '0.25',
        '--subscribers', str(subscribers), '--json-output', str(json_output),
    ], capture_output=True, text=True, timeout=45)
    elapsed = time.monotonic() - start
    assert result.returncode == 0, result.stdout + result.stderr
    completed = [int(value) for value in re.findall(
        r'SHM_BENCHMARK_WARMUP_COMPLETE (\d+)', result.stdout)]
    started = [int(value) for value in re.findall(
        r'SHM_BENCHMARK_MEASUREMENT_START (\d+)', result.stdout)]
    assert len(completed) == len(started) == 7
    assert all(begin - warm >= 240_000_000 for warm, begin in zip(completed, started))
    rows = {}
    for line in result.stdout.splitlines():
        if line.startswith('| '):
            cells = [value.strip() for value in line.strip('|').split('|')]
            rows[cells[0]] = cells[1:]
    labels = ['Normal Py', 'SHM Py (Relay)', 'SHM Py', 'Normal C++',
              'SHM C++ (Relay)', 'SHM C++', 'IPC']
    assert rows['Metric'] == labels
    delivered = str(8 * subscribers)
    assert rows['Expected frames'] == [delivered] * 7
    assert rows['Received frames'] == [delivered] * 7
    assert rows['Valid frames'] == [f'{delivered} / {delivered}'] * 7
    assert rows['IPC pointer matches'] == ['—'] * 6 + [
        f'{delivered} / {delivered}']
    results = json.loads(json_output.read_text())
    assert list(results['phases']) == labels
    for phase in results['phases'].values():
        assert phase['expected_frames'] == phase['received_frames'] == phase['valid_frames']
        assert phase['median_latency_ms'] >= 0
    assert results['phases']['IPC']['zero_copy_frames'] == 8 * subscribers
    assert 'after 1s' not in result.stdout
    assert 'Max latency after first' not in result.stdout
    assert not any('RSS' in label for label in rows)
    assert 'CPU time / wall time' not in rows
    assert len(rows['CPU time']) == 7
    measured_wall = sum(float(value.split()[0]) for value in rows['Wall time'])
    assert measured_wall <= elapsed - 10.0, 'Publisher initialization was counted as measurement'


def test_large_worker_reports_and_zero_warmup(tmp_path):
    """Results larger than a pipe buffer must drain while workers are still running."""
    json_output = tmp_path / 'large_results.json'
    result = subprocess.run([
        sys.executable, benchmark.__file__, '--frames', '2000', '--payload-size', '64',
        '--rate-hz', '2000', '--timeout', '12', '--warmup-frames', '0', '--warmup-pause', '0',
        '--json-output', str(json_output),
    ], capture_output=True, text=True, timeout=50)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'SHM_BENCHMARK_WARMUP_COMPLETE' not in result.stdout
    results = json.loads(json_output.read_text())
    for phase in results['phases'].values():
        assert phase['received_frames'] > 0
        assert phase['valid_frames'] == phase['received_frames']
    ipc = results['phases']['IPC']
    assert ipc['expected_frames'] == ipc['received_frames'] == ipc['zero_copy_frames'] == 2000


def test_native_ipc_defaults_use_matching_images():
    result = subprocess.run(benchmark.native_worker_command(ipc=True),
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
    data = json.loads(next(line for line in result.stdout.splitlines() if line.startswith('{')))
    assert len(data['subscribers']) == 1
    subscriber = data['subscribers'][0]
    assert subscriber['valid_frames'] == subscriber['zero_copy_frames'] == 120
