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

import re
import subprocess
import sys
import time

from shm_sensor_transport_test import benchmark_image_transport as benchmark


def test_three_warmup_messages_precede_measurement():
    start = time.monotonic()
    result = subprocess.run([
        sys.executable, benchmark.__file__, '--frames', '8', '--payload-size', '4096',
        '--rate-hz', '40', '--timeout', '15', '--warmup-frames', '3', '--warmup-pause', '0.25',
    ], capture_output=True, text=True, timeout=45)
    elapsed = time.monotonic() - start
    assert result.returncode == 0, result.stdout + result.stderr
    completed = [int(value) for value in re.findall(
        r'SHM_BENCHMARK_WARMUP_COMPLETE (\d+)', result.stdout)]
    started = [int(value) for value in re.findall(
        r'SHM_BENCHMARK_MEASUREMENT_START (\d+)', result.stdout)]
    assert len(completed) == len(started) == 2
    assert all(begin - warm >= 240_000_000 for warm, begin in zip(completed, started))
    rows = {}
    for line in result.stdout.splitlines():
        if line.startswith('| '):
            cells = [value.strip() for value in line.strip('|').split('|')]
            rows[cells[0]] = cells[1:]
    assert rows['Received frames'] == ['8', '8']
    assert rows['Valid frames'] == ['8 / 8', '8 / 8']
    assert 'after 1s' not in result.stdout
    assert 'Max latency after first' not in result.stdout
    measured_wall = sum(float(value.split('/')[-1].split()[0])
                        for value in rows['CPU time / wall time'])
    assert measured_wall <= elapsed - 3.0, 'Publisher initialization was counted as measurement'
