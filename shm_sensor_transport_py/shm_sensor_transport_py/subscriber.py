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

"""Sensor loaders applied to owned bytes from the generic SHM subscriber."""

import time

from shm_sensor_transport_interfaces.msg import ShmImage
from shm_transport_py import ShmSubscriber as PayloadSubscriber


class ShmSubscriber:
    """Decode valid payload snapshots using an application-selected sensor loader."""

    def __init__(self, *, node, topic, loader, callback, msg_type=None, qos_profile=None,
                 rate_limit_hz=0.0, callback_group=None):
        if not callable(callback):
            raise TypeError('callback must be callable')
        self._node = node
        self._loader = loader
        self._callback = callback
        self._rate_limit_hz = max(0.0, float(rate_limit_hz))
        self._last_callback_time = None
        self._msg_type = msg_type or getattr(loader, 'msg_type', None) or ShmImage
        self._transport = PayloadSubscriber(
            node, topic, self._receive, self._msg_type, qos_profile=qos_profile,
            callback_group=callback_group)

    @property
    def subscription(self):
        return self._transport.subscription

    @property
    def metadata_topic(self):
        return self._transport.metadata_topic

    def _receive(self, payload, meta):
        now = time.monotonic()
        if not self._rate_limit_allows_callback(now):
            return
        try:
            decoded = self._loader.from_bytes(payload, meta)
            self._callback(decoded, meta)
            self._last_callback_time = now
        except Exception as error:
            self._node.get_logger().error(f'Sensor SHM callback failed: {error}')

    def _rate_limit_allows_callback(self, now):
        return (self._rate_limit_hz <= 0.0 or self._last_callback_time is None or
                now - self._last_callback_time >= 1.0 / self._rate_limit_hz)

    def close(self):
        """Stop reception and release cached reader mappings."""
        self._transport.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
