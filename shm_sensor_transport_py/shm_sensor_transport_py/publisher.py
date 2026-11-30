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

"""Sensor metadata adapters for the generic shared-memory publisher."""

from sensor_msgs.msg import CompressedImage, Image, PointCloud2
from shm_sensor_transport_interfaces.msg import ShmCompressedImage, ShmImage, ShmPointCloud2
from shm_transport_py import (resolve_metadata_topic, RingBufferOptions,
                              ShmPublisher as PayloadPublisher)

_METADATA_TYPES = {
    CompressedImage: ShmCompressedImage, Image: ShmImage, PointCloud2: ShmPointCloud2,
}


class ShmPublisher:
    """Publish Image, CompressedImage, or PointCloud2 using the core transport."""

    def __init__(self, node, topic, msg_type=None, slot_count=8, slot_size_bytes=0,
                 allow_resize=False, qos_profile=None, name_prefix='ros2_shm_sensor'):
        if msg_type is not None and msg_type not in _METADATA_TYPES:
            raise TypeError('unsupported sensor message type')
        self._node = node
        self._topic = topic
        self._msg_type = msg_type
        self._options = RingBufferOptions(slot_count=slot_count, slot_size_bytes=slot_size_bytes,
                                          allow_resize=allow_resize, name_prefix=name_prefix)
        self._qos = qos_profile
        self._transport = None
        self._last_metadata = None
        self._closed = False

    @property
    def metadata_topic(self):
        return resolve_metadata_topic(self._topic)

    @property
    def publisher(self):
        return self._transport.publisher if self._transport else None

    @property
    def shm_name(self):
        return self._transport.shm_name if self._transport else ''

    @property
    def slot_size(self):
        return self._transport.slot_size if self._transport else 0

    @property
    def last_metadata(self):
        return self._last_metadata

    def publish(self, msg):
        """Copy sensor data into SHM and publish its sensor-specific metadata."""
        if self._closed:
            raise RuntimeError('publisher is closed')
        msg_type = self._msg_type or type(msg)
        if msg_type not in _METADATA_TYPES or not isinstance(msg, msg_type):
            raise TypeError('sensor message does not match the publisher type')
        if self._transport is None:
            self._transport = PayloadPublisher(self._node, self._topic, _METADATA_TYPES[msg_type],
                                               options=self._options, qos_profile=self._qos)
            self._msg_type = msg_type
        meta = _METADATA_TYPES[msg_type]()
        meta.header = msg.header
        if msg_type is CompressedImage:
            meta.format = msg.format
        else:
            meta.height = msg.height
            meta.width = msg.width
            meta.is_bigendian = bool(msg.is_bigendian)
            if msg_type is Image:
                meta.encoding = msg.encoding
                meta.step = msg.step
            else:
                meta.fields = msg.fields
                meta.point_step = msg.point_step
                meta.row_step = msg.row_step
                meta.is_dense = msg.is_dense
        self._transport.publish(msg.data, meta)
        self._last_metadata = meta
        return True

    def close(self):
        """Stop publication and release this publisher's allocation."""
        self._closed = True
        if self._transport:
            self._transport.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
