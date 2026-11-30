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


"""Validate sensor metadata and data between independent C++ and Python endpoints."""

import os
import subprocess
import time
import uuid

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
from shm_transport_py import make_metadata_qos
from shm_sensor_transport_py import ShmPublisher, ShmSubscriber
from shm_sensor_transport_py.loaders import (
    RosCompressedImageLoader, RosImageLoader, RosPointCloud2Loader)

CASES = [
    ('image', Image, RosImageLoader), ('compressed', CompressedImage, RosCompressedImageLoader),
    ('cloud', PointCloud2, RosPointCloud2Loader),
]


def sample(msg_type):
    message = msg_type()
    message.header.frame_id = 'shm_sensor_interop'
    message.header.stamp.sec = 123
    message.header.stamp.nanosec = 456
    message.data = [0, 127, 128, 255]
    if msg_type is CompressedImage:
        message.format = 'test/bytes'
    else:
        message.height = 1
        message.is_bigendian = 1 if msg_type is Image else True
        if msg_type is Image:
            message.width = 4
            message.encoding = 'mono8'
            message.step = 4
        else:
            message.width = 1
            message.point_step = 4
            message.row_step = 4
            message.is_dense = True
            message.fields = [PointField(name='value', datatype=PointField.UINT32, count=1)]
    return message


@pytest.fixture
def ros_node():
    context = Context()
    rclpy.init(context=context)
    node = Node('sensor_python_peer_' + uuid.uuid4().hex[:8], context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        yield node, executor
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


@pytest.mark.parametrize('kind,msg_type,loader', CASES)
def test_cpp_sensor_publisher_to_python(ros_node, kind, msg_type, loader):
    node, executor = ros_node
    topic = '/sensor_interop/sample_' + uuid.uuid4().hex
    peer = subprocess.Popen([os.environ['SENSOR_INTEROP_PEER'], kind, 'publisher', topic],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    received = []
    try:
        with ShmSubscriber(node=node, topic=topic, loader=loader(),
                           callback=lambda message, _: received.append(message),
                           qos_profile=make_metadata_qos(True, True)):
            deadline = time.monotonic() + 8
            while not received and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            assert received, 'No sensor message received from C++'
            assert received[0] == sample(msg_type)
    finally:
        output, _ = peer.communicate('QUIT\n', timeout=5)
        assert peer.returncode == 0, output


@pytest.mark.parametrize('kind,msg_type,loader', CASES)
def test_python_sensor_publisher_to_cpp(ros_node, kind, msg_type, loader):
    node, _ = ros_node
    topic = '/sensor_interop/sample_' + uuid.uuid4().hex
    with ShmPublisher(node, topic, msg_type,
                      qos_profile=make_metadata_qos(True, True)) as publisher:
        publisher.publish(sample(msg_type))
        result = subprocess.run([os.environ['SENSOR_INTEROP_PEER'], kind, 'subscriber', topic],
                                capture_output=True, text=True, timeout=12)
        assert result.returncode == 0, result.stdout + result.stderr
        assert 'OK' in result.stdout
