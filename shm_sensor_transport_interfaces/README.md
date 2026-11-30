# shm_sensor_transport_interfaces

`shm_sensor_transport_interfaces` defines the metadata messages used by the C++
and Python shared-memory transport implementations.

The messages do not carry full sensor payloads. They identify the shared-memory
snapshot through `shm_transport_interfaces/msg/ShmPayload payload`, followed by
the sensor layout needed to reconstruct the message. This interface package
depends on `shm_transport_interfaces`, `sensor_msgs`, and `std_msgs`.

## Messages

| Message | Used for |
| --- | --- |
| `ShmImage` | Metadata for `sensor_msgs/msg/Image` payloads. |
| `ShmCompressedImage` | Metadata for `sensor_msgs/msg/CompressedImage` payloads. |
| `ShmPointCloud2` | Metadata for `sensor_msgs/msg/PointCloud2` payloads. |
| `ShmTransportStatus` | Optional transport status reporting from publishers or relays. |

## Topic Convention

Metadata topics are hidden topics derived from the normal sensor topic:

```text
/camera/image_raw/_shm              ShmImage
/camera/image_raw/compressed/_shm   ShmCompressedImage
/points/_shm                        ShmPointCloud2
```


## Descriptor access

```cpp
const auto & descriptor = metadata.payload;
// descriptor.shm_name, slot_index, sequence, payload_offset, payload_size
```

```python
descriptor = metadata.payload
print(descriptor.shm_name, descriptor.payload_size)
```

Image metadata retains dimensions, encoding, step, and byte order; compressed
image metadata retains format; point-cloud metadata retains fields, dimensions,
strides, byte order, and density. The core publisher fills `payload` after storing
the data bytes. `ShmTransportStatus` contains sensor relay counters and allocation
diagnostics and does not carry a sensor snapshot.
