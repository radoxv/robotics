# Module `robotics.ros` (V6 surface: `robotics.ros`)

Layer-3 module (`ros/`, error codes `221500..221599`). Provides a ROS 2 and
micro-ROS interoperability adapter (`NodeRef`, `TopicRef`, `RosPublisher`,
`RosSubscriber`, `MessageAdapterRef`, `ConversionReport`) over `wire.dds`,
enforcing OMG DDS RxO QoS compatibility, `codec.interop.AbiVersion` checking,
explicit message ownership, and explicit lossy-conversion disclosure.

## Honest Guarantee Boundaries

- `implements_native_rmw() == false`
- `silently_drops_conversion_loss() == false`
- Wraps `wire.dds.Participant` and explicit `MessageAdapterRef` vtables; does
  not rewrite a native C/C++ RMW middleware stack.

## Error Codes (`221500..221599`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `221501` | `.invalid_input` | Invalid `NodeConfig`, `TopicSpec`, or `MessageAdapterRef` |
| `err_uninitialized` | `221502` | `.invalid_input` | Zero-value or destroyed node, topic, pub, or sub |
| `err_invalid_input` | `221503` | `.invalid_input` | Invalid namespace, ROS topic name, or frame |
| `err_qos_incompatible` | `221504` | `.conflict` | DDS RxO QoS check failed (`wire.dds.is_rxo_compatible`) |
| `err_abi_incompatible` | `221505` | `.conflict` | `codec.interop.AbiVersion` mismatch |
| `err_lossy_conversion_denied` | `221506` | `.conflict` | Adapter reported information loss under `.reject_lossy_conversion` |
| `err_adapter_failed` | `221507` | `.unavailable` | Message encode/decode adapter callback failed |
| `err_closed` | `221508` | `.closed` | Node, publisher, or subscriber already closed |
| `err_limit_exceeded` | `221509` | `.limit_exceeded` | Payload or topic/endpoint limit exceeded |
| `err_canceled` | `221510` | `.canceled` | Context canceled |
| `err_deadline_exceeded` | `221511` | `.timeout` | Context deadline exceeded |

## Public API Summary

- Enums: `RosDistro` (`.unset`, `.humble`, `.iron`, `.jazzy`, `.kilted`, `.micro_ros_humble`, `.micro_ros_jazzy`), `LossPolicy` (`.unset`, `.reject_lossy_conversion`, `.allow_disclosed_loss`).
- Config: `NodeConfig` (`.validate() !`).
- Types: `ConversionReport`, `PublishReceipt`, `AdaptedMessage` (`new_decoded_message`), `MessageAdapterRef` (`.validate() !`), `NodeRef` (`new_node`, `create_topic`, `open_publisher`, `open_subscriber`, `check_abi`, `close`, `destroy`), `TopicRef`, `RosPublisher` (`is_valid`, `publish`, `close`, `destroy`), `RosSubscriber` (`is_valid`, `read_next`, `close`, `destroy`). Destroy child endpoints before `NodeRef`.
- Functions: `canonical_sensor_adapter() MessageAdapterRef` (`ROS3` wire format preserving full `clock.Timestamp` metadata — `offset_minutes`, `offset_kind`, `frac_digits`, and `source` — losslessly on `.wall_utc` and `.external_device` frames across the full `u64` clock ID range including forwarded replayed monotonic frames, while disclosing native monotonic domain remapping into `1<<62` / `(1<<63)|id` as `is_lossy: true`).
