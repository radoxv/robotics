# Module `robotics.model` (V6 surface: `robotics.model`)

Layer-2 module (`model/`, error codes `220300..220399`). Provides validated
robot kinematic trees (`RobotModel`, `Link`, `JointSpec`, `ModelRef`), a
depth- and byte-bounded DTD-rejecting URDF-subset parser, static frame export
to `robotics.frames.TransformTree`, and `JointState` validation.

## Honest Guarantee Boundaries

- `issues_joint_commands() == false`
- `executes_untrusted_model_scripts() == false`
- `JointSpec` describes kinematic structure and limits only; it never issues
  actuator commands.

## Error Codes (`220300..220399`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220301` | `.invalid_input` | Invalid `ParseLimits` or `ModelRef` |
| `err_uninitialized` | `220302` | `.invalid_input` | Zero-value or destroyed model |
| `err_invalid_input` | `220303` | `.invalid_input` | Invalid inertia, axis, joint limit, or name |
| `err_parse_failed` | `220304` | `.corrupt` | Malformed URDF-subset input or forbidden DTD/ENTITY |
| `err_digest_mismatch` | `220305` | `.corrupt` | Raw model bytes do not match `ModelRef.digest` |
| `err_cycle_detected` | `220306` | `.conflict` | Kinematic cycle or disconnected link graph |
| `err_duplicate_name` | `220307` | `.conflict` | Duplicate link or joint name |
| `err_not_found` | `220308` | `.not_found` | Unknown link or joint referenced |
| `err_limit_exceeded` | `220309` | `.limit_exceeded` | Exceeded byte, link, joint, or nesting limit |
| `err_joint_out_of_limits` | `220310` | `.invalid_input` | `JointState` violates joint position/velocity/effort limits |
| `err_unit_mismatch` | `220311` | `.conflict` | Unit mismatch in joint or model spec |

## Public API Summary

- Config: `ParseLimits` (`.validate() !`), `InertiaSpec` (`.validate() !`), `JointLimits` (`.validate() !`).
- Types: `ModelRef` (`new_model_ref`, `verify_bytes`, `clone`, `destroy`), `Link`, `JointSpec`, `RobotModel` (`new_robot_model`, `parse_urdf_subset`, `populate_static_frames`, `validate_joint_state`, `link_count`, `joint_count`, `find_link`, `find_joint`, `root_link`, `revision`, `ref_clone`, `destroy`).
