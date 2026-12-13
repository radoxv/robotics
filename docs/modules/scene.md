# Module `robotics.scene` (V6 surface: `robotics.scene`)

Layer-1 module (`scene/`, error codes `220200..220299`). Provides a versioned
digital-twin scene graph (`Scene`, `SceneSnapshot`), canonical path-sandboxed
`AssetRef`, bounded triangle `Mesh`, and `Material`.

## Honest Guarantee Boundaries

- `is_graphics_renderer() == false`
- `allows_unsandboxed_asset_paths() == false`
- Does not render pixels, compile shaders, or load arbitrary filesystem paths.

## Error Codes (`220200..220299`)

| Constant | Code | Category | Meaning |
| --- | --- | --- | --- |
| `err_invalid_config` | `220201` | `.invalid_input` | Invalid `SceneConfig` or `AssetSandboxPolicy` |
| `err_uninitialized` | `220202` | `.invalid_input` | Zero-value or destroyed handle |
| `err_invalid_input` | `220203` | `.invalid_input` | Invalid mesh, material, or node parameters |
| `err_sandbox_violation` | `220204` | `.conflict` | Path traversal, NUL byte, or escape outside `allowed_root` |
| `err_digest_mismatch` | `220205` | `.corrupt` | Asset bytes fail SHA-256 digest verification |
| `err_not_found` | `220206` | `.not_found` | Referenced parent node, mesh, material, or asset missing |
| `err_cycle_detected` | `220207` | `.conflict` | Node reparenting would create a cycle |
| `err_unit_mismatch` | `220208` | `.conflict` | Mesh or transform unit mismatches scene unit |
| `err_limit_exceeded` | `220209` | `.limit_exceeded` | Exceeded node, mesh, vertex, triangle, or byte cap |
| `err_duplicate_id` | `220210` | `.conflict` | Duplicate asset, material, or mesh identifier |

## Public API Summary

- Enums: `AssetFormat` (`.unset`, `.usd_usda`, `.usd_usdc`, `.gltf_json`, `.obj_ascii`, `.stl_binary`), `MaterialKind` (`.unset`, `.matte`, `.metallic_roughness`, `.glass`, `.emissive`).
- Policy & config: `AssetSandboxPolicy` (`.validate() !`), `SceneConfig` (`.validate() !`).
- Types: `AssetRef` (`new_asset_ref`, `verify_bytes`, `clone`, `destroy`), `Material` (`new_material`, `clone`, `destroy`), `Mesh` (`new_mesh`, `vertex_count`, `triangle_count`, `bounds`, `digest`, `clone`, `destroy`), `SceneNode` (`clone`, `destroy`), `SceneSnapshot` (`revision`, `digest`, `node_count`, `node_at`, `find_node`, `destroy`), `Scene` (`new_scene`, `register_asset`, `register_material`, `register_mesh`, `upsert_node`, `remove_node`, `revision`, `snapshot`, `destroy`).
