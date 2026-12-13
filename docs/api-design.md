# API Design Standard — `radoxv/robotics`

`radoxv/robotics` adheres strictly to **V6 Design Standard 0.2**:

## 1. Core Conventions

- **Native first & progressive dogfooding:** uses V `[]T`, `string`, `?T`, `!T`,
  `IError`, and lower-layer V6 primitives (`base.errors`, `base.context as bctx`,
  `geometry`, `geometry.spatial`, `kernels.units`, `kernels.stats`,
  `collections.spatial`, `codec`, `codec.schema`, `codec.interop`,
  `storage.journal`, `storage.pages`, `state`, `inspect`, `observe`, `security`,
  `security.capabilities`, `security.policy`, `security.primitives`,
  `security.privacy`, `ai`, `ai.eval`, `ai.multimodal`, `ai.skills`,
  `observations`, `observations.provenance`, `observations.quality`,
  `observations.uncertainty`, `simulation`, `simulation.robotics_sim`,
  `wire.dds`, `wire.timesync`, `iot.health`) rather than duplicating core types.
- **No `vlib` shadowing:** root `robotics.v` and the 16 submodules (`frames`,
  `scene`, `model`, `sensors`, `perception`, `fusion`, `mapping`,
  `localization`, `world`, `tasks`, `replay`, `dataset`, `eval`, `safety`,
  `ros`, `diagnostics`) avoid every `vlib` module name.
- **Canonical naming:** English `snake_case` functions/fields, `PascalCase`
  types, `new_<type>` / `open_*` constructors, idempotent `destroy()` for
  `-gc none` teardown, public `validate() !` on every `*Config`, `*Policy`,
  `*Spec`, `*Rule`, and `*Limits` struct, and diagnostic-free `is_valid() bool`.
- **No `pub: valid` or `pub: initialized` input fields:** validity is always
  verified through `validate() !` or `is_valid() bool`.
- **Fail-closed enums:** every policy, convention, mode, state, origin,
  severity, strategy, and status enum starts with `.unset` (`0`) so
  zero-initialized values fail closed.
- **`*_into` convention:** caller-supplied destinations use canonical parameter
  name `mut dst` in `(inputs..., mut dst, policy/limits...)` order and leave
  `dst` untouched on rejection.
- **Context alias:** `import base.context as bctx`; cancellable operations take
  `mut ctx bctx.Context` or `ctx &bctx.Context` as the first parameter after the
  receiver. Pure math, parsing, and validation functions omit context.
- **Callback vtables (`*Ref`):** provider vtables place `self voidptr` first;
  user callbacks place `user_data voidptr` last. Catalog-mandated domain
  references (`AssetRef`, `ModelRef`, `MapRef`, `EntityRef`, `NodeRef`,
  `TopicRef`, `EventRef`) carry explicit ownership and idempotent `destroy()`
  where heap-allocated.
- **Disjoint error code block (`220000..224999`):** every module owns an
  exclusive 100-code sub-block (`220000..221699` allocated for `0.1.0`),
  constructed via `base.errors.new_literal(code, category, '...')`. Control flow
  inspects numeric codes or `base.errors.category_of(err)`, never message text.

| Module | Allocated Range |
| --- | --- |
| `robotics` | `220000..220099` |
| `robotics.frames` | `220100..220199` |
| `robotics.scene` | `220200..220299` |
| `robotics.model` | `220300..220399` |
| `robotics.sensors` | `220400..220499` |
| `robotics.perception` | `220500..220599` |
| `robotics.fusion` | `220600..220699` |
| `robotics.mapping` | `220700..220799` |
| `robotics.localization` | `220800..220899` |
| `robotics.world` | `220900..220999` |
| `robotics.tasks` | `221000..221099` |
| `robotics.replay` | `221100..221199` |
| `robotics.dataset` | `221200..221299` |
| `robotics.eval` | `221300..221399` |
| `robotics.safety` | `221400..221499` |
| `robotics.ros` | `221500..221599` |
| `robotics.diagnostics` | `221600..221699` |

## 2. Public API Review Checklist

- [ ] Every `pub struct`, `pub enum`, `pub type`, and `pub fn` carries a concise docstring.
- [ ] Every `*Config`, `*Policy`, `*Spec`, `*Rule`, and `*Limits` exposes `validate() !` and rejects `.unset` / zero values.
- [ ] No input struct exposes `pub: valid` or `pub: initialized` bool fields.
- [ ] All `*_into` functions use `mut dst` and preserve `dst` untouched on error.
- [ ] Units, coordinate frames, clock domains, absence vs zero, and unknown vs free are explicit.
- [ ] Ownership, borrowing, invalidation, buffer caps, and concurrency are documented.
- [ ] Non-universal guarantees expose honest epistemic predicates on every module.
- [ ] Behavioural contracts live in `.drift/contracts/robotics-*.toml` and are approved exclusively by the owner.
