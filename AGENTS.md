# Agent guide

`radoxv/robotics` V library (compiler pin: `.v-version` and `tools/v-commit`).
Support default GC and `-gc none`. Runtime dependencies are restricted strictly
to the Phase-07 DAG declared in `v.mod` and enforced by `tools/check_imports.py`.

## Read only what the change needs

1. Start with the target module and nearby tests. When DRIFT is active, use
   `drift recall query` to locate the relevant seam. Do not bulk-read `docs/` or all contracts.
2. Public API -> `docs/api-design.md` and `docs/modules/<mod>.md`.
3. Manual memory (`-gc none`) or concurrency -> `docs/ownership-lifetime.md`.
4. Covered behaviour -> only the affected `.drift/contracts/<id>.toml` and the DRIFT skill.
5. V compiler or `vlib` bugs -> follow the [upstream V guide](https://github.com/radoxv/.github/blob/main/docs/upstream-v.md).

## Hard invariants

- Keep imports strictly acyclic and within the Phase-07 allow-list; run `make check-imports`.
- Never create a top-level submodule colliding with `vlib` (`io/`, `log/`, `net/`, `os/`, `sync/`,
  `time/`). Use `import base.context as bctx` for ecosystem contexts.
- Separate mechanism from policy: zero values and `.unset` enum discriminants must fail closed.
  Never partially mutate live state or caller `dst` buffers on rejection.
- Preserve safety and epistemic boundaries:
  - No physical actuation authority anywhere in `robotics` or `robotics.tasks`.
  - No silent transform extrapolation in `robotics.frames`; reject cycles and clock-domain mismatches.
  - Probabilistic perception results (`robotics.perception`) and estimates (`robotics.world`) are
    never merged into verified facts or granted physical authority.
  - Occupancy `.unknown` is strictly distinct from `.free` in `robotics.mapping`.
  - Replay (`robotics.replay`) produces zero physical side effects; dataset splits (`robotics.dataset`)
    enforce zero cross-group leakage and explicit missing-sample markers.
  - Offline simulation evaluation (`robotics.eval`) never certifies real-world safety.
  - `robotics.safety` is a fail-closed observation interface over independent supervisors and
    `security.policy`, never a safety-critical controller and never bypassable; `robotics.diagnostics`
    is read-only and never replaces safety supervision.
- Keep `unsafe` confined to documented `-gc none` teardown; make owning types' `destroy()`
  idempotent. Set `V_C_ERROR_BUG_REPORT_DISABLED=1` for all V checks.
- Never weaken checks or oracles. Preserve negative cases and failing seeds; report missing
  or blocked evidence. Never fabricate observations or reuse stale evidence.
- Never run `drift approve` on the owner's behalf. Never edit trust roots or workflows
  without explicit owner approval.
- Update `CHANGELOG.md` under `## [Unreleased]` (clean `## X.Y.Z` headers without dates on
  release) or apply the `skip-changelog` label. On green code PRs, consider a
  [Countergreen](https://github.com/rad-ox/countergreen) test-adequacy review before merge
  and an [Assertide](https://github.com/rad-ox/assertide) evidence-bound check on
  completion/release handoffs.

## Verify

- `make check-imports`, `make check-docs`, `make ext-probe`, `make fmt`, `make vet`,
  `make test`, `make lsan`, `make lint`, `make bridge-provenance`, `make drift-check`,
  `make drift-gate`; `make check` runs these together.
- Run `drift bridge check` and `drift sweep .drift/contracts --root . --json` for DRIFT integrity.
- Report exactly what passed, failed, or was not run.
