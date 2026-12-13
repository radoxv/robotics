# Behaviour and assurance — `radoxv/robotics`

DRIFT schema 0.3 is the sole authoritative behaviour contract for
`radoxv/robotics`. Contracts live under `.drift/contracts/robotics-*.toml`
(17 contracts, one per module) using profile `.drift/profiles/robotics-api@1.toml`
(`robotics-api@1`).

- `README.md` and `docs/modules/*.md` explain, and never override, approved
  DRIFT contracts.
- Every contract declares explicit `scope.surface`, `scope.indirect = "none"`
  (root) or an explicit causal dependency array (never `"unknown"`), complete
  `bind.code` matching all module source files, concrete `then` assertions, and
  `writes = []` on error-atomic rejection cases.
- Error outcomes assert stable decimal error codes in the repository's disjoint
  range `220000..224999` (`220000..221699` allocated across the 17 modules) and
  semantic categories (`invalid_input`, `conflict`, `timeout`, `not_found`,
  `limit_exceeded`, `corrupt`, `closed`, `canceled`, `unavailable`, `unsupported`).
- Owner review and `drift approve` are strictly mandatory and never performed
  by automated agents.
- `verified` is scoped protocol evidence, not universal correctness; `killed`
  measures sensitivity to contract mutants, not full implementation mutation
  coverage.

