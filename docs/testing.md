# Verification strategy — `radoxv/robotics`

`radoxv/robotics` combines native V unit/negative/boundary tests, deterministic
pinned-seed law/model tests with independent reference oracles, `-gc none`
ASan/LSan/UBSan verification, external-consumer compilation probes, static
analysis (`vlint`), and DRIFT contract verification.

## Local Pre-Flight (`make check`)

1. **`make check-imports`** (`python3 tools/check_imports.py`): enforces the
   strict Phase-07 external allow-list, module completeness across all 17
   modules, and zero internal import cycles.
2. **`make check-docs`** (`python3 tools/check_docs.py --check-snippets`):
   verifies version parity, DRIFT contract/case counts, all 17 module docs,
   internal Markdown links, and compiles the `README.md` Quick Start under
   `v -W -gc none -check`.
3. **`make ext-probe`**: compiles and executes an external `VMODULES` consumer
   importing `robotics` and all 16 submodules plus `examples/basic` under
   default GC, `-no-skip-unused` (catching transitive generic instantiations),
   and `-gc none` + ASan/LSan/UBSan (**0 leaks**).
4. **`make fmt`** and **`make vet`**: verifies canonical `v fmt` across
   production modules and `examples/` and zero `v vet` diagnostics across all
   non-excluded `.v` files (including native `*_test.v`) plus DRIFT bridge
   tests under `tools/drift/tests/*_test.v`.
5. **`make test`** (`python3 tools/test.py`): executes every native `*_test.v`
   suite and public example under default GC (excluding `tools/`).
6. **`make lsan`**: compiles and runs every native `*_test.v` binary and every
   `examples/*/main.v` directly under `-gc none -cc gcc` with
   `-fsanitize=address,leak,undefined` (**0 leaks, 0 UB**; excludes `tools/`).
7. **`make lint`**: runs `vlint check-config` and `vlint --fail-on-warn --check-suppressions`
   against `vlint.toml` (**0 diagnostics**).
8. **`make bridge-provenance`**, **`make drift-check`**, **`make drift-gate`**,
   `drift bridge check`, and `drift sweep .drift/contracts --root . --json`:
   verifies vendored `drift_v` SHA-256 provenance, contract schema validity,
   scope/code binding completeness, and contract mutant kills.

## Linux CI Parity (`make check-ci` / `make tsan`)

Shared CI enables ThreadSanitizer (`run_tsan: true` in `.github/workflows/ci.yml`),
which runs `make tsan` across `frames/frames_test.v`, `dataset/dataset_test.v`,
`replay/replay_test.v`, `world/world_test.v`, `ros/ros_test.v`, and
`diagnostics/diagnostics_test.v` under `-gc none -cc gcc -cflags '-O0 -fsanitize=thread'`
with `setarch "$(uname -m)" -R`.

`make check` intentionally leaves `tsan` out so local contributors without Linux
GCC TSan experience zero drift. For full Linux CI parity locally, run:

```sh
V_C_ERROR_BUG_REPORT_DISABLED=1 make check-ci
```

`make check-ci` is equivalent to `make check && make tsan`.

## Claim Boundaries

| Stage | Checks | Claim boundary |
| --- | --- | --- |
| Local / PR | `make check`, `make check-ci` (`make check && make tsan` on Linux), Windows cross-check / native CI | Fixed seeds and unit/law suites are not exhaustive; no hardware-in-the-loop or safety certification |
| DRIFT gate | `drift check`, bridge tests, contract mutants | `verified` / `killed` proves scoped contract conformance, not formal verification |
| Opt-in Countergreen | `make countergreen` with external `COUNTERGREEN_DIR` and `COUNTERGREEN_CONFIG` | Identifies missing test assertions; opt-in review aid, not a CI release blocker |
| Release | Protected CI, owner-approved DRIFT contracts, reproducible `make package`, SLSA attestation, Assertide closeout | Missing evidence blocks qualification; simulation passes never certify real-world safety |

