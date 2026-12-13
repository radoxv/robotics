# Release checklist — `radoxv/robotics`

1. Verify pinned compiler (`.v-version`, `tools/v-commit`), `vlint.toml`,
   dependencies (`v.mod`, `.github/workflows/ci.yml`), and DRIFT revision
   (`tools/drift/cli-version`, `tools/drift/revision`, `PROVENANCE.sha256`).
2. Confirm full local pre-flight (`V_C_ERROR_BUG_REPORT_DISABLED=1 make check`)
   and green CI on both Linux and Windows (`ci / ci-gate`).
3. Ensure owner review and `drift approve` seals are applied to all 17 DRIFT
   contracts in `.drift/contracts/` and `.drift/config.toml`; never self-approve.
4. Confirm honest guarantee boundaries: never claim hard real-time, functional
   safety, ISO 10218 certification, or real-world safety from simulation or
   offline evaluation results.
5. Harden repository controls via `tools/harden-github-repo.sh`, verify
   `CHANGELOG.md` has clean `## X.Y.Z` release notes (no date), and verify
   reproducible packaging (`make package` and both `SHA256SUMS` manifests).
6. Push the authorized annotated tag `vX.Y.Z` so `.github/workflows/release.yml`
   publishes the verified GitHub Release assets and SLSA provenance attestation.
7. Run an [Assertide](https://github.com/rad-ox/assertide) evidence-bound
   closeout over HEAD CI, DRIFT, tag proof, and `gh-attestation` receipts.

