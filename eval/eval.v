// Module eval implements the V6 `robotics.eval` surface: offline Physical AI
// evaluation (ScenarioSet, Metric, EvaluationReport, run_evaluation) with
// physical unit checking, statistical uncertainty intervals, baseline
// regression verdicts, and mandatory sim-to-real non-safety boundaries.
// Layer 4: imports robotics, robotics.dataset.
module eval

import ai.eval as aieval
import base.context as bctx
import base.errors
import inspect
import kernels.stats
import kernels.units
import math
import observations.uncertainty
import robotics
import robotics.dataset
import simulation.robotics_sim

// Disjoint stable error codes for module robotics.eval (221300..221399).
pub const err_invalid_config = 221301
pub const err_uninitialized = 221302
pub const err_invalid_input = 221303
pub const err_unit_mismatch = 221304
pub const err_duplicate_id = 221305
pub const err_safety_claim_forbidden = 221306
pub const err_limit_exceeded = 221307
pub const err_runner_failed = 221308
pub const err_canceled = 221309
pub const err_deadline_exceeded = 221310
pub const err_not_implemented = 221399

// certifies_real_world_safety reports whether offline evaluation certifies real-world safety (always false).
pub fn certifies_real_world_safety() bool {
	return false
}

// treats_sim_pass_as_field_safe reports whether passing simulated metrics implies field safety (always false).
pub fn treats_sim_pass_as_field_safe() bool {
	return false
}

// PhysicalMetricKind identifies physical robotics evaluation metrics (strictly distinct from LLM token metrics).
// Zero value .unset fails closed.
pub enum PhysicalMetricKind {
	unset
	position_rmse
	orientation_error_rad
	path_completion_ratio
	collision_count
	energy_joules
	control_latency_ms
}

// MetricDirection selects whether smaller or larger physical values indicate better performance.
// Zero value .unset fails closed.
pub enum MetricDirection {
	unset
	lower_is_better
	higher_is_better
}

// Metric defines one dimension- and scale-checked physical metric with threshold, baseline, and max allowed regression.
// Borrowed input descriptor (0-heap when constructed from string literals). Zero value fails validate().
pub struct Metric {
pub:
	name               string
	kind               PhysicalMetricKind
	unit               units.Unit
	direction          MetricDirection
	pass_threshold     f64
	baseline_value     f64
	max_regression_abs f64
}

// validate checks non-empty name, non-unset kind/direction, finite thresholds, and exact physical dimension/scale compatibility.
pub fn (m Metric) validate() ! {
	if m.name == '' || m.kind == .unset || m.direction == .unset || !m.unit.is_valid()
		|| !math.is_finite(m.pass_threshold) || !math.is_finite(m.baseline_value)
		|| !math.is_finite(m.max_regression_abs) || m.max_regression_abs < 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid physical metric')
	}
	expected_unit := match m.kind {
		.position_rmse { units.unit_meter() }
		.energy_joules { units.unit_joule() }
		.control_latency_ms { units.unit_millisecond() }
		.orientation_error_rad, .path_completion_ratio, .collision_count {
			units.unit_scalar()
		}
		.unset { units.Unit{} }
	}
	if m.unit.is_affine() || !m.unit.dimension().equals(expected_unit.dimension())
		|| math.abs(m.unit.scale() - expected_unit.scale()) > 1e-12 {
		return errors.new_literal(err_unit_mismatch, .conflict, 'metric unit dimension, scale, or offset does not match PhysicalMetricKind')
	}
}

// ScenarioEntrySpec supplies borrowed fields for one offline evaluation scenario with explicit SimToRealGap.
pub struct ScenarioEntrySpec {
pub:
	scenario_id     string
	episode_id      string
	seed            u64
	sim_to_real_gap robotics_sim.SimToRealGap
	safety_boundary robotics_sim.SafetyBoundary
}

// validate enforces non-empty scenario_id, valid SimToRealGap, and SafetyBoundary.no_safety_claim.
pub fn (s ScenarioEntrySpec) validate() ! {
	if s.scenario_id == '' {
		return errors.new_literal(err_invalid_config, .invalid_input, 'scenario_id must be non-empty')
	}
	if s.safety_boundary != .no_safety_claim {
		return errors.new_literal(err_safety_claim_forbidden, .conflict, 'evaluation scenario must declare SafetyBoundary.no_safety_claim')
	}
	s.sim_to_real_gap.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid sim_to_real_gap')
	}
}

struct ScenarioEntryState {
	id_val         string
	ep_id_val      string
	seed_val       u64
	contact_kind   robotics_sim.ContactModelKind
	actuation_kind robotics_sim.ActuationModelKind
	noise_kind     robotics_sim.SensorNoiseKind
	max_dt_s       f64
	unmodeled_val  string
	boundary_val   robotics_sim.SafetyBoundary
}

// ScenarioEntry is an owned evaluation scenario descriptor storing owned copies of gap metadata.
// Call destroy() idempotently under -gc none.
pub struct ScenarioEntry {
mut:
	state &ScenarioEntryState = unsafe { nil }
}

// scenario_id returns a borrowed view of e's scenario identifier.
pub fn (e &ScenarioEntry) scenario_id() string {
	if e.state == unsafe { nil } {
		return ''
	}
	return e.state.id_val
}

// episode_id returns a borrowed view of e's linked dataset episode identifier.
pub fn (e &ScenarioEntry) episode_id() string {
	if e.state == unsafe { nil } {
		return ''
	}
	return e.state.ep_id_val
}

// seed returns e's deterministic RNG seed.
pub fn (e &ScenarioEntry) seed() u64 {
	if e.state == unsafe { nil } {
		return 0
	}
	return e.state.seed_val
}

// sim_to_real_gap returns a borrowed SimToRealGap view valid while e lives.
pub fn (e &ScenarioEntry) sim_to_real_gap() robotics_sim.SimToRealGap {
	if e.state == unsafe { nil } {
		return robotics_sim.SimToRealGap{}
	}
	return robotics_sim.SimToRealGap{
		contact_model:           e.state.contact_kind
		actuation_model:         e.state.actuation_kind
		sensor_noise_model:      e.state.noise_kind
		max_dt_s:                e.state.max_dt_s
		known_unmodeled_effects: e.state.unmodeled_val
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut e ScenarioEntry) destroy() {
	if e.state == unsafe { nil } {
		return
	}
	mut st := e.state
	e.state = unsafe { nil }
	if st.id_val != '' {
		unsafe { st.id_val.free() }
	}
	if st.ep_id_val != '' {
		unsafe { st.ep_id_val.free() }
	}
	if st.unmodeled_val != '' {
		unsafe { st.unmodeled_val.free() }
	}
	unsafe { free(st) }
}

struct ScenarioSetState {
	set_id_val string
	ver_val    string
	digest_val inspect.Digest
mut:
	entries []ScenarioEntry
	tags    []string
}

// ScenarioSet is an owned, versioned, SHA-256 digested suite of evaluation scenarios.
// Single owner; call destroy() idempotently under -gc none.
pub struct ScenarioSet {
mut:
	state &ScenarioSetState = unsafe { nil }
}

fn append_u64_le(mut buf []u8, v u64) {
	for i := 0; i < 8; i++ {
		buf << u8((v >> (u64(i) * 8)) & u64(0xff))
	}
}

fn append_str_lp(mut buf []u8, s string) {
	append_u64_le(mut buf, u64(s.len))
	for i := 0; i < s.len; i++ {
		buf << s[i]
	}
}

fn compute_scenario_set_digest(set_id string, version string, entries []ScenarioEntrySpec) inspect.Digest {
	mut cap_bytes := 32 + set_id.len + version.len + entries.len * 96
	for e in entries {
		cap_bytes += e.scenario_id.len + e.episode_id.len + e.sim_to_real_gap.known_unmodeled_effects.len
	}
	mut buf := []u8{cap: cap_bytes}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	append_str_lp(mut buf, set_id)
	append_str_lp(mut buf, version)
	append_u64_le(mut buf, u64(entries.len))
	for e in entries {
		append_str_lp(mut buf, e.scenario_id)
		append_str_lp(mut buf, e.episode_id)
		append_u64_le(mut buf, e.seed)
		buf << u8(e.sim_to_real_gap.contact_model)
		buf << u8(e.sim_to_real_gap.actuation_model)
		buf << u8(e.sim_to_real_gap.sensor_noise_model)
		append_u64_le(mut buf, math.f64_bits(e.sim_to_real_gap.max_dt_s))
		append_str_lp(mut buf, e.sim_to_real_gap.known_unmodeled_effects)
		buf << u8(e.safety_boundary)
	}
	return inspect.sha256_bytes(buf)
}

fn clone_scenario_entry(e ScenarioEntrySpec) ScenarioEntry {
	return ScenarioEntry{
		state: &ScenarioEntryState{
			id_val:         e.scenario_id.clone()
			ep_id_val:      if e.episode_id != '' { e.episode_id.clone() } else { '' }
			seed_val:       e.seed
			contact_kind:   e.sim_to_real_gap.contact_model
			actuation_kind: e.sim_to_real_gap.actuation_model
			noise_kind:     e.sim_to_real_gap.sensor_noise_model
			max_dt_s:       e.sim_to_real_gap.max_dt_s
			unmodeled_val:  if e.sim_to_real_gap.known_unmodeled_effects != '' {
				e.sim_to_real_gap.known_unmodeled_effects.clone()
			} else {
				''
			}
			boundary_val:   e.safety_boundary
		}
	}
}

// new_scenario_set validates entries (rejecting duplicates and missing no_safety_claim) and seals digest.
pub fn new_scenario_set(set_id string, version string, entries []ScenarioEntrySpec, coverage_tags []string, max_scenarios int) !ScenarioSet {
	if set_id == '' || version == '' || max_scenarios <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid scenario set config')
	}
	if entries.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'scenario set must contain at least one scenario')
	}
	if entries.len > max_scenarios {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'scenario count exceeds max_scenarios')
	}
	for i := 0; i < entries.len; i++ {
		entries[i].validate()!
		for j := 0; j < i; j++ {
			if entries[i].scenario_id == entries[j].scenario_id {
				return errors.new_literal(err_duplicate_id, .conflict, 'duplicate scenario_id in scenario set')
			}
		}
	}
	mut owned_entries := []ScenarioEntry{cap: entries.len}
	unsafe { owned_entries.flags.set(.noslices) }
	mut owned_tags := []string{cap: coverage_tags.len}
	unsafe { owned_tags.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < owned_entries.len; i++ {
				owned_entries[i].destroy()
			}
			unsafe {
				owned_entries.free()
				owned_tags.free()
			}
		}
	}
	for e in entries {
		owned_entries << clone_scenario_entry(e)
	}
	for t in coverage_tags {
		if t != '' {
			owned_tags << t.clone()
		}
	}
	dig := compute_scenario_set_digest(set_id, version, entries)
	ok = true
	return ScenarioSet{
		state: &ScenarioSetState{
			set_id_val: set_id.clone()
			ver_val:    version.clone()
			digest_val: dig
			entries:    owned_entries
			tags:       owned_tags
		}
	}
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &ScenarioSet) is_valid() bool {
	return s.state != unsafe { nil }
}

// set_id returns a borrowed view of s's suite identifier.
pub fn (s &ScenarioSet) set_id() string {
	if s.state == unsafe { nil } {
		return ''
	}
	return s.state.set_id_val
}

// version returns a borrowed view of s's suite version.
pub fn (s &ScenarioSet) version() string {
	if s.state == unsafe { nil } {
		return ''
	}
	return s.state.ver_val
}

// len returns the number of scenarios in s.
pub fn (s &ScenarioSet) len() int {
	if s.state == unsafe { nil } {
		return 0
	}
	return s.state.entries.len
}

// digest returns s's SHA-256 Digest.
pub fn (s &ScenarioSet) digest() inspect.Digest {
	if s.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return s.state.digest_val
}

// destroy releases all entries, tags, and strings idempotently under -gc none.
pub fn (mut s ScenarioSet) destroy() {
	if s.state == unsafe { nil } {
		return
	}
	mut st := s.state
	s.state = unsafe { nil }
	for i := 0; i < st.entries.len; i++ {
		st.entries[i].destroy()
	}
	unsafe {
		st.entries.free()
		st.tags.free()
	}
	if st.set_id_val != '' {
		unsafe { st.set_id_val.free() }
	}
	if st.ver_val != '' {
		unsafe { st.ver_val.free() }
	}
	unsafe { free(st) }
}

struct ScenarioOutcomeState {
	id_val          string
	succeeded_val   bool
	fail_reason_val string
	has_receipt_v   bool
	receipt_digest  inspect.Digest
mut:
	has_values    []bool
	metric_values []f64
}

// ScenarioOutcome is an owned single-scenario execution result returned by EvalRunnerRef.
// Missing metric observations (e.g. on scenario failure) set has_values[i] = false (absence != zero).
// Call destroy() idempotently under -gc none.
pub struct ScenarioOutcome {
mut:
	state &ScenarioOutcomeState = unsafe { nil }
}

// new_scenario_outcome constructs an owned ScenarioOutcome for EvalRunnerRef implementations.
// has_values and metric_values must share identical length; every entry with has_values[i] == true must be finite.
pub fn new_scenario_outcome(scenario_id string, succeeded bool, failure_reason string, has_values []bool, metric_values []f64, has_sim_receipt bool, sim_receipt_digest inspect.Digest) !ScenarioOutcome {
	if scenario_id == '' || has_values.len != metric_values.len
		|| (!succeeded && failure_reason == '')
		|| (has_sim_receipt && !sim_receipt_digest.is_valid()) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid scenario outcome inputs')
	}
	for i := 0; i < has_values.len; i++ {
		if has_values[i] && !math.is_finite(metric_values[i]) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite metric value in scenario outcome')
		}
	}
	mut hv := []bool{len: has_values.len, cap: has_values.len}
	unsafe { hv.flags.set(.noslices) }
	mut mv := []f64{len: metric_values.len, cap: metric_values.len}
	unsafe { mv.flags.set(.noslices) }
	for i := 0; i < has_values.len; i++ {
		hv[i] = has_values[i]
		mv[i] = metric_values[i]
	}
	return ScenarioOutcome{
		state: &ScenarioOutcomeState{
			id_val:          scenario_id.clone()
			succeeded_val:   succeeded
			fail_reason_val: if failure_reason != '' { failure_reason.clone() } else { '' }
			has_receipt_v:   has_sim_receipt
			receipt_digest:  sim_receipt_digest
			has_values:      hv
			metric_values:   mv
		}
	}
}

// destroy releases owned metric arrays and strings idempotently under -gc none.
pub fn (mut o ScenarioOutcome) destroy() {
	if o.state == unsafe { nil } {
		return
	}
	mut st := o.state
	o.state = unsafe { nil }
	unsafe {
		st.has_values.free()
		st.metric_values.free()
	}
	if st.id_val != '' {
		unsafe { st.id_val.free() }
	}
	if st.fail_reason_val != '' {
		unsafe { st.fail_reason_val.free() }
	}
	unsafe { free(st) }
}

// EvalRunScenarioFn executes one ScenarioEntry against metrics and returns an owned ScenarioOutcome.
pub type EvalRunScenarioFn = fn (self voidptr, ctx &bctx.Context, entry &ScenarioEntry, metrics []Metric) !ScenarioOutcome

// EvalRunnerRef is a borrowed external offline evaluation runner vtable.
pub struct EvalRunnerRef {
pub:
	self   voidptr
	run_fn EvalRunScenarioFn = unsafe { nil }
}

// validate rejects nil run_fn fail-closed.
pub fn (r EvalRunnerRef) validate() ! {
	if r.run_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'eval runner run_fn is nil')
	}
}

// MetricSummary aggregates one physical metric across present scenario observations.
// For sample_count == 0, mean/min/max/std_dev/confidence_interval are none and verdict is .inconclusive_sample_size.
// For sample_count == 1, std_dev and confidence_interval are none and verdict is .inconclusive_sample_size.
// Call destroy() idempotently under -gc none.
pub struct MetricSummary {
mut:
	name_val    string
	unit_val    units.Unit
	sample_cnt  int
	has_mean_v  bool
	mean_val    f64
	has_std_v   bool
	std_val     f64
	min_val     f64
	max_val     f64
	has_ci_v    bool
	ci_val      uncertainty.Interval
	delta_val   f64
	passed_val  bool
	verdict_val aieval.RegressionVerdict
	initialized bool
}

// name returns a borrowed view of ms's metric name.
pub fn (ms &MetricSummary) name() string {
	return ms.name_val
}

// unit returns ms's physical Unit.
pub fn (ms &MetricSummary) unit() units.Unit {
	return ms.unit_val
}

// sample_count returns the number of present scenario samples aggregated into ms.
pub fn (ms &MetricSummary) sample_count() int {
	return ms.sample_cnt
}

// mean returns the sample mean, or none when sample_count == 0.
pub fn (ms &MetricSummary) mean() ?f64 {
	if !ms.initialized || !ms.has_mean_v {
		return none
	}
	return ms.mean_val
}

// min returns the minimum observed sample value, or none when sample_count == 0.
pub fn (ms &MetricSummary) min() ?f64 {
	if !ms.initialized || !ms.has_mean_v {
		return none
	}
	return ms.min_val
}

// max returns the maximum observed sample value, or none when sample_count == 0.
pub fn (ms &MetricSummary) max() ?f64 {
	if !ms.initialized || !ms.has_mean_v {
		return none
	}
	return ms.max_val
}

// std_dev returns the unbiased sample standard deviation (ddof=1), or none when sample_count < 2.
pub fn (ms &MetricSummary) std_dev() ?f64 {
	if !ms.initialized || !ms.has_std_v {
		return none
	}
	return ms.std_val
}

// confidence_interval returns the 95% normal-approx confidence interval around mean, or none when sample_count < 2.
pub fn (ms &MetricSummary) confidence_interval() ?uncertainty.Interval {
	if !ms.initialized || !ms.has_ci_v {
		return none
	}
	return ms.ci_val
}

// baseline_delta returns mean - baseline_value, or none when sample_count == 0.
pub fn (ms &MetricSummary) baseline_delta() ?f64 {
	if !ms.initialized || !ms.has_mean_v {
		return none
	}
	return ms.delta_val
}

// passed_threshold reports whether ms satisfied pass_threshold in MetricDirection.
pub fn (ms &MetricSummary) passed_threshold() bool {
	return ms.passed_val
}

// verdict returns ms's ai.eval.RegressionVerdict.
pub fn (ms &MetricSummary) verdict() aieval.RegressionVerdict {
	return ms.verdict_val
}

// clone returns an independent owned copy of ms.
pub fn (ms &MetricSummary) clone() MetricSummary {
	if !ms.initialized {
		return MetricSummary{}
	}
	return MetricSummary{
		name_val:    ms.name_val.clone()
		unit_val:    ms.unit_val
		sample_cnt:  ms.sample_cnt
		has_mean_v:  ms.has_mean_v
		mean_val:    ms.mean_val
		has_std_v:   ms.has_std_v
		std_val:     ms.std_val
		min_val:     ms.min_val
		max_val:     ms.max_val
		has_ci_v:    ms.has_ci_v
		ci_val:      ms.ci_val
		delta_val:   ms.delta_val
		passed_val:  ms.passed_val
		verdict_val: ms.verdict_val
		initialized: true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut ms MetricSummary) destroy() {
	if !ms.initialized {
		return
	}
	ms.initialized = false
	if ms.name_val != '' {
		unsafe { ms.name_val.free() }
	}
	ms = MetricSummary{}
}

struct EvaluationReportState {
	model_id_val   string
	model_ver_val  string
	model_digest_v inspect.Digest
	set_id_val     string
	set_digest_v   inspect.Digest
	total_cnt      int
	passed_cnt     int
	failed_cnt     int
	verdict_val    aieval.RegressionVerdict
mut:
	summaries []MetricSummary
	failures  []string
}

// EvaluationReport summarizes offline physical evaluation results, explicit failures, and non-safety disclaimers.
// Single owner; call destroy() idempotently under -gc none.
pub struct EvaluationReport {
mut:
	state &EvaluationReportState = unsafe { nil }
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &EvaluationReport) is_valid() bool {
	return r.state != unsafe { nil }
}

// model_id returns a borrowed view of the evaluated model identifier.
pub fn (r &EvaluationReport) model_id() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.model_id_val
}

// model_version returns a borrowed view of the evaluated model version.
pub fn (r &EvaluationReport) model_version() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.model_ver_val
}

// model_digest returns the SHA-256 Digest of the evaluated model.
pub fn (r &EvaluationReport) model_digest() inspect.Digest {
	if r.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return r.state.model_digest_v
}

// scenario_set_id returns a borrowed view of the evaluated ScenarioSet identifier.
pub fn (r &EvaluationReport) scenario_set_id() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.set_id_val
}

// scenario_set_digest returns the SHA-256 Digest of the evaluated ScenarioSet.
pub fn (r &EvaluationReport) scenario_set_digest() inspect.Digest {
	if r.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return r.state.set_digest_v
}

// total_scenarios returns total scenarios executed.
pub fn (r &EvaluationReport) total_scenarios() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.total_cnt
}

// passed_scenarios returns scenarios that completed without failure.
pub fn (r &EvaluationReport) passed_scenarios() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.passed_cnt
}

// failed_scenarios returns scenarios that failed (never hidden inside averages).
pub fn (r &EvaluationReport) failed_scenarios() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.failed_cnt
}

// is_sim_only_disclaimer reports whether results carry a mandatory simulation-only disclaimer (always true when valid).
pub fn (r &EvaluationReport) is_sim_only_disclaimer() bool {
	return r.state != unsafe { nil }
}

// is_safety_certified reports whether this evaluation certifies real-world safety (always false).
pub fn (r &EvaluationReport) is_safety_certified() bool {
	return false
}

// overall_verdict returns the aggregate ai.eval.RegressionVerdict.
pub fn (r &EvaluationReport) overall_verdict() aieval.RegressionVerdict {
	if r.state == unsafe { nil } {
		return .unset
	}
	return r.state.verdict_val
}

// summary_count returns the count of MetricSummary entries.
pub fn (r &EvaluationReport) summary_count() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.summaries.len
}

// summary_at returns an independent owned clone of the MetricSummary at index (avoids !&R heap-promotion).
pub fn (r &EvaluationReport) summary_at(index int) !MetricSummary {
	if r.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized evaluation report')
	}
	if index < 0 || index >= r.state.summaries.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'summary index out of bounds')
	}
	return r.state.summaries[index].clone()
}

// failure_count returns the count of recorded failure messages.
pub fn (r &EvaluationReport) failure_count() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.failures.len
}

// failure_at returns a borrowed view of the failure message at index, or none if out of bounds.
pub fn (r &EvaluationReport) failure_at(index int) ?string {
	if r.state == unsafe { nil } || index < 0 || index >= r.state.failures.len {
		return none
	}
	return r.state.failures[index]
}

// destroy releases owned summaries, failures, and strings idempotently under -gc none.
pub fn (mut r EvaluationReport) destroy() {
	if r.state == unsafe { nil } {
		return
	}
	mut st := r.state
	r.state = unsafe { nil }
	for i := 0; i < st.summaries.len; i++ {
		st.summaries[i].destroy()
	}
	unsafe {
		st.summaries.free()
		st.failures.free()
	}
	if st.model_id_val != '' {
		unsafe { st.model_id_val.free() }
	}
	if st.model_ver_val != '' {
		unsafe { st.model_ver_val.free() }
	}
	if st.set_id_val != '' {
		unsafe { st.set_id_val.free() }
	}
	unsafe { free(st) }
}

fn check_eval_ctx(ctx &bctx.Context) ! {
	if ctx == unsafe { nil } || !ctx.is_initialized() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid evaluation context')
	}
	ctx.check() or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == bctx.err_canceled {
			return errors.new_literal(err_canceled, .canceled, 'evaluation canceled')
		}
		if code == bctx.err_deadline_exceeded {
			return errors.new_literal(err_deadline_exceeded, .timeout, 'evaluation deadline exceeded')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'evaluation context check failed')
	}
}

fn format_scenario_failure(sid string, reason string) string {
	return '${sid}: ${reason}'
}

fn build_metric_summary(m Metric, mom stats.Moments) !(MetricSummary, bool, bool) {
	n := int(mom.count())
	if n == 0 {
		return MetricSummary{
			name_val:    m.name.clone()
			unit_val:    m.unit
			sample_cnt:  0
			has_mean_v:  false
			has_std_v:   false
			has_ci_v:    false
			passed_val:  false
			verdict_val: .inconclusive_sample_size
			initialized: true
		}, false, true
	}
	mean := mom.mean() or {
		errors.destroy_error(err)
		0.0
	}
	mn := mom.min() or {
		errors.destroy_error(err)
		0.0
	}
	mx := mom.max() or {
		errors.destroy_error(err)
		0.0
	}
	delta := mean - m.baseline_value
	passed_thresh := if m.direction == .lower_is_better {
		mean <= m.pass_threshold
	} else {
		mean >= m.pass_threshold
	}
	regressed := if m.direction == .lower_is_better {
		delta > m.max_regression_abs
	} else {
		-delta > m.max_regression_abs
	}
	if n == 1 {
		return MetricSummary{
			name_val:    m.name.clone()
			unit_val:    m.unit
			sample_cnt:  1
			has_mean_v:  true
			mean_val:    mean
			has_std_v:   false
			min_val:     mn
			max_val:     mx
			has_ci_v:    false
			delta_val:   delta
			passed_val:  passed_thresh
			verdict_val: .inconclusive_sample_size
			initialized: true
		}, false, true
	}
	sd := mom.std_dev(1) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to compute metric std_dev')
	}
	half_w := 1.96 * sd / math.sqrt(f64(n))
	ci := uncertainty.from_center_half_width(mean, half_w) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'failed to compute confidence interval')
	}
	verdict := if regressed || !passed_thresh {
		aieval.RegressionVerdict.regressed
	} else {
		aieval.RegressionVerdict.passed
	}
	return MetricSummary{
		name_val:    m.name.clone()
		unit_val:    m.unit
		sample_cnt:  n
		has_mean_v:  true
		mean_val:    mean
		has_std_v:   true
		std_val:     sd
		min_val:     mn
		max_val:     mx
		has_ci_v:    true
		ci_val:      ci
		delta_val:   delta
		passed_val:  passed_thresh
		verdict_val: verdict
		initialized: true
	}, verdict == .regressed, false
}

fn check_episode_in_split(split &dataset.SplitSummary, ac int, ep_id string, required_split aieval.DatasetSplit) !bool {
	for k := 0; k < ac; k++ {
		mut a := split.assignment_at(k) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to read split assignment')
		}
		if a.episode_id() == ep_id {
			matched := a.split() == required_split
			a.destroy()
			return matched
		}
		a.destroy()
	}
	return false
}

// run_evaluation executes scenarios via runner, aggregates dimension-checked physical metrics, and returns EvaluationReport.
pub fn run_evaluation(ctx &bctx.Context, model_id string, model_version string, model_digest inspect.Digest, scenarios &ScenarioSet, metrics []Metric, runner EvalRunnerRef) !EvaluationReport {
	_ = robotics.version
	runner.validate()!
	check_eval_ctx(ctx)!
	if model_id == '' || model_version == '' || !model_digest.is_valid()
		|| scenarios == unsafe { nil } || !scenarios.is_valid() || metrics.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid run_evaluation inputs')
	}
	for i := 0; i < metrics.len; i++ {
		metrics[i].validate()!
		for j := 0; j < i; j++ {
			if metrics[i].name == metrics[j].name {
				return errors.new_literal(err_duplicate_id, .conflict, 'duplicate metric name')
			}
		}
	}
	mut moments := []stats.Moments{cap: metrics.len}
	unsafe { moments.flags.set(.noslices) }
	defer {
		unsafe { moments.free() }
	}
	for _ in 0 .. metrics.len {
		moments << stats.new_moments(.reject) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to initialize moments')
		}
	}
	mut failures := []string{cap: scenarios.len()}
	unsafe { failures.flags.set(.noslices) }
	mut summaries := []MetricSummary{cap: metrics.len}
	unsafe { summaries.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < summaries.len; i++ {
				summaries[i].destroy()
			}
			unsafe {
				summaries.free()
				failures.free()
			}
		}
	}
	mut passed_cnt := 0
	mut failed_cnt := 0
	n_entries := scenarios.state.entries.len
	for i := 0; i < n_entries; i++ {
		check_eval_ctx(ctx)!
		entry := &scenarios.state.entries[i]
		mut outcome := runner.run_fn(runner.self, ctx, entry, metrics) or {
			errors.destroy_error(err)
			return errors.new_literal(err_runner_failed, .unavailable, 'eval runner failed')
		}
		if outcome.state == unsafe { nil } || outcome.state.id_val != entry.scenario_id()
			|| outcome.state.has_values.len != metrics.len {
			outcome.destroy()
			return errors.new_literal(err_invalid_input, .invalid_input, 'scenario outcome id or metric length mismatch')
		}
		if outcome.state.succeeded_val {
			passed_cnt++
		} else {
			failed_cnt++
			failures << format_scenario_failure(entry.scenario_id(), outcome.state.fail_reason_val)
		}
		for j := 0; j < metrics.len; j++ {
			if outcome.state.has_values[j] {
				val := outcome.state.metric_values[j]
				if !math.is_finite(val) {
					outcome.destroy()
					return errors.new_literal(err_invalid_input, .invalid_input, 'non-finite metric value returned by runner')
				}
				moments[j].add(val) or {
					outcome.destroy()
					errors.destroy_error(err)
					return errors.new_literal(err_invalid_input, .invalid_input, 'failed to accumulate metric sample')
				}
			}
		}
		outcome.destroy()
	}
	mut any_regressed := false
	mut any_inconclusive := false
	for j := 0; j < metrics.len; j++ {
		ms, is_reg, is_inc := build_metric_summary(metrics[j], moments[j])!
		if is_reg {
			any_regressed = true
		}
		if is_inc {
			any_inconclusive = true
		}
		summaries << ms
	}
	overall := if any_regressed || failed_cnt > 0 {
		aieval.RegressionVerdict.regressed
	} else if any_inconclusive {
		aieval.RegressionVerdict.inconclusive_sample_size
	} else {
		aieval.RegressionVerdict.passed
	}
	ok = true
	return EvaluationReport{
		state: &EvaluationReportState{
			model_id_val:   model_id.clone()
			model_ver_val:  model_version.clone()
			model_digest_v: model_digest
			set_id_val:     scenarios.set_id().clone()
			set_digest_v:   scenarios.digest()
			total_cnt:      n_entries
			passed_cnt:     passed_cnt
			failed_cnt:     failed_cnt
			verdict_val:    overall
			summaries:      summaries
			failures:       failures
		}
	}
}

// run_evaluation_on_split verifies zero group leakage via robotics.dataset, rejects .train split evaluation,
// verifies every scenario's episode_id belongs strictly to required_split, and delegates to run_evaluation.
pub fn run_evaluation_on_split(ctx &bctx.Context, model_id string, model_version string, model_digest inspect.Digest, scenarios &ScenarioSet, split &dataset.SplitSummary, required_split aieval.DatasetSplit, metrics []Metric, runner EvalRunnerRef) !EvaluationReport {
	runner.validate()!
	if required_split == .unset || required_split == .train {
		return errors.new_literal(err_invalid_config, .invalid_input, 'offline evaluation cannot target .unset or .train split')
	}
	dataset.verify_no_leakage(split) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .conflict, 'dataset split failed leakage verification')
	}
	if scenarios == unsafe { nil } || !scenarios.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid scenario set for split evaluation')
	}
	ac := split.assignment_count()
	for i := 0; i < scenarios.state.entries.len; i++ {
		ep_id := scenarios.state.entries[i].episode_id()
		if ep_id == '' {
			return errors.new_literal(err_invalid_input, .invalid_input, 'scenario entry missing episode_id for split evaluation')
		}
		ok_split := check_episode_in_split(split, ac, ep_id, required_split)!
		if !ok_split {
			return errors.new_literal(err_invalid_input, .invalid_input, 'scenario episode_id not in required dataset split')
		}
	}
	return run_evaluation(ctx, model_id, model_version, model_digest, scenarios, metrics,
		runner)
}
