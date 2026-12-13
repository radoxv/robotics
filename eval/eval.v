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
	if !m.unit.dimension().equals(expected_unit.dimension())
		|| math.abs(m.unit.scale() - expected_unit.scale()) > 1e-12 {
		return errors.new_literal(err_unit_mismatch, .conflict, 'metric unit dimension or scale does not match PhysicalMetricKind')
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

// ScenarioEntry is an owned evaluation scenario descriptor storing owned copies of gap metadata.
// Call destroy() idempotently under -gc none.
pub struct ScenarioEntry {
mut:
	id_val         string
	ep_id_val      string
	seed_val       u64
	contact_kind   robotics_sim.ContactModelKind
	actuation_kind robotics_sim.ActuationModelKind
	noise_kind     robotics_sim.SensorNoiseKind
	max_dt_s       f64
	unmodeled_val  string
	boundary_val   robotics_sim.SafetyBoundary
	initialized    bool
}

// scenario_id returns a borrowed view of e's scenario identifier.
pub fn (e &ScenarioEntry) scenario_id() string {
	return e.id_val
}

// episode_id returns a borrowed view of e's linked dataset episode identifier.
pub fn (e &ScenarioEntry) episode_id() string {
	return e.ep_id_val
}

// seed returns e's deterministic RNG seed.
pub fn (e &ScenarioEntry) seed() u64 {
	return e.seed_val
}

// sim_to_real_gap returns a borrowed SimToRealGap view valid while e lives.
pub fn (e &ScenarioEntry) sim_to_real_gap() robotics_sim.SimToRealGap {
	return robotics_sim.SimToRealGap{
		contact_model:           e.contact_kind
		actuation_model:         e.actuation_kind
		sensor_noise_model:      e.noise_kind
		max_dt_s:                e.max_dt_s
		known_unmodeled_effects: e.unmodeled_val
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut e ScenarioEntry) destroy() {
	if !e.initialized {
		return
	}
	e.initialized = false
	if e.id_val != '' {
		unsafe { e.id_val.free() }
	}
	if e.ep_id_val != '' {
		unsafe { e.ep_id_val.free() }
	}
	if e.unmodeled_val != '' {
		unsafe { e.unmodeled_val.free() }
	}
	e = ScenarioEntry{}
}

// ScenarioSet is an owned, versioned, SHA-256 digested suite of evaluation scenarios.
// Single owner; call destroy() idempotently under -gc none.
pub struct ScenarioSet {
mut:
	set_id_val  string
	ver_val     string
	digest_val  inspect.Digest
	initialized bool
	entries     []ScenarioEntry
	tags        []string
}

// new_scenario_set validates entries (rejecting duplicates and missing no_safety_claim) and seals digest.
pub fn new_scenario_set(set_id string, version string, entries []ScenarioEntrySpec, coverage_tags []string, max_scenarios int) !ScenarioSet {
	_ = set_id
	_ = version
	_ = entries
	_ = coverage_tags
	_ = max_scenarios
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &ScenarioSet) is_valid() bool {
	return s.initialized
}

// set_id returns a borrowed view of s's suite identifier.
pub fn (s &ScenarioSet) set_id() string {
	return s.set_id_val
}

// version returns a borrowed view of s's suite version.
pub fn (s &ScenarioSet) version() string {
	return s.ver_val
}

// len returns the number of scenarios in s.
pub fn (s &ScenarioSet) len() int {
	return s.entries.len
}

// digest returns s's SHA-256 Digest.
pub fn (s &ScenarioSet) digest() inspect.Digest {
	return s.digest_val
}

// destroy releases all entries, tags, and strings idempotently under -gc none.
pub fn (mut s ScenarioSet) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	for i := 0; i < s.entries.len; i++ {
		s.entries[i].destroy()
	}
	unsafe {
		s.entries.free()
		s.tags.free()
	}
	if s.set_id_val != '' {
		unsafe { s.set_id_val.free() }
	}
	if s.ver_val != '' {
		unsafe { s.ver_val.free() }
	}
	s = ScenarioSet{}
}

// ScenarioOutcome is an owned single-scenario execution result returned by EvalRunnerRef.
// Missing metric observations (e.g. on scenario failure) set has_values[i] = false (absence != zero).
// Call destroy() idempotently under -gc none.
pub struct ScenarioOutcome {
mut:
	id_val          string
	succeeded_val   bool
	fail_reason_val string
	has_receipt_v   bool
	receipt_digest  inspect.Digest
	initialized     bool
	has_values      []bool
	metric_values   []f64
}

// new_scenario_outcome constructs an owned ScenarioOutcome for EvalRunnerRef implementations.
// has_values and metric_values must share identical length; every entry with has_values[i] == true must be finite.
pub fn new_scenario_outcome(scenario_id string, succeeded bool, failure_reason string, has_values []bool, metric_values []f64, has_sim_receipt bool, sim_receipt_digest inspect.Digest) !ScenarioOutcome {
	_ = scenario_id
	_ = succeeded
	_ = failure_reason
	_ = has_values
	_ = metric_values
	_ = has_sim_receipt
	_ = sim_receipt_digest
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// destroy releases owned metric arrays and strings idempotently under -gc none.
pub fn (mut o ScenarioOutcome) destroy() {
	if !o.initialized {
		return
	}
	o.initialized = false
	unsafe {
		o.has_values.free()
		o.metric_values.free()
	}
	if o.id_val != '' {
		unsafe { o.id_val.free() }
	}
	if o.fail_reason_val != '' {
		unsafe { o.fail_reason_val.free() }
	}
	o = ScenarioOutcome{}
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

// EvaluationReport summarizes offline physical evaluation results, explicit failures, and non-safety disclaimers.
// Single owner; call destroy() idempotently under -gc none.
pub struct EvaluationReport {
mut:
	model_id_val   string
	model_ver_val  string
	model_digest_v inspect.Digest
	set_id_val     string
	set_digest_v   inspect.Digest
	total_cnt      int
	passed_cnt     int
	failed_cnt     int
	verdict_val    aieval.RegressionVerdict
	initialized    bool
	summaries      []MetricSummary
	failures       []string
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &EvaluationReport) is_valid() bool {
	return r.initialized
}

// model_id returns a borrowed view of the evaluated model identifier.
pub fn (r &EvaluationReport) model_id() string {
	return r.model_id_val
}

// model_version returns a borrowed view of the evaluated model version.
pub fn (r &EvaluationReport) model_version() string {
	return r.model_ver_val
}

// model_digest returns the SHA-256 Digest of the evaluated model.
pub fn (r &EvaluationReport) model_digest() inspect.Digest {
	return r.model_digest_v
}

// scenario_set_id returns a borrowed view of the evaluated ScenarioSet identifier.
pub fn (r &EvaluationReport) scenario_set_id() string {
	return r.set_id_val
}

// scenario_set_digest returns the SHA-256 Digest of the evaluated ScenarioSet.
pub fn (r &EvaluationReport) scenario_set_digest() inspect.Digest {
	return r.set_digest_v
}

// total_scenarios returns total scenarios executed.
pub fn (r &EvaluationReport) total_scenarios() int {
	return r.total_cnt
}

// passed_scenarios returns scenarios that completed without failure.
pub fn (r &EvaluationReport) passed_scenarios() int {
	return r.passed_cnt
}

// failed_scenarios returns scenarios that failed (never hidden inside averages).
pub fn (r &EvaluationReport) failed_scenarios() int {
	return r.failed_cnt
}

// is_sim_only_disclaimer reports whether results carry a mandatory simulation-only disclaimer (always true when valid).
pub fn (r &EvaluationReport) is_sim_only_disclaimer() bool {
	return r.initialized
}

// is_safety_certified reports whether this evaluation certifies real-world safety (always false).
pub fn (r &EvaluationReport) is_safety_certified() bool {
	return false
}

// overall_verdict returns the aggregate ai.eval.RegressionVerdict.
pub fn (r &EvaluationReport) overall_verdict() aieval.RegressionVerdict {
	return r.verdict_val
}

// summary_count returns the count of MetricSummary entries.
pub fn (r &EvaluationReport) summary_count() int {
	return r.summaries.len
}

// summary_at returns an independent owned clone of the MetricSummary at index (avoids !&R heap-promotion).
pub fn (r &EvaluationReport) summary_at(index int) !MetricSummary {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized evaluation report')
	}
	if index < 0 || index >= r.summaries.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'summary index out of bounds')
	}
	return r.summaries[index].clone()
}

// failure_count returns the count of recorded failure messages.
pub fn (r &EvaluationReport) failure_count() int {
	return r.failures.len
}

// failure_at returns a borrowed view of the failure message at index, or none if out of bounds.
pub fn (r &EvaluationReport) failure_at(index int) ?string {
	if !r.initialized || index < 0 || index >= r.failures.len {
		return none
	}
	return r.failures[index]
}

// destroy releases owned summaries, failures, and strings idempotently under -gc none.
pub fn (mut r EvaluationReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	for i := 0; i < r.summaries.len; i++ {
		r.summaries[i].destroy()
	}
	unsafe {
		r.summaries.free()
		r.failures.free()
	}
	if r.model_id_val != '' {
		unsafe { r.model_id_val.free() }
	}
	if r.model_ver_val != '' {
		unsafe { r.model_ver_val.free() }
	}
	if r.set_id_val != '' {
		unsafe { r.set_id_val.free() }
	}
	r = EvaluationReport{}
}

// run_evaluation executes scenarios via runner, aggregates dimension-checked physical metrics, and returns EvaluationReport.
pub fn run_evaluation(ctx &bctx.Context, model_id string, model_version string, model_digest inspect.Digest, scenarios &ScenarioSet, metrics []Metric, runner EvalRunnerRef) !EvaluationReport {
	runner.validate()!
	_ = ctx
	_ = model_id
	_ = model_version
	_ = model_digest
	_ = scenarios
	_ = metrics
	_ = robotics.version
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	_ = ctx
	_ = model_id
	_ = model_version
	_ = model_digest
	_ = scenarios
	_ = metrics
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}
