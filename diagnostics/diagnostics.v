// Module diagnostics implements the V6 `robotics.diagnostics` surface:
// read-only, privacy-redacted robotic diagnostics and health reporting
// (Collector, Diagnostic, EventRef, SubsystemHealth, HealthReport) reusing
// iot.health.HealthState (explicit .unknown and .stale) and observe.RedactorRef.
// Layer 3: imports robotics, robotics.sensors.
module diagnostics

import base.errors
import iot.health
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.sensors
import security.privacy
import sync
import time

// Disjoint stable error codes for module robotics.diagnostics (221600..221699).
pub const err_invalid_config = 221601
pub const err_uninitialized = 221602
pub const err_invalid_input = 221603
pub const err_clock_domain_mismatch = 221604
pub const err_limit_exceeded = 221605
pub const err_not_found = 221606
pub const err_not_implemented = 221699

// replaces_safety_supervisor reports whether diagnostics monitoring replaces independent safety supervision (always false).
pub fn replaces_safety_supervisor() bool {
	return false
}

// mutates_robot_state reports whether collecting diagnostics mutates physical robot state (always false).
pub fn mutates_robot_state() bool {
	return false
}

// EventRefSpec supplies borrowed correlation and timestamp fields for constructing an EventRef.
pub struct EventRefSpec {
pub:
	event_id    string
	source_id   string
	trace_id    observe.TraceId
	span_id     observe.SpanId
	observed_at provenance.SampleTime
}

// validate enforces non-empty event_id/source_id and valid TraceId, SpanId, and SampleTime.
pub fn (e EventRefSpec) validate() ! {
	if e.event_id == '' || e.source_id == '' || !e.trace_id.is_valid() || !e.span_id.is_valid()
		|| !e.observed_at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid event ref spec')
	}
}

const empty_event_ref = EventRef{}

struct EventRefState {
mut:
	event_id_val  string
	source_id_val string
	trace_val     observe.TraceId
	span_val      observe.SpanId
	obs_at        provenance.SampleTime
}

// EventRef correlates a diagnostic entry with distributed trace context and observation timestamp.
// Call destroy() idempotently under -gc none.
pub struct EventRef {
mut:
	state &EventRefState = unsafe { nil }
}

// new_event_ref validates spec and clones its owned strings.
pub fn new_event_ref(spec EventRefSpec) !EventRef {
	spec.validate()!
	return EventRef{
		state: &EventRefState{
			event_id_val:  spec.event_id.clone()
			source_id_val: spec.source_id.clone()
			trace_val:     spec.trace_id
			span_val:      spec.span_id
			obs_at:        spec.observed_at
		}
	}
}

// is_valid reports whether er is initialized and not destroyed.
pub fn (er &EventRef) is_valid() bool {
	return er.state != unsafe { nil }
}

// event_id returns a borrowed view of er's event identifier.
pub fn (er &EventRef) event_id() string {
	if er.state == unsafe { nil } {
		return ''
	}
	return er.state.event_id_val
}

// source_id returns a borrowed view of er's source identifier.
pub fn (er &EventRef) source_id() string {
	if er.state == unsafe { nil } {
		return ''
	}
	return er.state.source_id_val
}

// trace_id returns er's observe.TraceId.
pub fn (er &EventRef) trace_id() observe.TraceId {
	if er.state == unsafe { nil } {
		return observe.TraceId{}
	}
	return er.state.trace_val
}

// span_id returns er's observe.SpanId.
pub fn (er &EventRef) span_id() observe.SpanId {
	if er.state == unsafe { nil } {
		return observe.SpanId{}
	}
	return er.state.span_val
}

// observed_at returns er's SampleTime.
pub fn (er &EventRef) observed_at() provenance.SampleTime {
	if er.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return er.state.obs_at
}

// clone returns an independent owned copy of er.
pub fn (er &EventRef) clone() EventRef {
	if er.state == unsafe { nil } {
		return EventRef{}
	}
	return EventRef{
		state: &EventRefState{
			event_id_val:  er.state.event_id_val.clone()
			source_id_val: er.state.source_id_val.clone()
			trace_val:     er.state.trace_val
			span_val:      er.state.span_val
			obs_at:        er.state.obs_at
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut er EventRef) destroy() {
	if er.state == unsafe { nil } {
		return
	}
	if er.state.event_id_val != '' {
		unsafe { er.state.event_id_val.free() }
	}
	if er.state.source_id_val != '' {
		unsafe { er.state.source_id_val.free() }
	}
	unsafe { free(er.state) }
	er.state = unsafe { nil }
}

// DiagnosticInput supplies a borrowed robotic diagnostic entry to be privacy-redacted and recorded.
pub struct DiagnosticInput {
pub:
	code           string
	subsystem      string
	severity       health.DiagnosticSeverity
	detail         string
	classification privacy.DataClassification
	quality        quality.Quality
	event_ref      EventRefSpec
}

// validate checks non-empty code/subsystem, non-unset severity/classification, valid quality and EventRefSpec.
pub fn (d DiagnosticInput) validate() ! {
	if d.code == '' || d.subsystem == '' || d.severity == .unset || d.classification == .unset
		|| !d.quality.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid diagnostic input')
	}
	d.event_ref.validate()!
}

struct DiagnosticState {
mut:
	code_val     string
	subsys_val   string
	sev_val      health.DiagnosticSeverity
	detail_val   string
	redacted_val bool
	class_val    privacy.DataClassification
	qual_val     quality.Quality
	event_val    EventRef
}

// Diagnostic is an owned privacy-redacted robotic diagnostic entry with code, source, severity, and EventRef.
// Call destroy() idempotently under -gc none.
pub struct Diagnostic {
mut:
	state &DiagnosticState = unsafe { nil }
}

// is_valid reports whether d is initialized and not destroyed.
pub fn (d &Diagnostic) is_valid() bool {
	return d.state != unsafe { nil }
}

// code returns a borrowed view of d's diagnostic code.
pub fn (d &Diagnostic) code() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.code_val
}

// subsystem returns a borrowed view of d's subsystem name.
pub fn (d &Diagnostic) subsystem() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.subsys_val
}

// severity returns d's iot.health.DiagnosticSeverity.
pub fn (d &Diagnostic) severity() health.DiagnosticSeverity {
	if d.state == unsafe { nil } {
		return .unset
	}
	return d.state.sev_val
}

// detail returns a borrowed view of d's privacy-redacted detail string.
pub fn (d &Diagnostic) detail() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.detail_val
}

// was_redacted reports whether observe.RedactorRef modified d's detail text.
pub fn (d &Diagnostic) was_redacted() bool {
	if d.state == unsafe { nil } {
		return false
	}
	return d.state.redacted_val
}

// event_ref returns a borrowed pointer to d's correlated EventRef.
pub fn (d &Diagnostic) event_ref() &EventRef {
	if d.state == unsafe { nil } {
		return &empty_event_ref
	}
	return &d.state.event_val
}

// clone returns an independent owned copy of d.
pub fn (d &Diagnostic) clone() Diagnostic {
	if d.state == unsafe { nil } {
		return Diagnostic{}
	}
	return Diagnostic{
		state: &DiagnosticState{
			code_val:     d.state.code_val.clone()
			subsys_val:   d.state.subsys_val.clone()
			sev_val:      d.state.sev_val
			detail_val:   d.state.detail_val.clone()
			redacted_val: d.state.redacted_val
			class_val:    d.state.class_val
			qual_val:     d.state.qual_val
			event_val:    d.state.event_val.clone()
		}
	}
}

// destroy releases owned EventRef and strings idempotently under -gc none.
pub fn (mut d Diagnostic) destroy() {
	if d.state == unsafe { nil } {
		return
	}
	d.state.event_val.destroy()
	if d.state.code_val != '' {
		unsafe { d.state.code_val.free() }
	}
	if d.state.subsys_val != '' {
		unsafe { d.state.subsys_val.free() }
	}
	if d.state.detail_val != '' {
		unsafe { d.state.detail_val.free() }
	}
	unsafe { free(d.state) }
	d.state = unsafe { nil }
}

struct SubsystemHealthState {
mut:
	name_val    string
	state_val   health.HealthState
	has_obs     bool
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	error_cnt   int
	warning_cnt int
}

// SubsystemHealth summarizes one subsystem's evaluated iot.health.HealthState (explicit .unknown and .stale).
// Call destroy() idempotently under -gc none.
pub struct SubsystemHealth {
mut:
	state &SubsystemHealthState = unsafe { nil }
}

// name returns a borrowed view of sh's subsystem name.
pub fn (sh &SubsystemHealth) name() string {
	if sh.state == unsafe { nil } {
		return ''
	}
	return sh.state.name_val
}

// state returns sh's evaluated iot.health.HealthState.
pub fn (sh &SubsystemHealth) state() health.HealthState {
	if sh.state == unsafe { nil } {
		return .unset
	}
	return sh.state.state_val
}

// observed_at returns sh's last observed SampleTime, or none if never reported.
pub fn (sh &SubsystemHealth) observed_at() ?provenance.SampleTime {
	if sh.state == unsafe { nil } || !sh.state.has_obs {
		return none
	}
	return sh.state.obs_at
}

// error_count returns the count of active error/critical diagnostics for sh.
pub fn (sh &SubsystemHealth) error_count() int {
	if sh.state == unsafe { nil } {
		return 0
	}
	return sh.state.error_cnt
}

// warning_count returns the count of active warning diagnostics for sh.
pub fn (sh &SubsystemHealth) warning_count() int {
	if sh.state == unsafe { nil } {
		return 0
	}
	return sh.state.warning_cnt
}

// clone returns an independent owned copy of sh.
pub fn (sh &SubsystemHealth) clone() SubsystemHealth {
	if sh.state == unsafe { nil } {
		return SubsystemHealth{}
	}
	return SubsystemHealth{
		state: &SubsystemHealthState{
			name_val:    sh.state.name_val.clone()
			state_val:   sh.state.state_val
			has_obs:     sh.state.has_obs
			obs_at:      sh.state.obs_at
			qual_val:    sh.state.qual_val
			error_cnt:   sh.state.error_cnt
			warning_cnt: sh.state.warning_cnt
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut sh SubsystemHealth) destroy() {
	if sh.state == unsafe { nil } {
		return
	}
	if sh.state.name_val != '' {
		unsafe { sh.state.name_val.free() }
	}
	unsafe { free(sh.state) }
	sh.state = unsafe { nil }
}

struct HealthReportState {
mut:
	robot_id_val string
	overall_val  health.HealthState
	collected_v  provenance.SampleTime
	redacted_cnt int
	stale_cnt    int
	unknown_cnt  int
	subsystems   []SubsystemHealth
	diagnostics  []Diagnostic
}

// HealthReport is an immutable read-only robotics health snapshot reusing iot.health.HealthState.
// Single owner; call destroy() idempotently under -gc none.
pub struct HealthReport {
mut:
	state &HealthReportState = unsafe { nil }
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &HealthReport) is_valid() bool {
	return r.state != unsafe { nil }
}

// overall_state returns the conservative worst iot.health.HealthState across all subsystems.
pub fn (r &HealthReport) overall_state() health.HealthState {
	if r.state == unsafe { nil } {
		return .unset
	}
	return r.state.overall_val
}

// subsystem_count returns the number of registered subsystems in r.
pub fn (r &HealthReport) subsystem_count() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.subsystems.len
}

// diagnostic_count returns the number of redacted Diagnostic entries in r.
pub fn (r &HealthReport) diagnostic_count() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.diagnostics.len
}

// redacted_count returns how many Diagnostic entries had sensitive content redacted.
pub fn (r &HealthReport) redacted_count() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.redacted_cnt
}

// stale_subsystems returns the count of subsystems evaluated as .stale at collect(now).
pub fn (r &HealthReport) stale_subsystems() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.stale_cnt
}

// unknown_subsystems returns the count of subsystems evaluated as .unknown at collect(now).
pub fn (r &HealthReport) unknown_subsystems() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.unknown_cnt
}

// replaces_safety reports whether this HealthReport substitutes for safety supervision (always false).
pub fn (r &HealthReport) replaces_safety() bool {
	return false
}

// subsystem_at returns an independent owned clone of the SubsystemHealth at index (avoids !&R heap-promotion).
pub fn (r &HealthReport) subsystem_at(index int) !SubsystemHealth {
	if r.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized health report')
	}
	if index < 0 || index >= r.state.subsystems.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'subsystem index out of bounds')
	}
	return r.state.subsystems[index].clone()
}

// diagnostic_at returns an independent owned clone of the Diagnostic at index (avoids !&R heap-promotion).
pub fn (r &HealthReport) diagnostic_at(index int) !Diagnostic {
	if r.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized health report')
	}
	if index < 0 || index >= r.state.diagnostics.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'diagnostic index out of bounds')
	}
	return r.state.diagnostics[index].clone()
}

// destroy releases owned subsystems, diagnostics, and strings idempotently under -gc none.
pub fn (mut r HealthReport) destroy() {
	if r.state == unsafe { nil } {
		return
	}
	for i := 0; i < r.state.subsystems.len; i++ {
		r.state.subsystems[i].destroy()
	}
	for i := 0; i < r.state.diagnostics.len; i++ {
		r.state.diagnostics[i].destroy()
	}
	unsafe {
		r.state.subsystems.free()
		r.state.diagnostics.free()
	}
	if r.state.robot_id_val != '' {
		unsafe { r.state.robot_id_val.free() }
	}
	unsafe { free(r.state) }
	r.state = unsafe { nil }
}

// DiagnosticsConfig configures Collector bounds, freshness ceiling, overflow policy, and mandatory redactor.
// Zero value fails validate().
pub struct DiagnosticsConfig {
pub:
	robot_id         string
	max_subsystems   int
	max_diagnostics  int
	max_detail_bytes int
	max_age          time.Duration
	overflow         health.HistoryOverflowPolicy
	redactor         observe.RedactorRef
}

// validate enforces non-empty robot_id, positive capacities, non-negative max_age, non-unset overflow, and valid RedactorRef.
pub fn (c DiagnosticsConfig) validate() ! {
	if c.robot_id == '' || c.max_subsystems <= 0 || c.max_diagnostics <= 0
		|| c.max_detail_bytes <= 0 || i64(c.max_age) < 0 || c.overflow == .unset
		|| !c.redactor.is_valid() {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid diagnostics config')
	}
}

struct SubsystemSlot {
	name string
mut:
	has_obs    bool
	obs_at     provenance.SampleTime
	qual       quality.Quality
	base_state health.HealthState
	errors     int
	warnings   int
}

struct CollectorState {
	cfg DiagnosticsConfig
mut:
	mtx         sync.Mutex
	subsystems  []SubsystemSlot
	diagnostics []Diagnostic
	dom         provenance.ClockDomain
	dom_id      u64
	has_dom     bool
}

// Collector is a mutex-guarded read-only robotics diagnostics collector with mandatory privacy redaction.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct Collector {
mut:
	state &CollectorState = unsafe { nil }
}

// new_collector allocates a validated read-only diagnostics Collector.
pub fn new_collector(cfg DiagnosticsConfig) !Collector {
	cfg.validate()!
	owned_cfg := DiagnosticsConfig{
		robot_id:         cfg.robot_id.clone()
		max_subsystems:   cfg.max_subsystems
		max_diagnostics:  cfg.max_diagnostics
		max_detail_bytes: cfg.max_detail_bytes
		max_age:          cfg.max_age
		overflow:         cfg.overflow
		redactor:         cfg.redactor
	}
	mut subs := []SubsystemSlot{cap: cfg.max_subsystems}
	unsafe { subs.flags.set(.noslices) }
	mut diags := []Diagnostic{cap: cfg.max_diagnostics}
	unsafe { diags.flags.set(.noslices) }
	mut st := &CollectorState{
		cfg:         owned_cfg
		subsystems:  subs
		diagnostics: diags
	}
	st.mtx.init()
	return Collector{
		state: st
	}
}

// is_valid reports whether c is initialized and not destroyed.
pub fn (c &Collector) is_valid() bool {
	return c.state != unsafe { nil }
}

fn find_subsystem_index(subs []SubsystemSlot, name string) int {
	for i := 0; i < subs.len; i++ {
		if subs[i].name == name {
			return i
		}
	}
	return -1
}

fn health_rank(s health.HealthState) int {
	return match s {
		.unset { 5 }
		.faulty { 4 }
		.stale { 3 }
		.degraded { 2 }
		.unknown { 1 }
		.healthy { 0 }
	}
}

fn worse_health_state(a health.HealthState, b health.HealthState) health.HealthState {
	if health_rank(a) >= health_rank(b) {
		return a
	}
	return b
}

fn health_from_quality(q quality.Quality) health.HealthState {
	if q.is_bad() {
		return .faulty
	}
	if q.is_stale() {
		return .stale
	}
	if q.is_uncertain() {
		return .degraded
	}
	if q.is_unknown() {
		return .unknown
	}
	return .healthy
}

fn check_domain_match(st &CollectorState, ts provenance.SampleTime) ! {
	if !ts.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sample time')
	}
	if st.has_dom && (ts.domain() != st.dom || ts.domain_id() != st.dom_id) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
}

fn lock_domain(mut st CollectorState, ts provenance.SampleTime) {
	if !st.has_dom {
		st.dom = ts.domain()
		st.dom_id = ts.domain_id()
		st.has_dom = true
	}
}

// register_subsystem registers a monitored subsystem initially in .unknown state.
pub fn (mut c Collector) register_subsystem(name string) ! {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized collector')
	}
	if name == '' {
		return errors.new_literal(err_invalid_input, .invalid_input, 'subsystem name must be non-empty')
	}
	mut st := c.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	if find_subsystem_index(st.subsystems, name) >= 0 {
		return
	}
	if st.subsystems.len >= st.cfg.max_subsystems {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_subsystems limit exceeded')
	}
	st.subsystems << SubsystemSlot{
		name:       name.clone()
		has_obs:    false
		base_state: .unknown
	}
}

// record_diagnostic redacts detail via observe.RedactorRef, stores the correlated Diagnostic entry,
// and escalates the registered subsystem's health state (.critical -> .faulty, .error -> .degraded).
pub fn (mut c Collector) record_diagnostic(input DiagnosticInput) ! {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized collector')
	}
	input.validate()!
	mut st := c.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	idx := find_subsystem_index(st.subsystems, input.subsystem)
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'subsystem not registered')
	}
	check_domain_match(st, input.event_ref.observed_at)!
	if st.diagnostics.len >= st.cfg.max_diagnostics && st.cfg.overflow == .reject_new {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_diagnostics limit exceeded')
	}
	redacted_str, red_flag := st.cfg.redactor.sanitize_text(input.detail, st.cfg.max_detail_bytes,
		.truncate) or {
		cat := errors.category_of(err)
		errors.destroy_error(err)
		if cat == .limit_exceeded {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'diagnostic detail exceeds redactor limits')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'diagnostic detail redaction failed')
	}
	was_red := red_flag || redacted_str != input.detail
	ev := new_event_ref(input.event_ref) or {
		if redacted_str != '' {
			unsafe { redacted_str.free() }
		}
		return err
	}
	new_diag := Diagnostic{
		state: &DiagnosticState{
			code_val:     input.code.clone()
			subsys_val:   input.subsystem.clone()
			sev_val:      input.severity
			detail_val:   redacted_str
			redacted_val: was_red
			class_val:    input.classification
			qual_val:     input.quality
			event_val:    ev
		}
	}
	lock_domain(mut st, input.event_ref.observed_at)
	if st.diagnostics.len >= st.cfg.max_diagnostics {
		st.diagnostics[0].destroy()
		for i := 0; i < st.diagnostics.len - 1; i++ {
			st.diagnostics[i] = st.diagnostics[i + 1]
		}
		st.diagnostics[st.diagnostics.len - 1] = new_diag
	} else {
		st.diagnostics << new_diag
	}
	mut apply_state := true
	if !st.subsystems[idx].has_obs {
		st.subsystems[idx].has_obs = true
		st.subsystems[idx].obs_at = input.event_ref.observed_at
		st.subsystems[idx].qual = input.quality
	} else {
		cmp := input.event_ref.observed_at.compare_in_domain(st.subsystems[idx].obs_at) or {
			errors.destroy_error(err)
			-1
		}
		if cmp > 0 {
			st.subsystems[idx].obs_at = input.event_ref.observed_at
			st.subsystems[idx].qual = input.quality
		} else if cmp < 0 {
			apply_state = false
		}
	}
	match input.severity {
		.critical {
			st.subsystems[idx].errors++
			if apply_state {
				st.subsystems[idx].base_state = .faulty
			}
		}
		.error {
			st.subsystems[idx].errors++
			if apply_state {
				st.subsystems[idx].base_state = worse_health_state(st.subsystems[idx].base_state,
					.degraded)
			}
		}
		.warning {
			st.subsystems[idx].warnings++
		}
		.info {}
		.unset {}
	}
}

// record_subsystem_health updates a registered non-sensor subsystem's observed iot.health.HealthState directly.
pub fn (mut c Collector) record_subsystem_health(subsystem string, st_val health.HealthState, observed_at provenance.SampleTime, qual quality.Quality) ! {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized collector')
	}
	if subsystem == '' || st_val == .unset || !observed_at.is_valid() || !qual.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid subsystem health input')
	}
	mut st := c.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	idx := find_subsystem_index(st.subsystems, subsystem)
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'subsystem not registered')
	}
	check_domain_match(st, observed_at)!
	lock_domain(mut st, observed_at)
	if !st.subsystems[idx].has_obs {
		st.subsystems[idx].has_obs = true
		st.subsystems[idx].obs_at = observed_at
		st.subsystems[idx].qual = qual
		st.subsystems[idx].base_state = st_val
	} else {
		cmp := observed_at.compare_in_domain(st.subsystems[idx].obs_at) or {
			errors.destroy_error(err)
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
		}
		if cmp > 0 {
			st.subsystems[idx].obs_at = observed_at
			st.subsystems[idx].qual = qual
			st.subsystems[idx].base_state = st_val
		} else if cmp == 0 {
			st.subsystems[idx].base_state = worse_health_state(st.subsystems[idx].base_state,
				st_val)
		}
	}
}

// record_sensor_frame updates a registered subsystem's observed health and freshness from a robotics.SensorFrame.
pub fn (mut c Collector) record_sensor_frame(subsystem string, frame &robotics.SensorFrame) ! {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized collector')
	}
	if subsystem == '' || frame == unsafe { nil } || !frame.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame input')
	}
	q := frame.quality()
	st_val := health_from_quality(q)
	c.record_subsystem_health(subsystem, st_val, frame.observed_at(), q)!
}

// record_calibrated_frame updates a registered subsystem's health from a sensors.CalibratedFrame (degrading on expired calibration).
pub fn (mut c Collector) record_calibrated_frame(subsystem string, frame &sensors.CalibratedFrame) ! {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized collector')
	}
	if subsystem == '' || frame == unsafe { nil } || !frame.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid calibrated frame input')
	}
	sf := frame.sensor_frame_ref()
	if !sf.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame in calibrated frame')
	}
	q := sf.quality()
	mut st_val := health_from_quality(q)
	if frame.is_calibration_degraded() {
		st_val = worse_health_state(st_val, .degraded)
	}
	c.record_subsystem_health(subsystem, st_val, sf.observed_at(), q)!
}

fn subsystem_health_from_slot(slot SubsystemSlot, eval_state health.HealthState) SubsystemHealth {
	return SubsystemHealth{
		state: &SubsystemHealthState{
			name_val:    slot.name.clone()
			state_val:   eval_state
			has_obs:     slot.has_obs
			obs_at:      slot.obs_at
			qual_val:    slot.qual
			error_cnt:   slot.errors
			warning_cnt: slot.warnings
		}
	}
}

fn clone_diagnostic_entry(d &Diagnostic) Diagnostic {
	return d.clone()
}

// collect produces a read-only HealthReport at timestamp now, evaluating stale and unknown subsystems conservatively.
pub fn (mut c Collector) collect(now provenance.SampleTime) !HealthReport {
	if c.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized collector')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid collect timestamp')
	}
	mut st := c.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	if st.has_dom && (now.domain() != st.dom || now.domain_id() != st.dom_id) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch on collect')
	}
	mut sub_out := []SubsystemHealth{cap: st.subsystems.len}
	unsafe { sub_out.flags.set(.noslices) }
	mut diag_out := []Diagnostic{cap: st.diagnostics.len}
	unsafe { diag_out.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < sub_out.len; i++ {
				sub_out[i].destroy()
			}
			for i := 0; i < diag_out.len; i++ {
				diag_out[i].destroy()
			}
			unsafe {
				sub_out.free()
				diag_out.free()
			}
		}
	}
	mut overall := if st.subsystems.len == 0 {
		health.HealthState.unknown
	} else {
		health.HealthState.healthy
	}
	mut stale_cnt := 0
	mut unknown_cnt := 0
	for i := 0; i < st.subsystems.len; i++ {
		slot := st.subsystems[i]
		mut eval_state := slot.base_state
		if !slot.has_obs {
			eval_state = .unknown
			unknown_cnt++
		} else {
			mut is_stale := false
			if age := slot.obs_at.age_at(now) {
				is_stale = i64(age) > i64(st.cfg.max_age)
			} else {
				code := errors.code_of(err)
				errors.destroy_error(err)
				if code == provenance.err_overflow {
					is_stale = true
				} else {
					return errors.new_literal(err_invalid_input, .invalid_input, 'observation timestamp is in the future relative to now')
				}
			}
			if is_stale {
				eval_state = if slot.base_state == .faulty { .faulty } else { .stale }
				stale_cnt++
			} else {
				if eval_state == .unknown {
					unknown_cnt++
				} else if eval_state == .stale {
					stale_cnt++
				}
			}
		}
		overall = worse_health_state(overall, eval_state)
		sub_out << subsystem_health_from_slot(slot, eval_state)
	}
	mut redacted_cnt := 0
	for i := 0; i < st.diagnostics.len; i++ {
		if st.diagnostics[i].was_redacted() {
			redacted_cnt++
		}
		diag_out << clone_diagnostic_entry(&st.diagnostics[i])
	}
	ok = true
	return HealthReport{
		state: &HealthReportState{
			robot_id_val: st.cfg.robot_id.clone()
			overall_val:  overall
			collected_v:  now
			redacted_cnt: redacted_cnt
			stale_cnt:    stale_cnt
			unknown_cnt:  unknown_cnt
			subsystems:   sub_out
			diagnostics:  diag_out
		}
	}
}

fn destroy_collector_state(mut st CollectorState) {
	for i := 0; i < st.subsystems.len; i++ {
		if st.subsystems[i].name != '' {
			unsafe { st.subsystems[i].name.free() }
		}
	}
	for i := 0; i < st.diagnostics.len; i++ {
		st.diagnostics[i].destroy()
	}
	unsafe {
		st.subsystems.free()
		st.diagnostics.free()
	}
	if st.cfg.robot_id != '' {
		unsafe { st.cfg.robot_id.free() }
	}
	st.mtx.destroy()
}

// destroy releases owned diagnostics, subsystems, owned config strings, mutex, and heap state idempotently under -gc none.
pub fn (mut c Collector) destroy() {
	if c.state == unsafe { nil } {
		return
	}
	c.state.mtx.lock()
	c.state.mtx.unlock()
	destroy_collector_state(mut c.state)
	unsafe { free(c.state) }
	c.state = unsafe { nil }
}
