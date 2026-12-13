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

// EventRef correlates a diagnostic entry with distributed trace context and observation timestamp.
// Call destroy() idempotently under -gc none.
pub struct EventRef {
mut:
	event_id_val  string
	source_id_val string
	trace_val     observe.TraceId
	span_val      observe.SpanId
	obs_at        provenance.SampleTime
	initialized   bool
}

// new_event_ref validates spec and clones its owned strings.
pub fn new_event_ref(spec EventRefSpec) !EventRef {
	spec.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether er is initialized and not destroyed.
pub fn (er &EventRef) is_valid() bool {
	return er.initialized
}

// event_id returns a borrowed view of er's event identifier.
pub fn (er &EventRef) event_id() string {
	return er.event_id_val
}

// source_id returns a borrowed view of er's source identifier.
pub fn (er &EventRef) source_id() string {
	return er.source_id_val
}

// trace_id returns er's observe.TraceId.
pub fn (er &EventRef) trace_id() observe.TraceId {
	return er.trace_val
}

// span_id returns er's observe.SpanId.
pub fn (er &EventRef) span_id() observe.SpanId {
	return er.span_val
}

// observed_at returns er's SampleTime.
pub fn (er &EventRef) observed_at() provenance.SampleTime {
	return er.obs_at
}

// clone returns an independent owned copy of er.
pub fn (er &EventRef) clone() EventRef {
	return EventRef{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut er EventRef) destroy() {
	if !er.initialized {
		return
	}
	er.initialized = false
	if er.event_id_val != '' {
		unsafe { er.event_id_val.free() }
	}
	if er.source_id_val != '' {
		unsafe { er.source_id_val.free() }
	}
	er = EventRef{}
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

// Diagnostic is an owned privacy-redacted robotic diagnostic entry with code, source, severity, and EventRef.
// Call destroy() idempotently under -gc none.
pub struct Diagnostic {
mut:
	code_val     string
	subsys_val   string
	sev_val      health.DiagnosticSeverity
	detail_val   string
	redacted_val bool
	class_val    privacy.DataClassification
	qual_val     quality.Quality
	event_val    EventRef
	initialized  bool
}

// is_valid reports whether d is initialized and not destroyed.
pub fn (d &Diagnostic) is_valid() bool {
	return d.initialized
}

// code returns a borrowed view of d's diagnostic code.
pub fn (d &Diagnostic) code() string {
	return d.code_val
}

// subsystem returns a borrowed view of d's subsystem name.
pub fn (d &Diagnostic) subsystem() string {
	return d.subsys_val
}

// severity returns d's iot.health.DiagnosticSeverity.
pub fn (d &Diagnostic) severity() health.DiagnosticSeverity {
	return d.sev_val
}

// detail returns a borrowed view of d's privacy-redacted detail string.
pub fn (d &Diagnostic) detail() string {
	return d.detail_val
}

// was_redacted reports whether observe.RedactorRef modified d's detail text.
pub fn (d &Diagnostic) was_redacted() bool {
	return d.redacted_val
}

// event_ref returns a borrowed pointer to d's correlated EventRef.
pub fn (d &Diagnostic) event_ref() &EventRef {
	return &d.event_val
}

// clone returns an independent owned copy of d.
pub fn (d &Diagnostic) clone() Diagnostic {
	return Diagnostic{}
}

// destroy releases owned EventRef and strings idempotently under -gc none.
pub fn (mut d Diagnostic) destroy() {
	if !d.initialized {
		return
	}
	d.initialized = false
	d.event_val.destroy()
	if d.code_val != '' {
		unsafe { d.code_val.free() }
	}
	if d.subsys_val != '' {
		unsafe { d.subsys_val.free() }
	}
	if d.detail_val != '' {
		unsafe { d.detail_val.free() }
	}
	d = Diagnostic{}
}

// SubsystemHealth summarizes one subsystem's evaluated iot.health.HealthState (explicit .unknown and .stale).
// Call destroy() idempotently under -gc none.
pub struct SubsystemHealth {
mut:
	name_val    string
	state_val   health.HealthState
	has_obs     bool
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	error_cnt   int
	warning_cnt int
	initialized bool
}

// name returns a borrowed view of sh's subsystem name.
pub fn (sh &SubsystemHealth) name() string {
	return sh.name_val
}

// state returns sh's evaluated iot.health.HealthState.
pub fn (sh &SubsystemHealth) state() health.HealthState {
	return sh.state_val
}

// observed_at returns sh's last observed SampleTime, or none if never reported.
pub fn (sh &SubsystemHealth) observed_at() ?provenance.SampleTime {
	if !sh.initialized || !sh.has_obs {
		return none
	}
	return sh.obs_at
}

// error_count returns the count of active error/critical diagnostics for sh.
pub fn (sh &SubsystemHealth) error_count() int {
	return sh.error_cnt
}

// warning_count returns the count of active warning diagnostics for sh.
pub fn (sh &SubsystemHealth) warning_count() int {
	return sh.warning_cnt
}

// clone returns an independent owned copy of sh.
pub fn (sh &SubsystemHealth) clone() SubsystemHealth {
	if !sh.initialized {
		return SubsystemHealth{}
	}
	return SubsystemHealth{
		name_val:    sh.name_val.clone()
		state_val:   sh.state_val
		has_obs:     sh.has_obs
		obs_at:      sh.obs_at
		qual_val:    sh.qual_val
		error_cnt:   sh.error_cnt
		warning_cnt: sh.warning_cnt
		initialized: true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut sh SubsystemHealth) destroy() {
	if !sh.initialized {
		return
	}
	sh.initialized = false
	if sh.name_val != '' {
		unsafe { sh.name_val.free() }
	}
	sh = SubsystemHealth{}
}

// HealthReport is an immutable read-only robotics health snapshot reusing iot.health.HealthState.
// Single owner; call destroy() idempotently under -gc none.
pub struct HealthReport {
mut:
	robot_id_val string
	overall_val  health.HealthState
	collected_v  provenance.SampleTime
	redacted_cnt int
	stale_cnt    int
	unknown_cnt  int
	initialized  bool
	subsystems   []SubsystemHealth
	diagnostics  []Diagnostic
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &HealthReport) is_valid() bool {
	return r.initialized
}

// overall_state returns the conservative worst iot.health.HealthState across all subsystems.
pub fn (r &HealthReport) overall_state() health.HealthState {
	return r.overall_val
}

// subsystem_count returns the number of registered subsystems in r.
pub fn (r &HealthReport) subsystem_count() int {
	return r.subsystems.len
}

// diagnostic_count returns the number of redacted Diagnostic entries in r.
pub fn (r &HealthReport) diagnostic_count() int {
	return r.diagnostics.len
}

// redacted_count returns how many Diagnostic entries had sensitive content redacted.
pub fn (r &HealthReport) redacted_count() int {
	return r.redacted_cnt
}

// stale_subsystems returns the count of subsystems evaluated as .stale at collect(now).
pub fn (r &HealthReport) stale_subsystems() int {
	return r.stale_cnt
}

// unknown_subsystems returns the count of subsystems evaluated as .unknown at collect(now).
pub fn (r &HealthReport) unknown_subsystems() int {
	return r.unknown_cnt
}

// replaces_safety reports whether this HealthReport substitutes for safety supervision (always false).
pub fn (r &HealthReport) replaces_safety() bool {
	return false
}

// subsystem_at returns an independent owned clone of the SubsystemHealth at index (avoids !&R heap-promotion).
pub fn (r &HealthReport) subsystem_at(index int) !SubsystemHealth {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized health report')
	}
	if index < 0 || index >= r.subsystems.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'subsystem index out of bounds')
	}
	return r.subsystems[index].clone()
}

// diagnostic_at returns an independent owned clone of the Diagnostic at index (avoids !&R heap-promotion).
pub fn (r &HealthReport) diagnostic_at(index int) !Diagnostic {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized health report')
	}
	if index < 0 || index >= r.diagnostics.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'diagnostic index out of bounds')
	}
	return r.diagnostics[index].clone()
}

// destroy releases owned subsystems, diagnostics, and strings idempotently under -gc none.
pub fn (mut r HealthReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	for i := 0; i < r.subsystems.len; i++ {
		r.subsystems[i].destroy()
	}
	for i := 0; i < r.diagnostics.len; i++ {
		r.diagnostics[i].destroy()
	}
	unsafe {
		r.subsystems.free()
		r.diagnostics.free()
	}
	if r.robot_id_val != '' {
		unsafe { r.robot_id_val.free() }
	}
	r = HealthReport{}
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
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether c is initialized and not destroyed.
pub fn (c &Collector) is_valid() bool {
	return c.state != unsafe { nil }
}

// register_subsystem registers a monitored subsystem initially in .unknown state.
pub fn (mut c Collector) register_subsystem(name string) ! {
	_ = name
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// record_diagnostic redacts detail via observe.RedactorRef, stores the correlated Diagnostic entry,
// and escalates the registered subsystem's health state (.critical -> .faulty, .error -> .degraded).
pub fn (mut c Collector) record_diagnostic(input DiagnosticInput) ! {
	input.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// record_subsystem_health updates a registered non-sensor subsystem's observed iot.health.HealthState directly.
pub fn (mut c Collector) record_subsystem_health(subsystem string, st health.HealthState, observed_at provenance.SampleTime, qual quality.Quality) ! {
	_ = subsystem
	_ = st
	_ = observed_at
	_ = qual
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// record_sensor_frame updates a registered subsystem's observed health and freshness from a robotics.SensorFrame.
pub fn (mut c Collector) record_sensor_frame(subsystem string, frame &robotics.SensorFrame) ! {
	_ = subsystem
	_ = frame
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// record_calibrated_frame updates a registered subsystem's health from a sensors.CalibratedFrame (degrading on expired calibration).
pub fn (mut c Collector) record_calibrated_frame(subsystem string, frame &sensors.CalibratedFrame) ! {
	_ = subsystem
	_ = frame
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// collect produces a read-only HealthReport at timestamp now, evaluating stale and unknown subsystems conservatively.
pub fn (mut c Collector) collect(now provenance.SampleTime) !HealthReport {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
