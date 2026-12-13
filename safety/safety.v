// Module safety implements the V6 `robotics.safety` surface: a fail-closed
// observation and policy-audit interface toward independent safety supervisors
// (SafetyObserver, SafetyStatus, SafetyDecision, SafetyDiagnostic) composing
// capability-authenticated supervisor ingestion, security.policy.authorize,
// and tamper-evident security.AuditLog with zero bypass and explicit
// non-controller boundaries.
// Layer 5: imports robotics, robotics.world.
module safety

import base.errors
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.world
import security
import security.capabilities
import security.policy
import state
import sync
import time

// Disjoint stable error codes for module robotics.safety (221400..221499).
pub const err_invalid_config = 221401
pub const err_uninitialized = 221402
pub const err_invalid_input = 221403
pub const err_clock_domain_mismatch = 221404
pub const err_non_monotonic_time = 221405
pub const err_fault_latched = 221406
pub const err_audit_failed = 221407
pub const err_limit_exceeded = 221408
pub const err_unauthorized = 221409
pub const err_not_implemented = 221499

// Capability rights required for supervisor status ingestion and latched-fault reset.
pub const right_supervisor_write = capabilities.right_write
pub const right_supervisor_reset = capabilities.right_exec

fn is_valid_safety_segment(s string) bool {
	if s == '' || s == '.' || s == '..' {
		return false
	}
	for i := 0; i < s.len; i++ {
		b := s[i]
		is_alpha := (b >= `A` && b <= `Z`) || (b >= `a` && b <= `z`)
		is_digit := b >= `0` && b <= `9`
		is_sym := b == `_` || b == `-` || b == `.`
		if !is_alpha && !is_digit && !is_sym {
			return false
		}
	}
	return true
}

// scope_for_supervisor constructs the canonical capability scope /robotics/safety/<tenant_id>.
pub fn scope_for_supervisor(tenant_id string) !string {
	if !is_valid_safety_segment(tenant_id) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid safety tenant_id segment')
	}
	return '/robotics/safety/${tenant_id}'
}

// is_safety_critical_controller reports whether robotics.safety implements a safety-critical controller (always false).
pub fn is_safety_critical_controller() bool {
	return false
}

// allows_policy_bypass reports whether safety decisions can bypass security.policy or supervisor status (always false).
pub fn allows_policy_bypass() bool {
	return false
}

// certifies_iso10218 reports whether robotics.safety claims ISO 10218 functional safety certification (always false).
pub fn certifies_iso10218() bool {
	return false
}

// SafetyState classifies observed independent supervisor state, failing closed on .unset or .unknown_fail_closed.
pub enum SafetyState {
	unset
	unknown_fail_closed
	nominal_observed
	reduced_speed_advised
	stop_required
	fault_latched
}

// SupervisorOrigin identifies the independent external authority reporting SafetyStatus. Zero value .unset fails closed.
pub enum SupervisorOrigin {
	unset
	independent_plc
	external_safety_relay
	certified_watchdog
	simulation_supervisor
}

// SafetyStatusSpec supplies borrowed parameters from an independent safety supervisor.
pub struct SafetyStatusSpec {
pub:
	supervisor_id string
	origin        SupervisorOrigin
	state         SafetyState
	observed_at   provenance.SampleTime
	max_age       time.Duration
	quality       quality.Quality
	estop_engaged bool
	reason_code   string
}

// validate enforces non-empty supervisor_id/reason_code, non-unset origin/state, valid time/quality, and positive max_age.
pub fn (s SafetyStatusSpec) validate() ! {
	if s.supervisor_id == '' || s.origin == .unset || s.state == .unset || !s.observed_at.is_valid()
		|| i64(s.max_age) <= 0 || !s.quality.is_valid() || s.reason_code == '' {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid safety status spec')
	}
}

// SafetyStatus is an owned fail-closed observation of an independent safety supervisor.
// Call destroy() idempotently under -gc none.
pub struct SafetyStatus {
mut:
	sup_id_val  string
	origin_val  SupervisorOrigin
	state_val   SafetyState
	obs_at      provenance.SampleTime
	max_age_val time.Duration
	qual_val    quality.Quality
	estop_val   bool
	reason_val  string
	initialized bool
}

// new_safety_status validates spec and clones its owned identifiers (coercing estop_engaged to non-permissive state).
pub fn new_safety_status(spec SafetyStatusSpec) !SafetyStatus {
	spec.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether st is initialized and not destroyed.
pub fn (st &SafetyStatus) is_valid() bool {
	return st.initialized
}

// supervisor_id returns a borrowed view of st's independent supervisor identifier.
pub fn (st &SafetyStatus) supervisor_id() string {
	return st.sup_id_val
}

// origin returns st's SupervisorOrigin.
pub fn (st &SafetyStatus) origin() SupervisorOrigin {
	return st.origin_val
}

// state returns st's SafetyState.
pub fn (st &SafetyStatus) state() SafetyState {
	return st.state_val
}

// observed_at returns st's SampleTime.
pub fn (st &SafetyStatus) observed_at() provenance.SampleTime {
	return st.obs_at
}

// estop_engaged reports whether an emergency stop was observed engaged.
pub fn (st &SafetyStatus) estop_engaged() bool {
	return st.estop_val
}

// reason_code returns a borrowed view of st's diagnostic reason code.
pub fn (st &SafetyStatus) reason_code() string {
	return st.reason_val
}

// evaluate_at re-evaluates st at timestamp now using effective_max_age = st.max_age:
// - .stop_required, .fault_latched, and estop_engaged states are preserved (never erased to .unknown_fail_closed).
// - .nominal_observed or .reduced_speed_advised downgrade fail-closed to .unknown_fail_closed when stale or non-nominal quality.
pub fn (st &SafetyStatus) evaluate_at(now provenance.SampleTime) !SafetyStatus {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_permissive_at reports true ONLY if st is fresh at now, nominal quality, !estop_engaged, and .nominal_observed.
pub fn (st &SafetyStatus) is_permissive_at(now provenance.SampleTime) !bool {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of st.
pub fn (st &SafetyStatus) clone() SafetyStatus {
	return SafetyStatus{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut st SafetyStatus) destroy() {
	if !st.initialized {
		return
	}
	st.initialized = false
	if st.sup_id_val != '' {
		unsafe { st.sup_id_val.free() }
	}
	if st.reason_val != '' {
		unsafe { st.reason_val.free() }
	}
	st = SafetyStatus{}
}

// SafetyDiagnostic records an audited, redacted safety-observation reason without any bypass capability.
// Call destroy() idempotently under -gc none.
pub struct SafetyDiagnostic {
mut:
	code_val     string
	source_val   string
	state_val    SafetyState
	reason_val   string
	obs_at       provenance.SampleTime
	audit_seq_v  u64
	redacted_val bool
	initialized  bool
}

// code returns a borrowed view of d's diagnostic code.
pub fn (d &SafetyDiagnostic) code() string {
	return d.code_val
}

// reason returns a borrowed view of d's redacted diagnostic reason.
pub fn (d &SafetyDiagnostic) reason() string {
	return d.reason_val
}

// audit_seq returns the hash-chained security.AuditLog sequence number for d.
pub fn (d &SafetyDiagnostic) audit_seq() u64 {
	return d.audit_seq_v
}

// clone returns an independent owned copy of d.
pub fn (d &SafetyDiagnostic) clone() SafetyDiagnostic {
	if !d.initialized {
		return SafetyDiagnostic{}
	}
	return SafetyDiagnostic{
		code_val:     d.code_val.clone()
		source_val:   d.source_val.clone()
		state_val:    d.state_val
		reason_val:   d.reason_val.clone()
		obs_at:       d.obs_at
		audit_seq_v:  d.audit_seq_v
		redacted_val: d.redacted_val
		initialized:  true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut d SafetyDiagnostic) destroy() {
	if !d.initialized {
		return
	}
	d.initialized = false
	if d.code_val != '' {
		unsafe { d.code_val.free() }
	}
	if d.source_val != '' {
		unsafe { d.source_val.free() }
	}
	if d.reason_val != '' {
		unsafe { d.reason_val.free() }
	}
	d = SafetyDiagnostic{}
}

// SafetyDecision combines evaluated SafetyStatus, security.policy Decision, world revision, and audited diagnostic.
// Single owner; call destroy() idempotently under -gc none.
pub struct SafetyDecision {
mut:
	world_rev_val state.Revision
	allowed_val   bool
	initialized   bool
	status_val    SafetyStatus
	policy_dec    security.Decision
	diag_val      SafetyDiagnostic
}

// is_valid reports whether sd is initialized and not destroyed.
pub fn (sd &SafetyDecision) is_valid() bool {
	return sd.initialized
}

// is_allowed reports whether BOTH independent supervisor status, fresh localized world, and security.policy allowed the action.
pub fn (sd &SafetyDecision) is_allowed() bool {
	return sd.initialized && sd.allowed_val
}

// status_ref returns a borrowed pointer to sd's evaluated SafetyStatus.
pub fn (sd &SafetyDecision) status_ref() &SafetyStatus {
	return &sd.status_val
}

// policy_decision_allowed reports whether the underlying security.policy.authorize call returned allow.
pub fn (sd &SafetyDecision) policy_decision_allowed() bool {
	return sd.initialized && sd.policy_dec.is_allowed()
}

// diagnostic_ref returns a borrowed pointer to sd's SafetyDiagnostic.
pub fn (sd &SafetyDecision) diagnostic_ref() &SafetyDiagnostic {
	return &sd.diag_val
}

// destroy releases owned status, security.Decision, and diagnostic idempotently under -gc none.
pub fn (mut sd SafetyDecision) destroy() {
	if !sd.initialized {
		return
	}
	sd.initialized = false
	sd.status_val.destroy()
	sd.policy_dec.destroy()
	sd.diag_val.destroy()
	sd = SafetyDecision{}
}

// SupervisorConfig configures SafetyObserver freshness ceilings (effective max age = min(status.max_age, max_status_age)),
// bound CapabilityRegistry for authenticated supervisor ingestion/reset, bound PolicySet, AuditLog, clock (used for
// security.policy expiry & audit timestamps), and redactor. Zero value fails validate().
pub struct SupervisorConfig {
pub:
	tenant_id           string
	supervisor_scope    string
	max_status_age      time.Duration
	max_world_age       time.Duration
	max_diagnostics     int
	capability_registry &capabilities.CapabilityRegistry = unsafe { nil }
	policy_set          &policy.PolicySet                = unsafe { nil }
	audit_config        security.AuditConfig
	clock               observe.ClockRef
	redactor            observe.RedactorRef
}

// validate enforces tenant_id, exact canonical supervisor_scope == /robotics/safety/<tenant_id>, positive ceilings,
// valid bound CapabilityRegistry, PolicySet, AuditConfig, ClockRef, and RedactorRef.
pub fn (c SupervisorConfig) validate() ! {
	if !is_valid_safety_segment(c.tenant_id) || !security.is_canonical_path(c.supervisor_scope)
		|| i64(c.max_status_age) <= 0 || i64(c.max_world_age) < 0 || c.max_diagnostics <= 0
		|| c.capability_registry == unsafe { nil } || !c.capability_registry.is_valid()
		|| c.policy_set == unsafe { nil } || !c.policy_set.is_valid() || !c.clock.is_valid()
		|| !c.redactor.is_valid() {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid safety supervisor config')
	}
	prefix := '/robotics/safety/'
	if c.supervisor_scope.len != prefix.len + c.tenant_id.len
		|| !c.supervisor_scope.starts_with(prefix) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'supervisor_scope must equal /robotics/safety/<tenant_id>')
	}
	for i := 0; i < c.tenant_id.len; i++ {
		if c.supervisor_scope[prefix.len + i] != c.tenant_id[i] {
			return errors.new_literal(err_invalid_config, .invalid_input, 'supervisor_scope tenant mismatch')
		}
	}
	c.audit_config.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid safety audit config')
	}
}

struct ObserverState {
	cfg SupervisorConfig
mut:
	mtx         sync.Mutex
	has_status  bool
	latched     bool
	latest      SafetyStatus
	audit_log   security.AuditLog
	audit_count u64
	diagnostics []SafetyDiagnostic
}

// SafetyObserver is a mutex-guarded fail-closed observer over an independent safety supervisor and security.policy.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct SafetyObserver {
mut:
	state &ObserverState = unsafe { nil }
}

// new_safety_observer allocates a SafetyObserver initially in fail-closed .unknown_fail_closed state.
pub fn new_safety_observer(cfg SupervisorConfig) !SafetyObserver {
	cfg.validate()!
	_ = robotics.version
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether o is initialized and not destroyed.
pub fn (o &SafetyObserver) is_valid() bool {
	return o.state != unsafe { nil }
}

// ingest_supervisor_status verifies right_supervisor_write capability and records a monotonic SafetyStatus (latching .fault_latched).
pub fn (mut o SafetyObserver) ingest_supervisor_status(tok capabilities.CapabilityToken, st &SafetyStatus) ! {
	_ = tok
	_ = st
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// reset_latched_fault verifies right_supervisor_reset capability and clears a latched fault only upon a newer verified supervisor status.
pub fn (mut o SafetyObserver) reset_latched_fault(tok capabilities.CapabilityToken, st &SafetyStatus) ! {
	_ = tok
	_ = st
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// status evaluates current supervisor status at now using min(status.max_age, cfg.max_status_age), returning .unknown_fail_closed if unobserved or stale.
pub fn (mut o SafetyObserver) status(now provenance.SampleTime) !SafetyStatus {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// evaluate_action audits and combines independent supervisor status, fresh localized world, and security.policy.authorize.
pub fn (mut o SafetyObserver) evaluate_action(req &policy.PolicyRequest, snap &world.WorldSnapshot, now provenance.SampleTime) !SafetyDecision {
	_ = req
	_ = snap
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// diagnostic_count returns the number of retained audited SafetyDiagnostic entries.
pub fn (mut o SafetyObserver) diagnostic_count() int {
	if o.state == unsafe { nil } {
		return 0
	}
	o.state.mtx.lock()
	n := o.state.diagnostics.len
	o.state.mtx.unlock()
	return n
}

// diagnostic_at returns an independent owned clone of the SafetyDiagnostic at index.
pub fn (mut o SafetyObserver) diagnostic_at(index int) !SafetyDiagnostic {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// verify_audit_chain verifies tamper-evident SHA-256 hash chaining over all recorded safety audit entries.
pub fn (mut o SafetyObserver) verify_audit_chain() !int {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

fn destroy_observer_state(mut st ObserverState) {
	if st.has_status {
		st.latest.destroy()
	}
	for i := 0; i < st.diagnostics.len; i++ {
		st.diagnostics[i].destroy()
	}
	unsafe { st.diagnostics.free() }
	st.audit_log.destroy()
	if st.cfg.tenant_id != '' {
		unsafe { st.cfg.tenant_id.free() }
	}
	if st.cfg.supervisor_scope != '' {
		unsafe { st.cfg.supervisor_scope.free() }
	}
	st.mtx.destroy()
}

// destroy releases owned status, diagnostics, AuditLog, owned config strings, mutex, and heap state idempotently under -gc none.
// Does NOT destroy borrowed CapabilityRegistry or PolicySet.
pub fn (mut o SafetyObserver) destroy() {
	if o.state == unsafe { nil } {
		return
	}
	o.state.mtx.lock()
	o.state.mtx.unlock()
	destroy_observer_state(mut o.state)
	unsafe { free(o.state) }
	o.state = unsafe { nil }
}
