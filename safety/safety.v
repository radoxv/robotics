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

struct SafetyStatusState {
mut:
	sup_id_val  string
	origin_val  SupervisorOrigin
	state_val   SafetyState
	obs_at      provenance.SampleTime
	max_age_val time.Duration
	qual_val    quality.Quality
	estop_val   bool
	reason_val  string
}

fn clone_owned_str(s string) string {
	return if s == '' { '' } else { s.clone() }
}

// SafetyStatus is an owned fail-closed observation of an independent safety supervisor.
// Call destroy() idempotently under -gc none.
pub struct SafetyStatus {
mut:
	state &SafetyStatusState = unsafe { nil }
}

// new_safety_status validates spec and clones its owned identifiers (coercing estop_engaged to non-permissive state).
pub fn new_safety_status(spec SafetyStatusSpec) !SafetyStatus {
	spec.validate()!
	mut st_val := spec.state
	if spec.estop_engaged && (st_val == .nominal_observed || st_val == .reduced_speed_advised) {
		st_val = .stop_required
	}
	return SafetyStatus{
		state: &SafetyStatusState{
			sup_id_val:  clone_owned_str(spec.supervisor_id)
			origin_val:  spec.origin
			state_val:   st_val
			obs_at:      spec.observed_at
			max_age_val: spec.max_age
			qual_val:    spec.quality
			estop_val:   spec.estop_engaged
			reason_val:  clone_owned_str(spec.reason_code)
		}
	}
}

// is_valid reports whether st is initialized and not destroyed.
pub fn (st &SafetyStatus) is_valid() bool {
	return st.state != unsafe { nil }
}

// supervisor_id returns a borrowed view of st's independent supervisor identifier.
pub fn (st &SafetyStatus) supervisor_id() string {
	if st.state == unsafe { nil } {
		return ''
	}
	return st.state.sup_id_val
}

// origin returns st's SupervisorOrigin.
pub fn (st &SafetyStatus) origin() SupervisorOrigin {
	if st.state == unsafe { nil } {
		return .unset
	}
	return st.state.origin_val
}

// state returns st's SafetyState.
pub fn (st &SafetyStatus) state() SafetyState {
	if st.state == unsafe { nil } {
		return .unset
	}
	return st.state.state_val
}

// observed_at returns st's SampleTime.
pub fn (st &SafetyStatus) observed_at() provenance.SampleTime {
	if st.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return st.state.obs_at
}

// estop_engaged reports whether an emergency stop was observed engaged.
pub fn (st &SafetyStatus) estop_engaged() bool {
	if st.state == unsafe { nil } {
		return false
	}
	return st.state.estop_val
}

// reason_code returns a borrowed view of st's diagnostic reason code.
pub fn (st &SafetyStatus) reason_code() string {
	if st.state == unsafe { nil } {
		return ''
	}
	return st.state.reason_val
}

fn evaluate_status_with_max_age(st &SafetyStatus, now provenance.SampleTime, effective_max_age time.Duration) !SafetyStatus {
	if st.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety status')
	}
	if !now.is_valid() || i64(effective_max_age) <= 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid safety evaluation timestamp or max_age')
	}
	if !st.state.obs_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in safety evaluation')
	}
	mut is_stale := false
	if age := st.state.obs_at.age_at(now) {
		is_stale = i64(age) > i64(effective_max_age)
	} else {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_clock_domain_mismatch {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in safety evaluation')
		}
		if code == provenance.err_overflow {
			is_stale = true
		} else {
			return errors.new_literal(err_invalid_input, .invalid_input, 'safety status timestamp exceeds now')
		}
	}
	if st.state.state_val == .stop_required || st.state.state_val == .fault_latched
		|| st.state.estop_val {
		mut out := st.clone()
		out.state.max_age_val = effective_max_age
		return out
	}
	if is_stale || !st.state.qual_val.is_nominal() {
		q := if is_stale {
			quality.stale(.expired) or {
				errors.destroy_error(err)
				st.state.qual_val
			}
		} else {
			st.state.qual_val
		}
		return SafetyStatus{
			state: &SafetyStatusState{
				sup_id_val:  clone_owned_str(st.state.sup_id_val)
				origin_val:  st.state.origin_val
				state_val:   .unknown_fail_closed
				obs_at:      st.state.obs_at
				max_age_val: effective_max_age
				qual_val:    q
				estop_val:   st.state.estop_val
				reason_val:  clone_owned_str('stale_or_non_nominal_fail_closed')
			}
		}
	}
	mut out := st.clone()
	out.state.max_age_val = effective_max_age
	return out
}

// evaluate_at re-evaluates st at timestamp now using effective_max_age = st.max_age:
// - .stop_required, .fault_latched, and estop_engaged states are preserved (never erased to .unknown_fail_closed).
// - .nominal_observed or .reduced_speed_advised downgrade fail-closed to .unknown_fail_closed when stale or non-nominal quality.
pub fn (st &SafetyStatus) evaluate_at(now provenance.SampleTime) !SafetyStatus {
	if st.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety status')
	}
	return evaluate_status_with_max_age(st, now, st.state.max_age_val)
}

// is_permissive_at reports true ONLY if st is fresh at now, nominal quality, !estop_engaged, and .nominal_observed.
pub fn (st &SafetyStatus) is_permissive_at(now provenance.SampleTime) !bool {
	mut ev := st.evaluate_at(now)!
	res := ev.state() == .nominal_observed && !ev.estop_engaged()
		&& ev.state.qual_val.is_nominal()
	ev.destroy()
	return res
}

// clone returns an independent owned copy of st.
pub fn (st &SafetyStatus) clone() SafetyStatus {
	if st.state == unsafe { nil } {
		return SafetyStatus{}
	}
	return SafetyStatus{
		state: &SafetyStatusState{
			sup_id_val:  clone_owned_str(st.state.sup_id_val)
			origin_val:  st.state.origin_val
			state_val:   st.state.state_val
			obs_at:      st.state.obs_at
			max_age_val: st.state.max_age_val
			qual_val:    st.state.qual_val
			estop_val:   st.state.estop_val
			reason_val:  clone_owned_str(st.state.reason_val)
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut st SafetyStatus) destroy() {
	if st.state == unsafe { nil } {
		return
	}
	mut s := st.state
	st.state = unsafe { nil }
	if s.sup_id_val != '' {
		unsafe { s.sup_id_val.free() }
	}
	if s.reason_val != '' {
		unsafe { s.reason_val.free() }
	}
	unsafe { free(s) }
}

struct SafetyDiagnosticState {
mut:
	code_val     string
	source_val   string
	state_val    SafetyState
	reason_val   string
	obs_at       provenance.SampleTime
	audit_seq_v  u64
	redacted_val bool
}

// SafetyDiagnostic records an audited, redacted safety-observation reason without any bypass capability.
// Call destroy() idempotently under -gc none.
pub struct SafetyDiagnostic {
mut:
	state &SafetyDiagnosticState = unsafe { nil }
}

// code returns a borrowed view of d's diagnostic code.
pub fn (d &SafetyDiagnostic) code() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.code_val
}

// reason returns a borrowed view of d's redacted diagnostic reason.
pub fn (d &SafetyDiagnostic) reason() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.reason_val
}

// audit_seq returns the hash-chained security.AuditLog sequence number for d.
pub fn (d &SafetyDiagnostic) audit_seq() u64 {
	if d.state == unsafe { nil } {
		return 0
	}
	return d.state.audit_seq_v
}

// clone returns an independent owned copy of d.
pub fn (d &SafetyDiagnostic) clone() SafetyDiagnostic {
	if d.state == unsafe { nil } {
		return SafetyDiagnostic{}
	}
	return SafetyDiagnostic{
		state: &SafetyDiagnosticState{
			code_val:     clone_owned_str(d.state.code_val)
			source_val:   clone_owned_str(d.state.source_val)
			state_val:    d.state.state_val
			reason_val:   clone_owned_str(d.state.reason_val)
			obs_at:       d.state.obs_at
			audit_seq_v:  d.state.audit_seq_v
			redacted_val: d.state.redacted_val
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut d SafetyDiagnostic) destroy() {
	if d.state == unsafe { nil } {
		return
	}
	mut s := d.state
	d.state = unsafe { nil }
	if s.code_val != '' {
		unsafe { s.code_val.free() }
	}
	if s.source_val != '' {
		unsafe { s.source_val.free() }
	}
	if s.reason_val != '' {
		unsafe { s.reason_val.free() }
	}
	unsafe { free(s) }
}

struct SafetyDecisionState {
mut:
	world_rev_val state.Revision
	allowed_val   bool
	status_val    SafetyStatus
	policy_dec    security.Decision
	diag_val      SafetyDiagnostic
}

// SafetyDecision combines evaluated SafetyStatus, security.policy Decision, world revision, and audited diagnostic.
// Single owner; call destroy() idempotently under -gc none.
pub struct SafetyDecision {
mut:
	state &SafetyDecisionState = unsafe { nil }
}

// is_valid reports whether sd is initialized and not destroyed.
pub fn (sd &SafetyDecision) is_valid() bool {
	return sd.state != unsafe { nil }
}

// is_allowed reports whether BOTH independent supervisor status, fresh localized world, and security.policy allowed the action.
pub fn (sd &SafetyDecision) is_allowed() bool {
	return sd.state != unsafe { nil } && sd.state.allowed_val
}

// status_ref returns a borrowed pointer to sd's evaluated SafetyStatus.
pub fn (sd &SafetyDecision) status_ref() &SafetyStatus {
	if sd.state == unsafe { nil } {
		return unsafe { &SafetyStatus(nil) }
	}
	return &sd.state.status_val
}

// policy_decision_allowed reports whether the underlying security.policy.authorize call returned allow.
pub fn (sd &SafetyDecision) policy_decision_allowed() bool {
	return sd.state != unsafe { nil } && sd.state.policy_dec.is_allowed()
}

// diagnostic_ref returns a borrowed pointer to sd's SafetyDiagnostic.
pub fn (sd &SafetyDecision) diagnostic_ref() &SafetyDiagnostic {
	if sd.state == unsafe { nil } {
		return unsafe { &SafetyDiagnostic(nil) }
	}
	return &sd.state.diag_val
}

// destroy releases owned status, security.Decision, and diagnostic idempotently under -gc none.
pub fn (mut sd SafetyDecision) destroy() {
	if sd.state == unsafe { nil } {
		return
	}
	mut s := sd.state
	sd.state = unsafe { nil }
	s.status_val.destroy()
	s.policy_dec.destroy()
	s.diag_val.destroy()
	unsafe { free(s) }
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
mut:
	cfg         SupervisorConfig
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
	audit_log := security.new_audit_log(cfg.audit_config) or {
		cat := errors.category_of(err)
		errors.destroy_error(err)
		if cat == .invalid_input {
			return errors.new_literal(err_invalid_config, .invalid_input, 'invalid safety audit config')
		}
		return errors.new_literal(err_audit_failed, .corrupt, 'failed to initialize safety audit log')
	}
	init_cap := if cfg.max_diagnostics < 64 { cfg.max_diagnostics } else { 64 }
	mut diags := []SafetyDiagnostic{cap: init_cap}
	unsafe { diags.flags.set(.noslices) }
	mut st := &ObserverState{
		cfg:         SupervisorConfig{
			tenant_id:           clone_owned_str(cfg.tenant_id)
			supervisor_scope:    clone_owned_str(cfg.supervisor_scope)
			max_status_age:      cfg.max_status_age
			max_world_age:       cfg.max_world_age
			max_diagnostics:     cfg.max_diagnostics
			capability_registry: cfg.capability_registry
			policy_set:          cfg.policy_set
			audit_config:        cfg.audit_config
			clock:               cfg.clock
			redactor:            cfg.redactor
		}
		audit_log:   audit_log
		diagnostics: diags
	}
	st.mtx.init()
	return SafetyObserver{
		state: st
	}
}

// is_valid reports whether o is initialized and not destroyed.
pub fn (o &SafetyObserver) is_valid() bool {
	return o.state != unsafe { nil }
}

fn state_restrictiveness(st &SafetyStatus) int {
	if st == unsafe { nil } || st.state == unsafe { nil } {
		return 0
	}
	if st.state.state_val == .fault_latched {
		return 5
	}
	if st.state.estop_val || st.state.state_val == .stop_required {
		return 4
	}
	if st.state.state_val == .unknown_fail_closed || !st.state.qual_val.is_nominal() {
		return 3
	}
	if st.state.state_val == .reduced_speed_advised {
		return 2
	}
	if st.state.state_val == .nominal_observed {
		return 1
	}
	return 0
}

// ingest_supervisor_status verifies right_supervisor_write capability and records a monotonic SafetyStatus (latching .fault_latched).
pub fn (mut o SafetyObserver) ingest_supervisor_status(tok capabilities.CapabilityToken, st &SafetyStatus) ! {
	if o.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety observer')
	}
	if st == unsafe { nil } || !st.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid safety status')
	}
	o.state.mtx.lock()
	defer {
		o.state.mtx.unlock()
	}
	o.state.cfg.capability_registry.check(tok, right_supervisor_write, o.state.cfg.supervisor_scope) or {
		errors.destroy_error(err)
		return errors.new_literal(err_unauthorized, .conflict, 'unauthorized supervisor status ingest')
	}
	if o.state.latched {
		return errors.new_literal(err_fault_latched, .conflict, 'supervisor fault is latched; explicit reset required')
	}
	if o.state.has_status {
		if !st.state.obs_at.same_domain(o.state.latest.state.obs_at) {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in supervisor status ingest')
		}
		cmp := st.state.obs_at.compare_in_domain(o.state.latest.state.obs_at) or {
			errors.destroy_error(err)
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in supervisor status ingest')
		}
		if cmp < 0 {
			return errors.new_literal(err_non_monotonic_time, .conflict, 'non-monotonic supervisor status timestamp')
		}
		if cmp == 0 {
			new_rank := state_restrictiveness(st)
			cur_rank := state_restrictiveness(&o.state.latest)
			if new_rank < cur_rank {
				return errors.new_literal(err_non_monotonic_time, .conflict, 'equal-timestamp supervisor status cannot relax restrictive state')
			}
			if new_rank == cur_rank
				&& i64(st.state.max_age_val) > i64(o.state.latest.state.max_age_val) {
				return errors.new_literal(err_non_monotonic_time, .conflict, 'equal-timestamp supervisor status cannot extend max_age')
			}
		}
	}
	cloned := st.clone()
	if o.state.has_status {
		o.state.latest.destroy()
	}
	o.state.latest = cloned
	o.state.has_status = true
	o.state.latched = cloned.state() == .fault_latched
}

// reset_latched_fault verifies right_supervisor_reset capability and clears a latched fault only upon a newer verified supervisor status.
pub fn (mut o SafetyObserver) reset_latched_fault(tok capabilities.CapabilityToken, st &SafetyStatus) ! {
	if o.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety observer')
	}
	if st == unsafe { nil } || !st.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid reset safety status')
	}
	o.state.mtx.lock()
	defer {
		o.state.mtx.unlock()
	}
	o.state.cfg.capability_registry.check(tok, right_supervisor_reset, o.state.cfg.supervisor_scope) or {
		errors.destroy_error(err)
		return errors.new_literal(err_unauthorized, .conflict, 'unauthorized supervisor fault reset')
	}
	if !o.state.latched || !o.state.has_status {
		return errors.new_literal(err_invalid_input, .invalid_input, 'no latched fault to reset')
	}
	if st.state() == .fault_latched || st.state() == .unset {
		return errors.new_literal(err_invalid_input, .invalid_input, 'cannot reset latched fault with fault_latched or unset status')
	}
	if !st.state.obs_at.same_domain(o.state.latest.state.obs_at) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in fault reset')
	}
	cmp := st.state.obs_at.compare_in_domain(o.state.latest.state.obs_at) or {
		errors.destroy_error(err)
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in fault reset')
	}
	if cmp <= 0 {
		return errors.new_literal(err_non_monotonic_time, .conflict, 'fault reset status timestamp must be strictly newer')
	}
	cloned := st.clone()
	o.state.latest.destroy()
	o.state.latest = cloned
	o.state.latched = false
}

fn current_status_locked(st &ObserverState, now provenance.SampleTime) !SafetyStatus {
	if !st.has_status {
		q := quality.unknown(.no_data) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'failed to construct unknown quality')
		}
		return SafetyStatus{
			state: &SafetyStatusState{
				sup_id_val:  clone_owned_str('unobserved')
				origin_val:  .certified_watchdog
				state_val:   .unknown_fail_closed
				obs_at:      now
				max_age_val: st.cfg.max_status_age
				qual_val:    q
				estop_val:   false
				reason_val:  clone_owned_str('supervisor_unobserved')
			}
		}
	}
	eff_max := if i64(st.latest.state.max_age_val) < i64(st.cfg.max_status_age) {
		st.latest.state.max_age_val
	} else {
		st.cfg.max_status_age
	}
	return evaluate_status_with_max_age(&st.latest, now, eff_max)
}

// status evaluates current supervisor status at now using min(status.max_age, cfg.max_status_age), returning .unknown_fail_closed if unobserved or stale.
pub fn (mut o SafetyObserver) status(now provenance.SampleTime) !SafetyStatus {
	if o.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety observer')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid safety status evaluation time')
	}
	o.state.mtx.lock()
	defer {
		o.state.mtx.unlock()
	}
	return current_status_locked(o.state, now)
}

// evaluate_action audits and combines independent supervisor status, fresh localized world, and security.policy.authorize.
pub fn (mut o SafetyObserver) evaluate_action(req &policy.PolicyRequest, snap &world.WorldSnapshot, now provenance.SampleTime) !SafetyDecision {
	if o.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety observer')
	}
	if req == unsafe { nil } || snap == unsafe { nil } || !snap.is_valid() || !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid safety action evaluation input')
	}
	req.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid policy request')
	}
	if req.principal.tenant_id != o.state.cfg.tenant_id {
		return errors.new_literal(err_invalid_input, .invalid_input, 'policy request tenant mismatch')
	}
	o.state.mtx.lock()
	mut ev_box := [current_status_locked(o.state, now) or {
		o.state.mtx.unlock()
		return err
	}]
	ps := o.state.cfg.policy_set
	clk := o.state.cfg.clock
	red := o.state.cfg.redactor
	max_world_age := o.state.cfg.max_world_age
	mut max_bytes := o.state.cfg.audit_config.max_detail_bytes
	o.state.mtx.unlock()
	defer {
		ev_box[0].destroy()
		unsafe { ev_box.free() }
	}
	mut world_fresh := false
	if wf := snap.is_fresh_at(now, max_world_age) {
		world_fresh = wf
	} else {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == world.err_clock_domain_mismatch || code == provenance.err_clock_domain_mismatch {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in world snapshot')
		}
		world_fresh = false
	}
	world_ok := world_fresh && snap.localization_state() == .tracking
	mut pdec := policy.authorize(ps, req, clk) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'policy evaluation failed')
	}
	mut pdec_owned := true
	defer {
		if pdec_owned {
			pdec.destroy()
		}
	}
	sup_permissive := ev_box[0].state() == .nominal_observed && !ev_box[0].estop_engaged()
		&& ev_box[0].state.qual_val.is_nominal()
	allowed := sup_permissive && world_ok && pdec.is_allowed()

	mut diag_code := 'allowed'
	mut raw_reason := 'supervisor nominal, world fresh/localized, policy allow'
	mut raw_reason_owned := false
	defer {
		if raw_reason_owned && raw_reason != '' {
			unsafe { raw_reason.free() }
		}
	}
	if ev_box[0].estop_engaged() {
		diag_code = 'estop_engaged'
		raw_reason = 'estop_engaged: ${ev_box[0].reason_code()}'
		raw_reason_owned = true
	} else if !sup_permissive {
		diag_code = 'supervisor_not_nominal'
		raw_reason = 'supervisor_not_nominal: ${ev_box[0].reason_code()}'
		raw_reason_owned = true
	} else if !world_ok {
		diag_code = 'world_stale_or_unlocalized'
		raw_reason = 'world_stale_or_unlocalized'
	} else if !pdec.is_allowed() {
		diag_code = 'policy_denied'
		if pdec.matched_rule_id != '' {
			raw_reason = 'policy_denied: ${pdec.matched_rule_id}'
			raw_reason_owned = true
		} else {
			raw_reason = 'policy_denied'
		}
	}

	if max_bytes <= 0 {
		max_bytes = 256
	}
	sanitized_reason, was_redacted := red.sanitize_text(raw_reason, max_bytes, .truncate) or {
		errors.destroy_error(err)
		return errors.new_literal(err_audit_failed, .corrupt, 'failed to redact safety diagnostic reason')
	}
	mut reason_owned := true
	defer {
		if reason_owned && sanitized_reason != '' {
			unsafe { sanitized_reason.free() }
		}
	}

	o.state.mtx.lock()
	defer {
		o.state.mtx.unlock()
	}
	seq := o.state.audit_log.append(security.AuditEventInput{
		severity:      if allowed {
			security.AuditSeverity.info
		} else {
			security.AuditSeverity.warning
		}
		category:      'robotics.safety'
		actor_subject: req.principal.subject
		tenant_id:     req.principal.tenant_id
		action:        req.action.verb
		resource:      req.resource.path
		outcome:       if allowed {
			security.DecisionEffect.allow
		} else {
			security.DecisionEffect.deny
		}
		detail:        sanitized_reason
	}) or {
		errors.destroy_error(err)
		return errors.new_literal(err_audit_failed, .corrupt, 'safety audit log append failed')
	}
	o.state.audit_count = seq

	diag_code_copy := clone_owned_str(diag_code)
	sup_id_copy := clone_owned_str(ev_box[0].supervisor_id())
	diag_obs_at := ev_box[0].observed_at()
	diag_state := ev_box[0].state()
	if o.state.diagnostics.len >= o.state.cfg.max_diagnostics {
		o.state.diagnostics[0].destroy()
		o.state.diagnostics.delete(0)
	}
	o.state.diagnostics << SafetyDiagnostic{
		state: &SafetyDiagnosticState{
			code_val:     clone_owned_str(diag_code)
			source_val:   clone_owned_str(ev_box[0].supervisor_id())
			state_val:    diag_state
			reason_val:   clone_owned_str(sanitized_reason)
			obs_at:       diag_obs_at
			audit_seq_v:  o.state.audit_count
			redacted_val: was_redacted
		}
	}
	dec := SafetyDecision{
		state: &SafetyDecisionState{
			world_rev_val: snap.revision()
			allowed_val:   allowed
			status_val:    ev_box[0]
			policy_dec:    pdec
			diag_val:      SafetyDiagnostic{
				state: &SafetyDiagnosticState{
					code_val:     diag_code_copy
					source_val:   sup_id_copy
					state_val:    diag_state
					reason_val:   sanitized_reason
					obs_at:       diag_obs_at
					audit_seq_v:  o.state.audit_count
					redacted_val: was_redacted
				}
			}
		}
	}
	ev_box[0] = SafetyStatus{}
	pdec_owned = false
	reason_owned = false
	return dec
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
	if o.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety observer')
	}
	o.state.mtx.lock()
	defer {
		o.state.mtx.unlock()
	}
	if index < 0 || index >= o.state.diagnostics.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'safety diagnostic index out of bounds')
	}
	return o.state.diagnostics[index].clone()
}

// verify_audit_chain verifies tamper-evident SHA-256 hash chaining over all recorded safety audit entries.
pub fn (mut o SafetyObserver) verify_audit_chain() !int {
	if o.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized safety observer')
	}
	o.state.mtx.lock()
	defer {
		o.state.mtx.unlock()
	}
	o.state.audit_log.verify_chain() or {
		errors.destroy_error(err)
		return errors.new_literal(err_audit_failed, .corrupt, 'safety audit chain verification failed')
	}
	return o.state.audit_log.len()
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
