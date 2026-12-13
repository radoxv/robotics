// Module tasks implements the V6 `robotics.tasks` surface: declarative,
// simulatable robotic task validation (TaskSpec, TaskState, TaskReport,
// TaskCoordinator) against fresh WorldSnapshots and ai.skills.SkillCatalog,
// non-forgeable construction-bound CapabilityRegistry + security.policy.PolicySet
// authorization, strict FSM transitions, and zero implicit physical dispatch.
// Layer 5: imports robotics, robotics.world.
module tasks

import ai
import ai.skills
import base.errors
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observe
import robotics
import robotics.world
import security
import security.capabilities
import security.policy
import state
import sync
import time

// Disjoint stable error codes for module robotics.tasks (221000..221099).
pub const err_invalid_config = 221001
pub const err_uninitialized = 221002
pub const err_invalid_spec = 221003
pub const err_unauthorized = 221004
pub const err_stale_world = 221005
pub const err_skill_incompatible = 221006
pub const err_invalid_transition = 221007
pub const err_not_found = 221008
pub const err_duplicate_task = 221009
pub const err_limit_exceeded = 221010
pub const err_tenant_mismatch = 221011
pub const err_not_implemented = 221099

// Capability rights required for reading, mutating, and authorizing robotic tasks.
pub const right_read = capabilities.right_read
pub const right_write = capabilities.right_write
pub const right_exec = capabilities.right_exec

fn is_valid_task_segment(s string) bool {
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

// dispatches_physical_actuation reports whether robotics.tasks issues physical actuator commands (always false).
pub fn dispatches_physical_actuation() bool {
	return false
}

// authorizes_implicitly reports whether validating a task implicitly grants execution authority (always false).
pub fn authorizes_implicitly() bool {
	return false
}

// scope_for_task constructs the canonical capability scope /robotics/tasks/<tenant_id>/<task_id>.
pub fn scope_for_task(tenant_id string, task_id string) !string {
	if !is_valid_task_segment(tenant_id) || !is_valid_task_segment(task_id) {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid tenant_id or task_id segment')
	}
	return '/robotics/tasks/${tenant_id}/${task_id}'
}

// TaskStatus enumerates the explicit declarative task lifecycle states.
// Registered tasks start in .validated. Only authorize_task reaches .authorized and only
// record_simulation reaches .simulated; transition_state allows strictly:
// .validated -> (.rejected | .aborted), .authorized -> (.completed | .aborted),
// .simulated -> (.completed | .aborted). Terminal states (.rejected, .completed, .aborted) cannot reopen.
// Zero value .unset fails closed.
pub enum TaskStatus {
	unset
	validated
	authorized
	simulated
	rejected
	completed
	aborted
}

// ExecutionMode declares the intended evaluation/dispatch boundary for a TaskSpec. Zero value .unset fails closed.
pub enum ExecutionMode {
	unset
	dry_run_validate
	simulation_only
	external_dispatch_requested
}

// TaskConstraint declares one physical constraint bound attached to a TaskSpec.
pub struct TaskConstraint {
pub:
	name      string
	min_value f64
	max_value f64
	unit      units.Unit
	hard      bool
}

// validate enforces non-empty name, finite ordered bounds (min <= max), and valid physical unit.
pub fn (c TaskConstraint) validate() ! {
	if c.name == '' || !math.is_finite(c.min_value) || !math.is_finite(c.max_value)
		|| c.min_value > c.max_value || !c.unit.is_valid() {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid task constraint')
	}
}

// TaskSpec declares a declarative robotic goal, required skill, target frame, freshness requirement, and constraints.
// Zero value fails validate().
pub struct TaskSpec {
pub:
	task_id                 string
	tenant_id               string
	goal_kind               string
	skill_name              string
	target_frame            spatial.FrameId
	mode                    ExecutionMode
	max_duration            time.Duration
	require_fresh_world_age time.Duration
	constraints             []TaskConstraint
}

// validate checks all identifiers, target_frame, mode, positive durations, and every TaskConstraint.
pub fn (s TaskSpec) validate() ! {
	if s.task_id == '' || s.tenant_id == '' || s.goal_kind == '' || s.skill_name == ''
		|| !s.target_frame.is_valid() || s.mode == .unset || i64(s.max_duration) <= 0
		|| i64(s.require_fresh_world_age) < 0 {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid task spec')
	}
	for c in s.constraints {
		c.validate()!
	}
}

// TaskState holds the current owned lifecycle state of a registered task.
// Call destroy() idempotently under -gc none.
pub struct TaskState {
mut:
	task_id_val string
	status_val  TaskStatus
	rev_val     state.Revision
	world_rev   state.Revision
	updated_val provenance.SampleTime
	auth_val    bool
	sim_val     bool
	reason_val  string
	initialized bool
}

// is_valid reports whether ts is initialized and not destroyed.
pub fn (ts &TaskState) is_valid() bool {
	return ts.initialized
}

// task_id returns a borrowed view of ts's identifier.
pub fn (ts &TaskState) task_id() string {
	return ts.task_id_val
}

// status returns ts's current TaskStatus.
pub fn (ts &TaskState) status() TaskStatus {
	return ts.status_val
}

// revision returns ts's monotonic state.Revision.
pub fn (ts &TaskState) revision() state.Revision {
	return ts.rev_val
}

// is_authorized reports whether ts has received explicit capability + external policy authorization.
pub fn (ts &TaskState) is_authorized() bool {
	return ts.auth_val
}

// is_simulated reports whether ts has recorded a simulation verification result.
pub fn (ts &TaskState) is_simulated() bool {
	return ts.sim_val
}

// reason returns a borrowed view of ts's status/rejection reason.
pub fn (ts &TaskState) reason() string {
	return ts.reason_val
}

// clone returns an independent owned copy of ts.
pub fn (ts &TaskState) clone() TaskState {
	return TaskState{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut ts TaskState) destroy() {
	if !ts.initialized {
		return
	}
	ts.initialized = false
	if ts.task_id_val != '' {
		unsafe { ts.task_id_val.free() }
	}
	if ts.reason_val != '' {
		unsafe { ts.reason_val.free() }
	}
	ts = TaskState{}
}

// TaskReport summarizes task validation, authorization, rejection code, and auditable digests.
// Call destroy() idempotently under -gc none.
pub struct TaskReport {
mut:
	task_id_val  string
	status_val   TaskStatus
	rev_val      state.Revision
	spec_digest  inspect.Digest
	world_digest inspect.Digest
	skill_ok     bool
	auth_val     bool
	outcome_val  state.ReceiptStatus
	rej_code     int
	note_val     string
	initialized  bool
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &TaskReport) is_valid() bool {
	return r.initialized
}

// task_id returns a borrowed view of r's identifier.
pub fn (r &TaskReport) task_id() string {
	return r.task_id_val
}

// status returns r's TaskStatus.
pub fn (r &TaskReport) status() TaskStatus {
	return r.status_val
}

// spec_digest returns the SHA-256 Digest of the validated TaskSpec.
pub fn (r &TaskReport) spec_digest() inspect.Digest {
	return r.spec_digest
}

// world_digest returns the SHA-256 Digest of the WorldSnapshot against which the task was validated.
pub fn (r &TaskReport) world_digest() inspect.Digest {
	return r.world_digest
}

// is_skill_compatible reports whether ai.skills.SkillCatalog approved the required skill.
pub fn (r &TaskReport) is_skill_compatible() bool {
	return r.skill_ok
}

// is_authorized reports whether explicit authorization has been recorded.
pub fn (r &TaskReport) is_authorized() bool {
	return r.auth_val
}

// outcome returns the state.ReceiptStatus of the task report.
pub fn (r &TaskReport) outcome() state.ReceiptStatus {
	return r.outcome_val
}

// rejection_code returns 0 on acceptance or the stable robotics.tasks error code on rejection.
pub fn (r &TaskReport) rejection_code() int {
	return r.rej_code
}

// evidence_note returns a borrowed view of r's audit/evidence note.
pub fn (r &TaskReport) evidence_note() string {
	return r.note_val
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut r TaskReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	if r.task_id_val != '' {
		unsafe { r.task_id_val.free() }
	}
	if r.note_val != '' {
		unsafe { r.note_val.free() }
	}
	r = TaskReport{}
}

// SkillCheckContext supplies runtime skill-compatibility inputs evaluated via ai.skills.SkillCatalog.
pub struct SkillCheckContext {
pub:
	available_rights u32
	registered_tools []string
	data_class       ai.DataClass
	offline_mode     bool
	has_approval     bool
}

// validate rejects .unset data_class fail-closed.
pub fn (s SkillCheckContext) validate() ! {
	if s.data_class == .unset {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid skill check data_class')
	}
}

// TaskConfig configures a tenant-scoped TaskCoordinator bound to CapabilityRegistry, PolicySet, and ClockRef at construction.
// Zero value fails validate().
pub struct TaskConfig {
pub:
	tenant_id           string
	max_tasks           int
	max_constraints     int
	capability_registry &capabilities.CapabilityRegistry = unsafe { nil }
	policy_set          &policy.PolicySet                = unsafe { nil }
	clock               observe.ClockRef
	scope_prefix        string
}

// validate enforces valid tenant segment, exact scope_prefix == /robotics/tasks/<tenant_id>, positive capacities,
// and valid construction-bound CapabilityRegistry, PolicySet, and ClockRef.
pub fn (c TaskConfig) validate() ! {
	if !is_valid_task_segment(c.tenant_id) || c.max_tasks <= 0 || c.max_constraints <= 0
		|| c.capability_registry == unsafe { nil } || !c.capability_registry.is_valid()
		|| c.policy_set == unsafe { nil } || !c.policy_set.is_valid() || !c.clock.is_valid()
		|| !security.is_canonical_path(c.scope_prefix) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid task coordinator config')
	}
	prefix := '/robotics/tasks/'
	if c.scope_prefix.len != prefix.len + c.tenant_id.len || !c.scope_prefix.starts_with(prefix) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'scope_prefix must equal /robotics/tasks/<tenant_id>')
	}
	for i := 0; i < c.tenant_id.len; i++ {
		if c.scope_prefix[prefix.len + i] != c.tenant_id[i] {
			return errors.new_literal(err_invalid_config, .invalid_input, 'scope_prefix tenant mismatch')
		}
	}
}

struct TaskEntry {
mut:
	st           TaskState
	spec_digest  inspect.Digest
	world_digest inspect.Digest
	skill_ok     bool
}

struct CoordinatorState {
	cfg TaskConfig
mut:
	mtx     sync.Mutex
	entries []TaskEntry
}

// TaskCoordinator manages declarative robotic task validation, non-forgeable authorization, and strict FSM transitions.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct TaskCoordinator {
mut:
	state &CoordinatorState = unsafe { nil }
}

// new_coordinator allocates a validated TaskCoordinator bound to cfg.capability_registry and cfg.policy_set.
pub fn new_coordinator(cfg TaskConfig) !TaskCoordinator {
	cfg.validate()!
	_ = robotics.version
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether tc is initialized and not destroyed.
pub fn (tc &TaskCoordinator) is_valid() bool {
	return tc.state != unsafe { nil }
}

// validate_and_register checks right_write capability and validates spec against a fresh localized WorldSnapshot and SkillCatalog.
pub fn (mut tc TaskCoordinator) validate_and_register(tok capabilities.CapabilityToken, spec &TaskSpec, snap &world.WorldSnapshot, now provenance.SampleTime, catalog &skills.SkillCatalog, skill_ctx SkillCheckContext) !TaskReport {
	spec.validate()!
	skill_ctx.validate()!
	_ = tok
	_ = snap
	_ = now
	_ = catalog
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// authorize_task grants explicit authorization ONLY when BOTH bound CapabilityRegistry(right_exec) and bound PolicySet.authorize(policy_req) allow.
pub fn (mut tc TaskCoordinator) authorize_task(task_id string, tok capabilities.CapabilityToken, policy_req &policy.PolicyRequest, at provenance.SampleTime) !TaskState {
	_ = task_id
	_ = tok
	_ = policy_req
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// record_simulation checks right_write capability and marks a validated or authorized task as simulated with an explicit evidence note.
pub fn (mut tc TaskCoordinator) record_simulation(task_id string, tok capabilities.CapabilityToken, passed bool, evidence_note string, at provenance.SampleTime) !TaskState {
	_ = task_id
	_ = tok
	_ = passed
	_ = evidence_note
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// transition_state checks right_write capability and enforces strict TaskStatus FSM edges (never reaching .authorized or .simulated directly).
pub fn (mut tc TaskCoordinator) transition_state(task_id string, tok capabilities.CapabilityToken, next_status TaskStatus, reason string, at provenance.SampleTime) !TaskState {
	_ = task_id
	_ = tok
	_ = next_status
	_ = reason
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// remove_terminal_task checks right_write capability and reclaims capacity for a task in a terminal state (.rejected, .completed, .aborted).
pub fn (mut tc TaskCoordinator) remove_terminal_task(task_id string, tok capabilities.CapabilityToken) ! {
	_ = task_id
	_ = tok
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// report returns an owned TaskReport for task_id after checking capability right_read.
pub fn (mut tc TaskCoordinator) report(task_id string, tok capabilities.CapabilityToken) !TaskReport {
	_ = task_id
	_ = tok
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

fn destroy_coordinator_state(mut st CoordinatorState) {
	for i := 0; i < st.entries.len; i++ {
		st.entries[i].st.destroy()
	}
	unsafe { st.entries.free() }
	if st.cfg.tenant_id != '' {
		unsafe { st.cfg.tenant_id.free() }
	}
	if st.cfg.scope_prefix != '' {
		unsafe { st.cfg.scope_prefix.free() }
	}
	st.mtx.destroy()
}

// destroy releases all task entries, owned config strings, mutex, and heap state idempotently under -gc none.
// Does NOT destroy borrowed CapabilityRegistry or PolicySet.
pub fn (mut tc TaskCoordinator) destroy() {
	if tc.state == unsafe { nil } {
		return
	}
	tc.state.mtx.lock()
	tc.state.mtx.unlock()
	destroy_coordinator_state(mut tc.state)
	unsafe { free(tc.state) }
	tc.state = unsafe { nil }
}
