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

fn clone_owned_str(s string) string {
	return if s == '' { '' } else { s.clone() }
}

fn free_owned_str(s string) {
	if s != '' {
		unsafe { s.free() }
	}
}

struct TaskStateData {
mut:
	task_id_val string
	status_val  TaskStatus
	rev_val     state.Revision
	world_rev   state.Revision
	updated_val provenance.SampleTime
	auth_val    bool
	sim_val     bool
	reason_val  string
}

// TaskState holds the current owned lifecycle state of a registered task.
// Call destroy() idempotently under -gc none.
pub struct TaskState {
mut:
	state &TaskStateData = unsafe { nil }
}

// is_valid reports whether ts is initialized and not destroyed.
pub fn (ts &TaskState) is_valid() bool {
	return ts.state != unsafe { nil }
}

// task_id returns a borrowed view of ts's identifier.
pub fn (ts &TaskState) task_id() string {
	if ts.state == unsafe { nil } {
		return ''
	}
	return ts.state.task_id_val
}

// status returns ts's current TaskStatus.
pub fn (ts &TaskState) status() TaskStatus {
	if ts.state == unsafe { nil } {
		return .unset
	}
	return ts.state.status_val
}

// revision returns ts's monotonic state.Revision.
pub fn (ts &TaskState) revision() state.Revision {
	if ts.state == unsafe { nil } {
		return state.Revision{}
	}
	return ts.state.rev_val
}

// is_authorized reports whether ts has received explicit capability + external policy authorization.
pub fn (ts &TaskState) is_authorized() bool {
	if ts.state == unsafe { nil } {
		return false
	}
	return ts.state.auth_val
}

// is_simulated reports whether ts has recorded a simulation verification result.
pub fn (ts &TaskState) is_simulated() bool {
	if ts.state == unsafe { nil } {
		return false
	}
	return ts.state.sim_val
}

// reason returns a borrowed view of ts's status/rejection reason.
pub fn (ts &TaskState) reason() string {
	if ts.state == unsafe { nil } {
		return ''
	}
	return ts.state.reason_val
}

// clone returns an independent owned copy of ts.
pub fn (ts &TaskState) clone() TaskState {
	if ts.state == unsafe { nil } {
		return TaskState{}
	}
	return TaskState{
		state: &TaskStateData{
			task_id_val: clone_owned_str(ts.state.task_id_val)
			status_val:  ts.state.status_val
			rev_val:     ts.state.rev_val
			world_rev:   ts.state.world_rev
			updated_val: ts.state.updated_val
			auth_val:    ts.state.auth_val
			sim_val:     ts.state.sim_val
			reason_val:  clone_owned_str(ts.state.reason_val)
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut ts TaskState) destroy() {
	if ts.state == unsafe { nil } {
		return
	}
	mut st := ts.state
	ts.state = unsafe { nil }
	free_owned_str(st.task_id_val)
	free_owned_str(st.reason_val)
	unsafe { free(st) }
}

struct TaskReportData {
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
}

// TaskReport summarizes task validation, authorization, rejection code, and auditable digests.
// Call destroy() idempotently under -gc none.
pub struct TaskReport {
mut:
	state &TaskReportData = unsafe { nil }
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &TaskReport) is_valid() bool {
	return r.state != unsafe { nil }
}

// task_id returns a borrowed view of r's identifier.
pub fn (r &TaskReport) task_id() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.task_id_val
}

// status returns r's TaskStatus.
pub fn (r &TaskReport) status() TaskStatus {
	if r.state == unsafe { nil } {
		return .unset
	}
	return r.state.status_val
}

// revision returns r's monotonic state.Revision.
pub fn (r &TaskReport) revision() state.Revision {
	if r.state == unsafe { nil } {
		return state.Revision{}
	}
	return r.state.rev_val
}

// spec_digest returns the SHA-256 Digest of the validated TaskSpec.
pub fn (r &TaskReport) spec_digest() inspect.Digest {
	if r.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return r.state.spec_digest
}

// world_digest returns the SHA-256 Digest of the WorldSnapshot against which the task was validated.
pub fn (r &TaskReport) world_digest() inspect.Digest {
	if r.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return r.state.world_digest
}

// is_skill_compatible reports whether ai.skills.SkillCatalog approved the required skill.
pub fn (r &TaskReport) is_skill_compatible() bool {
	if r.state == unsafe { nil } {
		return false
	}
	return r.state.skill_ok
}

// is_authorized reports whether explicit authorization has been recorded.
pub fn (r &TaskReport) is_authorized() bool {
	if r.state == unsafe { nil } {
		return false
	}
	return r.state.auth_val
}

// outcome returns the state.ReceiptStatus of the task report.
pub fn (r &TaskReport) outcome() state.ReceiptStatus {
	if r.state == unsafe { nil } {
		return .unset
	}
	return r.state.outcome_val
}

// rejection_code returns 0 on acceptance or the stable robotics.tasks error code on rejection.
pub fn (r &TaskReport) rejection_code() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.rej_code
}

// evidence_note returns a borrowed view of r's audit/evidence note.
pub fn (r &TaskReport) evidence_note() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.note_val
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut r TaskReport) destroy() {
	if r.state == unsafe { nil } {
		return
	}
	mut st := r.state
	r.state = unsafe { nil }
	free_owned_str(st.task_id_val)
	free_owned_str(st.note_val)
	unsafe { free(st) }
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
	mode         ExecutionMode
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

fn write_u64_be(mut dst []u8, pos int, v u64) int {
	for i := 0; i < 8; i++ {
		dst[pos + i] = u8((v >> u64((7 - i) * 8)) & 0xff)
	}
	return pos + 8
}

fn write_u32_be(mut dst []u8, pos int, v u32) int {
	for i := 0; i < 4; i++ {
		dst[pos + i] = u8((v >> u32((3 - i) * 8)) & 0xff)
	}
	return pos + 4
}

fn write_len_str(mut dst []u8, pos int, s string) int {
	mut p := write_u32_be(mut dst, pos, u32(s.len))
	for i := 0; i < s.len; i++ {
		dst[p + i] = s[i]
	}
	return p + s.len
}

fn compute_spec_digest(spec &TaskSpec) inspect.Digest {
	tag := 'robotics.tasks.spec.v1'
	frame_name := spec.target_frame.name()
	defer {
		free_owned_str(frame_name)
	}
	mut total := tag.len + (4 + spec.task_id.len) + (4 + spec.tenant_id.len) +
		(4 + spec.goal_kind.len) + (4 + spec.skill_name.len) + (4 + frame_name.len) + 1 + 8 + 8 +
		4
	for c in spec.constraints {
		total += (4 + c.name.len) + 8 + 8 + 8 + 8 + 8 + 1 + 1
	}
	mut buf := []u8{len: total, cap: total}
	defer {
		unsafe { buf.free() }
	}
	mut p := 0
	for i := 0; i < tag.len; i++ {
		buf[p] = tag[i]
		p++
	}
	p = write_len_str(mut buf, p, spec.task_id)
	p = write_len_str(mut buf, p, spec.tenant_id)
	p = write_len_str(mut buf, p, spec.goal_kind)
	p = write_len_str(mut buf, p, spec.skill_name)
	p = write_len_str(mut buf, p, frame_name)
	buf[p] = u8(spec.mode)
	p++
	p = write_u64_be(mut buf, p, u64(i64(spec.max_duration)))
	p = write_u64_be(mut buf, p, u64(i64(spec.require_fresh_world_age)))
	p = write_u32_be(mut buf, p, u32(spec.constraints.len))
	for c in spec.constraints {
		dim := c.unit.dimension()
		p = write_len_str(mut buf, p, c.name)
		p = write_u64_be(mut buf, p, math.f64_bits(c.min_value))
		p = write_u64_be(mut buf, p, math.f64_bits(c.max_value))
		buf[p] = u8(dim.length)
		buf[p + 1] = u8(dim.mass)
		buf[p + 2] = u8(dim.time)
		buf[p + 3] = u8(dim.current)
		buf[p + 4] = u8(dim.temperature)
		buf[p + 5] = u8(dim.amount)
		buf[p + 6] = u8(dim.luminous)
		buf[p + 7] = u8(dim.information)
		p += 8
		p = write_u64_be(mut buf, p, math.f64_bits(c.unit.scale()))
		p = write_u64_be(mut buf, p, math.f64_bits(c.unit.offset()))
		buf[p] = if c.unit.is_affine() { u8(1) } else { u8(0) }
		p++
		buf[p] = if c.hard { u8(1) } else { u8(0) }
		p++
	}
	return inspect.sha256_bytes(buf)
}

fn check_task_cap(mut st CoordinatorState, tok capabilities.CapabilityToken, right u32, task_id string) ! {
	scope := scope_for_task(st.cfg.tenant_id, task_id)!
	defer {
		unsafe { scope.free() }
	}
	mut cap_reg := st.cfg.capability_registry
	cap_reg.check(tok, right, scope) or {
		errors.destroy_error(err)
		return errors.new_literal(err_unauthorized, .conflict, 'capability check failed')
	}
}

fn check_skill_compat(catalog &skills.SkillCatalog, skill_name string, skill_ctx SkillCheckContext) ! {
	mut srep := catalog.check_compatibility(skill_name, skill_ctx.available_rights,
		skill_ctx.registered_tools, skill_ctx.data_class, skill_ctx.offline_mode, skill_ctx.has_approval) or {
		errors.destroy_error(err)
		return errors.new_literal(err_skill_incompatible, .conflict, 'skill compatibility check failed')
	}
	compat := srep.is_compatible()
	srep.destroy()
	if !compat {
		return errors.new_literal(err_skill_incompatible, .conflict, 'skill is incompatible')
	}
}

fn find_task_idx(st &CoordinatorState, task_id string) int {
	for i := 0; i < st.entries.len; i++ {
		if st.entries[i].st.task_id() == task_id {
			return i
		}
	}
	return -1
}

fn is_terminal_status(s TaskStatus) bool {
	return s == .rejected || s == .completed || s == .aborted
}

fn is_valid_transition(from TaskStatus, to TaskStatus) bool {
	return match from {
		.validated { to == .rejected || to == .aborted }
		.authorized { to == .completed || to == .aborted }
		.simulated { to == .completed || to == .aborted }
		else { false }
	}
}

// new_coordinator allocates a validated TaskCoordinator bound to cfg.capability_registry and cfg.policy_set.
pub fn new_coordinator(cfg TaskConfig) !TaskCoordinator {
	cfg.validate()!
	_ = robotics.version
	init_cap := if cfg.max_tasks < 64 { cfg.max_tasks } else { 64 }
	mut entries := []TaskEntry{cap: init_cap}
	unsafe { entries.flags.set(.noslices) }
	mut st := &CoordinatorState{
		cfg:     TaskConfig{
			tenant_id:           clone_owned_str(cfg.tenant_id)
			max_tasks:           cfg.max_tasks
			max_constraints:     cfg.max_constraints
			capability_registry: cfg.capability_registry
			policy_set:          cfg.policy_set
			clock:               cfg.clock
			scope_prefix:        clone_owned_str(cfg.scope_prefix)
		}
		entries: entries
	}
	st.mtx.init()
	return TaskCoordinator{
		state: st
	}
}

// is_valid reports whether tc is initialized and not destroyed.
pub fn (tc &TaskCoordinator) is_valid() bool {
	return tc.state != unsafe { nil }
}

// validate_and_register checks right_write capability and validates spec against a fresh localized WorldSnapshot and SkillCatalog.
pub fn (mut tc TaskCoordinator) validate_and_register(tok capabilities.CapabilityToken, spec &TaskSpec, snap &world.WorldSnapshot, now provenance.SampleTime, catalog &skills.SkillCatalog, skill_ctx SkillCheckContext) !TaskReport {
	if tc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized task coordinator')
	}
	if spec == unsafe { nil } || snap == unsafe { nil } || catalog == unsafe { nil } {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'nil task validation argument')
	}
	spec.validate()!
	skill_ctx.validate()!
	if !snap.is_valid() || !now.is_valid() || !catalog.is_valid() {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid world snapshot, timestamp, or skill catalog')
	}
	mut st := tc.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	if spec.tenant_id != st.cfg.tenant_id {
		return errors.new_literal(err_tenant_mismatch, .conflict, 'task tenant_id does not match coordinator tenant_id')
	}
	if spec.constraints.len > st.cfg.max_constraints {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'task constraint count exceeds max_constraints')
	}
	check_task_cap(mut st, tok, right_write, spec.task_id)!
	if find_task_idx(st, spec.task_id) >= 0 {
		return errors.new_literal(err_duplicate_task, .conflict, 'duplicate task_id')
	}
	if st.entries.len >= st.cfg.max_tasks {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'task coordinator capacity exceeded')
	}
	fresh := snap.is_fresh_at(now, spec.require_fresh_world_age) or {
		errors.destroy_error(err)
		return errors.new_literal(err_stale_world, .timeout, 'world snapshot freshness check failed')
	}
	if !fresh || snap.localization_state() != .tracking {
		return errors.new_literal(err_stale_world, .timeout, 'world snapshot is stale or localization is not tracking')
	}
	check_skill_compat(catalog, spec.skill_name, skill_ctx)!
	spec_dig := compute_spec_digest(spec)
	world_dig := snap.digest()
	rev := state.new_revision(1)
	st.entries << TaskEntry{
		st:           TaskState{
			state: &TaskStateData{
				task_id_val: clone_owned_str(spec.task_id)
				status_val:  .validated
				rev_val:     rev
				world_rev:   snap.revision()
				updated_val: now
				auth_val:    false
				sim_val:     false
				reason_val:  clone_owned_str('validated')
			}
		}
		mode:         spec.mode
		spec_digest:  spec_dig
		world_digest: world_dig
		skill_ok:     true
	}
	return TaskReport{
		state: &TaskReportData{
			task_id_val:  clone_owned_str(spec.task_id)
			status_val:   .validated
			rev_val:      rev
			spec_digest:  spec_dig
			world_digest: world_dig
			skill_ok:     true
			auth_val:     false
			outcome_val:  .succeeded
			rej_code:     0
			note_val:     clone_owned_str('validated_no_dispatch')
		}
	}
}

// authorize_task grants explicit authorization ONLY when BOTH bound CapabilityRegistry(right_exec) and bound PolicySet.authorize(policy_req) allow.
pub fn (mut tc TaskCoordinator) authorize_task(task_id string, tok capabilities.CapabilityToken, policy_req &policy.PolicyRequest, at provenance.SampleTime) !TaskState {
	if tc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized task coordinator')
	}
	if task_id == '' || policy_req == unsafe { nil } || !at.is_valid() {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid authorize_task arguments')
	}
	mut st := tc.state
	expected_scope := scope_for_task(st.cfg.tenant_id, task_id)!
	defer {
		unsafe { expected_scope.free() }
	}
	mut cap_reg := st.cfg.capability_registry
	cap_reg.check(tok, right_exec, expected_scope) or {
		errors.destroy_error(err)
		return errors.new_literal(err_unauthorized, .conflict, 'capability check failed')
	}
	policy_req.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid policy request')
	}
	if policy_req.principal.tenant_id != st.cfg.tenant_id {
		return errors.new_literal(err_tenant_mismatch, .conflict, 'policy request tenant_id does not match coordinator tenant_id')
	}
	if policy_req.resource.kind != 'robotics.task' || policy_req.resource.path != expected_scope
		|| policy_req.action.verb != 'execute' {
		return errors.new_literal(err_unauthorized, .conflict, 'policy request resource or action binding mismatch')
	}

	st.mtx.lock()
	idx := find_task_idx(st, task_id)
	if idx < 0 {
		st.mtx.unlock()
		return errors.new_literal(err_not_found, .not_found, 'task not found')
	}
	cur_status := st.entries[idx].st.status()
	if cur_status != .validated && cur_status != .simulated {
		st.mtx.unlock()
		return errors.new_literal(err_invalid_transition, .conflict, 'task status cannot be authorized')
	}
	if st.entries[idx].mode == .dry_run_validate {
		st.mtx.unlock()
		return errors.new_literal(err_invalid_transition, .conflict, 'dry_run_validate task cannot be authorized')
	}
	expected_rev := st.entries[idx].st.revision().value()
	ps := st.cfg.policy_set
	clk := st.cfg.clock
	st.mtx.unlock()

	mut dec := policy.authorize(ps, policy_req, clk) or {
		errors.destroy_error(err)
		return errors.new_literal(err_unauthorized, .conflict, 'policy authorization failed')
	}
	defer {
		dec.destroy()
	}
	if !dec.is_allowed() {
		return errors.new_literal(err_unauthorized, .conflict, 'policy authorization denied')
	}

	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	idx2 := find_task_idx(st, task_id)
	if idx2 < 0 {
		return errors.new_literal(err_not_found, .not_found, 'task not found')
	}
	if st.entries[idx2].st.revision().value() != expected_rev {
		return errors.new_literal(err_invalid_transition, .conflict, 'task modified concurrently during authorization')
	}
	cur_status2 := st.entries[idx2].st.status()
	if (cur_status2 != .validated && cur_status2 != .simulated)
		|| st.entries[idx2].mode == .dry_run_validate {
		return errors.new_literal(err_invalid_transition, .conflict, 'task status cannot be authorized')
	}
	mut ts_data := st.entries[idx2].st.state
	next_rev := ts_data.rev_val.next()!
	ts_data.rev_val = next_rev
	ts_data.status_val = .authorized
	ts_data.auth_val = true
	ts_data.updated_val = at
	free_owned_str(ts_data.reason_val)
	ts_data.reason_val = clone_owned_str('authorized')
	return st.entries[idx2].st.clone()
}

// record_simulation checks right_write capability and marks a validated or authorized task as simulated with an explicit evidence note.
pub fn (mut tc TaskCoordinator) record_simulation(task_id string, tok capabilities.CapabilityToken, passed bool, evidence_note string, at provenance.SampleTime) !TaskState {
	if tc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized task coordinator')
	}
	if task_id == '' || evidence_note == '' || !at.is_valid() {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid record_simulation arguments')
	}
	mut st := tc.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	check_task_cap(mut st, tok, right_write, task_id)!
	idx := find_task_idx(st, task_id)
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'task not found')
	}
	cur_status := st.entries[idx].st.status()
	if cur_status != .validated && cur_status != .authorized {
		return errors.new_literal(err_invalid_transition, .conflict, 'task status cannot record simulation')
	}
	mut ts_data := st.entries[idx].st.state
	next_rev := ts_data.rev_val.next()!
	ts_data.rev_val = next_rev
	ts_data.sim_val = true
	ts_data.status_val = if passed { TaskStatus.simulated } else { TaskStatus.rejected }
	if !passed {
		ts_data.auth_val = false
	}
	ts_data.updated_val = at
	free_owned_str(ts_data.reason_val)
	ts_data.reason_val = clone_owned_str(evidence_note)
	return st.entries[idx].st.clone()
}

// transition_state checks right_write capability and enforces strict TaskStatus FSM edges (never reaching .authorized or .simulated directly).
pub fn (mut tc TaskCoordinator) transition_state(task_id string, tok capabilities.CapabilityToken, next_status TaskStatus, reason string, at provenance.SampleTime) !TaskState {
	if tc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized task coordinator')
	}
	if task_id == '' || next_status == .unset || reason == '' || !at.is_valid() {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid transition_state arguments')
	}
	mut st := tc.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	check_task_cap(mut st, tok, right_write, task_id)!
	idx := find_task_idx(st, task_id)
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'task not found')
	}
	cur_status := st.entries[idx].st.status()
	if !is_valid_transition(cur_status, next_status) {
		return errors.new_literal(err_invalid_transition, .conflict, 'illegal task state transition')
	}
	mut ts_data := st.entries[idx].st.state
	next_rev := ts_data.rev_val.next()!
	ts_data.rev_val = next_rev
	ts_data.status_val = next_status
	if next_status == .rejected || next_status == .aborted {
		ts_data.auth_val = false
	}
	ts_data.updated_val = at
	free_owned_str(ts_data.reason_val)
	ts_data.reason_val = clone_owned_str(reason)
	return st.entries[idx].st.clone()
}

// remove_terminal_task checks right_write capability and reclaims capacity for a task in a terminal state (.rejected, .completed, .aborted).
pub fn (mut tc TaskCoordinator) remove_terminal_task(task_id string, tok capabilities.CapabilityToken) ! {
	if tc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized task coordinator')
	}
	if task_id == '' {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid task_id')
	}
	mut st := tc.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	check_task_cap(mut st, tok, right_write, task_id)!
	idx := find_task_idx(st, task_id)
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'task not found')
	}
	if !is_terminal_status(st.entries[idx].st.status()) {
		return errors.new_literal(err_invalid_transition, .conflict, 'cannot remove non-terminal task')
	}
	st.entries[idx].st.destroy()
	for i := idx; i < st.entries.len - 1; i++ {
		st.entries[i] = st.entries[i + 1]
	}
	st.entries[st.entries.len - 1] = TaskEntry{}
	unsafe { st.entries.len-- }
}

// report returns an owned TaskReport for task_id after checking capability right_read.
pub fn (mut tc TaskCoordinator) report(task_id string, tok capabilities.CapabilityToken) !TaskReport {
	if tc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized task coordinator')
	}
	if task_id == '' {
		return errors.new_literal(err_invalid_spec, .invalid_input, 'invalid task_id')
	}
	mut st := tc.state
	st.mtx.lock()
	defer {
		st.mtx.unlock()
	}
	check_task_cap(mut st, tok, right_read, task_id)!
	idx := find_task_idx(st, task_id)
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'task not found')
	}
	entry := st.entries[idx]
	cur_status := entry.st.status()
	outcome := if cur_status == .rejected || cur_status == .aborted {
		state.ReceiptStatus.failed_permanent
	} else {
		state.ReceiptStatus.succeeded
	}
	rej_code := if cur_status == .rejected { err_invalid_spec } else { 0 }
	return TaskReport{
		state: &TaskReportData{
			task_id_val:  clone_owned_str(entry.st.task_id())
			status_val:   cur_status
			rev_val:      entry.st.revision()
			spec_digest:  entry.spec_digest
			world_digest: entry.world_digest
			skill_ok:     entry.skill_ok
			auth_val:     entry.st.is_authorized()
			outcome_val:  outcome
			rej_code:     rej_code
			note_val:     clone_owned_str(entry.st.reason())
		}
	}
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
