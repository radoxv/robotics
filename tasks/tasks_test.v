module tasks

import ai.skills
import base.clock
import base.context as bctx
import base.errors
import codec.schema
import geometry
import geometry.spatial
import kernels.units
import observe
import observations.provenance
import observations.quality
import robotics
import robotics.localization
import robotics.mapping
import robotics.world
import security
import security.capabilities
import security.policy
import time

struct TasksTestEnv {
mut:
	mc        clock.ManualClock
	clk       observe.ClockRef
	cap_reg   capabilities.CapabilityRegistry
	pol_set   policy.PolicySet
	om        mapping.OccupancyMap
	mr        mapping.MapRef
	loc       localization.Localizer
	src       provenance.Source
	mdl       provenance.ModelRef
	wm        world.WorldModel
	sc        schema.Schema
	cat       skills.SkillCatalog
	t0        provenance.SampleTime
	tok_all   capabilities.CapabilityToken
	tok_rw    capabilities.CapabilityToken
	tok_ro    capabilities.CapabilityToken
	tok_other capabilities.CapabilityToken
}

fn (mut e TasksTestEnv) destroy() {
	e.cat.destroy()
	e.sc.destroy()
	e.wm.destroy()
	e.loc.destroy()
	e.mr.destroy()
	e.om.destroy()
	e.mdl.destroy()
	e.src.destroy()
	e.pol_set.destroy()
	e.cap_reg.destroy()
	e.mc.destroy()
}

fn new_tasks_test_env(tenant string, allow_exec bool) !&TasksTestEnv {
	mut env := &TasksTestEnv{}
	mut ok := false
	env.mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000) or {
		unsafe { free(env) }
		return err
	}
	defer {
		if !ok {
			env.destroy()
			unsafe { free(env) }
		}
	}
	env.clk = observe.manual_clock_ref(env.mc)!
	env.t0 = provenance.from_instant(env.mc.monotonic_now()!)!

	env.cap_reg = capabilities.new_registry(capabilities.RegistryConfig{
		max_capabilities:     16
		max_delegation_depth: 4
		clock:                env.clk
	})!

	exp := i64(1700003600)
	tenant_scope := '/robotics/tasks/${tenant}'
	defer {
		unsafe { tenant_scope.free() }
	}
	env.tok_all = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           tenant_scope
		tenant_id:       tenant
		rights:          capabilities.right_read | capabilities.right_write | capabilities.right_exec
		expires_at_unix: exp
	})!
	env.tok_rw = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           tenant_scope
		tenant_id:       tenant
		rights:          capabilities.right_read | capabilities.right_write
		expires_at_unix: exp
	})!
	env.tok_ro = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           tenant_scope
		tenant_id:       tenant
		rights:          capabilities.right_read
		expires_at_unix: exp
	})!
	env.tok_other = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/tasks/other-tenant'
		tenant_id:       'other-tenant'
		rights:          capabilities.right_read | capabilities.right_write | capabilities.right_exec
		expires_at_unix: exp
	})!

	mut rules := []policy.PolicyRule{cap: 2}
	unsafe { rules.flags.set(.noslices) }
	defer {
		unsafe { (&array(&rules)).free() }
	}
	if allow_exec {
		rules << policy.PolicyRule{
			id:              'allow-exec'
			effect:          .allow
			issuer:          'auth.local'
			tenant_id:       tenant
			subject_match:   .exact_subject
			subject:         'operator-1'
			role_match:      .exact_role
			required_role:   'robotics_operator'
			action_verb:     'execute'
			resource_kind:   'robotics.task'
			resource_prefix: tenant_scope
			not_after_unix:  exp
		}
	} else {
		rules << policy.PolicyRule{
			id:              'deny-exec'
			effect:          .deny
			issuer:          'auth.local'
			tenant_id:       tenant
			subject_match:   .exact_subject
			subject:         'operator-1'
			role_match:      .exact_role
			required_role:   'robotics_operator'
			action_verb:     'execute'
			resource_kind:   'robotics.task'
			resource_prefix: tenant_scope
			not_after_unix:  exp
		}
	}

	env.pol_set = policy.new_policy_set(policy.PolicyVersion{
		id:       'pol-v1'
		revision: 1
	}, rules, policy.PolicyLimits{
		max_rules:               8
		max_roles_per_principal: 4
	})!

	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	env.om = mapping.new_occupancy_map(mapping.OccupancyGridConfig{
		map_id:             'tasks-map'
		frame:              map_f
		unit:               units.unit_meter()
		width:              4
		height:             4
		resolution:         0.5
		origin_x:           0.0
		origin_y:           0.0
		max_memory_bytes:   4096
		max_age:            500 * time.millisecond
		occupied_threshold: 0.7
		free_threshold:     0.3
	}, env.t0)!
	env.mr = env.om.map_ref()!
	env.loc = localization.new_localizer(localization.LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.25
		max_angle_std_rad: 0.1
		min_confidence:    0.5
	})!
	env.src = provenance.new_source('tasks.test.loc')!
	env.mdl = provenance.new_model('tasks.ekf', '1.0', .kalman_filter)!
	env.wm = world.new_world_model(world.WorldConfig{
		world_id:            'w-tasks'
		root_frame:          map_f
		convention:          .rep103_enu
		max_facts:           8
		max_estimates:       8
		max_missing:         8
		max_observation_age: 500 * time.millisecond
		clock_domain:        .monotonic_manual
		clock_domain_id:     env.t0.domain_id()
	})!

	mut fields := [
		schema.FieldSpec{
			id:          1
			name:        'target'
			kind:        .string_t
			requirement: .required
			max_bytes:   64
		},
	]
	defer {
		unsafe { (&array(&fields)).free() }
	}
	env.sc = schema.new_schema('pick_in', schema.SchemaVersion{ major: 1, minor: 0 },
		fields, schema.SchemaLimits{
			max_fields:     8
			max_name_bytes: 64
		})!
	env.cat = skills.new_catalog(skills.CatalogConfig{
		max_skills: 8
	})!
	mut reqs := [
		skills.Requirement{
			kind:           .capability_right
			name:           'exec_right'
			required_right: capabilities.right_exec
		},
		skills.Requirement{
			kind:           .tool_registered
			name:           'gripper_close'
			required_right: 0
		},
	]
	defer {
		unsafe { (&array(&reqs)).free() }
	}
	mut tools := ['gripper_close']
	defer {
		unsafe { (&array(&tools)).free() }
	}
	env.cat.register(skills.SkillSpec{
		name:                    'pick_pallet'
		version:                 '1.0.0'
		description:             'Declarative pick pallet skill'
		input_schema:            &env.sc
		requirements:            reqs
		tool_names:              tools
		requires_human_approval: false
	})!
	ok = true
	return env
}

fn set_tracking_localization(mut e TasksTestEnv, at provenance.SampleTime) ! {
	map_f := robotics.new_frame_id('map')!
	pose := spatial.new_pose(map_f, geometry.new_point3(1.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe := &localization.PoseEstimate{}
	unsafe {
		*pe = localization.new_pose_estimate(pose, &e.src, &e.mdl, at, quality.valid(),
			0.05, 0.02, 0.95, e.mr.revision())!
	}
	defer {
		pe.destroy()
		unsafe { free(pe) }
	}
	e.loc.update_pose(pe, &e.mr, at)!
	mut lstat := &localization.LocalizationStatus{}
	unsafe {
		*lstat = e.loc.observe(at)!
	}
	defer {
		lstat.destroy()
		unsafe { free(lstat) }
	}
	e.wm.update_localization(lstat)!
}

fn make_task_spec(tenant string, task_id string) !&TaskSpec {
	f := robotics.new_frame_id('map')!
	return &TaskSpec{
		task_id:                 task_id
		tenant_id:               tenant
		goal_kind:               'pick_and_place'
		skill_name:              'pick_pallet'
		target_frame:            f
		mode:                    .simulation_only
		max_duration:            10 * time.second
		require_fresh_world_age: 200 * time.millisecond
		constraints:             [
			TaskConstraint{
				name:      'max_dist'
				min_value: 0.0
				max_value: 1.5
				unit:      units.unit_meter()
				hard:      true
			},
		]
	}
}

fn make_policy_req(tenant string, task_id string) &policy.PolicyRequest {
	return &policy.PolicyRequest{
		principal: security.Principal{
			subject:   'operator-1'
			issuer:    'auth.local'
			tenant_id: tenant
			roles:     ['robotics_operator']
		}
		action:    security.Action{
			verb: 'execute'
		}
		resource:  security.ResourceRef{
			kind:      'robotics.task'
			path:      '/robotics/tasks/${tenant}/${task_id}'
			tenant_id: tenant
		}
	}
}

fn test_honest_predicates_and_validation() ! {
	assert !dispatches_physical_actuation()
	assert !authorizes_implicitly()

	s := scope_for_task('acme', 'task-1')!
	assert s == '/robotics/tasks/acme/task-1'
	unsafe { s.free() }

	for bad in ['', '.', '..', 'a/b', 'a b'] {
		if _ := scope_for_task(bad, 'task-1') {
			assert false
		} else {
			assert errors.code_of(err) == err_invalid_spec
			errors.destroy_error(err)
		}
	}

	if _ := (TaskSpec{}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_spec
		errors.destroy_error(err)
	}

	if _ := (SkillCheckContext{}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_spec
		errors.destroy_error(err)
	}

	if _ := (TaskConfig{}).validate() {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	mut zero_tc := TaskCoordinator{}
	assert !zero_tc.is_valid()
	zero_tc.destroy()
	if _ := zero_tc.report('t1', capabilities.CapabilityToken{}) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
}

fn test_validate_authorize_simulate_transition_and_reclaim() ! {
	mut env := new_tasks_test_env('acme', true)!
	defer {
		env.destroy()
		unsafe { free(env) }
	}
	set_tracking_localization(mut env, env.t0)!

	mut tc := new_coordinator(TaskConfig{
		tenant_id:           'acme'
		max_tasks:           2
		max_constraints:     4
		capability_registry: &env.cap_reg
		policy_set:          &env.pol_set
		clock:               env.clk
		scope_prefix:        '/robotics/tasks/acme'
	})!
	defer {
		tc.destroy()
	}
	assert tc.is_valid()

	mut ws := &world.WorldSnapshot{}
	unsafe {
		*ws = env.wm.snapshot(env.t0)!
	}
	defer {
		ws.destroy()
		unsafe { free(ws) }
	}
	mut spec := make_task_spec('acme', 'task-1')!
	defer {
		unsafe {
			(&array(&spec.constraints)).free()
			free(spec)
		}
	}
	mut tools := ['gripper_close']
	defer {
		unsafe { (&array(&tools)).free() }
	}
	sctx := SkillCheckContext{
		available_rights: capabilities.right_exec
		registered_tools: tools
		data_class:       .internal
		offline_mode:     false
		has_approval:     false
	}

	mut rep := tc.validate_and_register(env.tok_rw, spec, ws, env.t0, &env.cat, sctx)!
	assert rep.is_valid()
	assert rep.task_id() == 'task-1'
	assert rep.status() == .validated
	assert rep.is_skill_compatible()
	assert !rep.is_authorized()
	assert rep.outcome() == .succeeded
	assert rep.rejection_code() == 0
	assert rep.spec_digest().is_valid()
	assert rep.world_digest().is_valid()
	rep.destroy()
	rep.destroy()

	// Duplicate task rejected
	if _ := tc.validate_and_register(env.tok_rw, spec, ws, env.t0, &env.cat, sctx) {
		assert false
	} else {
		assert errors.code_of(err) == err_duplicate_task
		errors.destroy_error(err)
	}

	// Authorize with both right_exec capability and PolicySet allow
	mut preq := make_policy_req('acme', 'task-1')
	defer {
		unsafe {
			preq.resource.path.free()
			(&array(&preq.principal.roles)).free()
			free(preq)
		}
	}
	mut st_auth := tc.authorize_task('task-1', env.tok_all, preq, env.t0)!
	assert st_auth.is_valid()
	assert st_auth.status() == .authorized
	assert st_auth.is_authorized()
	assert st_auth.revision().value() == 2
	mut st_clone := st_auth.clone()
	assert st_clone.is_valid()
	assert st_clone.task_id() == 'task-1'
	st_clone.destroy()
	st_auth.destroy()

	// Simulation pass -> .simulated
	mut st_sim := tc.record_simulation('task-1', env.tok_rw, true, 'sim_ok', env.t0)!
	assert st_sim.status() == .simulated
	assert st_sim.is_simulated()
	assert st_sim.reason() == 'sim_ok'
	assert st_sim.revision().value() == 3
	st_sim.destroy()

	// Transition .simulated -> .completed
	mut st_done := tc.transition_state('task-1', env.tok_rw, .completed, 'done_sim',
		env.t0)!
	assert st_done.status() == .completed
	assert st_done.revision().value() == 4
	st_done.destroy()

	// Read report with right_read
	mut rep2 := tc.report('task-1', env.tok_ro)!
	assert rep2.status() == .completed
	assert rep2.is_authorized()
	assert rep2.evidence_note() == 'done_sim'
	rep2.destroy()

	// Remove terminal task and reclaim capacity
	tc.remove_terminal_task('task-1', env.tok_rw)!
	if _ := tc.report('task-1', env.tok_ro) {
		assert false
	} else {
		assert errors.code_of(err) == err_not_found
		errors.destroy_error(err)
	}
}

fn test_negative_cases_stale_skill_auth_tenant_capacity() ! {
	mut env := new_tasks_test_env('acme', false)!
	defer {
		env.destroy()
		unsafe { free(env) }
	}

	mut tc := new_coordinator(TaskConfig{
		tenant_id:           'acme'
		max_tasks:           1
		max_constraints:     1
		capability_registry: &env.cap_reg
		policy_set:          &env.pol_set
		clock:               env.clk
		scope_prefix:        '/robotics/tasks/acme'
	})!
	defer {
		tc.destroy()
	}

	// Localization .unknown -> err_stale_world
	mut ws_unloc := &world.WorldSnapshot{}
	unsafe {
		*ws_unloc = env.wm.snapshot(env.t0)!
	}
	defer {
		ws_unloc.destroy()
		unsafe { free(ws_unloc) }
	}
	mut spec1 := make_task_spec('acme', 'task-1')!
	defer {
		unsafe {
			(&array(&spec1.constraints)).free()
			free(spec1)
		}
	}
	mut tools := ['gripper_close']
	defer {
		unsafe { (&array(&tools)).free() }
	}
	sctx := SkillCheckContext{
		available_rights: capabilities.right_exec
		registered_tools: tools
		data_class:       .internal
	}
	if _ := tc.validate_and_register(env.tok_rw, spec1, ws_unloc, env.t0, &env.cat,
		sctx) {
		assert false
	} else {
		assert errors.code_of(err) == err_stale_world
		errors.destroy_error(err)
	}

	// Now set tracking localization and advance clock past require_fresh_world_age
	set_tracking_localization(mut env, env.t0)!
	mut ws_fresh := &world.WorldSnapshot{}
	unsafe {
		*ws_fresh = env.wm.snapshot(env.t0)!
	}
	defer {
		ws_fresh.destroy()
		unsafe { free(ws_fresh) }
	}
	env.mc.advance(300 * time.millisecond)!
	t_late := provenance.from_instant(env.mc.monotonic_now()!)!
	if _ := tc.validate_and_register(env.tok_rw, spec1, ws_fresh, t_late, &env.cat,
		sctx) {
		assert false
	} else {
		assert errors.code_of(err) == err_stale_world
		errors.destroy_error(err)
	}

	// Tenant mismatch
	mut spec_other := make_task_spec('other-tenant', 'task-x')!
	defer {
		unsafe {
			(&array(&spec_other.constraints)).free()
			free(spec_other)
		}
	}
	if _ := tc.validate_and_register(env.tok_other, spec_other, ws_fresh, env.t0, &env.cat,
		sctx) {
		assert false
	} else {
		assert errors.code_of(err) == err_tenant_mismatch
		errors.destroy_error(err)
	}

	// Missing right_write (read-only token)
	if _ := tc.validate_and_register(env.tok_ro, spec1, ws_fresh, env.t0, &env.cat,
		sctx) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// Incompatible skill (missing tool)
	mut no_tools := []string{}
	sctx_bad := SkillCheckContext{
		available_rights: capabilities.right_exec
		registered_tools: no_tools
		data_class:       .internal
	}
	if _ := tc.validate_and_register(env.tok_rw, spec1, ws_fresh, env.t0, &env.cat,
		sctx_bad) {
		assert false
	} else {
		assert errors.code_of(err) == err_skill_incompatible
		errors.destroy_error(err)
	}

	// Register task-1 validly, then test policy deny & capacity limit
	mut rep1 := tc.validate_and_register(env.tok_rw, spec1, ws_fresh, env.t0, &env.cat,
		sctx)!
	rep1.destroy()

	mut spec2 := make_task_spec('acme', 'task-2')!
	defer {
		unsafe {
			(&array(&spec2.constraints)).free()
			free(spec2)
		}
	}
	if _ := tc.validate_and_register(env.tok_rw, spec2, ws_fresh, env.t0, &env.cat,
		sctx) {
		assert false
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	// Missing right_exec capability
	mut preq := make_policy_req('acme', 'task-1')
	defer {
		unsafe {
			preq.resource.path.free()
			(&array(&preq.principal.roles)).free()
			free(preq)
		}
	}
	if _ := tc.authorize_task('task-1', env.tok_rw, preq, env.t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// PolicySet denies even with tok_all
	if _ := tc.authorize_task('task-1', env.tok_all, preq, env.t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// Simulation fail -> .rejected, and cannot remove non-terminal before rejection
	if _ := tc.remove_terminal_task('task-1', env.tok_rw) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_transition
		errors.destroy_error(err)
	}

	mut st_rej := tc.record_simulation('task-1', env.tok_rw, false, 'collision_detected',
		env.t0)!
	assert st_rej.status() == .rejected
	st_rej.destroy()

	mut rep_rej := tc.report('task-1', env.tok_ro)!
	assert rep_rej.status() == .rejected
	assert rep_rej.outcome() == .failed_permanent
	assert rep_rej.rejection_code() == err_invalid_spec
	rep_rej.destroy()
}

struct ReentrantTasksClockData {
mut:
	tc      &TaskCoordinator = unsafe { nil }
	tok_ro  capabilities.CapabilityToken
	calls   int
	saw_rev u64
}

fn reentrant_tasks_wall_now(data voidptr) !clock.Timestamp {
	mut ctx := unsafe { &ReentrantTasksClockData(data) }
	ctx.calls++
	if ctx.tc != unsafe { nil } {
		mut r := ctx.tc.report('task-reent', ctx.tok_ro)!
		ctx.saw_rev = r.revision().value()
		r.destroy()
	}
	return clock.from_v_time(time.unix(1700000100), .manual)
}

fn test_authorize_task_binding_order_dry_run_clear_auth_and_reentrancy() ! {
	mut env := new_tasks_test_env('acme', true)!
	defer {
		env.destroy()
		unsafe { free(env) }
	}
	set_tracking_localization(mut env, env.t0)!

	mut tc := new_coordinator(TaskConfig{
		tenant_id:           'acme'
		max_tasks:           4
		max_constraints:     4
		capability_registry: &env.cap_reg
		policy_set:          &env.pol_set
		clock:               env.clk
		scope_prefix:        '/robotics/tasks/acme'
	})!
	defer {
		tc.destroy()
	}

	mut ws := &world.WorldSnapshot{}
	unsafe {
		*ws = env.wm.snapshot(env.t0)!
	}
	defer {
		ws.destroy()
		unsafe { free(ws) }
	}
	mut tools := ['gripper_close']
	defer {
		unsafe { (&array(&tools)).free() }
	}
	sctx := SkillCheckContext{
		available_rights: capabilities.right_exec
		registered_tools: tools
		data_class:       .internal
	}
	mut spec1 := make_task_spec('acme', 'task-1')!
	defer {
		unsafe {
			(&array(&spec1.constraints)).free()
			free(spec1)
		}
	}
	mut rep1 := tc.validate_and_register(env.tok_rw, spec1, ws, env.t0, &env.cat, sctx)!
	assert rep1.revision().value() == 1
	rep1.destroy()

	// 1. Unauthorized capability check runs BEFORE task existence (missing task with tok_rw -> err_unauthorized, not err_not_found)
	mut preq_missing := make_policy_req('acme', 'nonexistent-task')
	defer {
		unsafe {
			preq_missing.resource.path.free()
			(&array(&preq_missing.principal.roles)).free()
			free(preq_missing)
		}
	}
	if _ := tc.authorize_task('nonexistent-task', env.tok_rw, preq_missing, env.t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// 2. Wrong resource path (another task's path) -> err_unauthorized
	mut preq_wrong_path := make_policy_req('acme', 'task-other')
	defer {
		unsafe {
			preq_wrong_path.resource.path.free()
			(&array(&preq_wrong_path.principal.roles)).free()
			free(preq_wrong_path)
		}
	}
	if _ := tc.authorize_task('task-1', env.tok_all, preq_wrong_path, env.t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// 3. Wrong resource kind -> err_unauthorized
	mut preq_wrong_kind := &policy.PolicyRequest{
		principal: security.Principal{
			subject:   'operator-1'
			issuer:    'auth.local'
			tenant_id: 'acme'
			roles:     ['robotics_operator']
		}
		action:    security.Action{
			verb: 'execute'
		}
		resource:  security.ResourceRef{
			kind:      'robotics.other'
			path:      '/robotics/tasks/acme/task-1'
			tenant_id: 'acme'
		}
	}
	defer {
		unsafe {
			preq_wrong_kind.resource.path.free()
			(&array(&preq_wrong_kind.principal.roles)).free()
			free(preq_wrong_kind)
		}
	}
	if _ := tc.authorize_task('task-1', env.tok_all, preq_wrong_kind, env.t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// 4. Wrong action verb -> err_unauthorized
	mut preq_wrong_verb := &policy.PolicyRequest{
		principal: security.Principal{
			subject:   'operator-1'
			issuer:    'auth.local'
			tenant_id: 'acme'
			roles:     ['robotics_operator']
		}
		action:    security.Action{
			verb: 'read'
		}
		resource:  security.ResourceRef{
			kind:      'robotics.task'
			path:      '/robotics/tasks/acme/task-1'
			tenant_id: 'acme'
		}
	}
	defer {
		unsafe {
			preq_wrong_verb.resource.path.free()
			(&array(&preq_wrong_verb.principal.roles)).free()
			free(preq_wrong_verb)
		}
	}
	if _ := tc.authorize_task('task-1', env.tok_all, preq_wrong_verb, env.t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// 5. dry_run_validate task cannot be authorized
	map_f := robotics.new_frame_id('map')!
	mut spec_dry := &TaskSpec{
		task_id:                 'task-dry'
		tenant_id:               'acme'
		goal_kind:               'pick_and_place'
		skill_name:              'pick_pallet'
		target_frame:            map_f
		mode:                    .dry_run_validate
		max_duration:            10 * time.second
		require_fresh_world_age: 200 * time.millisecond
	}
	defer {
		unsafe { free(spec_dry) }
	}
	mut rep_dry := tc.validate_and_register(env.tok_rw, spec_dry, ws, env.t0, &env.cat,
		sctx)!
	rep_dry.destroy()
	mut preq_dry := make_policy_req('acme', 'task-dry')
	defer {
		unsafe {
			preq_dry.resource.path.free()
			(&array(&preq_dry.principal.roles)).free()
			free(preq_dry)
		}
	}
	if _ := tc.authorize_task('task-dry', env.tok_all, preq_dry, env.t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_transition
		errors.destroy_error(err)
	}

	// 6. Auth cleared when transitioning .authorized -> .aborted or .rejected
	mut preq_ok := make_policy_req('acme', 'task-1')
	defer {
		unsafe {
			preq_ok.resource.path.free()
			(&array(&preq_ok.principal.roles)).free()
			free(preq_ok)
		}
	}
	mut st_auth := tc.authorize_task('task-1', env.tok_all, preq_ok, env.t0)!
	assert st_auth.is_authorized()
	st_auth.destroy()
	mut st_abort := tc.transition_state('task-1', env.tok_rw, .aborted, 'user_cancelled',
		env.t0)!
	assert !st_abort.is_authorized()
	st_abort.destroy()

	// 7. Reentrant custom clock callback during authorize_task does not deadlock
	mut clk_ctx := &ReentrantTasksClockData{
		tok_ro: env.tok_ro
	}
	defer {
		unsafe { free(clk_ctx) }
	}
	reent_clk := observe.custom_clock_ref(reentrant_tasks_wall_now, clk_ctx, bctx.system_monotonic_source())!
	mut tc_reent_box := [
		new_coordinator(TaskConfig{
			tenant_id:           'acme'
			max_tasks:           2
			max_constraints:     4
			capability_registry: &env.cap_reg
			policy_set:          &env.pol_set
			clock:               reent_clk
			scope_prefix:        '/robotics/tasks/acme'
		})!,
	]
	defer {
		tc_reent_box[0].destroy()
		unsafe { tc_reent_box.free() }
	}
	clk_ctx.tc = unsafe { &tc_reent_box[0] }
	mut spec_reent := make_task_spec('acme', 'task-reent')!
	defer {
		unsafe {
			(&array(&spec_reent.constraints)).free()
			free(spec_reent)
		}
	}
	mut rep_reent := tc_reent_box[0].validate_and_register(env.tok_rw, spec_reent, ws,
		env.t0, &env.cat, sctx)!
	rep_reent.destroy()
	mut preq_reent := make_policy_req('acme', 'task-reent')
	defer {
		unsafe {
			preq_reent.resource.path.free()
			(&array(&preq_reent.principal.roles)).free()
			free(preq_reent)
		}
	}
	mut st_reent := tc_reent_box[0].authorize_task('task-reent', env.tok_all, preq_reent,
		env.t0)!
	assert st_reent.status() == .authorized
	assert clk_ctx.calls > 0
	assert clk_ctx.saw_rev == 1
	st_reent.destroy()
}
