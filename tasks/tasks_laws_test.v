module tasks

import ai.skills
import base.clock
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

struct LawEnv {
mut:
	mc      clock.ManualClock
	clk     observe.ClockRef
	cap_reg capabilities.CapabilityRegistry
	pol_set policy.PolicySet
	om      mapping.OccupancyMap
	mr      mapping.MapRef
	loc     localization.Localizer
	src     provenance.Source
	mdl     provenance.ModelRef
	wm      world.WorldModel
	sc      schema.Schema
	cat     skills.SkillCatalog
	t0      provenance.SampleTime
	tok_rw  capabilities.CapabilityToken
	tok_all capabilities.CapabilityToken
}

fn (mut e LawEnv) destroy() {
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

fn new_law_env(with_explicit_deny bool) !&LawEnv {
	mut env := &LawEnv{}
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
	env.tok_rw = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/tasks/law-tenant'
		tenant_id:       'law-tenant'
		rights:          capabilities.right_read | capabilities.right_write
		expires_at_unix: exp
	})!
	env.tok_all = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/tasks/law-tenant'
		tenant_id:       'law-tenant'
		rights:          capabilities.right_read | capabilities.right_write | capabilities.right_exec
		expires_at_unix: exp
	})!

	mut rules := []policy.PolicyRule{cap: 2}
	unsafe { rules.flags.set(.noslices) }
	defer {
		unsafe { (&array(&rules)).free() }
	}
	rules << policy.PolicyRule{
		id:              'r-allow'
		effect:          .allow
		issuer:          'auth.local'
		tenant_id:       'law-tenant'
		subject_match:   .exact_subject
		subject:         'op-1'
		role_match:      .exact_role
		required_role:   'operator'
		action_verb:     'execute'
		resource_kind:   'robotics.task'
		resource_prefix: '/robotics/tasks/law-tenant'
		not_after_unix:  exp
	}
	if with_explicit_deny {
		rules << policy.PolicyRule{
			id:              'r-deny'
			effect:          .deny
			issuer:          'auth.local'
			tenant_id:       'law-tenant'
			subject_match:   .exact_subject
			subject:         'op-1'
			role_match:      .exact_role
			required_role:   'operator'
			action_verb:     'execute'
			resource_kind:   'robotics.task'
			resource_prefix: '/robotics/tasks/law-tenant'
			not_after_unix:  exp
		}
	}
	env.pol_set = policy.new_policy_set(policy.PolicyVersion{
		id:       'law-pol'
		revision: 1
	}, rules, policy.PolicyLimits{
		max_rules:               8
		max_roles_per_principal: 4
	})!

	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	env.om = mapping.new_occupancy_map(mapping.OccupancyGridConfig{
		map_id:             'law-map'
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
	env.src = provenance.new_source('law.loc')!
	env.mdl = provenance.new_model('law.ekf', '1.0', .kalman_filter)!
	env.wm = world.new_world_model(world.WorldConfig{
		world_id:            'w-law'
		root_frame:          map_f
		convention:          .rep103_enu
		max_facts:           4
		max_estimates:       4
		max_missing:         4
		max_observation_age: 500 * time.millisecond
		clock_domain:        .monotonic_manual
		clock_domain_id:     env.t0.domain_id()
	})!

	mut fields := [
		schema.FieldSpec{
			id:          1
			name:        'x'
			kind:        .string_t
			requirement: .required
			max_bytes:   32
		},
	]
	defer {
		unsafe { (&array(&fields)).free() }
	}
	env.sc = schema.new_schema('law_in', schema.SchemaVersion{ major: 1, minor: 0 }, fields,
		schema.SchemaLimits{
			max_fields:     4
			max_name_bytes: 32
		})!
	env.cat = skills.new_catalog(skills.CatalogConfig{
		max_skills: 4
	})!

	pose := spatial.new_pose(map_f, geometry.new_point3(0.5, 0.5, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe := &localization.PoseEstimate{}
	unsafe {
		*pe = localization.new_pose_estimate(pose, &env.src, &env.mdl, env.t0, quality.valid(),
			0.05, 0.02, 0.95, env.mr.revision())!
	}
	defer {
		pe.destroy()
		unsafe { free(pe) }
	}
	env.loc.update_pose(pe, &env.mr, env.t0)!
	mut lstat := &localization.LocalizationStatus{}
	unsafe {
		*lstat = env.loc.observe(env.t0)!
	}
	defer {
		lstat.destroy()
		unsafe { free(lstat) }
	}
	env.wm.update_localization(lstat)!

	env.cat.register(skills.SkillSpec{
		name:         'nav_skill'
		version:      '1.0.0'
		description:  'Law test skill'
		input_schema: &env.sc
	})!

	ok = true
	return env
}

fn oracle_fsm_allows(from TaskStatus, to TaskStatus) bool {
	if from == .validated && (to == .rejected || to == .aborted) {
		return true
	}
	if from == .authorized && (to == .completed || to == .aborted) {
		return true
	}
	if from == .simulated && (to == .completed || to == .aborted) {
		return true
	}
	return false
}

fn test_law_non_forgeable_authorization() ! {
	assert !dispatches_physical_actuation()
	assert !authorizes_implicitly()

	// Case 1: explicit deny in PolicySet dominates allow -> must fail even with tok_all
	mut env_deny := new_law_env(true)!
	defer {
		env_deny.destroy()
		unsafe { free(env_deny) }
	}
	mut tc_deny := new_coordinator(TaskConfig{
		tenant_id:           'law-tenant'
		max_tasks:           4
		max_constraints:     4
		capability_registry: &env_deny.cap_reg
		policy_set:          &env_deny.pol_set
		clock:               env_deny.clk
		scope_prefix:        '/robotics/tasks/law-tenant'
	})!
	defer {
		tc_deny.destroy()
	}
	mut ws_deny := &world.WorldSnapshot{}
	unsafe {
		*ws_deny = env_deny.wm.snapshot(env_deny.t0)!
	}
	defer {
		ws_deny.destroy()
		unsafe { free(ws_deny) }
	}
	map_f := robotics.new_frame_id('map')!
	mut spec_deny := &TaskSpec{
		task_id:                 't-deny'
		tenant_id:               'law-tenant'
		goal_kind:               'nav'
		skill_name:              'nav_skill'
		target_frame:            map_f
		mode:                    .simulation_only
		max_duration:            5 * time.second
		require_fresh_world_age: 200 * time.millisecond
	}
	defer {
		unsafe { free(spec_deny) }
	}
	mut no_tools := []string{}
	sctx := SkillCheckContext{
		available_rights: capabilities.right_exec
		registered_tools: no_tools
		data_class:       .internal
	}
	mut r_deny := tc_deny.validate_and_register(env_deny.tok_rw, spec_deny, ws_deny,
		env_deny.t0, &env_deny.cat, sctx)!
	r_deny.destroy()

	mut preq := &policy.PolicyRequest{
		principal: security.Principal{
			subject:   'op-1'
			issuer:    'auth.local'
			tenant_id: 'law-tenant'
			roles:     ['operator']
		}
		action:    security.Action{
			verb: 'execute'
		}
		resource:  security.ResourceRef{
			kind:      'robotics.task'
			path:      '/robotics/tasks/law-tenant/t-deny'
			tenant_id: 'law-tenant'
		}
	}
	defer {
		unsafe {
			(&array(&preq.principal.roles)).free()
			free(preq)
		}
	}
	if _ := tc_deny.authorize_task('t-deny', env_deny.tok_all, preq, env_deny.t0) {
		assert false, 'explicit deny must dominate allow'
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// Case 2: PolicySet allows, but capability lacks right_exec -> must fail; then with tok_all -> succeeds
	mut env_allow := new_law_env(false)!
	defer {
		env_allow.destroy()
		unsafe { free(env_allow) }
	}
	mut tc_allow := new_coordinator(TaskConfig{
		tenant_id:           'law-tenant'
		max_tasks:           4
		max_constraints:     4
		capability_registry: &env_allow.cap_reg
		policy_set:          &env_allow.pol_set
		clock:               env_allow.clk
		scope_prefix:        '/robotics/tasks/law-tenant'
	})!
	defer {
		tc_allow.destroy()
	}
	mut ws_allow := &world.WorldSnapshot{}
	unsafe {
		*ws_allow = env_allow.wm.snapshot(env_allow.t0)!
	}
	defer {
		ws_allow.destroy()
		unsafe { free(ws_allow) }
	}
	mut spec_allow := &TaskSpec{
		task_id:                 't-allow'
		tenant_id:               'law-tenant'
		goal_kind:               'nav'
		skill_name:              'nav_skill'
		target_frame:            map_f
		mode:                    .simulation_only
		max_duration:            5 * time.second
		require_fresh_world_age: 200 * time.millisecond
	}
	defer {
		unsafe { free(spec_allow) }
	}
	mut r_allow := tc_allow.validate_and_register(env_allow.tok_rw, spec_allow, ws_allow,
		env_allow.t0, &env_allow.cat, sctx)!
	r_allow.destroy()

	mut preq_allow := &policy.PolicyRequest{
		principal: security.Principal{
			subject:   'op-1'
			issuer:    'auth.local'
			tenant_id: 'law-tenant'
			roles:     ['operator']
		}
		action:    security.Action{
			verb: 'execute'
		}
		resource:  security.ResourceRef{
			kind:      'robotics.task'
			path:      '/robotics/tasks/law-tenant/t-allow'
			tenant_id: 'law-tenant'
		}
	}
	defer {
		unsafe {
			(&array(&preq_allow.principal.roles)).free()
			free(preq_allow)
		}
	}
	if _ := tc_allow.authorize_task('t-allow', env_allow.tok_rw, preq_allow, env_allow.t0) {
		assert false, 'missing right_exec must fail'
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	mut st_ok := tc_allow.authorize_task('t-allow', env_allow.tok_all, preq_allow,
		env_allow.t0)!
	assert st_ok.status() == .authorized
	assert st_ok.is_authorized()
	st_ok.destroy()
}

fn check_fsm_edge(mut tc TaskCoordinator, mut env LawEnv, ws &world.WorldSnapshot, map_f spatial.FrameId, sctx SkillCheckContext, seq int, f TaskStatus, t TaskStatus) ! {
	tid := 'fsm-${seq}'
	defer {
		unsafe { tid.free() }
	}
	mut spec := &TaskSpec{
		task_id:                 tid
		tenant_id:               'law-tenant'
		goal_kind:               'nav'
		skill_name:              'nav_skill'
		target_frame:            map_f
		mode:                    .simulation_only
		max_duration:            5 * time.second
		require_fresh_world_age: 200 * time.millisecond
	}
	defer {
		unsafe { free(spec) }
	}
	mut r := tc.validate_and_register(env.tok_rw, spec, ws, env.t0, &env.cat, sctx)!
	r.destroy()

	mut expected_rev := u64(1)
	if f == .authorized {
		mut preq := &policy.PolicyRequest{
			principal: security.Principal{
				subject:   'op-1'
				issuer:    'auth.local'
				tenant_id: 'law-tenant'
				roles:     ['operator']
			}
			action:    security.Action{
				verb: 'execute'
			}
			resource:  security.ResourceRef{
				kind:      'robotics.task'
				path:      '/robotics/tasks/law-tenant/${tid}'
				tenant_id: 'law-tenant'
			}
		}
		defer {
			unsafe {
				preq.resource.path.free()
				(&array(&preq.principal.roles)).free()
				free(preq)
			}
		}
		mut st := tc.authorize_task(tid, env.tok_all, preq, env.t0)!
		st.destroy()
		expected_rev++
	} else if f == .simulated {
		mut st := tc.record_simulation(tid, env.tok_rw, true, 'sim_ok', env.t0)!
		st.destroy()
		expected_rev++
	} else if f == .rejected {
		mut st := tc.transition_state(tid, env.tok_rw, .rejected, 'rej', env.t0)!
		st.destroy()
		expected_rev++
	} else if f == .aborted {
		mut st := tc.transition_state(tid, env.tok_rw, .aborted, 'abt', env.t0)!
		st.destroy()
		expected_rev++
	} else if f == .completed {
		mut st1 := tc.record_simulation(tid, env.tok_rw, true, 'sim_ok', env.t0)!
		st1.destroy()
		mut st2 := tc.transition_state(tid, env.tok_rw, .completed, 'done', env.t0)!
		st2.destroy()
		expected_rev += 2
	}

	expected_ok := oracle_fsm_allows(f, t)
	if expected_ok {
		mut st_next := tc.transition_state(tid, env.tok_rw, t, 'ok_edge', env.t0)!
		assert st_next.status() == t
		assert st_next.revision().value() == expected_rev + 1
		st_next.destroy()
	} else {
		if _ := tc.transition_state(tid, env.tok_rw, t, 'bad_edge', env.t0) {
			assert false, 'illegal transition ${f} -> ${t} must fail'
		} else {
			expected_code := if t == .unset {
				err_invalid_spec
			} else {
				err_invalid_transition
			}
			assert errors.code_of(err) == expected_code
			errors.destroy_error(err)
		}
		mut rep := tc.report(tid, env.tok_rw)!
		assert rep.status() == f
		assert rep.state.rev_val.value() == expected_rev
		rep.destroy()
	}
}

fn test_law_fsm_transition_matrix_and_atomicity() ! {
	mut env := new_law_env(false)!
	defer {
		env.destroy()
		unsafe { free(env) }
	}
	mut tc := new_coordinator(TaskConfig{
		tenant_id:           'law-tenant'
		max_tasks:           64
		max_constraints:     4
		capability_registry: &env.cap_reg
		policy_set:          &env.pol_set
		clock:               env.clk
		scope_prefix:        '/robotics/tasks/law-tenant'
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
	map_f := robotics.new_frame_id('map')!
	mut no_tools := []string{}
	sctx := SkillCheckContext{
		available_rights: capabilities.right_exec
		registered_tools: no_tools
		data_class:       .internal
	}

	from_states := [TaskStatus.validated, .authorized, .simulated, .rejected, .completed, .aborted]
	defer {
		unsafe { (&array(&from_states)).free() }
	}
	to_states := [TaskStatus.unset, .validated, .authorized, .simulated, .rejected, .completed,
		.aborted]
	defer {
		unsafe { (&array(&to_states)).free() }
	}

	mut seq := 0
	for f in from_states {
		for t in to_states {
			seq++
			check_fsm_edge(mut tc, mut env, ws, map_f, sctx, seq, f, t)!
		}
	}
}
