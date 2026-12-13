module main

import ai.skills
import base.clock
import base.errors
import codec.schema
import drift_v
import geometry
import geometry.spatial
import kernels.units
import observe
import observations.provenance
import observations.quality
import robotics
import robotics.localization
import robotics.mapping
import robotics.tasks as rtasks
import robotics.world
import security
import security.capabilities
import security.policy
import time
import x.json2

struct DriftTasksEnv {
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
	tok_other capabilities.CapabilityToken
}

fn (mut e DriftTasksEnv) destroy() {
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

fn new_drift_tasks_env(allow_exec bool) !DriftTasksEnv {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	mut ok := false
	defer {
		if !ok {
			mc.destroy()
		}
	}
	clk := observe.manual_clock_ref(mc)!
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mut cap_reg := capabilities.new_registry(capabilities.RegistryConfig{
		max_capabilities:     16
		max_delegation_depth: 4
		clock:                clk
	})!
	defer {
		if !ok {
			cap_reg.destroy()
		}
	}
	exp := i64(1700003600)
	tok_all := cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/tasks/acme'
		tenant_id:       'acme'
		rights:          capabilities.right_read | capabilities.right_write | capabilities.right_exec
		expires_at_unix: exp
	})!
	tok_rw := cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/tasks/acme'
		tenant_id:       'acme'
		rights:          capabilities.right_read | capabilities.right_write
		expires_at_unix: exp
	})!
	tok_other := cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/tasks/other'
		tenant_id:       'other'
		rights:          capabilities.right_read | capabilities.right_write | capabilities.right_exec
		expires_at_unix: exp
	})!

	mut rules := []policy.PolicyRule{cap: 1}
	unsafe { rules.flags.set(.noslices) }
	defer {
		unsafe { (&array(&rules)).free() }
	}
	rules << policy.PolicyRule{
		id:              if allow_exec { 'allow-exec' } else { 'deny-exec' }
		effect:          if allow_exec {
			security.DecisionEffect.allow
		} else {
			security.DecisionEffect.deny
		}
		issuer:          'auth.local'
		tenant_id:       'acme'
		subject_match:   .exact_subject
		subject:         'op-1'
		role_match:      .exact_role
		required_role:   'operator'
		action_verb:     'execute'
		resource_kind:   'robotics.task'
		resource_prefix: '/robotics/tasks/acme'
		not_after_unix:  exp
	}
	mut pol_set := policy.new_policy_set(policy.PolicyVersion{
		id:       'drift-pol'
		revision: 1
	}, rules, policy.PolicyLimits{
		max_rules:               8
		max_roles_per_principal: 4
	})!
	defer {
		if !ok {
			pol_set.destroy()
		}
	}

	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	mut om := mapping.new_occupancy_map(mapping.OccupancyGridConfig{
		map_id:             'drift-map'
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
	}, t0)!
	defer {
		if !ok {
			om.destroy()
		}
	}
	mut mr := om.map_ref()!
	defer {
		if !ok {
			mr.destroy()
		}
	}
	mut loc := localization.new_localizer(localization.LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.25
		max_angle_std_rad: 0.1
		min_confidence:    0.5
	})!
	defer {
		if !ok {
			loc.destroy()
		}
	}
	mut src := provenance.new_source('drift.loc')!
	defer {
		if !ok {
			src.destroy()
		}
	}
	mut mdl := provenance.new_model('drift.ekf', '1.0', .kalman_filter)!
	defer {
		if !ok {
			mdl.destroy()
		}
	}
	mut wm := world.new_world_model(world.WorldConfig{
		world_id:            'w-drift-tasks'
		root_frame:          map_f
		convention:          .rep103_enu
		max_facts:           4
		max_estimates:       4
		max_missing:         4
		max_observation_age: 500 * time.millisecond
		clock_domain:        .monotonic_manual
		clock_domain_id:     t0.domain_id()
	})!
	defer {
		if !ok {
			wm.destroy()
		}
	}
	pose := spatial.new_pose(map_f, geometry.new_point3(1.0, 1.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe := localization.new_pose_estimate(pose, &src, &mdl, t0, quality.valid(),
		0.05, 0.02, 0.95, mr.revision())!
	defer {
		pe.destroy()
	}
	loc.update_pose(&pe, &mr, t0)!
	mut lstat := loc.observe(t0)!
	defer {
		lstat.destroy()
	}
	wm.update_localization(&lstat)!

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
	mut sc := schema.new_schema('drift_in', schema.SchemaVersion{ major: 1, minor: 0 },
		fields, schema.SchemaLimits{
			max_fields:     4
			max_name_bytes: 32
		})!
	defer {
		if !ok {
			sc.destroy()
		}
	}
	mut cat := skills.new_catalog(skills.CatalogConfig{
		max_skills: 4
	})!
	defer {
		if !ok {
			cat.destroy()
		}
	}
	mut tools := ['gripper']
	defer {
		unsafe { (&array(&tools)).free() }
	}
	cat.register(skills.SkillSpec{
		name:         'pick'
		version:      '1.0.0'
		description:  'Pick skill'
		input_schema: &sc
		tool_names:   tools
	})!

	ok = true
	return DriftTasksEnv{
		mc:        mc
		clk:       clk
		cap_reg:   cap_reg
		pol_set:   pol_set
		om:        om
		mr:        mr
		loc:       loc
		src:       src
		mdl:       mdl
		wm:        wm
		sc:        sc
		cat:       cat
		t0:        t0
		tok_all:   tok_all
		tok_rw:    tok_rw
		tok_other: tok_other
	}
}

fn drift_task_status_str(s rtasks.TaskStatus) string {
	return match s {
		.unset { 'unset' }
		.validated { 'validated' }
		.authorized { 'authorized' }
		.simulated { 'simulated' }
		.rejected { 'rejected' }
		.completed { 'completed' }
		.aborted { 'aborted' }
	}
}

fn run_robotics_tasks_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := true
	mut err_code := ''
	mut category := ''
	mut status := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut num_out := 0.0
	mut num_sec := 0.0
	mut before_rev := i64(0)
	mut after_rev := i64(0)
	mut bool_out := false
	mut bool_sec := false
	mut text_out := ''
	observed_writes := []string{}

	match op {
		'tasks_honest_predicates' {
			bool_out = rtasks.dispatches_physical_actuation()
			bool_sec = rtasks.authorizes_implicitly()
		}
		'tasks_validate_ok' {
			mut env := new_drift_tasks_env(true)!
			defer {
				env.destroy()
			}
			mut tc := rtasks.new_coordinator(rtasks.TaskConfig{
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
			mut ws := env.wm.snapshot(env.t0)!
			defer {
				ws.destroy()
			}
			map_f := robotics.new_frame_id('map')!
			spec := rtasks.TaskSpec{
				task_id:                 't-1'
				tenant_id:               'acme'
				goal_kind:               'pick'
				skill_name:              'pick'
				target_frame:            map_f
				mode:                    .simulation_only
				max_duration:            5 * time.second
				require_fresh_world_age: 200 * time.millisecond
			}
			mut tools := ['gripper']
			defer {
				unsafe { (&array(&tools)).free() }
			}
			sctx := rtasks.SkillCheckContext{
				available_rights: capabilities.right_exec
				registered_tools: tools
				data_class:       .internal
			}
			mut rep := tc.validate_and_register(env.tok_rw, &spec, &ws, env.t0, &env.cat,
				sctx)!
			defer {
				rep.destroy()
			}
			status = drift_task_status_str(rep.status())
			bool_out = rep.is_skill_compatible()
			bool_sec = rep.is_authorized()
		}
		'tasks_reject_stale_world' {
			mut env := new_drift_tasks_env(true)!
			defer {
				env.destroy()
			}
			mut tc := rtasks.new_coordinator(rtasks.TaskConfig{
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
			mut ws := env.wm.snapshot(env.t0)!
			defer {
				ws.destroy()
			}
			env.mc.advance(500 * time.millisecond)!
			t_late := provenance.from_instant(env.mc.monotonic_now()!)!
			map_f := robotics.new_frame_id('map')!
			spec := rtasks.TaskSpec{
				task_id:                 't-stale'
				tenant_id:               'acme'
				goal_kind:               'pick'
				skill_name:              'pick'
				target_frame:            map_f
				mode:                    .simulation_only
				max_duration:            5 * time.second
				require_fresh_world_age: 100 * time.millisecond
			}
			mut tools := ['gripper']
			defer {
				unsafe { (&array(&tools)).free() }
			}
			sctx := rtasks.SkillCheckContext{
				available_rights: capabilities.right_exec
				registered_tools: tools
				data_class:       .internal
			}
			if _ := tc.validate_and_register(env.tok_rw, &spec, &ws, t_late, &env.cat,
				sctx) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'tasks_reject_incompatible_skill' {
			mut env := new_drift_tasks_env(true)!
			defer {
				env.destroy()
			}
			mut tc := rtasks.new_coordinator(rtasks.TaskConfig{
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
			mut ws := env.wm.snapshot(env.t0)!
			defer {
				ws.destroy()
			}
			map_f := robotics.new_frame_id('map')!
			spec := rtasks.TaskSpec{
				task_id:                 't-skill'
				tenant_id:               'acme'
				goal_kind:               'pick'
				skill_name:              'pick'
				target_frame:            map_f
				mode:                    .simulation_only
				max_duration:            5 * time.second
				require_fresh_world_age: 200 * time.millisecond
			}
			mut no_tools := []string{}
			sctx := rtasks.SkillCheckContext{
				available_rights: capabilities.right_exec
				registered_tools: no_tools
				data_class:       .internal
			}
			if _ := tc.validate_and_register(env.tok_rw, &spec, &ws, env.t0, &env.cat,
				sctx) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'tasks_authorize_ok', 'tasks_authorize_denied_decision', 'tasks_authorize_missing_cap' {
			allow_pol := op != 'tasks_authorize_denied_decision'
			mut env := new_drift_tasks_env(allow_pol)!
			defer {
				env.destroy()
			}
			mut tc := rtasks.new_coordinator(rtasks.TaskConfig{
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
			mut ws := env.wm.snapshot(env.t0)!
			defer {
				ws.destroy()
			}
			map_f := robotics.new_frame_id('map')!
			spec := rtasks.TaskSpec{
				task_id:                 't-auth'
				tenant_id:               'acme'
				goal_kind:               'pick'
				skill_name:              'pick'
				target_frame:            map_f
				mode:                    .simulation_only
				max_duration:            5 * time.second
				require_fresh_world_age: 200 * time.millisecond
			}
			mut tools := ['gripper']
			defer {
				unsafe { (&array(&tools)).free() }
			}
			sctx := rtasks.SkillCheckContext{
				available_rights: capabilities.right_exec
				registered_tools: tools
				data_class:       .internal
			}
			mut r := tc.validate_and_register(env.tok_rw, &spec, &ws, env.t0, &env.cat,
				sctx)!
			r.destroy()

			preq := policy.PolicyRequest{
				principal: security.Principal{
					subject:   'op-1'
					issuer:    'auth.local'
					tenant_id: 'acme'
					roles:     ['operator']
				}
				action:    security.Action{
					verb: 'execute'
				}
				resource:  security.ResourceRef{
					kind:      'robotics.task'
					path:      '/robotics/tasks/acme/t-auth'
					tenant_id: 'acme'
				}
			}
			defer {
				unsafe { (&array(&preq.principal.roles)).free() }
			}
			tok := if op == 'tasks_authorize_missing_cap' { env.tok_rw } else { env.tok_all }
			if mut st := tc.authorize_task('t-auth', tok, &preq, env.t0) {
				status = drift_task_status_str(st.status())
				bool_out = st.is_authorized()
				st.destroy()
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'tasks_report_missing_cap' {
			mut env := new_drift_tasks_env(true)!
			defer {
				env.destroy()
			}
			mut tc := rtasks.new_coordinator(rtasks.TaskConfig{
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
			mut ws := env.wm.snapshot(env.t0)!
			defer {
				ws.destroy()
			}
			map_f := robotics.new_frame_id('map')!
			spec := rtasks.TaskSpec{
				task_id:                 't-rep'
				tenant_id:               'acme'
				goal_kind:               'pick'
				skill_name:              'pick'
				target_frame:            map_f
				mode:                    .simulation_only
				max_duration:            5 * time.second
				require_fresh_world_age: 200 * time.millisecond
			}
			mut tools := ['gripper']
			defer {
				unsafe { (&array(&tools)).free() }
			}
			sctx := rtasks.SkillCheckContext{
				available_rights: capabilities.right_exec
				registered_tools: tools
				data_class:       .internal
			}
			mut r := tc.validate_and_register(env.tok_rw, &spec, &ws, env.t0, &env.cat,
				sctx)!
			r.destroy()
			if mut r2 := tc.report('t-rep', capabilities.CapabilityToken{}) {
				r2.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'tasks_illegal_transition' {
			mut env := new_drift_tasks_env(true)!
			defer {
				env.destroy()
			}
			mut tc := rtasks.new_coordinator(rtasks.TaskConfig{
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
			mut ws := env.wm.snapshot(env.t0)!
			defer {
				ws.destroy()
			}
			map_f := robotics.new_frame_id('map')!
			spec := rtasks.TaskSpec{
				task_id:                 't-fsm'
				tenant_id:               'acme'
				goal_kind:               'pick'
				skill_name:              'pick'
				target_frame:            map_f
				mode:                    .simulation_only
				max_duration:            5 * time.second
				require_fresh_world_age: 200 * time.millisecond
			}
			mut tools := ['gripper']
			defer {
				unsafe { (&array(&tools)).free() }
			}
			sctx := rtasks.SkillCheckContext{
				available_rights: capabilities.right_exec
				registered_tools: tools
				data_class:       .internal
			}
			mut r := tc.validate_and_register(env.tok_rw, &spec, &ws, env.t0, &env.cat,
				sctx)!
			before_rev = i64(r.revision().value())
			r.destroy()
			if mut st := tc.transition_state('t-fsm', env.tok_rw, .completed, 'illegal_jump',
				env.t0) {
				st.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			mut r_after := tc.report('t-fsm', env.tok_rw)!
			after_rev = i64(r_after.revision().value())
			r_after.destroy()
		}
		'tasks_tenant_mismatch' {
			mut env := new_drift_tasks_env(true)!
			defer {
				env.destroy()
			}
			mut tc := rtasks.new_coordinator(rtasks.TaskConfig{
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
			mut ws := env.wm.snapshot(env.t0)!
			defer {
				ws.destroy()
			}
			map_f := robotics.new_frame_id('map')!
			spec := rtasks.TaskSpec{
				task_id:                 't-tenant'
				tenant_id:               'other'
				goal_kind:               'pick'
				skill_name:              'pick'
				target_frame:            map_f
				mode:                    .simulation_only
				max_duration:            5 * time.second
				require_fresh_world_age: 200 * time.millisecond
			}
			mut tools := ['gripper']
			defer {
				unsafe { (&array(&tools)).free() }
			}
			sctx := rtasks.SkillCheckContext{
				available_rights: capabilities.right_exec
				registered_tools: tools
				data_class:       .internal
			}
			if _ := tc.validate_and_register(env.tok_other, &spec, &ws, env.t0, &env.cat,
				sctx) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		else {
			return error('unsupported operation: ${op}')
		}
	}

	mut obs_map := map[string]json2.Any{}
	obs_map['ok'] = json2.Any(ok)
	obs_map['error_code'] = json2.Any(err_code)
	obs_map['category'] = json2.Any(category)
	obs_map['status'] = json2.Any(status)
	obs_map['int_output'] = json2.Any(int_out)
	obs_map['int_secondary'] = json2.Any(int_sec)
	obs_map['num_output'] = json2.Any(num_out)
	obs_map['num_secondary'] = json2.Any(num_sec)
	obs_map['before_rev'] = json2.Any(before_rev)
	obs_map['after_rev'] = json2.Any(after_rev)
	obs_map['bool_output'] = json2.Any(bool_out)
	obs_map['bool_secondary'] = json2.Any(bool_sec)
	obs_map['text_output'] = json2.Any(text_out)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			obs.free()
			if err_code != '' {
				err_code.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, observed_writes)
	}
}

fn test_robotics_tasks_contract() ! {
	cases := [
		'honest-no-dispatch-and-no-implicit-auth-predicates',
		'validate-spec-against-fresh-world-and-skill',
		'validate-rejects-stale-world',
		'validate-rejects-incompatible-skill',
		'authorize-requires-bound-capability-and-policy-allow',
		'authorize-rejects-denied-policy',
		'authorize-rejects-missing-exec-capability',
		'report-rejects-missing-read-capability',
		'reject-illegal-fsm-transition-atomically',
		'reject-cross-tenant-task-spec',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-tasks'
		test:     'tools.drift.tests.robotics_tasks_drift_test#test_robotics_tasks_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_tasks_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
