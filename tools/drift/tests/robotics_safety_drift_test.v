module main

import base.clock
import base.errors
import drift_v
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.localization
import robotics.mapping
import robotics.safety
import robotics.world
import security
import security.capabilities
import security.policy
import state
import time
import x.json2

struct DriftSafetyEnv {
mut:
	mc       clock.ManualClock
	clk      observe.ClockRef
	red      observe.Redactor
	red_ref  observe.RedactorRef
	cap_reg  capabilities.CapabilityRegistry
	pol_set  policy.PolicySet
	write_ok capabilities.CapabilityToken
	reset_ok capabilities.CapabilityToken
	read_tok capabilities.CapabilityToken
}

fn (mut e DriftSafetyEnv) destroy() {
	e.pol_set.destroy()
	e.cap_reg.destroy()
	e.red.destroy()
	e.mc.destroy()
	unsafe { free(e) }
}

fn new_drift_safety_env(with_deny bool) !&DriftSafetyEnv {
	mut env := &DriftSafetyEnv{}
	mut ok := false
	defer {
		if !ok {
			env.destroy()
		}
	}
	wall := clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
	env.mc = clock.new_manual_clock(wall, 1_000_000)!
	env.clk = observe.manual_clock_ref(env.mc)!

	mut keys := ['secret', 'token']
	defer {
		unsafe { (&array(&keys)).free() }
	}
	env.red = observe.new_redactor(observe.RedactionConfig{
		policy:          errors.RedactionPolicy{
			sensitive_keys: keys
			replacement:    '[REDACTED]'
		}
		max_key_bytes:   64
		max_value_bytes: 256
		max_input_bytes: 1024
		value_overflow:  .truncate
	})!
	env.red_ref = env.red.ref()!

	env.cap_reg = capabilities.new_registry(capabilities.RegistryConfig{
		max_capabilities:     16
		max_delegation_depth: 2
		clock:                env.clk
	})!
	env.write_ok = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/safety/t1'
		tenant_id:       't1'
		rights:          safety.right_supervisor_write
		expires_at_unix: 1_800_000_000
	})!
	env.reset_ok = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/safety/t1'
		tenant_id:       't1'
		rights:          safety.right_supervisor_reset
		expires_at_unix: 1_800_000_000
	})!
	env.read_tok = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/safety/t1'
		tenant_id:       't1'
		rights:          capabilities.right_read
		expires_at_unix: 1_800_000_000
	})!

	mut rules := []policy.PolicyRule{cap: 2}
	defer {
		unsafe { rules.free() }
	}
	rules << policy.PolicyRule{
		id:              'allow-move'
		effect:          .allow
		issuer:          'auth.local'
		tenant_id:       't1'
		subject_match:   .exact_subject
		subject:         'planner'
		role_match:      .exact_role
		required_role:   'operator'
		action_verb:     'move.plan'
		resource_kind:   'robot'
		resource_prefix: '/robotics/arm1'
		not_after_unix:  1_800_000_000
	}
	if with_deny {
		rules << policy.PolicyRule{
			id:              'deny-move'
			effect:          .deny
			issuer:          'auth.local'
			tenant_id:       't1'
			subject_match:   .any_authenticated_in_tenant
			role_match:      .any_role
			action_verb:     'move.plan'
			resource_kind:   'robot'
			resource_prefix: '/robotics/arm1'
			not_after_unix:  1_800_000_000
		}
	}
	env.pol_set = policy.new_policy_set(policy.PolicyVersion{
		id:       'pol-v1'
		revision: 1
	}, rules, policy.PolicyLimits{
		max_rules:               8
		max_roles_per_principal: 8
	})!
	ok = true
	return env
}

fn make_drift_safety_cfg(mut env DriftSafetyEnv) safety.SupervisorConfig {
	return safety.SupervisorConfig{
		tenant_id:           't1'
		supervisor_scope:    '/robotics/safety/t1'
		max_status_age:      500 * time.millisecond
		max_world_age:       500 * time.millisecond
		max_diagnostics:     16
		capability_registry: &env.cap_reg
		policy_set:          &env.pol_set
		audit_config:        security.AuditConfig{
			max_entries:          64
			max_identifier_bytes: 128
			max_detail_bytes:     256
			redactor:             env.red_ref
			clock:                env.clk
		}
		clock:               env.clk
		redactor:            env.red_ref
	}
}

fn make_drift_safety_world(t0 provenance.SampleTime) !world.WorldSnapshot {
	root := robotics.new_frame_id('world')!
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!

	mut om_box := [
		mapping.new_occupancy_map(mapping.OccupancyGridConfig{
			map_id:             'm-drift-s'
			frame:              map_f
			unit:               units.unit_meter()
			width:              8
			height:             8
			resolution:         0.25
			origin_x:           0.0
			origin_y:           0.0
			max_memory_bytes:   4096
			max_age:            2 * time.second
			occupied_threshold: 0.7
			free_threshold:     0.3
		}, t0)!,
	]
	defer {
		om_box[0].destroy()
		unsafe { om_box.free() }
	}
	mut mr_box := [om_box[0].map_ref()!]
	defer {
		mr_box[0].destroy()
		unsafe { mr_box.free() }
	}

	mut src := provenance.new_source('loc.drift')!
	defer {
		src.destroy()
	}
	mut mdl := provenance.new_model('loc.ekf', '1.0', .kalman_filter)!
	defer {
		mdl.destroy()
	}

	mut loc := localization.new_localizer(localization.LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           2 * time.second
		max_position_std:  0.5
		max_angle_std_rad: 0.2
		min_confidence:    0.5
	})!
	defer {
		loc.destroy()
	}
	pose := spatial.new_pose(map_f, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe := localization.new_pose_estimate(pose, src, mdl, t0, quality.valid(), 0.05,
		0.02, 0.95, state.new_revision(1))!
	defer {
		pe.destroy()
	}
	loc.update_pose(&pe, unsafe { &mr_box[0] }, t0)!
	mut lst := loc.observe(t0)!
	defer {
		lst.destroy()
	}

	mut wm_box := [
		world.new_world_model(world.WorldConfig{
			world_id:            'w-drift-s'
			root_frame:          root
			convention:          .rep103_enu
			max_facts:           8
			max_estimates:       8
			max_missing:         8
			max_observation_age: 2 * time.second
			clock_domain:        .monotonic_manual
			clock_domain_id:     t0.domain_id()
		})!,
	]
	defer {
		wm_box[0].destroy()
		unsafe { wm_box.free() }
	}
	wm_box[0].update_localization(&lst)!
	return wm_box[0].snapshot(t0)
}

fn safety_state_label(s safety.SafetyState) string {
	return match s {
		.unset { 'unset' }
		.unknown_fail_closed { 'unknown_fail_closed' }
		.nominal_observed { 'nominal_observed' }
		.reduced_speed_advised { 'reduced_speed_advised' }
		.stop_required { 'stop_required' }
		.fault_latched { 'fault_latched' }
	}
}

fn run_robotics_safety_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'safety_honest_predicates' {
			bool_out = safety.is_safety_critical_controller() || safety.certifies_iso10218()
			bool_sec = safety.allows_policy_bypass()
		}
		'safety_unobserved_fail_closed' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st := obs.status(t0)!
			defer {
				st.destroy()
			}
			status = safety_state_label(st.state())
			bool_out = st.is_permissive_at(t0)!
		}
		'safety_ingest_unauthorized' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'ok'
			})!
			defer {
				st.destroy()
			}
			if _ := obs.ingest_supervisor_status(env.read_tok, &st) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'safety_stale_fail_closed' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'ok'
			})!
			defer {
				st.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st)!
			env.mc.advance(600 * time.millisecond)!
			t_stale := provenance.from_instant(env.mc.monotonic_now()!)!
			mut ev := obs.status(t_stale)!
			defer {
				ev.destroy()
			}
			status = safety_state_label(ev.state())
			bool_out = ev.is_permissive_at(t_stale)!
		}
		'safety_evaluate_allowed' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'ok'
			})!
			defer {
				st.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st)!
			mut ws := make_drift_safety_world(t0)!
			defer {
				ws.destroy()
			}
			mut roles := ['operator']
			defer {
				unsafe { roles.free() }
			}
			req := policy.PolicyRequest{
				principal: security.Principal{
					subject:   'planner'
					issuer:    'auth.local'
					tenant_id: 't1'
					roles:     roles
				}
				action:    security.Action{
					verb: 'move.plan'
				}
				resource:  security.ResourceRef{
					kind:      'robot'
					tenant_id: 't1'
					path:      '/robotics/arm1/joint'
				}
			}
			mut dec := obs.evaluate_action(&req, &ws, t0)!
			defer {
				dec.destroy()
			}
			bool_out = dec.is_allowed()
			int_out = i64(obs.verify_audit_chain()!)
		}
		'safety_policy_deny_dominates' {
			mut env := new_drift_safety_env(true)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'ok'
			})!
			defer {
				st.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st)!
			mut ws := make_drift_safety_world(t0)!
			defer {
				ws.destroy()
			}
			mut roles := ['operator']
			defer {
				unsafe { roles.free() }
			}
			req := policy.PolicyRequest{
				principal: security.Principal{
					subject:   'planner'
					issuer:    'auth.local'
					tenant_id: 't1'
					roles:     roles
				}
				action:    security.Action{
					verb: 'move.plan'
				}
				resource:  security.ResourceRef{
					kind:      'robot'
					tenant_id: 't1'
					path:      '/robotics/arm1/joint'
				}
			}
			mut dec := obs.evaluate_action(&req, &ws, t0)!
			defer {
				dec.destroy()
			}
			bool_out = dec.is_allowed()
			bool_sec = dec.policy_decision_allowed()
		}
		'safety_stale_world_denies' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut ws := make_drift_safety_world(t0)!
			defer {
				ws.destroy()
			}
			env.mc.advance(600 * time.millisecond)!
			t_now := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t_now
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'ok'
			})!
			defer {
				st.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st)!
			mut roles := ['operator']
			defer {
				unsafe { roles.free() }
			}
			req := policy.PolicyRequest{
				principal: security.Principal{
					subject:   'planner'
					issuer:    'auth.local'
					tenant_id: 't1'
					roles:     roles
				}
				action:    security.Action{
					verb: 'move.plan'
				}
				resource:  security.ResourceRef{
					kind:      'robot'
					tenant_id: 't1'
					path:      '/robotics/arm1/joint'
				}
			}
			mut dec := obs.evaluate_action(&req, &ws, t_now)!
			defer {
				dec.destroy()
			}
			bool_out = dec.is_allowed()
		}
		'safety_estop_denies' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .external_safety_relay
				state:         .nominal_observed
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: true
				reason_code:   'estop_button'
			})!
			defer {
				st.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st)!
			mut ws := make_drift_safety_world(t0)!
			defer {
				ws.destroy()
			}
			mut roles := ['operator']
			defer {
				unsafe { roles.free() }
			}
			req := policy.PolicyRequest{
				principal: security.Principal{
					subject:   'planner'
					issuer:    'auth.local'
					tenant_id: 't1'
					roles:     roles
				}
				action:    security.Action{
					verb: 'move.plan'
				}
				resource:  security.ResourceRef{
					kind:      'robot'
					tenant_id: 't1'
					path:      '/robotics/arm1/joint'
				}
			}
			mut dec := obs.evaluate_action(&req, &ws, t0)!
			defer {
				dec.destroy()
			}
			bool_out = dec.is_allowed()
		}
		'safety_fault_latched_blocks_ingest' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st_fault := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .fault_latched
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'fault'
			})!
			defer {
				st_fault.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st_fault)!
			env.mc.advance(50 * time.millisecond)!
			t1 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st_nom := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t1
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'ok'
			})!
			defer {
				st_nom.destroy()
			}
			if _ := obs.ingest_supervisor_status(env.write_ok, &st_nom) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'safety_reset_latched_ok' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st_fault := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .fault_latched
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'fault'
			})!
			defer {
				st_fault.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st_fault)!
			env.mc.advance(50 * time.millisecond)!
			t1 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st_nom := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t1
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'cleared'
			})!
			defer {
				st_nom.destroy()
			}
			obs.reset_latched_fault(env.reset_ok, &st_nom)!
			mut ev := obs.status(t1)!
			defer {
				ev.destroy()
			}
			status = safety_state_label(ev.state())
			bool_out = ev.is_permissive_at(t1)!
		}
		'safety_non_monotonic_time' {
			mut env := new_drift_safety_env(false)!
			defer {
				env.destroy()
			}
			mut obs := safety.new_safety_observer(make_drift_safety_cfg(mut env))!
			defer {
				obs.destroy()
			}
			t0 := provenance.from_instant(env.mc.monotonic_now()!)!
			env.mc.advance(100 * time.millisecond)!
			t1 := provenance.from_instant(env.mc.monotonic_now()!)!
			mut st1 := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t1
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'ok'
			})!
			defer {
				st1.destroy()
			}
			obs.ingest_supervisor_status(env.write_ok, &st1)!
			mut st0 := safety.new_safety_status(safety.SafetyStatusSpec{
				supervisor_id: 'plc-1'
				origin:        .independent_plc
				state:         .nominal_observed
				observed_at:   t0
				max_age:       500 * time.millisecond
				quality:       quality.valid()
				estop_engaged: false
				reason_code:   'older'
			})!
			defer {
				st0.destroy()
			}
			if _ := obs.ingest_supervisor_status(env.write_ok, &st0) {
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

fn test_robotics_safety_contract() ! {
	cases := [
		'honest-non-controller-zero-bypass-predicates',
		'unobserved-supervisor-fails-closed',
		'ingest-status-requires-supervisor-capability',
		'stale-supervisor-status-fails-closed',
		'nominal-fresh-and-policy-allow-permits-with-audit',
		'policy-explicit-deny-overrides-nominal-supervisor',
		'stale-world-denies-action-despite-nominal-supervisor',
		'estop-engaged-denies-even-when-policy-allows',
		'fault-latched-requires-explicit-reset',
		'authorized-reset-clears-latched-fault',
		'reject-non-monotonic-supervisor-timestamp',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-safety'
		test:     'tools.drift.tests.robotics_safety_drift_test#test_robotics_safety_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_safety_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
