module safety

import base.clock
import base.errors
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.localization
import robotics.mapping
import robotics.world
import security
import security.capabilities
import security.policy
import state
import time

struct LawSafetyEnv {
mut:
	mc       clock.ManualClock
	clk      observe.ClockRef
	red      observe.Redactor
	red_ref  observe.RedactorRef
	cap_reg  capabilities.CapabilityRegistry
	pol_set  policy.PolicySet
	write_ok capabilities.CapabilityToken
	reset_ok capabilities.CapabilityToken
}

fn (mut e LawSafetyEnv) destroy() {
	e.pol_set.destroy()
	e.cap_reg.destroy()
	e.red.destroy()
	e.mc.destroy()
	unsafe { free(e) }
}

fn new_law_safety_env(with_deny bool) !&LawSafetyEnv {
	mut env := &LawSafetyEnv{}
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
		rights:          right_supervisor_write
		expires_at_unix: 1_800_000_000
	})!
	env.reset_ok = env.cap_reg.issue_root(capabilities.CapabilitySpec{
		scope:           '/robotics/safety/t1'
		tenant_id:       't1'
		rights:          right_supervisor_reset
		expires_at_unix: 1_800_000_000
	})!

	mut rules := []policy.PolicyRule{cap: 2}
	defer {
		unsafe { rules.free() }
	}
	rules << policy.PolicyRule{
		id:              'allow-law'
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
			id:              'deny-law'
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
		id:       'pol-law'
		revision: 1
	}, rules, policy.PolicyLimits{
		max_rules:               8
		max_roles_per_principal: 8
	})!
	ok = true
	return env
}

fn make_law_cfg(mut env LawSafetyEnv) SupervisorConfig {
	return SupervisorConfig{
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

fn make_law_world(t0 provenance.SampleTime) !world.WorldSnapshot {
	root := robotics.new_frame_id('world')!
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!

	mut om_box := [
		mapping.new_occupancy_map(mapping.OccupancyGridConfig{
			map_id:             'm-law'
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

	mut src := provenance.new_source('loc.law')!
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
			world_id:            'w-law'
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

fn test_law15_unobserved_and_stale_fail_closed_preserving_stop_and_latch() ! {
	mut env := new_law_safety_env(false)!
	defer {
		env.destroy()
	}
	mut obs := new_safety_observer(make_law_cfg(mut env))!
	defer {
		obs.destroy()
	}

	t0 := provenance.from_instant(env.mc.monotonic_now()!)!
	mut ws := make_law_world(t0)!
	defer {
		ws.destroy()
	}

	mut roles := ['operator']
	defer {
		unsafe { (&array(&roles)).free() }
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

	// Unobserved supervisor => .unknown_fail_closed & allowed == false
	mut dec_unobs := obs.evaluate_action(&req, &ws, t0)!
	defer {
		dec_unobs.destroy()
	}
	assert !dec_unobs.is_allowed()
	assert dec_unobs.status_ref().state() == .unknown_fail_closed

	// Nominal status becomes stale => .unknown_fail_closed & allowed == false
	mut st_nom := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-law'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'ok'
	})!
	defer {
		st_nom.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_nom)!

	env.mc.advance(600 * time.millisecond)!
	t_stale := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_eval := obs.status(t_stale)!
	defer {
		st_eval.destroy()
	}
	assert st_eval.state() == .unknown_fail_closed

	// .stop_required is preserved even when stale
	mut st_stop := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-law'
		origin:        .independent_plc
		state:         .stop_required
		observed_at:   t_stale
		max_age:       100 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'zone_breach'
	})!
	defer {
		st_stop.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_stop)!
	env.mc.advance(300 * time.millisecond)!
	t_later := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_stop_eval := obs.status(t_later)!
	defer {
		st_stop_eval.destroy()
	}
	assert st_stop_eval.state() == .stop_required
}

fn test_law15_policy_explicit_deny_dominance_and_zero_bypass() ! {
	assert !allows_policy_bypass()
	assert !is_safety_critical_controller()
	assert !certifies_iso10218()

	mut env := new_law_safety_env(true)!
	defer {
		env.destroy()
	}
	mut obs := new_safety_observer(make_law_cfg(mut env))!
	defer {
		obs.destroy()
	}

	t0 := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_nom := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-law'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'ok'
	})!
	defer {
		st_nom.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_nom)!

	mut ws := make_law_world(t0)!
	defer {
		ws.destroy()
	}
	mut roles := ['operator']
	defer {
		unsafe { (&array(&roles)).free() }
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
	assert !dec.is_allowed()
	assert !dec.policy_decision_allowed()
	assert dec.status_ref().state() == .nominal_observed
}

fn test_law15_fault_latched_requires_authorized_monotonic_reset_and_audit_chain() ! {
	mut env := new_law_safety_env(false)!
	defer {
		env.destroy()
	}
	mut obs := new_safety_observer(make_law_cfg(mut env))!
	defer {
		obs.destroy()
	}

	t0 := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_fault := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-law'
		origin:        .independent_plc
		state:         .fault_latched
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'hw_fault'
	})!
	defer {
		st_fault.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_fault)!

	env.mc.advance(50 * time.millisecond)!
	t1 := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_nom := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-law'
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

	// Cannot overwrite latched fault via ingest
	if _ := obs.ingest_supervisor_status(env.write_ok, &st_nom) {
		assert false
	} else {
		assert errors.code_of(err) == err_fault_latched
		errors.destroy_error(err)
	}

	// Authorized monotonic reset clears latch
	obs.reset_latched_fault(env.reset_ok, &st_nom)!

	mut ws := make_law_world(t1)!
	defer {
		ws.destroy()
	}
	mut roles := ['operator']
	defer {
		unsafe { (&array(&roles)).free() }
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
	mut dec := obs.evaluate_action(&req, &ws, t1)!
	defer {
		dec.destroy()
	}
	assert dec.is_allowed()
	n := obs.verify_audit_chain()!
	assert n == 1
}
