module safety

import base.clock
import base.context as bctx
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

struct SafetyTestEnv {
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

fn (mut e SafetyTestEnv) destroy() {
	e.pol_set.destroy()
	e.cap_reg.destroy()
	e.red.destroy()
	e.mc.destroy()
	unsafe { free(e) }
}

fn new_safety_test_env(with_deny_rule bool) !&SafetyTestEnv {
	mut env := &SafetyTestEnv{}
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
	if with_deny_rule {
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

fn make_safety_cfg(mut env SafetyTestEnv, max_diags int) SupervisorConfig {
	return SupervisorConfig{
		tenant_id:           't1'
		supervisor_scope:    '/robotics/safety/t1'
		max_status_age:      500 * time.millisecond
		max_world_age:       500 * time.millisecond
		max_diagnostics:     max_diags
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

fn make_tracked_world_snapshot(t0 provenance.SampleTime) !world.WorldSnapshot {
	return make_tracked_world_snapshot_ext(t0)
}

fn make_tracked_world_snapshot_ext(t0 provenance.SampleTime) !world.WorldSnapshot {
	root := robotics.new_frame_id('world')!
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!

	mut om_box := [
		mapping.new_occupancy_map(mapping.OccupancyGridConfig{
			map_id:             'm-safety'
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

	mut src := provenance.new_source('loc.test')!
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
			world_id:            'w-safety'
			root_frame:          root
			convention:          .rep103_enu
			max_facts:           8
			max_estimates:       8
			max_missing:         8
			max_observation_age: 2 * time.second
			clock_domain:        t0.domain()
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

fn test_honest_predicates_and_scope() ! {
	assert !is_safety_critical_controller()
	assert !allows_policy_bypass()
	assert !certifies_iso10218()

	sc := scope_for_supervisor('t1')!
	defer {
		unsafe { sc.free() }
	}
	assert sc == '/robotics/safety/t1'

	for bad in ['', '.', '..', 't1/sub'] {
		if _ := scope_for_supervisor(bad) {
			assert false
		} else {
			assert errors.code_of(err) == err_invalid_input
			errors.destroy_error(err)
		}
	}
}

fn test_safety_status_validation_estop_coercion_and_eval() ! {
	if _ := new_safety_status(SafetyStatusSpec{}) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	wall := clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
	mut mc_box := [clock.new_manual_clock(wall, 1_000_000)!]
	defer {
		mc_box[0].destroy()
		unsafe { mc_box.free() }
	}
	t0 := provenance.from_instant(mc_box[0].monotonic_now()!)!
	mc_box[0].advance(600 * time.millisecond)!
	t_stale := provenance.from_instant(mc_box[0].monotonic_now()!)!

	mut st_nom_box := [
		new_safety_status(SafetyStatusSpec{
			supervisor_id: 'plc-1'
			origin:        .independent_plc
			state:         .nominal_observed
			observed_at:   t0
			max_age:       500 * time.millisecond
			quality:       quality.valid()
			estop_engaged: false
			reason_code:   'ok'
		})!,
	]
	defer {
		st_nom_box[0].destroy()
		unsafe { st_nom_box.free() }
	}
	assert st_nom_box[0].is_valid()
	assert st_nom_box[0].supervisor_id() == 'plc-1'
	assert st_nom_box[0].origin() == .independent_plc
	assert st_nom_box[0].state() == .nominal_observed
	assert !st_nom_box[0].estop_engaged()
	assert st_nom_box[0].reason_code() == 'ok'

	perm0 := st_nom_box[0].is_permissive_at(t0)!
	assert perm0
	perm_stale := st_nom_box[0].is_permissive_at(t_stale)!
	assert !perm_stale

	mut ev_stale_box := [st_nom_box[0].evaluate_at(t_stale)!]
	assert ev_stale_box[0].state() == .unknown_fail_closed
	ev_stale_box[0].destroy()
	unsafe { ev_stale_box.free() }

	// Estop coercion & preservation even when stale
	mut st_estop_box := [
		new_safety_status(SafetyStatusSpec{
			supervisor_id: 'plc-1'
			origin:        .external_safety_relay
			state:         .nominal_observed
			observed_at:   t0
			max_age:       500 * time.millisecond
			quality:       quality.valid()
			estop_engaged: true
			reason_code:   'estop_button'
		})!,
	]
	defer {
		st_estop_box[0].destroy()
		unsafe { st_estop_box.free() }
	}
	assert st_estop_box[0].state() == .stop_required
	assert st_estop_box[0].estop_engaged()
	perm_estop := st_estop_box[0].is_permissive_at(t0)!
	assert !perm_estop
	mut ev_estop_stale_box := [st_estop_box[0].evaluate_at(t_stale)!]
	assert ev_estop_stale_box[0].state() == .stop_required
	ev_estop_stale_box[0].destroy()
	unsafe { ev_estop_stale_box.free() }

	// Cross-domain rejection
	t_ext := provenance.from_device_clock(77, 1_000_000)!
	if _ := st_nom_box[0].evaluate_at(t_ext) {
		assert false
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	// Clone & idempotent destroy
	mut st_clone_box := [st_nom_box[0].clone()]
	assert st_clone_box[0].is_valid()
	st_clone_box[0].destroy()
	st_clone_box[0].destroy()
	assert !st_clone_box[0].is_valid()
	unsafe { st_clone_box.free() }
}

fn test_supervisor_config_and_observer_lifecycle() ! {
	if _ := new_safety_observer(SupervisorConfig{}) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	mut env := new_safety_test_env(false)!
	defer {
		env.destroy()
	}

	mut bad_cfg := make_safety_cfg(mut env, 8)
	bad_cfg = SupervisorConfig{
		...bad_cfg
		supervisor_scope: '/robotics/safety/other'
	}
	if _ := new_safety_observer(bad_cfg) {
		assert false
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	mut obs := new_safety_observer(make_safety_cfg(mut env, 8))!
	defer {
		obs.destroy()
	}
	assert obs.is_valid()
	t0 := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st0 := obs.status(t0)!
	defer {
		st0.destroy()
	}
	assert st0.state() == .unknown_fail_closed
	assert st0.supervisor_id() == 'unobserved'

	obs.destroy()
	obs.destroy()
	assert !obs.is_valid()
	if _ := obs.status(t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
}

fn test_capability_gated_ingest_monotonic_and_latch_reset() ! {
	mut env := new_safety_test_env(false)!
	defer {
		env.destroy()
	}
	mut obs := new_safety_observer(make_safety_cfg(mut env, 8))!
	defer {
		obs.destroy()
	}

	t0 := provenance.from_instant(env.mc.monotonic_now()!)!
	env.mc.advance(100 * time.millisecond)!
	t1 := provenance.from_instant(env.mc.monotonic_now()!)!
	env.mc.advance(100 * time.millisecond)!
	t2 := provenance.from_instant(env.mc.monotonic_now()!)!

	mut st_t1 := new_safety_status(SafetyStatusSpec{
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
		st_t1.destroy()
	}

	// Wrong capability right fails with err_unauthorized
	if _ := obs.ingest_supervisor_status(env.read_tok, &st_t1) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	obs.ingest_supervisor_status(env.write_ok, &st_t1)!

	// Non-monotonic timestamp fails atomically
	mut st_t0 := new_safety_status(SafetyStatusSpec{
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
		st_t0.destroy()
	}
	if _ := obs.ingest_supervisor_status(env.write_ok, &st_t0) {
		assert false
	} else {
		assert errors.code_of(err) == err_non_monotonic_time
		errors.destroy_error(err)
	}

	// Latch fault
	mut st_fault := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .fault_latched
		observed_at:   t1
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'overcurrent'
	})!
	defer {
		st_fault.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_fault)!

	mut st_t2 := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t2
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'cleared'
	})!
	defer {
		st_t2.destroy()
	}

	// Normal ingest blocked while latched
	if _ := obs.ingest_supervisor_status(env.write_ok, &st_t2) {
		assert false
	} else {
		assert errors.code_of(err) == err_fault_latched
		errors.destroy_error(err)
	}

	// Reset requires right_supervisor_reset
	if _ := obs.reset_latched_fault(env.write_ok, &st_t2) {
		assert false
	} else {
		assert errors.code_of(err) == err_unauthorized
		errors.destroy_error(err)
	}

	// Reset requires strictly newer timestamp
	if _ := obs.reset_latched_fault(env.reset_ok, &st_t1) {
		assert false
	} else {
		assert errors.code_of(err) == err_non_monotonic_time
		errors.destroy_error(err)
	}

	// Authorized monotonic reset clears latch
	obs.reset_latched_fault(env.reset_ok, &st_t2)!
	mut st_now := obs.status(t2)!
	defer {
		st_now.destroy()
	}
	assert st_now.state() == .nominal_observed
}

fn test_evaluate_action_world_policy_redaction_and_diagnostics() ! {
	mut env := new_safety_test_env(false)!
	defer {
		env.destroy()
	}
	mut obs := new_safety_observer(make_safety_cfg(mut env, 2))!
	defer {
		obs.destroy()
	}

	t0 := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_nom := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'nominal'
	})!
	defer {
		st_nom.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_nom)!

	mut ws := make_tracked_world_snapshot(t0)!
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

	mut dec1 := obs.evaluate_action(&req, &ws, t0)!
	defer {
		dec1.destroy()
	}
	assert dec1.is_valid()
	assert dec1.is_allowed()
	assert dec1.policy_decision_allowed()
	assert dec1.status_ref().state() == .nominal_observed
	assert dec1.diagnostic_ref().audit_seq() == 1

	// Stale world denies despite nominal supervisor and policy allow
	env.mc.advance(600 * time.millisecond)!
	t_stale := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_fresh := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t_stale
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'nominal'
	})!
	defer {
		st_fresh.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_fresh)!

	mut dec2 := obs.evaluate_action(&req, &ws, t_stale)!
	defer {
		dec2.destroy()
	}
	assert !dec2.is_allowed()
	assert dec2.policy_decision_allowed()
	assert dec2.diagnostic_ref().code() == 'world_stale_or_unlocalized'

	// Bounded diagnostics (max_diagnostics == 2) + redaction check on 3rd eval
	mut st_estop := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t_stale
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: true
		reason_code:   'secret=abc123'
	})!
	defer {
		st_estop.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_estop)!
	mut dec3 := obs.evaluate_action(&req, &ws, t_stale)!
	defer {
		dec3.destroy()
	}
	assert !dec3.is_allowed()
	assert !dec3.diagnostic_ref().reason().contains('abc123')
	assert obs.diagnostic_count() == 2

	mut d0 := obs.diagnostic_at(0)!
	defer {
		d0.destroy()
	}
	assert d0.audit_seq() == 2

	chain_len := obs.verify_audit_chain()!
	assert chain_len == 3
}

struct ReentrantSafetyClockData {
mut:
	obs   &SafetyObserver = unsafe { nil }
	calls int
	diags int
}

fn reentrant_safety_wall_now(data voidptr) !clock.Timestamp {
	mut ctx := unsafe { &ReentrantSafetyClockData(data) }
	ctx.calls++
	if ctx.obs != unsafe { nil } {
		ctx.diags = ctx.obs.diagnostic_count()
	}
	return clock.from_v_time(time.unix(1700000100), .manual)
}

fn test_equal_timestamp_precedence_effective_max_age_and_reentrant_clock() ! {
	mut env := new_safety_test_env(false)!
	defer {
		env.destroy()
	}
	mut obs := new_safety_observer(make_safety_cfg(mut env, 4))!
	defer {
		obs.destroy()
	}
	t0 := provenance.from_instant(env.mc.monotonic_now()!)!

	// 1. Nominal -> e-stop at equal timestamp t0 is allowed (escalation)
	mut st_nom := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       5 * time.second
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'nominal'
	})!
	defer {
		st_nom.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_nom)!

	// Check effective max_age: st_nom had 5s, cfg.max_status_age is 500ms -> returned status must expire at t0 + 600ms!
	mut st_eval := obs.status(t0)!
	defer {
		st_eval.destroy()
	}
	assert st_eval.state() == .nominal_observed
	env.mc.advance(600 * time.millisecond)!
	t_600ms := provenance.from_instant(env.mc.monotonic_now()!)!
	mut st_eval_late := st_eval.evaluate_at(t_600ms)!
	defer {
		st_eval_late.destroy()
	}
	assert st_eval_late.state() == .unknown_fail_closed

	mut st_estop := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: true
		reason_code:   'estop_hit'
	})!
	defer {
		st_estop.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_estop)!

	// 2. E-stop -> nominal at equal timestamp t0 is rejected (err_non_monotonic_time)
	if _ := obs.ingest_supervisor_status(env.write_ok, &st_nom) {
		assert false
	} else {
		assert errors.code_of(err) == err_non_monotonic_time
		errors.destroy_error(err)
	}

	// 3. Strictly newer nominal at t_600ms is accepted
	mut st_nom_new := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-1'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t_600ms
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'recovered'
	})!
	defer {
		st_nom_new.destroy()
	}
	obs.ingest_supervisor_status(env.write_ok, &st_nom_new)!
	mut st_after := obs.status(t_600ms)!
	defer {
		st_after.destroy()
	}
	assert st_after.state() == .nominal_observed

	// 4. Reentrant custom clock callback in policy.authorize during evaluate_action does not deadlock
	mut clk_ctx := &ReentrantSafetyClockData{}
	defer {
		unsafe { free(clk_ctx) }
	}
	reent_clk := observe.custom_clock_ref(reentrant_safety_wall_now, clk_ctx, bctx.system_monotonic_source())!
	mut cfg_reent := make_safety_cfg(mut env, 4)
	cfg_reent = SupervisorConfig{
		tenant_id:           cfg_reent.tenant_id
		supervisor_scope:    cfg_reent.supervisor_scope
		max_status_age:      cfg_reent.max_status_age
		max_world_age:       cfg_reent.max_world_age
		max_diagnostics:     cfg_reent.max_diagnostics
		capability_registry: cfg_reent.capability_registry
		policy_set:          cfg_reent.policy_set
		audit_config:        cfg_reent.audit_config
		clock:               reent_clk
		redactor:            cfg_reent.redactor
	}
	mut obs_reent_box := [new_safety_observer(cfg_reent)!]
	defer {
		obs_reent_box[0].destroy()
		unsafe { obs_reent_box.free() }
	}
	clk_ctx.obs = unsafe { &obs_reent_box[0] }
	obs_reent_box[0].ingest_supervisor_status(env.write_ok, &st_nom_new)!
	mut ws := make_tracked_world_snapshot(t_600ms)!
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
	mut dec := obs_reent_box[0].evaluate_action(&req, &ws, t_600ms)!
	defer {
		dec.destroy()
	}
	assert dec.is_allowed()
	assert clk_ctx.calls > 0
}

fn assert_status_not_permissive_at(st &SafetyStatus, now provenance.SampleTime) ! {
	perm := st.is_permissive_at(now)!
	assert !perm
}

fn test_hardening_overflow_staleness_and_equal_ts_non_nominal_quality() ! {
	mut env := new_safety_test_env(false)!
	defer {
		env.destroy()
	}
	mut obs := new_safety_observer(make_safety_cfg(mut env, 8))!
	defer {
		obs.destroy()
	}

	// S1: Extreme staleness exceeding max_i64 ns (provenance.err_overflow) must fail closed
	//     to .unknown_fail_closed for nominal/reduced_speed and preserve .stop_required/.fault_latched.
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!

	mut st_nom := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-ovf'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'nominal'
	})!
	defer {
		st_nom.destroy()
	}
	mut ev_nom := st_nom.evaluate_at(t_far)!
	defer {
		ev_nom.destroy()
	}
	assert ev_nom.state() == .unknown_fail_closed
	assert_status_not_permissive_at(&st_nom, t_far)!

	mut st_stop := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-ovf'
		origin:        .independent_plc
		state:         .stop_required
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.valid()
		estop_engaged: true
		reason_code:   'estop_latched'
	})!
	defer {
		st_stop.destroy()
	}
	mut ev_stop := st_stop.evaluate_at(t_far)!
	defer {
		ev_stop.destroy()
	}
	assert ev_stop.state() == .stop_required
	assert ev_stop.estop_engaged()
	assert_status_not_permissive_at(&st_stop, t_far)!

	obs.ingest_supervisor_status(env.write_ok, &st_nom)!
	mut st_obs_far := obs.status(t_far)!
	defer {
		st_obs_far.destroy()
	}
	assert st_obs_far.state() == .unknown_fail_closed

	// evaluate_action with extremely stale supervisor must deny and record audit entry (not fail with error).
	mut ws_far := make_tracked_world_snapshot_ext(t_far)!
	defer {
		ws_far.destroy()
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
	mut dec_far := obs.evaluate_action(&req, &ws_far, t_far)!
	defer {
		dec_far.destroy()
	}
	assert !dec_far.is_allowed()
	assert dec_far.status_ref().state() == .unknown_fail_closed
	assert dec_far.diagnostic_ref().audit_seq() == 1

	// S2: Equal-timestamp non-nominal quality status (effectively .unknown_fail_closed)
	//     cannot be relaxed to permissive nominal quality at the same timestamp.
	mut obs2 := new_safety_observer(make_safety_cfg(mut env, 4))!
	defer {
		obs2.destroy()
	}
	mut st_bad_q := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-q'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       500 * time.millisecond
		quality:       quality.bad(.sensor_fault)!
		estop_engaged: false
		reason_code:   'sensor_bad'
	})!
	defer {
		st_bad_q.destroy()
	}
	obs2.ingest_supervisor_status(env.write_ok, &st_bad_q)!
	mut st_q0 := obs2.status(t0)!
	defer {
		st_q0.destroy()
	}
	assert st_q0.state() == .unknown_fail_closed
	if _ := obs2.ingest_supervisor_status(env.write_ok, &st_nom) {
		assert false, 'equal-timestamp nominal valid status must not relax non-nominal fail-closed status'
	} else {
		assert errors.code_of(err) == err_non_monotonic_time
		errors.destroy_error(err)
	}
	mut st_q1 := obs2.status(t0)!
	defer {
		st_q1.destroy()
	}
	assert st_q1.state() == .unknown_fail_closed

	// S3: Equal-timestamp nominal status cannot extend max_age (100ms -> 500ms must be rejected).
	mut obs3 := new_safety_observer(make_safety_cfg(mut env, 4))!
	defer {
		obs3.destroy()
	}
	mut st_short := new_safety_status(SafetyStatusSpec{
		supervisor_id: 'plc-age'
		origin:        .independent_plc
		state:         .nominal_observed
		observed_at:   t0
		max_age:       100 * time.millisecond
		quality:       quality.valid()
		estop_engaged: false
		reason_code:   'short_ttl'
	})!
	defer {
		st_short.destroy()
	}
	obs3.ingest_supervisor_status(env.write_ok, &st_short)!
	if _ := obs3.ingest_supervisor_status(env.write_ok, &st_nom) {
		assert false, 'equal-timestamp status must not extend max_age'
	} else {
		assert errors.code_of(err) == err_non_monotonic_time
		errors.destroy_error(err)
	}
	t_200ms := provenance.from_device_clock(7, u64(100) + u64(200_000_000))!
	mut st_exp200 := obs3.status(t_200ms)!
	defer {
		st_exp200.destroy()
	}
	assert st_exp200.state() == .unknown_fail_closed
}
