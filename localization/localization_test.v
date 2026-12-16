module localization

import base.clock
import base.errors
import geometry
import geometry.spatial
import kernels.units
import math
import observations.provenance
import observations.quality
import observations.uncertainty
import robotics
import robotics.fusion
import robotics.mapping
import state
import time

fn make_loc_test_map(mut mc clock.ManualClock, frame spatial.FrameId, max_age time.Duration, mut om mapping.OccupancyMap, mut mr mapping.MapRef) !provenance.SampleTime {
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	cfg := mapping.OccupancyGridConfig{
		map_id:             'loc-test-map'
		frame:              frame
		unit:               units.unit_meter()
		width:              8
		height:             8
		resolution:         0.25
		origin_x:           0.0
		origin_y:           0.0
		max_memory_bytes:   4096
		max_age:            max_age
		occupied_threshold: 0.7
		free_threshold:     0.3
	}
	om = mapping.new_occupancy_map(cfg, t0)!
	mr = om.map_ref() or {
		om.destroy()
		return err
	}
	return t0
}

fn make_loc_test_src_mdl(mut src provenance.Source, mut mdl provenance.ModelRef) ! {
	src = provenance.new_source('loc.test')!
	mdl = provenance.new_model('loc.ekf', '1.0', .kalman_filter) or {
		src.destroy()
		return err
	}
}

fn test_localization_honest_predicates_and_config_validation() ! {
	assert !guarantees_global_convergence()

	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!

	good_cfg := LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.25
		max_angle_std_rad: 0.1
		min_confidence:    0.5
	}
	good_cfg.validate()!

	zero_cfg := LocalizationConfig{}
	if _ := zero_cfg.validate() {
		assert false, 'zero LocalizationConfig must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	same_frame_cfg := LocalizationConfig{
		map_frame:         map_f
		base_frame:        map_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.25
		max_angle_std_rad: 0.1
		min_confidence:    0.5
	}
	if _ := same_frame_cfg.validate() {
		assert false, 'identical map_frame and base_frame must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn run_lifecycle_body(mut mc clock.ManualClock, mut loc Localizer, mr &mapping.MapRef, src &provenance.Source, mdl &provenance.ModelRef, map_f spatial.FrameId, odom_f spatial.FrameId, t0 provenance.SampleTime) ! {
	assert loc.is_valid()

	mut st0 := loc.observe(t0)!
	assert st0.is_valid()
	assert st0.state() == .unknown
	assert st0.pose() == none
	st0.destroy()

	p0 := spatial.new_pose(map_f, geometry.new_point3(1.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe0 := &PoseEstimate{}
	unsafe {
		*pe0 = new_pose_estimate(p0, src, mdl, t0, quality.valid(), 0.05, 0.02, 0.95,
			state.new_revision(1))!
	}
	assert pe0.is_valid()
	assert pe0.has_pose()
	assert pe0.is_fresh_at(t0, 500 * time.millisecond)!
	mut unc := &uncertainty.Uncertainty{}
	unsafe {
		*unc = pe0.uncertainty_copy()!
	}
	assert unc.is_valid()
	assert unc.dim() == 6
	unc.destroy()
	unsafe { free(unc) }

	loc.update_pose(pe0, mr, t0)!
	mut st1 := loc.observe(t0)!
	assert st1.state() == .tracking
	assert st1.pose() != none
	st1.destroy()

	mut latest := loc.latest_estimate_clone() or { return error('expected latest estimate') }
	assert latest.is_valid()
	latest.destroy()

	// Frame mismatch rejected atomically
	p_bad := spatial.new_pose(odom_f, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe_bad := &PoseEstimate{}
	unsafe {
		*pe_bad = new_pose_estimate(p_bad, src, mdl, t0, quality.valid(), 0.05, 0.02,
			0.95, state.new_revision(1))!
	}
	if _ := loc.update_pose(pe_bad, mr, t0) {
		assert false, 'frame mismatch must fail'
	} else {
		assert errors.code_of(err) == err_frame_mismatch
		errors.destroy_error(err)
	}
	pe_bad.destroy()
	unsafe { free(pe_bad) }

	// Non-monotonic timestamp rejected
	mc.advance(100 * time.millisecond)!
	t1 := provenance.from_instant(mc.monotonic_now()!)!
	mut pe1 := &PoseEstimate{}
	unsafe {
		*pe1 = new_pose_estimate(p0, src, mdl, t1, quality.valid(), 0.05, 0.02, 0.95,
			state.new_revision(1))!
	}
	loc.update_pose(pe1, mr, t1)!
	if _ := loc.update_pose(pe0, mr, t1) {
		assert false, 'non-monotonic timestamp must fail'
	} else {
		assert errors.code_of(err) == err_non_monotonic_time
		errors.destroy_error(err)
	}
	pe0.destroy()
	pe1.destroy()
	unsafe {
		free(pe0)
		free(pe1)
	}

	// Degraded uncertainty
	mut pe_deg := &PoseEstimate{}
	unsafe {
		*pe_deg = new_pose_estimate(p0, src, mdl, t1, quality.valid(), 0.80, 0.02,
			0.95, state.new_revision(1))!
	}
	loc.update_pose(pe_deg, mr, t1)!
	pe_deg.destroy()
	unsafe { free(pe_deg) }
	mut st_deg := loc.observe(t1)!
	assert st_deg.state() == .degraded
	st_deg.destroy()

	// Stale transition
	mc.advance(600 * time.millisecond)!
	t2 := provenance.from_instant(mc.monotonic_now()!)!
	mut st_stale := loc.observe(t2)!
	assert st_stale.state() == .stale
	st_stale.destroy()

	// Lost transition
	loc.mark_lost(t2)!
	mut st_lost := loc.observe(t2)!
	assert st_lost.state() == .lost
	st_lost.destroy()

	// Unknown absent pose estimate
	mut pe_unk := new_unknown_pose_estimate(src, mdl, t2, units.unit_meter(), .no_data)!
	defer {
		pe_unk.destroy()
	}
	assert pe_unk.is_valid()
	assert !pe_unk.has_pose()
	assert pe_unk.pose() == none
}

fn test_pose_estimate_and_localizer_lifecycle() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	odom_f := robotics.new_frame_id('odom')!

	mut om := &mapping.OccupancyMap{}
	mut mr := &mapping.MapRef{}
	t0 := make_loc_test_map(mut mc, map_f, 5000 * time.millisecond, mut om, mut mr)!
	defer {
		mr.destroy()
		om.destroy()
		unsafe {
			free(mr)
			free(om)
		}
	}
	mut src := &provenance.Source{}
	mut mdl := &provenance.ModelRef{}
	make_loc_test_src_mdl(mut src, mut mdl)!
	defer {
		src.destroy()
		mdl.destroy()
		unsafe {
			free(src)
			free(mdl)
		}
	}

	cfg := LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.25
		max_angle_std_rad: 0.1
		min_confidence:    0.5
	}
	mut loc := new_localizer(cfg)!
	defer {
		loc.destroy()
	}
	run_lifecycle_body(mut mc, mut loc, mr, src, mdl, map_f, odom_f, t0)!
}

fn test_localizer_fuse_update_and_trajectory_eval() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!

	mut om := &mapping.OccupancyMap{}
	mut mr := &mapping.MapRef{}
	t0 := make_loc_test_map(mut mc, map_f, 5000 * time.millisecond, mut om, mut mr)!
	defer {
		mr.destroy()
		om.destroy()
		unsafe {
			free(mr)
			free(om)
		}
	}
	mut src := &provenance.Source{}
	mut mdl := &provenance.ModelRef{}
	make_loc_test_src_mdl(mut src, mut mdl)!
	defer {
		src.destroy()
		mdl.destroy()
		unsafe {
			free(src)
			free(mdl)
		}
	}

	cfg := LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.5
		max_angle_std_rad: 0.2
		min_confidence:    0.5
	}
	mut loc := new_localizer(cfg)!
	defer {
		loc.destroy()
	}

	fcfg := fusion.FusionConfig{
		target_frame:          map_f
		unit:                  units.unit_meter()
		max_inputs:            4
		max_skew:              100 * time.millisecond
		max_age:               500 * time.millisecond
		correlation_policy:    .independent_inverse_variance
		outlier_policy:        .reject_mahalanobis
		mahalanobis_threshold: 3.0
		min_usable_inputs:     1
		usability:             .valid_only
	}
	p_a := spatial.new_pose(map_f, geometry.new_point3(1.8, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	p_b := spatial.new_pose(map_f, geometry.new_point3(2.2, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut samples := []fusion.PoseFusionSample{cap: 2}
	unsafe { samples.flags.set(.noslices) }
	defer {
		unsafe { samples.free() }
	}
	samples << fusion.PoseFusionSample{
		source_id:      's1'
		pose:           p_a
		observed_at:    t0
		quality:        quality.valid()
		position_var:   0.04
		angle_var_rad2: 0.01
	}
	samples << fusion.PoseFusionSample{
		source_id:      's2'
		pose:           p_b
		observed_at:    t0
		quality:        quality.valid()
		position_var:   0.04
		angle_var_rad2: 0.01
	}
	mut fused := loc.fuse_update(fcfg, samples, mr, src, mdl, t0)!
	defer {
		fused.destroy()
	}
	fp := fused.pose() or { return error('expected fused pose') }
	assert math.abs(fp.position().x() - 2.0) < 1e-9

	// Trajectory evaluation with missing entry
	mut pe_ref0 := &PoseEstimate{}
	unsafe {
		*pe_ref0 = new_pose_estimate(p_a, src, mdl, t0, quality.valid(), 0.05, 0.02,
			1.0, state.new_revision(1))!
	}
	defer {
		pe_ref0.destroy()
		unsafe { free(pe_ref0) }
	}
	mut pe_abs := &PoseEstimate{}
	unsafe {
		*pe_abs = new_unknown_pose_estimate(src, mdl, t0, units.unit_meter(), .no_data)!
	}
	defer {
		pe_abs.destroy()
		unsafe { free(pe_abs) }
	}
	mut ests := []&PoseEstimate{cap: 2}
	unsafe { ests.flags.set(.noslices) }
	defer {
		unsafe { ests.free() }
	}
	ests << pe_ref0
	ests << pe_abs
	mut refs := []spatial.Pose{cap: 2}
	unsafe { refs.flags.set(.noslices) }
	defer {
		unsafe { refs.free() }
	}
	refs << p_a
	refs << p_b
	tol := spatial.Tolerance{
		position_tol:  0.1
		angle_tol_rad: 0.1
	}
	mut rpt := evaluate_trajectory('traj-01', ests, refs, tol)!
	defer {
		rpt.destroy()
	}
	assert rpt.is_valid()
	assert rpt.sample_count() == 2
	assert rpt.matched_count() == 1
	assert rpt.missing_count() == 1
	assert rpt.ate_rmse() == 0.0
	assert rpt.within_tolerance_count() == 1
}

fn assert_pose_est_not_fresh(pe &PoseEstimate, now provenance.SampleTime) ! {
	f := pe.is_fresh_at(now, 1 * time.second)!
	assert !f
}

fn test_hardening_localization_overflow_staleness_and_large_ate() ! {
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!

	mut src := &provenance.Source{}
	mut mdl := &provenance.ModelRef{}
	make_loc_test_src_mdl(mut src, mut mdl)!
	defer {
		src.destroy()
		mdl.destroy()
		unsafe {
			free(src)
			free(mdl)
		}
	}
	mut om := &mapping.OccupancyMap{}
	defer {
		om.destroy()
		unsafe { free(om) }
	}
	gbytes := mapping.required_grid_bytes(2, 2)!
	unsafe {
		*om = mapping.new_occupancy_map(mapping.OccupancyGridConfig{
			map_id:             'loc-ovf'
			frame:              map_f
			unit:               units.unit_meter()
			width:              2
			height:             2
			resolution:         1.0
			origin_x:           0.0
			origin_y:           0.0
			max_memory_bytes:   gbytes
			max_age:            1 * time.second
			occupied_threshold: 0.7
			free_threshold:     0.3
		}, t0)!
	}
	mut mr := &mapping.MapRef{}
	defer {
		mr.destroy()
		unsafe { free(mr) }
	}
	unsafe {
		*mr = om.map_ref()!
	}
	p0 := spatial.new_pose(map_f, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe := &PoseEstimate{}
	defer {
		pe.destroy()
		unsafe { free(pe) }
	}
	unsafe {
		*pe = new_pose_estimate(p0, src, mdl, t0, quality.valid(), 0.05, 0.02, 0.95,
			mr.revision())!
	}
	// PoseEstimate.is_fresh_at with age > max_i64 ns must return false (not err_future_timestamp).
	assert_pose_est_not_fresh(pe, t_far)!

	// Localizer.observe with age > max_i64 ns must return .stale (not err_future_timestamp).
	mut loc := new_localizer(LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.5
		max_angle_std_rad: 0.2
		min_confidence:    0.5
	})!
	defer {
		loc.destroy()
	}
	loc.update_pose(pe, mr, t0)!
	mut st_stale := loc.observe(t_far)!
	defer {
		st_stale.destroy()
	}
	assert st_stale.state() == .stale

	// Localizer.mark_lost + observe with age > max_i64 ns must still return .lost (not err_future_timestamp).
	loc.mark_lost(t0)!
	mut st_lost := loc.observe(t_far)!
	defer {
		st_lost.destroy()
	}
	assert st_lost.state() == .lost

	// evaluate_trajectory with large finite distances (1e200) must compute finite ate_rmse (not +Inf).
	p_far := spatial.new_pose(map_f, geometry.new_point3(1e200, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut ests := []&PoseEstimate{cap: 1}
	unsafe { ests.flags.set(.noslices) }
	defer {
		unsafe { ests.free() }
	}
	ests << pe
	mut refs := []spatial.Pose{cap: 1}
	unsafe { refs.flags.set(.noslices) }
	defer {
		unsafe { refs.free() }
	}
	refs << p_far
	tol := spatial.Tolerance{
		position_tol:  1.0
		angle_tol_rad: 0.1
	}
	mut rpt := evaluate_trajectory('traj-big', ests, refs, tol)!
	defer {
		rpt.destroy()
	}
	assert math.is_finite(rpt.ate_rmse())
	assert math.abs(rpt.ate_rmse() - 1e200) / 1e200 < 1e-12
}
