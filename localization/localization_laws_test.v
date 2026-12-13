module localization

import base.clock
import geometry
import geometry.spatial
import kernels.random
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import robotics.mapping
import state
import time

fn test_law_freshness_and_status_transitions() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	map_f := robotics.new_frame_id('map')!
	base_f := robotics.new_frame_id('base_link')!
	t0 := provenance.from_instant(mc.monotonic_now()!)!

	m_cfg := mapping.OccupancyGridConfig{
		map_id:             'law-map'
		frame:              map_f
		unit:               units.unit_meter()
		width:              4
		height:             4
		resolution:         0.5
		origin_x:           0.0
		origin_y:           0.0
		max_memory_bytes:   2048
		max_age:            10_000 * time.millisecond
		occupied_threshold: 0.7
		free_threshold:     0.3
	}
	mut om := mapping.new_occupancy_map(m_cfg, t0)!
	defer {
		om.destroy()
	}
	mut mr := &mapping.MapRef{}
	unsafe {
		*mr = om.map_ref()!
	}
	defer {
		mr.destroy()
		unsafe { free(mr) }
	}
	mut src := &provenance.Source{}
	unsafe {
		*src = provenance.new_source('law.loc')!
	}
	defer {
		src.destroy()
		unsafe { free(src) }
	}
	mut mdl := &provenance.ModelRef{}
	unsafe {
		*mdl = provenance.new_model('law.ekf', '1.0', .kalman_filter)!
	}
	defer {
		mdl.destroy()
		unsafe { free(mdl) }
	}

	cfg := LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           200 * time.millisecond
		max_position_std:  0.2
		max_angle_std_rad: 0.1
		min_confidence:    0.5
	}
	mut loc := new_localizer(cfg)!
	defer {
		loc.destroy()
	}
	mut s0 := loc.observe(t0)!
	assert s0.state() == .unknown
	s0.destroy()

	p := spatial.new_pose(map_f, geometry.new_point3(0.5, 0.5, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut pe_good := &PoseEstimate{}
	unsafe {
		*pe_good = new_pose_estimate(p, src, mdl, t0, quality.valid(), 0.05, 0.02, 0.9,
			state.new_revision(1))!
	}
	defer {
		pe_good.destroy()
		unsafe { free(pe_good) }
	}
	loc.update_pose(pe_good, mr, t0)!

	// Monotonic freshness: <= max_age -> .tracking, > max_age -> .stale
	mc.advance(200 * time.millisecond)!
	t_edge := provenance.from_instant(mc.monotonic_now()!)!
	mut s_edge := loc.observe(t_edge)!
	assert s_edge.state() == .tracking
	s_edge.destroy()

	mc.advance(1 * time.millisecond)!
	t_over := provenance.from_instant(mc.monotonic_now()!)!
	mut s_over := loc.observe(t_over)!
	assert s_over.state() == .stale
	s_over.destroy()
}

fn verify_ate_oracle(mut owned_ests []PoseEstimate, refs []spatial.Pose, oracle_rmse f64, oracle_max_d f64, oracle_ang_mean f64, oracle_max_a f64) ! {
	mut est_ptrs := []&PoseEstimate{cap: owned_ests.len}
	unsafe { est_ptrs.flags.set(.noslices) }
	defer {
		unsafe { est_ptrs.free() }
	}
	for i := 0; i < owned_ests.len; i++ {
		unsafe {
			est_ptrs << &owned_ests[i]
		}
	}
	tol := spatial.Tolerance{
		position_tol:  0.5
		angle_tol_rad: 0.1
	}
	mut rpt := evaluate_trajectory('law-ate-01', est_ptrs, refs, tol)!
	assert math.abs(rpt.ate_rmse() - oracle_rmse) < 1e-12
	assert math.abs(rpt.ate_max() - oracle_max_d) < 1e-12
	assert math.abs(rpt.mean_angle_error_rad() - oracle_ang_mean) < 1e-12
	assert math.abs(rpt.max_angle_error_rad() - oracle_max_a) < 1e-12
	rpt.destroy()
}

fn run_ate_oracle_law(t0 provenance.SampleTime, map_f spatial.FrameId, src &provenance.Source, mdl &provenance.ModelRef) ! {
	mut rng := random.seeded(random.seed_from_u64(0x2208_2026_0001), .pcg32_v1)!
	n := 25
	mut owned_ests := []PoseEstimate{cap: n}
	unsafe { owned_ests.flags.set(.noslices) }
	defer {
		for i := 0; i < owned_ests.len; i++ {
			owned_ests[i].destroy()
		}
		unsafe { owned_ests.free() }
	}
	mut refs := []spatial.Pose{cap: n}
	unsafe { refs.flags.set(.noslices) }
	defer {
		unsafe { refs.free() }
	}

	mut oracle_sq_sum := 0.0
	mut oracle_max_d := 0.0
	mut oracle_ang_sum := 0.0
	mut oracle_max_a := 0.0
	for i := 0; i < n; i++ {
		rx := f64(i) * 0.5
		ry := math.sin(f64(i) * 0.2)
		dx := (rng.next_f64_unit()! - 0.5) * 0.4
		dy := (rng.next_f64_unit()! - 0.5) * 0.4
		dz := (rng.next_f64_unit()! - 0.5) * 0.2
		d := math.sqrt(dx * dx + dy * dy + dz * dz)
		oracle_sq_sum += d * d
		if d > oracle_max_d {
			oracle_max_d = d
		}
		ref_p := spatial.new_pose(map_f, geometry.new_point3(rx, ry, 0.0, units.unit_meter())!,
			spatial.quaternion_identity())!
		est_p := spatial.new_pose(map_f, geometry.new_point3(rx + dx, ry + dy, dz, units.unit_meter())!,
			spatial.quaternion_identity())!
		ang := est_p.orientation().angular_distance(ref_p.orientation())!
		oracle_ang_sum += ang
		if ang > oracle_max_a {
			oracle_max_a = ang
		}
		owned_ests << new_pose_estimate(est_p, src, mdl, t0, quality.valid(), 0.05,
			0.01, 1.0, state.new_revision(1))!
		refs << ref_p
	}

	oracle_rmse := math.sqrt(oracle_sq_sum / f64(n))
	oracle_ang_mean := oracle_ang_sum / f64(n)
	verify_ate_oracle(mut owned_ests, refs, oracle_rmse, oracle_max_d, oracle_ang_mean,
		oracle_max_a)!
}

fn test_law_ate_reference_oracle() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	map_f := robotics.new_frame_id('map')!
	mut src := provenance.new_source('law.ate')!
	defer {
		src.destroy()
	}
	mut mdl := provenance.new_model('law.ate.mdl', '1.0', .kalman_filter)!
	defer {
		mdl.destroy()
	}
	run_ate_oracle_law(t0, map_f, &src, &mdl)!
}
