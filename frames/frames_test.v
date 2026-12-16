module frames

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
import time

fn make_default_tree_cfg(policy LookupPolicy) TreeConfig {
	return TreeConfig{
		max_frames:           16
		max_history_per_edge: 4
		max_chain_depth:      8
		unit:                 units.unit_meter()
		lookup_policy:        policy
		max_time_tolerance:   50 * time.millisecond
		max_age:              1 * time.second
	}
}

fn test_honest_predicate_and_config_validation() ! {
	assert !allows_silent_extrapolation()
	zero_cfg := TreeConfig{}
	if _ := zero_cfg.validate() {
		assert false, 'expected zero TreeConfig to fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	bad_unit_cfg := TreeConfig{
		max_frames:           4
		max_history_per_edge: 4
		max_chain_depth:      4
		unit:                 units.unit_second()
		lookup_policy:        .exact_only
		max_time_tolerance:   0
		max_age:              1 * time.second
	}
	if _ := bad_unit_cfg.validate() {
		assert false, 'expected non-length unit TreeConfig to fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn test_timed_transform_uncertainty_and_clone_lifecycle() ! {
	p := robotics.new_frame_id('map')!
	c := robotics.new_frame_id('base')!
	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	tr := spatial.new_transform(p, c, geometry.new_point3(1.0, 2.0, 3.0, units.unit_meter())!,
		spatial.quaternion_identity())!

	mut tt_no_unc := new_timed_transform(tr, t0, quality.valid())!
	defer {
		tt_no_unc.destroy()
	}
	assert tt_no_unc.is_valid()
	assert !tt_no_unc.has_uncertainty()
	if mut u := tt_no_unc.uncertainty_copy() {
		u.destroy()
		assert false, 'expected missing uncertainty error'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	mut unc := uncertainty.from_std_dev(0.05)!
	defer {
		unc.destroy()
	}
	mut tt := new_timed_transform_with_uncertainty(tr, t0, quality.valid(), unc)!
	defer {
		tt.destroy()
	}
	assert tt.is_valid()
	assert tt.has_uncertainty()

	mut u_copy := tt.uncertainty_copy()!
	defer {
		u_copy.destroy()
	}
	assert math.abs(u_copy.std_dev()! - 0.05) < 1e-12

	mut tt_clone := tt.clone()
	defer {
		tt_clone.destroy()
	}
	assert tt_clone.is_valid()
	assert tt_clone.has_uncertainty()
	mut u_clone := tt_clone.uncertainty_copy()!
	defer {
		u_clone.destroy()
	}
	assert math.abs(u_clone.std_dev()! - 0.05) < 1e-12

	tt.destroy()
	tt.destroy()
	assert !tt.is_valid()
	assert !tt.has_uncertainty()
}

fn test_tree_forest_invariants_and_rejections() ! {
	f_a := robotics.new_frame_id('a')!
	f_b := robotics.new_frame_id('b')!
	f_c := robotics.new_frame_id('c')!
	f_d := robotics.new_frame_id('d')!
	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	t_old := provenance.from_device_clock(1, 500_000_000)!
	t_other_dom := provenance.from_device_clock(2, 1_000_000_000)!

	mut tree := new_transform_tree(make_default_tree_cfg(.interpolate_linear_slerp))!
	defer {
		tree.destroy()
	}

	// Self-loop rejected with err_cycle_detected.
	tr_self := spatial.transform_identity(f_a, units.unit_meter())!
	if _ := tree.register_static(f_a, f_a, tr_self, t0, quality.valid()) {
		assert false, 'expected self-loop rejection'
	} else {
		assert errors.code_of(err) == err_cycle_detected
		errors.destroy_error(err)
	}

	// Unit mismatch rejected with err_unit_mismatch.
	tr_mm := spatial.new_transform(f_a, f_b, geometry.new_point3(10.0, 0.0, 0.0, units.unit_millimeter())!,
		spatial.quaternion_identity())!
	if _ := tree.register_static(f_a, f_b, tr_mm, t0, quality.valid()) {
		assert false, 'expected unit mismatch'
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}

	// Register a -> b and b -> c.
	tr_ab := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut tt_ab := new_timed_transform(tr_ab, t0, quality.valid())!
	defer {
		tt_ab.destroy()
	}
	tree.update_transform(&tt_ab)!
	tr_bc := spatial.new_transform(f_b, f_c, geometry.new_point3(0.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tree.register_static(f_b, f_c, tr_bc, t0, quality.valid())!
	assert tree.edge_count() == 2
	assert tree.frame_count() == 3

	// Cycle c -> a rejected atomically.
	tr_ca := spatial.new_transform(f_c, f_a, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	if _ := tree.register_static(f_c, f_a, tr_ca, t0, quality.valid()) {
		assert false, 'expected cycle rejection'
	} else {
		assert errors.code_of(err) == err_cycle_detected
		errors.destroy_error(err)
	}
	assert tree.edge_count() == 2

	// Dual parent d -> b rejected atomically.
	tr_db := spatial.new_transform(f_d, f_b, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	if _ := tree.register_static(f_d, f_b, tr_db, t0, quality.valid()) {
		assert false, 'expected dual-parent conflict'
	} else {
		assert errors.code_of(err) == err_parent_conflict
		errors.destroy_error(err)
	}
	assert tree.edge_count() == 2

	// Non-monotonic dynamic update on a -> b rejected.
	mut tt_old := new_timed_transform(tr_ab, t_old, quality.valid())!
	defer {
		tt_old.destroy()
	}
	if _ := tree.update_transform(&tt_old) {
		assert false, 'expected non-monotonic time rejection'
	} else {
		assert errors.code_of(err) == err_non_monotonic_time
		errors.destroy_error(err)
	}

	// Cross-clock-domain update and lookup rejected.
	tr_cd := spatial.new_transform(f_c, f_d, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	if _ := tree.register_static(f_c, f_d, tr_cd, t_other_dom, quality.valid()) {
		assert false, 'expected clock domain mismatch on update'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}
	if _ := tree.lookup(f_a, f_c, t_other_dom) {
		assert false, 'expected clock domain mismatch on lookup'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}
}

fn run_lca_interpolation_checks(mut tree TransformTree, mut tt0 TimedTransform, mut tt1 TimedTransform) ! {
	f_map := robotics.new_frame_id('map')!
	f_base := robotics.new_frame_id('base_link')!
	f_cam := robotics.new_frame_id('camera')!
	f_arm := robotics.new_frame_id('arm')!
	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	t_mid := provenance.from_device_clock(1, 1_500_000_000)!
	t_after := provenance.from_device_clock(1, 2_500_000_000)!
	t_before := provenance.from_device_clock(1, 500_000_000)!

	tree.update_transform(&tt0)!
	tree.update_transform(&tt1)!

	tr_cam := spatial.new_transform(f_base, f_cam, geometry.new_point3(0.0, 1.0, 0.0,
		units.unit_meter())!, spatial.quaternion_identity())!
	tr_arm := spatial.new_transform(f_base, f_arm, geometry.new_point3(0.0, 0.0, 0.5,
		units.unit_meter())!, spatial.quaternion_identity())!
	tree.register_static(f_base, f_cam, tr_cam, t0, quality.valid())!
	tree.register_static(f_base, f_arm, tr_arm, t0, quality.valid())!

	// LCA between camera and arm is base_link (2 hops).
	res_lca := tree.lookup(f_cam, f_arm, t_mid)!
	assert res_lca.hop_count == 2
	assert !res_lca.interpolated
	assert math.abs(res_lca.transform.translation().y() - (-1.0)) < 1e-12
	assert math.abs(res_lca.transform.translation().z() - 0.5) < 1e-12

	// Midpoint interpolation map <- camera.
	res_mid := tree.lookup(f_map, f_cam, t_mid)!
	assert res_mid.interpolated
	assert res_mid.quality.has_flag(quality.flag_interpolated)
	assert math.abs(res_mid.transform.translation().x() - 1.0) < 1e-12
	assert math.abs(res_mid.transform.translation().y() - 1.0) < 1e-12

	// Extrapolation before t0 and after t1 forbidden.
	if _ := tree.lookup(f_map, f_base, t_before) {
		assert false, 'expected extrapolation before t0 to fail'
	} else {
		assert errors.code_of(err) == err_extrapolation_forbidden
		errors.destroy_error(err)
	}
	if _ := tree.lookup(f_map, f_base, t_after) {
		assert false, 'expected extrapolation after t1 to fail'
	} else {
		assert errors.code_of(err) == err_extrapolation_forbidden
		errors.destroy_error(err)
	}

	// Staleness check: t_late = 1.7s => age from t0 is 700ms > 600ms max_age.
	t_late := provenance.from_device_clock(1, 1_700_000_000)!
	if _ := tree.lookup(f_map, f_base, t_late) {
		assert false, 'expected stale transform error'
	} else {
		assert errors.code_of(err) == err_stale_transform
		errors.destroy_error(err)
	}

	// transform_point and can_transform.
	pt := geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!
	pt_map := tree.transform_point(f_map, pt, f_cam, t_mid)!
	assert math.abs(pt_map.x() - 2.0) < 1e-12
	assert math.abs(pt_map.y() - 1.0) < 1e-12
	can_mid := tree.can_transform(f_map, f_cam, t_mid)!
	assert can_mid
	can_after := tree.can_transform(f_map, f_cam, t_after)!
	assert !can_after
	missing_f := robotics.new_frame_id('missing')!
	can_missing := tree.can_transform(f_map, missing_f, t_mid)!
	assert !can_missing
}

fn test_lca_interpolation_extrapolation_and_staleness() ! {
	f_map := robotics.new_frame_id('map')!
	f_base := robotics.new_frame_id('base_link')!
	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	t1 := provenance.from_device_clock(1, 2_000_000_000)!

	mut cfg := make_default_tree_cfg(.interpolate_linear_slerp)
	cfg = TreeConfig{
		...cfg
		max_age: 600 * time.millisecond
	}
	mut tree := new_transform_tree(cfg)!
	defer {
		tree.destroy()
	}

	tr0 := spatial.new_transform(f_map, f_base, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr1 := spatial.new_transform(f_map, f_base, geometry.new_point3(2.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut tt0 := new_timed_transform(tr0, t0, quality.valid())!
	defer {
		tt0.destroy()
	}
	mut tt1 := new_timed_transform(tr1, t1, quality.valid())!
	defer {
		tt1.destroy()
	}
	run_lca_interpolation_checks(mut tree, mut tt0, mut tt1)!
}

fn test_history_eviction_and_nearest_policy() ! {
	f_a := robotics.new_frame_id('a')!
	f_b := robotics.new_frame_id('b')!
	mut cfg := make_default_tree_cfg(.nearest_within_tolerance)
	cfg = TreeConfig{
		...cfg
		max_history_per_edge: 2
		max_time_tolerance:   20 * time.millisecond
		max_age:              1 * time.second
	}
	mut tree := new_transform_tree(cfg)!
	defer {
		tree.destroy()
	}

	t1 := provenance.from_device_clock(1, 1_000_000_000)!
	t2 := provenance.from_device_clock(1, 1_100_000_000)!
	t3 := provenance.from_device_clock(1, 1_200_000_000)!

	for i, ts in [t1, t2, t3] {
		tr := spatial.new_transform(f_a, f_b, geometry.new_point3(f64(i + 1), 0.0, 0.0,
			units.unit_meter())!, spatial.quaternion_identity())!
		mut tt := new_timed_transform(tr, ts, quality.valid())!
		defer {
			tt.destroy()
		}
		tree.update_transform(&tt)!
	}

	// t1 was evicted (history cap = 2), so lookup at t1 fails with extrapolation_forbidden.
	if _ := tree.lookup(f_a, f_b, t1) {
		assert false, 'expected evicted t1 to fail'
	} else {
		assert errors.code_of(err) == err_extrapolation_forbidden
		errors.destroy_error(err)
	}

	// Nearest within 20ms of t2 (1_110_000_000) succeeds.
	t_near := provenance.from_device_clock(1, 1_110_000_000)!
	res := tree.lookup(f_a, f_b, t_near)!
	assert !res.interpolated
	assert math.abs(res.transform.translation().x() - 2.0) < 1e-12

	// Beyond tolerance (1_150_000_000 -> 50ms from both t2 and t3) fails.
	t_far := provenance.from_device_clock(1, 1_150_000_000)!
	if _ := tree.lookup(f_a, f_b, t_far) {
		assert false, 'expected out-of-tolerance nearest lookup to fail'
	} else {
		assert errors.code_of(err) == err_extrapolation_forbidden
		errors.destroy_error(err)
	}
}

fn test_equal_timestamp_update_replaces_last_sample() ! {
	f_a := robotics.new_frame_id('a')!
	f_b := robotics.new_frame_id('b')!
	mut cfg := make_default_tree_cfg(.exact_only)
	cfg = TreeConfig{
		...cfg
		max_history_per_edge: 2
		max_age:              1 * time.second
	}
	mut tree := new_transform_tree(cfg)!
	defer {
		tree.destroy()
	}

	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	tr_old := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr_new := spatial.new_transform(f_a, f_b, geometry.new_point3(5.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut tt_old := new_timed_transform(tr_old, t0, quality.valid())!
	defer {
		tt_old.destroy()
	}
	mut tt_new := new_timed_transform(tr_new, t0, quality.valid())!
	defer {
		tt_new.destroy()
	}
	tree.update_transform(&tt_old)!
	tree.update_transform(&tt_new)!

	res := tree.lookup(f_a, f_b, t0)!
	assert math.abs(res.transform.translation().x() - 5.0) < 1e-12
}

fn tf_writer_worker(tree_ptr &TransformTree, f_parent spatial.FrameId, f_child spatial.FrameId, base_ns u64, count int) {
	mut tree := unsafe { &TransformTree(tree_ptr) }
	for i := 0; i < count; i++ {
		ts := provenance.from_device_clock(1, base_ns + u64(i) * u64(10_000_000)) or {
			errors.destroy_error(err)
			continue
		}
		pt := geometry.new_point3(f64(i), 0.0, 0.0, units.unit_meter()) or {
			errors.destroy_error(err)
			continue
		}
		tr := spatial.new_transform(f_parent, f_child, pt, spatial.quaternion_identity()) or {
			errors.destroy_error(err)
			continue
		}
		if mut tt := new_timed_transform(tr, ts, quality.valid()) {
			tree.update_transform(&tt) or { errors.destroy_error(err) }
			tt.destroy()
		} else {
			errors.destroy_error(err)
		}
	}
}

fn tf_reader_worker(tree_ptr &TransformTree, f_root spatial.FrameId, f_leaf spatial.FrameId, query_ns u64, iters int) {
	mut tree := unsafe { &TransformTree(tree_ptr) }
	ts := provenance.from_device_clock(1, query_ns) or {
		errors.destroy_error(err)
		return
	}
	for _ in 0 .. iters {
		if _ := tree.lookup(f_root, f_leaf, ts) {
		} else {
			errors.destroy_error(err)
		}
		if _ := tree.can_transform(f_root, f_leaf, ts) {
		} else {
			errors.destroy_error(err)
		}
	}
}

fn test_transform_tree_concurrent_spawn_access() ! {
	f_map := robotics.new_frame_id('map')!
	f_base := robotics.new_frame_id('base_link')!
	f_arm := robotics.new_frame_id('arm')!
	f_cam := robotics.new_frame_id('cam')!

	mut cfg := make_default_tree_cfg(.interpolate_linear_slerp)
	cfg = TreeConfig{
		...cfg
		max_history_per_edge: 32
		max_age:              10 * time.second
	}
	mut tree := &TransformTree{}
	defer {
		tree.destroy()
		unsafe { free(tree) }
	}
	tree_v := new_transform_tree(cfg)!
	unsafe {
		*tree = tree_v
	}

	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	mount := spatial.new_transform(f_base, f_cam, geometry.new_point3(0.0, 0.0, 0.5,
		units.unit_meter())!, spatial.quaternion_identity())!
	tree.register_static(f_base, f_cam, mount, t0, quality.valid())!

	w1 := spawn tf_writer_worker(tree, f_map, f_base, 1_000_000_000, 24)
	w2 := spawn tf_writer_worker(tree, f_base, f_arm, 1_000_000_000, 24)
	r1 := spawn tf_reader_worker(tree, f_map, f_cam, 1_050_000_000, 32)
	r2 := spawn tf_reader_worker(tree, f_map, f_arm, 1_050_000_000, 32)
	w1.wait()
	w2.wait()
	r1.wait()
	r2.wait()

	t_check := provenance.from_device_clock(1, 1_100_000_000)!
	res := tree.lookup(f_map, f_cam, t_check)!
	assert math.abs(res.transform.translation().z() - 0.5) < 1e-12
}

fn test_hardening_nil_guard_wide_gap_overflow_and_singular_compose() ! {
	f_a := robotics.new_frame_id('ha')!
	f_b := robotics.new_frame_id('hb')!
	f_c := robotics.new_frame_id('hc')!
	t0 := provenance.from_device_clock(7, u64(0))!
	t_max := provenance.from_device_clock(7, max_u64)!
	t_near0 := provenance.from_device_clock(7, u64(10))!
	t_near_max := provenance.from_device_clock(7, max_u64 - u64(10))!
	t_mid_ovf := provenance.from_device_clock(7, u64(max_i64) + u64(500))!

	// F1: nil TimedTransform pointer fails closed with err_uninitialized (never segfaults).
	mut t_nil := new_transform_tree(make_default_tree_cfg(.exact_only))!
	defer {
		t_nil.destroy()
	}
	if _ := t_nil.update_transform(unsafe { &TimedTransform(nil) }) {
		assert false, 'nil TimedTransform must fail'
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}

	// F2a: nearest_within_tolerance across > max_i64 gap selects valid neighbor cleanly
	//      and reports err_extrapolation_forbidden (not raw provenance.err_overflow) when both exceed tolerance.
	mut cfg_near := make_default_tree_cfg(.nearest_within_tolerance)
	cfg_near = TreeConfig{
		...cfg_near
		max_time_tolerance: 100 * time.nanosecond
		max_age:            100 * time.nanosecond
	}
	mut t_near := new_transform_tree(cfg_near)!
	defer {
		t_near.destroy()
	}
	tr0 := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr1 := spatial.new_transform(f_a, f_b, geometry.new_point3(9.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut tt0 := new_timed_transform(tr0, t0, quality.valid())!
	defer {
		tt0.destroy()
	}
	mut tt1 := new_timed_transform(tr1, t_max, quality.valid())!
	defer {
		tt1.destroy()
	}
	t_near.update_transform(&tt0)!
	t_near.update_transform(&tt1)!

	r0 := t_near.lookup(f_a, f_b, t_near0)!
	assert math.abs(r0.transform.translation().x() - 1.0) < 1e-12
	r1 := t_near.lookup(f_a, f_b, t_near_max)!
	assert math.abs(r1.transform.translation().x() - 9.0) < 1e-12
	if _ := t_near.lookup(f_a, f_b, t_mid_ovf) {
		assert false, 'out-of-tolerance wide-gap lookup must fail'
	} else {
		assert errors.code_of(err) == err_extrapolation_forbidden
		errors.destroy_error(err)
	}

	// F2b: interpolate_linear_slerp across > max_i64 gap returns err_stale_transform when age0 overflows,
	//      and computes accurate non-trivial alpha (0.25) and near-upper-endpoint weights.
	mut cfg_lerp := make_default_tree_cfg(.interpolate_linear_slerp)
	cfg_lerp = TreeConfig{
		...cfg_lerp
		max_age: 100 * time.nanosecond
	}
	mut t_lerp := new_transform_tree(cfg_lerp)!
	defer {
		t_lerp.destroy()
	}
	t_lerp.update_transform(&tt0)!
	t_lerp.update_transform(&tt1)!
	if _ := t_lerp.lookup(f_a, f_b, t_mid_ovf) {
		assert false, 'overflowing age0 under interpolate_linear_slerp must fail stale'
	} else {
		assert errors.code_of(err) == err_stale_transform
		errors.destroy_error(err)
	}
	r_lerp := t_lerp.lookup(f_a, f_b, t_near0)!
	assert r_lerp.interpolated
	assert math.is_finite(r_lerp.transform.translation().x())
	assert math.abs(r_lerp.transform.translation().x() - 1.0) < 1e-9

	// F2c: Near-upper-endpoint wide-span interpolation (0, max_i64, 2^63) preserves small w0 weight:
	//      p0.x = 2^63, p1.x = 0 -> exact interpolated coordinate is 1.0 (not 0.0).
	mut cfg_wide := make_default_tree_cfg(.interpolate_linear_slerp)
	cfg_wide = TreeConfig{
		...cfg_wide
		max_age: time.Duration(max_i64)
	}
	mut t_wide := new_transform_tree(cfg_wide)!
	defer {
		t_wide.destroy()
	}
	t_2p63 := provenance.from_device_clock(7, u64(max_i64) + u64(1))!
	t_2p63_m1 := provenance.from_device_clock(7, u64(max_i64))!
	tr_w0 := spatial.new_transform(f_a, f_b, geometry.new_point3(9223372036854775808.0,
		0.0, 0.0, units.unit_meter())!, spatial.quaternion_identity())!
	tr_w1 := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut ttw0 := new_timed_transform(tr_w0, t0, quality.valid())!
	defer {
		ttw0.destroy()
	}
	mut ttw1 := new_timed_transform(tr_w1, t_2p63, quality.valid())!
	defer {
		ttw1.destroy()
	}
	t_wide.update_transform(&ttw0)!
	t_wide.update_transform(&ttw1)!
	r_upper := t_wide.lookup(f_a, f_b, t_2p63_m1)!
	assert math.abs(r_upper.transform.translation().x() - 1.0) < 1e-9

	// F2d: Wide wall_utc span (> 292 years, including negative pre-1970 unix_seconds) with alpha == 0.25.
	w0 := provenance.from_wall(clock.new_timestamp(-5_000_000_000, 0, 0, .utc_z, 9, .system_utc)!)!
	w_qtr := provenance.from_wall(clock.new_timestamp(-2_000_000_000, 0, 0, .utc_z, 9,
		.system_utc)!)!
	w1 := provenance.from_wall(clock.new_timestamp(7_000_000_000, 0, 0, .utc_z, 9, .system_utc)!)!
	mut t_wall := new_transform_tree(cfg_wide)!
	defer {
		t_wall.destroy()
	}
	mut ttw_a := new_timed_transform(tr0, w0, quality.valid())!
	defer {
		ttw_a.destroy()
	}
	mut ttw_b := new_timed_transform(tr1, w1, quality.valid())!
	defer {
		ttw_b.destroy()
	}
	t_wall.update_transform(&ttw_a)!
	t_wall.update_transform(&ttw_b)!
	// alpha = 3e9 / 12e9 = 0.25 -> 0.75 * 1.0 + 0.25 * 9.0 = 3.0
	r_wall := t_wall.lookup(f_a, f_b, w_qtr)!
	assert r_wall.interpolated
	assert math.abs(r_wall.transform.translation().x() - 3.0) < 1e-12

	// F3: Overflowing rigid composition and transform_point fail closed with frames.err_invalid_input.
	mut t_ovf := new_transform_tree(make_default_tree_cfg(.exact_only))!
	defer {
		t_ovf.destroy()
	}
	tr_big_ab := spatial.new_transform(f_a, f_b, geometry.new_point3(1e308, 0.0, 0.0,
		units.unit_meter())!, spatial.quaternion_identity())!
	tr_big_bc := spatial.new_transform(f_b, f_c, geometry.new_point3(1e308, 0.0, 0.0,
		units.unit_meter())!, spatial.quaternion_identity())!
	t_ovf.register_static(f_a, f_b, tr_big_ab, t0, quality.valid())!
	t_ovf.register_static(f_b, f_c, tr_big_bc, t0, quality.valid())!
	if _ := t_ovf.lookup(f_a, f_c, t0) {
		assert false, 'overflowing transform composition must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	big_pt := geometry.new_point3(1e308, 0.0, 0.0, units.unit_meter())!
	if _ := t_ovf.transform_point(f_a, big_pt, f_b, t0) {
		assert false, 'overflowing transform_point must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}
