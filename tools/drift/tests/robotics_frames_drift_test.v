module main

import base.errors
import drift_v
import geometry
import geometry.spatial
import kernels.units
import math
import observations.provenance
import observations.quality
import observations.uncertainty
import robotics
import robotics.frames
import time
import x.json2

fn run_robotics_frames_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'frames_honest_predicate' {
			bool_out = frames.allows_silent_extrapolation()
		}
		'frames_lca_interpolate_mid' {
			x_end := ctx.when_any(case_id, 'num_input')!.f64()
			z_mount := ctx.when_any(case_id, 'num_arg')!.f64()
			map_f := robotics.new_frame_id('map')!
			base_f := robotics.new_frame_id('base_link')!
			lidar_f := robotics.new_frame_id('lidar_top')!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           16
				max_history_per_edge: 8
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .interpolate_linear_slerp
				max_time_tolerance:   10 * time.millisecond
				max_age:              1 * time.second
			})!
			defer {
				tree.destroy()
			}
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			t1 := provenance.from_device_clock(1, 2_000_000_000)!
			t_mid := provenance.from_device_clock(1, 1_500_000_000)!
			tr0 := spatial.new_transform(map_f, base_f, geometry.new_point3(0.0, 0.0,
				0.0, units.unit_meter())!, spatial.quaternion_identity())!
			tr1 := spatial.new_transform(map_f, base_f, geometry.new_point3(x_end, 0.0,
				0.0, units.unit_meter())!, spatial.quaternion_identity())!
			mut tt0 := frames.new_timed_transform(tr0, t0, quality.valid())!
			defer {
				tt0.destroy()
			}
			mut tt1 := frames.new_timed_transform(tr1, t1, quality.valid())!
			defer {
				tt1.destroy()
			}
			tree.update_transform(&tt0)!
			tree.update_transform(&tt1)!
			mount := spatial.new_transform(base_f, lidar_f, geometry.new_point3(0.0,
				0.0, z_mount, units.unit_meter())!, spatial.quaternion_identity())!
			tree.register_static(base_f, lidar_f, mount, t0, quality.valid())!
			res := tree.lookup(map_f, lidar_f, t_mid)!
			int_out = i64(res.hop_count)
			num_out = res.transform.translation().x()
			num_sec = res.transform.translation().z()
			bool_out = res.interpolated
			bool_sec = res.quality.has_flag(quality.flag_interpolated)
		}
		'frames_reject_cycle' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			f_c := robotics.new_frame_id('c')!
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           8
				max_history_per_edge: 4
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .exact_only
				max_time_tolerance:   0
				max_age:              1 * time.second
			})!
			defer {
				tree.destroy()
			}
			tr_ab := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			tr_bc := spatial.new_transform(f_b, f_c, geometry.new_point3(1.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			tree.register_static(f_a, f_b, tr_ab, t0, quality.valid())!
			tree.register_static(f_b, f_c, tr_bc, t0, quality.valid())!
			before_rev = i64(tree.edge_count())
			tr_ca := spatial.new_transform(f_c, f_a, geometry.new_point3(0.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			if _ := tree.register_static(f_c, f_a, tr_ca, t0, quality.valid()) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			after_rev = i64(tree.edge_count())
		}
		'frames_reject_dual_parent' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			f_c := robotics.new_frame_id('c')!
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           8
				max_history_per_edge: 4
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .exact_only
				max_time_tolerance:   0
				max_age:              1 * time.second
			})!
			defer {
				tree.destroy()
			}
			tr_ab := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			tree.register_static(f_a, f_b, tr_ab, t0, quality.valid())!
			before_rev = i64(tree.edge_count())
			tr_cb := spatial.new_transform(f_c, f_b, geometry.new_point3(2.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			if _ := tree.register_static(f_c, f_b, tr_cb, t0, quality.valid()) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			after_rev = i64(tree.edge_count())
		}
		'frames_reject_extrapolation' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			t1 := provenance.from_device_clock(1, 2_000_000_000)!
			t_after := provenance.from_device_clock(1, 2_500_000_000)!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           8
				max_history_per_edge: 4
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .interpolate_linear_slerp
				max_time_tolerance:   10 * time.millisecond
				max_age:              2 * time.second
			})!
			defer {
				tree.destroy()
			}
			tr := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			mut tt0 := frames.new_timed_transform(tr, t0, quality.valid())!
			defer {
				tt0.destroy()
			}
			mut tt1 := frames.new_timed_transform(tr, t1, quality.valid())!
			defer {
				tt1.destroy()
			}
			tree.update_transform(&tt0)!
			tree.update_transform(&tt1)!
			if _ := tree.lookup(f_a, f_b, t_after) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'frames_reject_non_monotonic' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			t1 := provenance.from_device_clock(1, 2_000_000_000)!
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           8
				max_history_per_edge: 4
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .exact_only
				max_time_tolerance:   0
				max_age:              2 * time.second
			})!
			defer {
				tree.destroy()
			}
			tr := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			mut tt1 := frames.new_timed_transform(tr, t1, quality.valid())!
			defer {
				tt1.destroy()
			}
			mut tt0 := frames.new_timed_transform(tr, t0, quality.valid())!
			defer {
				tt0.destroy()
			}
			tree.update_transform(&tt1)!
			if _ := tree.update_transform(&tt0) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'frames_reject_cross_domain' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			t1 := provenance.from_device_clock(1, 1_000_000_000)!
			t2 := provenance.from_device_clock(2, 1_000_000_000)!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           8
				max_history_per_edge: 4
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .exact_only
				max_time_tolerance:   0
				max_age:              2 * time.second
			})!
			defer {
				tree.destroy()
			}
			tr := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			tree.register_static(f_a, f_b, tr, t1, quality.valid())!
			if _ := tree.lookup(f_a, f_b, t2) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'frames_reject_unit_mismatch' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           8
				max_history_per_edge: 4
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .exact_only
				max_time_tolerance:   0
				max_age:              2 * time.second
			})!
			defer {
				tree.destroy()
			}
			tr_mm := spatial.new_transform(f_a, f_b, geometry.new_point3(10.0, 0.0, 0.0,
				units.unit_millimeter())!, spatial.quaternion_identity())!
			if _ := tree.register_static(f_a, f_b, tr_mm, t0, quality.valid()) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'frames_reject_stale' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			t1 := provenance.from_device_clock(1, 2_000_000_000)!
			t_stale := provenance.from_device_clock(1, 1_800_000_000)!
			mut tree := frames.new_transform_tree(frames.TreeConfig{
				max_frames:           8
				max_history_per_edge: 4
				max_chain_depth:      8
				unit:                 units.unit_meter()
				lookup_policy:        .interpolate_linear_slerp
				max_time_tolerance:   10 * time.millisecond
				max_age:              500 * time.millisecond
			})!
			defer {
				tree.destroy()
			}
			tr := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			mut tt0 := frames.new_timed_transform(tr, t0, quality.valid())!
			defer {
				tt0.destroy()
			}
			mut tt1 := frames.new_timed_transform(tr, t1, quality.valid())!
			defer {
				tt1.destroy()
			}
			tree.update_transform(&tt0)!
			tree.update_transform(&tt1)!
			if _ := tree.lookup(f_a, f_b, t_stale) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'frames_uncertainty_roundtrip' {
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			t0 := provenance.from_device_clock(1, 1_000_000_000)!
			tr := spatial.new_transform(f_a, f_b, geometry.new_point3(1.0, 2.0, 3.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			mut unc := uncertainty.from_std_dev(0.125)!
			defer {
				unc.destroy()
			}
			mut tt := frames.new_timed_transform_with_uncertainty(tr, t0, quality.valid(),
				unc)!
			defer {
				tt.destroy()
			}
			mut u_copy := tt.uncertainty_copy()!
			defer {
				u_copy.destroy()
			}
			bool_out = tt.has_uncertainty() && math.abs(u_copy.std_dev()! - 0.125) < 1e-12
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
			if text_out != '' {
				text_out.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, observed_writes)
	}
}

fn test_robotics_frames_contract() ! {
	cases := [
		'honest-no-silent-extrapolation-predicate',
		'lca-composition-and-midpoint-interpolation',
		'reject-cycle-edge-atomically',
		'reject-dual-parent-conflict',
		'reject-extrapolation-beyond-latest',
		'reject-non-monotonic-edge-timestamp',
		'reject-cross-clock-domain-lookup',
		'reject-unit-mismatch-on-edge',
		'reject-stale-edge-exceeding-max-age',
		'timed-transform-preserves-uncertainty',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-frames'
		test:     'tools.drift.tests.robotics_frames_drift_test#test_robotics_frames_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_frames_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
