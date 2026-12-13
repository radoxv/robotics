module main

import base.clock
import base.errors
import drift_v
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import robotics
import robotics.localization
import robotics.mapping
import state
import time
import x.json2

fn make_drift_loc_cfg(map_f spatial.FrameId, base_f spatial.FrameId) localization.LocalizationConfig {
	return localization.LocalizationConfig{
		map_frame:         map_f
		base_frame:        base_f
		unit:              units.unit_meter()
		max_age:           500 * time.millisecond
		max_position_std:  0.25
		max_angle_std_rad: 0.1
		min_confidence:    0.5
	}
}

fn loc_state_str(st localization.LocalizationState) string {
	return match st {
		.unset { 'unset' }
		.unknown { 'unknown' }
		.tracking { 'tracking' }
		.degraded { 'degraded' }
		.stale { 'stale' }
		.lost { 'lost' }
	}
}

fn run_robotics_localization_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'localization_honest_predicate' {
			bool_out = localization.guarantees_global_convergence()
		}
		'localization_initial_unknown' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			map_f := robotics.new_frame_id('map')!
			base_f := robotics.new_frame_id('base_link')!
			mut loc := localization.new_localizer(make_drift_loc_cfg(map_f, base_f))!
			defer {
				loc.destroy()
			}
			mut st := loc.observe(t0)!
			defer {
				st.destroy()
			}
			status = loc_state_str(st.state())
			bool_out = st.pose() != none
		}
		'localization_fresh_tracking', 'localization_stale_transition',
		'localization_degraded_std', 'localization_mark_lost',
		'localization_frame_mismatch', 'localization_non_monotonic' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			map_f := robotics.new_frame_id('map')!
			base_f := robotics.new_frame_id('base_link')!
			odom_f := robotics.new_frame_id('odom')!
			mut om := mapping.new_occupancy_map(mapping.OccupancyGridConfig{
				map_id:             'drift-loc-map'
				frame:              map_f
				unit:               units.unit_meter()
				width:              4
				height:             4
				resolution:         0.5
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   2048
				max_age:            5000 * time.millisecond
				occupied_threshold: 0.7
				free_threshold:     0.3
			}, t0)!
			defer {
				om.destroy()
			}
			mut mr := om.map_ref()!
			defer {
				mr.destroy()
			}
			mut src := provenance.new_source('drift.loc')!
			defer {
				src.destroy()
			}
			mut mdl := provenance.new_model('drift.ekf', '1.0', .kalman_filter)!
			defer {
				mdl.destroy()
			}
			mut loc := localization.new_localizer(make_drift_loc_cfg(map_f, base_f))!
			defer {
				loc.destroy()
			}
			p0 := spatial.new_pose(map_f, geometry.new_point3(1.0, 2.0, 0.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			match op {
				'localization_fresh_tracking' {
					mut pe := localization.new_pose_estimate(p0, &src, &mdl, t0, quality.valid(),
						0.05, 0.02, 0.95, state.new_revision(1))!
					defer {
						pe.destroy()
					}
					loc.update_pose(&pe, &mr, t0)!
					mut st := loc.observe(t0)!
					defer {
						st.destroy()
					}
					status = loc_state_str(st.state())
					bool_out = st.pose() != none
				}
				'localization_stale_transition' {
					mut pe := localization.new_pose_estimate(p0, &src, &mdl, t0, quality.valid(),
						0.05, 0.02, 0.95, state.new_revision(1))!
					defer {
						pe.destroy()
					}
					loc.update_pose(&pe, &mr, t0)!
					mc.advance(600 * time.millisecond)!
					t1 := provenance.from_instant(mc.monotonic_now()!)!
					mut st := loc.observe(t1)!
					defer {
						st.destroy()
					}
					status = loc_state_str(st.state())
				}
				'localization_degraded_std' {
					mut pe := localization.new_pose_estimate(p0, &src, &mdl, t0, quality.valid(),
						0.80, 0.02, 0.95, state.new_revision(1))!
					defer {
						pe.destroy()
					}
					loc.update_pose(&pe, &mr, t0)!
					mut st := loc.observe(t0)!
					defer {
						st.destroy()
					}
					status = loc_state_str(st.state())
				}
				'localization_mark_lost' {
					loc.mark_lost(t0)!
					mut st := loc.observe(t0)!
					defer {
						st.destroy()
					}
					status = loc_state_str(st.state())
				}
				'localization_frame_mismatch' {
					p_bad := spatial.new_pose(odom_f, geometry.new_point3(0.0, 0.0,
						0.0, units.unit_meter())!, spatial.quaternion_identity())!
					mut pe_bad := localization.new_pose_estimate(p_bad, &src, &mdl, t0,
						quality.valid(), 0.05, 0.02, 0.95, state.new_revision(1))!
					defer {
						pe_bad.destroy()
					}
					if _ := loc.update_pose(&pe_bad, &mr, t0) {
						ok = true
					} else {
						ok = false
						err_code = '${errors.code_of(err)}'
						category = errors.code_name(errors.category_of(err))
						errors.destroy_error(err)
					}
				}
				'localization_non_monotonic' {
					mc.advance(100 * time.millisecond)!
					t1 := provenance.from_instant(mc.monotonic_now()!)!
					mut pe1 := localization.new_pose_estimate(p0, &src, &mdl, t1, quality.valid(),
						0.05, 0.02, 0.95, state.new_revision(1))!
					defer {
						pe1.destroy()
					}
					loc.update_pose(&pe1, &mr, t1)!
					mut pe0 := localization.new_pose_estimate(p0, &src, &mdl, t0, quality.valid(),
						0.05, 0.02, 0.95, state.new_revision(1))!
					defer {
						pe0.destroy()
					}
					if _ := loc.update_pose(&pe0, &mr, t1) {
						ok = true
					} else {
						ok = false
						err_code = '${errors.code_of(err)}'
						category = errors.code_name(errors.category_of(err))
						errors.destroy_error(err)
					}
				}
				else {}
			}
		}
		'localization_eval_trajectory' {
			target_rmse := ctx.when_any(case_id, 'num_input')!.f64()
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			map_f := robotics.new_frame_id('map')!
			mut src := provenance.new_source('drift.ate')!
			defer {
				src.destroy()
			}
			mut mdl := provenance.new_model('drift.ate.mdl', '1.0', .kalman_filter)!
			defer {
				mdl.destroy()
			}
			ref0 := spatial.new_pose(map_f, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			ref1 := spatial.new_pose(map_f, geometry.new_point3(0.0, 1.0, 0.0, units.unit_meter())!,
				spatial.quaternion_identity())!
			est0_p := spatial.new_pose(map_f, geometry.new_point3(0.5 * target_rmse,
				0.5 * target_rmse, 0.5 * target_rmse, units.unit_meter())!, spatial.quaternion_identity())!
			est1_p := spatial.new_pose(map_f, geometry.new_point3(target_rmse, 1.0 + 0.5 * target_rmse,
				0.0, units.unit_meter())!, spatial.quaternion_identity())!
			mut pe0 := localization.new_pose_estimate(est0_p, &src, &mdl, t0, quality.valid(),
				0.05, 0.01, 1.0, state.new_revision(1))!
			defer {
				pe0.destroy()
			}
			mut pe1 := localization.new_pose_estimate(est1_p, &src, &mdl, t0, quality.valid(),
				0.05, 0.01, 1.0, state.new_revision(1))!
			defer {
				pe1.destroy()
			}
			mut ests := []&localization.PoseEstimate{cap: 2}
			unsafe { ests.flags.set(.noslices) }
			defer {
				unsafe { ests.free() }
			}
			ests << &pe0
			ests << &pe1
			mut refs := []spatial.Pose{cap: 2}
			unsafe { refs.flags.set(.noslices) }
			defer {
				unsafe { refs.free() }
			}
			refs << ref0
			refs << ref1
			tol := spatial.Tolerance{
				position_tol:  0.5
				angle_tol_rad: 0.1
			}
			mut rpt := localization.evaluate_trajectory('drift-traj', ests, refs, tol)!
			defer {
				rpt.destroy()
			}
			int_out = rpt.matched_count()
			int_sec = rpt.within_tolerance_count()
			num_out = rpt.ate_rmse()
			num_sec = rpt.mean_angle_error_rad()
			bool_out = rpt.is_valid()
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

fn test_robotics_localization_contract() ! {
	cases := [
		'honest-no-global-convergence-predicate',
		'unobserved-localizer-reports-unknown',
		'fresh-pose-reports-tracking',
		'expired-pose-transitions-to-stale',
		'high-uncertainty-pose-reports-degraded',
		'explicit-mark-lost-transitions-to-lost',
		'reject-frame-mismatch-atomically',
		'reject-non-monotonic-pose-timestamp',
		'offline-trajectory-evaluation-computes-ate',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-localization'
		test:     'tools.drift.tests.robotics_localization_drift_test#test_robotics_localization_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_localization_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
