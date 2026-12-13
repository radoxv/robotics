module main

import base.clock
import base.errors
import drift_v
import geometry
import geometry.spatial
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import robotics.mapping
import time
import x.json2

fn run_robotics_mapping_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := true
	mut err_code := ''
	mut category := ''
	mut status := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut bool_out := false
	mut bool_sec := false
	observed_writes := []string{}

	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	f_map := robotics.new_frame_id('map')!

	match op {
		'mapping_honest_predicates' {
			bool_out = mapping.performs_motion_planning()
			bool_sec = mapping.treats_unknown_as_free()
		}
		'mapping_initial_all_unknown' {
			w := int(ctx.when_int(case_id, 'int_input')!)
			h := int(ctx.when_int(case_id, 'int_arg')!)
			req := mapping.required_grid_bytes(w, h)!
			cfg := mapping.OccupancyGridConfig{
				map_id:             'm0'
				frame:              f_map
				unit:               units.unit_meter()
				width:              w
				height:             h
				resolution:         1.0
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   req
				max_age:            1000 * time.millisecond
				occupied_threshold: 0.65
				free_threshold:     0.35
			}
			mut om := mapping.new_occupancy_map(cfg, t0)!
			defer {
				om.destroy()
			}
			mut snap := om.snapshot(t0)!
			defer {
				snap.destroy()
			}
			c := snap.counts()
			int_out = c.unknown
			int_sec = c.free
		}
		'mapping_ram_limit_exceeded' {
			w := int(ctx.when_int(case_id, 'int_input')!)
			h := int(ctx.when_int(case_id, 'int_arg')!)
			req := mapping.required_grid_bytes(w, h)!
			cfg := mapping.OccupancyGridConfig{
				map_id:             'm0'
				frame:              f_map
				unit:               units.unit_meter()
				width:              w
				height:             h
				resolution:         1.0
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   req - 1
				max_age:            1000 * time.millisecond
				occupied_threshold: 0.65
				free_threshold:     0.35
			}
			if mut om := mapping.new_occupancy_map(cfg, t0) {
				om.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'mapping_log_odds_conservation' {
			req := mapping.required_grid_bytes(4, 4)!
			cfg := mapping.OccupancyGridConfig{
				map_id:             'm0'
				frame:              f_map
				unit:               units.unit_meter()
				width:              4
				height:             4
				resolution:         1.0
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   req
				max_age:            1000 * time.millisecond
				occupied_threshold: 0.65
				free_threshold:     0.35
			}
			mut om := mapping.new_occupancy_map(cfg, t0)!
			defer {
				om.destroy()
			}
			s_occ := om.update_cell_log_odds(0, 0, 2.0, t0)!
			s_fre := om.update_cell_log_odds(1, 1, -2.0, t0)!
			mut snap := om.snapshot(t0)!
			defer {
				snap.destroy()
			}
			c := snap.counts()
			int_out = c.unknown + c.free + c.occupied
			occ_str := if s_occ == .occupied { 'occupied' } else { 'other' }
			fre_str := if s_fre == .free { 'free' } else { 'other' }
			status = '${occ_str}:${fre_str}'
			bool_out = c.occupied == 1 && c.free == 1 && c.unknown == 14
		}
		'mapping_integrate_cloud_ok' {
			req := mapping.required_grid_bytes(8, 8)!
			cfg := mapping.OccupancyGridConfig{
				map_id:             'm0'
				frame:              f_map
				unit:               units.unit_meter()
				width:              8
				height:             8
				resolution:         1.0
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   req
				max_age:            1000 * time.millisecond
				occupied_threshold: 0.65
				free_threshold:     0.35
			}
			mut om := mapping.new_occupancy_map(cfg, t0)!
			defer {
				om.destroy()
			}
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 256
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			pc.push_point(1.5, 2.5, 0.0, 0.0)!
			pc.push_point(3.5, 4.5, 0.0, 0.0)!
			int_out = om.integrate_point_cloud(&pc, t0)!
		}
		'mapping_cloud_frame_mismatch' {
			req := mapping.required_grid_bytes(8, 8)!
			cfg := mapping.OccupancyGridConfig{
				map_id:             'm0'
				frame:              f_map
				unit:               units.unit_meter()
				width:              8
				height:             8
				resolution:         1.0
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   req
				max_age:            1000 * time.millisecond
				occupied_threshold: 0.65
				free_threshold:     0.35
			}
			mut om := mapping.new_occupancy_map(cfg, t0)!
			defer {
				om.destroy()
			}
			f_wrong := robotics.new_frame_id('lidar')!
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_wrong
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 256
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			pc.push_point(1.0, 1.0, 0.0, 0.0)!
			if n := om.integrate_point_cloud(&pc, t0) {
				int_out = n
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'mapping_cloud_transform_undersized' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			f_lidar := robotics.new_frame_id('lidar')!
			mut src := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_lidar
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 256
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				src.destroy()
			}
			src.push_point(1.0, 0.0, 0.0, 0.0)!
			src.push_point(2.0, 0.0, 0.0, 0.0)!
			mut dst := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       lim
				max_memory_bytes: 256
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				dst.destroy()
			}
			dst.push_point(9.0, 9.0, 9.0, 0.0)!
			tr := spatial.new_transform(f_map, f_lidar, geometry.new_point3(1.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			if _ := src.transform_into(tr, mut dst) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			bool_out = dst.len() == 1 && math.abs(dst.point_at(0)!.x() - 9.0) < 1e-12
		}
		'mapping_snapshot_stale' {
			req := mapping.required_grid_bytes(4, 4)!
			cfg := mapping.OccupancyGridConfig{
				map_id:             'm0'
				frame:              f_map
				unit:               units.unit_meter()
				width:              4
				height:             4
				resolution:         1.0
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   req
				max_age:            1000 * time.millisecond
				occupied_threshold: 0.65
				free_threshold:     0.35
			}
			mut om := mapping.new_occupancy_map(cfg, t0)!
			defer {
				om.destroy()
			}
			mc.advance(2000 * time.millisecond)!
			t_stale := provenance.from_instant(mc.monotonic_now()!)!
			if mut snap := om.snapshot(t_stale) {
				snap.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'mapping_cell_oob' {
			oob := int(ctx.when_int(case_id, 'int_input')!)
			req := mapping.required_grid_bytes(4, 4)!
			cfg := mapping.OccupancyGridConfig{
				map_id:             'm0'
				frame:              f_map
				unit:               units.unit_meter()
				width:              4
				height:             4
				resolution:         1.0
				origin_x:           0.0
				origin_y:           0.0
				max_memory_bytes:   req
				max_age:            1000 * time.millisecond
				occupied_threshold: 0.65
				free_threshold:     0.35
			}
			mut om := mapping.new_occupancy_map(cfg, t0)!
			defer {
				om.destroy()
			}
			mut snap := om.snapshot(t0)!
			defer {
				snap.destroy()
			}
			if _ := snap.cell_at(oob, 0) {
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
	obs_map['bool_output'] = json2.Any(bool_out)
	obs_map['bool_secondary'] = json2.Any(bool_sec)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			obs.free()
			if err_code != '' {
				err_code.free()
			}
			if status != '' {
				status.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, observed_writes)
	}
}

fn test_robotics_mapping_contract() ! {
	cases := [
		'honest-no-planning-and-unknown-distinct-predicates',
		'fresh-occupancy-map-all-unknown-not-free',
		'reject-grid-one-byte-under-abi-ram-budget',
		'log-odds-updates-preserve-cell-conservation',
		'point-cloud-integration-marks-occupied-cells',
		'point-cloud-integration-rejects-frame-mismatch',
		'point-cloud-transform-into-undersized-atomic',
		'snapshot-rejects-stale-map',
		'reject-out-of-bounds-cell-access',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-mapping'
		test:     'tools.drift.tests.robotics_mapping_drift_test#test_robotics_mapping_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_mapping_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
