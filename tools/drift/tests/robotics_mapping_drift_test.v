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
		'mapping_voxel_negative_origin_floor' {
			res := ctx.when_any(case_id, 'num_input')!.f64()
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       8
				max_memory_bytes: 1024
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			pc.push_point(0.02, 0.02, 0.02, 0.0)!
			pc.push_point(-0.02, -0.02, -0.02, 0.0)!
			pc.push_point(0.08, 0.08, 0.08, 0.0)!
			pc.push_point(-0.08, -0.08, -0.08, 0.0)!
			req := mapping.required_voxel_memory_bytes(pc.len(), 8, false)!
			mut ds := mapping.voxel_downsample(&pc, mapping.VoxelDownsampleConfig{
				resolution:       res
				max_voxels:       8
				max_memory_bytes: req
			})!
			defer {
				ds.destroy()
			}
			int_out = ds.len()
			p0 := ds.point_at(0)!
			p1 := ds.point_at(1)!
			bool_out = math.abs(p0.x() - (-0.05)) < 1e-12 && math.abs(p1.x() - 0.05) < 1e-12
				&& math.floor(p0.x() / res) == -1.0 && math.floor(p1.x() / res) == 0.0
		}
		'mapping_voxel_permutation_invariant' {
			res := ctx.when_any(case_id, 'num_input')!.f64()
			q_unc := quality.uncertain(.uncalibrated)!
			mut pc_a := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       8
				max_memory_bytes: 1024
				max_age:          500 * time.millisecond
				with_intensities: true
			}, t0, q_unc)!
			defer {
				pc_a.destroy()
			}
			mut pc_b := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       8
				max_memory_bytes: 1024
				max_age:          500 * time.millisecond
				with_intensities: true
			}, t0, q_unc)!
			defer {
				pc_b.destroy()
			}
			// Includes a 3-point cell with mixed-sign intensity cancellation [-2^100, 1, +2^100],
			// a 2-point negative cell, and a 1-point positive cell in distinct permutations.
			big_i := f32(math.pow(2.0, 100.0))
			pc_a.push_point(-0.20, -0.10, 0.05, f32(1.5))!
			pc_a.push_point(-0.05, -0.20, 0.20, f32(3.5))!
			pc_a.push_point(0.05, 0.05, 0.05, -big_i)!
			pc_a.push_point(0.10, 0.10, 0.10, f32(1.0))!
			pc_a.push_point(0.15, 0.15, 0.15, big_i)!
			pc_a.push_point(0.60, -0.10, -0.10, f32(7.0))!

			pc_b.push_point(0.15, 0.15, 0.15, big_i)!
			pc_b.push_point(0.60, -0.10, -0.10, f32(7.0))!
			pc_b.push_point(-0.05, -0.20, 0.20, f32(3.5))!
			pc_b.push_point(0.05, 0.05, 0.05, -big_i)!
			pc_b.push_point(-0.20, -0.10, 0.05, f32(1.5))!
			pc_b.push_point(0.10, 0.10, 0.10, f32(1.0))!

			req := mapping.required_voxel_memory_bytes(6, 8, true)!
			vcfg := mapping.VoxelDownsampleConfig{
				resolution:       res
				max_voxels:       8
				max_memory_bytes: req
			}
			mut ds_a := mapping.voxel_downsample(&pc_a, vcfg)!
			defer {
				ds_a.destroy()
			}
			mut ds_b := mapping.voxel_downsample(&pc_b, vcfg)!
			defer {
				ds_b.destroy()
			}
			int_out = ds_a.len()
			mut exact := ds_a.len() == 3 && ds_b.len() == 3
			for i := 0; i < ds_a.len() && exact; i++ {
				pa := ds_a.point_at(i)!
				pb := ds_b.point_at(i)!
				ia := ds_a.intensity_at(i)!
				ib := ds_b.intensity_at(i)!
				if math.f64_bits(pa.x()) != math.f64_bits(pb.x())
					|| math.f64_bits(pa.y()) != math.f64_bits(pb.y())
					|| math.f64_bits(pa.z()) != math.f64_bits(pb.z())
					|| math.f32_bits(ia) != math.f32_bits(ib) {
					exact = false
				}
			}
			if exact {
				p0 := ds_a.point_at(0)!
				p1 := ds_a.point_at(1)!
				p2 := ds_a.point_at(2)!
				i0 := ds_a.intensity_at(0)!
				i1 := ds_a.intensity_at(1)!
				i2 := ds_a.intensity_at(2)!
				// Verify independent canonical order (-1,-1,0) < (0,0,0) < (2,-1,-1) and exact centroids/intensities.
				exact = math.abs(p0.x() - (-0.125)) < 1e-12 && math.abs(f64(i0) - 2.5) < 1e-6
					&& math.abs(p1.x() - 0.10) < 1e-12
					&& math.f32_bits(i1) == math.f32_bits(f32(1.0 / 3.0))
					&& math.abs(p2.x() - 0.60) < 1e-12 && math.abs(f64(i2) - 7.0) < 1e-6
			}
			bool_out = exact
			bool_sec = ds_a.frame().equals(f_map) && ds_a.max_age() == 500 * time.millisecond
				&& ds_a.quality().severity() == q_unc.severity() && ds_a.is_fresh_at(t0)!
		}
		'mapping_voxel_empty_preserves_metadata' {
			res := ctx.when_any(case_id, 'num_input')!.f64()
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 512
				max_age:          750 * time.millisecond
				with_intensities: true
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			req := mapping.required_voxel_memory_bytes(0, 4, true)!
			mut ds := mapping.voxel_downsample(&pc, mapping.VoxelDownsampleConfig{
				resolution:       res
				max_voxels:       4
				max_memory_bytes: req
			})!
			defer {
				ds.destroy()
			}
			int_out = ds.len()
			bool_out = ds.frame().equals(f_map) && ds.has_intensities()
				&& ds.max_age() == 750 * time.millisecond
				&& ds.observed_at().monotonic_ns() == t0.monotonic_ns() && ds.is_fresh_at(t0)!
		}
		'mapping_voxel_reject_resolution' {
			res := ctx.when_any(case_id, 'num_input')!.f64()
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 512
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			pc.push_point(1.0, 2.0, 3.0, 0.0)!
			if mut ds := mapping.voxel_downsample(&pc, mapping.VoxelDownsampleConfig{
				resolution:       res
				max_voxels:       4
				max_memory_bytes: 4096
			})
			{
				ds.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'mapping_voxel_reject_coord_overflow' {
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 512
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			pc.push_point(1e16, 0.0, 0.0, 0.0)!
			if mut ds := mapping.voxel_downsample(&pc, mapping.VoxelDownsampleConfig{
				resolution:       0.1
				max_voxels:       4
				max_memory_bytes: 4096
			})
			{
				ds.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'mapping_voxel_reject_max_voxels' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       8
				max_memory_bytes: 1024
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			pc.push_point(0.0, 0.0, 0.0, 0.0)!
			pc.push_point(1.0, 0.0, 0.0, 0.0)!
			pc.push_point(2.0, 0.0, 0.0, 0.0)!
			pc.push_point(3.0, 0.0, 0.0, 0.0)!
			req := mapping.required_voxel_memory_bytes(4, 4, false)!
			if mut ds := mapping.voxel_downsample(&pc, mapping.VoxelDownsampleConfig{
				resolution:       0.5
				max_voxels:       lim
				max_memory_bytes: req
			})
			{
				ds.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'mapping_voxel_reject_memory_budget' {
			lim := u64(ctx.when_int(case_id, 'int_limit')!)
			mut pc := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 512
				max_age:          1000 * time.millisecond
				with_intensities: false
			}, t0, quality.valid())!
			defer {
				pc.destroy()
			}
			pc.push_point(1.0, 2.0, 3.0, 0.0)!
			if mut ds := mapping.voxel_downsample(&pc, mapping.VoxelDownsampleConfig{
				resolution:       0.5
				max_voxels:       4
				max_memory_bytes: lim
			})
			{
				ds.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'mapping_voxel_into_undersized_atomic' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			mc.advance(200 * time.millisecond)!
			t_src := provenance.from_instant(mc.monotonic_now()!)!
			q_src := quality.uncertain(.uncalibrated)!
			mut src := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       8
				max_memory_bytes: 1024
				max_age:          5000 * time.millisecond
				with_intensities: true
			}, t_src, q_src)!
			defer {
				src.destroy()
			}
			src.push_point(0.0, 0.0, 0.0, f32(1.0))!
			src.push_point(1.0, 0.0, 0.0, f32(2.0))!
			src.push_point(2.0, 0.0, 0.0, f32(3.0))!
			mut dst := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       lim
				max_memory_bytes: 256
				max_age:          150 * time.millisecond
				with_intensities: true
			}, t0, quality.valid())!
			defer {
				dst.destroy()
			}
			dst.push_point(9.0, 8.0, 7.0, f32(6.5))!
			orig_cap := dst.cap()
			orig_mem := dst.memory_bytes()
			req := mapping.required_voxel_memory_bytes(3, 4, true)!
			if _ := mapping.voxel_downsample_into(&src, mut dst, mapping.VoxelDownsampleConfig{
				resolution:       0.5
				max_voxels:       4
				max_memory_bytes: req
			})
			{
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			dp := dst.point_at(0)!
			di := dst.intensity_at(0)!
			bool_out = dst.len() == 1 && dp.x() == 9.0 && dp.y() == 8.0 && dp.z() == 7.0
				&& di == f32(6.5) && dst.observed_at().monotonic_ns() == t0.monotonic_ns()
				&& dst.quality().severity() == quality.valid().severity()
				&& dst.max_age() == 150 * time.millisecond && dst.cap() == orig_cap
				&& dst.memory_bytes() == orig_mem
		}
		'mapping_voxel_into_ok_preserves_dst_policy' {
			res := ctx.when_any(case_id, 'num_input')!.f64()
			mc.advance(250 * time.millisecond)!
			t_src := provenance.from_instant(mc.monotonic_now()!)!
			q_src := quality.uncertain(.uncalibrated)!
			mut src := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       8
				max_memory_bytes: 1024
				max_age:          5000 * time.millisecond
				with_intensities: true
			}, t_src, q_src)!
			defer {
				src.destroy()
			}
			src.push_point(0.1, 0.1, 0.1, f32(2.0))!
			src.push_point(0.3, 0.3, 0.3, f32(4.0))!
			src.push_point(-0.2, -0.2, -0.2, f32(5.0))!
			mut dst := mapping.new_point_cloud(mapping.PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 512
				max_age:          100 * time.millisecond
				with_intensities: true
			}, t0, quality.valid())!
			defer {
				dst.destroy()
			}
			dst.push_point(99.0, 99.0, 99.0, f32(99.0))!
			req := mapping.required_voxel_memory_bytes(3, 4, true)!
			int_out = mapping.voxel_downsample_into(&src, mut dst, mapping.VoxelDownsampleConfig{
				resolution:       res
				max_voxels:       4
				max_memory_bytes: req
			})!
			p0 := dst.point_at(0)!
			p1 := dst.point_at(1)!
			bool_out = dst.len() == 2 && math.abs(p0.x() - (-0.2)) < 1e-12
				&& math.abs(p1.x() - 0.2) < 1e-12 && math.abs(f64(dst.intensity_at(0)!) - 5.0) < 1e-6
				&& math.abs(f64(dst.intensity_at(1)!) - 3.0) < 1e-6
			bool_sec = dst.observed_at().monotonic_ns() == t_src.monotonic_ns()
				&& dst.quality().severity() == q_src.severity()
				&& dst.max_age() == 100 * time.millisecond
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
		'voxel-downsample-negative-origin-floor-not-truncation',
		'voxel-downsample-permutation-invariant-canonical-order',
		'voxel-downsample-empty-cloud-preserves-metadata',
		'voxel-downsample-rejects-non-positive-resolution',
		'voxel-downsample-rejects-out-of-range-coordinate',
		'voxel-downsample-rejects-max-voxels-cap',
		'voxel-downsample-rejects-memory-budget-exceeded',
		'voxel-downsample-into-undersized-dst-atomic',
		'voxel-downsample-into-preserves-dst-policy-and-writes-centroids',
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
