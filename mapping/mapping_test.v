module mapping

import base.clock
import base.errors
import geometry
import geometry.spatial
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import time

fn make_map_cfg(w int, h int, mem u64) !OccupancyGridConfig {
	f := robotics.new_frame_id('map')!
	return OccupancyGridConfig{
		map_id:             'grid-01'
		frame:              f
		unit:               units.unit_meter()
		width:              w
		height:             h
		resolution:         0.5
		origin_x:           -1.0
		origin_y:           -1.0
		max_memory_bytes:   mem
		max_age:            1000 * time.millisecond
		occupied_threshold: 0.65
		free_threshold:     0.35
	}
}

fn test_honest_predicates_and_ram_budget() ! {
	assert !performs_motion_planning()
	assert !treats_unknown_as_free()

	req := required_grid_bytes(4, 4)!
	assert req > 0
	bad_cfg := make_map_cfg(4, 4, req - 1)!
	if _ := bad_cfg.validate() {
		assert false, 'one byte under budget must fail'
	} else {
		assert errors.code_of(err) == err_memory_limit_exceeded
		errors.destroy_error(err)
	}
}

fn test_occupancy_map_init_updates_snapshot_and_morton() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	req := required_grid_bytes(4, 4)!
	cfg := make_map_cfg(4, 4, req)!
	mut om := &OccupancyMap{}
	unsafe {
		*om = new_occupancy_map(cfg, t0)!
	}
	defer {
		om.destroy()
		unsafe { free(om) }
	}
	assert om.is_valid()

	mut v0 := &OccupancyView{}
	unsafe {
		*v0 = om.snapshot(t0)!
	}
	defer {
		v0.destroy()
		unsafe { free(v0) }
	}
	c0 := v0.counts()
	assert c0.unknown == 16 && c0.free == 0 && c0.occupied == 0
	assert v0.cell_at(0, 0)! == .unknown
	assert v0.is_fresh_at(t0)!

	wx, wy := v0.cell_to_world(1, 2)!
	assert math.abs(wx - (-0.25)) < 1e-12
	assert math.abs(wy - 0.25) < 1e-12
	gx, gy := v0.world_to_cell(wx, wy)!
	assert gx == 1 && gy == 2

	st1 := om.update_cell_log_odds(1, 2, 2.0, t0)!
	assert st1 == .occupied
	st2 := om.update_cell_log_odds(0, 0, -2.0, t0)!
	assert st2 == .free
	rev := om.set_cell_state(3, 3, .occupied, t0)!
	assert rev.value() == 4

	mut mr := &MapRef{}
	unsafe {
		*mr = om.map_ref()!
	}
	assert mr.is_valid()
	assert mr.map_id() == 'grid-01'
	assert mr.is_fresh_at(t0)!
	mut mr_clone := &MapRef{}
	unsafe {
		*mr_clone = mr.clone()
	}
	assert mr_clone.revision().value() == mr.revision().value()
	mr_clone.destroy()
	mr.destroy()
	unsafe {
		free(mr_clone)
		free(mr)
	}

	mk := om.morton_key(1, 2)!
	assert mk > 0

	if _ := v0.cell_at(99, 0) {
		assert false, 'OOB cell must fail'
	} else {
		assert errors.code_of(err) == err_out_of_bounds
		errors.destroy_error(err)
	}

	// Stale snapshot check.
	mc.advance(2000 * time.millisecond)!
	t_stale := provenance.from_instant(mc.monotonic_now()!)!
	if mut vs := om.snapshot(t_stale) {
		vs.destroy()
		assert false, 'stale snapshot must fail'
	} else {
		assert errors.code_of(err) == err_stale_map
		errors.destroy_error(err)
	}
}

fn test_point_cloud_and_atomic_transform() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	f_lidar := robotics.new_frame_id('lidar')!
	f_map := robotics.new_frame_id('map')!

	pc_cfg := PointCloudConfig{
		frame:            f_lidar
		unit:             units.unit_meter()
		max_points:       4
		max_memory_bytes: 256
		max_age:          1000 * time.millisecond
		with_intensities: false
	}
	mut pc := &PointCloud{}
	unsafe {
		*pc = new_point_cloud(pc_cfg, t0, quality.valid())!
	}
	defer {
		pc.destroy()
		unsafe { free(pc) }
	}
	pc.push_point(1.0, 2.0, 0.5, 0.0)!
	pc.push_point(3.0, 4.0, 1.5, 0.0)!
	assert pc.len() == 2
	b := pc.bounds()!
	assert math.abs(b.min_x() - 1.0) < 1e-12 && math.abs(b.max_x() - 3.0) < 1e-12

	// Undersized dst must fail atomically without touching dst.
	small_cfg := PointCloudConfig{
		frame:            f_map
		unit:             units.unit_meter()
		max_points:       1
		max_memory_bytes: 256
		max_age:          1000 * time.millisecond
		with_intensities: false
	}
	mut small_dst := &PointCloud{}
	unsafe {
		*small_dst = new_point_cloud(small_cfg, t0, quality.valid())!
	}
	defer {
		small_dst.destroy()
		unsafe { free(small_dst) }
	}
	small_dst.push_point(9.0, 9.0, 9.0, 0.0)!
	tr := spatial.new_transform(f_map, f_lidar, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	if _ := pc.transform_into(tr, mut small_dst) {
		assert false, 'undersized dst must fail'
	} else {
		assert errors.code_of(err) == err_buffer_too_small
		errors.destroy_error(err)
	}
	assert small_dst.len() == 1
	assert math.abs(small_dst.point_at(0)!.x() - 9.0) < 1e-12

	// Valid transform and integrate into OccupancyMap.
	dst_cfg := PointCloudConfig{
		frame:            f_map
		unit:             units.unit_meter()
		max_points:       4
		max_memory_bytes: 256
		max_age:          1000 * time.millisecond
		with_intensities: false
	}
	mut dst := &PointCloud{}
	unsafe {
		*dst = new_point_cloud(dst_cfg, t0, quality.valid())!
	}
	defer {
		dst.destroy()
		unsafe { free(dst) }
	}
	written := pc.transform_into(tr, mut dst)!
	assert written == 2

	req := required_grid_bytes(16, 16)!
	m_cfg := make_map_cfg(16, 16, req)!
	mut om := &OccupancyMap{}
	unsafe {
		*om = new_occupancy_map(m_cfg, t0)!
	}
	defer {
		om.destroy()
		unsafe { free(om) }
	}
	n_occ := om.integrate_point_cloud(dst, t0)!
	assert n_occ == 2
}

fn test_point_cloud_self_aliasing_transform_with_intensities() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.destroy()
	unsafe { free(mc) }

	f_map := robotics.new_frame_id('map')!
	cfg := PointCloudConfig{
		frame:            f_map
		unit:             units.unit_meter()
		max_points:       4
		max_memory_bytes: 256
		max_age:          1000 * time.millisecond
		with_intensities: true
	}
	mut pc := &PointCloud{}
	unsafe {
		*pc = new_point_cloud(cfg, t0, quality.valid())!
	}
	defer {
		pc.destroy()
		unsafe { free(pc) }
	}
	pc.push_point(1.0, 2.0, 3.0, f32(0.75))!
	pc.push_point(4.0, 5.0, 6.0, f32(0.25))!

	tr := spatial.new_transform(f_map, f_map, geometry.new_point3(10.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	written := pc.transform_into(tr, mut pc)!
	assert written == 2
	assert pc.len() == 2
	assert math.abs(pc.point_at(0)!.x() - 11.0) < 1e-12
	assert math.abs(pc.point_at(1)!.x() - 14.0) < 1e-12
	assert pc.intensities.len == 2
	assert pc.intensities[0] == f32(0.75)
	assert pc.intensities[1] == f32(0.25)
}

fn make_voxel_t0() !provenance.SampleTime {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.destroy()
	unsafe { free(mc) }
	return t0
}

fn test_voxel_downsample_negative_origin_floor_not_truncation() ! {
	t0 := make_voxel_t0()!
	f_lidar := robotics.new_frame_id('lidar')!
	cfg := PointCloudConfig{
		frame:            f_lidar
		unit:             units.unit_meter()
		max_points:       8
		max_memory_bytes: 1024
		max_age:          500 * time.millisecond
		with_intensities: true
	}
	mut pc := &PointCloud{}
	unsafe {
		*pc = new_point_cloud(cfg, t0, quality.valid())!
	}
	defer {
		pc.destroy()
		unsafe { free(pc) }
	}
	// Insert points in non-canonical order around origin (-res, +res) with res = 0.1.
	pc.push_point(0.09, 0.09, 0.09, f32(4.0))!
	pc.push_point(-0.01, -0.01, -0.01, f32(1.0))!
	pc.push_point(-0.01, 0.01, -0.01, f32(9.0))!
	pc.push_point(0.01, 0.01, 0.01, f32(2.0))!
	pc.push_point(-0.09, -0.09, -0.09, f32(3.0))!

	req := required_voxel_memory_bytes(pc.len(), 8, true)!
	mut ds := &PointCloud{}
	unsafe {
		*ds = voxel_downsample(pc, VoxelDownsampleConfig{
			resolution:       0.1
			max_voxels:       8
			max_memory_bytes: req
		})!
	}
	defer {
		ds.destroy()
		unsafe { free(ds) }
	}
	// Strict floor separates (-1,-1,-1), (-1,0,-1), and (0,0,0) in canonical order.
	assert ds.len() == 3
	p0 := ds.point_at(0)!
	p1 := ds.point_at(1)!
	p2 := ds.point_at(2)!
	assert math.abs(p0.x() - (-0.05)) < 1e-12
	assert math.abs(p0.y() - (-0.05)) < 1e-12
	assert math.abs(p0.z() - (-0.05)) < 1e-12
	assert math.abs(f64(ds.intensity_at(0)!) - 2.0) < 1e-6

	assert math.abs(p1.x() - (-0.01)) < 1e-12
	assert math.abs(p1.y() - 0.01) < 1e-12
	assert math.abs(p1.z() - (-0.01)) < 1e-12
	assert math.abs(f64(ds.intensity_at(1)!) - 9.0) < 1e-6

	assert math.abs(p2.x() - 0.05) < 1e-12
	assert math.abs(p2.y() - 0.05) < 1e-12
	assert math.abs(p2.z() - 0.05) < 1e-12
	assert math.abs(f64(ds.intensity_at(2)!) - 3.0) < 1e-6

	// Tight (-eps, +eps) around 0 must never merge into a single voxel.
	mut eps_pc := &PointCloud{}
	unsafe {
		*eps_pc = new_point_cloud(PointCloudConfig{
			frame:            f_lidar
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		eps_pc.destroy()
		unsafe { free(eps_pc) }
	}
	eps_pc.push_point(1e-12, 1e-12, 1e-12, 0.0)!
	eps_pc.push_point(-1e-12, -1e-12, -1e-12, 0.0)!
	mut eps_ds := &PointCloud{}
	unsafe {
		*eps_ds = voxel_downsample(eps_pc, VoxelDownsampleConfig{
			resolution:       1.0
			max_voxels:       4
			max_memory_bytes: 4096
		})!
	}
	defer {
		eps_ds.destroy()
		unsafe { free(eps_ds) }
	}
	assert eps_ds.len() == 2
	assert eps_ds.point_at(0)!.x() < 0.0
	assert eps_ds.point_at(1)!.x() > 0.0
}

fn test_voxel_downsample_numerical_edges_and_rejections() ! {
	t0 := make_voxel_t0()!
	f_map := robotics.new_frame_id('map')!

	// Invalid configs fail closed.
	bad_cfgs := [
		VoxelDownsampleConfig{},
		VoxelDownsampleConfig{
			resolution:       0.0
			max_voxels:       4
			max_memory_bytes: 4096
		},
		VoxelDownsampleConfig{
			resolution:       -0.5
			max_voxels:       4
			max_memory_bytes: 4096
		},
		VoxelDownsampleConfig{
			resolution:       math.nan()
			max_voxels:       4
			max_memory_bytes: 4096
		},
		VoxelDownsampleConfig{
			resolution:       math.inf(1)
			max_voxels:       4
			max_memory_bytes: 4096
		},
		VoxelDownsampleConfig{
			resolution:       math.inf(-1)
			max_voxels:       4
			max_memory_bytes: 4096
		},
		VoxelDownsampleConfig{
			resolution:       0.1
			max_voxels:       0
			max_memory_bytes: 4096
		},
		VoxelDownsampleConfig{
			resolution:       0.1
			max_voxels:       4
			max_memory_bytes: 0
		},
	]
	defer {
		unsafe { bad_cfgs.free() }
	}
	for c in bad_cfgs {
		if _ := c.validate() {
			assert false, 'invalid VoxelDownsampleConfig must fail'
		} else {
			assert errors.code_of(err) == err_invalid_config
			errors.destroy_error(err)
		}
	}

	// Uninitialized src fails closed.
	mut uninit := &PointCloud{}
	defer {
		unsafe { free(uninit) }
	}
	if mut out := voxel_downsample(uninit, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       4
		max_memory_bytes: 4096
	})
	{
		out.destroy()
		assert false, 'uninitialized src must fail'
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}

	// Coordinate precision loss / overflow (>= 2^53, <= -2^53, > 2^62, quotient Inf) fail closed.
	oob_coords := [
		9007199254740992.0,
		-9007199254740992.0,
		1e20,
		-1e20,
	]
	defer {
		unsafe { oob_coords.free() }
	}
	for bad_x in oob_coords {
		mut oob_pc := &PointCloud{}
		unsafe {
			*oob_pc = new_point_cloud(PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       2
				max_memory_bytes: 256
				max_age:          time.second
				with_intensities: false
			}, t0, quality.valid())!
		}
		oob_pc.push_point(bad_x, 0.0, 0.0, 0.0)!
		if mut out := voxel_downsample(oob_pc, VoxelDownsampleConfig{
			resolution:       1.0
			max_voxels:       4
			max_memory_bytes: 4096
		})
		{
			out.destroy()
			oob_pc.destroy()
			unsafe { free(oob_pc) }
			assert false, 'out-of-range coordinate must fail before i64 cast'
		} else {
			assert errors.code_of(err) == err_out_of_bounds
			errors.destroy_error(err)
		}
		oob_pc.destroy()
		unsafe { free(oob_pc) }
	}

	// Quotient overflow to +Inf with finite coordinate and tiny positive resolution.
	mut inf_pc := &PointCloud{}
	unsafe {
		*inf_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       2
			max_memory_bytes: 256
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		inf_pc.destroy()
		unsafe { free(inf_pc) }
	}
	inf_pc.push_point(1e308, 0.0, 0.0, 0.0)!
	if mut out := voxel_downsample(inf_pc, VoxelDownsampleConfig{
		resolution:       1e-10
		max_voxels:       4
		max_memory_bytes: 4096
	})
	{
		out.destroy()
		assert false, 'overflowing quotient must fail'
	} else {
		assert errors.code_of(err) == err_out_of_bounds
		errors.destroy_error(err)
	}

	// Exact representable boundary +/-(2^53 - 1) succeeds.
	mut edge_pc := &PointCloud{}
	unsafe {
		*edge_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		edge_pc.destroy()
		unsafe { free(edge_pc) }
	}
	edge_pc.push_point(9007199254740991.0, 0.0, 0.0, 0.0)!
	edge_pc.push_point(-9007199254740991.0, 0.0, 0.0, 0.0)!
	mut edge_ds := &PointCloud{}
	unsafe {
		*edge_ds = voxel_downsample(edge_pc, VoxelDownsampleConfig{
			resolution:       1.0
			max_voxels:       4
			max_memory_bytes: 4096
		})!
	}
	defer {
		edge_ds.destroy()
		unsafe { free(edge_ds) }
	}
	assert edge_ds.len() == 2
	assert edge_ds.point_at(0)!.x() == -9007199254740991.0
	assert edge_ds.point_at(1)!.x() == 9007199254740991.0

	// Boundary centroid escape regression: 3x (-0.1, -0.1, -0.1) at res = 0.1 stays in voxel (-1,-1,-1).
	mut bnd_pc := &PointCloud{}
	unsafe {
		*bnd_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		bnd_pc.destroy()
		unsafe { free(bnd_pc) }
	}
	for _ in 0 .. 3 {
		bnd_pc.push_point(-0.1, -0.1, -0.1, 0.0)!
	}
	mut bnd_ds := &PointCloud{}
	unsafe {
		*bnd_ds = voxel_downsample(bnd_pc, VoxelDownsampleConfig{
			resolution:       0.1
			max_voxels:       4
			max_memory_bytes: 4096
		})!
	}
	defer {
		bnd_ds.destroy()
		unsafe { free(bnd_ds) }
	}
	assert bnd_ds.len() == 1
	bp := bnd_ds.point_at(0)!
	assert bp.x() == -0.1 && bp.y() == -0.1 && bp.z() == -0.1
	assert math.floor(bp.x() / 0.1) == -1.0

	// Diameter bound counterexample: (0,0,0) + 2x(0.99,0.99,0.99) at res = 1.0.
	// Distance from (0,0,0) to centroid (0.66,0.66,0.66) is ~1.143 <= sqrt(3) * 1.0 (and > sqrt(3)/2).
	mut dia_pc := &PointCloud{}
	unsafe {
		*dia_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		dia_pc.destroy()
		unsafe { free(dia_pc) }
	}
	dia_pc.push_point(0.0, 0.0, 0.0, 0.0)!
	dia_pc.push_point(0.99, 0.99, 0.99, 0.0)!
	dia_pc.push_point(0.99, 0.99, 0.99, 0.0)!
	mut dia_ds := &PointCloud{}
	unsafe {
		*dia_ds = voxel_downsample(dia_pc, VoxelDownsampleConfig{
			resolution:       1.0
			max_voxels:       4
			max_memory_bytes: 4096
		})!
	}
	defer {
		dia_ds.destroy()
		unsafe { free(dia_ds) }
	}
	assert dia_ds.len() == 1
	dp := dia_ds.point_at(0)!
	assert math.abs(dp.x() - 0.66) < 1e-12
	dist0 := math.sqrt(dp.x() * dp.x() + dp.y() * dp.y() + dp.z() * dp.z())
	assert dist0 > math.sqrt(3.0) * 0.5
	assert dist0 <= math.sqrt(3.0) * 1.0 + 1e-12

	// Negative underflow (-1e-300 / 1e308 == -0.0) stays in voxel -1, distinct from +1e-300 in voxel 0.
	mut uf_pc := &PointCloud{}
	unsafe {
		*uf_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		uf_pc.destroy()
		unsafe { free(uf_pc) }
	}
	uf_pc.push_point(-1e-300, 0.0, 0.0, 0.0)!
	uf_pc.push_point(1e-300, 0.0, 0.0, 0.0)!
	mut uf_ds := &PointCloud{}
	unsafe {
		*uf_ds = voxel_downsample(uf_pc, VoxelDownsampleConfig{
			resolution:       1e308
			max_voxels:       4
			max_memory_bytes: 4096
		})!
	}
	defer {
		uf_ds.destroy()
		unsafe { free(uf_ds) }
	}
	assert uf_ds.len() == 2
	assert uf_ds.point_at(0)!.x() == -1e-300
	assert uf_ds.point_at(1)!.x() == 1e-300

	// Large-offset shifted Neumaier precision check: 1e12 + small delta inside res = 0.01.
	mut big_pc := &PointCloud{}
	unsafe {
		*big_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		big_pc.destroy()
		unsafe { free(big_pc) }
	}
	big_pc.push_point(1e12 + 0.001, 1e12 + 0.002, 1e12 + 0.003, 0.0)!
	big_pc.push_point(1e12 + 0.003, 1e12 + 0.004, 1e12 + 0.005, 0.0)!
	big_pc.push_point(1e12 + 0.005, 1e12 + 0.006, 1e12 + 0.007, 0.0)!
	mut big_ds := &PointCloud{}
	unsafe {
		*big_ds = voxel_downsample(big_pc, VoxelDownsampleConfig{
			resolution:       0.01
			max_voxels:       4
			max_memory_bytes: 4096
		})!
	}
	defer {
		big_ds.destroy()
		unsafe { free(big_ds) }
	}
	assert big_ds.len() == 1
	gp := big_ds.point_at(0)!
	assert math.abs(gp.x() - (1e12 + 0.003)) < 1e-7
	assert math.abs(gp.y() - (1e12 + 0.004)) < 1e-7
	assert math.abs(gp.z() - (1e12 + 0.005)) < 1e-7
}

fn test_voxel_downsample_caps_ram_metadata_and_into_atomicity() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	f_map := robotics.new_frame_id('map')!
	f_other := robotics.new_frame_id('lidar')!
	q_deg := quality.uncertain(.uncalibrated)!

	// Empty cloud preserves all metadata including freshness and intensity flag.
	mut empty_pc := &PointCloud{}
	unsafe {
		*empty_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          250 * time.millisecond
			with_intensities: false
		}, t0, q_deg)!
	}
	defer {
		empty_pc.destroy()
		unsafe { free(empty_pc) }
	}
	mut empty_out := &PointCloud{}
	unsafe {
		*empty_out = voxel_downsample(empty_pc, VoxelDownsampleConfig{
			resolution:       0.2
			max_voxels:       4
			max_memory_bytes: required_voxel_memory_bytes(0, 4, false)!
		})!
	}
	assert empty_out.len() == 0
	assert empty_out.frame().equals(f_map)
	assert empty_out.unit().scale() == units.unit_meter().scale()
	assert empty_out.observed_at().monotonic_ns() == t0.monotonic_ns()
	assert empty_out.quality().severity() == q_deg.severity()
	assert empty_out.max_age() == 250 * time.millisecond
	assert !empty_out.has_intensities()
	assert empty_out.is_fresh_at(t0)!
	// intensity_at fails closed when intensities are disabled.
	if _ := empty_out.intensity_at(0) {
		assert false, 'intensity_at must fail when intensities are disabled'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	mc.advance(500 * time.millisecond)!
	t_stale := provenance.from_instant(mc.monotonic_now()!)!
	assert !empty_out.is_fresh_at(t_stale)!
	// Idempotent double destroy under -gc none.
	empty_out.destroy()
	empty_out.destroy()
	unsafe { free(empty_out) }

	// Multi-voxel cloud exercising bucket growth + hash rehash (150 distinct voxels) + max_voxels cap.
	mut many_pc := &PointCloud{}
	unsafe {
		*many_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       160
			max_memory_bytes: 16384
			max_age:          time.second
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		many_pc.destroy()
		unsafe { free(many_pc) }
	}
	for i := 0; i < 150; i++ {
		many_pc.push_point(f64(i) * 1.0 + 0.25, -f64(i % 7), f64(i % 5) * 0.5, f32(i))!
	}
	// Cap at 149 fails with err_limit_exceeded.
	req_many := required_voxel_memory_bytes(150, 150, true)!
	if mut over := voxel_downsample(many_pc, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       149
		max_memory_bytes: req_many
	})
	{
		over.destroy()
		assert false, 'exceeding max_voxels must fail'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
	// Exact cap 150 succeeds.
	mut many_out := &PointCloud{}
	unsafe {
		*many_out = voxel_downsample(many_pc, VoxelDownsampleConfig{
			resolution:       0.5
			max_voxels:       150
			max_memory_bytes: req_many
		})!
	}
	assert many_out.len() == 150
	many_out.destroy()
	unsafe { free(many_out) }

	// Regression: interleaved bucket + hash table growth (64 -> 128 -> 256 -> 512 -> 1000)
	// must succeed under the exact required_voxel_memory_bytes(1000, 1000, false) budget.
	mut grow_pc := &PointCloud{}
	unsafe {
		*grow_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       1000
			max_memory_bytes: 32768
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		grow_pc.destroy()
		unsafe { free(grow_pc) }
	}
	for i := 0; i < 1000; i++ {
		grow_pc.push_point(f64(i) * 1.0 + 0.1, f64(i % 13), -f64(i % 11), 0.0)!
	}
	grow_req := required_voxel_memory_bytes(1000, 1000, false)!
	mut grow_out := &PointCloud{}
	unsafe {
		*grow_out = voxel_downsample(grow_pc, VoxelDownsampleConfig{
			resolution:       0.5
			max_voxels:       1000
			max_memory_bytes: grow_req
		})!
	}
	assert grow_out.len() == 1000
	grow_out.destroy()
	unsafe { free(grow_out) }

	// Tight memory budget fails with err_memory_limit_exceeded.
	if mut oom := voxel_downsample(many_pc, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       150
		max_memory_bytes: 128
	})
	{
		oom.destroy()
		assert false, 'under-budget max_memory_bytes must fail'
	} else {
		assert errors.code_of(err) == err_memory_limit_exceeded
		errors.destroy_error(err)
	}

	// voxel_downsample_into: frame mismatch, unit mismatch, intensity mismatch, undersized dst, self-aliasing.
	mut dst_small := &PointCloud{}
	unsafe {
		*dst_small = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       2
			max_memory_bytes: 512
			max_age:          time.second
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		dst_small.destroy()
		unsafe { free(dst_small) }
	}
	dst_small.push_point(7.0, 8.0, 9.0, f32(0.5))!
	if _ := voxel_downsample_into(many_pc, mut dst_small, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       150
		max_memory_bytes: req_many
	})
	{
		assert false, 'undersized dst must fail'
	} else {
		assert errors.code_of(err) == err_buffer_too_small
		errors.destroy_error(err)
	}
	assert dst_small.len() == 1
	assert dst_small.point_at(0)!.x() == 7.0
	assert dst_small.intensity_at(0)! == f32(0.5)

	mut dst_wrong_frame := &PointCloud{}
	unsafe {
		*dst_wrong_frame = new_point_cloud(PointCloudConfig{
			frame:            f_other
			unit:             units.unit_meter()
			max_points:       160
			max_memory_bytes: 16384
			max_age:          time.second
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		dst_wrong_frame.destroy()
		unsafe { free(dst_wrong_frame) }
	}
	if _ := voxel_downsample_into(many_pc, mut dst_wrong_frame, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       150
		max_memory_bytes: req_many
	})
	{
		assert false, 'frame mismatch must fail'
	} else {
		assert errors.code_of(err) == err_frame_mismatch
		errors.destroy_error(err)
	}

	mut dst_no_int := &PointCloud{}
	unsafe {
		*dst_no_int = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       160
			max_memory_bytes: 16384
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		dst_no_int.destroy()
		unsafe { free(dst_no_int) }
	}
	if _ := voxel_downsample_into(many_pc, mut dst_no_int, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       150
		max_memory_bytes: req_many
	})
	{
		assert false, 'intensity mode mismatch must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	// Self-aliasing voxel_downsample_into(&pc, mut pc, cfg) with > 32 points in one voxel (hits introsort).
	mut alias_pc := &PointCloud{}
	unsafe {
		*alias_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       48
			max_memory_bytes: 4096
			max_age:          time.second
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		alias_pc.destroy()
		unsafe { free(alias_pc) }
	}
	for i := 0; i < 40; i++ {
		alias_pc.push_point(0.01 * f64(39 - i), 0.01 * f64(i), 0.0, f32(i + 1))!
	}
	alias_pc.push_point(-0.5, -0.5, -0.5, f32(10.0))!
	alias_req := required_voxel_memory_bytes(alias_pc.len(), 8, true)!
	written := voxel_downsample_into(alias_pc, mut alias_pc, VoxelDownsampleConfig{
		resolution:       1.0
		max_voxels:       8
		max_memory_bytes: alias_req
	})!
	assert written == 2
	assert alias_pc.len() == 2
	assert math.abs(alias_pc.point_at(0)!.x() - (-0.5)) < 1e-12
	assert math.abs(f64(alias_pc.intensity_at(0)!) - 10.0) < 1e-6
	assert math.abs(alias_pc.point_at(1)!.x() - 0.195) < 1e-12
	assert math.abs(alias_pc.point_at(1)!.y() - 0.195) < 1e-12
	assert math.abs(f64(alias_pc.intensity_at(1)!) - 20.5) < 1e-5

	// Three occupied destination slots form a permutation cycle, not spare space.
	alias_pc.trim_cloud_points(0)
	alias_pc.push_point(1.0, 0.0, 0.0, 11.0)!
	alias_pc.push_point(2.0, 0.0, 0.0, 12.0)!
	alias_pc.push_point(0.0, 0.0, 0.0, 10.0)!
	assert voxel_downsample_into(alias_pc, mut alias_pc, VoxelDownsampleConfig{
		resolution:       1.0
		max_voxels:       8
		max_memory_bytes: alias_req
	})! == 3
	for i in 0 .. 3 {
		assert alias_pc.point_at(i)!.x() == f64(i)
		assert alias_pc.intensity_at(i)! == f32(10 + i)
	}
}

fn voxel_reader_worker(src &PointCloud, expected_len int, expected_x0 f64, expected_i0 f32, cfg VoxelDownsampleConfig, iters int) {
	for _ in 0 .. iters {
		mut out := &PointCloud{}
		unsafe {
			*out = voxel_downsample(src, cfg) or {
				errors.destroy_error(err)
				free(out)
				assert false, 'concurrent voxel_downsample failed'
				return
			}
		}
		assert out.len() == expected_len
		p0 := out.point_at(0) or {
			errors.destroy_error(err)
			out.destroy()
			unsafe { free(out) }
			assert false
			return
		}
		i0 := out.intensity_at(0) or {
			errors.destroy_error(err)
			out.destroy()
			unsafe { free(out) }
			assert false
			return
		}
		assert p0.x() == expected_x0
		assert i0 == expected_i0
		out.destroy()
		unsafe { free(out) }
	}
}

fn test_voxel_downsample_concurrent_tsan() ! {
	t0 := make_voxel_t0()!
	f_map := robotics.new_frame_id('map')!
	mut pc := &PointCloud{}
	unsafe {
		*pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       400
			max_memory_bytes: 32768
			max_age:          time.second
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		pc.destroy()
		unsafe { free(pc) }
	}
	for i := 0; i < 400; i++ {
		x := -2.0 + 0.01 * f64(i)
		y := -1.0 + 0.02 * f64(i % 100)
		z := -0.5 + 0.05 * f64(i % 20)
		pc.push_point(x, y, z, f32(i % 50))!
	}
	req := required_voxel_memory_bytes(pc.len(), 400, true)!
	vcfg := VoxelDownsampleConfig{
		resolution:       0.25
		max_voxels:       400
		max_memory_bytes: req
	}
	mut ref_out := &PointCloud{}
	unsafe {
		*ref_out = voxel_downsample(pc, vcfg)!
	}
	expected_len := ref_out.len()
	expected_x0 := ref_out.point_at(0)!.x()
	expected_i0 := ref_out.intensity_at(0)!
	ref_out.destroy()
	unsafe { free(ref_out) }

	t1 := spawn voxel_reader_worker(pc, expected_len, expected_x0, expected_i0, vcfg,
		16)
	t2 := spawn voxel_reader_worker(pc, expected_len, expected_x0, expected_i0, vcfg,
		16)
	t3 := spawn voxel_reader_worker(pc, expected_len, expected_x0, expected_i0, vcfg,
		16)
	t4 := spawn voxel_reader_worker(pc, expected_len, expected_x0, expected_i0, vcfg,
		16)
	t1.wait()
	t2.wait()
	t3.wait()
	t4.wait()
}

fn test_voxel_downsample_review_hardening() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.advance(100 * time.millisecond)!
	t1 := provenance.from_instant(mc.monotonic_now()!)!
	f_map := robotics.new_frame_id('map')!

	// 1. N1: Extreme span (> 1e290) power-of-two scaled Neumaier stays finite and accurate.
	mut ext_pc := &PointCloud{}
	unsafe {
		*ext_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       64
			max_memory_bytes: 4096
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		ext_pc.destroy()
		unsafe { free(ext_pc) }
	}
	ext_pc.push_point(0.0, 0.0, 0.0, 0.0)!
	for _ in 0 .. 50 {
		ext_pc.push_point(1.7e308, 1.7e308, 1.7e308, 0.0)!
	}
	ext_req := required_voxel_memory_bytes(ext_pc.len(), 8, false)!
	mut ext_out := &PointCloud{}
	unsafe {
		*ext_out = voxel_downsample(ext_pc, VoxelDownsampleConfig{
			resolution:       1.7976931348623155e308
			max_voxels:       8
			max_memory_bytes: ext_req
		})!
	}
	defer {
		ext_out.destroy()
		unsafe { free(ext_out) }
	}
	assert ext_out.len() == 1
	ep := ext_out.point_at(0)!
	assert math.is_finite(ep.x()) && math.is_finite(ep.y()) && math.is_finite(ep.z())
	expected_ext := (50.0 / 51.0) * 1.7e308
	assert math.abs(ep.x() - expected_ext) / expected_ext < 1e-12

	// 2. N2: Mixed-sign intensity cancellation [-2^100, 1.0, +2^100] preserves exact 1/3 residual across all 6 permutations.
	big_i := f32(math.pow(2.0, 100.0))
	perms := [
		[-big_i, f32(1.0), big_i],
		[-big_i, big_i, f32(1.0)],
		[f32(1.0), -big_i, big_i],
		[f32(1.0), big_i, -big_i],
		[big_i, -big_i, f32(1.0)],
		[big_i, f32(1.0), -big_i],
	]
	defer {
		for p in perms {
			unsafe { p.free() }
		}
		unsafe { perms.free() }
	}
	expected_i_bits := math.f32_bits(f32(1.0 / 3.0))
	for p in perms {
		mut cp := &PointCloud{}
		unsafe {
			*cp = new_point_cloud(PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       4
				max_memory_bytes: 512
				max_age:          time.second
				with_intensities: true
			}, t0, quality.valid())!
		}
		cp.push_point(0.1, 0.1, 0.1, p[0])!
		cp.push_point(0.1, 0.1, 0.1, p[1])!
		cp.push_point(0.1, 0.1, 0.1, p[2])!
		mut co := &PointCloud{}
		unsafe {
			*co = voxel_downsample(cp, VoxelDownsampleConfig{
				resolution:       1.0
				max_voxels:       4
				max_memory_bytes: required_voxel_memory_bytes(3, 4, true)!
			})!
		}
		assert co.len() == 1
		assert math.f32_bits(co.intensity_at(0)!) == expected_i_bits
		co.destroy()
		cp.destroy()
		unsafe {
			free(co)
			free(cp)
		}
	}

	// 3. T3: Signed zero (-0.0) canonicalizes to exact +0.0 across count == 1, 2, and 3 paths.
	neg_zero_f64 := -0.0
	neg_zero_f32 := f32(-0.0)
	mut sz_pc := &PointCloud{}
	unsafe {
		*sz_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       8
			max_memory_bytes: 1024
			max_age:          time.second
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		sz_pc.destroy()
		unsafe { free(sz_pc) }
	}
	// Voxel (0,0,0): count == 1
	sz_pc.push_point(neg_zero_f64, neg_zero_f64, neg_zero_f64, neg_zero_f32)!
	// Voxel (1,0,0): count == 2
	sz_pc.push_point(1.0, neg_zero_f64, neg_zero_f64, neg_zero_f32)!
	sz_pc.push_point(1.0, neg_zero_f64, neg_zero_f64, neg_zero_f32)!
	// Voxel (2,0,0): count == 3
	sz_pc.push_point(2.0, neg_zero_f64, neg_zero_f64, neg_zero_f32)!
	sz_pc.push_point(2.0, neg_zero_f64, neg_zero_f64, neg_zero_f32)!
	sz_pc.push_point(2.0, neg_zero_f64, neg_zero_f64, neg_zero_f32)!
	mut sz_out := &PointCloud{}
	unsafe {
		*sz_out = voxel_downsample(sz_pc, VoxelDownsampleConfig{
			resolution:       1.0
			max_voxels:       8
			max_memory_bytes: required_voxel_memory_bytes(6, 8, true)!
		})!
	}
	defer {
		sz_out.destroy()
		unsafe { free(sz_out) }
	}
	assert sz_out.len() == 3
	assert math.f64_bits(sz_out.point_at(0)!.x()) == u64(0)
	for k := 0; k < 3; k++ {
		pk := sz_out.point_at(k)!
		assert math.f64_bits(pk.y()) == u64(0)
		assert math.f64_bits(pk.z()) == u64(0)
		assert math.f32_bits(sz_out.intensity_at(k)!) == u32(0)
	}

	// 4. L1: Direct verification of heapsort fallback (depth_in == 0) for both voxels and cell points.
	mut hv := []VoxelBucket{len: 25, cap: 25}
	mut hv_ref := []VoxelBucket{len: 25, cap: 25}
	mut hp := []CellPoint{len: 25, cap: 25}
	mut hp_ref := []CellPoint{len: 25, cap: 25}
	unsafe {
		hv.flags.set(.noslices)
		hv_ref.flags.set(.noslices)
		hp.flags.set(.noslices)
		hp_ref.flags.set(.noslices)
	}
	defer {
		unsafe {
			hv.free()
			hv_ref.free()
			hp.free()
			hp_ref.free()
		}
	}
	for i := 0; i < 25; i++ {
		vb := VoxelBucket{
			vx:    i64((24 - i) % 7 - 3)
			vy:    i64((i * 5) % 9 - 4)
			vz:    i64((i * 3) % 5 - 2)
			head:  u32(i)
			count: u32(1)
		}
		hv[i] = vb
		hv_ref[i] = vb
		cp_v := CellPoint{
			x:         f64((24 - i) % 5) * 0.1
			y:         f64((i * 7) % 6) * 0.1
			z:         f64((i * 3) % 4) * 0.1
			intensity: f32((24 - i) % 8)
		}
		hp[i] = cp_v
		hp_ref[i] = cp_v
	}
	introsort_voxels(mut hv, 0, 24, 0)
	insertion_sort_voxels(mut hv_ref, 0, 24)
	introsort_points(mut hp, 0, 24, 0, true)
	insertion_sort_points(mut hp_ref, 0, 24, true)
	for i := 0; i < 25; i++ {
		assert hv[i].vx == hv_ref[i].vx && hv[i].vy == hv_ref[i].vy && hv[i].vz == hv_ref[i].vz
		assert hp[i].x == hp_ref[i].x && hp[i].y == hp_ref[i].y && hp[i].z == hp_ref[i].z
			&& hp[i].intensity == hp_ref[i].intensity
	}

	// 5. L2: Non-power-of-two sizes (65, 100, 129) growth-time and Pass-2 budget rejections + exact req pass.
	sweep_sizes := [65, 100, 129]
	defer {
		unsafe { sweep_sizes.free() }
	}
	for sz in sweep_sizes {
		mut spc := &PointCloud{}
		unsafe {
			*spc = new_point_cloud(PointCloudConfig{
				frame:            f_map
				unit:             units.unit_meter()
				max_points:       sz
				max_memory_bytes: u64(sz) * 32 + 256
				max_age:          time.second
				with_intensities: false
			}, t0, quality.valid())!
		}
		for i := 0; i < sz; i++ {
			spc.push_point(f64(i) * 1.0 + 0.1, 0.0, 0.0, 0.0)!
		}
		req_sz := required_voxel_memory_bytes(sz, sz, false)!
		mut ok_out := &PointCloud{}
		unsafe {
			*ok_out = voxel_downsample(spc, VoxelDownsampleConfig{
				resolution:       0.5
				max_voxels:       sz
				max_memory_bytes: req_sz
			})!
		}
		assert ok_out.len() == sz
		ok_out.destroy()
		unsafe { free(ok_out) }

		// Budget large enough for initial Pass-1 allocation (64 buckets + 128 ht slots + next_pt),
		// but too small to finish bucket/ht growth -> hits grow_buckets / grow_ht rollback cleanly.
		init_only_budget := u64(sz) * 4 + u64(64) * 32 + u64(128) * 4 + 16
		if mut fail_grow := voxel_downsample(spc, VoxelDownsampleConfig{
			resolution:       0.5
			max_voxels:       sz
			max_memory_bytes: init_only_budget
		})
		{
			fail_grow.destroy()
			spc.destroy()
			unsafe { free(spc) }
			assert false, 'growth-time budget exceeded must fail'
		} else {
			assert errors.code_of(err) == err_memory_limit_exceeded
			errors.destroy_error(err)
		}
		spc.destroy()
		unsafe { free(spc) }
	}

	// Pass-2 budget rejection on all-points-in-one-voxel cloud (hits Pass-2 CellPoint + out check after Pass-1 succeeds).
	mut p2_pc := &PointCloud{}
	unsafe {
		*p2_pc = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       20
			max_memory_bytes: 1024
			max_age:          time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	defer {
		p2_pc.destroy()
		unsafe { free(p2_pc) }
	}
	for i := 0; i < 20; i++ {
		p2_pc.push_point(0.01 * f64(i), 0.02 * f64(i), 0.0, 0.0)!
	}
	// Pass-1 uses next_pt(80) + voxels(1*32=32) + ht(4*4=16) = 128 B; Pass-2 needs 80 + 32 + 20*32(640) + 24 = 776 B.
	if mut p2_fail := voxel_downsample(p2_pc, VoxelDownsampleConfig{
		resolution:       1.0
		max_voxels:       1
		max_memory_bytes: 200
	})
	{
		p2_fail.destroy()
		assert false, 'Pass-2 memory limit must fail'
	} else {
		assert errors.code_of(err) == err_memory_limit_exceeded
		errors.destroy_error(err)
	}

	// 6. M3 / T4: voxel_downsample_into unit mismatch, differing src/dst metadata, full-field atomicity,
	// Pass-2 failure preserving dst, self-alias failure preserving pc, and empty _into with 1-byte budget.
	q_src := quality.uncertain(.uncalibrated)!
	mut src_m := &PointCloud{}
	unsafe {
		*src_m = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       20
			max_memory_bytes: 1024
			max_age:          5 * time.second
			with_intensities: true
		}, t1, q_src)!
	}
	defer {
		src_m.destroy()
		unsafe { free(src_m) }
	}
	for i := 0; i < 6; i++ {
		src_m.push_point(0.05 * f64(i), 0.05 * f64(i), 0.0, f32(i + 1))!
	}

	mut dst_mm := &PointCloud{}
	unsafe {
		*dst_mm = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_millimeter()
			max_points:       8
			max_memory_bytes: 1024
			max_age:          100 * time.millisecond
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		dst_mm.destroy()
		unsafe { free(dst_mm) }
	}
	dst_mm.push_point(3.0, 4.0, 5.0, f32(8.5))!
	if _ := voxel_downsample_into(src_m, mut dst_mm, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       8
		max_memory_bytes: 8192
	})
	{
		assert false, 'unit mismatch must fail'
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}
	assert dst_mm.len() == 1 && dst_mm.point_at(0)!.x() == 3.0 && dst_mm.point_at(0)!.y() == 4.0
		&& dst_mm.point_at(0)!.z() == 5.0 && dst_mm.intensity_at(0)! == f32(8.5)
		&& dst_mm.observed_at().monotonic_ns() == t0.monotonic_ns()
		&& dst_mm.quality().severity() == quality.valid().severity()
		&& dst_mm.max_age() == 100 * time.millisecond

	mut dst_ok := &PointCloud{}
	unsafe {
		*dst_ok = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       8
			max_memory_bytes: 1024
			max_age:          100 * time.millisecond
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		dst_ok.destroy()
		unsafe { free(dst_ok) }
	}
	dst_ok.push_point(11.0, 12.0, 13.0, f32(14.5))!
	orig_cap := dst_ok.cap()
	orig_mem := dst_ok.memory_bytes()
	// Pass-2 budget failure on _into leaves every dst field untouched.
	if _ := voxel_downsample_into(src_m, mut dst_ok, VoxelDownsampleConfig{
		resolution:       1.0
		max_voxels:       1
		max_memory_bytes: 100
	})
	{
		assert false, 'Pass-2 budget rejection on _into must fail'
	} else {
		assert errors.code_of(err) == err_memory_limit_exceeded
		errors.destroy_error(err)
	}
	assert dst_ok.len() == 1 && dst_ok.point_at(0)!.x() == 11.0 && dst_ok.point_at(0)!.y() == 12.0
		&& dst_ok.point_at(0)!.z() == 13.0 && dst_ok.intensity_at(0)! == f32(14.5)
		&& dst_ok.observed_at().monotonic_ns() == t0.monotonic_ns()
		&& dst_ok.quality().severity() == quality.valid().severity()
		&& dst_ok.max_age() == 100 * time.millisecond && dst_ok.cap() == orig_cap
		&& dst_ok.memory_bytes() == orig_mem

	// Successful _into updates obs_at and quality from src while preserving dst's stricter max_age policy.
	n_w := voxel_downsample_into(src_m, mut dst_ok, VoxelDownsampleConfig{
		resolution:       1.0
		max_voxels:       8
		max_memory_bytes: required_voxel_memory_bytes(src_m.len(), 8, true)!
	})!
	assert n_w == 1 && dst_ok.len() == 1
	assert dst_ok.observed_at().monotonic_ns() == t1.monotonic_ns()
	assert dst_ok.quality().severity() == q_src.severity()
	assert dst_ok.max_age() == 100 * time.millisecond

	// Self-aliasing failure leaves cloud untouched.
	src_m.push_point(5.0, 0.0, 0.0, f32(9.0))!
	if _ := voxel_downsample_into(src_m, mut src_m, VoxelDownsampleConfig{
		resolution:       1.0
		max_voxels:       1
		max_memory_bytes: 8192
	})
	{
		assert false, 'self-alias max_voxels exceeded must fail'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
	assert src_m.len() == 7 && src_m.point_at(6)!.x() == 5.0 && src_m.intensity_at(6)! == f32(9.0)

	// Empty src into populated dst succeeds with 1-byte incremental budget, clears dst, preserves dst.max_age().
	mut empty_src := &PointCloud{}
	unsafe {
		*empty_src = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       2
			max_memory_bytes: 256
			max_age:          9 * time.second
			with_intensities: true
		}, t0, quality.valid())!
	}
	defer {
		empty_src.destroy()
		unsafe { free(empty_src) }
	}
	empty_w := voxel_downsample_into(empty_src, mut dst_ok, VoxelDownsampleConfig{
		resolution:       0.5
		max_voxels:       4
		max_memory_bytes: 1
	})!
	assert empty_w == 0 && dst_ok.len() == 0
	assert dst_ok.observed_at().monotonic_ns() == t0.monotonic_ns()
	assert dst_ok.quality().severity() == quality.valid().severity()
	assert dst_ok.max_age() == 100 * time.millisecond
}

fn assert_map_ref_not_fresh(r &MapRef, now provenance.SampleTime) ! {
	fresh := r.is_fresh_at(now)!
	assert !fresh
}

fn assert_occ_view_not_fresh(v &OccupancyView, now provenance.SampleTime) ! {
	fresh := v.is_fresh_at(now)!
	assert !fresh
}

fn assert_point_cloud_not_fresh(pc &PointCloud, now provenance.SampleTime) ! {
	fresh := pc.is_fresh_at(now)!
	assert !fresh
}

fn test_hardening_subnormal_underflow_cell_overflow_and_staleness_overflow() ! {
	f_map := robotics.new_frame_id('map')!
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!
	gbytes := required_grid_bytes(4, 4)!

	// M1: Strictly negative coordinates below origin whose (w - origin) / resolution underflows
	//     to -0.0 must be rejected as out-of-bounds (never mapped to cell 0).
	mut omap := &OccupancyMap{}
	defer {
		omap.destroy()
		unsafe { free(omap) }
	}
	unsafe {
		*omap = new_occupancy_map(OccupancyGridConfig{
			map_id:             'g-underflow'
			frame:              f_map
			unit:               units.unit_meter()
			width:              4
			height:             4
			resolution:         1e200
			origin_x:           0.0
			origin_y:           0.0
			max_memory_bytes:   gbytes
			max_age:            1 * time.second
			occupied_threshold: 0.7
			free_threshold:     0.3
		}, t0)!
	}
	mut v0 := &OccupancyView{}
	defer {
		v0.destroy()
		unsafe { free(v0) }
	}
	unsafe {
		*v0 = omap.snapshot(t0)!
	}
	if _, _ := v0.world_to_cell(-1e-200, 0.0) {
		assert false, 'subnormal negative x below origin_x must fail out_of_bounds'
	} else {
		assert errors.code_of(err) == err_out_of_bounds
		errors.destroy_error(err)
	}
	if _, _ := v0.world_to_cell(0.0, -1e-200) {
		assert false, 'subnormal negative y below origin_y must fail out_of_bounds'
	} else {
		assert errors.code_of(err) == err_out_of_bounds
		errors.destroy_error(err)
	}
	mut pc_neg := &PointCloud{}
	defer {
		pc_neg.destroy()
		unsafe { free(pc_neg) }
	}
	unsafe {
		*pc_neg = new_point_cloud(PointCloudConfig{
			frame:            f_map
			unit:             units.unit_meter()
			max_points:       4
			max_memory_bytes: 512
			max_age:          1 * time.second
			with_intensities: false
		}, t0, quality.valid())!
	}
	pc_neg.push_point(-1e-200, 0.0, 0.0, 0.0)!
	pc_neg.push_point(0.0, -1e-200, 0.0, 0.0)!
	updated := omap.integrate_point_cloud(pc_neg, t0)!
	assert updated == 0
	mut v1 := &OccupancyView{}
	defer {
		v1.destroy()
		unsafe { free(v1) }
	}
	unsafe {
		*v1 = omap.snapshot(t0)!
	}
	assert v1.cell_at(0, 0)! == .unknown

	// M2: cell_to_world overflowing f64 must fail closed with err_out_of_bounds (never return +Inf).
	g2 := required_grid_bytes(2, 2)!
	mut omap_big := &OccupancyMap{}
	defer {
		omap_big.destroy()
		unsafe { free(omap_big) }
	}
	unsafe {
		*omap_big = new_occupancy_map(OccupancyGridConfig{
			map_id:             'g-big'
			frame:              f_map
			unit:               units.unit_meter()
			width:              2
			height:             2
			resolution:         1e308
			origin_x:           1e308
			origin_y:           0.0
			max_memory_bytes:   g2
			max_age:            1 * time.second
			occupied_threshold: 0.7
			free_threshold:     0.3
		}, t0)!
	}
	mut v_big := &OccupancyView{}
	defer {
		v_big.destroy()
		unsafe { free(v_big) }
	}
	unsafe {
		*v_big = omap_big.snapshot(t0)!
	}
	if _, _ := v_big.cell_to_world(1, 0) {
		assert false, 'overflowing cell_to_world must fail closed'
	} else {
		assert errors.code_of(err) == err_out_of_bounds
		errors.destroy_error(err)
	}

	// M3: Extreme staleness (> max_i64 ns, provenance.err_overflow) must report stale (false / err_stale_map),
	//     never err_invalid_input ('in the future relative to now').
	mut mref := &MapRef{}
	defer {
		mref.destroy()
		unsafe { free(mref) }
	}
	unsafe {
		*mref = omap.map_ref()!
	}
	assert_map_ref_not_fresh(mref, t_far)!
	assert_occ_view_not_fresh(v0, t_far)!
	assert_point_cloud_not_fresh(pc_neg, t_far)!
	if mut v_stale := omap.snapshot(t_far) {
		v_stale.destroy()
		assert false, 'snapshot with > max_i64 staleness must fail stale'
	} else {
		assert errors.code_of(err) == err_stale_map
		errors.destroy_error(err)
	}
}
