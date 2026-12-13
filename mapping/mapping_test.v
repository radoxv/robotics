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
