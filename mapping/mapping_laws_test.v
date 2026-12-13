module mapping

import base.clock
import geometry
import geometry.spatial
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import time

struct Lcg {
mut:
	s u64
}

fn (mut l Lcg) next() u64 {
	l.s = l.s * 6364136223846793005 + 1442695040888963407
	return l.s
}

fn (mut l Lcg) unit() f64 {
	v := l.next() >> 11
	return f64(v) / f64(u64(1) << 53)
}

fn make_t0() !provenance.SampleTime {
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

fn test_law_cell_conservation_and_point_cloud_round_trip() ! {
	t0 := make_t0()!
	f_map := robotics.new_frame_id('map')!
	f_sensor := robotics.new_frame_id('sensor')!

	w := 8
	h := 6
	req := required_grid_bytes(w, h)!
	cfg := OccupancyGridConfig{
		map_id:             'law-grid'
		frame:              f_map
		unit:               units.unit_meter()
		width:              w
		height:             h
		resolution:         0.25
		origin_x:           0.0
		origin_y:           0.0
		max_memory_bytes:   req
		max_age:            time.second
		occupied_threshold: 0.65
		free_threshold:     0.35
	}
	mut om := &OccupancyMap{}
	unsafe {
		*om = new_occupancy_map(cfg, t0)!
	}
	defer {
		om.destroy()
		unsafe { free(om) }
	}

	mut lcg := Lcg{
		s: u64(0x5eed2207)
	}
	for step := 0; step < 30; step++ {
		gx := int(lcg.next() % u64(w))
		gy := int(lcg.next() % u64(h))
		delta := f32(-3.0 + 6.0 * lcg.unit())
		om.update_cell_log_odds(gx, gy, delta, t0)!
		mut snap := &OccupancyView{}
		unsafe {
			*snap = om.snapshot(t0)!
		}
		c := snap.counts()
		assert c.unknown + c.free + c.occupied == w * h
		snap.destroy()
		unsafe { free(snap) }
	}

	// PointCloud rigid transform round-trip law: T^-1(T(p)) == p.
	pc_cfg_s := PointCloudConfig{
		frame:            f_sensor
		unit:             units.unit_meter()
		max_points:       16
		max_memory_bytes: 1024
		max_age:          time.second
		with_intensities: false
	}
	pc_cfg_m := PointCloudConfig{
		frame:            f_map
		unit:             units.unit_meter()
		max_points:       16
		max_memory_bytes: 1024
		max_age:          time.second
		with_intensities: false
	}
	mut pc_s := &PointCloud{}
	mut pc_m := &PointCloud{}
	mut pc_rt := &PointCloud{}
	unsafe {
		*pc_s = new_point_cloud(pc_cfg_s, t0, quality.valid())!
		*pc_m = new_point_cloud(pc_cfg_m, t0, quality.valid())!
		*pc_rt = new_point_cloud(pc_cfg_s, t0, quality.valid())!
	}
	defer {
		pc_s.destroy()
		pc_m.destroy()
		pc_rt.destroy()
		unsafe {
			free(pc_s)
			free(pc_m)
			free(pc_rt)
		}
	}
	for i := 0; i < 10; i++ {
		pc_s.push_point(-5.0 + 10.0 * lcg.unit(), -5.0 + 10.0 * lcg.unit(), -5.0 +
			10.0 * lcg.unit(), 0.0)!
	}

	q := spatial.quaternion_from_euler(0.3, -0.4, 1.1, .zyx_intrinsic)!
	tr := spatial.new_transform(f_map, f_sensor, geometry.new_point3(1.5, -2.25, 0.75,
		units.unit_meter())!, q)!
	tr_inv := tr.inverse()!
	pc_s.transform_into(tr, mut pc_m)!
	pc_m.transform_into(tr_inv, mut pc_rt)!

	assert pc_rt.len() == pc_s.len()
	for i := 0; i < pc_s.len(); i++ {
		p0 := pc_s.point_at(i)!
		p1 := pc_rt.point_at(i)!
		assert math.abs(p0.x() - p1.x()) < 1e-10
		assert math.abs(p0.y() - p1.y()) < 1e-10
		assert math.abs(p0.z() - p1.z()) < 1e-10
	}
}
