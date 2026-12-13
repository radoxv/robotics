module main

import base.errors
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import robotics
import robotics.frames
import time

fn run() ! {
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

	tr0 := spatial.new_transform(map_f, base_f, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr1 := spatial.new_transform(map_f, base_f, geometry.new_point3(2.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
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

	mount := spatial.new_transform(base_f, lidar_f, geometry.new_point3(0.0, 0.0, 0.5,
		units.unit_meter())!, spatial.quaternion_identity())!
	tree.register_static(base_f, lidar_f, mount, t0, quality.valid())!

	res := tree.lookup(map_f, lidar_f, t_mid)!
	assert res.interpolated
	assert res.transform.translation().x() == 1.0
	assert res.transform.translation().z() == 0.5
}

fn main() {
	run() or {
		errors.destroy_error(err)
		exit(1)
	}
}
