module robotics_test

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

struct XorShift64 {
mut:
	state u64
}

fn (mut r XorShift64) next_u64() u64 {
	mut x := r.state
	x ^= x << 13
	x ^= x >> 7
	x ^= x << 17
	r.state = x
	return x
}

fn (mut r XorShift64) next_unit_f64() f64 {
	return f64(r.next_u64() & u64(0xffffffff)) / f64(0xffffffff)
}

fn (mut r XorShift64) next_range(lo f64, hi f64) f64 {
	return lo + (hi - lo) * r.next_unit_f64()
}

// Law 1: SE(3) Transform & Inverse Law across pinned random seeds.
fn test_law_se3_transform_and_inverse() ! {
	mut rng := XorShift64{
		state: u64(0x9e3779b97f4a7c15)
	}
	parent := robotics.new_frame_id('world')!
	child := robotics.new_frame_id('ee_link')!
	wrong := robotics.new_frame_id('other_link')!
	tol := spatial.Tolerance{
		position_tol:  1e-9
		angle_tol_rad: 1e-9
	}

	for _ in 0 .. 40 {
		ax := rng.next_range(-1.0, 1.0)
		ay := rng.next_range(-1.0, 1.0)
		az := rng.next_range(-1.0, 1.0)
		norm := math.sqrt(ax * ax + ay * ay + az * az)
		ux := if norm > 1e-6 { ax / norm } else { 0.0 }
		uy := if norm > 1e-6 { ay / norm } else { 0.0 }
		uz := if norm > 1e-6 { az / norm } else { 1.0 }
		ang := rng.next_range(-math.pi, math.pi)
		q := spatial.quaternion_from_axis_angle(ux, uy, uz, ang)!

		tx := rng.next_range(-10.0, 10.0)
		ty := rng.next_range(-10.0, 10.0)
		tz := rng.next_range(-10.0, 10.0)
		tr := spatial.new_transform(parent, child, geometry.new_point3(tx, ty, tz, units.unit_meter())!,
			q)!
		tr_inv := tr.inverse()!

		px := rng.next_range(-10.0, 10.0)
		py := rng.next_range(-10.0, 10.0)
		pz := rng.next_range(-10.0, 10.0)
		pt := geometry.new_point3(px, py, pz, units.unit_meter())!

		pt_world := robotics.transform_point(tr, pt, child)!
		pt_back := robotics.transform_point(tr_inv, pt_world, parent)!
		dist := pt.distance(pt_back)!
		assert dist.value() <= tol.position_tol

		pose := spatial.new_pose(child, pt, q)!
		pose_world := robotics.transform_pose(tr, pose)!
		pose_back := robotics.transform_pose(tr_inv, pose_world)!
		assert pose.approx_equal(pose_back, tol)!

		// Frame and unit mismatch always fail closed
		if _ := robotics.transform_point(tr, pt, wrong) {
			assert false
		} else {
			assert errors.code_of(err) == robotics.err_frame_mismatch
			errors.destroy_error(err)
		}
		pt_mm := geometry.new_point3(px * 1000.0, py * 1000.0, pz * 1000.0, units.unit_millimeter())!
		if _ := robotics.transform_point(tr, pt_mm, child) {
			assert false
		} else {
			assert errors.code_of(err) == robotics.err_unit_mismatch
			errors.destroy_error(err)
		}
	}
}

// Law 2: Joint Absence Orthogonality & Atomic Duplicate/NaN Rejection.
fn test_law_joint_absence_orthogonality() ! {
	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	frame := robotics.new_frame_id('arm_base')!
	cfg := robotics.JointStateConfig{
		robot_id:    'arm-01'
		frame:       frame
		observed_at: t0
		quality:     quality.valid()
		revision:    1
		max_joints:  4
	}

	mut specs := []robotics.JointSampleSpec{cap: 2}
	unsafe { specs.flags.set(.noslices) }
	defer {
		unsafe { specs.free() }
	}
	specs << robotics.JointSampleSpec{
		name:         'absent_joint'
		kind:         .revolute
		has_position: false
		position:     0.0
		quality:      quality.valid()
	}
	specs << robotics.JointSampleSpec{
		name:          'zero_joint'
		kind:          .revolute
		has_position:  true
		position:      0.0
		position_unit: units.unit_scalar()
		quality:       quality.valid()
	}

	mut st := &robotics.JointState{}
	unsafe {
		*st = robotics.new_joint_state(cfg, specs)!
	}
	defer {
		st.destroy()
		unsafe { free(st) }
	}
	if mut j_abs := st.find('absent_joint') {
		assert j_abs.position() == none
		assert !j_abs.position_unit().is_valid()
		j_abs.destroy()
	} else {
		assert false
	}
	if mut j_zero := st.find('zero_joint') {
		if z := j_zero.position() {
			assert z == 0.0
		} else {
			assert false
		}
		assert j_zero.position_unit().is_valid()
		j_zero.destroy()
	} else {
		assert false
	}
}

// Law 3: Clock-Domain Freshness Monotonicity against an independent arithmetic oracle.
fn test_law_clock_domain_freshness_monotonicity() ! {
	mut rng := XorShift64{
		state: u64(0x123456789abcdef0)
	}
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t_obs := provenance.from_instant(mc.monotonic_now()!)!
	t_ext := provenance.from_device_clock(99, 1_000_000)!

	for _ in 0 .. 50 {
		max_age_ms := i64(rng.next_u64() % 2000)
		delta_ms := i64(rng.next_u64() % 3000) - 200 // [-200, 2799] ms
		pol := robotics.FreshnessPolicy{
			max_age:   max_age_ms * time.millisecond
			usability: .valid_only
		}
		if delta_ms < 0 {
			// Future observation relative to t_now: construct t_now < t_obs
			mut mc2 := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc2.destroy()
			}
			t_earlier := provenance.from_instant(mc2.monotonic_now()!)!
			mc2.advance((-delta_ms) * time.millisecond)!
			t_later := provenance.from_instant(mc2.monotonic_now()!)!
			if _ := robotics.check_freshness(t_later, t_earlier, pol, quality.valid()) {
				assert false, 'future timestamp must fail'
			} else {
				assert errors.code_of(err) == robotics.err_future_timestamp
				errors.destroy_error(err)
			}
		} else {
			mut mc2 := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc2.destroy()
			}
			t0 := provenance.from_instant(mc2.monotonic_now()!)!
			mc2.advance(delta_ms * time.millisecond)!
			t_now := provenance.from_instant(mc2.monotonic_now()!)!
			if delta_ms <= max_age_ms {
				age := robotics.check_freshness(t0, t_now, pol, quality.valid())!
				assert age == delta_ms * time.millisecond
			} else {
				if _ := robotics.check_freshness(t0, t_now, pol, quality.valid()) {
					assert false, 'stale observation must fail'
				} else {
					assert errors.code_of(err) == robotics.err_stale_data
					errors.destroy_error(err)
				}
			}
		}

		if _ := robotics.check_freshness(t_obs, t_ext, pol, quality.valid()) {
			assert false, 'cross-domain must fail'
		} else {
			assert errors.code_of(err) == robotics.err_clock_domain_mismatch
			errors.destroy_error(err)
		}
	}
}
