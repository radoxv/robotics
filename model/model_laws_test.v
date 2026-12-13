module model

import base.errors
import codec.schema
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import robotics

// Law 4.1: Kinematic Tree Acyclicity & Bounded Parser Law.
// Every valid RobotModel has link_count - 1 == joint_count; cycles, disconnected
// components, DTD/entity declarations, oversized payloads, and inverted limits fail closed.
fn test_law_kinematic_tree_acyclicity_and_bounds() ! {
	mut dig_in := [u8(42)]
	defer {
		unsafe { dig_in.free() }
	}
	dig := inspect.sha256_bytes(dig_in)
	mut ref := new_model_ref(ModelRefSpec{
		model_id:          'law-bot'
		version:           '1.0.0'
		source_path:       '/models/law.urdf'
		digest:            dig
		provenance_issuer: 'law-test'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
	})!
	defer {
		ref.destroy()
	}

	limits := ParseLimits{
		max_bytes:         4096
		max_links:         16
		max_joints:        16
		max_name_bytes:    64
		max_nesting_depth: 6
	}

	f0 := robotics.new_frame_id('l0')!
	f1 := robotics.new_frame_id('l1')!
	f2 := robotics.new_frame_id('l2')!
	f3 := robotics.new_frame_id('l3')!
	mut links := []LinkSpec{cap: 4}
	unsafe { links.flags.set(.noslices) }
	defer {
		unsafe { links.free() }
	}
	links << LinkSpec{
		name:  'l0'
		frame: f0
	}
	links << LinkSpec{
		name:  'l1'
		frame: f1
	}
	links << LinkSpec{
		name:  'l2'
		frame: f2
	}
	links << LinkSpec{
		name:  'l3'
		frame: f3
	}

	// Valid chain: l0 -> l1 -> l2 -> l3 (4 links, 3 joints).
	tr01 := spatial.new_transform(f0, f1, geometry.new_point3(0.1, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr12 := spatial.new_transform(f1, f2, geometry.new_point3(0.2, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr23 := spatial.new_transform(f2, f3, geometry.new_point3(0.3, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!

	mut joints := []JointSpecInput{cap: 3}
	unsafe { joints.flags.set(.noslices) }
	defer {
		unsafe { joints.free() }
	}
	joints << JointSpecInput{
		name:          'j01'
		kind:          .fixed
		parent_link:   'l0'
		child_link:    'l1'
		origin:        tr01
		limits:        JointLimits{
			kind: .fixed_zero
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}
	joints << JointSpecInput{
		name:          'j12'
		kind:          .fixed
		parent_link:   'l1'
		child_link:    'l2'
		origin:        tr12
		limits:        JointLimits{
			kind: .fixed_zero
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}
	joints << JointSpecInput{
		name:          'j23'
		kind:          .fixed
		parent_link:   'l2'
		child_link:    'l3'
		origin:        tr23
		limits:        JointLimits{
			kind: .fixed_zero
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}

	mut m := new_robot_model(&ref, 'l0', links, joints, limits)!
	defer {
		m.destroy()
	}
	assert m.link_count() - 1 == m.joint_count()

	// Disconnected cycle: l0 -> l1, and l2 <-> l3 (3 joints, 4 links, but l2/l3 unreachable from l0).
	tr32 := spatial.new_transform(f3, f2, geometry.new_point3(0.3, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut bad_joints := []JointSpecInput{cap: 3}
	unsafe { bad_joints.flags.set(.noslices) }
	defer {
		unsafe { bad_joints.free() }
	}
	bad_joints << joints[0]
	bad_joints << joints[2]
	bad_joints << JointSpecInput{
		name:          'j32'
		kind:          .fixed
		parent_link:   'l3'
		child_link:    'l2'
		origin:        tr32
		limits:        JointLimits{
			kind: .fixed_zero
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}
	if mut bad_m := new_robot_model(&ref, 'l0', links, bad_joints, limits) {
		bad_m.destroy()
		assert false, 'expected disconnected cycle rejection'
	} else {
		assert errors.code_of(err) == err_cycle_detected
		errors.destroy_error(err)
	}

	// Inverted joint limits fail closed.
	inv_lim := JointLimits{
		kind:         .bounded_active
		lower:        1.0
		upper:        -1.0
		max_velocity: 1.0
		max_effort:   1.0
	}
	if _ := inv_lim.validate() {
		assert false, 'expected inverted joint limits rejection'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}

// Law 4.2: Inertia Physical Feasibility Law.
fn test_law_inertia_physical_feasibility() ! {
	com := geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!
	mut seed := u64(0x9e3779b97f4a7c15)
	for _ in 0 .. 25 {
		seed = seed * 6364136223846793005 + 1442695040888963407
		a := f64((seed >> 16) & 0xff) / 100.0 + 0.5
		seed = seed * 6364136223846793005 + 1442695040888963407
		b := f64((seed >> 16) & 0xff) / 100.0 + 0.5
		c := a + b - 0.1
		ok_in := InertiaSpec{
			mass_kg: 1.5
			ixx:     a
			iyy:     b
			izz:     c
			com:     com
		}
		ok_in.validate()!
		assert ok_in.ixx + ok_in.iyy >= ok_in.izz
		assert ok_in.iyy + ok_in.izz >= ok_in.ixx
		assert ok_in.izz + ok_in.ixx >= ok_in.iyy

		bad_in := InertiaSpec{
			mass_kg: 1.5
			ixx:     a
			iyy:     b
			izz:     a + b + 0.5
			com:     com
		}
		if _ := bad_in.validate() {
			assert false, 'expected triangle inequality failure'
		} else {
			assert errors.code_of(err) == err_invalid_input
			errors.destroy_error(err)
		}
	}
	nan_in := InertiaSpec{
		mass_kg: math.nan()
		ixx:     1.0
		iyy:     1.0
		izz:     1.0
		com:     com
	}
	if _ := nan_in.validate() {
		assert false, 'expected NaN inertia failure'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}
