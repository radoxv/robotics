module model

import base.clock
import base.errors
import codec.schema
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import robotics.frames
import time

fn default_parse_limits() ParseLimits {
	return ParseLimits{
		max_bytes:         4096
		max_links:         16
		max_joints:        16
		max_name_bytes:    64
		max_nesting_depth: 8
	}
}

fn make_model_ref_for_bytes(raw []u8) !ModelRef {
	dig := inspect.sha256_bytes(raw)
	return new_model_ref(ModelRefSpec{
		model_id:          'arm-urdf'
		version:           '1.0.0'
		source_path:       '/models/arm.urdf'
		digest:            dig
		provenance_issuer: 'ci-builder'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
	})
}

fn test_honest_predicates_and_config_validation() ! {
	assert !issues_joint_commands()
	assert !executes_untrusted_model_scripts()

	zero_lim := ParseLimits{}
	if _ := zero_lim.validate() {
		assert false, 'expected zero ParseLimits to fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	zero_jl := JointLimits{}
	if _ := zero_jl.validate() {
		assert false, 'expected zero JointLimits to fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	bad_inertia := InertiaSpec{
		mass_kg: 1.0
		ixx:     1.0
		iyy:     1.0
		izz:     5.0
		com:     geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!
	}
	if _ := bad_inertia.validate() {
		assert false, 'expected inertia triangle inequality violation'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}

fn test_parse_urdf_subset_and_export_frames() ! {
	urdf := '<robot name="two_link">\n  <link name="base_link">\n    <inertial><mass value="2.0"/><inertia ixx="0.1" iyy="0.1" izz="0.1"/></inertial>\n  </link>\n  <link name="sensor_mount"/>\n  <joint name="mount_fixed" type="fixed">\n    <parent link="base_link"/>\n    <child link="sensor_mount"/>\n    <origin xyz="0.5 0.0 0.0" rpy="0.0 0.0 0.0"/>\n  </joint>\n</robot>'
	raw := urdf.bytes()
	defer {
		unsafe { raw.free() }
	}
	mut ref := make_model_ref_for_bytes(raw)!
	defer {
		ref.destroy()
	}
	ref.verify_bytes(raw)!

	mut m := parse_urdf_subset(raw, &ref, default_parse_limits())!
	defer {
		m.destroy()
	}
	assert m.is_valid()
	assert m.root_link() == 'base_link'
	assert m.link_count() == 2
	assert m.joint_count() == 1
	assert m.revision().value() == 1

	mut l0 := m.find_link('base_link') or { return error('missing base_link') }
	defer {
		l0.destroy()
	}
	assert l0.is_valid()
	assert l0.inertia() != none

	mut j0 := m.find_joint('mount_fixed') or { return error('missing mount_fixed') }
	defer {
		j0.destroy()
	}
	assert j0.kind() == .fixed

	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mut tree := frames.new_transform_tree(frames.TreeConfig{
		max_frames:           8
		max_history_per_edge: 4
		max_chain_depth:      4
		unit:                 units.unit_meter()
		lookup_policy:        .exact_only
		max_time_tolerance:   0
		max_age:              10 * time.second
	})!
	defer {
		tree.destroy()
	}
	reg_count := m.populate_static_frames(mut tree, t0)!
	assert reg_count == 1
	res := tree.lookup(robotics.new_frame_id('base_link')!, robotics.new_frame_id('sensor_mount')!,
		t0)!
	assert math.abs(res.transform.translation().x() - 0.5) < 1e-12

	m.destroy()
	m.destroy()
	assert !m.is_valid()
}

fn test_parser_rejections_dtd_digest_and_limits() ! {
	dtd_urdf := '<!DOCTYPE foo [<!ENTITY xxe "bar">]><robot name="r"><link name="a"/></robot>'
	dtd_raw := dtd_urdf.bytes()
	defer {
		unsafe { dtd_raw.free() }
	}
	mut dtd_ref := make_model_ref_for_bytes(dtd_raw)!
	defer {
		dtd_ref.destroy()
	}
	if mut m := parse_urdf_subset(dtd_raw, &dtd_ref, default_parse_limits()) {
		m.destroy()
		assert false, 'expected DTD rejection'
	} else {
		assert errors.code_of(err) == err_parse_failed
		errors.destroy_error(err)
	}

	valid_urdf := '<robot name="r"><link name="a"/></robot>'
	valid_raw := valid_urdf.bytes()
	defer {
		unsafe { valid_raw.free() }
	}
	mut wrong_ref := make_model_ref_for_bytes(dtd_raw)!
	defer {
		wrong_ref.destroy()
	}
	if mut m := parse_urdf_subset(valid_raw, &wrong_ref, default_parse_limits()) {
		m.destroy()
		assert false, 'expected digest mismatch'
	} else {
		assert errors.code_of(err) == err_digest_mismatch
		errors.destroy_error(err)
	}

	mut ok_ref := make_model_ref_for_bytes(valid_raw)!
	defer {
		ok_ref.destroy()
	}
	small_lim := ParseLimits{
		max_bytes:         16
		max_links:         8
		max_joints:        8
		max_name_bytes:    32
		max_nesting_depth: 8
	}
	if mut m := parse_urdf_subset(valid_raw, &ok_ref, small_lim) {
		m.destroy()
		assert false, 'expected oversized payload rejection'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
}

fn test_cycle_rejection_and_joint_state_limits() ! {
	f_a := robotics.new_frame_id('a')!
	f_b := robotics.new_frame_id('b')!
	mut dig_in := [u8(1)]
	defer {
		unsafe { dig_in.free() }
	}
	id_dig := inspect.sha256_bytes(dig_in)
	mut ref := new_model_ref(ModelRefSpec{
		model_id:          'cyc'
		version:           '1.0.0'
		source_path:       '/models/cyc.urdf'
		digest:            id_dig
		provenance_issuer: 'ci'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
	})!
	defer {
		ref.destroy()
	}
	mut links := []LinkSpec{cap: 2}
	unsafe { links.flags.set(.noslices) }
	defer {
		unsafe { links.free() }
	}
	links << LinkSpec{
		name:  'a'
		frame: f_a
	}
	links << LinkSpec{
		name:  'b'
		frame: f_b
	}

	tr_ab := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr_ba := spatial.new_transform(f_b, f_a, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	mut cyc_joints := []JointSpecInput{cap: 2}
	unsafe { cyc_joints.flags.set(.noslices) }
	defer {
		unsafe { cyc_joints.free() }
	}
	cyc_joints << JointSpecInput{
		name:          'j1'
		kind:          .fixed
		parent_link:   'a'
		child_link:    'b'
		origin:        tr_ab
		limits:        JointLimits{
			kind: .fixed_zero
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}
	cyc_joints << JointSpecInput{
		name:          'j2'
		kind:          .fixed
		parent_link:   'b'
		child_link:    'a'
		origin:        tr_ba
		limits:        JointLimits{
			kind: .fixed_zero
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}
	if mut m := new_robot_model(&ref, 'a', links, cyc_joints, default_parse_limits()) {
		m.destroy()
		assert false, 'expected cycle rejection'
	} else {
		assert errors.code_of(err) == err_cycle_detected
		errors.destroy_error(err)
	}

	mut rev_joints := []JointSpecInput{cap: 1}
	unsafe { rev_joints.flags.set(.noslices) }
	defer {
		unsafe { rev_joints.free() }
	}
	rev_joints << JointSpecInput{
		name:          'j_rev'
		kind:          .revolute
		parent_link:   'a'
		child_link:    'b'
		origin:        tr_ab
		axis_x:        0.0
		axis_y:        0.0
		axis_z:        1.0
		limits:        JointLimits{
			kind:         .bounded_active
			lower:        -1.5
			upper:        1.5
			max_velocity: 2.0
			max_effort:   10.0
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}
	mut m := new_robot_model(&ref, 'a', links, rev_joints, default_parse_limits())!
	defer {
		m.destroy()
	}

	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!

	mut bad_samples := []robotics.JointSampleSpec{cap: 1}
	unsafe { bad_samples.flags.set(.noslices) }
	defer {
		unsafe { bad_samples.free() }
	}
	bad_samples << robotics.JointSampleSpec{
		name:          'j_rev'
		kind:          .revolute
		has_position:  true
		position:      5.0
		position_unit: units.unit_scalar()
		quality:       quality.valid()
	}
	mut js_bad := robotics.new_joint_state(robotics.JointStateConfig{
		robot_id:    'bot'
		frame:       f_a
		observed_at: t0
		quality:     quality.valid()
		revision:    1
		max_joints:  4
	}, bad_samples)!
	defer {
		js_bad.destroy()
	}
	if _ := m.validate_joint_state(&js_bad) {
		assert false, 'expected out of limits error'
	} else {
		assert errors.code_of(err) == err_joint_out_of_limits
		errors.destroy_error(err)
	}
}

fn test_mismatched_joint_origin_frames_and_empty_urdf_limit_rejected() ! {
	f_a := robotics.new_frame_id('a')!
	f_b := robotics.new_frame_id('b')!
	f_other := robotics.new_frame_id('other')!
	mut links := []LinkSpec{cap: 2}
	unsafe { links.flags.set(.noslices) }
	defer {
		unsafe { links.free() }
	}
	links << LinkSpec{
		name:  'a'
		frame: f_a
	}
	links << LinkSpec{
		name:  'b'
		frame: f_b
	}

	// Mismatched joint origin transform frames (f_a -> f_other instead of f_a -> f_b).
	tr_bad := spatial.new_transform(f_a, f_other, geometry.new_point3(0.0, 0.0, 0.0,
		units.unit_meter())!, spatial.quaternion_identity())!
	mut bad_joints := []JointSpecInput{cap: 1}
	unsafe { bad_joints.flags.set(.noslices) }
	defer {
		unsafe { bad_joints.free() }
	}
	bad_joints << JointSpecInput{
		name:          'j_bad'
		kind:          .fixed
		parent_link:   'a'
		child_link:    'b'
		origin:        tr_bad
		limits:        JointLimits{
			kind: .fixed_zero
		}
		position_unit: units.unit_scalar()
		velocity_unit: units.unit_scalar()
		effort_unit:   units.unit_scalar()
	}
	mut dummy := [u8(1)]
	defer {
		unsafe { dummy.free() }
	}
	mut ref := new_model_ref(ModelRefSpec{
		model_id:          'm-bad-orig'
		version:           '1.0.0'
		source_path:       '/models/bad.urdf'
		digest:            inspect.sha256_bytes(dummy)
		provenance_issuer: 'ci'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
		}
	})!
	defer {
		ref.destroy()
	}
	if mut m := new_robot_model(&ref, 'a', links, bad_joints, default_parse_limits()) {
		m.destroy()
		assert false, 'mismatched joint origin transform frames must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	// Empty <limit/> on revolute joint must fail with err_parse_failed.
	urdf_empty_limit := '<robot name="r"><link name="base"/><link name="arm"/><joint name="j1" type="revolute"><parent link="base"/><child link="arm"/><limit/></joint></robot>'
	raw := urdf_empty_limit.bytes()
	defer {
		unsafe { raw.free() }
	}
	mut ref_urdf := new_model_ref(ModelRefSpec{
		model_id:          'm-empty-lim'
		version:           '1.0.0'
		source_path:       '/models/empty_lim.urdf'
		digest:            inspect.sha256_bytes(raw)
		provenance_issuer: 'ci'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
		}
	})!
	defer {
		ref_urdf.destroy()
	}
	if mut m := parse_urdf_subset(raw, &ref_urdf, default_parse_limits()) {
		m.destroy()
		assert false, 'empty <limit/> on revolute joint must fail'
	} else {
		assert errors.code_of(err) == err_parse_failed
		errors.destroy_error(err)
	}
}
