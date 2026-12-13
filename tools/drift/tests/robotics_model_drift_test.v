module main

import base.clock
import base.errors
import codec.schema
import drift_v
import geometry
import geometry.spatial
import inspect
import kernels.units
import observations.provenance
import observations.quality
import robotics
import robotics.frames
import robotics.model
import time
import x.json2

fn make_drift_model_ref(raw []u8) !model.ModelRef {
	dig := inspect.sha256_bytes(raw)
	return model.new_model_ref(model.ModelRefSpec{
		model_id:          'drift-bot'
		version:           '1.0.0'
		source_path:       '/models/drift-bot.urdf'
		digest:            dig
		provenance_issuer: 'drift-test'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
	})
}

fn default_drift_parse_limits() model.ParseLimits {
	return model.ParseLimits{
		max_bytes:         4096
		max_links:         16
		max_joints:        16
		max_name_bytes:    64
		max_nesting_depth: 8
	}
}

fn run_robotics_model_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'model_honest_predicates' {
			bool_out = model.issues_joint_commands()
			bool_sec = model.executes_untrusted_model_scripts()
		}
		'model_parse_and_export_frames' {
			urdf := '<robot name="arm">\n  <link name="base_link"/>\n  <link name="cam_link"/>\n  <joint name="cam_mount" type="fixed">\n    <parent link="base_link"/>\n    <child link="cam_link"/>\n    <origin xyz="0.5 0.0 0.0" rpy="0.0 0.0 0.0"/>\n  </joint>\n</robot>'
			raw := urdf.bytes()
			defer {
				unsafe { raw.free() }
			}
			mut ref := make_drift_model_ref(raw)!
			defer {
				ref.destroy()
			}
			mut m := model.parse_urdf_subset(raw, &ref, default_drift_parse_limits())!
			defer {
				m.destroy()
			}
			int_out = i64(m.link_count())
			int_sec = i64(m.joint_count())

			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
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
			_ = m.populate_static_frames(mut tree, t0)!
			res := tree.lookup(robotics.new_frame_id('base_link')!, robotics.new_frame_id('cam_link')!,
				t0)!
			num_out = res.transform.translation().x()
		}
		'model_reject_dtd' {
			dtd_urdf := '<!DOCTYPE robot [<!ENTITY e "x">]><robot name="r"><link name="a"/></robot>'
			raw := dtd_urdf.bytes()
			defer {
				unsafe { raw.free() }
			}
			mut ref := make_drift_model_ref(raw)!
			defer {
				ref.destroy()
			}
			if mut m := model.parse_urdf_subset(raw, &ref, default_drift_parse_limits()) {
				m.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'model_reject_digest_mismatch' {
			urdf := '<robot name="r"><link name="a"/></robot>'
			raw := urdf.bytes()
			defer {
				unsafe { raw.free() }
			}
			other := [u8(1), 2, 3]
			mut ref := make_drift_model_ref(other)!
			defer {
				ref.destroy()
			}
			if mut m := model.parse_urdf_subset(raw, &ref, default_drift_parse_limits()) {
				m.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'model_reject_oversized' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			urdf := '<robot name="oversized_robot"><link name="base_link"/><link name="tip_link"/></robot>'
			raw := urdf.bytes()
			defer {
				unsafe { raw.free() }
			}
			mut ref := make_drift_model_ref(raw)!
			defer {
				ref.destroy()
			}
			small_lim := model.ParseLimits{
				max_bytes:         lim
				max_links:         16
				max_joints:        16
				max_name_bytes:    64
				max_nesting_depth: 8
			}
			if mut m := model.parse_urdf_subset(raw, &ref, small_lim) {
				m.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'model_reject_cycle' {
			fa := robotics.new_frame_id('a')!
			fb := robotics.new_frame_id('b')!
			mut ref := make_drift_model_ref([u8(7)])!
			defer {
				ref.destroy()
			}
			mut links := []model.LinkSpec{cap: 2}
			unsafe { links.flags.set(.noslices) }
			defer {
				unsafe { links.free() }
			}
			links << model.LinkSpec{
				name:  'a'
				frame: fa
			}
			links << model.LinkSpec{
				name:  'b'
				frame: fb
			}
			tr_ab := spatial.new_transform(fa, fb, geometry.new_point3(0.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			tr_ba := spatial.new_transform(fb, fa, geometry.new_point3(0.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			mut joints := []model.JointSpecInput{cap: 2}
			unsafe { joints.flags.set(.noslices) }
			defer {
				unsafe { joints.free() }
			}
			joints << model.JointSpecInput{
				name:          'j1'
				kind:          .fixed
				parent_link:   'a'
				child_link:    'b'
				origin:        tr_ab
				limits:        model.JointLimits{
					kind: .fixed_zero
				}
				position_unit: units.unit_scalar()
				velocity_unit: units.unit_scalar()
				effort_unit:   units.unit_scalar()
			}
			joints << model.JointSpecInput{
				name:          'j2'
				kind:          .fixed
				parent_link:   'b'
				child_link:    'a'
				origin:        tr_ba
				limits:        model.JointLimits{
					kind: .fixed_zero
				}
				position_unit: units.unit_scalar()
				velocity_unit: units.unit_scalar()
				effort_unit:   units.unit_scalar()
			}
			if mut m := model.new_robot_model(&ref, 'a', links, joints, default_drift_parse_limits()) {
				m.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'model_reject_bad_inertia' {
			bad_in := model.InertiaSpec{
				mass_kg: 1.0
				ixx:     1.0
				iyy:     1.0
				izz:     5.0
				com:     geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!
			}
			if _ := bad_in.validate() {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'model_reject_unset_limits' {
			jl := model.JointLimits{}
			if _ := jl.validate() {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'model_joint_out_of_limits' {
			in_val := ctx.when_any(case_id, 'num_input')!.f64()
			fa := robotics.new_frame_id('a')!
			fb := robotics.new_frame_id('b')!
			mut ref := make_drift_model_ref([u8(9)])!
			defer {
				ref.destroy()
			}
			mut links := []model.LinkSpec{cap: 2}
			unsafe { links.flags.set(.noslices) }
			defer {
				unsafe { links.free() }
			}
			links << model.LinkSpec{
				name:  'a'
				frame: fa
			}
			links << model.LinkSpec{
				name:  'b'
				frame: fb
			}
			tr_ab := spatial.new_transform(fa, fb, geometry.new_point3(0.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			mut joints := []model.JointSpecInput{cap: 1}
			unsafe { joints.flags.set(.noslices) }
			defer {
				unsafe { joints.free() }
			}
			joints << model.JointSpecInput{
				name:          'j_rev'
				kind:          .revolute
				parent_link:   'a'
				child_link:    'b'
				origin:        tr_ab
				axis_x:        0.0
				axis_y:        0.0
				axis_z:        1.0
				limits:        model.JointLimits{
					kind:         .bounded_active
					lower:        -1.0
					upper:        1.0
					max_velocity: 2.0
					max_effort:   5.0
				}
				position_unit: units.unit_scalar()
				velocity_unit: units.unit_scalar()
				effort_unit:   units.unit_scalar()
			}
			mut m := model.new_robot_model(&ref, 'a', links, joints, default_drift_parse_limits())!
			defer {
				m.destroy()
			}

			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			t0 := provenance.from_instant(mc.monotonic_now()!)!
			mut samples := []robotics.JointSampleSpec{cap: 1}
			unsafe { samples.flags.set(.noslices) }
			defer {
				unsafe { samples.free() }
			}
			samples << robotics.JointSampleSpec{
				name:          'j_rev'
				kind:          .revolute
				has_position:  true
				position:      in_val
				position_unit: units.unit_scalar()
				quality:       quality.valid()
			}
			mut js := robotics.new_joint_state(robotics.JointStateConfig{
				robot_id:    'bot'
				frame:       fa
				observed_at: t0
				quality:     quality.valid()
				revision:    1
				max_joints:  4
			}, samples)!
			defer {
				js.destroy()
			}
			if _ := m.validate_joint_state(&js) {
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

fn test_robotics_model_contract() ! {
	cases := [
		'honest-no-command-no-script-predicates',
		'parse-valid-urdf-subset-and-export-frames',
		'parser-rejects-doctype-injection',
		'parser-rejects-digest-mismatch',
		'parser-rejects-oversized-payload',
		'reject-kinematic-cycle',
		'reject-inertia-violating-triangle-inequality',
		'reject-zero-value-joint-limits',
		'validate-joint-state-rejects-out-of-limits',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-model'
		test:     'tools.drift.tests.robotics_model_drift_test#test_robotics_model_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_model_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
