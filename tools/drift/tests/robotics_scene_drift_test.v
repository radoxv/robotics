module main

import base.errors
import drift_v
import geometry
import geometry.spatial
import inspect
import kernels.units
import robotics
import robotics.scene
import x.json2

fn run_robotics_scene_case(mut ctx drift_v.DriftContext, case_id string) ! {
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

	sb := scene.AssetSandboxPolicy{
		allowed_root:         '/assets'
		max_asset_bytes:      4096
		max_vertices:         16
		max_triangles:        16
		require_digest_match: true
	}

	match op {
		'scene_honest_predicates' {
			bool_out = scene.is_graphics_renderer()
			bool_sec = scene.allows_unsandboxed_asset_paths()
		}
		'scene_asset_ref_ok' {
			path_arg := ctx.when_str(case_id, 'text_arg')!
			mut raw := [u8(0x76), 0x20, 0x30, 0x0a]
			defer {
				unsafe { raw.free() }
			}
			dig := inspect.sha256_bytes(raw)
			mut ref := scene.new_asset_ref(scene.AssetRefSpec{
				asset_id:          'arm'
				canonical_path:    path_arg
				format:            .obj_ascii
				digest:            dig
				size_bytes:        u64(raw.len)
				provenance_issuer: 'ci'
			}, sb)!
			defer {
				ref.destroy()
			}
			ref.verify_bytes(raw)!
			text_out = ref.canonical_path().clone()
			bool_out = ref.is_valid()
		}
		'scene_asset_sandbox_escape' {
			path_arg := ctx.when_str(case_id, 'text_arg')!
			mut raw := [u8(0x01), 0x02]
			defer {
				unsafe { raw.free() }
			}
			dig := inspect.sha256_bytes(raw)
			if mut ref := scene.new_asset_ref(scene.AssetRefSpec{
				asset_id:          'bad'
				canonical_path:    path_arg
				format:            .obj_ascii
				digest:            dig
				size_bytes:        u64(raw.len)
				provenance_issuer: 'ci'
			}, sb) {
				ref.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'scene_asset_digest_mismatch' {
			mut raw := [u8(0x01), 0x02, 0x03]
			defer {
				unsafe { raw.free() }
			}
			mut bad_raw := [u8(0x01), 0x02, 0x04]
			defer {
				unsafe { bad_raw.free() }
			}
			dig := inspect.sha256_bytes(raw)
			mut ref := scene.new_asset_ref(scene.AssetRefSpec{
				asset_id:          'arm'
				canonical_path:    '/assets/arm.obj'
				format:            .obj_ascii
				digest:            dig
				size_bytes:        u64(raw.len)
				provenance_issuer: 'ci'
			}, sb)!
			defer {
				ref.destroy()
			}
			if _ := ref.verify_bytes(bad_raw) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'scene_mesh_oob_index' {
			frame := robotics.new_frame_id('base')!
			mut verts := []geometry.Point3{cap: 3}
			unsafe { verts.flags.set(.noslices) }
			defer {
				unsafe { verts.free() }
			}
			verts << geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!
			verts << geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!
			verts << geometry.new_point3(0.0, 1.0, 0.0, units.unit_meter())!
			mut idxs := [u32(0), 1, 9]
			defer {
				unsafe { idxs.free() }
			}
			if mut m := scene.new_mesh(scene.MeshSpec{
				id:          'oob'
				frame:       frame
				unit:        units.unit_meter()
				material_id: ''
				vertices:    verts
				indices:     idxs
			}, sb) {
				m.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'scene_mesh_vertex_limit' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			sb_lim := scene.AssetSandboxPolicy{
				allowed_root:         '/assets'
				max_asset_bytes:      4096
				max_vertices:         lim
				max_triangles:        16
				require_digest_match: true
			}
			frame := robotics.new_frame_id('base')!
			mut verts := []geometry.Point3{cap: lim + 1}
			unsafe { verts.flags.set(.noslices) }
			defer {
				unsafe { verts.free() }
			}
			for i := 0; i < lim + 1; i++ {
				verts << geometry.new_point3(f64(i), 0.0, 0.0, units.unit_meter())!
			}
			mut idxs := [u32(0), 1, 2]
			defer {
				unsafe { idxs.free() }
			}
			if mut m := scene.new_mesh(scene.MeshSpec{
				id:          'over'
				frame:       frame
				unit:        units.unit_meter()
				material_id: ''
				vertices:    verts
				indices:     idxs
			}, sb_lim) {
				m.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'scene_reject_node_cycle' {
			f_root := robotics.new_frame_id('world')!
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			mut sc := scene.new_scene(scene.SceneConfig{
				scene_id:      'cell-01'
				root_frame:    f_root
				unit:          units.unit_meter()
				convention:    .rep103_enu
				max_nodes:     8
				max_meshes:    4
				max_materials: 4
				max_assets:    4
				sandbox:       sb
			})!
			defer {
				sc.destroy()
			}
			tr_a := spatial.new_transform(f_root, f_a, geometry.new_point3(1.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			tr_b := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 1.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			sc.upsert_node(scene.SceneNodeSpec{
				id:              'a'
				parent_id:       ''
				frame:           f_a
				local_transform: tr_a
			})!
			sc.upsert_node(scene.SceneNodeSpec{
				id:              'b'
				parent_id:       'a'
				frame:           f_b
				local_transform: tr_b
			})!
			before_rev = i64(sc.revision().value())
			if _ := sc.upsert_node(scene.SceneNodeSpec{
				id:              'a'
				parent_id:       'b'
				frame:           f_a
				local_transform: tr_a
			}) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			after_rev = i64(sc.revision().value())
		}
		'scene_snapshot_isolation' {
			f_root := robotics.new_frame_id('world')!
			f_a := robotics.new_frame_id('a')!
			f_b := robotics.new_frame_id('b')!
			mut sc := scene.new_scene(scene.SceneConfig{
				scene_id:      'cell-01'
				root_frame:    f_root
				unit:          units.unit_meter()
				convention:    .rep103_enu
				max_nodes:     8
				max_meshes:    4
				max_materials: 4
				max_assets:    4
				sandbox:       sb
			})!
			defer {
				sc.destroy()
			}
			tr_a := spatial.new_transform(f_root, f_a, geometry.new_point3(1.0, 0.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			tr_b := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 1.0, 0.0,
				units.unit_meter())!, spatial.quaternion_identity())!
			sc.upsert_node(scene.SceneNodeSpec{
				id:              'a'
				parent_id:       ''
				frame:           f_a
				local_transform: tr_a
			})!
			mut snap1 := sc.snapshot()!
			defer {
				snap1.destroy()
			}
			sc.upsert_node(scene.SceneNodeSpec{
				id:              'b'
				parent_id:       'a'
				frame:           f_b
				local_transform: tr_b
			})!
			mut snap2 := sc.snapshot()!
			defer {
				snap2.destroy()
			}
			before_rev = i64(snap1.revision().value())
			after_rev = i64(snap2.revision().value())
			int_out = i64(snap1.node_count())
			int_sec = i64(snap2.node_count())
			bool_out = !snap1.digest().equal(snap2.digest())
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

fn test_robotics_scene_contract() ! {
	cases := [
		'honest-non-renderer-and-sandbox-predicates',
		'asset-ref-sandboxed-and-digest-verified',
		'asset-ref-rejects-path-traversal',
		'asset-ref-rejects-sibling-prefix-escape',
		'asset-verify-bytes-rejects-digest-mismatch',
		'mesh-rejects-out-of-bounds-triangle-index',
		'mesh-rejects-sandbox-vertex-limit',
		'scene-upsert-rejects-node-cycle-atomically',
		'scene-snapshot-isolated-across-revisions',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-scene'
		test:     'tools.drift.tests.robotics_scene_drift_test#test_robotics_scene_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_scene_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
