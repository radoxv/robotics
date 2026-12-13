module scene

import base.errors
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import robotics

fn make_sandbox() AssetSandboxPolicy {
	return AssetSandboxPolicy{
		allowed_root:         '/assets'
		max_asset_bytes:      1024
		max_vertices:         100
		max_triangles:        100
		require_digest_match: true
	}
}

fn make_scene_cfg() SceneConfig {
	return SceneConfig{
		scene_id:      'cell-01'
		root_frame:    robotics.new_frame_id('world') or { panic(err) }
		unit:          units.unit_meter()
		convention:    .rep103_enu
		max_nodes:     16
		max_meshes:    8
		max_materials: 8
		max_assets:    8
		sandbox:       make_sandbox()
	}
}

fn test_honest_predicates_and_config_validation() ! {
	assert !is_graphics_renderer()
	assert !allows_unsandboxed_asset_paths()

	zero_sb := AssetSandboxPolicy{}
	if _ := zero_sb.validate() {
		assert false, 'expected zero sandbox to fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	zero_cfg := SceneConfig{}
	if _ := zero_cfg.validate() {
		assert false, 'expected zero SceneConfig to fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn test_asset_ref_sandbox_and_digest_verification() ! {
	sb := make_sandbox()
	mut raw := [u8(0x76), 0x20, 0x30, 0x20, 0x30, 0x20, 0x30, 0x0a]
	defer {
		unsafe { raw.free() }
	}
	dig := inspect.sha256_bytes(raw)

	mut ok_ref := new_asset_ref(AssetRefSpec{
		asset_id:          'arm-mesh'
		canonical_path:    '/assets/robot/arm.obj'
		format:            .obj_ascii
		digest:            dig
		size_bytes:        u64(raw.len)
		provenance_issuer: 'factory'
	}, sb)!
	defer {
		ok_ref.destroy()
	}
	assert ok_ref.is_valid()
	assert ok_ref.canonical_path() == '/assets/robot/arm.obj'
	ok_ref.verify_bytes(raw)!

	mut cloned := ok_ref.clone()
	defer {
		cloned.destroy()
	}
	cloned.verify_bytes(raw)!

	// Corrupt byte triggers err_digest_mismatch.
	mut bad_raw := [u8(0x76), 0x20, 0x31, 0x20, 0x30, 0x20, 0x30, 0x0a]
	defer {
		unsafe { bad_raw.free() }
	}
	if _ := ok_ref.verify_bytes(bad_raw) {
		assert false, 'expected digest mismatch'
	} else {
		assert errors.code_of(err) == err_digest_mismatch
		errors.destroy_error(err)
	}

	// Traversal, NUL, double slash, and sibling prefix escape all fail with err_sandbox_violation.
	mut bad_paths := []string{cap: 5}
	unsafe { bad_paths.flags.set(.noslices) }
	defer {
		unsafe { (&array(&bad_paths)).free() }
	}
	bad_paths << '/assets/../etc/passwd'
	bad_paths << '/assets//mesh.obj'
	bad_paths << '/assets_evil/mesh.obj'
	bad_paths << '/etc/passwd'
	bad_paths << '/assets/bad\x00.obj'
	for bad_path in bad_paths {
		if mut r := new_asset_ref(AssetRefSpec{
			asset_id:          'bad'
			canonical_path:    bad_path
			format:            .obj_ascii
			digest:            dig
			size_bytes:        u64(raw.len)
			provenance_issuer: 'factory'
		}, sb) {
			r.destroy()
			assert false, 'expected sandbox violation for ${bad_path}'
		} else {
			assert errors.code_of(err) == err_sandbox_violation
			errors.destroy_error(err)
		}
	}

	// Oversized asset rejected with err_limit_exceeded.
	if mut r := new_asset_ref(AssetRefSpec{
		asset_id:          'big'
		canonical_path:    '/assets/big.obj'
		format:            .obj_ascii
		digest:            dig
		size_bytes:        sb.max_asset_bytes + 1
		provenance_issuer: 'factory'
	}, sb) {
		r.destroy()
		assert false, 'expected limit exceeded'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
}

fn test_material_and_mesh_validation_and_limits() ! {
	sb := AssetSandboxPolicy{
		allowed_root:         '/assets'
		max_asset_bytes:      1024
		max_vertices:         3
		max_triangles:        2
		require_digest_match: true
	}
	mut mat := new_material(MaterialSpec{
		id:        'steel'
		kind:      .metallic_roughness
		albedo_r:  0.7
		albedo_g:  0.7
		albedo_b:  0.75
		roughness: 0.3
		metallic:  0.9
		opacity:   1.0
	})!
	defer {
		mat.destroy()
	}
	assert mat.is_valid()
	assert mat.id() == 'steel'

	frame := robotics.new_frame_id('base')!
	mut verts := []geometry.Point3{cap: 3}
	unsafe { verts.flags.set(.noslices) }
	defer {
		unsafe { verts.free() }
	}
	verts << geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!
	verts << geometry.new_point3(2.0, 0.0, 0.0, units.unit_meter())!
	verts << geometry.new_point3(0.0, 3.0, 1.0, units.unit_meter())!
	mut idxs := [u32(0), 1, 2]
	defer {
		unsafe { idxs.free() }
	}

	mut mesh := new_mesh(MeshSpec{
		id:          'tri'
		frame:       frame
		unit:        units.unit_meter()
		material_id: 'steel'
		vertices:    verts
		indices:     idxs
	}, sb)!
	defer {
		mesh.destroy()
	}
	assert mesh.vertex_count() == 3
	assert mesh.triangle_count() == 1
	assert math.abs(mesh.bounds().max_x() - 2.0) < 1e-12
	assert math.abs(mesh.bounds().max_y() - 3.0) < 1e-12
	assert math.abs(mesh.bounds().max_z() - 1.0) < 1e-12
	assert mesh.digest().is_valid()

	// Out-of-bounds index rejected.
	mut bad_idxs := [u32(0), 1, 5]
	defer {
		unsafe { bad_idxs.free() }
	}
	if mut bm := new_mesh(MeshSpec{
		id:          'bad_idx'
		frame:       frame
		unit:        units.unit_meter()
		material_id: ''
		vertices:    verts
		indices:     bad_idxs
	}, sb) {
		bm.destroy()
		assert false, 'expected OOB index error'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	// Vertex limit exceeded.
	mut verts4 := []geometry.Point3{cap: 4}
	unsafe { verts4.flags.set(.noslices) }
	defer {
		unsafe { verts4.free() }
	}
	for v in verts {
		verts4 << v
	}
	verts4 << geometry.new_point3(1.0, 1.0, 0.0, units.unit_meter())!
	if mut bm := new_mesh(MeshSpec{
		id:          'too_many'
		frame:       frame
		unit:        units.unit_meter()
		material_id: ''
		vertices:    verts4
		indices:     idxs
	}, sb) {
		bm.destroy()
		assert false, 'expected vertex limit exceeded'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
}

fn test_scene_graph_cycles_units_and_snapshot_isolation() ! {
	cfg := make_scene_cfg()
	mut sc := new_scene(cfg)!
	defer {
		sc.destroy()
	}
	assert sc.revision().value() == 1

	f_root := robotics.new_frame_id('world')!
	f_a := robotics.new_frame_id('link_a')!
	f_b := robotics.new_frame_id('link_b')!
	tr_a := spatial.new_transform(f_root, f_a, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr_b := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 1.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!

	r2 := sc.upsert_node(SceneNodeSpec{
		id:              'a'
		parent_id:       ''
		frame:           f_a
		local_transform: tr_a
	})!
	assert r2.value() == 2

	mut snap2 := sc.snapshot()!
	defer {
		snap2.destroy()
	}
	assert snap2.revision().value() == 2
	assert snap2.node_count() == 1
	assert snap2.convention() == .rep103_enu

	r3 := sc.upsert_node(SceneNodeSpec{
		id:              'b'
		parent_id:       'a'
		frame:           f_b
		local_transform: tr_b
	})!
	assert r3.value() == 3

	// Snapshot 2 remains isolated at rev 2 with 1 node.
	assert snap2.revision().value() == 2
	assert snap2.node_count() == 1

	mut snap3 := sc.snapshot()!
	defer {
		snap3.destroy()
	}
	assert snap3.revision().value() == 3
	assert snap3.node_count() == 2
	assert !snap2.digest().equal(snap3.digest())

	// Reparent 'a' under 'b' -> cycle rejected atomically without changing rev!
	if _ := sc.upsert_node(SceneNodeSpec{
		id:              'a'
		parent_id:       'b'
		frame:           f_a
		local_transform: tr_a
	}) {
		assert false, 'expected cycle detection'
	} else {
		assert errors.code_of(err) == err_cycle_detected
		errors.destroy_error(err)
	}
	assert sc.revision().value() == 3

	// Unit mismatch rejected.
	tr_mm := spatial.new_transform(f_root, f_a, geometry.new_point3(1.0, 0.0, 0.0, units.unit_millimeter())!,
		spatial.quaternion_identity())!
	if _ := sc.upsert_node(SceneNodeSpec{
		id:              'c'
		parent_id:       ''
		frame:           f_a
		local_transform: tr_mm
	}) {
		assert false, 'expected unit mismatch'
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}

	// Cannot remove 'a' while 'b' has parent 'a'.
	if _ := sc.remove_node('a') {
		assert false, 'expected child dependency error'
	} else {
		assert errors.code_of(err) == err_cycle_detected
		errors.destroy_error(err)
	}
	r4 := sc.remove_node('b')!
	assert r4.value() == 4
	r5 := sc.remove_node('a')!
	assert r5.value() == 5
}

fn test_transform_endpoint_validation_and_complete_snapshot_digest() ! {
	f_root := robotics.new_frame_id('world')!
	f_a := robotics.new_frame_id('link_a')!
	f_b := robotics.new_frame_id('link_b')!
	f_wrong := robotics.new_frame_id('wrong_frame')!
	cfg := SceneConfig{
		scene_id:      's-digest'
		root_frame:    f_root
		unit:          units.unit_meter()
		convention:    .rep103_enu
		max_nodes:     8
		max_meshes:    4
		max_materials: 4
		max_assets:    4
		sandbox:       AssetSandboxPolicy{
			allowed_root:         '/assets'
			max_asset_bytes:      1024
			max_vertices:         16
			max_triangles:        16
			require_digest_match: true
		}
	}
	mut sc1 := new_scene(cfg)!
	defer {
		sc1.destroy()
	}

	// Mismatched parent_frame rejected atomically
	tr_bad_parent := spatial.new_transform(f_wrong, f_a, geometry.new_point3(1.0, 0.0,
		0.0, units.unit_meter())!, spatial.quaternion_identity())!
	if _ := sc1.upsert_node(SceneNodeSpec{
		id:              'a'
		parent_id:       ''
		frame:           f_a
		local_transform: tr_bad_parent
	}) {
		assert false, 'expected mismatched parent_frame rejection'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	assert sc1.revision().value() == 1

	// Mismatched child_frame rejected atomically
	tr_bad_child := spatial.new_transform(f_root, f_wrong, geometry.new_point3(1.0, 0.0,
		0.0, units.unit_meter())!, spatial.quaternion_identity())!
	if _ := sc1.upsert_node(SceneNodeSpec{
		id:              'a'
		parent_id:       ''
		frame:           f_a
		local_transform: tr_bad_child
	}) {
		assert false, 'expected mismatched child_frame rejection'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	assert sc1.revision().value() == 1

	// Two scenes at identical revision/node-IDs with different node positions produce different snapshot digests
	tr_a1 := spatial.new_transform(f_root, f_a, geometry.new_point3(1.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	sc1.upsert_node(SceneNodeSpec{
		id:              'a'
		parent_id:       ''
		frame:           f_a
		local_transform: tr_a1
	})!
	tr_b1 := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	sc1.upsert_node(SceneNodeSpec{
		id:              'b'
		parent_id:       'a'
		frame:           f_b
		local_transform: tr_b1
	})!
	mut snap1 := sc1.snapshot()!
	defer {
		snap1.destroy()
	}

	mut sc2 := new_scene(cfg)!
	defer {
		sc2.destroy()
	}
	tr_a2 := spatial.new_transform(f_root, f_a, geometry.new_point3(9.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	sc2.upsert_node(SceneNodeSpec{
		id:              'a'
		parent_id:       ''
		frame:           f_a
		local_transform: tr_a2
	})!
	sc2.upsert_node(SceneNodeSpec{
		id:              'b'
		parent_id:       'a'
		frame:           f_b
		local_transform: tr_b1
	})!
	mut snap2 := sc2.snapshot()!
	defer {
		snap2.destroy()
	}
	assert snap1.revision().value() == snap2.revision().value()
	assert !snap1.digest().equal(snap2.digest())
}
