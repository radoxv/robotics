module scene

import base.errors
import geometry
import geometry.spatial
import inspect
import kernels.units
import robotics

fn test_law_sandbox_path_escape_oracle() ! {
	sb := AssetSandboxPolicy{
		allowed_root:         '/assets/v1'
		max_asset_bytes:      4096
		max_vertices:         64
		max_triangles:        64
		require_digest_match: true
	}
	mut raw := [u8(1), 2, 3, 4]
	defer {
		unsafe { raw.free() }
	}
	dig := inspect.sha256_bytes(raw)

	mut valid_paths := []string{cap: 3}
	unsafe { valid_paths.flags.set(.noslices) }
	defer {
		unsafe { (&array(&valid_paths)).free() }
	}
	valid_paths << '/assets/v1'
	valid_paths << '/assets/v1/arm.obj'
	valid_paths << '/assets/v1/sub/dir/gripper.usd'
	for vp in valid_paths {
		mut r := new_asset_ref(AssetRefSpec{
			asset_id:          'ok'
			canonical_path:    vp
			format:            .obj_ascii
			digest:            dig
			size_bytes:        u64(raw.len)
			provenance_issuer: 'ci'
		}, sb)!
		r.destroy()
	}

	mut escape_paths := []string{cap: 9}
	unsafe { escape_paths.flags.set(.noslices) }
	defer {
		unsafe { (&array(&escape_paths)).free() }
	}
	escape_paths << '/assets/v1_evil/arm.obj'
	escape_paths << '/assets/v1/../v2/arm.obj'
	escape_paths << '/assets/v1/./arm.obj'
	escape_paths << '/assets/v1//arm.obj'
	escape_paths << '/assets/v1/'
	escape_paths << '/assets/v1\\arm.obj'
	escape_paths << '/assets/v1\x00/arm.obj'
	escape_paths << 'assets/v1/arm.obj'
	escape_paths << '/'
	for ep in escape_paths {
		if mut r := new_asset_ref(AssetRefSpec{
			asset_id:          'bad'
			canonical_path:    ep
			format:            .obj_ascii
			digest:            dig
			size_bytes:        u64(raw.len)
			provenance_issuer: 'ci'
		}, sb) {
			r.destroy()
			assert false, 'expected sandbox escape rejection for ${ep}'
		} else {
			assert errors.code_of(err) == err_sandbox_violation
			errors.destroy_error(err)
		}
	}
}

fn run_snapshot_law(mut sc Scene) ! {
	f_root := robotics.new_frame_id('world')!
	mut prev_rev := sc.revision().value()
	assert prev_rev == 1

	mut snaps := []SceneSnapshot{cap: 6}
	unsafe { snaps.flags.set(.noslices) }
	defer {
		for i := 0; i < snaps.len; i++ {
			snaps[i].destroy()
		}
		unsafe { snaps.free() }
	}

	mut expected_revs := []u64{cap: 6}
	unsafe { expected_revs.flags.set(.noslices) }
	defer {
		unsafe { expected_revs.free() }
	}
	mut expected_counts := []int{cap: 6}
	unsafe { expected_counts.flags.set(.noslices) }
	defer {
		unsafe { expected_counts.free() }
	}

	mut node_ids := []string{cap: 6}
	unsafe { node_ids.flags.set(.noslices) }
	defer {
		unsafe { (&array(&node_ids)).free() }
	}
	node_ids << 'n0'
	node_ids << 'n1'
	node_ids << 'n2'
	node_ids << 'n3'
	node_ids << 'n4'
	node_ids << 'n5'
	for i := 0; i < node_ids.len; i++ {
		f_node := robotics.new_frame_id(node_ids[i])!
		parent_frame := if i == 0 {
			f_root
		} else {
			robotics.new_frame_id(node_ids[i - 1])!
		}
		tr := spatial.new_transform(parent_frame, f_node, geometry.new_point3(f64(i), 0.0,
			0.0, units.unit_meter())!, spatial.quaternion_identity())!
		parent := if i == 0 { '' } else { node_ids[i - 1] }
		rev := sc.upsert_node(SceneNodeSpec{
			id:              node_ids[i]
			parent_id:       parent
			frame:           f_node
			local_transform: tr
		})!
		assert rev.value() == prev_rev + 1
		prev_rev = rev.value()

		snap := sc.snapshot()!
		snaps << snap
		expected_revs << prev_rev
		expected_counts << i + 1
	}

	// Attempt invalid cyclic reparenting n0 -> n5: must fail atomically.
	f_n0 := robotics.new_frame_id('n0')!
	tr0 := spatial.new_transform(f_root, f_n0, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	if _ := sc.upsert_node(SceneNodeSpec{
		id:              'n0'
		parent_id:       'n5'
		frame:           f_n0
		local_transform: tr0
	}) {
		assert false, 'expected cycle rejection'
	} else {
		assert errors.code_of(err) == err_cycle_detected
		errors.destroy_error(err)
	}
	assert sc.revision().value() == prev_rev

	// All prior snapshots must retain their exact revisions, node counts, and distinct digests.
	for i := 0; i < snaps.len; i++ {
		assert snaps[i].revision().value() == expected_revs[i]
		assert snaps[i].node_count() == expected_counts[i]
		if i > 0 {
			assert !snaps[i].digest().equal(snaps[i - 1].digest())
		}
	}
}

fn test_law_snapshot_isolation_and_revision_monotonicity() ! {
	cfg := SceneConfig{
		scene_id:      'law-scene'
		root_frame:    robotics.new_frame_id('world')!
		unit:          units.unit_meter()
		convention:    .rep103_enu
		max_nodes:     32
		max_meshes:    8
		max_materials: 8
		max_assets:    8
		sandbox:       AssetSandboxPolicy{
			allowed_root:         '/assets'
			max_asset_bytes:      4096
			max_vertices:         64
			max_triangles:        64
			require_digest_match: true
		}
	}
	mut sc := new_scene(cfg)!
	defer {
		sc.destroy()
	}
	run_snapshot_law(mut sc)!
}
