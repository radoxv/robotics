module frames

import base.errors
import geometry
import geometry.spatial
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import time

struct RefEdge {
	parent int
	child  int
}

fn ref_has_path(edges []RefEdge, start int, goal int) bool {
	if start == goal {
		return true
	}
	mut cur := start
	for _ in 0 .. edges.len + 1 {
		mut found := false
		for e in edges {
			if e.child == cur {
				if e.parent == goal {
					return true
				}
				cur = e.parent
				found = true
				break
			}
		}
		if !found {
			return false
		}
	}
	return false
}

fn ref_has_parent(edges []RefEdge, child int) (bool, int) {
	for e in edges {
		if e.child == child {
			return true, e.parent
		}
	}
	return false, -1
}

fn run_acyclic_forest_and_lca_oracle(mut tree TransformTree) ! {
	mut fids := []spatial.FrameId{cap: 6}
	unsafe { fids.flags.set(.noslices) }
	defer {
		unsafe { fids.free() }
	}
	fids << robotics.new_frame_id('f0')!
	fids << robotics.new_frame_id('f1')!
	fids << robotics.new_frame_id('f2')!
	fids << robotics.new_frame_id('f3')!
	fids << robotics.new_frame_id('f4')!
	fids << robotics.new_frame_id('f5')!

	t0 := provenance.from_device_clock(7, 1_000_000_000)!
	mut ref_edges := []RefEdge{cap: 16}
	unsafe { ref_edges.flags.set(.noslices) }
	defer {
		unsafe { ref_edges.free() }
	}

	// Deterministic LCG over candidate edges.
	mut seed := u64(0x9e3779b97f4a7c15)
	for step := 0; step < 30; step++ {
		seed = seed * u64(6364136223846793005) + u64(1442695040888963407)
		p_idx := int((seed >> 16) % u64(fids.len))
		c_idx := int((seed >> 24) % u64(fids.len))
		tr := spatial.new_transform(fids[p_idx], fids[c_idx], geometry.new_point3(f64(step + 1) * 0.25,
			f64(p_idx) * 0.1, f64(c_idx) * 0.1, units.unit_meter())!, spatial.quaternion_from_axis_angle(0.0,
			0.0, 1.0, 0.15)!)!

		has_p, existing_p := ref_has_parent(ref_edges, c_idx)
		expect_cycle := p_idx == c_idx || (!has_p && ref_has_path(ref_edges, p_idx, c_idx))
		expect_dual := p_idx != c_idx && has_p && existing_p != p_idx

		if _ := tree.register_static(fids[p_idx], fids[c_idx], tr, t0, quality.valid()) {
			assert !expect_cycle && !expect_dual
			if !has_p {
				ref_edges << RefEdge{
					parent: p_idx
					child:  c_idx
				}
			}
		} else {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if expect_dual {
				assert code == err_parent_conflict
			} else if expect_cycle {
				assert code == err_cycle_detected
			} else {
				assert false, 'unexpected rejection code ${code}'
			}
		}
		assert tree.edge_count() == ref_edges.len
	}

	// Verify composition & inverse law: T_{A<-B} * T_{B<-C} == T_{A<-C} and T_{A<-B} == inverse(T_{B<-A}).
	tol := spatial.Tolerance{
		position_tol:  1e-9
		angle_tol_rad: 1e-9
	}
	for a in 0 .. fids.len {
		for b in 0 .. fids.len {
			can_ab := tree.can_transform(fids[a], fids[b], t0)!
			if !can_ab {
				continue
			}
			t_ab := tree.lookup(fids[a], fids[b], t0)!
			t_ba := tree.lookup(fids[b], fids[a], t0)!
			inv_ba := t_ba.transform.inverse()!
			assert t_ab.transform.approx_equal(inv_ba, tol)!
			for c in 0 .. fids.len {
				if tree.can_transform(fids[b], fids[c], t0)! {
					t_bc := tree.lookup(fids[b], fids[c], t0)!
					t_ac := tree.lookup(fids[a], fids[c], t0)!
					comp := t_ab.transform.compose(t_bc.transform)!
					assert comp.approx_equal(t_ac.transform, tol)!
				}
			}
		}
	}
}

fn test_law_acyclic_forest_and_lca_composition_oracle() ! {
	mut tree := new_transform_tree(TreeConfig{
		max_frames:           12
		max_history_per_edge: 4
		max_chain_depth:      10
		unit:                 units.unit_meter()
		lookup_policy:        .interpolate_linear_slerp
		max_time_tolerance:   10 * time.millisecond
		max_age:              2 * time.second
	})!
	defer {
		tree.destroy()
	}
	run_acyclic_forest_and_lca_oracle(mut tree)!
}

fn test_law_no_silent_extrapolation_and_quality_non_upgrade() ! {
	f_a := robotics.new_frame_id('world')!
	f_b := robotics.new_frame_id('sensor')!

	mut tree := new_transform_tree(TreeConfig{
		max_frames:           4
		max_history_per_edge: 4
		max_chain_depth:      4
		unit:                 units.unit_meter()
		lookup_policy:        .interpolate_linear_slerp
		max_time_tolerance:   10 * time.millisecond
		max_age:              2 * time.second
	})!
	defer {
		tree.destroy()
	}

	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	t1 := provenance.from_device_clock(1, 2_000_000_000)!
	tr0 := spatial.new_transform(f_a, f_b, geometry.new_point3(0.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	tr1 := spatial.new_transform(f_a, f_b, geometry.new_point3(4.0, 0.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!

	q0 := quality.uncertain(.uncalibrated)!
	q1 := quality.valid()
	mut tt0 := new_timed_transform(tr0, t0, q0)!
	defer {
		tt0.destroy()
	}
	mut tt1 := new_timed_transform(tr1, t1, q1)!
	defer {
		tt1.destroy()
	}
	tree.update_transform(&tt0)!
	tree.update_transform(&tt1)!

	// Any timestamp outside [t0, t1] must fail with err_extrapolation_forbidden.
	offs := [i64(-1), i64(-100_000_000), i64(1_000_000_001), i64(2_000_000_000)]!
	for off in offs {
		ts_ns := u64(i64(1_000_000_000) + off)
		ts := provenance.from_device_clock(1, ts_ns)!
		if _ := tree.lookup(f_a, f_b, ts) {
			assert false, 'expected extrapolation rejection'
		} else {
			assert errors.code_of(err) == err_extrapolation_forbidden
			errors.destroy_error(err)
		}
	}

	// Any strictly interior timestamp carries flag_interpolated and never upgrades quality severity.
	fracs := [0.1, 0.25, 0.5, 0.75, 0.9]!
	for frac in fracs {
		ts_ns := u64(1_000_000_000) + u64(math.round(frac * 1_000_000_000.0))
		ts := provenance.from_device_clock(1, ts_ns)!
		res := tree.lookup(f_a, f_b, ts)!
		assert res.interpolated
		assert res.quality.has_flag(quality.flag_interpolated)
		assert res.quality.severity() >= q0.severity()
		assert res.quality.severity() >= q1.severity()
		assert math.abs(res.transform.translation().x() - 4.0 * frac) < 1e-6
	}
}
