// Module frames implements the V6 `robotics.frames` surface: an acyclic
// temporal coordinate-frame forest (TransformTree) with uncertainty-carrying
// TimedTransform, LCA-based composition over geometry.spatial, linear+SLERP
// interpolation strictly inside [t0, t1], and zero silent extrapolation.
// Layer 1: imports robotics.
module frames

import base.errors
import geometry
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observations.uncertainty
import robotics
import sync
import time

// Disjoint stable error codes for module robotics.frames (220100..220199).
pub const err_invalid_config = 220101
pub const err_uninitialized = 220102
pub const err_invalid_input = 220103
pub const err_cycle_detected = 220104
pub const err_parent_conflict = 220105
pub const err_frame_not_found = 220106
pub const err_extrapolation_forbidden = 220107
pub const err_clock_domain_mismatch = 220108
pub const err_non_monotonic_time = 220109
pub const err_unit_mismatch = 220110
pub const err_limit_exceeded = 220111
pub const err_stale_transform = 220112
pub const err_not_implemented = 220199

// allows_silent_extrapolation reports whether TransformTree ever extrapolates beyond observed timestamps (always false).
pub fn allows_silent_extrapolation() bool {
	return false
}

// LookupPolicy selects how TransformTree resolves transforms between recorded edge timestamps.
// Zero value .unset fails closed.
pub enum LookupPolicy {
	unset
	exact_only
	interpolate_linear_slerp
	nearest_within_tolerance
}

// TreeConfig configures TransformTree capacity, unit, lookup policy, and freshness ceiling.
// 0-heap pure value type. Zero value fails validate().
pub struct TreeConfig {
pub:
	max_frames           int
	max_history_per_edge int
	max_chain_depth      int
	unit                 units.Unit
	lookup_policy        LookupPolicy
	max_time_tolerance   time.Duration
	max_age              time.Duration
}

// validate enforces positive capacities, length-dimension unit, non-unset policy, and non-negative durations.
pub fn (c TreeConfig) validate() ! {
	if c.max_frames <= 0 || c.max_history_per_edge <= 0 || c.max_chain_depth <= 0
		|| !c.unit.is_valid() || !c.unit.dimension().equals(units.unit_meter().dimension())
		|| c.lookup_policy == .unset || i64(c.max_time_tolerance) < 0 || i64(c.max_age) < 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid transform tree config')
	}
}

// TimedTransform pairs a rigid spatial.Transform with SampleTime, Quality, and optional Uncertainty.
// Single owner; call destroy() idempotently under -gc none.
pub struct TimedTransform {
mut:
	tr_val      spatial.Transform
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	has_unc     bool
	initialized bool
	unc_val     uncertainty.Uncertainty
}

// new_timed_transform constructs a validated TimedTransform without uncertainty payload.
pub fn new_timed_transform(tr spatial.Transform, observed_at provenance.SampleTime, qual quality.Quality) !TimedTransform {
	_ = tr
	_ = observed_at
	_ = qual
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// new_timed_transform_with_uncertainty constructs a validated TimedTransform owning a cloned Uncertainty.
pub fn new_timed_transform_with_uncertainty(tr spatial.Transform, observed_at provenance.SampleTime, qual quality.Quality, unc uncertainty.Uncertainty) !TimedTransform {
	_ = tr
	_ = observed_at
	_ = qual
	_ = unc
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether tt was validly constructed and not destroyed.
pub fn (tt &TimedTransform) is_valid() bool {
	return tt.initialized
}

// transform returns tt's rigid spatial.Transform.
pub fn (tt &TimedTransform) transform() spatial.Transform {
	return tt.tr_val
}

// observed_at returns tt's SampleTime.
pub fn (tt &TimedTransform) observed_at() provenance.SampleTime {
	return tt.obs_at
}

// quality returns tt's Quality.
pub fn (tt &TimedTransform) quality() quality.Quality {
	return tt.qual_val
}

// has_uncertainty reports whether tt carries an Uncertainty payload.
pub fn (tt &TimedTransform) has_uncertainty() bool {
	return tt.initialized && tt.has_unc
}

// uncertainty_copy returns an owned clone of tt's Uncertainty, or error if absent/uninitialized.
pub fn (tt &TimedTransform) uncertainty_copy() !uncertainty.Uncertainty {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of tt.
pub fn (tt &TimedTransform) clone() TimedTransform {
	return TimedTransform{}
}

// destroy releases owned uncertainty storage idempotently under -gc none.
pub fn (mut tt TimedTransform) destroy() {
	if !tt.initialized {
		return
	}
	tt.initialized = false
	if tt.has_unc {
		tt.unc_val.destroy()
	}
	tt = TimedTransform{}
}

// LookupResult holds a resolved composed rigid transform and its provenance metadata.
// 0-heap pure value type.
pub struct LookupResult {
pub:
	transform    spatial.Transform
	at           provenance.SampleTime
	quality      quality.Quality
	hop_count    int
	interpolated bool
	max_edge_age time.Duration
}

struct FrameEdge {
	parent    spatial.FrameId
	child     spatial.FrameId
	is_static bool
mut:
	history []TimedTransform
}

struct TreeState {
	cfg TreeConfig
mut:
	mtx     sync.Mutex
	edges   []FrameEdge
	dom     provenance.ClockDomain
	dom_id  u64
	has_dom bool
}

// TransformTree is a mutex-guarded acyclic forest of temporal rigid transforms.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct TransformTree {
mut:
	state &TreeState = unsafe { nil }
}

// new_transform_tree allocates an empty validated TransformTree.
pub fn new_transform_tree(cfg TreeConfig) !TransformTree {
	cfg.validate()!
	_ = robotics.version
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether t is initialized and not destroyed.
pub fn (t &TransformTree) is_valid() bool {
	return t.state != unsafe { nil }
}

// register_static inserts or updates a time-invariant static edge parent -> child, rejecting cycles and dual parents.
pub fn (mut t TransformTree) register_static(parent spatial.FrameId, child spatial.FrameId, tr spatial.Transform, observed_at provenance.SampleTime, qual quality.Quality) ! {
	_ = parent
	_ = child
	_ = tr
	_ = observed_at
	_ = qual
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// update_transform records a monotonic TimedTransform sample on its parent -> child edge, rejecting cycles and regressions.
pub fn (mut t TransformTree) update_transform(tt &TimedTransform) ! {
	_ = tt
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// lookup resolves T_{target <- source} at timestamp at via LCA composition without silent extrapolation.
pub fn (mut t TransformTree) lookup(target_frame spatial.FrameId, source_frame spatial.FrameId, at provenance.SampleTime) !LookupResult {
	_ = target_frame
	_ = source_frame
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// transform_point resolves T_{target <- point_frame} at timestamp at and transforms p into target_frame.
pub fn (mut t TransformTree) transform_point(target_frame spatial.FrameId, p geometry.Point3, point_frame spatial.FrameId, at provenance.SampleTime) !geometry.Point3 {
	_ = target_frame
	_ = p
	_ = point_frame
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// can_transform reports whether lookup(target_frame, source_frame, at) succeeds without mutating tree state.
pub fn (mut t TransformTree) can_transform(target_frame spatial.FrameId, source_frame spatial.FrameId, at provenance.SampleTime) !bool {
	_ = target_frame
	_ = source_frame
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// frame_count returns the number of distinct frames registered in t.
pub fn (mut t TransformTree) frame_count() int {
	if t.state == unsafe { nil } {
		return 0
	}
	t.state.mtx.lock()
	defer {
		t.state.mtx.unlock()
	}
	mut seen := []spatial.FrameId{cap: t.state.edges.len * 2}
	defer {
		unsafe { seen.free() }
	}
	for e in t.state.edges {
		mut has_p := false
		mut has_c := false
		for f in seen {
			if f.equals(e.parent) {
				has_p = true
			}
			if f.equals(e.child) {
				has_c = true
			}
		}
		if !has_p {
			seen << e.parent
		}
		if !has_c {
			seen << e.child
		}
	}
	return seen.len
}

// edge_count returns the number of directed parent -> child edges in t.
pub fn (mut t TransformTree) edge_count() int {
	if t.state == unsafe { nil } {
		return 0
	}
	t.state.mtx.lock()
	n := t.state.edges.len
	t.state.mtx.unlock()
	return n
}

fn destroy_tree_state(mut st TreeState) {
	for i := 0; i < st.edges.len; i++ {
		for j := 0; j < st.edges[i].history.len; j++ {
			st.edges[i].history[j].destroy()
		}
		unsafe { st.edges[i].history.free() }
	}
	unsafe { st.edges.free() }
	st.mtx.destroy()
}

// destroy releases all edge histories, mutex, and heap state idempotently under -gc none.
pub fn (mut t TransformTree) destroy() {
	if t.state == unsafe { nil } {
		return
	}
	t.state.mtx.lock()
	t.state.mtx.unlock()
	destroy_tree_state(mut t.state)
	unsafe { free(t.state) }
	t.state = unsafe { nil }
}
