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
import math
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

struct TimedTransformState {
mut:
	tr_val   spatial.Transform
	obs_at   provenance.SampleTime
	qual_val quality.Quality
	has_unc  bool
	unc_val  uncertainty.Uncertainty
}

// TimedTransform pairs a rigid spatial.Transform with SampleTime, Quality, and optional Uncertainty.
// Single owner; call destroy() idempotently under -gc none.
pub struct TimedTransform {
mut:
	state &TimedTransformState = unsafe { nil }
}

// new_timed_transform constructs a validated TimedTransform without uncertainty payload.
pub fn new_timed_transform(tr spatial.Transform, observed_at provenance.SampleTime, qual quality.Quality) !TimedTransform {
	if !tr.is_valid() || !observed_at.is_valid() || !qual.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid timed transform inputs')
	}
	return TimedTransform{
		state: &TimedTransformState{
			tr_val:   tr
			obs_at:   observed_at
			qual_val: qual
			has_unc:  false
		}
	}
}

// new_timed_transform_with_uncertainty constructs a validated TimedTransform owning a cloned Uncertainty.
pub fn new_timed_transform_with_uncertainty(tr spatial.Transform, observed_at provenance.SampleTime, qual quality.Quality, unc uncertainty.Uncertainty) !TimedTransform {
	if !tr.is_valid() || !observed_at.is_valid() || !qual.is_valid() || !unc.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid timed transform inputs')
	}
	return TimedTransform{
		state: &TimedTransformState{
			tr_val:   tr
			obs_at:   observed_at
			qual_val: qual
			has_unc:  true
			unc_val:  unc.clone()
		}
	}
}

// is_valid reports whether tt was validly constructed and not destroyed.
pub fn (tt &TimedTransform) is_valid() bool {
	return tt.state != unsafe { nil }
}

// transform returns tt's rigid spatial.Transform.
pub fn (tt &TimedTransform) transform() spatial.Transform {
	if tt.state == unsafe { nil } {
		return spatial.Transform{}
	}
	return tt.state.tr_val
}

// observed_at returns tt's SampleTime.
pub fn (tt &TimedTransform) observed_at() provenance.SampleTime {
	if tt.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return tt.state.obs_at
}

// quality returns tt's Quality.
pub fn (tt &TimedTransform) quality() quality.Quality {
	if tt.state == unsafe { nil } {
		return quality.Quality{}
	}
	return tt.state.qual_val
}

// has_uncertainty reports whether tt carries an Uncertainty payload.
pub fn (tt &TimedTransform) has_uncertainty() bool {
	return tt.state != unsafe { nil } && tt.state.has_unc
}

// uncertainty_copy returns an owned clone of tt's Uncertainty, or error if absent/uninitialized.
pub fn (tt &TimedTransform) uncertainty_copy() !uncertainty.Uncertainty {
	if tt.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized timed transform')
	}
	if !tt.state.has_unc {
		return errors.new_literal(err_invalid_input, .invalid_input, 'timed transform has no uncertainty')
	}
	return tt.state.unc_val.clone()
}

// clone returns an independent owned copy of tt.
pub fn (tt &TimedTransform) clone() TimedTransform {
	if tt.state == unsafe { nil } {
		return TimedTransform{}
	}
	return TimedTransform{
		state: &TimedTransformState{
			tr_val:   tt.state.tr_val
			obs_at:   tt.state.obs_at
			qual_val: tt.state.qual_val
			has_unc:  tt.state.has_unc
			unc_val:  if tt.state.has_unc {
				tt.state.unc_val.clone()
			} else {
				uncertainty.Uncertainty{}
			}
		}
	}
}

// destroy releases owned uncertainty storage idempotently under -gc none.
pub fn (mut tt TimedTransform) destroy() {
	if tt.state == unsafe { nil } {
		return
	}
	if tt.state.has_unc {
		tt.state.has_unc = false
		tt.state.unc_val.destroy()
	}
	unsafe { free(tt.state) }
	tt.state = unsafe { nil }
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
	mut edges := []FrameEdge{cap: cfg.max_frames}
	unsafe { edges.flags.set(.noslices) }
	mut st := &TreeState{
		cfg:   cfg
		edges: edges
	}
	st.mtx.init()
	return TransformTree{
		state: st
	}
}

// is_valid reports whether t is initialized and not destroyed.
pub fn (t &TransformTree) is_valid() bool {
	return t.state != unsafe { nil }
}

fn (st &TreeState) check_unit(tr spatial.Transform) ! {
	if !tr.unit().dimension().equals(st.cfg.unit.dimension()) || tr.unit().scale() != st.cfg.unit.scale() {
		return errors.new_literal(err_unit_mismatch, .conflict, 'transform unit mismatches tree unit')
	}
}

fn (st &TreeState) check_domain(ts provenance.SampleTime) ! {
	if st.has_dom && (ts.domain() != st.dom || ts.domain_id() != st.dom_id) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
}

fn (st &TreeState) find_edge_by_child(child spatial.FrameId) int {
	for i := 0; i < st.edges.len; i++ {
		if st.edges[i].child.equals(child) {
			return i
		}
	}
	return -1
}

fn (st &TreeState) has_frame(f spatial.FrameId) bool {
	for i := 0; i < st.edges.len; i++ {
		if st.edges[i].parent.equals(f) || st.edges[i].child.equals(f) {
			return true
		}
	}
	return false
}

fn (st &TreeState) distinct_frame_count() int {
	mut seen := []spatial.FrameId{cap: st.edges.len * 2}
	defer {
		unsafe { seen.free() }
	}
	for e in st.edges {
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

fn (st &TreeState) would_create_cycle(parent spatial.FrameId, child spatial.FrameId) bool {
	if parent.equals(child) {
		return true
	}
	mut cur := parent
	for _ in 0 .. st.edges.len + 1 {
		idx := st.find_edge_by_child(cur)
		if idx < 0 {
			return false
		}
		next_p := st.edges[idx].parent
		if next_p.equals(child) {
			return true
		}
		cur = next_p
	}
	return true
}

fn (mut st TreeState) upsert_edge(parent spatial.FrameId, child spatial.FrameId, tr spatial.Transform, observed_at provenance.SampleTime, qual quality.Quality, has_unc bool, unc uncertainty.Uncertainty, is_static bool) ! {
	if parent.equals(child) {
		return errors.new_literal(err_cycle_detected, .conflict, 'self-loop edge is forbidden')
	}
	st.check_unit(tr)!
	st.check_domain(observed_at)!

	edge_idx := st.find_edge_by_child(child)
	if edge_idx >= 0 {
		if !st.edges[edge_idx].parent.equals(parent) {
			return errors.new_literal(err_parent_conflict, .conflict, 'child frame already bound to another parent')
		}
		if st.edges[edge_idx].is_static != is_static {
			return errors.new_literal(err_parent_conflict, .conflict, 'cannot mix static and dynamic updates on the same edge')
		}
		if is_static {
			cloned := if has_unc {
				new_timed_transform_with_uncertainty(tr, observed_at, qual, unc)!
			} else {
				new_timed_transform(tr, observed_at, qual)!
			}
			st.edges[edge_idx].history[0].destroy()
			st.edges[edge_idx].history[0] = cloned
			return
		}
		hist_len := st.edges[edge_idx].history.len
		mut replace_last := false
		if hist_len > 0 {
			last_t := st.edges[edge_idx].history[hist_len - 1].state.obs_at
			cmp := last_t.compare_in_domain(observed_at)!
			if cmp > 0 {
				return errors.new_literal(err_non_monotonic_time, .conflict, 'edge timestamp regressed')
			}
			if cmp == 0 {
				replace_last = true
			}
		}
		cloned := if has_unc {
			new_timed_transform_with_uncertainty(tr, observed_at, qual, unc)!
		} else {
			new_timed_transform(tr, observed_at, qual)!
		}
		if replace_last {
			st.edges[edge_idx].history[hist_len - 1].destroy()
			st.edges[edge_idx].history[hist_len - 1] = cloned
		} else if hist_len >= st.cfg.max_history_per_edge {
			st.edges[edge_idx].history[0].destroy()
			for k := 0; k < hist_len - 1; k++ {
				st.edges[edge_idx].history[k] = st.edges[edge_idx].history[k + 1]
			}
			st.edges[edge_idx].history[hist_len - 1] = cloned
		} else {
			st.edges[edge_idx].history << cloned
		}
		return
	}

	if st.would_create_cycle(parent, child) {
		return errors.new_literal(err_cycle_detected, .conflict, 'edge would create a cycle')
	}
	mut new_frames := 0
	if !st.has_frame(parent) {
		new_frames++
	}
	if !st.has_frame(child) {
		new_frames++
	}
	if st.distinct_frame_count() + new_frames > st.cfg.max_frames || st.edges.len >= st.edges.cap {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_frames exceeded')
	}

	sample := if has_unc {
		new_timed_transform_with_uncertainty(tr, observed_at, qual, unc)!
	} else {
		new_timed_transform(tr, observed_at, qual)!
	}
	cap_h := if is_static { 1 } else { st.cfg.max_history_per_edge }
	mut hist := []TimedTransform{cap: cap_h}
	unsafe { hist.flags.set(.noslices) }
	hist << sample

	if !st.has_dom {
		st.has_dom = true
		st.dom = observed_at.domain()
		st.dom_id = observed_at.domain_id()
	}
	st.edges << FrameEdge{
		parent:    parent
		child:     child
		is_static: is_static
		history:   hist
	}
}

// register_static inserts or updates a time-invariant static edge parent -> child, rejecting cycles and dual parents.
pub fn (mut t TransformTree) register_static(parent spatial.FrameId, child spatial.FrameId, tr spatial.Transform, observed_at provenance.SampleTime, qual quality.Quality) ! {
	if t.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform tree')
	}
	if !parent.is_valid() || !child.is_valid() || !tr.is_valid() || !observed_at.is_valid()
		|| !qual.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid static edge inputs')
	}
	if !tr.parent_frame().equals(parent) || !tr.child_frame().equals(child) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'transform frames do not match parent and child')
	}
	t.state.mtx.lock()
	defer {
		t.state.mtx.unlock()
	}
	t.state.upsert_edge(parent, child, tr, observed_at, qual, false, uncertainty.Uncertainty{},
		true)!
}

// update_transform records a monotonic TimedTransform sample on its parent -> child edge, rejecting cycles and regressions.
pub fn (mut t TransformTree) update_transform(tt &TimedTransform) ! {
	if t.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform tree')
	}
	if tt == unsafe { nil } || !tt.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized timed transform')
	}
	tr := tt.transform()
	obs := tt.observed_at()
	qual := tt.quality()
	has_unc := tt.has_uncertainty()
	mut unc := uncertainty.Uncertainty{}
	if has_unc {
		unc = tt.uncertainty_copy()!
	}
	defer {
		if has_unc {
			unc.destroy()
		}
	}
	t.state.mtx.lock()
	defer {
		t.state.mtx.unlock()
	}
	t.state.upsert_edge(tr.parent_frame(), tr.child_frame(), tr, obs, qual, has_unc, unc,
		false)!
}

fn translate_spatial_err(err IError) IError {
	errors.destroy_error(err)
	return errors.new_literal(err_invalid_input, .invalid_input, 'invalid or overflowing spatial transform')
}

fn sample_time_span_f64(earlier provenance.SampleTime, later provenance.SampleTime) !f64 {
	if d := earlier.age_at(later) {
		return f64(i64(d))
	} else {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code != provenance.err_overflow {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compute transform timestamp span')
		}
	}
	if m1 := later.monotonic_ns() {
		if m0 := earlier.monotonic_ns() {
			if m1 >= m0 {
				return f64(m1 - m0)
			}
		}
	} else if w1 := later.wall() {
		if w0 := earlier.wall() {
			mut sec_diff := u64(w1.unix_seconds()) - u64(w0.unix_seconds())
			mut nsec_diff := w1.nanoseconds() - w0.nanoseconds()
			if nsec_diff < 0 {
				nsec_diff += 1_000_000_000
				sec_diff -= 1
			}
			return f64(sec_diff) * 1e9 + f64(nsec_diff)
		}
	}
	return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compute wide transform timestamp span')
}

fn (st &TreeState) resolve_edge_at(edge_idx int, at provenance.SampleTime) !(spatial.Transform, quality.Quality, bool, time.Duration) {
	edge := &st.edges[edge_idx]
	if edge.is_static {
		s := edge.history[0].state
		return s.tr_val, s.qual_val, false, time.Duration(0)
	}
	n := edge.history.len
	if n == 0 {
		return errors.new_literal(err_frame_not_found, .not_found, 'edge has no transform samples')
	}
	t_min := edge.history[0].state.obs_at
	t_max := edge.history[n - 1].state.obs_at
	cmp_min := at.compare_in_domain(t_min)!
	cmp_max := at.compare_in_domain(t_max)!
	if cmp_min < 0 || cmp_max > 0 {
		return errors.new_literal(err_extrapolation_forbidden, .conflict, 'lookup timestamp outside observed edge window')
	}

	mut bracket_lo := -1
	for i := 0; i < n; i++ {
		cmp := edge.history[i].state.obs_at.compare_in_domain(at)!
		if cmp == 0 {
			s := edge.history[i].state
			return s.tr_val, s.qual_val, false, time.Duration(0)
		}
		if cmp < 0 {
			bracket_lo = i
		} else {
			break
		}
	}

	if st.cfg.lookup_policy == .exact_only {
		return errors.new_literal(err_extrapolation_forbidden, .conflict, 'exact timestamp match required under exact_only policy')
	}

	s0 := edge.history[bracket_lo].state
	s1 := edge.history[bracket_lo + 1].state
	mut age0 := time.Duration(0)
	mut age0_ovf := false
	if a0 := s0.obs_at.age_at(at) {
		age0 = a0
	} else {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			age0_ovf = true
		} else {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compute edge age')
		}
	}

	if st.cfg.lookup_policy == .nearest_within_tolerance {
		mut d1 := time.Duration(0)
		mut d1_ovf := false
		if dd1 := at.age_at(s1.obs_at) {
			d1 = dd1
		} else {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == provenance.err_overflow {
				d1_ovf = true
			} else {
				return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compute nearest sample delta')
			}
		}
		if age0_ovf && d1_ovf {
			return errors.new_literal(err_extrapolation_forbidden, .conflict, 'nearest sample exceeds max_time_tolerance')
		}
		if !age0_ovf && (d1_ovf || i64(age0) <= i64(d1)) {
			if i64(age0) > i64(st.cfg.max_time_tolerance) {
				return errors.new_literal(err_extrapolation_forbidden, .conflict, 'nearest sample exceeds max_time_tolerance')
			}
			if i64(age0) > i64(st.cfg.max_age) {
				return errors.new_literal(err_stale_transform, .timeout, 'edge age exceeds max_age')
			}
			return s0.tr_val, s0.qual_val, false, age0
		}
		if i64(d1) > i64(st.cfg.max_time_tolerance) {
			return errors.new_literal(err_extrapolation_forbidden, .conflict, 'nearest sample exceeds max_time_tolerance')
		}
		return s1.tr_val, s1.qual_val, false, time.Duration(0)
	}

	if age0_ovf || i64(age0) > i64(st.cfg.max_age) {
		return errors.new_literal(err_stale_transform, .timeout, 'edge age exceeds max_age')
	}
	dt_f64 := sample_time_span_f64(s0.obs_at, s1.obs_at)!
	if !math.is_finite(dt_f64) || dt_f64 <= 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid interpolation time span')
	}
	d1_f64 := sample_time_span_f64(at, s1.obs_at)!
	if !math.is_finite(d1_f64) || d1_f64 < 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid upper interpolation time span')
	}
	mut w0 := d1_f64 / dt_f64
	mut w1 := f64(i64(age0)) / dt_f64
	if w0 < 0.0 {
		w0 = 0.0
	} else if w0 > 1.0 {
		w0 = 1.0
	}
	if w1 < 0.0 {
		w1 = 0.0
	} else if w1 > 1.0 {
		w1 = 1.0
	}
	p0 := s0.tr_val.translation()
	p1 := s1.tr_val.translation()
	px := w0 * p0.x() + w1 * p1.x()
	py := w0 * p0.y() + w1 * p1.y()
	pz := w0 * p0.z() + w1 * p1.z()
	p_interp := geometry.new_point3(px, py, pz, st.cfg.unit) or {
		return translate_spatial_err(err)
	}
	q_interp := s0.tr_val.rotation().slerp(s1.tr_val.rotation(), w1) or {
		return translate_spatial_err(err)
	}
	tr_interp := spatial.new_transform(edge.parent, edge.child, p_interp, q_interp) or {
		return translate_spatial_err(err)
	}
	q_comb := quality.combine(s0.qual_val, s1.qual_val)!
	q_final := q_comb.with_flags(quality.flag_interpolated)!
	return tr_interp, q_final, true, age0
}

fn (st &TreeState) collect_ancestors(start spatial.FrameId, mut edge_idxs []int, mut chain_frames []spatial.FrameId) ! {
	mut cur := start
	chain_frames << cur
	for {
		idx := st.find_edge_by_child(cur)
		if idx < 0 {
			return
		}
		if edge_idxs.len >= st.cfg.max_chain_depth {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_chain_depth exceeded')
		}
		edge_idxs << idx
		cur = st.edges[idx].parent
		chain_frames << cur
	}
}

fn (st &TreeState) lookup_locked(target_frame spatial.FrameId, source_frame spatial.FrameId, at provenance.SampleTime) !LookupResult {
	if !target_frame.is_valid() || !source_frame.is_valid() || !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid lookup inputs')
	}
	st.check_domain(at)!
	if target_frame.equals(source_frame) {
		id_tr := spatial.transform_identity(target_frame, st.cfg.unit)!
		return LookupResult{
			transform:    id_tr
			at:           at
			quality:      quality.valid()
			hop_count:    0
			interpolated: false
			max_edge_age: time.Duration(0)
		}
	}

	mut src_edges := []int{cap: st.cfg.max_chain_depth}
	unsafe { src_edges.flags.set(.noslices) }
	defer {
		unsafe { src_edges.free() }
	}
	mut src_frames := []spatial.FrameId{cap: st.cfg.max_chain_depth + 1}
	unsafe { src_frames.flags.set(.noslices) }
	defer {
		unsafe { src_frames.free() }
	}
	st.collect_ancestors(source_frame, mut src_edges, mut src_frames)!

	mut tgt_edges := []int{cap: st.cfg.max_chain_depth}
	unsafe { tgt_edges.flags.set(.noslices) }
	defer {
		unsafe { tgt_edges.free() }
	}
	mut tgt_frames := []spatial.FrameId{cap: st.cfg.max_chain_depth + 1}
	unsafe { tgt_frames.flags.set(.noslices) }
	defer {
		unsafe { tgt_frames.free() }
	}
	st.collect_ancestors(target_frame, mut tgt_edges, mut tgt_frames)!

	mut lca_src := -1
	mut lca_tgt := -1
	for i := 0; i < src_frames.len; i++ {
		for j := 0; j < tgt_frames.len; j++ {
			if src_frames[i].equals(tgt_frames[j]) {
				lca_src = i
				lca_tgt = j
				break
			}
		}
		if lca_src >= 0 {
			break
		}
	}
	if lca_src < 0 {
		return errors.new_literal(err_frame_not_found, .not_found, 'no common ancestor between target and source frames')
	}

	lca_frame := src_frames[lca_src]
	mut acc := spatial.transform_identity(lca_frame, st.cfg.unit)!
	mut comb_q := quality.valid()
	mut any_interp := false
	mut max_age := time.Duration(0)

	for i := lca_src - 1; i >= 0; i-- {
		edge_tr, edge_q, edge_interp, edge_age := st.resolve_edge_at(src_edges[i], at)!
		acc = acc.compose(edge_tr) or {
			return translate_spatial_err(err)
		}
		comb_q = quality.combine(comb_q, edge_q)!
		if edge_interp {
			any_interp = true
		}
		if i64(edge_age) > i64(max_age) {
			max_age = edge_age
		}
	}

	if lca_tgt > 0 {
		mut tgt_to_lca := spatial.transform_identity(lca_frame, st.cfg.unit)!
		for j := lca_tgt - 1; j >= 0; j-- {
			edge_tr, edge_q, edge_interp, edge_age := st.resolve_edge_at(tgt_edges[j],
				at)!
			tgt_to_lca = tgt_to_lca.compose(edge_tr) or {
				return translate_spatial_err(err)
			}
			comb_q = quality.combine(comb_q, edge_q)!
			if edge_interp {
				any_interp = true
			}
			if i64(edge_age) > i64(max_age) {
				max_age = edge_age
			}
		}
		lca_to_tgt := tgt_to_lca.inverse() or {
			return translate_spatial_err(err)
		}
		acc = lca_to_tgt.compose(acc) or {
			return translate_spatial_err(err)
		}
	}

	return LookupResult{
		transform:    acc
		at:           at
		quality:      comb_q
		hop_count:    lca_src + lca_tgt
		interpolated: any_interp
		max_edge_age: max_age
	}
}

// lookup resolves T_{target <- source} at timestamp at via LCA composition without silent extrapolation.
pub fn (mut t TransformTree) lookup(target_frame spatial.FrameId, source_frame spatial.FrameId, at provenance.SampleTime) !LookupResult {
	if t.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform tree')
	}
	t.state.mtx.lock()
	defer {
		t.state.mtx.unlock()
	}
	return t.state.lookup_locked(target_frame, source_frame, at)
}

// transform_point resolves T_{target <- point_frame} at timestamp at and transforms p into target_frame.
pub fn (mut t TransformTree) transform_point(target_frame spatial.FrameId, p geometry.Point3, point_frame spatial.FrameId, at provenance.SampleTime) !geometry.Point3 {
	if !p.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid point')
	}
	res := t.lookup(target_frame, point_frame, at)!
	if !p.unit().dimension().equals(res.transform.unit().dimension())
		|| p.unit().scale() != res.transform.unit().scale() {
		return errors.new_literal(err_unit_mismatch, .conflict, 'point unit mismatches tree unit')
	}
	return res.transform.apply_point(p, point_frame) or {
		return translate_spatial_err(err)
	}
}

// can_transform reports whether lookup(target_frame, source_frame, at) succeeds without mutating tree state.
pub fn (mut t TransformTree) can_transform(target_frame spatial.FrameId, source_frame spatial.FrameId, at provenance.SampleTime) !bool {
	if t.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform tree')
	}
	if !target_frame.is_valid() || !source_frame.is_valid() || !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid can_transform inputs')
	}
	t.state.mtx.lock()
	defer {
		t.state.mtx.unlock()
	}
	t.state.check_domain(at)!
	if _ := t.state.lookup_locked(target_frame, source_frame, at) {
		return true
	} else {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == err_frame_not_found || code == err_extrapolation_forbidden
			|| code == err_stale_transform || code == err_limit_exceeded {
			return false
		}
		return errors.new_literal(code, .invalid_input, 'can_transform failed')
	}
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
