// Module world implements the V6 `robotics.world` surface: coherent
// WorldSnapshot aggregation over robotics.scene, robotics.perception, and
// robotics.localization that strictly separates verified/static WorldFacts
// from probabilistic WorldEstimates and preserves missing entity markers.
// Layer 4: imports robotics, scene, perception, localization.
module world

import base.errors
import geometry
import geometry.spatial
import inspect
import math
import observations.provenance
import observations.quality
import robotics
import robotics.localization
import robotics.perception
import robotics.scene
import state
import sync
import time

// Disjoint stable error codes for module robotics.world (220900..220999).
pub const err_invalid_config = 220901
pub const err_uninitialized = 220902
pub const err_invalid_input = 220903
pub const err_clock_domain_mismatch = 220904
pub const err_stale_observation = 220905
pub const err_origin_mismatch = 220906
pub const err_limit_exceeded = 220907
pub const err_duplicate_entity = 220908
pub const err_not_found = 220909
pub const err_not_implemented = 220999

fn clone_owned_str(s string) string {
	return if s == '' { '' } else { s.clone() }
}

fn clone_fact_owned(f &WorldFact) WorldFact {
	return f.clone()
}

fn clone_estimate_owned(e &WorldEstimate) WorldEstimate {
	return e.clone()
}

// fabricates_missing_observations reports whether WorldModel synthesizes absent entities (always false).
pub fn fabricates_missing_observations() bool {
	return false
}

// merges_estimates_as_ground_truth reports whether probabilistic estimates are promoted into facts (always false).
pub fn merges_estimates_as_ground_truth() bool {
	return false
}

// EntityOrigin distinguishes static/observed facts from probabilistic estimates. Zero value .unset fails closed.
pub enum EntityOrigin {
	unset
	scene_static_fact
	sensor_observed_fact
	perception_probabilistic_estimate
	localization_estimate
}

// EntityRefSpec supplies borrowed identity and provenance metadata for constructing an EntityRef.
pub struct EntityRefSpec {
pub:
	entity_id         string
	frame             spatial.FrameId
	origin            EntityOrigin
	provenance_source string
	scene_node_id     string
	model_digest      inspect.Digest
}

// validate enforces non-empty entity_id/provenance_source, valid frame, non-unset origin, and model_digest for probabilistic estimates.
pub fn (e EntityRefSpec) validate() ! {
	if e.entity_id == '' || !e.frame.is_valid() || e.origin == .unset
		|| e.provenance_source == '' {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid entity ref spec')
	}
	if e.origin == .perception_probabilistic_estimate && !e.model_digest.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'probabilistic estimate requires valid model_digest')
	}
}

struct EntityRefState {
mut:
	id_val      string
	frame_val   spatial.FrameId
	origin_val  EntityOrigin
	source_val  string
	node_id_val string
	digest_val  inspect.Digest
}

// EntityRef is an owned entity identity and provenance reference.
// Call destroy() idempotently under -gc none.
pub struct EntityRef {
mut:
	state &EntityRefState = unsafe { nil }
}

// new_entity_ref validates spec and clones its owned strings.
pub fn new_entity_ref(spec EntityRefSpec) !EntityRef {
	spec.validate()!
	return EntityRef{
		state: &EntityRefState{
			id_val:      spec.entity_id.clone()
			frame_val:   spec.frame
			origin_val:  spec.origin
			source_val:  spec.provenance_source.clone()
			node_id_val: if spec.scene_node_id != '' { spec.scene_node_id.clone() } else { '' }
			digest_val:  spec.model_digest
		}
	}
}

// is_valid reports whether er is initialized and not destroyed.
pub fn (er &EntityRef) is_valid() bool {
	return er.state != unsafe { nil }
}

// entity_id returns a borrowed view of er's entity identifier.
pub fn (er &EntityRef) entity_id() string {
	if er.state == unsafe { nil } {
		return ''
	}
	return er.state.id_val
}

// frame returns er's coordinate FrameId.
pub fn (er &EntityRef) frame() spatial.FrameId {
	if er.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return er.state.frame_val
}

// origin returns er's EntityOrigin.
pub fn (er &EntityRef) origin() EntityOrigin {
	if er.state == unsafe { nil } {
		return .unset
	}
	return er.state.origin_val
}

// provenance_source returns a borrowed view of er's provenance source.
pub fn (er &EntityRef) provenance_source() string {
	if er.state == unsafe { nil } {
		return ''
	}
	return er.state.source_val
}

// clone returns an independent owned copy of er.
pub fn (er &EntityRef) clone() EntityRef {
	if er.state == unsafe { nil } {
		return EntityRef{}
	}
	return EntityRef{
		state: &EntityRefState{
			id_val:      er.state.id_val.clone()
			frame_val:   er.state.frame_val
			origin_val:  er.state.origin_val
			source_val:  er.state.source_val.clone()
			node_id_val: if er.state.node_id_val != '' {
				er.state.node_id_val.clone()
			} else {
				''
			}
			digest_val:  er.state.digest_val
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut er EntityRef) destroy() {
	if er.state == unsafe { nil } {
		return
	}
	mut st := er.state
	er.state = unsafe { nil }
	if st.id_val != '' {
		unsafe { st.id_val.free() }
	}
	if st.source_val != '' {
		unsafe { st.source_val.free() }
	}
	if st.node_id_val != '' {
		unsafe { st.node_id_val.free() }
	}
	unsafe { free(st) }
}

// WorldFactSpec supplies borrowed parameters for recording a verified static or sensor-observed fact.
pub struct WorldFactSpec {
pub:
	entity      EntityRefSpec
	has_pose    bool
	pose        spatial.Pose
	has_bounds  bool
	bounds      geometry.Bounds3
	observed_at provenance.SampleTime
	quality     quality.Quality
}

// validate checks factual entity origin (never probabilistic), valid timestamp/quality, and optional pose/bounds.
pub fn (s WorldFactSpec) validate() ! {
	s.entity.validate()!
	if s.entity.origin != .scene_static_fact && s.entity.origin != .sensor_observed_fact {
		return errors.new_literal(err_origin_mismatch, .conflict, 'WorldFact requires .scene_static_fact or .sensor_observed_fact origin')
	}
	if !s.observed_at.is_valid() || !s.quality.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid world fact timestamp or quality')
	}
	if s.has_pose && !s.pose.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid world fact pose')
	}
	if s.has_bounds && !s.bounds.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid world fact bounds')
	}
}

struct WorldFactState {
mut:
	ref_val    EntityRef
	has_pose_v bool
	pose_val   spatial.Pose
	has_bnd_v  bool
	bounds_val geometry.Bounds3
	obs_at     provenance.SampleTime
	qual_val   quality.Quality
}

// WorldFact is an owned static or observed factual world entry (never a probabilistic perception guess).
// Call destroy() idempotently under -gc none.
pub struct WorldFact {
mut:
	state &WorldFactState = unsafe { nil }
}

// is_valid reports whether f is initialized and not destroyed.
pub fn (f &WorldFact) is_valid() bool {
	return f.state != unsafe { nil }
}

// entity_id returns a borrowed view of f's entity identifier.
pub fn (f &WorldFact) entity_id() string {
	if f.state == unsafe { nil } {
		return ''
	}
	return f.state.ref_val.entity_id()
}

// origin returns f's EntityOrigin.
pub fn (f &WorldFact) origin() EntityOrigin {
	if f.state == unsafe { nil } {
		return .unset
	}
	return f.state.ref_val.origin()
}

// frame returns f's coordinate FrameId.
pub fn (f &WorldFact) frame() spatial.FrameId {
	if f.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return f.state.ref_val.frame()
}

// pose returns f's spatial.Pose, or none when absent.
pub fn (f &WorldFact) pose() ?spatial.Pose {
	if f.state == unsafe { nil } || !f.state.has_pose_v {
		return none
	}
	return f.state.pose_val
}

// bounds returns f's 3D Bounds3, or none when absent.
pub fn (f &WorldFact) bounds() ?geometry.Bounds3 {
	if f.state == unsafe { nil } || !f.state.has_bnd_v {
		return none
	}
	return f.state.bounds_val
}

// observed_at returns f's SampleTime.
pub fn (f &WorldFact) observed_at() provenance.SampleTime {
	if f.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return f.state.obs_at
}

// quality returns f's Quality.
pub fn (f &WorldFact) quality() quality.Quality {
	if f.state == unsafe { nil } {
		return quality.Quality{}
	}
	return f.state.qual_val
}

// clone returns an independent owned copy of f.
pub fn (f &WorldFact) clone() WorldFact {
	if f.state == unsafe { nil } {
		return WorldFact{}
	}
	return WorldFact{
		state: &WorldFactState{
			ref_val:    f.state.ref_val.clone()
			has_pose_v: f.state.has_pose_v
			pose_val:   f.state.pose_val
			has_bnd_v:  f.state.has_bnd_v
			bounds_val: f.state.bounds_val
			obs_at:     f.state.obs_at
			qual_val:   f.state.qual_val
		}
	}
}

// destroy releases f's EntityRef idempotently under -gc none.
pub fn (mut f WorldFact) destroy() {
	if f.state == unsafe { nil } {
		return
	}
	mut st := f.state
	f.state = unsafe { nil }
	st.ref_val.destroy()
	unsafe { free(st) }
}

struct WorldEstimateState {
mut:
	ref_val    EntityRef
	label_val  string
	conf_val   f64
	has_bnd_v  bool
	bounds_val geometry.Bounds3
	obs_at     provenance.SampleTime
	qual_val   quality.Quality
	drift_val  perception.DriftStatus
}

// WorldEstimate is an owned probabilistic world estimate strictly separated from WorldFacts.
// Call destroy() idempotently under -gc none.
pub struct WorldEstimate {
mut:
	state &WorldEstimateState = unsafe { nil }
}

// is_valid reports whether e is initialized and not destroyed.
pub fn (e &WorldEstimate) is_valid() bool {
	return e.state != unsafe { nil }
}

// entity_id returns a borrowed view of e's entity identifier.
pub fn (e &WorldEstimate) entity_id() string {
	if e.state == unsafe { nil } {
		return ''
	}
	return e.state.ref_val.entity_id()
}

// label returns a borrowed view of e's probabilistic class label.
pub fn (e &WorldEstimate) label() string {
	if e.state == unsafe { nil } {
		return ''
	}
	return e.state.label_val
}

// confidence returns e's confidence score in [0, 1].
pub fn (e &WorldEstimate) confidence() f64 {
	if e.state == unsafe { nil } {
		return 0.0
	}
	return e.state.conf_val
}

// drift returns e's DriftStatus.
pub fn (e &WorldEstimate) drift() perception.DriftStatus {
	if e.state == unsafe { nil } {
		return .unset
	}
	return e.state.drift_val
}

// frame returns e's coordinate FrameId.
pub fn (e &WorldEstimate) frame() spatial.FrameId {
	if e.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return e.state.ref_val.frame()
}

// bounds returns e's estimated 3D Bounds3, or none when absent.
pub fn (e &WorldEstimate) bounds() ?geometry.Bounds3 {
	if e.state == unsafe { nil } || !e.state.has_bnd_v {
		return none
	}
	return e.state.bounds_val
}

// observed_at returns e's SampleTime.
pub fn (e &WorldEstimate) observed_at() provenance.SampleTime {
	if e.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return e.state.obs_at
}

// quality returns e's observation Quality.
pub fn (e &WorldEstimate) quality() quality.Quality {
	if e.state == unsafe { nil } {
		return quality.Quality{}
	}
	return e.state.qual_val
}

// clone returns an independent owned copy of e.
pub fn (e &WorldEstimate) clone() WorldEstimate {
	if e.state == unsafe { nil } {
		return WorldEstimate{}
	}
	return WorldEstimate{
		state: &WorldEstimateState{
			ref_val:    e.state.ref_val.clone()
			label_val:  e.state.label_val.clone()
			conf_val:   e.state.conf_val
			has_bnd_v:  e.state.has_bnd_v
			bounds_val: e.state.bounds_val
			obs_at:     e.state.obs_at
			qual_val:   e.state.qual_val
			drift_val:  e.state.drift_val
		}
	}
}

// destroy releases owned EntityRef and strings idempotently under -gc none.
pub fn (mut e WorldEstimate) destroy() {
	if e.state == unsafe { nil } {
		return
	}
	mut st := e.state
	e.state = unsafe { nil }
	st.ref_val.destroy()
	if st.label_val != '' {
		unsafe { st.label_val.free() }
	}
	unsafe { free(st) }
}

// ObservationSet holds strictly separated WorldFacts, probabilistic WorldEstimates, and explicit missing entity IDs.
// Call destroy() idempotently under -gc none.
pub struct ObservationSet {
mut:
	initialized bool
	facts       []WorldFact
	estimates   []WorldEstimate
	missing_ids []string
}

// fact_count returns the count of factual entries.
pub fn (o &ObservationSet) fact_count() int {
	return o.facts.len
}

// estimate_count returns the count of probabilistic estimate entries.
pub fn (o &ObservationSet) estimate_count() int {
	return o.estimates.len
}

// missing_count returns the count of explicitly marked absent entity identifiers.
pub fn (o &ObservationSet) missing_count() int {
	return o.missing_ids.len
}

// destroy releases all facts, estimates, and missing IDs idempotently under -gc none.
pub fn (mut o ObservationSet) destroy() {
	if !o.initialized {
		return
	}
	o.initialized = false
	for i := 0; i < o.facts.len; i++ {
		o.facts[i].destroy()
	}
	for i := 0; i < o.estimates.len; i++ {
		o.estimates[i].destroy()
	}
	unsafe {
		o.facts.free()
		o.estimates.free()
		o.missing_ids.free()
	}
	o = ObservationSet{}
}

// WorldConfig configures WorldModel capacity, coordinate convention, clock domain, and freshness ceiling.
// Zero value fails validate().
pub struct WorldConfig {
pub:
	world_id            string
	root_frame          spatial.FrameId
	convention          robotics.Convention
	max_facts           int
	max_estimates       int
	max_missing         int
	max_observation_age time.Duration
	clock_domain        provenance.ClockDomain
	clock_domain_id     u64
}

// validate enforces non-empty world_id, valid root_frame, non-unset convention, positive limits,
// non-negative age, and valid clock_domain/clock_domain_id pairing.
pub fn (c WorldConfig) validate() ! {
	if c.world_id == '' || !c.root_frame.is_valid() || c.convention == .unset || c.max_facts <= 0
		|| c.max_estimates <= 0 || c.max_missing <= 0 || i64(c.max_observation_age) < 0
		|| c.clock_domain == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid world config')
	}
	robotics.validate_clock_domain(c.clock_domain, c.clock_domain_id) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid world clock_domain_id for clock_domain')
	}
}

struct WorldSnapshotState {
mut:
	world_id_val      string
	root_val          spatial.FrameId
	conv_val          robotics.Convention
	rev_val           state.Revision
	scene_rev         state.Revision
	snap_at           provenance.SampleTime
	digest_val        inspect.Digest
	has_loc           bool
	loc_stale_at_snap bool
	loc_status        localization.LocalizationStatus
	obs               ObservationSet
}

// WorldSnapshot is an immutable, digested, clock-domain- and convention-consistent world state snapshot.
// Single owner; call destroy() idempotently under -gc none.
pub struct WorldSnapshot {
mut:
	state &WorldSnapshotState = unsafe { nil }
}

// is_valid reports whether ws is initialized and not destroyed.
pub fn (ws &WorldSnapshot) is_valid() bool {
	return ws.state != unsafe { nil }
}

// world_id returns a borrowed view of ws's world identifier.
pub fn (ws &WorldSnapshot) world_id() string {
	if ws.state == unsafe { nil } {
		return ''
	}
	return ws.state.world_id_val
}

// convention returns ws's physical coordinate-axis Convention.
pub fn (ws &WorldSnapshot) convention() robotics.Convention {
	if ws.state == unsafe { nil } {
		return .unset
	}
	return ws.state.conv_val
}

// revision returns ws's monotonic state.Revision.
pub fn (ws &WorldSnapshot) revision() state.Revision {
	if ws.state == unsafe { nil } {
		return state.Revision{}
	}
	return ws.state.rev_val
}

// scene_revision returns the SceneSnapshot revision captured in ws.
pub fn (ws &WorldSnapshot) scene_revision() state.Revision {
	if ws.state == unsafe { nil } {
		return state.Revision{}
	}
	return ws.state.scene_rev
}

// snapshot_at returns ws's SampleTime.
pub fn (ws &WorldSnapshot) snapshot_at() provenance.SampleTime {
	if ws.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return ws.state.snap_at
}

// digest returns ws's deterministic SHA-256 Digest.
pub fn (ws &WorldSnapshot) digest() inspect.Digest {
	if ws.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return ws.state.digest_val
}

// fact_count returns the number of factual entries in ws.
pub fn (ws &WorldSnapshot) fact_count() int {
	if ws.state == unsafe { nil } {
		return 0
	}
	return ws.state.obs.fact_count()
}

// estimate_count returns the number of probabilistic estimate entries in ws.
pub fn (ws &WorldSnapshot) estimate_count() int {
	if ws.state == unsafe { nil } {
		return 0
	}
	return ws.state.obs.estimate_count()
}

// missing_count returns the number of explicitly missing entity IDs in ws.
pub fn (ws &WorldSnapshot) missing_count() int {
	if ws.state == unsafe { nil } {
		return 0
	}
	return ws.state.obs.missing_count()
}

// localization_state returns the robot LocalizationState captured in ws (.unknown if absent, .stale if expired at snapshot time).
pub fn (ws &WorldSnapshot) localization_state() localization.LocalizationState {
	if ws.state == unsafe { nil } || !ws.state.has_loc {
		return .unknown
	}
	if ws.state.loc_stale_at_snap {
		return .stale
	}
	return ws.state.loc_status.state()
}

// find_fact returns an owned clone of the WorldFact with entity_id, or none if absent.
pub fn (ws &WorldSnapshot) find_fact(entity_id string) ?WorldFact {
	if ws.state == unsafe { nil } || entity_id == '' {
		return none
	}
	for i := 0; i < ws.state.obs.facts.len; i++ {
		if ws.state.obs.facts[i].entity_id() == entity_id {
			return ws.state.obs.facts[i].clone()
		}
	}
	return none
}

// find_estimate returns an owned clone of the WorldEstimate with entity_id, or none if absent.
pub fn (ws &WorldSnapshot) find_estimate(entity_id string) ?WorldEstimate {
	if ws.state == unsafe { nil } || entity_id == '' {
		return none
	}
	for i := 0; i < ws.state.obs.estimates.len; i++ {
		if ws.state.obs.estimates[i].entity_id() == entity_id {
			return ws.state.obs.estimates[i].clone()
		}
	}
	return none
}

// fact_at returns an independent owned clone of the WorldFact at index.
pub fn (ws &WorldSnapshot) fact_at(index int) !WorldFact {
	if ws.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world snapshot')
	}
	if index < 0 || index >= ws.state.obs.facts.len {
		return errors.new_literal(err_not_found, .not_found, 'world fact index out of bounds')
	}
	return ws.state.obs.facts[index].clone()
}

// estimate_at returns an independent owned clone of the WorldEstimate at index.
pub fn (ws &WorldSnapshot) estimate_at(index int) !WorldEstimate {
	if ws.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world snapshot')
	}
	if index < 0 || index >= ws.state.obs.estimates.len {
		return errors.new_literal(err_not_found, .not_found, 'world estimate index out of bounds')
	}
	return ws.state.obs.estimates[index].clone()
}

// missing_at returns a borrowed view of the explicitly missing entity ID at index, or none if out of bounds.
pub fn (ws &WorldSnapshot) missing_at(index int) ?string {
	if ws.state == unsafe { nil } || index < 0 || index >= ws.state.obs.missing_ids.len {
		return none
	}
	return ws.state.obs.missing_ids[index]
}

// is_fresh_at reports whether ws is within max_age at now in the same clock domain.
pub fn (ws &WorldSnapshot) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	if ws.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world snapshot')
	}
	if !now.is_valid() || i64(max_age) < 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid snapshot freshness check input')
	}
	if !ws.state.snap_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in snapshot freshness check')
	}
	age := ws.state.snap_at.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_clock_domain_mismatch {
			return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch in snapshot freshness check')
		}
		if code == provenance.err_overflow {
			return false
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'snapshot timestamp exceeds now')
	}
	return i64(age) <= i64(max_age)
}

// destroy releases owned observations, localization status, and strings idempotently under -gc none.
pub fn (mut ws WorldSnapshot) destroy() {
	if ws.state == unsafe { nil } {
		return
	}
	mut st := ws.state
	ws.state = unsafe { nil }
	st.obs.destroy()
	if st.has_loc {
		st.loc_status.destroy()
	}
	if st.world_id_val != '' {
		unsafe { st.world_id_val.free() }
	}
	unsafe { free(st) }
}

struct WorldState {
	cfg WorldConfig
mut:
	mtx       sync.Mutex
	rev       state.Revision
	scene_rev state.Revision
	has_loc   bool
	loc       localization.LocalizationStatus
	facts     []WorldFact
	estimates []WorldEstimate
	missing   []string
}

// WorldModel is a mutex-guarded world aggregator producing coherent WorldSnapshots.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct WorldModel {
mut:
	state &WorldState = unsafe { nil }
}

// new_world_model allocates an empty validated WorldModel.
pub fn new_world_model(cfg WorldConfig) !WorldModel {
	cfg.validate()!
	cloned_cfg := WorldConfig{
		world_id:            cfg.world_id.clone()
		root_frame:          cfg.root_frame
		convention:          cfg.convention
		max_facts:           cfg.max_facts
		max_estimates:       cfg.max_estimates
		max_missing:         cfg.max_missing
		max_observation_age: cfg.max_observation_age
		clock_domain:        cfg.clock_domain
		clock_domain_id:     cfg.clock_domain_id
	}
	mut facts := []WorldFact{cap: cfg.max_facts}
	mut estimates := []WorldEstimate{cap: cfg.max_estimates}
	mut missing := []string{cap: cfg.max_missing}
	unsafe {
		facts.flags.set(.noslices)
		estimates.flags.set(.noslices)
		missing.flags.set(.noslices)
	}
	mut st := &WorldState{
		cfg:       cloned_cfg
		rev:       state.new_revision(1)
		facts:     facts
		estimates: estimates
		missing:   missing
	}
	st.mtx.init()
	return WorldModel{
		state: st
	}
}

// is_valid reports whether wm is initialized and not destroyed.
pub fn (wm &WorldModel) is_valid() bool {
	return wm.state != unsafe { nil }
}

fn check_world_clock_domain(cfg WorldConfig, t provenance.SampleTime) ! {
	if !t.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sample time')
	}
	if t.domain() != cfg.clock_domain || t.domain_id() != cfg.clock_domain_id {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'sample time clock domain mismatch')
	}
}

fn check_observation_freshness(cfg WorldConfig, obs_at provenance.SampleTime, now provenance.SampleTime) ! {
	check_world_clock_domain(cfg, obs_at)!
	check_world_clock_domain(cfg, now)!
	age := obs_at.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return errors.new_literal(err_stale_observation, .timeout, 'observation age exceeds max_observation_age')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'observation timestamp exceeds now')
	}
	if i64(age) > i64(cfg.max_observation_age) {
		return errors.new_literal(err_stale_observation, .timeout, 'observation age exceeds max_observation_age')
	}
}

fn find_fact_index(facts []WorldFact, entity_id string) int {
	for i := 0; i < facts.len; i++ {
		if facts[i].entity_id() == entity_id {
			return i
		}
	}
	return -1
}

fn find_estimate_index(estimates []WorldEstimate, entity_id string) int {
	for i := 0; i < estimates.len; i++ {
		if estimates[i].entity_id() == entity_id {
			return i
		}
	}
	return -1
}

fn remove_missing_id(mut missing []string, entity_id string) {
	for i := 0; i < missing.len; i++ {
		if missing[i] == entity_id {
			unsafe { missing[i].free() }
			for j := i; j + 1 < missing.len; j++ {
				missing[j] = missing[j + 1]
			}
			missing.trim(missing.len - 1)
			return
		}
	}
}

fn find_snap_node_idx(nodes []scene.SceneNode, id string) int {
	for i := 0; i < nodes.len; i++ {
		if nodes[i].id() == id {
			return i
		}
	}
	return -1
}

// sync_scene_snapshot imports static scene nodes as .scene_static_fact entries (rejecting convention/root_frame mismatch) without touching estimates.
pub fn (mut wm WorldModel) sync_scene_snapshot(snap &scene.SceneSnapshot, at provenance.SampleTime) !state.Revision {
	if wm.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world model')
	}
	if snap == unsafe { nil } || !snap.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid scene snapshot')
	}
	wm.state.mtx.lock()
	defer {
		wm.state.mtx.unlock()
	}
	check_world_clock_domain(wm.state.cfg, at)!
	if snap.convention() != wm.state.cfg.convention {
		return errors.new_literal(err_invalid_input, .invalid_input, 'scene snapshot convention mismatch')
	}
	if !snap.root_frame().equals(wm.state.cfg.root_frame) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'scene snapshot root_frame mismatch')
	}
	node_cnt := snap.node_count()
	mut all_nodes := []scene.SceneNode{cap: node_cnt}
	unsafe { all_nodes.flags.set(.noslices) }
	defer {
		for i := 0; i < all_nodes.len; i++ {
			all_nodes[i].destroy()
		}
		unsafe { all_nodes.free() }
	}
	for i := 0; i < node_cnt; i++ {
		all_nodes << snap.node_at(i)!
	}

	mut staged := []WorldFact{cap: node_cnt}
	unsafe { staged.flags.set(.noslices) }
	mut staged_ok := false
	defer {
		if !staged_ok {
			for i := 0; i < staged.len; i++ {
				staged[i].destroy()
			}
		}
		unsafe { staged.free() }
	}
	mut new_facts := 0
	for i := 0; i < node_cnt; i++ {
		mut world_tr := all_nodes[i].local_transform()
		mut pid := all_nodes[i].parent_id()
		mut steps := 0
		for pid != '' {
			if steps >= node_cnt {
				return errors.new_literal(err_invalid_input, .invalid_input, 'cycle detected in scene snapshot hierarchy')
			}
			pidx := find_snap_node_idx(all_nodes, pid)
			if pidx < 0 {
				return errors.new_literal(err_invalid_input, .invalid_input, 'missing parent node in scene snapshot')
			}
			world_tr = all_nodes[pidx].local_transform().compose(world_tr) or {
				errors.destroy_error(err)
				return errors.new_literal(err_invalid_input, .invalid_input, 'failed to compose scene node transform')
			}
			pid = all_nodes[pidx].parent_id()
			steps++
		}
		if !world_tr.parent_frame().equals(wm.state.cfg.root_frame) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'composed scene node transform does not terminate at world root_frame')
		}
		mut pose := spatial.Pose{}
		if p := spatial.new_pose(wm.state.cfg.root_frame, world_tr.translation(), world_tr.rotation()) {
			pose = p
		} else {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid scene node pose')
		}
		nid := all_nodes[i].id()
		if find_fact_index(wm.state.facts, nid) < 0 {
			new_facts++
		}
		mut ref := EntityRef{}
		if r := new_entity_ref(EntityRefSpec{
			entity_id:         nid
			frame:             wm.state.cfg.root_frame
			origin:            .scene_static_fact
			provenance_source: snap.scene_id()
			scene_node_id:     nid
		}) {
			ref = r
		} else {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid scene node entity ref')
		}
		staged << WorldFact{
			state: &WorldFactState{
				ref_val:    ref
				has_pose_v: true
				pose_val:   pose
				obs_at:     at
				qual_val:   quality.valid()
			}
		}
	}
	if wm.state.facts.len + new_facts > wm.state.cfg.max_facts {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'world facts exceed max_facts')
	}
	next_rev := wm.state.rev.next() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'world revision overflow')
	}
	for i := 0; i < staged.len; i++ {
		eid := staged[i].entity_id()
		idx := find_fact_index(wm.state.facts, eid)
		if idx >= 0 {
			wm.state.facts[idx].destroy()
			wm.state.facts[idx] = staged[i]
		} else {
			wm.state.facts << staged[i]
		}
		remove_missing_id(mut wm.state.missing, eid)
	}
	staged_ok = true
	wm.state.scene_rev = snap.revision()
	wm.state.rev = next_rev
	return wm.state.rev
}

// record_observed_fact records a verified static or sensor-observed WorldFact (rejecting probabilistic origins).
pub fn (mut wm WorldModel) record_observed_fact(spec WorldFactSpec, now provenance.SampleTime) !state.Revision {
	spec.validate()!
	if wm.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world model')
	}
	wm.state.mtx.lock()
	defer {
		wm.state.mtx.unlock()
	}
	check_observation_freshness(wm.state.cfg, spec.observed_at, now)!
	idx := find_fact_index(wm.state.facts, spec.entity.entity_id)
	if idx < 0 && wm.state.facts.len >= wm.state.cfg.max_facts {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'world facts exceed max_facts')
	}
	next_rev := wm.state.rev.next() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'world revision overflow')
	}
	ref := new_entity_ref(spec.entity)!
	fact := WorldFact{
		state: &WorldFactState{
			ref_val:    ref
			has_pose_v: spec.has_pose
			pose_val:   spec.pose
			has_bnd_v:  spec.has_bounds
			bounds_val: spec.bounds
			obs_at:     spec.observed_at
			qual_val:   spec.quality
		}
	}
	if idx >= 0 {
		wm.state.facts[idx].destroy()
		wm.state.facts[idx] = fact
	} else {
		wm.state.facts << fact
	}
	remove_missing_id(mut wm.state.missing, spec.entity.entity_id)
	wm.state.rev = next_rev
	return wm.state.rev
}

// ingest_perception_report imports probabilistic detections (keyed by Detection.detection_id()) strictly into estimates, never into facts.
pub fn (mut wm WorldModel) ingest_perception_report(report &perception.PerceptionReport, now provenance.SampleTime) !state.Revision {
	if wm.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world model')
	}
	if report == unsafe { nil } || !report.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid perception report')
	}
	wm.state.mtx.lock()
	defer {
		wm.state.mtx.unlock()
	}
	obs_at := report.observed_at()
	check_observation_freshness(wm.state.cfg, obs_at, now)!
	det_cnt := report.detection_count()
	mut staged := []WorldEstimate{cap: det_cnt}
	unsafe { staged.flags.set(.noslices) }
	mut staged_ok := false
	defer {
		if !staged_ok {
			for i := 0; i < staged.len; i++ {
				staged[i].destroy()
			}
		}
		unsafe { staged.free() }
	}
	mut new_ests := 0
	src_name := if report.model_name() != '' { report.model_name() } else { 'perception' }
	for i := 0; i < det_cnt; i++ {
		mut det := report.detection_at(i)!
		if find_estimate_index(wm.state.estimates, det.detection_id()) < 0 {
			new_ests++
		}
		ref := new_entity_ref(EntityRefSpec{
			entity_id:         det.detection_id()
			frame:             det.frame()
			origin:            .perception_probabilistic_estimate
			provenance_source: src_name
			model_digest:      report.model_digest()
		}) or {
			det.destroy()
			return err
		}
		est := WorldEstimate{
			state: &WorldEstimateState{
				ref_val:    ref
				label_val:  clone_owned_str(det.label())
				conf_val:   det.confidence()
				has_bnd_v:  true
				bounds_val: det.bounds()
				obs_at:     obs_at
				qual_val:   det.quality()
				drift_val:  report.drift()
			}
		}
		det.destroy()
		staged << est
	}
	if wm.state.estimates.len + new_ests > wm.state.cfg.max_estimates {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'world estimates exceed max_estimates')
	}
	next_rev := wm.state.rev.next() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'world revision overflow')
	}
	for i := 0; i < staged.len; i++ {
		eid := staged[i].entity_id()
		idx := find_estimate_index(wm.state.estimates, eid)
		if idx >= 0 {
			wm.state.estimates[idx].destroy()
			wm.state.estimates[idx] = staged[i]
		} else {
			wm.state.estimates << staged[i]
		}
	}
	staged_ok = true
	wm.state.rev = next_rev
	return wm.state.rev
}

// update_localization records the latest robot LocalizationStatus in wm's clock domain.
pub fn (mut wm WorldModel) update_localization(status &localization.LocalizationStatus) !state.Revision {
	if wm.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world model')
	}
	if status == unsafe { nil } || !status.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid localization status')
	}
	wm.state.mtx.lock()
	defer {
		wm.state.mtx.unlock()
	}
	obs_at := status.observed_at()
	if obs_at.is_valid() {
		check_world_clock_domain(wm.state.cfg, obs_at)!
		if wm.state.has_loc && wm.state.loc.observed_at().is_valid() {
			cmp := obs_at.compare_in_domain(wm.state.loc.observed_at()) or {
				errors.destroy_error(err)
				return errors.new_literal(err_clock_domain_mismatch, .conflict, 'localization clock domain mismatch')
			}
			if cmp < 0 {
				return errors.new_literal(err_invalid_input, .invalid_input, 'localization timestamp regression rejected')
			}
		}
	}
	next_rev := wm.state.rev.next() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'world revision overflow')
	}
	cloned := status.clone()
	if wm.state.has_loc {
		wm.state.loc.destroy()
	}
	wm.state.loc = cloned
	wm.state.has_loc = true
	wm.state.rev = next_rev
	return wm.state.rev
}

// mark_entity_missing explicitly records entity_id as absent at timestamp at without synthesizing a pose.
pub fn (mut wm WorldModel) mark_entity_missing(entity_id string, at provenance.SampleTime) !state.Revision {
	if wm.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world model')
	}
	if entity_id == '' || !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid missing entity input')
	}
	wm.state.mtx.lock()
	defer {
		wm.state.mtx.unlock()
	}
	check_world_clock_domain(wm.state.cfg, at)!
	mut already_missing := false
	for i := 0; i < wm.state.missing.len; i++ {
		if wm.state.missing[i] == entity_id {
			already_missing = true
			break
		}
	}
	if !already_missing && wm.state.missing.len >= wm.state.cfg.max_missing {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'missing entities exceed max_missing')
	}
	next_rev := wm.state.rev.next() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_input, .invalid_input, 'world revision overflow')
	}
	if !already_missing {
		wm.state.missing << entity_id.clone()
	}
	wm.state.rev = next_rev
	return wm.state.rev
}

// revision returns wm's current monotonic state.Revision.
pub fn (mut wm WorldModel) revision() state.Revision {
	if wm.state == unsafe { nil } {
		return state.Revision{}
	}
	wm.state.mtx.lock()
	rev := wm.state.rev
	wm.state.mtx.unlock()
	return rev
}

fn append_u32_le(mut buf []u8, v u32) {
	buf << u8(v & 0xff)
	buf << u8((v >> 8) & 0xff)
	buf << u8((v >> 16) & 0xff)
	buf << u8((v >> 24) & 0xff)
}

fn append_u64_le(mut buf []u8, v u64) {
	buf << u8(v & 0xff)
	buf << u8((v >> 8) & 0xff)
	buf << u8((v >> 16) & 0xff)
	buf << u8((v >> 24) & 0xff)
	buf << u8((v >> 32) & 0xff)
	buf << u8((v >> 40) & 0xff)
	buf << u8((v >> 48) & 0xff)
	buf << u8((v >> 56) & 0xff)
}

fn append_str_len(mut buf []u8, s string) {
	append_u32_le(mut buf, u32(s.len))
	for i := 0; i < s.len; i++ {
		buf << s[i]
	}
}

fn append_f64_le(mut buf []u8, v f64) {
	norm := if v == 0.0 { 0.0 } else { v }
	append_u64_le(mut buf, math.f64_bits(norm))
}

fn append_frame_name(mut buf []u8, f spatial.FrameId) {
	fname := f.name()
	append_str_len(mut buf, fname)
	if fname != '' {
		unsafe { fname.free() }
	}
}

fn append_pose_le(mut buf []u8, p spatial.Pose) {
	append_frame_name(mut buf, p.frame())
	pos := p.position()
	rot := p.orientation()
	append_f64_le(mut buf, pos.x())
	append_f64_le(mut buf, pos.y())
	append_f64_le(mut buf, pos.z())
	append_f64_le(mut buf, rot.w())
	append_f64_le(mut buf, rot.x())
	append_f64_le(mut buf, rot.y())
	append_f64_le(mut buf, rot.z())
}

fn append_bounds_le(mut buf []u8, b geometry.Bounds3) {
	append_f64_le(mut buf, b.min_x())
	append_f64_le(mut buf, b.min_y())
	append_f64_le(mut buf, b.min_z())
	append_f64_le(mut buf, b.max_x())
	append_f64_le(mut buf, b.max_y())
	append_f64_le(mut buf, b.max_z())
}

fn append_quality_le(mut buf []u8, q quality.Quality) {
	append_u32_le(mut buf, u32(q.status()))
	append_u32_le(mut buf, u32(q.reason()))
	append_u32_le(mut buf, q.flags())
}

fn append_sample_time(mut buf []u8, t provenance.SampleTime) {
	append_u32_le(mut buf, u32(t.domain()))
	append_u64_le(mut buf, t.domain_id())
	if ns := t.monotonic_ns() {
		buf << u8(1)
		append_u64_le(mut buf, ns)
	} else {
		buf << u8(0)
		append_u64_le(mut buf, 0)
	}
	if wt := t.wall() {
		buf << u8(1)
		append_u64_le(mut buf, u64(wt.unix_seconds()))
		append_u32_le(mut buf, u32(wt.nanoseconds()))
	} else {
		buf << u8(0)
		append_u64_le(mut buf, 0)
		append_u32_le(mut buf, 0)
	}
}

fn world_checked_add(a int, b int) !int {
	if a < 0 || b < 0 || a > max_int - b {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'world snapshot digest buffer overflow')
	}
	return a + b
}

fn world_frame_name_bytes(f spatial.FrameId) int {
	fname := f.name()
	n := fname.len
	if fname != '' {
		unsafe { fname.free() }
	}
	return 4 + n
}

fn world_pose_bytes(p spatial.Pose) int {
	return world_frame_name_bytes(p.frame()) + 56
}

// snapshot captures an immutable digested WorldSnapshot at timestamp now.
pub fn (mut wm WorldModel) snapshot(now provenance.SampleTime) !WorldSnapshot {
	if wm.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized world model')
	}
	wm.state.mtx.lock()
	defer {
		wm.state.mtx.unlock()
	}
	check_world_clock_domain(wm.state.cfg, now)!

	mut loc_stale := false
	if wm.state.has_loc && (wm.state.loc.state() == .tracking
		|| wm.state.loc.state() == .degraded) {
		if wm.state.loc.observed_at().is_valid() {
			if age := wm.state.loc.observed_at().age_at(now) {
				if i64(age) > i64(wm.state.cfg.max_observation_age) {
					loc_stale = true
				}
			} else {
				errors.destroy_error(err)
				loc_stale = true
			}
		} else {
			loc_stale = true
		}
	}

	tag := 'robotics.world.snapshot.v1'
	// Exact checked preimage capacity:
	// tag + world_id(4+len) + root_frame + convention(4) + rev(8) + scene_rev(8) + now(34) + facts_len(4)
	mut buf_cap := world_checked_add(tag.len, 4)!
	buf_cap = world_checked_add(buf_cap, wm.state.cfg.world_id.len)!
	buf_cap = world_checked_add(buf_cap, world_frame_name_bytes(wm.state.cfg.root_frame))!
	buf_cap = world_checked_add(buf_cap, 4 + 8 + 8 + 34 + 4)!
	for i := 0; i < wm.state.facts.len; i++ {
		f := wm.state.facts[i].state
		buf_cap = world_checked_add(buf_cap, 4)!
		buf_cap = world_checked_add(buf_cap, f.ref_val.entity_id().len)!
		buf_cap = world_checked_add(buf_cap, world_frame_name_bytes(f.ref_val.frame()))!
		// origin(4) + has_pose(1) + has_bnd(1) + quality(12) + obs_at(34) = 52
		buf_cap = world_checked_add(buf_cap, 52)!
		if f.has_pose_v {
			buf_cap = world_checked_add(buf_cap, world_pose_bytes(f.pose_val))!
		}
		if f.has_bnd_v {
			buf_cap = world_checked_add(buf_cap, 48)!
		}
	}
	buf_cap = world_checked_add(buf_cap, 4)!
	for i := 0; i < wm.state.estimates.len; i++ {
		e := wm.state.estimates[i].state
		buf_cap = world_checked_add(buf_cap, 4)!
		buf_cap = world_checked_add(buf_cap, e.ref_val.entity_id().len)!
		buf_cap = world_checked_add(buf_cap, world_frame_name_bytes(e.ref_val.frame()))!
		buf_cap = world_checked_add(buf_cap, 4)!
		buf_cap = world_checked_add(buf_cap, e.label_val.len)!
		// conf(8) + has_bnd(1) + quality(12) + drift(4) + obs_at(34) = 59
		buf_cap = world_checked_add(buf_cap, 59)!
		if e.has_bnd_v {
			buf_cap = world_checked_add(buf_cap, 48)!
		}
	}
	buf_cap = world_checked_add(buf_cap, 4)!
	for i := 0; i < wm.state.missing.len; i++ {
		buf_cap = world_checked_add(buf_cap, 4)!
		buf_cap = world_checked_add(buf_cap, wm.state.missing[i].len)!
	}
	buf_cap = world_checked_add(buf_cap, 1)!
	if wm.state.has_loc {
		// eff_loc_state(4) + loc_stale(1) + has_pose(1)
		buf_cap = world_checked_add(buf_cap, 6)!
		if lp := wm.state.loc.pose() {
			buf_cap = world_checked_add(buf_cap, world_pose_bytes(lp))!
		}
	}
	mut buf := []u8{cap: buf_cap}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	for i := 0; i < tag.len; i++ {
		buf << tag[i]
	}
	append_str_len(mut buf, wm.state.cfg.world_id)
	append_frame_name(mut buf, wm.state.cfg.root_frame)
	append_u32_le(mut buf, u32(wm.state.cfg.convention))
	append_u64_le(mut buf, wm.state.rev.value())
	append_u64_le(mut buf, wm.state.scene_rev.value())
	append_sample_time(mut buf, now)
	append_u32_le(mut buf, u32(wm.state.facts.len))
	for i := 0; i < wm.state.facts.len; i++ {
		f := wm.state.facts[i].state
		append_str_len(mut buf, f.ref_val.entity_id())
		append_frame_name(mut buf, f.ref_val.frame())
		append_u32_le(mut buf, u32(f.ref_val.origin()))
		if f.has_pose_v {
			buf << u8(1)
			append_pose_le(mut buf, f.pose_val)
		} else {
			buf << u8(0)
		}
		if f.has_bnd_v {
			buf << u8(1)
			append_bounds_le(mut buf, f.bounds_val)
		} else {
			buf << u8(0)
		}
		append_quality_le(mut buf, f.qual_val)
		append_sample_time(mut buf, f.obs_at)
	}
	append_u32_le(mut buf, u32(wm.state.estimates.len))
	for i := 0; i < wm.state.estimates.len; i++ {
		e := wm.state.estimates[i].state
		append_str_len(mut buf, e.ref_val.entity_id())
		append_frame_name(mut buf, e.ref_val.frame())
		append_str_len(mut buf, e.label_val)
		append_f64_le(mut buf, e.conf_val)
		if e.has_bnd_v {
			buf << u8(1)
			append_bounds_le(mut buf, e.bounds_val)
		} else {
			buf << u8(0)
		}
		append_quality_le(mut buf, e.qual_val)
		append_u32_le(mut buf, u32(e.drift_val))
		append_sample_time(mut buf, e.obs_at)
	}
	append_u32_le(mut buf, u32(wm.state.missing.len))
	for i := 0; i < wm.state.missing.len; i++ {
		append_str_len(mut buf, wm.state.missing[i])
	}
	buf << if wm.state.has_loc { u8(1) } else { u8(0) }
	if wm.state.has_loc {
		eff_loc_state := if loc_stale {
			localization.LocalizationState.stale
		} else {
			wm.state.loc.state()
		}
		append_u32_le(mut buf, u32(eff_loc_state))
		buf << if loc_stale { u8(1) } else { u8(0) }
		if lp := wm.state.loc.pose() {
			buf << u8(1)
			append_pose_le(mut buf, lp)
		} else {
			buf << u8(0)
		}
	}
	dig := inspect.sha256_bytes(buf)

	mut snap_facts := []WorldFact{cap: wm.state.facts.len}
	mut snap_ests := []WorldEstimate{cap: wm.state.estimates.len}
	mut snap_missing := []string{cap: wm.state.missing.len}
	unsafe {
		snap_facts.flags.set(.noslices)
		snap_ests.flags.set(.noslices)
		snap_missing.flags.set(.noslices)
	}
	for i := 0; i < wm.state.facts.len; i++ {
		snap_facts << clone_fact_owned(&wm.state.facts[i])
	}
	for i := 0; i < wm.state.estimates.len; i++ {
		snap_ests << clone_estimate_owned(&wm.state.estimates[i])
	}
	for i := 0; i < wm.state.missing.len; i++ {
		snap_missing << clone_owned_str(wm.state.missing[i])
	}
	snap_loc := if wm.state.has_loc {
		wm.state.loc.clone()
	} else {
		localization.LocalizationStatus{}
	}
	return WorldSnapshot{
		state: &WorldSnapshotState{
			world_id_val:      wm.state.cfg.world_id.clone()
			root_val:          wm.state.cfg.root_frame
			conv_val:          wm.state.cfg.convention
			rev_val:           wm.state.rev
			scene_rev:         wm.state.scene_rev
			snap_at:           now
			digest_val:        dig
			has_loc:           wm.state.has_loc
			loc_stale_at_snap: loc_stale
			loc_status:        snap_loc
			obs:               ObservationSet{
				initialized: true
				facts:       snap_facts
				estimates:   snap_ests
				missing_ids: snap_missing
			}
		}
	}
}

fn destroy_world_state(mut st WorldState) {
	if st.has_loc {
		st.loc.destroy()
	}
	for i := 0; i < st.facts.len; i++ {
		st.facts[i].destroy()
	}
	for i := 0; i < st.estimates.len; i++ {
		st.estimates[i].destroy()
	}
	unsafe {
		st.facts.free()
		st.estimates.free()
		st.missing.free()
	}
	if st.cfg.world_id != '' {
		unsafe { st.cfg.world_id.free() }
	}
	st.mtx.destroy()
}

// destroy releases all world state, owned config strings, mutex, and heap state idempotently under -gc none.
pub fn (mut wm WorldModel) destroy() {
	if wm.state == unsafe { nil } {
		return
	}
	wm.state.mtx.lock()
	wm.state.mtx.unlock()
	destroy_world_state(mut wm.state)
	unsafe { free(wm.state) }
	wm.state = unsafe { nil }
}
