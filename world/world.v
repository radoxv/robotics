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

// EntityRef is an owned entity identity and provenance reference.
// Call destroy() idempotently under -gc none.
pub struct EntityRef {
mut:
	id_val      string
	frame_val   spatial.FrameId
	origin_val  EntityOrigin
	source_val  string
	node_id_val string
	digest_val  inspect.Digest
	initialized bool
}

// new_entity_ref validates spec and clones its owned strings.
pub fn new_entity_ref(spec EntityRefSpec) !EntityRef {
	spec.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether er is initialized and not destroyed.
pub fn (er &EntityRef) is_valid() bool {
	return er.initialized
}

// entity_id returns a borrowed view of er's entity identifier.
pub fn (er &EntityRef) entity_id() string {
	return er.id_val
}

// frame returns er's coordinate FrameId.
pub fn (er &EntityRef) frame() spatial.FrameId {
	return er.frame_val
}

// origin returns er's EntityOrigin.
pub fn (er &EntityRef) origin() EntityOrigin {
	return er.origin_val
}

// provenance_source returns a borrowed view of er's provenance source.
pub fn (er &EntityRef) provenance_source() string {
	return er.source_val
}

// clone returns an independent owned copy of er.
pub fn (er &EntityRef) clone() EntityRef {
	return EntityRef{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut er EntityRef) destroy() {
	if !er.initialized {
		return
	}
	er.initialized = false
	if er.id_val != '' {
		unsafe { er.id_val.free() }
	}
	if er.source_val != '' {
		unsafe { er.source_val.free() }
	}
	if er.node_id_val != '' {
		unsafe { er.node_id_val.free() }
	}
	er = EntityRef{}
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

// WorldFact is an owned static or observed factual world entry (never a probabilistic perception guess).
// Call destroy() idempotently under -gc none.
pub struct WorldFact {
mut:
	ref_val     EntityRef
	has_pose_v  bool
	pose_val    spatial.Pose
	has_bnd_v   bool
	bounds_val  geometry.Bounds3
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	initialized bool
}

// is_valid reports whether f is initialized and not destroyed.
pub fn (f &WorldFact) is_valid() bool {
	return f.initialized
}

// entity_id returns a borrowed view of f's entity identifier.
pub fn (f &WorldFact) entity_id() string {
	return f.ref_val.entity_id()
}

// origin returns f's EntityOrigin.
pub fn (f &WorldFact) origin() EntityOrigin {
	return f.ref_val.origin()
}

// frame returns f's coordinate FrameId.
pub fn (f &WorldFact) frame() spatial.FrameId {
	return f.ref_val.frame()
}

// pose returns f's spatial.Pose, or none when absent.
pub fn (f &WorldFact) pose() ?spatial.Pose {
	if !f.initialized || !f.has_pose_v {
		return none
	}
	return f.pose_val
}

// bounds returns f's 3D Bounds3, or none when absent.
pub fn (f &WorldFact) bounds() ?geometry.Bounds3 {
	if !f.initialized || !f.has_bnd_v {
		return none
	}
	return f.bounds_val
}

// observed_at returns f's SampleTime.
pub fn (f &WorldFact) observed_at() provenance.SampleTime {
	return f.obs_at
}

// quality returns f's Quality.
pub fn (f &WorldFact) quality() quality.Quality {
	return f.qual_val
}

// clone returns an independent owned copy of f.
pub fn (f &WorldFact) clone() WorldFact {
	return WorldFact{}
}

// destroy releases f's EntityRef idempotently under -gc none.
pub fn (mut f WorldFact) destroy() {
	if !f.initialized {
		return
	}
	f.initialized = false
	f.ref_val.destroy()
	f = WorldFact{}
}

// WorldEstimate is an owned probabilistic world estimate strictly separated from WorldFacts.
// Call destroy() idempotently under -gc none.
pub struct WorldEstimate {
mut:
	ref_val     EntityRef
	label_val   string
	conf_val    f64
	has_bnd_v   bool
	bounds_val  geometry.Bounds3
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	drift_val   perception.DriftStatus
	initialized bool
}

// is_valid reports whether e is initialized and not destroyed.
pub fn (e &WorldEstimate) is_valid() bool {
	return e.initialized
}

// entity_id returns a borrowed view of e's entity identifier.
pub fn (e &WorldEstimate) entity_id() string {
	return e.ref_val.entity_id()
}

// label returns a borrowed view of e's probabilistic class label.
pub fn (e &WorldEstimate) label() string {
	return e.label_val
}

// confidence returns e's confidence score in [0, 1].
pub fn (e &WorldEstimate) confidence() f64 {
	return e.conf_val
}

// drift returns e's DriftStatus.
pub fn (e &WorldEstimate) drift() perception.DriftStatus {
	return e.drift_val
}

// frame returns e's coordinate FrameId.
pub fn (e &WorldEstimate) frame() spatial.FrameId {
	return e.ref_val.frame()
}

// bounds returns e's estimated 3D Bounds3, or none when absent.
pub fn (e &WorldEstimate) bounds() ?geometry.Bounds3 {
	if !e.initialized || !e.has_bnd_v {
		return none
	}
	return e.bounds_val
}

// observed_at returns e's SampleTime.
pub fn (e &WorldEstimate) observed_at() provenance.SampleTime {
	return e.obs_at
}

// quality returns e's observation Quality.
pub fn (e &WorldEstimate) quality() quality.Quality {
	return e.qual_val
}

// clone returns an independent owned copy of e.
pub fn (e &WorldEstimate) clone() WorldEstimate {
	return WorldEstimate{}
}

// destroy releases owned EntityRef and strings idempotently under -gc none.
pub fn (mut e WorldEstimate) destroy() {
	if !e.initialized {
		return
	}
	e.initialized = false
	e.ref_val.destroy()
	if e.label_val != '' {
		unsafe { e.label_val.free() }
	}
	e = WorldEstimate{}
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

// WorldSnapshot is an immutable, digested, clock-domain- and convention-consistent world state snapshot.
// Single owner; call destroy() idempotently under -gc none.
pub struct WorldSnapshot {
mut:
	world_id_val string
	root_val     spatial.FrameId
	conv_val     robotics.Convention
	rev_val      state.Revision
	scene_rev    state.Revision
	snap_at      provenance.SampleTime
	digest_val   inspect.Digest
	has_loc      bool
	initialized  bool
	loc_status   localization.LocalizationStatus
	obs          ObservationSet
}

// is_valid reports whether ws is initialized and not destroyed.
pub fn (ws &WorldSnapshot) is_valid() bool {
	return ws.initialized
}

// world_id returns a borrowed view of ws's world identifier.
pub fn (ws &WorldSnapshot) world_id() string {
	return ws.world_id_val
}

// convention returns ws's physical coordinate-axis Convention.
pub fn (ws &WorldSnapshot) convention() robotics.Convention {
	return ws.conv_val
}

// revision returns ws's monotonic state.Revision.
pub fn (ws &WorldSnapshot) revision() state.Revision {
	return ws.rev_val
}

// scene_revision returns the SceneSnapshot revision captured in ws.
pub fn (ws &WorldSnapshot) scene_revision() state.Revision {
	return ws.scene_rev
}

// snapshot_at returns ws's SampleTime.
pub fn (ws &WorldSnapshot) snapshot_at() provenance.SampleTime {
	return ws.snap_at
}

// digest returns ws's deterministic SHA-256 Digest.
pub fn (ws &WorldSnapshot) digest() inspect.Digest {
	return ws.digest_val
}

// fact_count returns the number of factual entries in ws.
pub fn (ws &WorldSnapshot) fact_count() int {
	return ws.obs.fact_count()
}

// estimate_count returns the number of probabilistic estimate entries in ws.
pub fn (ws &WorldSnapshot) estimate_count() int {
	return ws.obs.estimate_count()
}

// missing_count returns the number of explicitly missing entity IDs in ws.
pub fn (ws &WorldSnapshot) missing_count() int {
	return ws.obs.missing_count()
}

// localization_state returns the robot LocalizationState captured in ws (.unknown if absent).
pub fn (ws &WorldSnapshot) localization_state() localization.LocalizationState {
	if !ws.initialized || !ws.has_loc {
		return .unknown
	}
	return ws.loc_status.state()
}

// find_fact returns an owned clone of the WorldFact with entity_id, or none if absent.
pub fn (ws &WorldSnapshot) find_fact(entity_id string) ?WorldFact {
	_ = entity_id
	return none
}

// find_estimate returns an owned clone of the WorldEstimate with entity_id, or none if absent.
pub fn (ws &WorldSnapshot) find_estimate(entity_id string) ?WorldEstimate {
	_ = entity_id
	return none
}

// fact_at returns an independent owned clone of the WorldFact at index.
pub fn (ws &WorldSnapshot) fact_at(index int) !WorldFact {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// estimate_at returns an independent owned clone of the WorldEstimate at index.
pub fn (ws &WorldSnapshot) estimate_at(index int) !WorldEstimate {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// missing_at returns a borrowed view of the explicitly missing entity ID at index, or none if out of bounds.
pub fn (ws &WorldSnapshot) missing_at(index int) ?string {
	if !ws.initialized || index < 0 || index >= ws.obs.missing_ids.len {
		return none
	}
	return ws.obs.missing_ids[index]
}

// is_fresh_at reports whether ws is within max_age at now in the same clock domain.
pub fn (ws &WorldSnapshot) is_fresh_at(now provenance.SampleTime, max_age time.Duration) !bool {
	_ = now
	_ = max_age
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// destroy releases owned observations, localization status, and strings idempotently under -gc none.
pub fn (mut ws WorldSnapshot) destroy() {
	if !ws.initialized {
		return
	}
	ws.initialized = false
	ws.obs.destroy()
	if ws.has_loc {
		ws.loc_status.destroy()
	}
	if ws.world_id_val != '' {
		unsafe { ws.world_id_val.free() }
	}
	ws = WorldSnapshot{}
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
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether wm is initialized and not destroyed.
pub fn (wm &WorldModel) is_valid() bool {
	return wm.state != unsafe { nil }
}

// sync_scene_snapshot imports static scene nodes as .scene_static_fact entries (rejecting convention mismatch) without touching estimates.
pub fn (mut wm WorldModel) sync_scene_snapshot(snap &scene.SceneSnapshot, at provenance.SampleTime) !state.Revision {
	_ = snap
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// record_observed_fact records a verified static or sensor-observed WorldFact (rejecting probabilistic origins).
pub fn (mut wm WorldModel) record_observed_fact(spec WorldFactSpec, now provenance.SampleTime) !state.Revision {
	spec.validate()!
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// ingest_perception_report imports probabilistic detections (keyed by Detection.detection_id()) strictly into estimates, never into facts.
pub fn (mut wm WorldModel) ingest_perception_report(report &perception.PerceptionReport, now provenance.SampleTime) !state.Revision {
	_ = report
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// update_localization records the latest robot LocalizationStatus in wm's clock domain.
pub fn (mut wm WorldModel) update_localization(status &localization.LocalizationStatus) !state.Revision {
	_ = status
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// mark_entity_missing explicitly records entity_id as absent at timestamp at without synthesizing a pose.
pub fn (mut wm WorldModel) mark_entity_missing(entity_id string, at provenance.SampleTime) !state.Revision {
	_ = entity_id
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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

// snapshot captures an immutable digested WorldSnapshot at timestamp now.
pub fn (mut wm WorldModel) snapshot(now provenance.SampleTime) !WorldSnapshot {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
