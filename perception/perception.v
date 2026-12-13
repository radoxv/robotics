// Module perception implements the V6 `robotics.perception` surface:
// probabilistic multimodal perception outputs (Detection, Segmentation,
// PerceptionReport, Analyzer) with ai.multimodal decompression-bomb guards,
// model digests, drift status, conservative quality non-upgrade, and zero
// physical authority.
// Layer 3: imports robotics, robotics.sensors.
module perception

import ai.multimodal
import base.context as bctx
import base.errors
import geometry
import geometry.spatial
import inspect
import math
import memory
import observations.provenance
import observations.quality
import robotics
import robotics.sensors
import time

// Disjoint stable error codes for module robotics.perception (220500..220599).
pub const err_invalid_config = 220501
pub const err_uninitialized = 220502
pub const err_invalid_input = 220503
pub const err_decompression_bomb = 220504
pub const err_stale_frame = 220505
pub const err_clock_domain_mismatch = 220506
pub const err_missing_model_digest = 220507
pub const err_quality_upgrade_forbidden = 220508
pub const err_limit_exceeded = 220509
pub const err_provider_failed = 220510
pub const err_canceled = 220511
pub const err_deadline_exceeded = 220512
pub const err_buffer_too_small = 220513
pub const err_not_implemented = 220599

// grants_physical_authority reports whether probabilistic perception grants physical authority (always false).
pub fn grants_physical_authority() bool {
	return false
}

// produces_deterministic_ground_truth reports whether perception yields deterministic ground truth (always false).
pub fn produces_deterministic_ground_truth() bool {
	return false
}

// DriftStatus reports observed model/input distribution drift. Zero value .unset fails closed.
pub enum DriftStatus {
	unset
	nominal
	drifted
	unknown
}

// PerceptionPolicy bounds confidence thresholds, detection/mask ceilings, freshness, and media limits.
// Zero value fails validate().
pub struct PerceptionPolicy {
pub:
	min_confidence       f64
	max_detections       int
	max_mask_bytes       int
	max_frame_age        time.Duration
	media_limits         multimodal.MediaLimits
	require_model_digest bool
}

// validate enforces min_confidence in (0, 1], positive limits, non-negative age, and valid MediaLimits.
pub fn (p PerceptionPolicy) validate() ! {
	if !math.is_finite(p.min_confidence) || p.min_confidence <= 0.0 || p.min_confidence > 1.0
		|| p.max_detections <= 0 || p.max_mask_bytes <= 0 || i64(p.max_frame_age) < 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid perception policy')
	}
	p.media_limits.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid multimodal media limits')
	}
}

// DetectionSpec supplies borrowed fields to construct a validated Detection.
pub struct DetectionSpec {
pub:
	detection_id     string
	label            string
	confidence       f64
	bounds           geometry.Bounds3
	frame            spatial.FrameId
	source_sensor_id string
	is_unknown       bool
	quality          quality.Quality
}

// validate enforces non-empty detection_id/label/source, finite confidence in [0, 1], valid bounds/frame/quality.
pub fn (d DetectionSpec) validate() ! {
	if d.detection_id == '' || d.label == '' || !math.is_finite(d.confidence)
		|| d.confidence < 0.0 || d.confidence > 1.0 || !d.bounds.is_valid()
		|| !d.frame.is_valid() || d.source_sensor_id == '' || !d.quality.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid detection spec')
	}
}

// Detection is an owned probabilistic object detection bound to its sensor source and frame.
// Call destroy() idempotently under -gc none.
pub struct Detection {
mut:
	det_id_val  string
	label_val   string
	conf_val    f64
	bounds_val  geometry.Bounds3
	frame_val   spatial.FrameId
	source_val  string
	unknown_val bool
	qual_val    quality.Quality
	initialized bool
}

// new_detection validates spec and clones its owned strings.
pub fn new_detection(spec DetectionSpec) !Detection {
	spec.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether d is initialized and not destroyed.
pub fn (d &Detection) is_valid() bool {
	return d.initialized
}

// detection_id returns a borrowed view of d's unique detection identifier.
pub fn (d &Detection) detection_id() string {
	return d.det_id_val
}

// label returns a borrowed view of d's class label.
pub fn (d &Detection) label() string {
	return d.label_val
}

// confidence returns d's probabilistic confidence in [0, 1].
pub fn (d &Detection) confidence() f64 {
	return d.conf_val
}

// bounds returns d's 3D bounding box.
pub fn (d &Detection) bounds() geometry.Bounds3 {
	return d.bounds_val
}

// frame returns d's coordinate FrameId.
pub fn (d &Detection) frame() spatial.FrameId {
	return d.frame_val
}

// source_sensor_id returns a borrowed view of d's source sensor identifier.
pub fn (d &Detection) source_sensor_id() string {
	return d.source_val
}

// is_unknown reports whether d was classified as unknown / below confidence threshold.
pub fn (d &Detection) is_unknown() bool {
	return d.unknown_val
}

// quality returns d's observation Quality.
pub fn (d &Detection) quality() quality.Quality {
	return d.qual_val
}

// clone returns an independent owned copy of d.
pub fn (d &Detection) clone() Detection {
	return Detection{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut d Detection) destroy() {
	if !d.initialized {
		return
	}
	d.initialized = false
	if d.det_id_val != '' {
		unsafe { d.det_id_val.free() }
	}
	if d.label_val != '' {
		unsafe { d.label_val.free() }
	}
	if d.source_val != '' {
		unsafe { d.source_val.free() }
	}
	d = Detection{}
}

// SegmentationSpec supplies borrowed fields to construct a bounded Segmentation mask.
pub struct SegmentationSpec {
pub:
	frame            spatial.FrameId
	width            u32
	height           u32
	channels         u16
	class_count      u16
	unknown_class_id u16
	compressed_bytes u64
	data             []u8
}

// validate checks valid frame, positive dimensions, overflow-checked width * height * channels == data.len,
// and unknown_class_id < class_count.
pub fn (s SegmentationSpec) validate() ! {
	if !s.frame.is_valid() || s.width == 0 || s.height == 0 || s.channels == 0
		|| s.class_count == 0 || s.unknown_class_id >= s.class_count {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid segmentation spec')
	}
	pixels := memory.checked_mul_u64(u64(s.width), u64(s.height)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'segmentation pixel count overflow')
	}
	expected := memory.checked_mul_u64(pixels, u64(s.channels)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'segmentation byte size overflow')
	}
	if expected > u64(max_int) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'segmentation size exceeds max_int')
	}
	if u64(s.data.len) != expected {
		return errors.new_literal(err_invalid_input, .invalid_input, 'segmentation data length mismatch')
	}
}

// Segmentation is an owned, decompression-bomb-checked dense segmentation mask.
// Call destroy() idempotently under -gc none.
pub struct Segmentation {
mut:
	frame_val      spatial.FrameId
	width_val      u32
	height_val     u32
	channels_val   u16
	classes_val    u16
	unknown_id_val u16
	digest_val     inspect.Digest
	initialized    bool
	data           []u8
}

// new_segmentation validates dimensions, decompression-bomb ratio, and max_mask_bytes before cloning data.
pub fn new_segmentation(spec SegmentationSpec, policy PerceptionPolicy) !Segmentation {
	policy.validate()!
	_ = spec
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &Segmentation) is_valid() bool {
	return s.initialized
}

// frame returns s's coordinate FrameId.
pub fn (s &Segmentation) frame() spatial.FrameId {
	return s.frame_val
}

// width returns s's mask width in pixels.
pub fn (s &Segmentation) width() u32 {
	return s.width_val
}

// height returns s's mask height in pixels.
pub fn (s &Segmentation) height() u32 {
	return s.height_val
}

// data_len returns the byte length of s's segmentation mask.
pub fn (s &Segmentation) data_len() int {
	return s.data.len
}

// copy_data_into copies s's mask bytes into dst atomically, returning bytes written.
pub fn (s &Segmentation) copy_data_into(mut dst []u8) !int {
	_ = dst
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// digest returns s's SHA-256 Digest.
pub fn (s &Segmentation) digest() inspect.Digest {
	return s.digest_val
}

// clone returns an independent owned copy of s.
pub fn (s &Segmentation) clone() Segmentation {
	return Segmentation{}
}

// destroy releases owned mask bytes idempotently under -gc none.
pub fn (mut s Segmentation) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	unsafe { s.data.free() }
	s = Segmentation{}
}

// PerceptionOutputSpec supplies borrowed fields for provider-constructed PerceptionOutput.
pub struct PerceptionOutputSpec {
pub:
	model_name        string
	model_version     string
	model_digest      inspect.Digest
	modality          multimodal.Modality
	quality           quality.Quality
	drift             DriftStatus
	uncertainty_score f64
	detections        []DetectionSpec
	has_segmentation  bool
	segmentation      SegmentationSpec
}

// validate enforces non-empty model metadata, non-unset modality/drift, valid quality, uncertainty in [0, 1],
// and valid detections and optional segmentation.
pub fn (o PerceptionOutputSpec) validate() ! {
	if o.model_name == '' || o.model_version == '' || o.modality == .unset
		|| !o.quality.is_valid() || o.drift == .unset || !math.is_finite(o.uncertainty_score)
		|| o.uncertainty_score < 0.0 || o.uncertainty_score > 1.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid perception output spec')
	}
	for d in o.detections {
		d.validate()!
	}
	if o.has_segmentation {
		o.segmentation.validate()!
	}
}

// PerceptionOutput is an opaque owned payload returned by PerceptionProviderRef callbacks.
// Call destroy() idempotently under -gc none.
pub struct PerceptionOutput {
mut:
	model_name_val string
	model_ver_val  string
	digest_val     inspect.Digest
	modality_val   multimodal.Modality
	qual_val       quality.Quality
	drift_val      DriftStatus
	unc_score      f64
	has_seg        bool
	initialized    bool
	detections     []Detection
	seg            Segmentation
}

// new_perception_output constructs an owned PerceptionOutput for external PerceptionProviderRef callbacks.
pub fn new_perception_output(spec PerceptionOutputSpec, policy PerceptionPolicy) !PerceptionOutput {
	policy.validate()!
	_ = spec
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// destroy releases owned detections, segmentation, and strings idempotently under -gc none.
pub fn (mut o PerceptionOutput) destroy() {
	if !o.initialized {
		return
	}
	o.initialized = false
	for i := 0; i < o.detections.len; i++ {
		o.detections[i].destroy()
	}
	unsafe { o.detections.free() }
	if o.has_seg {
		o.seg.destroy()
	}
	if o.model_name_val != '' {
		unsafe { o.model_name_val.free() }
	}
	if o.model_ver_val != '' {
		unsafe { o.model_ver_val.free() }
	}
	o = PerceptionOutput{}
}

// PerceptionAnalyzeFn runs an external perception model on frame under policy, returning owned PerceptionOutput.
pub type PerceptionAnalyzeFn = fn (self voidptr, mut ctx bctx.Context, frame &sensors.CalibratedFrame, policy PerceptionPolicy) !PerceptionOutput

// PerceptionProviderRef is a borrowed external perception model vtable.
pub struct PerceptionProviderRef {
pub:
	self       voidptr
	analyze_fn PerceptionAnalyzeFn = unsafe { nil }
}

// validate rejects nil analyze_fn fail-closed.
pub fn (p PerceptionProviderRef) validate() ! {
	if p.analyze_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'perception provider analyze_fn is nil')
	}
}

// PerceptionReport is an owned, non-authoritative probabilistic perception result with model provenance and drift status.
// Call destroy() idempotently under -gc none.
pub struct PerceptionReport {
mut:
	model_name_val string
	model_ver_val  string
	digest_val     inspect.Digest
	modality_val   multimodal.Modality
	frame_val      spatial.FrameId
	obs_at         provenance.SampleTime
	qual_val       quality.Quality
	drift_val      DriftStatus
	unc_score      f64
	has_seg        bool
	initialized    bool
	detections     []Detection
	seg            Segmentation
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &PerceptionReport) is_valid() bool {
	return r.initialized
}

// model_name returns a borrowed view of r's model name.
pub fn (r &PerceptionReport) model_name() string {
	return r.model_name_val
}

// model_version returns a borrowed view of r's model version.
pub fn (r &PerceptionReport) model_version() string {
	return r.model_ver_val
}

// model_digest returns r's SHA-256 model Digest.
pub fn (r &PerceptionReport) model_digest() inspect.Digest {
	return r.digest_val
}

// source_frame returns r's sensor coordinate FrameId.
pub fn (r &PerceptionReport) source_frame() spatial.FrameId {
	return r.frame_val
}

// observed_at returns r's SampleTime inherited from the analyzed sensor frame.
pub fn (r &PerceptionReport) observed_at() provenance.SampleTime {
	return r.obs_at
}

// quality returns r's conservatively validated Quality.
pub fn (r &PerceptionReport) quality() quality.Quality {
	return r.qual_val
}

// drift returns r's observed DriftStatus.
pub fn (r &PerceptionReport) drift() DriftStatus {
	return r.drift_val
}

// uncertainty_score returns r's scalar uncertainty score in [0, 1].
pub fn (r &PerceptionReport) uncertainty_score() f64 {
	return r.unc_score
}

// detection_count returns the number of detections in r.
pub fn (r &PerceptionReport) detection_count() int {
	return r.detections.len
}

// detection_at returns an owned clone of the Detection at index.
pub fn (r &PerceptionReport) detection_at(index int) !Detection {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// has_segmentation reports whether r contains a Segmentation mask.
pub fn (r &PerceptionReport) has_segmentation() bool {
	return r.initialized && r.has_seg
}

// segmentation_clone returns an owned clone of r's Segmentation mask.
pub fn (r &PerceptionReport) segmentation_clone() !Segmentation {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// destroy releases owned detections, segmentation, and strings idempotently under -gc none.
pub fn (mut r PerceptionReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	for i := 0; i < r.detections.len; i++ {
		r.detections[i].destroy()
	}
	unsafe { r.detections.free() }
	if r.has_seg {
		r.seg.destroy()
	}
	if r.model_name_val != '' {
		unsafe { r.model_name_val.free() }
	}
	if r.model_ver_val != '' {
		unsafe { r.model_ver_val.free() }
	}
	r = PerceptionReport{}
}

// Analyzer enforces PerceptionPolicy, freshness, model digest, and quality non-upgrade over PerceptionProviderRef.
// Call destroy() idempotently under -gc none.
pub struct Analyzer {
mut:
	policy      PerceptionPolicy
	provider    PerceptionProviderRef
	initialized bool
}

// new_analyzer constructs a validated Analyzer over policy and provider.
pub fn new_analyzer(policy PerceptionPolicy, provider PerceptionProviderRef) !Analyzer {
	policy.validate()!
	provider.validate()!
	_ = robotics.version
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether a is initialized and not destroyed.
pub fn (a &Analyzer) is_valid() bool {
	return a.initialized
}

// analyze validates frame freshness and invokes the provider while enforcing quality non-upgrade and policy caps.
pub fn (a &Analyzer) analyze(mut ctx bctx.Context, frame &sensors.CalibratedFrame, now provenance.SampleTime) !PerceptionReport {
	_ = ctx
	_ = frame
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// destroy invalidates a idempotently under -gc none.
pub fn (mut a Analyzer) destroy() {
	a.initialized = false
	a = Analyzer{}
}
