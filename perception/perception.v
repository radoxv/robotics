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

struct DetectionState {
mut:
	det_id_val  string
	label_val   string
	conf_val    f64
	bounds_val  geometry.Bounds3
	frame_val   spatial.FrameId
	source_val  string
	unknown_val bool
	qual_val    quality.Quality
}

// Detection is an owned probabilistic object detection bound to its sensor source and frame.
// Call destroy() idempotently under -gc none.
pub struct Detection {
mut:
	state &DetectionState = unsafe { nil }
}

// new_detection validates spec and clones its owned strings.
pub fn new_detection(spec DetectionSpec) !Detection {
	spec.validate()!
	return Detection{
		state: &DetectionState{
			det_id_val:  spec.detection_id.clone()
			label_val:   spec.label.clone()
			conf_val:    spec.confidence
			bounds_val:  spec.bounds
			frame_val:   spec.frame
			source_val:  spec.source_sensor_id.clone()
			unknown_val: spec.is_unknown
			qual_val:    spec.quality
		}
	}
}

// is_valid reports whether d is initialized and not destroyed.
pub fn (d &Detection) is_valid() bool {
	return d.state != unsafe { nil }
}

// detection_id returns a borrowed view of d's unique detection identifier.
pub fn (d &Detection) detection_id() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.det_id_val
}

// label returns a borrowed view of d's class label.
pub fn (d &Detection) label() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.label_val
}

// confidence returns d's probabilistic confidence in [0, 1].
pub fn (d &Detection) confidence() f64 {
	if d.state == unsafe { nil } {
		return 0.0
	}
	return d.state.conf_val
}

// bounds returns d's 3D bounding box.
pub fn (d &Detection) bounds() geometry.Bounds3 {
	if d.state == unsafe { nil } {
		return geometry.Bounds3{}
	}
	return d.state.bounds_val
}

// frame returns d's coordinate FrameId.
pub fn (d &Detection) frame() spatial.FrameId {
	if d.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return d.state.frame_val
}

// source_sensor_id returns a borrowed view of d's source sensor identifier.
pub fn (d &Detection) source_sensor_id() string {
	if d.state == unsafe { nil } {
		return ''
	}
	return d.state.source_val
}

// is_unknown reports whether d was classified as unknown / below confidence threshold.
pub fn (d &Detection) is_unknown() bool {
	if d.state == unsafe { nil } {
		return false
	}
	return d.state.unknown_val
}

// quality returns d's observation Quality.
pub fn (d &Detection) quality() quality.Quality {
	if d.state == unsafe { nil } {
		return quality.Quality{}
	}
	return d.state.qual_val
}

// clone returns an independent owned copy of d.
pub fn (d &Detection) clone() Detection {
	if d.state == unsafe { nil } {
		return Detection{}
	}
	return Detection{
		state: &DetectionState{
			det_id_val:  d.state.det_id_val.clone()
			label_val:   d.state.label_val.clone()
			conf_val:    d.state.conf_val
			bounds_val:  d.state.bounds_val
			frame_val:   d.state.frame_val
			source_val:  d.state.source_val.clone()
			unknown_val: d.state.unknown_val
			qual_val:    d.state.qual_val
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut d Detection) destroy() {
	if d.state == unsafe { nil } {
		return
	}
	if d.state.det_id_val != '' {
		unsafe { d.state.det_id_val.free() }
	}
	if d.state.label_val != '' {
		unsafe { d.state.label_val.free() }
	}
	if d.state.source_val != '' {
		unsafe { d.state.source_val.free() }
	}
	unsafe { free(d.state) }
	d.state = unsafe { nil }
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

struct SegmentationState {
mut:
	frame_val      spatial.FrameId
	width_val      u32
	height_val     u32
	channels_val   u16
	classes_val    u16
	unknown_id_val u16
	digest_val     inspect.Digest
	data           []u8
}

// Segmentation is an owned, decompression-bomb-checked dense segmentation mask.
// Call destroy() idempotently under -gc none.
pub struct Segmentation {
mut:
	state &SegmentationState = unsafe { nil }
}

// new_segmentation validates dimensions, decompression-bomb ratio, and max_mask_bytes before cloning data.
pub fn new_segmentation(spec SegmentationSpec, policy PerceptionPolicy) !Segmentation {
	policy.validate()!
	spec.validate()!
	if spec.data.len > policy.max_mask_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'segmentation mask exceeds max_mask_bytes')
	}
	multimodal.check_decompression_bomb(spec.compressed_bytes, u64(spec.data.len), policy.media_limits) or {
		errors.destroy_error(err)
		return errors.new_literal(err_decompression_bomb, .limit_exceeded, 'segmentation mask failed decompression-bomb check')
	}
	mut copied := []u8{len: spec.data.len, cap: spec.data.len}
	unsafe { copied.flags.set(.noslices) }
	for i := 0; i < spec.data.len; i++ {
		copied[i] = spec.data[i]
	}
	dig := inspect.sha256_bytes(copied)
	return Segmentation{
		state: &SegmentationState{
			frame_val:      spec.frame
			width_val:      spec.width
			height_val:     spec.height
			channels_val:   spec.channels
			classes_val:    spec.class_count
			unknown_id_val: spec.unknown_class_id
			digest_val:     dig
			data:           copied
		}
	}
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &Segmentation) is_valid() bool {
	return s.state != unsafe { nil }
}

// frame returns s's coordinate FrameId.
pub fn (s &Segmentation) frame() spatial.FrameId {
	if s.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return s.state.frame_val
}

// width returns s's mask width in pixels.
pub fn (s &Segmentation) width() u32 {
	if s.state == unsafe { nil } {
		return 0
	}
	return s.state.width_val
}

// height returns s's mask height in pixels.
pub fn (s &Segmentation) height() u32 {
	if s.state == unsafe { nil } {
		return 0
	}
	return s.state.height_val
}

// data_len returns the byte length of s's segmentation mask.
pub fn (s &Segmentation) data_len() int {
	if s.state == unsafe { nil } {
		return 0
	}
	return s.state.data.len
}

// copy_data_into copies s's mask bytes into dst atomically, returning bytes written.
pub fn (s &Segmentation) copy_data_into(mut dst []u8) !int {
	if s.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized segmentation')
	}
	if dst.len < s.state.data.len {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for segmentation mask')
	}
	for i := 0; i < s.state.data.len; i++ {
		dst[i] = s.state.data[i]
	}
	return s.state.data.len
}

// digest returns s's SHA-256 Digest.
pub fn (s &Segmentation) digest() inspect.Digest {
	if s.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return s.state.digest_val
}

// clone returns an independent owned copy of s.
pub fn (s &Segmentation) clone() Segmentation {
	if s.state == unsafe { nil } {
		return Segmentation{}
	}
	mut copied := []u8{len: s.state.data.len, cap: s.state.data.len}
	unsafe { copied.flags.set(.noslices) }
	for i := 0; i < s.state.data.len; i++ {
		copied[i] = s.state.data[i]
	}
	return Segmentation{
		state: &SegmentationState{
			frame_val:      s.state.frame_val
			width_val:      s.state.width_val
			height_val:     s.state.height_val
			channels_val:   s.state.channels_val
			classes_val:    s.state.classes_val
			unknown_id_val: s.state.unknown_id_val
			digest_val:     s.state.digest_val
			data:           copied
		}
	}
}

// destroy releases owned mask bytes idempotently under -gc none.
pub fn (mut s Segmentation) destroy() {
	if s.state == unsafe { nil } {
		return
	}
	unsafe { s.state.data.free() }
	unsafe { free(s.state) }
	s.state = unsafe { nil }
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

struct PerceptionOutputState {
mut:
	model_name_val string
	model_ver_val  string
	digest_val     inspect.Digest
	modality_val   multimodal.Modality
	qual_val       quality.Quality
	drift_val      DriftStatus
	unc_score      f64
	has_seg        bool
	detections     []Detection
	seg            Segmentation
}

// PerceptionOutput is an opaque owned payload returned by PerceptionProviderRef callbacks.
// Call destroy() idempotently under -gc none.
pub struct PerceptionOutput {
mut:
	state &PerceptionOutputState = unsafe { nil }
}

// new_perception_output constructs an owned PerceptionOutput for external PerceptionProviderRef callbacks.
pub fn new_perception_output(spec PerceptionOutputSpec, policy PerceptionPolicy) !PerceptionOutput {
	policy.validate()!
	spec.validate()!
	if spec.detections.len > policy.max_detections {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'detections exceed max_detections')
	}
	mut dets := []Detection{cap: spec.detections.len}
	unsafe { dets.flags.set(.noslices) }
	mut seg := Segmentation{}
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < dets.len; i++ {
				dets[i].destroy()
			}
			unsafe { dets.free() }
			seg.destroy()
		}
	}
	for d in spec.detections {
		dets << new_detection(d)!
	}
	if spec.has_segmentation {
		seg = new_segmentation(spec.segmentation, policy)!
	}
	out := PerceptionOutput{
		state: &PerceptionOutputState{
			model_name_val: spec.model_name.clone()
			model_ver_val:  spec.model_version.clone()
			digest_val:     spec.model_digest
			modality_val:   spec.modality
			qual_val:       spec.quality
			drift_val:      spec.drift
			unc_score:      spec.uncertainty_score
			has_seg:        spec.has_segmentation
			detections:     dets
			seg:            seg
		}
	}
	ok = true
	return out
}

// destroy releases owned detections, segmentation, and strings idempotently under -gc none.
pub fn (mut o PerceptionOutput) destroy() {
	if o.state == unsafe { nil } {
		return
	}
	for i := 0; i < o.state.detections.len; i++ {
		o.state.detections[i].destroy()
	}
	unsafe { o.state.detections.free() }
	if o.state.has_seg {
		o.state.seg.destroy()
	}
	if o.state.model_name_val != '' {
		unsafe { o.state.model_name_val.free() }
	}
	if o.state.model_ver_val != '' {
		unsafe { o.state.model_ver_val.free() }
	}
	unsafe { free(o.state) }
	o.state = unsafe { nil }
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

struct PerceptionReportState {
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
	detections     []Detection
	seg            Segmentation
}

// PerceptionReport is an owned, non-authoritative probabilistic perception result with model provenance and drift status.
// Call destroy() idempotently under -gc none.
pub struct PerceptionReport {
mut:
	state &PerceptionReportState = unsafe { nil }
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &PerceptionReport) is_valid() bool {
	return r.state != unsafe { nil }
}

// model_name returns a borrowed view of r's model name.
pub fn (r &PerceptionReport) model_name() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.model_name_val
}

// model_version returns a borrowed view of r's model version.
pub fn (r &PerceptionReport) model_version() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.model_ver_val
}

// model_digest returns r's SHA-256 model Digest.
pub fn (r &PerceptionReport) model_digest() inspect.Digest {
	if r.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return r.state.digest_val
}

// source_frame returns r's sensor coordinate FrameId.
pub fn (r &PerceptionReport) source_frame() spatial.FrameId {
	if r.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return r.state.frame_val
}

// observed_at returns r's SampleTime inherited from the analyzed sensor frame.
pub fn (r &PerceptionReport) observed_at() provenance.SampleTime {
	if r.state == unsafe { nil } {
		return provenance.SampleTime{}
	}
	return r.state.obs_at
}

// quality returns r's conservatively validated Quality.
pub fn (r &PerceptionReport) quality() quality.Quality {
	if r.state == unsafe { nil } {
		return quality.Quality{}
	}
	return r.state.qual_val
}

// drift returns r's observed DriftStatus.
pub fn (r &PerceptionReport) drift() DriftStatus {
	if r.state == unsafe { nil } {
		return .unset
	}
	return r.state.drift_val
}

// uncertainty_score returns r's scalar uncertainty score in [0, 1].
pub fn (r &PerceptionReport) uncertainty_score() f64 {
	if r.state == unsafe { nil } {
		return 0.0
	}
	return r.state.unc_score
}

// detection_count returns the number of detections in r.
pub fn (r &PerceptionReport) detection_count() int {
	if r.state == unsafe { nil } {
		return 0
	}
	return r.state.detections.len
}

// detection_at returns an owned clone of the Detection at index.
pub fn (r &PerceptionReport) detection_at(index int) !Detection {
	if r.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized perception report')
	}
	if index < 0 || index >= r.state.detections.len {
		return errors.new_literal(err_invalid_input, .invalid_input, 'detection index out of bounds')
	}
	return r.state.detections[index].clone()
}

// has_segmentation reports whether r contains a Segmentation mask.
pub fn (r &PerceptionReport) has_segmentation() bool {
	return r.state != unsafe { nil } && r.state.has_seg
}

// segmentation_clone returns an owned clone of r's Segmentation mask.
pub fn (r &PerceptionReport) segmentation_clone() !Segmentation {
	if r.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized perception report')
	}
	if !r.state.has_seg {
		return errors.new_literal(err_invalid_input, .invalid_input, 'perception report has no segmentation')
	}
	return r.state.seg.clone()
}

// destroy releases owned detections, segmentation, and strings idempotently under -gc none.
pub fn (mut r PerceptionReport) destroy() {
	if r.state == unsafe { nil } {
		return
	}
	for i := 0; i < r.state.detections.len; i++ {
		r.state.detections[i].destroy()
	}
	unsafe { r.state.detections.free() }
	if r.state.has_seg {
		r.state.seg.destroy()
	}
	if r.state.model_name_val != '' {
		unsafe { r.state.model_name_val.free() }
	}
	if r.state.model_ver_val != '' {
		unsafe { r.state.model_ver_val.free() }
	}
	unsafe { free(r.state) }
	r.state = unsafe { nil }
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
	return Analyzer{
		policy:      policy
		provider:    provider
		initialized: true
	}
}

// is_valid reports whether a is initialized and not destroyed.
pub fn (a &Analyzer) is_valid() bool {
	return a.initialized
}

fn translate_ctx_error(err IError) IError {
	code := errors.code_of(err)
	errors.destroy_error(err)
	if code == bctx.err_deadline_exceeded {
		return errors.new_literal(err_deadline_exceeded, .timeout, 'perception context deadline exceeded')
	}
	return errors.new_literal(err_canceled, .canceled, 'perception context canceled')
}

fn copy_detection_owned(d &Detection) Detection {
	return d.clone()
}

// analyze validates frame freshness and invokes the provider while enforcing quality non-upgrade and policy caps.
pub fn (a &Analyzer) analyze(mut ctx bctx.Context, frame &sensors.CalibratedFrame, now provenance.SampleTime) !PerceptionReport {
	if !a.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized perception analyzer')
	}
	ctx.check() or {
		return translate_ctx_error(err)
	}
	if frame == unsafe { nil } || !frame.is_valid() || !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid calibrated frame or timestamp')
	}
	sf := frame.sensor_frame_ref()
	if !sf.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame')
	}
	obs_at := sf.observed_at()
	if !obs_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'frame and now clock domain mismatch')
	}
	cmp := obs_at.compare_in_domain(now) or {
		errors.destroy_error(err)
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'frame timestamp comparison failed')
	}
	if cmp > 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'frame observed_at is in the future')
	}
	age := obs_at.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return errors.new_literal(err_stale_frame, .timeout, 'input frame exceeds max_frame_age')
		}
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'failed to compute frame age')
	}
	if i64(age) > i64(a.policy.max_frame_age) {
		return errors.new_literal(err_stale_frame, .timeout, 'input frame exceeds max_frame_age')
	}

	mut out := a.provider.analyze_fn(a.provider.self, mut ctx, frame, a.policy) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == bctx.err_deadline_exceeded || code == err_deadline_exceeded {
			return errors.new_literal(err_deadline_exceeded, .timeout, 'perception provider deadline exceeded')
		}
		if code == bctx.err_canceled || code == err_canceled {
			return errors.new_literal(err_canceled, .canceled, 'perception provider canceled')
		}
		if code == err_limit_exceeded {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'perception provider output exceeded limit')
		}
		if code == err_decompression_bomb {
			return errors.new_literal(err_decompression_bomb, .limit_exceeded, 'perception provider segmentation failed decompression-bomb check')
		}
		return errors.new_literal(err_provider_failed, .unavailable, 'perception provider failed')
	}
	defer {
		out.destroy()
	}
	if out.state == unsafe { nil } {
		return errors.new_literal(err_provider_failed, .unavailable, 'perception provider returned uninitialized output')
	}
	if a.policy.require_model_digest && !out.state.digest_val.is_valid() {
		return errors.new_literal(err_missing_model_digest, .invalid_input, 'model digest required by policy')
	}
	if out.state.detections.len > a.policy.max_detections {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'detections exceed max_detections')
	}
	if out.state.has_seg {
		if !out.state.seg.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid segmentation in perception output')
		}
		if out.state.seg.data_len() > a.policy.max_mask_bytes {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'segmentation mask exceeds max_mask_bytes')
		}
	}

	in_q := sf.quality()
	out_q := out.state.qual_val
	if !out_q.is_valid() || out_q.severity() < in_q.severity()
		|| (out_q.flags() & in_q.flags()) != in_q.flags() {
		return errors.new_literal(err_quality_upgrade_forbidden, .conflict, 'perception output cannot upgrade input quality or strip flags')
	}

	mut dets := []Detection{cap: out.state.detections.len}
	unsafe { dets.flags.set(.noslices) }
	mut seg := Segmentation{}
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < dets.len; i++ {
				dets[i].destroy()
			}
			unsafe { dets.free() }
			seg.destroy()
		}
	}
	for i := 0; i < out.state.detections.len; i++ {
		if !out.state.detections[i].is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid detection in perception output')
		}
		det_q := out.state.detections[i].quality()
		if !det_q.is_valid() || det_q.severity() < in_q.severity()
			|| (det_q.flags() & in_q.flags()) != in_q.flags() {
			return errors.new_literal(err_quality_upgrade_forbidden, .conflict, 'perception detection cannot upgrade input quality or strip flags')
		}
		mut cloned := copy_detection_owned(&out.state.detections[i])
		if cloned.confidence() < a.policy.min_confidence {
			cloned.state.unknown_val = true
		}
		dets << cloned
	}
	if out.state.has_seg {
		seg = out.state.seg.clone()
	}

	rep := PerceptionReport{
		state: &PerceptionReportState{
			model_name_val: out.state.model_name_val.clone()
			model_ver_val:  out.state.model_ver_val.clone()
			digest_val:     out.state.digest_val
			modality_val:   out.state.modality_val
			frame_val:      sf.frame()
			obs_at:         obs_at
			qual_val:       out_q
			drift_val:      out.state.drift_val
			unc_score:      out.state.unc_score
			has_seg:        out.state.has_seg
			detections:     dets
			seg:            seg
		}
	}
	ok = true
	return rep
}

// destroy invalidates a idempotently under -gc none.
pub fn (mut a Analyzer) destroy() {
	a.initialized = false
	a = Analyzer{}
}
