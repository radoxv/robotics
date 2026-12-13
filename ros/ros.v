// Module ros implements the V6 `robotics.ros` surface: ROS 2 and micro-ROS
// interoperability adapter (NodeRef, TopicRef, RosPublisher, RosSubscriber,
// MessageAdapterRef) over wire.dds enforcing RxO QoS, codec.interop.AbiVersion
// compatibility, explicit message ownership, and lossy-conversion disclosure.
// Lifetime rule: NodeRef must outlive all TopicRef, RosPublisher, and RosSubscriber handles opened on it.
// Layer 1: imports robotics.
module ros

import base.clock
import base.context as bctx
import base.errors
import codec
import codec.interop
import codec.schema
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import security
import sync
import wire.dds

// Disjoint stable error codes for module robotics.ros (221500..221599).
pub const err_invalid_config = 221501
pub const err_uninitialized = 221502
pub const err_invalid_input = 221503
pub const err_qos_incompatible = 221504
pub const err_abi_incompatible = 221505
pub const err_lossy_conversion_denied = 221506
pub const err_adapter_failed = 221507
pub const err_closed = 221508
pub const err_limit_exceeded = 221509
pub const err_canceled = 221510
pub const err_deadline_exceeded = 221511
pub const err_not_implemented = 221599

// implements_native_rmw reports whether robotics.ros implements a native C/C++ RMW stack (always false).
pub fn implements_native_rmw() bool {
	return false
}

// silently_drops_conversion_loss reports whether message conversion drops fields silently (always false).
pub fn silently_drops_conversion_loss() bool {
	return false
}

// RosDistro declares the target ROS 2 or micro-ROS distribution profile. Zero value .unset fails closed.
pub enum RosDistro {
	unset
	humble
	iron
	jazzy
	kilted
	micro_ros_humble
	micro_ros_jazzy
}

// LossPolicy governs whether lossy message conversions fail closed or proceed with disclosed ConversionReport.
// Zero value .unset fails closed.
pub enum LossPolicy {
	unset
	reject_lossy_conversion
	allow_disclosed_loss
}

// ConversionReport discloses whether message conversion lost metadata or precision and how many fields were affected.
// Call destroy() idempotently under -gc none.
pub struct ConversionReport {
mut:
	lossy_val   bool
	dropped_cnt int
	summary_val string
	distro_val  RosDistro
	bytes_val   int
	initialized bool
}

// new_conversion_report constructs an owned ConversionReport for MessageAdapterRef callbacks.
pub fn new_conversion_report(lossy bool, dropped_fields_count int, loss_summary string, distro RosDistro, bytes_converted int) !ConversionReport {
	if distro == .unset || dropped_fields_count < 0 || bytes_converted < 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid conversion report arguments')
	}
	if !lossy && dropped_fields_count > 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'non-lossy conversion report cannot have dropped fields')
	}
	sum_str := if loss_summary == '' { 'lossless'.clone() } else { loss_summary.clone() }
	return ConversionReport{
		lossy_val:   lossy
		dropped_cnt: dropped_fields_count
		summary_val: sum_str
		distro_val:  distro
		bytes_val:   bytes_converted
		initialized: true
	}
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &ConversionReport) is_valid() bool {
	return r.initialized
}

// is_lossy reports whether conversion dropped or truncated information.
pub fn (r &ConversionReport) is_lossy() bool {
	return r.lossy_val
}

// dropped_fields_count returns the count of dropped/truncated fields.
pub fn (r &ConversionReport) dropped_fields_count() int {
	return r.dropped_cnt
}

// loss_summary returns a borrowed view of r's loss disclosure summary.
pub fn (r &ConversionReport) loss_summary() string {
	return r.summary_val
}

// bytes_converted returns the encoded/decoded wire byte count.
pub fn (r &ConversionReport) bytes_converted() int {
	return r.bytes_val
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut r ConversionReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	if r.summary_val != '' {
		unsafe { r.summary_val.free() }
	}
	r = ConversionReport{}
}

// EncodeSensorIntoFn encodes frame into wire buffer dst and returns a ConversionReport disclosing any loss.
pub type EncodeSensorIntoFn = fn (self voidptr, frame &robotics.SensorFrame, distro RosDistro, mut dst []u8) !ConversionReport

// DecodeSensorFn decodes wire payload into an owned AdaptedMessage (single struct avoids V 0.5.3 multi-return fn-type C bug).
pub type DecodeSensorFn = fn (self voidptr, payload []u8, distro RosDistro, max_payload_bytes int) !AdaptedMessage

// MessageAdapterRef is a borrowed bidirectional ROS 2 message conversion vtable.
pub struct MessageAdapterRef {
pub:
	self           voidptr
	encode_into_fn EncodeSensorIntoFn = unsafe { nil }
	decode_fn      DecodeSensorFn     = unsafe { nil }
}

// validate rejects nil encode_into_fn or decode_fn fail-closed.
pub fn (a MessageAdapterRef) validate() ! {
	if a.encode_into_fn == unsafe { nil } || a.decode_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'message adapter callbacks must be non-nil')
	}
}

const ros_magic = [u8(`R`), `O`, `S`, `3`]!

fn ros_codec_limits(max_bytes int) codec.Limits {
	lim := if max_bytes < 64 { u64(64) } else { u64(max_bytes) }
	return codec.Limits{
		max_frame_bytes:   lim
		max_nesting_depth: 4
		max_elements:      64
		max_string_bytes:  lim
	}
}

struct RosDecodedTime {
	domain        provenance.ClockDomain
	domain_id     u64
	has_mono      bool
	mono_ns       u64
	has_wall      bool
	wall_sec      i64
	wall_nsec     i32
	wall_off_min  i32
	wall_off_kind clock.OffsetKind
	wall_frac_dig u8
	wall_source   clock.TimeSource
}

struct RosDecodedRaw {
	sensor_id     string
	frame_name    string
	source_id     string
	obs           RosDecodedTime
	recv          RosDecodedTime
	sequence      u64
	q_status      quality.Status
	q_reason      quality.Reason
	q_flags       u32
	dim_len       i8
	dim_mass      i8
	dim_time      i8
	dim_cur       i8
	dim_temp      i8
	dim_amt       i8
	dim_lum       i8
	dim_info      i8
	unit_scale    f64
	unit_offset   f64
	payload_start int
	payload_len   int
}

fn write_ros_sample_time(mut w codec.Writer, st provenance.SampleTime) ! {
	w.write_u8(u8(st.domain()))!
	w.write_u64_le(st.domain_id())!
	if m := st.monotonic_ns() {
		w.write_u8(u8(1))!
		w.write_u64_le(m)!
	} else {
		w.write_u8(u8(0))!
		w.write_u64_le(u64(0))!
	}
	if wt := st.wall() {
		w.write_u8(u8(1))!
		w.write_i64(wt.unix_seconds())!
		w.write_i32(i32(wt.nanoseconds()))!
		w.write_i32(i32(wt.offset_minutes()))!
		w.write_u8(u8(wt.offset_kind()))!
		w.write_u8(wt.frac_digits())!
		w.write_u8(u8(wt.source()))!
	} else {
		w.write_u8(u8(0))!
		w.write_i64(i64(0))!
		w.write_i32(i32(0))!
		w.write_i32(i32(0))!
		w.write_u8(u8(0))!
		w.write_u8(u8(0))!
		w.write_u8(u8(0))!
	}
}

fn read_ros_sample_time(mut r codec.Reader) !RosDecodedTime {
	dom_u8 := r.read_u8()!
	dom_id := r.read_u64_le()!
	has_mono_u8 := r.read_u8()!
	mono_ns := r.read_u64_le()!
	has_wall_u8 := r.read_u8()!
	wall_sec := r.read_i64()!
	wall_nsec := r.read_i32()!
	wall_off_min := r.read_i32()!
	wall_ok_u8 := r.read_u8()!
	wall_fdig := r.read_u8()!
	wall_src_u8 := r.read_u8()!
	if has_mono_u8 > u8(1) || has_wall_u8 > u8(1) {
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid presence flag in ros sample time')
	}
	if has_mono_u8 == u8(0) && mono_ns != 0 {
		return errors.new_literal(err_adapter_failed, .unavailable, 'non-zero absent monotonic ticks in ros payload')
	}
	dom := match dom_u8 {
		1 { provenance.ClockDomain.monotonic_local }
		2 { provenance.ClockDomain.monotonic_manual }
		3 { provenance.ClockDomain.wall_utc }
		4 { provenance.ClockDomain.external_device }
		else {
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid clock domain in ros payload')
		}
	}
	mut okind := clock.OffsetKind.utc_z
	mut tsrc := clock.TimeSource.unset
	if has_wall_u8 == u8(1) {
		okind = match wall_ok_u8 {
			0 { clock.OffsetKind.utc_z }
			1 { clock.OffsetKind.fixed_offset }
			2 { clock.OffsetKind.unknown_local }
			else {
				return errors.new_literal(err_adapter_failed, .unavailable, 'invalid wall offset_kind in ros payload')
			}
		}
		tsrc = match wall_src_u8 {
			1 { clock.TimeSource.system_utc }
			2 { clock.TimeSource.system_local }
			3 { clock.TimeSource.manual }
			else {
				return errors.new_literal(err_adapter_failed, .unavailable, 'invalid wall time source in ros payload')
			}
		}
	} else if wall_sec != 0 || wall_nsec != 0 || wall_off_min != 0 || wall_ok_u8 != 0
		|| wall_fdig != 0 || wall_src_u8 != 0 {
		return errors.new_literal(err_adapter_failed, .unavailable, 'non-zero absent wall fields in ros payload')
	}
	return RosDecodedTime{
		domain:        dom
		domain_id:     dom_id
		has_mono:      has_mono_u8 != 0
		mono_ns:       mono_ns
		has_wall:      has_wall_u8 != 0
		wall_sec:      wall_sec
		wall_nsec:     wall_nsec
		wall_off_min:  wall_off_min
		wall_off_kind: okind
		wall_frac_dig: wall_fdig
		wall_source:   tsrc
	}
}

fn ros_decode_raw(payload []u8) !RosDecodedRaw {
	if payload.len < 40 {
		return errors.new_literal(err_adapter_failed, .unavailable, 'truncated ros wire payload')
	}
	mut r := &codec.Reader{}
	unsafe {
		*r = codec.new_reader(payload, .little, ros_codec_limits(payload.len)) or {
			errors.destroy_error(err)
			free(r)
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid ros wire reader')
		}
	}
	defer {
		unsafe { free(r) }
	}
	m0 := r.read_u8()!
	m1 := r.read_u8()!
	m2 := r.read_u8()!
	m3 := r.read_u8()!
	if m0 != ros_magic[0] || m1 != ros_magic[1] || m2 != ros_magic[2] || m3 != ros_magic[3] {
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid ros wire magic')
	}
	sid_b := r.read_length_prefixed_view()!
	fn_b := r.read_length_prefixed_view()!
	src_b := r.read_length_prefixed_view()!
	obs := read_ros_sample_time(mut r)!
	recv := read_ros_sample_time(mut r)!
	seq := r.read_u64_le()!
	qs_u8 := r.read_u8()!
	qr_u8 := r.read_u8()!
	qf := r.read_u32_le()!
	d_len := i8(r.read_u8()!)
	d_mass := i8(r.read_u8()!)
	d_time := i8(r.read_u8()!)
	d_cur := i8(r.read_u8()!)
	d_temp := i8(r.read_u8()!)
	d_amt := i8(r.read_u8()!)
	d_lum := i8(r.read_u8()!)
	d_info := i8(r.read_u8()!)
	u_scale := r.read_f64()!
	u_offset := r.read_f64()!
	plen := int(r.read_u32_le()!)
	if plen < 0 || r.remaining() != plen {
		return errors.new_literal(err_adapter_failed, .unavailable, 'ros wire payload length mismatch')
	}
	pstart := r.position()
	qs := match qs_u8 {
		1 { quality.Status.valid }
		2 { quality.Status.uncertain }
		3 { quality.Status.stale }
		4 { quality.Status.unknown }
		5 { quality.Status.bad }
		else {
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid quality status')
		}
	}
	qr := match qr_u8 {
		0 { quality.Reason.unset }
		1 { quality.Reason.ok }
		2 { quality.Reason.no_data }
		3 { quality.Reason.expired }
		4 { quality.Reason.sensor_fault }
		5 { quality.Reason.out_of_range }
		6 { quality.Reason.saturated }
		7 { quality.Reason.uncalibrated }
		8 { quality.Reason.comm_loss }
		9 { quality.Reason.clock_skew }
		10 { quality.Reason.substituted }
		11 { quality.Reason.insufficient_samples }
		12 { quality.Reason.model_diverged }
		else {
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid quality reason')
		}
	}
	return RosDecodedRaw{
		sensor_id:     sid_b.bytestr()
		frame_name:    fn_b.bytestr()
		source_id:     src_b.bytestr()
		obs:           obs
		recv:          recv
		sequence:      seq
		q_status:      qs
		q_reason:      qr
		q_flags:       qf
		dim_len:       d_len
		dim_mass:      d_mass
		dim_time:      d_time
		dim_cur:       d_cur
		dim_temp:      d_temp
		dim_amt:       d_amt
		dim_lum:       d_lum
		dim_info:      d_info
		unit_scale:    u_scale
		unit_offset:   u_offset
		payload_start: pstart
		payload_len:   plen
	}
}

fn ros_checked_add(a int, b int) !int {
	if a < 0 || b < 0 || a > max_int - b {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'ros frame size overflow')
	}
	return a + b
}

fn ros_uvarint_size(v u64) int {
	mut n := 1
	mut x := v
	for x >= 0x80 {
		x >>= 7
		n++
	}
	return n
}

fn ros_lp_str_size(s string) !int {
	return ros_checked_add(ros_uvarint_size(u64(s.len)), s.len)
}

fn write_str_lp(mut w codec.Writer, s string) ! {
	w.write_uvarint(u64(s.len))!
	for i := 0; i < s.len; i++ {
		w.write_u8(s[i])!
	}
}

fn canonical_encode_into(self voidptr, frame &robotics.SensorFrame, distro RosDistro, mut dst []u8) !ConversionReport {
	_ = self
	if frame == unsafe { nil } || !frame.is_valid() || distro == .unset {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid frame or distro for canonical encoder')
	}
	frame_str := frame.frame().name()
	defer {
		unsafe { frame_str.free() }
	}
	src_id := frame.source_view().id
	sid := frame.sensor_id()
	payload := frame.payload_view()
	mut needed := ros_checked_add(4, ros_lp_str_size(sid)!)!
	needed = ros_checked_add(needed, ros_lp_str_size(frame_str)!)!
	needed = ros_checked_add(needed, ros_lp_str_size(src_id)!)!
	// obs(38) + recv(38) + seq(8) + quality(6) + dim(8) + scale/offset(16) + plen(4) = 118
	needed = ros_checked_add(needed, 118)!
	needed = ros_checked_add(needed, payload.len)!
	if dst.len < needed {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'ros scratch buffer too small')
	}
	mut w := codec.new_writer_into(mut dst, .little, ros_codec_limits(needed)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_adapter_failed, .unavailable, 'failed to init ros encoder')
	}
	w.write_u8(ros_magic[0])!
	w.write_u8(ros_magic[1])!
	w.write_u8(ros_magic[2])!
	w.write_u8(ros_magic[3])!
	write_str_lp(mut w, sid)!
	write_str_lp(mut w, frame_str)!
	write_str_lp(mut w, src_id)!
	obs := frame.observed_at()
	recv := frame.received_at()
	write_ros_sample_time(mut w, obs)!
	write_ros_sample_time(mut w, recv)!
	w.write_u64_le(frame.sequence())!
	q := frame.quality()
	w.write_u8(u8(q.status()))!
	w.write_u8(u8(q.reason()))!
	w.write_u32_le(q.flags())!
	u := frame.unit()
	dim := u.dimension()
	w.write_u8(u8(dim.length))!
	w.write_u8(u8(dim.mass))!
	w.write_u8(u8(dim.time))!
	w.write_u8(u8(dim.current))!
	w.write_u8(u8(dim.temperature))!
	w.write_u8(u8(dim.amount))!
	w.write_u8(u8(dim.luminous))!
	w.write_u8(u8(dim.information))!
	w.write_f64(u.scale())!
	w.write_f64(u.offset())!
	w.write_u32_le(u32(payload.len))!
	w.write_bytes(payload)!
	is_lossy := obs.domain() == .monotonic_local || obs.domain() == .monotonic_manual
		|| recv.domain() == .monotonic_local || recv.domain() == .monotonic_manual
	if is_lossy {
		return new_conversion_report(true, 1, 'monotonic_clock_domain_mapped_to_external_device',
			distro, w.written_len())
	}
	return new_conversion_report(false, 0, 'lossless', distro, w.written_len())
}

fn reconstruct_ros_sample_time(raw RosDecodedTime) !(provenance.SampleTime, bool) {
	if raw.domain == .wall_utc {
		if !raw.has_wall || raw.has_mono || raw.domain_id != 0 {
			return errors.new_literal(err_adapter_failed, .unavailable, 'wall_utc missing wall timestamp or invalid metadata in ros payload')
		}
		wall_ts := clock.new_timestamp(raw.wall_sec, int(raw.wall_nsec), int(raw.wall_off_min),
			raw.wall_off_kind, raw.wall_frac_dig, raw.wall_source) or {
			errors.destroy_error(err)
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid wall_utc timestamp in ros payload')
		}
		st := provenance.from_wall(wall_ts) or {
			errors.destroy_error(err)
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid wall_utc sample time in ros payload')
		}
		return st, false
	}
	if raw.domain == .external_device {
		if !raw.has_mono || raw.domain_id == 0 {
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid external_device sample time metadata in ros payload')
		}
		if raw.has_wall {
			wall_ts := clock.new_timestamp(raw.wall_sec, int(raw.wall_nsec), int(raw.wall_off_min),
				raw.wall_off_kind, raw.wall_frac_dig, raw.wall_source) or {
				errors.destroy_error(err)
				return errors.new_literal(err_adapter_failed, .unavailable, 'invalid external_device wall timestamp in ros payload')
			}
			st := provenance.from_device_clock_with_wall(raw.domain_id, raw.mono_ns,
				wall_ts) or {
				errors.destroy_error(err)
				return errors.new_literal(err_adapter_failed, .unavailable, 'invalid external_device+wall sample time in ros payload')
			}
			return st, false
		}
		st := provenance.from_device_clock(raw.domain_id, raw.mono_ns) or {
			errors.destroy_error(err)
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid external_device sample time in ros payload')
		}
		return st, false
	}
	if !raw.has_mono {
		return errors.new_literal(err_adapter_failed, .unavailable, 'monotonic sample time missing monotonic ticks in ros payload')
	}
	if raw.domain == .monotonic_local && raw.domain_id != 0 {
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid monotonic_local domain_id in ros payload')
	}
	if raw.domain == .monotonic_manual
		&& (raw.domain_id == 0 || (raw.domain_id & (u64(3) << 62)) != 0) {
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid monotonic_manual domain_id in ros payload')
	}
	// Align lossy monotonic remapping with robotics.replay reserved top-2-bit namespace
	// (1<<62 for monotonic_local; (1<<63)|domain_id for monotonic_manual).
	dom_id := if raw.domain == .monotonic_local {
		u64(1) << 62
	} else {
		(u64(1) << 63) | raw.domain_id
	}
	if raw.has_wall {
		wall_ts := clock.new_timestamp(raw.wall_sec, int(raw.wall_nsec), int(raw.wall_off_min),
			raw.wall_off_kind, raw.wall_frac_dig, raw.wall_source) or {
			errors.destroy_error(err)
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid monotonic wall timestamp in ros payload')
		}
		st := provenance.from_device_clock_with_wall(dom_id, raw.mono_ns, wall_ts) or {
			errors.destroy_error(err)
			return errors.new_literal(err_adapter_failed, .unavailable, 'invalid mapped device+wall sample time in ros payload')
		}
		return st, true
	}
	st := provenance.from_device_clock(dom_id, raw.mono_ns) or {
		errors.destroy_error(err)
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid mapped device sample time in ros payload')
	}
	return st, true
}

fn canonical_decode(self voidptr, payload []u8, distro RosDistro, max_payload_bytes int) !AdaptedMessage {
	_ = self
	if distro == .unset || max_payload_bytes <= 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid distro or max_payload_bytes')
	}
	raw := ros_decode_raw(payload)!
	defer {
		unsafe {
			raw.sensor_id.free()
			raw.frame_name.free()
			raw.source_id.free()
		}
	}
	if raw.payload_len > max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'decoded payload exceeds max_payload_bytes')
	}
	if raw.obs.domain != raw.recv.domain || raw.obs.domain_id != raw.recv.domain_id {
		return errors.new_literal(err_adapter_failed, .unavailable, 'observed_at and received_at clock domain mismatch in ros payload')
	}
	frame_id := spatial.new_frame_id(raw.frame_name) or {
		errors.destroy_error(err)
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid frame_id in ros payload')
	}
	obs_t, obs_lossy := reconstruct_ros_sample_time(raw.obs)!
	recv_t, recv_lossy := reconstruct_ros_sample_time(raw.recv)!
	is_lossy := obs_lossy || recv_lossy
	qual := quality.new_quality(raw.q_status, raw.q_reason, raw.q_flags) or {
		errors.destroy_error(err)
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid quality in ros payload')
	}
	dim := units.Dimension{
		length:      raw.dim_len
		mass:        raw.dim_mass
		time:        raw.dim_time
		current:     raw.dim_cur
		temperature: raw.dim_temp
		amount:      raw.dim_amt
		luminous:    raw.dim_lum
		information: raw.dim_info
	}
	unit := units.new_unit(dim, raw.unit_scale, raw.unit_offset) or {
		errors.destroy_error(err)
		return errors.new_literal(err_adapter_failed, .unavailable, 'invalid unit in ros payload')
	}
	p_slice := unsafe { payload[raw.payload_start..raw.payload_start + raw.payload_len] }
	mut sf := &robotics.SensorFrame{}
	unsafe {
		*sf = robotics.new_sensor_frame(robotics.SensorFrameSpec{
			sensor_id:         raw.sensor_id
			frame:             frame_id
			source_id:         raw.source_id
			observed_at:       obs_t
			received_at:       recv_t
			sequence:          raw.sequence
			quality:           qual
			unit:              unit
			max_payload_bytes: max_payload_bytes
		}, p_slice) or {
			free(sf)
			return err
		}
	}
	defer {
		sf.destroy()
		unsafe { free(sf) }
	}
	mut rep := &ConversionReport{}
	unsafe {
		*rep = if is_lossy {
			new_conversion_report(true, 1, 'monotonic_clock_domain_mapped_to_external_device',
				distro, payload.len) or {
				free(rep)
				return err
			}
		} else {
			new_conversion_report(false, 0, 'lossless', distro, payload.len) or {
				free(rep)
				return err
			}
		}
	}
	defer {
		rep.destroy()
		unsafe { free(rep) }
	}
	return new_decoded_message(sf, rep)
}

// canonical_sensor_adapter returns the built-in lossless binary SensorFrame MessageAdapterRef.
pub fn canonical_sensor_adapter() MessageAdapterRef {
	return MessageAdapterRef{
		self:           unsafe { nil }
		encode_into_fn: canonical_encode_into
		decode_fn:      canonical_decode
	}
}

// PublishReceipt pairs a wire.dds sequence number with the ConversionReport from RosPublisher.publish.
// Single owner; call destroy() idempotently under -gc none.
pub struct PublishReceipt {
mut:
	dds_seq_val u64
	report_val  ConversionReport
	initialized bool
}

// is_valid reports whether pr is initialized and not destroyed.
pub fn (pr &PublishReceipt) is_valid() bool {
	return pr.initialized
}

// dds_sequence returns the wire.dds sequence number written by publish.
pub fn (pr &PublishReceipt) dds_sequence() u64 {
	return pr.dds_seq_val
}

// report_ref returns a borrowed pointer to pr's ConversionReport.
pub fn (pr &PublishReceipt) report_ref() &ConversionReport {
	return &pr.report_val
}

// destroy releases pr's ConversionReport idempotently under -gc none.
pub fn (mut pr PublishReceipt) destroy() {
	if !pr.initialized {
		return
	}
	pr.initialized = false
	pr.report_val.destroy()
	pr = PublishReceipt{}
}

// AdaptedMessage pairs an owned decoded robotics.SensorFrame with its ConversionReport and DDS sequence.
// Single owner; call destroy() idempotently under -gc none.
pub struct AdaptedMessage {
mut:
	dds_seq_val u64
	initialized bool
	frame_val   robotics.SensorFrame
	report_val  ConversionReport
}

// new_decoded_message constructs an owned AdaptedMessage for DecodeSensorFn implementations (dds_sequence stamped by RosSubscriber).
pub fn new_decoded_message(frame &robotics.SensorFrame, report &ConversionReport) !AdaptedMessage {
	if frame == unsafe { nil } || !frame.is_valid() || report == unsafe { nil }
		|| !report.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid frame or report for decoded message')
	}
	return AdaptedMessage{
		dds_seq_val: 0
		initialized: true
		frame_val:   frame.clone()
		report_val:  ConversionReport{
			lossy_val:   report.lossy_val
			dropped_cnt: report.dropped_cnt
			summary_val: report.summary_val.clone()
			distro_val:  report.distro_val
			bytes_val:   report.bytes_val
			initialized: true
		}
	}
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &AdaptedMessage) is_valid() bool {
	return m.initialized
}

// dds_sequence returns the wire.dds sequence number of m.
pub fn (m &AdaptedMessage) dds_sequence() u64 {
	return m.dds_seq_val
}

// frame_ref returns a borrowed pointer to m's decoded robotics.SensorFrame.
pub fn (m &AdaptedMessage) frame_ref() &robotics.SensorFrame {
	return &m.frame_val
}

// report_ref returns a borrowed pointer to m's ConversionReport.
pub fn (m &AdaptedMessage) report_ref() &ConversionReport {
	return &m.report_val
}

// destroy releases owned SensorFrame and ConversionReport idempotently under -gc none.
pub fn (mut m AdaptedMessage) destroy() {
	if !m.initialized {
		return
	}
	m.initialized = false
	m.frame_val.destroy()
	m.report_val.destroy()
	m = AdaptedMessage{}
}

// NodeConfig configures a ROS 2 / micro-ROS NodeRef wrapping wire.dds.Participant.
// Zero value fails validate().
pub struct NodeConfig {
pub:
	name        string
	namespace   string
	distro      RosDistro
	domain_id   u32
	abi_version interop.AbiVersion
	max_topics  int
	max_writers int
	max_readers int
	clock       observe.ClockRef
}

// validate enforces node name, canonical /-prefixed namespace, distro, valid nonzero abi_version.major,
// positive limits, and valid ClockRef.
pub fn (c NodeConfig) validate() ! {
	if c.name == '' || !security.is_canonical_path(c.namespace) || c.distro == .unset
		|| c.abi_version.major == 0 || c.max_topics <= 0 || c.max_writers <= 0
		|| c.max_readers <= 0 || !c.clock.is_valid() {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid ros node config')
	}
}

// TopicRef wraps a wire.dds.Topic with ROS 2 type name, QoS, and schema version.
// Call destroy() idempotently under -gc none.
pub struct TopicRef {
mut:
	ros_name_val string
	ros_type_val string
	distro_val   RosDistro
	initialized  bool
	dds_topic    dds.Topic
}

// is_valid reports whether t is initialized and not destroyed.
pub fn (t &TopicRef) is_valid() bool {
	return t.initialized
}

// name returns a borrowed view of t's fully qualified ROS topic name.
pub fn (t &TopicRef) name() string {
	return t.ros_name_val
}

// ros_type returns a borrowed view of t's ROS interface type string.
pub fn (t &TopicRef) ros_type() string {
	return t.ros_type_val
}

// qos returns t's underlying wire.dds.Qos.
pub fn (t &TopicRef) qos() dds.Qos {
	return t.dds_topic.qos
}

// destroy releases the wrapped wire.dds.Topic and strings idempotently under -gc none.
pub fn (mut t TopicRef) destroy() {
	if !t.initialized {
		return
	}
	t.initialized = false
	t.dds_topic.destroy()
	if t.ros_name_val != '' {
		unsafe { t.ros_name_val.free() }
	}
	if t.ros_type_val != '' {
		unsafe { t.ros_type_val.free() }
	}
	t = TopicRef{}
}

// RosPublisher publishes robotics.SensorFrames over a wire.dds.DataWriter using an explicit MessageAdapterRef and LossPolicy.
// Call destroy() idempotently under -gc none.
pub struct RosPublisher {
mut:
	distro_val      RosDistro
	loss_policy_val LossPolicy
	max_bytes_val   int
	adapter_val     MessageAdapterRef
	initialized     bool
	writer          dds.DataWriter
	scratch         []u8
	node_state      &NodeState = unsafe { nil }
}

// is_valid reports whether p is initialized and not destroyed.
pub fn (p &RosPublisher) is_valid() bool {
	return p.initialized
}

fn check_ros_ctx(ctx &bctx.Context) ! {
	if ctx == unsafe { nil } || !ctx.is_initialized() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'uninitialized context')
	}
	ctx.check() or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == bctx.err_canceled {
			return errors.new_literal(err_canceled, .canceled, 'ros operation canceled')
		}
		if code == bctx.err_deadline_exceeded {
			return errors.new_literal(err_deadline_exceeded, .timeout, 'ros operation deadline exceeded')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid context')
	}
}

fn translate_dds_err(err IError) IError {
	code := errors.code_of(err)
	errors.destroy_error(err)
	return match code {
		dds.err_invalid_config, dds.err_domain_mismatch, dds.err_schema_mismatch,
		dds.err_topic_conflict, dds.err_unsupported_durability {
			errors.new_literal(err_invalid_config, .invalid_input, 'dds configuration or schema error')
		}
		dds.err_qos_incompatible {
			errors.new_literal(err_qos_incompatible, .conflict, 'dds rxo qos incompatible')
		}
		dds.err_limit_exceeded {
			errors.new_literal(err_limit_exceeded, .limit_exceeded, 'dds limit exceeded')
		}
		dds.err_closed {
			errors.new_literal(err_closed, .closed, 'dds endpoint or participant is closed')
		}
		dds.err_canceled {
			errors.new_literal(err_canceled, .canceled, 'dds operation canceled')
		}
		dds.err_deadline_exceeded {
			errors.new_literal(err_deadline_exceeded, .timeout, 'dds operation deadline exceeded')
		}
		else {
			errors.new_literal(err_uninitialized, .invalid_input, 'dds endpoint uninitialized')
		}
	}
}

// publish encodes frame via adapter, enforces LossPolicy, writes to DDS, and returns PublishReceipt.
pub fn (mut p RosPublisher) publish(mut ctx bctx.Context, frame &robotics.SensorFrame) !PublishReceipt {
	if !p.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros publisher')
	}
	check_ros_ctx(ctx)!
	if frame == unsafe { nil } || !frame.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sensor frame')
	}
	mut report := p.adapter_val.encode_into_fn(p.adapter_val.self, frame, p.distro_val, mut
		p.scratch) or {
		code := errors.code_of(err)
		if code == err_lossy_conversion_denied || code == err_limit_exceeded
			|| code == err_invalid_input || code == err_adapter_failed {
			return err
		}
		errors.destroy_error(err)
		return errors.new_literal(err_adapter_failed, .unavailable, 'message adapter encode failed')
	}
	if !report.is_valid() {
		report.destroy()
		return errors.new_literal(err_adapter_failed, .unavailable, 'message adapter returned invalid conversion report')
	}
	if report.is_lossy() && p.loss_policy_val == .reject_lossy_conversion {
		report.destroy()
		return errors.new_literal(err_lossy_conversion_denied, .conflict, 'lossy message conversion denied by policy')
	}
	nbytes := report.bytes_converted()
	if nbytes < 0 || nbytes > p.scratch.len || nbytes > p.max_bytes_val {
		report.destroy()
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'encoded ros payload exceeds limit')
	}
	seq := p.writer.write(mut ctx, p.scratch[..nbytes]) or {
		report.destroy()
		return translate_dds_err(err)
	}
	return PublishReceipt{
		dds_seq_val: seq
		report_val:  report
		initialized: true
	}
}

// close closes the underlying DDS writer.
pub fn (mut p RosPublisher) close() {
	if !p.initialized {
		return
	}
	p.writer.close()
}

// destroy destroys the underlying DDS writer and releases scratch buffer idempotently under -gc none.
// Must be called BEFORE destroying the parent NodeRef.
pub fn (mut p RosPublisher) destroy() {
	if !p.initialized {
		return
	}
	p.initialized = false
	p.writer.destroy()
	unsafe { p.scratch.free() }
	if p.node_state != unsafe { nil } {
		p.node_state.mtx.lock()
		if p.node_state.active_writers > 0 {
			p.node_state.active_writers--
		}
		p.node_state.mtx.unlock()
		p.node_state = unsafe { nil }
	}
	p = RosPublisher{}
}

// RosSubscriber receives wire.dds samples and decodes owned AdaptedMessages under an explicit LossPolicy.
// Call destroy() idempotently under -gc none BEFORE destroying the parent NodeRef.
pub struct RosSubscriber {
mut:
	distro_val      RosDistro
	loss_policy_val LossPolicy
	max_bytes_val   int
	adapter_val     MessageAdapterRef
	initialized     bool
	reader          dds.DataReader
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &RosSubscriber) is_valid() bool {
	return s.initialized
}

// read_next reads and decodes the next sample: returns (msg, true) on data, (zero, false) when empty, or !error on loss violation/failure.
pub fn (mut s RosSubscriber) read_next(mut ctx bctx.Context) !(AdaptedMessage, bool) {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros subscriber')
	}
	check_ros_ctx(ctx)!
	mut sample, has := s.reader.take() or {
		return translate_dds_err(err)
	}
	if !has {
		sample.destroy()
		return AdaptedMessage{}, false
	}
	defer {
		sample.destroy()
	}
	mut msg := s.adapter_val.decode_fn(s.adapter_val.self, sample.payload, s.distro_val,
		s.max_bytes_val) or {
		code := errors.code_of(err)
		if code == err_lossy_conversion_denied || code == err_limit_exceeded
			|| code == err_invalid_input || code == err_adapter_failed {
			return err
		}
		errors.destroy_error(err)
		return errors.new_literal(err_adapter_failed, .unavailable, 'message adapter decode failed')
	}
	if !msg.is_valid() || !msg.frame_ref().is_valid() || !msg.report_ref().is_valid() {
		msg.destroy()
		return errors.new_literal(err_adapter_failed, .unavailable, 'message adapter returned invalid decoded message')
	}
	if msg.report_ref().is_lossy() && s.loss_policy_val == .reject_lossy_conversion {
		msg.destroy()
		return errors.new_literal(err_lossy_conversion_denied, .conflict, 'lossy message conversion denied by policy')
	}
	msg.dds_seq_val = sample.sequence
	return msg, true
}

// close closes the underlying DDS reader.
pub fn (mut s RosSubscriber) close() {
	if !s.initialized {
		return
	}
	s.reader.close()
}

// destroy destroys the underlying DDS reader idempotently under -gc none.
// Must be called BEFORE destroying the parent NodeRef.
pub fn (mut s RosSubscriber) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	s.reader.destroy()
	s = RosSubscriber{}
}

struct NodeState {
	cfg NodeConfig
mut:
	mtx            sync.Mutex
	participant    dds.Participant
	active_writers int
	closed         bool
}

// NodeRef is a mutex-guarded ROS 2 / micro-ROS node handle backed by wire.dds.Participant.
// Must outlive all child TopicRef, RosPublisher, and RosSubscriber handles.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct NodeRef {
mut:
	state &NodeState = unsafe { nil }
}

fn format_ros_topic_name(ns string, raw_name string) string {
	if raw_name.starts_with('/') {
		return raw_name.clone()
	}
	if ns == '/' {
		return '/${raw_name}'
	}
	return '${ns}/${raw_name}'
}

// new_node creates a validated NodeRef wrapping a wire.dds.Participant.
pub fn new_node(cfg NodeConfig) !NodeRef {
	cfg.validate()!
	part := dds.new_participant(dds.ParticipantConfig{
		domain_id:   cfg.domain_id
		max_topics:  cfg.max_topics
		max_readers: cfg.max_readers
		clock:       cfg.clock
	}) or {
		return translate_dds_err(err)
	}
	mut st := &NodeState{
		cfg:         NodeConfig{
			name:        cfg.name.clone()
			namespace:   cfg.namespace.clone()
			distro:      cfg.distro
			domain_id:   cfg.domain_id
			abi_version: cfg.abi_version
			max_topics:  cfg.max_topics
			max_writers: cfg.max_writers
			max_readers: cfg.max_readers
			clock:       cfg.clock
		}
		participant: part
	}
	st.mtx.init()
	return NodeRef{
		state: st
	}
}

// is_valid reports whether n is initialized and not destroyed.
pub fn (n &NodeRef) is_valid() bool {
	return n.state != unsafe { nil }
}

// check_abi verifies peer_abi compatibility against n's configured codec.interop.AbiVersion.
pub fn (mut n NodeRef) check_abi(peer_abi interop.AbiVersion) ! {
	if n.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros node')
	}
	n.state.mtx.lock()
	defer {
		n.state.mtx.unlock()
	}
	if n.state.closed {
		return errors.new_literal(err_closed, .closed, 'ros node is closed')
	}
	n.state.cfg.abi_version.check_compatible(peer_abi) or {
		errors.destroy_error(err)
		return errors.new_literal(err_abi_incompatible, .conflict, 'ros abi version incompatible')
	}
}

// create_topic registers a typed, schema-versioned ROS 2 TopicRef on n's DDS participant.
pub fn (mut n NodeRef) create_topic(spec dds.TopicSpec, topic_schema &schema.Schema) !TopicRef {
	spec.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid dds topic spec')
	}
	if n.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros node')
	}
	n.state.mtx.lock()
	defer {
		n.state.mtx.unlock()
	}
	if n.state.closed {
		return errors.new_literal(err_closed, .closed, 'ros node is closed')
	}
	dds_t := n.state.participant.create_topic(spec, topic_schema) or {
		return translate_dds_err(err)
	}
	return TopicRef{
		ros_name_val: format_ros_topic_name(n.state.cfg.namespace, spec.name)
		ros_type_val: spec.type_name.clone()
		distro_val:   n.state.cfg.distro
		initialized:  true
		dds_topic:    dds_t
	}
}

// open_publisher opens a RosPublisher after verifying offered_qos compatibility with topic.
pub fn (mut n NodeRef) open_publisher(topic &TopicRef, offered_qos dds.Qos, adapter MessageAdapterRef, loss_policy LossPolicy) !RosPublisher {
	adapter.validate()!
	if loss_policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'loss_policy must not be .unset')
	}
	if n.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros node')
	}
	if topic == unsafe { nil } || !topic.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros topic')
	}
	n.state.mtx.lock()
	defer {
		n.state.mtx.unlock()
	}
	if n.state.closed {
		return errors.new_literal(err_closed, .closed, 'ros node is closed')
	}
	if n.state.active_writers >= n.state.cfg.max_writers {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'ros node max_writers exceeded')
	}
	if topic.dds_topic.max_payload_bytes > u64(max_int - 512) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'topic max_payload_bytes exceeds addressable scratch limit')
	}
	compat := dds.is_rxo_compatible(offered_qos, topic.dds_topic.qos) or {
		return translate_dds_err(err)
	}
	if !compat {
		return errors.new_literal(err_qos_incompatible, .conflict, 'offered qos incompatible with topic qos')
	}
	w := n.state.participant.open_writer(&topic.dds_topic, offered_qos) or {
		return translate_dds_err(err)
	}
	max_b := int(topic.dds_topic.max_payload_bytes)
	cap_b := max_b + 512
	mut scratch := []u8{len: cap_b, cap: cap_b}
	unsafe { scratch.flags.set(.noslices) }
	n.state.active_writers++
	return RosPublisher{
		distro_val:      n.state.cfg.distro
		loss_policy_val: loss_policy
		max_bytes_val:   max_b
		adapter_val:     adapter
		initialized:     true
		writer:          w
		scratch:         scratch
		node_state:      n.state
	}
}

// open_subscriber opens a RosSubscriber after verifying requested_qos RxO compatibility with topic.
pub fn (mut n NodeRef) open_subscriber(topic &TopicRef, requested_qos dds.Qos, adapter MessageAdapterRef, loss_policy LossPolicy) !RosSubscriber {
	adapter.validate()!
	if loss_policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'loss_policy must not be .unset')
	}
	if n.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros node')
	}
	if topic == unsafe { nil } || !topic.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized ros topic')
	}
	n.state.mtx.lock()
	defer {
		n.state.mtx.unlock()
	}
	if n.state.closed {
		return errors.new_literal(err_closed, .closed, 'ros node is closed')
	}
	if topic.dds_topic.max_payload_bytes > u64(max_int) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'topic max_payload_bytes exceeds addressable limit')
	}
	compat := dds.is_rxo_compatible(topic.dds_topic.qos, requested_qos) or {
		return translate_dds_err(err)
	}
	if !compat {
		return errors.new_literal(err_qos_incompatible, .conflict, 'requested qos incompatible with topic qos')
	}
	r := n.state.participant.open_reader(&topic.dds_topic, requested_qos) or {
		return translate_dds_err(err)
	}
	return RosSubscriber{
		distro_val:      n.state.cfg.distro
		loss_policy_val: loss_policy
		max_bytes_val:   int(topic.dds_topic.max_payload_bytes)
		adapter_val:     adapter
		initialized:     true
		reader:          r
	}
}

// close synchronizes and closes the underlying DDS participant.
pub fn (mut n NodeRef) close() {
	if n.state == unsafe { nil } {
		return
	}
	n.state.mtx.lock()
	n.state.closed = true
	n.state.participant.close()
	n.state.mtx.unlock()
}

fn destroy_node_state(mut st NodeState) {
	st.participant.destroy()
	if st.cfg.name != '' {
		unsafe { st.cfg.name.free() }
	}
	if st.cfg.namespace != '' {
		unsafe { st.cfg.namespace.free() }
	}
	st.mtx.destroy()
}

// destroy destroys the DDS participant, frees owned config strings, mutex, and heap state idempotently under -gc none.
// All child TopicRef, RosPublisher, and RosSubscriber handles must be destroyed first.
pub fn (mut n NodeRef) destroy() {
	if n.state == unsafe { nil } {
		return
	}
	n.state.mtx.lock()
	n.state.mtx.unlock()
	destroy_node_state(mut n.state)
	unsafe { free(n.state) }
	n.state = unsafe { nil }
}
