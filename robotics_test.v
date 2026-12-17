module robotics

import base.clock
import base.context as bctx
import base.errors
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observations.quality
import observe
import time
import wire.timesync

struct MockTimesyncProvider {
mut:
	calls       int
	should_fail bool
	sample_mono u64
}

fn mock_timesync_poll(self voidptr, mut _ctx bctx.Context) !timesync.TimeSample {
	mut p := unsafe { &MockTimesyncProvider(self) }
	p.calls++
	if p.should_fail {
		return errors.new_literal(timesync.err_provider_failed, .unavailable, 'mock provider failed')
	}
	return timesync.new_time_sample(timesync.TimeSample{
		protocol:           .ptp_v2
		domain:             .tai_ptp
		source_id:          'ptp-gm-01'
		t1_client_tx_ns:    1_000_000_000
		t2_server_rx_ns:    1_000_050_000
		t3_server_tx_ns:    1_000_060_000
		t4_client_rx_ns:    1_000_110_000
		root_dispersion_ns: 10_000
		stratum:            1
		observed_mono_ns:   p.sample_mono
	})
}

fn assert_joint_state_freshness(js &JointState, t1 provenance.SampleTime) ! {
	f500 := js.is_fresh_at(t1, 500 * time.millisecond)!
	assert f500
	f100 := js.is_fresh_at(t1, 100 * time.millisecond)!
	assert !f100
	age := js.require_fresh_at(t1, FreshnessPolicy{
		max_age:   500 * time.millisecond
		usability: .valid_only
	})!
	assert age == 200 * time.millisecond
}

fn assert_sensor_frame_checks(sf &SensorFrame, t_now provenance.SampleTime) ! {
	mut dst_ok := []u8{len: 6, cap: 6, init: u8(0x11)}
	defer {
		unsafe { dst_ok.free() }
	}
	n := sf.copy_payload_into(mut dst_ok)!
	assert n == 4
	assert dst_ok[0] == 0xde && dst_ok[3] == 0xef && dst_ok[4] == 0x11

	mut dst_small := []u8{len: 2, cap: 2, init: u8(0x5a)}
	defer {
		unsafe { dst_small.free() }
	}
	if _ := sf.copy_payload_into(mut dst_small) {
		assert false, 'undersized dst must fail'
	} else {
		assert errors.code_of(err) == err_buffer_too_small
		errors.destroy_error(err)
	}
	assert dst_small[0] == 0x5a && dst_small[1] == 0x5a

	sf_age := sf.age_at(t_now)!
	assert sf_age == 50 * time.millisecond
	f100 := sf.is_fresh_at(t_now, 100 * time.millisecond)!
	assert f100
	f40 := sf.is_fresh_at(t_now, 40 * time.millisecond)!
	assert !f40
	_ = sf.require_fresh_at(t_now, FreshnessPolicy{
		max_age:   100 * time.millisecond
		usability: .valid_only
	})!
}

fn assert_clock_sync_locked(mut cs ClockSync, max_u u64, expected bool) ! {
	locked := cs.is_locked_and_within(max_u)!
	assert locked == expected
}

fn test_honest_predicates_and_policies() ! {
	assert version == '0.4.1'
	assert !has_physical_actuation_authority()
	assert !allows_implicit_unit_conversion()

	p_zero := FreshnessPolicy{}
	if _ := p_zero.validate() {
		assert false, 'zero FreshnessPolicy must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	p_neg := FreshnessPolicy{
		max_age:   -1 * time.millisecond
		usability: .valid_only
	}
	if _ := p_neg.validate() {
		assert false, 'negative max_age must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	p_ok := FreshnessPolicy{
		max_age:   500 * time.millisecond
		usability: .valid_only
	}
	p_ok.validate()!

	f_ok := new_frame_id('base_link')!
	assert f_ok.is_valid()
	if _ := new_frame_id('') {
		assert false, 'empty frame id must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	validate_clock_domain(.monotonic_local, 0)!
	validate_clock_domain(.wall_utc, 0)!
	validate_clock_domain(.monotonic_manual, 1)!
	validate_clock_domain(.external_device, 42)!

	if _ := validate_clock_domain(.unset, 0) {
		assert false, '.unset clock domain must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	if _ := validate_clock_domain(.monotonic_local, 1) {
		assert false, 'monotonic_local with nonzero id must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
	if _ := validate_clock_domain(.external_device, 0) {
		assert false, 'external_device with zero id must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn test_joint_sample_absence_validation_and_ownership() ! {
	mut js_absent := new_joint_sample(JointSampleSpec{
		name:          'shoulder_pan'
		kind:          .revolute
		has_position:  false
		position:      123.0
		position_unit: units.unit_scalar()
		has_velocity:  false
		has_effort:    false
		quality:       quality.valid()
	})!
	defer {
		js_absent.destroy()
	}
	assert js_absent.is_valid()
	assert js_absent.name() == 'shoulder_pan'
	assert js_absent.kind() == .revolute
	assert js_absent.position() == none
	assert js_absent.velocity() == none
	assert js_absent.effort() == none
	assert !js_absent.position_unit().is_valid()

	mut js_zero := new_joint_sample(JointSampleSpec{
		name:          'elbow'
		kind:          .revolute
		has_position:  true
		position:      0.0
		position_unit: units.unit_scalar()
		has_velocity:  true
		velocity:      0.0
		velocity_unit: units.unit_hertz()
		has_effort:    true
		effort:        0.0
		effort_unit:   units.unit_newton()
		quality:       quality.valid()
	})!
	defer {
		js_zero.destroy()
	}
	pos := js_zero.position() or {
		assert false
		return
	}
	assert pos == 0.0
	assert js_zero.position_unit().is_valid()

	mut cloned := js_zero.clone()
	assert cloned.is_valid()
	assert cloned.name() == 'elbow'
	cloned.destroy()
	cloned.destroy()
	assert !cloned.is_valid()
	assert cloned.position() == none

	// Negative cases: NaN, prismatic unit mismatch, revolute unit mismatch
	if mut bad := new_joint_sample(JointSampleSpec{
		name:          'j_nan'
		kind:          .revolute
		has_position:  true
		position:      math.nan()
		position_unit: units.unit_scalar()
		quality:       quality.valid()
	}) {
		bad.destroy()
		assert false, 'NaN position must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	if mut bad := new_joint_sample(JointSampleSpec{
		name:          'j_pris'
		kind:          .prismatic
		has_position:  true
		position:      1.0
		position_unit: units.unit_scalar()
		quality:       quality.valid()
	}) {
		bad.destroy()
		assert false, 'prismatic with scalar unit must fail'
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}

	if mut bad := new_joint_sample(JointSampleSpec{
		name:          'j_rev'
		kind:          .revolute
		has_position:  true
		position:      1.0
		position_unit: units.unit_meter()
		quality:       quality.valid()
	}) {
		bad.destroy()
		assert false, 'revolute with meter unit must fail'
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}
}

fn test_joint_state_lifecycle_and_negative_cases() ! {
	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	frame := new_frame_id('base_link')!
	cfg := JointStateConfig{
		robot_id:    'arm-01'
		frame:       frame
		observed_at: t0
		quality:     quality.valid()
		revision:    1
		max_joints:  2
	}

	mut specs := []JointSampleSpec{cap: 2}
	unsafe { specs.flags.set(.noslices) }
	defer {
		unsafe { specs.free() }
	}
	specs << JointSampleSpec{
		name:         'j1'
		kind:         .revolute
		has_position: false
		quality:      quality.valid()
	}
	specs << JointSampleSpec{
		name:          'j2'
		kind:          .prismatic
		has_position:  true
		position:      0.25
		position_unit: units.unit_meter()
		quality:       quality.valid()
	}

	mut st := &JointState{}
	unsafe {
		*st = new_joint_state(cfg, specs)!
	}
	defer {
		st.destroy()
		unsafe { free(st) }
	}
	assert st.is_valid()
	assert st.robot_id() == 'arm-01'
	assert st.frame().equals(frame)
	assert st.revision() == 1
	assert st.len() == 2

	mut s0 := st.at(0)!
	defer {
		s0.destroy()
	}
	assert s0.name() == 'j1'
	assert s0.position() == none

	if mut found := st.find('j2') {
		assert found.position() or { -1.0 } == 0.25
		found.destroy()
	} else {
		assert false
	}
	assert st.find('missing') == none

	if mut oob := st.at(2) {
		oob.destroy()
		assert false, 'OOB index must fail'
	} else {
		assert errors.code_of(err) == err_not_found
		errors.destroy_error(err)
	}

	mut st_clone := &JointState{}
	unsafe {
		*st_clone = st.clone()
	}
	assert st_clone.is_valid()
	assert st_clone.len() == 2
	st_clone.destroy()
	st_clone.destroy()
	assert !st_clone.is_valid()
	assert st_clone.len() == 0
	if mut u := st_clone.at(0) {
		u.destroy()
		unsafe { free(st_clone) }
		assert false
	} else {
		assert errors.code_of(err) == err_uninitialized
		errors.destroy_error(err)
	}
	unsafe { free(st_clone) }

	// Freshness checks on JointState
	t1 := provenance.from_device_clock(1, 1_200_000_000)!
	assert_joint_state_freshness(st, t1)!

	// Limit exceeded
	mut too_many := []JointSampleSpec{cap: 3}
	unsafe { too_many.flags.set(.noslices) }
	defer {
		unsafe { too_many.free() }
	}
	too_many << specs[0]
	too_many << specs[1]
	too_many << JointSampleSpec{
		name:    'j3'
		kind:    .fixed
		quality: quality.valid()
	}
	if mut bad := new_joint_state(cfg, too_many) {
		bad.destroy()
		assert false, 'exceeding max_joints must fail'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	// Duplicate joint names (tests rollback with 0 leaks)
	mut dup := []JointSampleSpec{cap: 2}
	unsafe { dup.flags.set(.noslices) }
	defer {
		unsafe { dup.free() }
	}
	dup << specs[0]
	dup << specs[0]
	if mut bad := new_joint_state(cfg, dup) {
		bad.destroy()
		assert false, 'duplicate joint must fail'
	} else {
		assert errors.code_of(err) == err_duplicate_joint
		errors.destroy_error(err)
	}
}

fn test_sensor_frame_atomicity_digest_and_freshness() ! {
	t0 := provenance.from_device_clock(1, 1_000_000_000)!
	t_recv := provenance.from_device_clock(1, 1_010_000_000)!
	frame := new_frame_id('cam_front')!

	spec := SensorFrameSpec{
		sensor_id:         'cam-01'
		frame:             frame
		source_id:         'dev.cam.01'
		observed_at:       t0
		received_at:       t_recv
		sequence:          42
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 16
	}
	mut payload := [u8(0xde), 0xad, 0xbe, 0xef]
	defer {
		unsafe { payload.free() }
	}
	mut sf := &SensorFrame{}
	unsafe {
		*sf = new_sensor_frame(spec, payload)!
	}
	defer {
		sf.destroy()
		unsafe { free(sf) }
	}
	assert sf.is_valid()
	assert sf.sensor_id() == 'cam-01'
	assert sf.frame().equals(frame)
	assert sf.source_view().id == 'dev.cam.01'
	assert sf.sequence() == 42
	assert sf.payload_len() == 4
	assert sf.payload_view() == payload
	expected_digest := inspect.sha256_bytes(payload)
	assert sf.payload_digest().equal(expected_digest)

	// Empty payload works
	mut sf_empty := &SensorFrame{}
	unsafe {
		*sf_empty = new_sensor_frame(spec, []u8{})!
	}
	defer {
		sf_empty.destroy()
		unsafe { free(sf_empty) }
	}
	assert sf_empty.payload_len() == 0

	// Oversized payload fails with err_limit_exceeded
	mut big := []u8{len: 17, cap: 17, init: u8(1)}
	defer {
		unsafe { big.free() }
	}
	if mut bad := new_sensor_frame(spec, big) {
		bad.destroy()
		assert false, 'oversized payload must fail'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}

	// Clone independence
	mut sf_clone := &SensorFrame{}
	unsafe {
		*sf_clone = sf.clone()
	}
	assert sf_clone.is_valid()
	assert sf_clone.payload_digest().equal(expected_digest)
	sf_clone.destroy()
	sf_clone.destroy()
	assert !sf_clone.is_valid()
	unsafe { free(sf_clone) }

	// Freshness & copy_payload_into
	t_now := provenance.from_device_clock(1, 1_050_000_000)!
	assert_sensor_frame_checks(sf, t_now)!
}

fn test_clock_sync_delegation() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	clk := observe.manual_clock_ref(mc)!
	mut prov_state := MockTimesyncProvider{
		sample_mono: 1_000_000
	}
	provider := timesync.TimesyncProviderRef{
		self:    &prov_state
		poll_fn: mock_timesync_poll
		name:    'mock-ptp'
	}

	// Domain mismatch rejected
	bad_cfg := timesync.SyncConfig{
		protocol:           .ntp_v4
		domain:             .tai_ptp
		max_uncertainty_ns: 1_000_000
		max_step_ns:        1_000_000
		max_holdover_ns:    10_000_000
		holdover_enter_ns:  5_000_000
		clock:              clk
	}
	if mut bad := new_clock_sync(bad_cfg, provider) {
		bad.destroy()
		assert false, 'protocol/domain mismatch must fail'
	} else {
		assert errors.code_of(err) == err_clock_domain_mismatch
		errors.destroy_error(err)
	}

	cfg := timesync.SyncConfig{
		protocol:           .ptp_v2
		domain:             .tai_ptp
		max_uncertainty_ns: 1_000_000
		max_step_ns:        1_000_000
		max_holdover_ns:    10_000_000
		holdover_enter_ns:  5_000_000
		clock:              clk
	}
	mut cs := new_clock_sync(cfg, provider)!
	defer {
		cs.destroy()
	}
	assert cs.is_valid()

	mut ctx := bctx.background()
	st0 := cs.status()!
	assert st0.quality == .unsynchronized
	assert_clock_sync_locked(mut cs, 1_000_000, false)!

	st1 := cs.poll(mut ctx)!
	assert st1.quality == .locked
	assert_clock_sync_locked(mut cs, 1_000_000, true)!
	assert_clock_sync_locked(mut cs, 1, false)!

	// Provider failure translates to err_sync_failed
	prov_state.should_fail = true
	if _ := cs.poll(mut ctx) {
		assert false, 'failing provider must fail'
	} else {
		assert errors.code_of(err) == err_sync_failed
		errors.destroy_error(err)
	}

	// Direct sample ingest
	mut s := timesync.new_time_sample(timesync.TimeSample{
		protocol:           .ptp_v2
		domain:             .tai_ptp
		source_id:          'ptp-gm-02'
		t1_client_tx_ns:    2_000_000_000
		t2_server_rx_ns:    2_000_010_000
		t3_server_tx_ns:    2_000_020_000
		t4_client_rx_ns:    2_000_030_000
		root_dispersion_ns: 1_000
		stratum:            1
		observed_mono_ns:   2_000_000
	})!
	defer {
		s.destroy()
	}
	st2 := cs.ingest_sample(&s)!
	assert st2.quality == .locked
	assert st2.sample_count == 2
}

fn test_spatial_transforms_and_check_freshness() ! {
	world_f := new_frame_id('world')!
	base_f := new_frame_id('base_link')!
	other_f := new_frame_id('odom')!

	tr := spatial.new_transform(world_f, base_f, geometry.new_point3(2.0, 2.0, 0.0, units.unit_meter())!,
		spatial.quaternion_identity())!
	pt := geometry.new_point3(1.0, 2.0, 0.0, units.unit_meter())!
	out_pt := transform_point(tr, pt, base_f)!
	assert math.abs(out_pt.x() - 3.0) < 1e-12
	assert math.abs(out_pt.y() - 4.0) < 1e-12

	pose := spatial.new_pose(base_f, pt, spatial.quaternion_identity())!
	out_pose := transform_pose(tr, pose)!
	assert out_pose.frame().equals(world_f)
	assert math.abs(out_pose.position().x() - 3.0) < 1e-12

	if _ := transform_point(tr, pt, other_f) {
		assert false, 'frame mismatch must fail'
	} else {
		assert errors.code_of(err) == err_frame_mismatch
		errors.destroy_error(err)
	}

	pt_mm := geometry.new_point3(1000.0, 2000.0, 0.0, units.unit_millimeter())!
	if _ := transform_point(tr, pt_mm, base_f) {
		assert false, 'unit mismatch must fail'
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}

	// check_freshness usability & errors
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.advance(500 * time.millisecond)!
	t1 := provenance.from_instant(mc.monotonic_now()!)!

	pol := FreshnessPolicy{
		max_age:   1000 * time.millisecond
		usability: .valid_only
	}
	assert check_freshness(t0, t1, pol, quality.valid())! == 500 * time.millisecond

	q_unc := quality.uncertain(.comm_loss)!
	if _ := check_freshness(t0, t1, pol, q_unc) {
		assert false, 'uncertain rejected by valid_only'
	} else {
		assert errors.code_of(err) == err_unusable_quality
		errors.destroy_error(err)
	}

	q_unk := quality.unknown(.no_data)!
	pol_deg := FreshnessPolicy{
		max_age:   1000 * time.millisecond
		usability: .allow_degraded
	}
	if _ := check_freshness(t0, t1, pol_deg, q_unk) {
		assert false, 'unknown rejected by allow_degraded'
	} else {
		assert errors.code_of(err) == err_unusable_quality
		errors.destroy_error(err)
	}

	if _ := check_freshness(t1, t0, pol, quality.valid()) {
		assert false, 'future timestamp must fail'
	} else {
		assert errors.code_of(err) == err_future_timestamp
		errors.destroy_error(err)
	}
}

fn assert_robotics_overflow_not_fresh(js &JointState, sf &SensorFrame, t_far provenance.SampleTime) ! {
	jf := js.is_fresh_at(t_far, 1 * time.second)!
	assert !jf
	sff := sf.is_fresh_at(t_far, 1 * time.second)!
	assert !sff
}

fn test_hardening_freshness_overflow_staleness() ! {
	t0 := provenance.from_device_clock(7, u64(100))!
	t_far := provenance.from_device_clock(7, u64(max_i64) + u64(1000))!
	frame := new_frame_id('base_link')!

	// check_freshness must classify provenance.err_overflow (> max_i64 ns stale) as err_stale_data.
	pol := FreshnessPolicy{
		max_age:   1 * time.second
		usability: .valid_only
	}
	if _ := check_freshness(t0, t_far, pol, quality.valid()) {
		assert false, 'overflowing age must fail with err_stale_data'
	} else {
		assert errors.code_of(err) == err_stale_data
		errors.destroy_error(err)
	}

	mut specs := []JointSampleSpec{cap: 1}
	unsafe { specs.flags.set(.noslices) }
	defer {
		unsafe { specs.free() }
	}
	specs << JointSampleSpec{
		name:    'j0'
		kind:    .fixed
		quality: quality.valid()
	}
	mut js := &JointState{}
	defer {
		js.destroy()
		unsafe { free(js) }
	}
	unsafe {
		*js = new_joint_state(JointStateConfig{
			robot_id:    'bot'
			frame:       frame
			observed_at: t0
			quality:     quality.valid()
			revision:    1
			max_joints:  2
		}, specs)!
	}
	mut sf := &SensorFrame{}
	defer {
		sf.destroy()
		unsafe { free(sf) }
	}
	unsafe {
		*sf = new_sensor_frame(SensorFrameSpec{
			sensor_id:         's0'
			frame:             frame
			source_id:         'dev.s0'
			observed_at:       t0
			received_at:       t0
			sequence:          1
			quality:           quality.valid()
			unit:              units.unit_byte()
			max_payload_bytes: 16
		}, []u8{})!
	}
	// JointState.is_fresh_at and SensorFrame.is_fresh_at must return false (not error) on overflow age.
	assert_robotics_overflow_not_fresh(js, sf, t_far)!
}
