module dataset

import ai.eval as aieval
import base.errors
import codec.schema
import geometry.spatial
import inspect
import kernels.units
import observations.provenance
import observations.quality
import robotics
import security.privacy

fn make_test_manifest(cls privacy.DataClassification, clr privacy.ExportClearance, consented bool, redacted bool) !DatasetManifest {
	mut pdata := [u8(0x01), 0x02, 0x03]
	defer {
		unsafe { pdata.free() }
	}
	return new_dataset_manifest(DatasetManifestSpec{
		dataset_id:        'ds-01'
		version:           '1.0.0'
		license_spdx:      'Apache-2.0'
		canonical_path:    '/datasets/ds-01'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		provenance_issuer: 'radoxv-lab'
		provenance_digest: inspect.sha256_bytes(pdata)
		classification:    cls
		export_clearance:  clr
		consent_verified:  consented
		redacted:          redacted
	})
}

fn make_test_sensor_frame(sid string, frame spatial.FrameId, dom_id u64, ts_ns u64, seq u64) !robotics.SensorFrame {
	t := provenance.from_device_clock(dom_id, ts_ns)!
	mut payload := [u8(0x10), 0x20, 0x30]
	defer {
		unsafe { payload.free() }
	}
	return robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         sid
		frame:             frame
		source_id:         'dev.cam.01'
		observed_at:       t
		received_at:       t
		sequence:          seq
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 128
	}, payload)
}

fn test_dataset_honest_predicates_and_privacy() ! {
	assert !allows_cross_split_leakage()
	assert !strips_provenance_on_split()

	if mut m := make_test_manifest(.pii, .internal_only, true, false) {
		m.destroy()
		assert false, 'unredacted pii must fail'
	} else {
		assert errors.code_of(err) == err_privacy_violation
		errors.destroy_error(err)
	}

	if mut m := make_test_manifest(.pii, .public_export, true, true) {
		m.destroy()
		assert false, 'public export of pii must fail'
	} else {
		assert errors.code_of(err) == err_privacy_violation
		errors.destroy_error(err)
	}

	mut ok_m := make_test_manifest(.pii, .internal_only, true, true)!
	defer {
		ok_m.destroy()
	}
	assert ok_m.is_valid()
	assert ok_m.dataset_id() == 'ds-01'
	assert ok_m.license_spdx() == 'Apache-2.0'
	assert ok_m.classification() == .pii
}

fn test_dataset_manifest_encode_decode_and_atomic_undersized() ! {
	mut m := make_test_manifest(.internal, .internal_only, true, true)!
	defer {
		m.destroy()
	}
	mut buf := []u8{len: 512, cap: 512, init: u8(0)}
	defer {
		unsafe { buf.free() }
	}
	n := m.encode_into(mut buf)!
	assert n > 0

	mut decoded := decode_manifest(buf[..n], 512)!
	defer {
		decoded.destroy()
	}
	assert decoded.digest().equal(m.digest())
	assert decoded.dataset_id() == m.dataset_id()

	// Undersized dst must fail atomically without modifying dst
	mut small := []u8{len: 4, cap: 4, init: u8(0x5a)}
	defer {
		unsafe { small.free() }
	}
	if _ := m.encode_into(mut small) {
		assert false, 'undersized dst must fail'
	} else {
		assert errors.code_of(err) == err_buffer_too_small
		errors.destroy_error(err)
	}
	assert small[0] == 0x5a && small[3] == 0x5a

	// Corrupt byte fails with err_corrupt_manifest
	buf[n - 1] = u8(buf[n - 1] ^ 0xff)
	if mut bad := decode_manifest(buf[..n], 512) {
		bad.destroy()
		assert false, 'corrupt manifest must fail'
	} else {
		assert errors.code_of(err) == err_corrupt_manifest
		errors.destroy_error(err)
	}
}

fn test_dataset_episode_missing_samples_and_splits() ! {
	frame := spatial.new_frame_id('cam')!
	mut sf1 := &robotics.SensorFrame{}
	unsafe {
		*sf1 = make_test_sensor_frame('cam-1', frame, 7, 1000, 1)!
	}
	defer {
		sf1.destroy()
		unsafe { free(sf1) }
	}
	mut sf2 := &robotics.SensorFrame{}
	unsafe {
		*sf2 = make_test_sensor_frame('cam-1', frame, 7, 3000, 3)!
	}
	defer {
		sf2.destroy()
		unsafe { free(sf2) }
	}
	t_miss := provenance.from_device_clock(7, 2000)!

	mut s1 := &EpisodeSample{}
	unsafe {
		*s1 = new_present_sample(sf1)!
	}
	defer {
		s1.destroy()
		unsafe { free(s1) }
	}
	mut s_miss := &EpisodeSample{}
	unsafe {
		*s_miss = new_missing_sample(frame, t_miss, .comm_loss)!
	}
	defer {
		s_miss.destroy()
		unsafe { free(s_miss) }
	}
	mut s2 := &EpisodeSample{}
	unsafe {
		*s2 = new_present_sample(sf2)!
	}
	defer {
		s2.destroy()
		unsafe { free(s2) }
	}
	assert s_miss.is_missing()
	assert s_miss.missing_reason() == .comm_loss

	mut arr1 := [s1, s_miss, s2]
	defer {
		unsafe { arr1.free() }
	}
	mut ep1 := &Episode{}
	unsafe {
		*ep1 = new_episode(EpisodeSpec{
			episode_id: 'ep-1'
			group_id:   'grp-a'
			frame:      frame
		}, arr1, 8)!
	}
	defer {
		ep1.destroy()
		unsafe { free(ep1) }
	}
	assert ep1.present_count() == 2
	assert ep1.missing_count() == 1
	assert ep1.sample_count() == 3

	mut arr2 := [s1]
	defer {
		unsafe { arr2.free() }
	}
	mut ep2 := &Episode{}
	unsafe {
		*ep2 = new_episode(EpisodeSpec{
			episode_id: 'ep-2'
			group_id:   'grp-a'
			frame:      frame
		}, arr2, 8)!
	}
	defer {
		ep2.destroy()
		unsafe { free(ep2) }
	}
	mut arr3 := [s2]
	defer {
		unsafe { arr3.free() }
	}
	mut ep3 := &Episode{}
	unsafe {
		*ep3 = new_episode(EpisodeSpec{
			episode_id: 'ep-3'
			group_id:   'grp-b'
			frame:      frame
		}, arr3, 8)!
	}
	defer {
		ep3.destroy()
		unsafe { free(ep3) }
	}

	mut man := &DatasetManifest{}
	unsafe {
		*man = make_test_manifest(.public_data, .public_export, false, false)!
	}
	defer {
		man.destroy()
		unsafe { free(man) }
	}
	mut ds := new_dataset(DatasetConfig{
		max_episodes:            8
		max_samples_per_episode: 8
		clock_domain:            .external_device
		clock_domain_id:         7
	}, man)!
	defer {
		ds.destroy()
	}
	ds.add_episode(ep1)!
	ds.add_episode(ep2)!
	ds.add_episode(ep3)!

	// Duplicate episode_id fails
	if _ := ds.add_episode(ep1) {
		assert false, 'duplicate episode must fail'
	} else {
		assert errors.code_of(err) == err_duplicate_episode
		errors.destroy_error(err)
	}

	// Bad bps fails
	bad_rule := SplitRule{
		strategy:       .deterministic_group_hash
		seed:           1
		train_bps:      5000
		validation_bps: 3000
		test_bps:       1000
	}
	if _ := bad_rule.validate() {
		assert false, 'bps != 10000 must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	mut summary := &SplitSummary{}
	unsafe {
		*summary = ds.assign_splits(SplitRule{
			strategy:       .deterministic_group_hash
			seed:           42
			train_bps:      7000
			validation_bps: 1500
			test_bps:       1500
		})!
	}
	defer {
		summary.destroy()
		unsafe { free(summary) }
	}
	assert !summary.group_leakage_detected()
	assert summary.assignment_count() == 3
	verify_no_leakage(summary)!

	// Verify leakage detection catches cross-split group
	mut bad_specs := [
		SplitAssignmentSpec{
			episode_id: 'e1'
			group_id:   'g1'
			split:      aieval.DatasetSplit.train
		},
		SplitAssignmentSpec{
			episode_id: 'e2'
			group_id:   'g1'
			split:      aieval.DatasetSplit.test
		},
	]
	defer {
		unsafe { bad_specs.free() }
	}
	if _ := verify_assignments_no_leakage(bad_specs) {
		assert false, 'cross-split group must fail with err_data_leakage'
	} else {
		assert errors.code_of(err) == err_data_leakage
		errors.destroy_error(err)
	}
}

fn make_ep_for_split_test(ep_id string, grp_id string, frame spatial.FrameId, ts_ns u64) !Episode {
	mut sf := &robotics.SensorFrame{}
	unsafe {
		*sf = make_test_sensor_frame('cam', frame, 3, ts_ns, 1) or {
			free(sf)
			return err
		}
	}
	mut s := &EpisodeSample{}
	unsafe {
		*s = new_present_sample(sf) or {
			free(s)
			sf.destroy()
			free(sf)
			return err
		}
	}
	mut arr := [s]
	ep := new_episode(EpisodeSpec{
		episode_id: ep_id
		group_id:   grp_id
		frame:      frame
	}, arr, 8) or {
		unsafe {
			arr.free()
			s.destroy()
			free(s)
			sf.destroy()
			free(sf)
		}
		return err
	}
	unsafe {
		arr.free()
		s.destroy()
		free(s)
		sf.destroy()
		free(sf)
	}
	return ep
}

fn check_chronological_zero_weight(mut ds1 Dataset, m &DatasetManifest, frame spatial.FrameId, rule_zero_test SplitRule) ! {
	mut e1 := &Episode{}
	unsafe {
		*e1 = make_ep_for_split_test('ep-1', 'grp-1', frame, 1_000)!
	}
	ds1.add_episode(e1)!
	e1.destroy()
	unsafe { free(e1) }
	mut sum1 := ds1.assign_splits(rule_zero_test)!
	assert sum1.test_count() == 0
	assert sum1.train_count() == 1
	sum1.destroy()

	// 3 groups with test_bps == 0 must also yield test_count() == 0
	mut e2 := &Episode{}
	unsafe {
		*e2 = make_ep_for_split_test('ep-2', 'grp-2', frame, 2_000)!
	}
	ds1.add_episode(e2)!
	e2.destroy()
	unsafe { free(e2) }
	mut e3 := &Episode{}
	unsafe {
		*e3 = make_ep_for_split_test('ep-3', 'grp-3', frame, 3_000)!
	}
	ds1.add_episode(e3)!
	e3.destroy()
	unsafe { free(e3) }
	mut sum3 := ds1.assign_splits(rule_zero_test)!
	assert sum3.test_count() == 0
	assert sum3.train_count() + sum3.validation_count() == 3
	sum3.destroy()

	// Non-canonical boolean byte (2) in encoded manifest must fail with err_corrupt_manifest
	mut buf := []u8{len: 512, cap: 512}
	unsafe { buf.flags.set(.noslices) }
	n := m.encode_into(mut buf) or {
		unsafe { buf.free() }
		return err
	}
	// consent_verified and redacted sit immediately before the 32-byte trailing manifest_digest
	buf[n - 34] = u8(2)
	if mut bad_m := decode_manifest(buf[..n], 512) {
		bad_m.destroy()
		unsafe { buf.free() }
		assert false, 'non-canonical boolean byte must fail'
	} else {
		assert errors.code_of(err) == err_corrupt_manifest
		errors.destroy_error(err)
	}
	unsafe { buf.free() }
}

fn test_dataset_chronological_zero_weight_and_canonical_bool() ! {
	mut m := &DatasetManifest{}
	unsafe {
		*m = make_test_manifest(.internal, .internal_only, false, false)!
	}
	rule_zero_test := SplitRule{
		strategy:       .chronological_group_cut
		seed:           1
		train_bps:      5000
		validation_bps: 5000
		test_bps:       0
	}

	// 1 group with test_bps == 0 must yield test_count() == 0
	mut ds1 := new_dataset(DatasetConfig{
		max_episodes:            8
		max_samples_per_episode: 8
		clock_domain:            .external_device
		clock_domain_id:         3
	}, m)!
	frame := spatial.new_frame_id('cam_front')!
	check_chronological_zero_weight(mut ds1, m, frame, rule_zero_test)!
	ds1.destroy()
	m.destroy()
	unsafe { free(m) }
}
