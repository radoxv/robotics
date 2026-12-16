module dataset

import ai.eval as aieval
import base.clock
import base.errors
import codec.schema
import geometry.spatial
import inspect
import kernels.units
import observations.provenance
import observations.quality
import robotics
import security.privacy
import time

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

fn make_ds_indexed_id(prefix string, idx int) string {
	mut digits := [20]u8{}
	mut dlen := 0
	mut v := idx
	if v == 0 {
		digits[0] = `0`
		dlen = 1
	} else {
		for v > 0 {
			digits[dlen] = u8(`0` + (v % 10))
			v /= 10
			dlen++
		}
	}
	total := prefix.len + dlen
	mut raw := unsafe { malloc_noscan(total + 1) }
	for i := 0; i < prefix.len; i++ {
		unsafe {
			raw[i] = prefix[i]
		}
	}
	for i := 0; i < dlen; i++ {
		unsafe {
			raw[prefix.len + i] = digits[dlen - 1 - i]
		}
	}
	unsafe {
		raw[total] = 0
		return raw.vstring_with_len(total)
	}
}

fn test_episode_digest_v2_wall_metadata_and_missing_sample_reasons() ! {
	f := spatial.new_frame_id('base_link')!
	// F2: new_missing_sample rejects .unset and .ok fail-closed.
	w1 := clock.new_timestamp(1700000000, 0, 0, .utc_z, 9, .system_utc)!
	w2 := clock.new_timestamp(1700000000, 1, 0, .utc_z, 9, .system_utc)!
	w_neg := clock.new_timestamp(-1, 999_999_999, 0, .utc_z, 9, .system_utc)!
	w_off := clock.new_timestamp(1700000000, 0, 60, .fixed_offset, 3, .manual)!
	tw1 := provenance.from_wall(w1)!
	tw2 := provenance.from_wall(w2)!
	tw_neg := provenance.from_wall(w_neg)!
	tw_off := provenance.from_wall(w_off)!

	if mut bad_unset := new_missing_sample(f, tw1, .unset) {
		bad_unset.destroy()
		assert false, '.unset reason must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
	if mut bad_ok := new_missing_sample(f, tw1, .ok) {
		bad_ok.destroy()
		assert false, '.ok reason must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	// F1: distinct .wall_utc timestamps must produce distinct v2 digests (no longer v0.1.0 9f453929... collision).
	mut sm1 := &EpisodeSample{}
	defer {
		sm1.destroy()
		unsafe { free(sm1) }
	}
	sm1_v := new_missing_sample(f, tw1, .comm_loss)!
	unsafe {
		*sm1 = sm1_v
	}
	mut sm2 := &EpisodeSample{}
	defer {
		sm2.destroy()
		unsafe { free(sm2) }
	}
	sm2_v := new_missing_sample(f, tw2, .comm_loss)!
	unsafe {
		*sm2 = sm2_v
	}
	mut sm3 := &EpisodeSample{}
	defer {
		sm3.destroy()
		unsafe { free(sm3) }
	}
	sm3_v := new_missing_sample(f, tw_neg, .comm_loss)!
	unsafe {
		*sm3 = sm3_v
	}
	mut sm4 := &EpisodeSample{}
	defer {
		sm4.destroy()
		unsafe { free(sm4) }
	}
	sm4_v := new_missing_sample(f, tw_off, .comm_loss)!
	unsafe {
		*sm4 = sm4_v
	}
	mut a1 := [sm1]
	mut a2 := [sm2]
	mut a3 := [sm3]
	mut a4 := [sm4]
	defer {
		unsafe {
			a1.free()
			a2.free()
			a3.free()
			a4.free()
		}
	}
	spec := EpisodeSpec{
		episode_id: 'ep-1'
		group_id:   'g-1'
		frame:      f
	}
	mut ep_w1 := &Episode{}
	defer {
		ep_w1.destroy()
		unsafe { free(ep_w1) }
	}
	ep_w1_v := new_episode(spec, a1, 4)!
	unsafe {
		*ep_w1 = ep_w1_v
	}
	mut ep_w2 := &Episode{}
	defer {
		ep_w2.destroy()
		unsafe { free(ep_w2) }
	}
	ep_w2_v := new_episode(spec, a2, 4)!
	unsafe {
		*ep_w2 = ep_w2_v
	}
	mut ep_w3 := &Episode{}
	defer {
		ep_w3.destroy()
		unsafe { free(ep_w3) }
	}
	ep_w3_v := new_episode(spec, a3, 4)!
	unsafe {
		*ep_w3 = ep_w3_v
	}
	mut ep_w4 := &Episode{}
	defer {
		ep_w4.destroy()
		unsafe { free(ep_w4) }
	}
	ep_w4_v := new_episode(spec, a4, 4)!
	unsafe {
		*ep_w4 = ep_w4_v
	}
	v010_collision := inspect.digest_from_hex('9f4539290b5de6b102c180fc26585503a09998d9a92551068b30e4fa669614f9')!
	assert !ep_w1.digest().equal(v010_collision)
	assert !ep_w1.digest().equal(ep_w2.digest())
	assert !ep_w1.digest().equal(ep_w3.digest())
	assert !ep_w2.digest().equal(ep_w3.digest())
	assert !ep_w1.digest().equal(ep_w4.digest())

	// A9: correlated wall() on device clock and SensorFrame metadata (sensor_id, sequence, quality, received_at)
	// must all influence Episode.digest().
	t_dev_a := provenance.from_device_clock_with_wall(7, 1000, w1)!
	t_dev_b := provenance.from_device_clock_with_wall(7, 1000, w2)!
	t_dev_recv := provenance.from_device_clock_with_wall(7, 1500, w1)!
	pay := [u8(0x10), 0x20, 0x30]
	defer {
		unsafe { pay.free() }
	}
	mut sf_a := &robotics.SensorFrame{}
	defer {
		sf_a.destroy()
		unsafe { free(sf_a) }
	}
	sf_a_v := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam-1'
		frame:             f
		source_id:         'dev.cam.01'
		observed_at:       t_dev_a
		received_at:       t_dev_a
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	unsafe {
		*sf_a = sf_a_v
	}
	mut sf_wall_diff := &robotics.SensorFrame{}
	defer {
		sf_wall_diff.destroy()
		unsafe { free(sf_wall_diff) }
	}
	sf_wd_v := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam-1'
		frame:             f
		source_id:         'dev.cam.01'
		observed_at:       t_dev_b
		received_at:       t_dev_b
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	unsafe {
		*sf_wall_diff = sf_wd_v
	}
	mut sf_meta_diff := &robotics.SensorFrame{}
	defer {
		sf_meta_diff.destroy()
		unsafe { free(sf_meta_diff) }
	}
	sf_md_v := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam-2'
		frame:             f
		source_id:         'dev.cam.01'
		observed_at:       t_dev_a
		received_at:       t_dev_recv
		sequence:          2
		quality:           quality.uncertain(.comm_loss)!
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, pay)!
	unsafe {
		*sf_meta_diff = sf_md_v
	}
	mut sp_a := &EpisodeSample{}
	defer {
		sp_a.destroy()
		unsafe { free(sp_a) }
	}
	sp_a_v := new_present_sample(sf_a)!
	unsafe {
		*sp_a = sp_a_v
	}
	mut sp_wd := &EpisodeSample{}
	defer {
		sp_wd.destroy()
		unsafe { free(sp_wd) }
	}
	sp_wd_v := new_present_sample(sf_wall_diff)!
	unsafe {
		*sp_wd = sp_wd_v
	}
	mut sp_md := &EpisodeSample{}
	defer {
		sp_md.destroy()
		unsafe { free(sp_md) }
	}
	sp_md_v := new_present_sample(sf_meta_diff)!
	unsafe {
		*sp_md = sp_md_v
	}
	mut pa := [sp_a]
	mut pwd := [sp_wd]
	mut pmd := [sp_md]
	defer {
		unsafe {
			pa.free()
			pwd.free()
			pmd.free()
		}
	}
	mut ep_pa := &Episode{}
	defer {
		ep_pa.destroy()
		unsafe { free(ep_pa) }
	}
	ep_pa_v := new_episode(spec, pa, 4)!
	unsafe {
		*ep_pa = ep_pa_v
	}
	mut ep_pwd := &Episode{}
	defer {
		ep_pwd.destroy()
		unsafe { free(ep_pwd) }
	}
	ep_pwd_v := new_episode(spec, pwd, 4)!
	unsafe {
		*ep_pwd = ep_pwd_v
	}
	mut ep_pmd := &Episode{}
	defer {
		ep_pmd.destroy()
		unsafe { free(ep_pmd) }
	}
	ep_pmd_v := new_episode(spec, pmd, 4)!
	unsafe {
		*ep_pmd = ep_pmd_v
	}
	assert !ep_pa.digest().equal(ep_pwd.digest())
	assert !ep_pa.digest().equal(ep_pmd.digest())

	// A7: exact-fit manifest encode_into buffer must succeed (no +15 B over-budget rejection).
	mut m := make_test_manifest(.internal, .internal_only, true, true)!
	defer {
		m.destroy()
	}
	mut big := []u8{len: 512, cap: 512}
	unsafe { big.flags.set(.noslices) }
	defer {
		unsafe { big.free() }
	}
	exact_len := m.encode_into(mut big)!
	mut exact_buf := []u8{len: exact_len, cap: exact_len}
	unsafe { exact_buf.flags.set(.noslices) }
	defer {
		unsafe { exact_buf.free() }
	}
	assert m.encode_into(mut exact_buf)! == exact_len
}

fn test_split_snapshot_binding_and_duplicate_episode_leakage() ! {
	// A4: verify_assignments_no_leakage rejects duplicate episode_id even across distinct groups/splits.
	mut dup_ep := [
		SplitAssignmentSpec{
			episode_id: 'ep-dup'
			group_id:   'g-1'
			split:      aieval.DatasetSplit.train
		},
		SplitAssignmentSpec{
			episode_id: 'ep-dup'
			group_id:   'g-2'
			split:      aieval.DatasetSplit.test
		},
	]
	defer {
		unsafe { dup_ep.free() }
	}
	if _ := verify_assignments_no_leakage(dup_ep) {
		assert false, 'duplicate episode_id across groups/splits must fail'
	} else {
		assert errors.code_of(err) == err_data_leakage
		errors.destroy_error(err)
	}

	// A4: SplitSummary dataset_digest binds to the exact Dataset snapshot; adding an episode invalidates it.
	mut m := &DatasetManifest{}
	defer {
		m.destroy()
		unsafe { free(m) }
	}
	m_v := make_test_manifest(.internal, .internal_only, true, true)!
	unsafe {
		*m = m_v
	}
	mut ds := new_dataset(DatasetConfig{
		max_episodes:            8
		max_samples_per_episode: 4
		clock_domain:            .external_device
		clock_domain_id:         3
	}, m)!
	defer {
		ds.destroy()
	}
	frame := spatial.new_frame_id('cam')!
	mut e1 := &Episode{}
	defer {
		e1.destroy()
		unsafe { free(e1) }
	}
	e1_v := make_ep_for_split_test('ep-s1', 'g-1', frame, 1000)!
	unsafe {
		*e1 = e1_v
	}
	ds.add_episode(e1)!
	mut sum := ds.assign_splits(SplitRule{
		strategy:       .chronological_group_cut
		seed:           1
		train_bps:      0
		validation_bps: 0
		test_bps:       10000
	})!
	defer {
		sum.destroy()
	}
	assert sum.dataset_digest().equal(ds.snapshot_digest()!)
	ds.verify_split_matches(&sum)!

	mut e2 := &Episode{}
	defer {
		e2.destroy()
		unsafe { free(e2) }
	}
	e2_v := make_ep_for_split_test('ep-s2', 'g-2', frame, 2000)!
	unsafe {
		*e2 = e2_v
	}
	ds.add_episode(e2)!
	if _ := ds.verify_split_matches(&sum) {
		assert false, 'stale split summary after add_episode must fail'
	} else {
		assert errors.code_of(err) == err_data_leakage
		errors.destroy_error(err)
	}
}

fn ds_writer_worker(ds_ptr &Dataset, worker_id int, count int, frame spatial.FrameId) {
	mut ds := unsafe { &Dataset(ds_ptr) }
	for i := 0; i < count; i++ {
		idx := worker_id * 100 + i
		eid := make_ds_indexed_id('conc-ep-', idx)
		gid := make_ds_indexed_id('conc-g-', idx)
		mut ep := &Episode{}
		if ep_v := make_ep_for_split_test(eid, gid, frame, u64(1000 + idx)) {
			unsafe {
				*ep = ep_v
			}
			ds.add_episode(ep) or { errors.destroy_error(err) }
			ep.destroy()
		} else {
			errors.destroy_error(err)
		}
		unsafe {
			free(ep)
			eid.free()
			gid.free()
		}
	}
}

fn ds_reader_worker(ds_ptr &Dataset, iters int) {
	mut ds := unsafe { &Dataset(ds_ptr) }
	rule := SplitRule{
		strategy:       .chronological_group_cut
		seed:           7
		train_bps:      5000
		validation_bps: 2500
		test_bps:       2500
	}
	for _ in 0 .. iters {
		cnt := ds.episode_count()
		if cnt > 0 {
			mut ep := &Episode{}
			if ep_v := ds.episode_at(cnt - 1) {
				unsafe {
					*ep = ep_v
				}
				ep.destroy()
			} else {
				errors.destroy_error(err)
			}
			unsafe { free(ep) }
			if mut sp := ds.assign_splits(rule) {
				sp.destroy()
			} else {
				errors.destroy_error(err)
			}
		}
		time.sleep(100 * time.microsecond)
	}
}

fn test_dataset_concurrent_spawn_access() ! {
	mut m := &DatasetManifest{}
	defer {
		m.destroy()
		unsafe { free(m) }
	}
	m_v := make_test_manifest(.internal, .internal_only, true, true)!
	unsafe {
		*m = m_v
	}
	mut ds := &Dataset{}
	defer {
		ds.destroy()
		unsafe { free(ds) }
	}
	ds_v := new_dataset(DatasetConfig{
		max_episodes:            128
		max_samples_per_episode: 4
		clock_domain:            .external_device
		clock_domain_id:         3
	}, m)!
	unsafe {
		*ds = ds_v
	}
	frame := spatial.new_frame_id('cam')!
	t1 := spawn ds_writer_worker(ds, 1, 16, frame)
	t2 := spawn ds_writer_worker(ds, 2, 16, frame)
	t3 := spawn ds_reader_worker(ds, 20)
	t1.wait()
	t2.wait()
	t3.wait()
	assert ds.episode_count() == 32
	mut final_sp := ds.assign_splits(SplitRule{
		strategy:       .chronological_group_cut
		seed:           7
		train_bps:      5000
		validation_bps: 2500
		test_bps:       2500
	})!
	defer {
		final_sp.destroy()
	}
	verify_no_leakage(&final_sp)!
}

fn oracle_sort_group_buckets_stable(mut a []GroupBucket) {
	// Simple O(G^2) stable insertion sort reference oracle over compare_in_domain + group_id.
	for i := 1; i < a.len; i++ {
		val := a[i]
		mut j := i - 1
		for j >= 0 {
			cmp := a[j].earliest.compare_in_domain(val.earliest) or {
				errors.destroy_error(err)
				0
			}
			gt := if cmp != 0 { cmp > 0 } else { a[j].group_id > val.group_id }
			if !gt {
				break
			}
			a[j + 1] = a[j]
			j--
		}
		a[j + 1] = val
	}
}

fn assert_group_sort_matches_oracle(input []GroupBucket) {
	n := input.len
	mut got := []GroupBucket{len: n, cap: n}
	mut exp := []GroupBucket{len: n, cap: n}
	unsafe {
		got.flags.set(.noslices)
		exp.flags.set(.noslices)
	}
	defer {
		unsafe {
			got.free()
			exp.free()
		}
	}
	for i := 0; i < n; i++ {
		got[i] = input[i]
		exp[i] = input[i]
	}
	sort_group_buckets_stable(mut got)
	oracle_sort_group_buckets_stable(mut exp)
	assert got.len == exp.len
	for i := 0; i < n; i++ {
		assert got[i].orig_idx == exp[i].orig_idx
		assert got[i].group_id == exp[i].group_id
	}
}

fn run_ad85_pattern_case(sz int, mode int, label_pool []string, seed u64) !u64 {
	mut arr := []GroupBucket{len: sz, cap: if sz > 0 { sz } else { 1 }}
	unsafe { arr.flags.set(.noslices) }
	defer {
		unsafe { arr.free() }
	}
	mut rng := seed
	for i := 0; i < sz; i++ {
		mut ts := u64(i + 1) * 100
		mut gid := label_pool[i % label_pool.len]
		if mode == 1 {
			ts = u64(sz - i) * 100
		} else if mode == 2 {
			ts = u64(i + 1) * 100
			if i % 20 == 7 && i > 2 {
				ts = u64(i - 2) * 100
			}
		} else if mode == 3 {
			rng = rng * u64(6364136223846793005) + u64(1442695040888963407)
			ts = (rng % u64(23)) * 100 + 100
			gid = label_pool[int((rng >> 16) % u64(label_pool.len))]
		} else if mode == 4 {
			ts = u64(5000)
			gid = label_pool[(sz - 1 - i) % 8]
		}
		arr[i] = GroupBucket{
			group_id: gid
			earliest: provenance.from_device_clock(7, ts)!
			orig_idx: i
		}
	}
	assert_group_sort_matches_oracle(arr)
	return rng
}

fn add_ad85_test_episode(mut ds Dataset, idx int, frame spatial.FrameId) ! {
	eid := make_ds_indexed_id('ep-a-', idx)
	gid := make_ds_indexed_id('g-', idx / 2)
	defer {
		unsafe {
			eid.free()
			gid.free()
		}
	}
	mut ep := &Episode{}
	defer {
		ep.destroy()
		unsafe { free(ep) }
	}
	ep_v := make_ep_for_split_test(eid, gid, frame, u64(1000 + idx * 50))!
	unsafe {
		*ep = ep_v
	}
	ds.add_episode(ep)!
}

fn assert_ad85_assignment_pair_equal(sum_s &SplitSummary, idx_s int, sum_r &SplitSummary, idx_r int) ! {
	mut a := sum_s.assignment_at(idx_s)!
	defer {
		a.destroy()
	}
	mut b := sum_r.assignment_at(idx_r)!
	defer {
		b.destroy()
	}
	assert a.episode_id() == b.episode_id()
	assert a.group_id() == b.group_id()
	assert a.split() == b.split()
}

fn test_ad85_natural_run_merge_differential_oracle_and_stability() ! {
	// 1. Descending run with duplicate (earliest, group_id) keys must preserve original relative order.
	t10 := provenance.from_device_clock(7, 1000)!
	t20 := provenance.from_device_clock(7, 2000)!
	t30 := provenance.from_device_clock(7, 3000)!
	mut dup_desc := [
		GroupBucket{
			group_id: 'g-c'
			earliest: t30
			orig_idx: 0
		},
		GroupBucket{
			group_id: 'g-b'
			earliest: t20
			orig_idx: 1
		},
		GroupBucket{
			group_id: 'g-b'
			earliest: t20
			orig_idx: 2
		},
		GroupBucket{
			group_id: 'g-b'
			earliest: t20
			orig_idx: 3
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t10
			orig_idx: 4
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t10
			orig_idx: 5
		},
	]
	defer {
		unsafe { dup_desc.free() }
	}
	assert_group_sort_matches_oracle(dup_desc)

	// 2. Wall UTC domain including pre-1970 negative unix seconds and sub-second nanosecond tie-breaks.
	w_neg := provenance.from_wall(clock.new_timestamp(-100, 900_000_000, 0, .utc_z, 9,
		.system_utc)!)!
	w_neg2 := provenance.from_wall(clock.new_timestamp(-100, 100_000_000, 0, .utc_z, 9,
		.system_utc)!)!
	w_zero := provenance.from_wall(clock.new_timestamp(0, 0, 0, .utc_z, 9, .system_utc)!)!
	w_pos := provenance.from_wall(clock.new_timestamp(1700000000, 500, 0, .utc_z, 9, .system_utc)!)!
	mut wall_cases := [
		GroupBucket{
			group_id: 'w-3'
			earliest: w_pos
			orig_idx: 0
		},
		GroupBucket{
			group_id: 'w-2'
			earliest: w_zero
			orig_idx: 1
		},
		GroupBucket{
			group_id: 'w-1'
			earliest: w_neg
			orig_idx: 2
		},
		GroupBucket{
			group_id: 'w-0'
			earliest: w_neg2
			orig_idx: 3
		},
		GroupBucket{
			group_id: 'w-1'
			earliest: w_neg
			orig_idx: 4
		},
	]
	defer {
		unsafe { wall_cases.free() }
	}
	assert_group_sort_matches_oracle(wall_cases)

	// 3. Multi-size / multi-pattern differential oracle (sorted, reversed, nearly95, random, heavy ties).
	mut label_pool := []string{cap: 64}
	unsafe { label_pool.flags.set(.noslices) }
	for k := 0; k < 64; k++ {
		label_pool << make_ds_indexed_id('grp-', k)
	}
	defer {
		unsafe { label_pool.free() }
	}
	mut sizes := [0, 1, 2, 15, 16, 17, 31, 32, 33, 65, 257]
	defer {
		unsafe { sizes.free() }
	}
	mut rng := u64(0x9e3779b97f4a7c15)
	for sz in sizes {
		for mode := 0; mode < 5; mode++ {
			rng = run_ad85_pattern_case(sz, mode, label_pool, rng)!
		}
	}

	// 4. End-to-end assign_splits(.chronological_group_cut) parity across sorted, reversed, and scrambled orders.
	frame := spatial.new_frame_id('cam_front')!
	mut man := &DatasetManifest{}
	defer {
		man.destroy()
		unsafe { free(man) }
	}
	man_v := make_test_manifest(.public_data, .internal_only, false, false)!
	unsafe {
		*man = man_v
	}
	rule := SplitRule{
		strategy:       .chronological_group_cut
		seed:           11
		train_bps:      6000
		validation_bps: 2000
		test_bps:       2000
	}
	mut ds_sorted := new_dataset(DatasetConfig{
		max_episodes:            128
		max_samples_per_episode: 4
		clock_domain:            .external_device
		clock_domain_id:         3
	}, man)!
	defer {
		ds_sorted.destroy()
	}
	mut ds_rev := new_dataset(DatasetConfig{
		max_episodes:            128
		max_samples_per_episode: 4
		clock_domain:            .external_device
		clock_domain_id:         3
	}, man)!
	defer {
		ds_rev.destroy()
	}
	for i := 0; i < 40; i++ {
		add_ad85_test_episode(mut ds_sorted, i, frame)!
		add_ad85_test_episode(mut ds_rev, 39 - i, frame)!
	}
	mut sum_s := ds_sorted.assign_splits(rule)!
	defer {
		sum_s.destroy()
	}
	mut sum_r := ds_rev.assign_splits(rule)!
	defer {
		sum_r.destroy()
	}
	verify_no_leakage(&sum_s)!
	verify_no_leakage(&sum_r)!
	assert sum_s.train_count() == sum_r.train_count()
	assert sum_s.validation_count() == sum_r.validation_count()
	assert sum_s.test_count() == sum_r.test_count()
	// Every episode gets the exact same split regardless of ingestion order.
	for i := 0; i < sum_s.assignment_count(); i++ {
		assert_ad85_assignment_pair_equal(&sum_s, i, &sum_r, sum_r.assignment_count() - 1 - i)!
	}

	// 5. Genuinely scrambled, interleaved multi-episode group ingestion verified against independent oracle.
	//    Groups: g-early (earliest 100), g-mid (earliest 200), g-late (earliest 300), g-last (earliest 400).
	//    Episodes are ingested scrambled with late episodes of g-early arriving after early episodes of g-last.
	mut ds_scram := new_dataset(DatasetConfig{
		max_episodes:            32
		max_samples_per_episode: 4
		clock_domain:            .external_device
		clock_domain_id:         3
	}, man)!
	defer {
		ds_scram.destroy()
	}
	mut scram_eids := ['e-last-2', 'e-mid-2', 'e-early-2', 'e-late-1', 'e-early-1', 'e-last-1',
		'e-mid-1', 'e-late-2']
	mut scram_gids := ['g-last', 'g-mid', 'g-early', 'g-late', 'g-early', 'g-last', 'g-mid', 'g-late']
	mut scram_ts := [u64(450), u64(250), u64(150), u64(300), u64(100), u64(400), u64(200), u64(350)]
	defer {
		unsafe {
			(&array(&scram_eids)).free()
			(&array(&scram_gids)).free()
			scram_ts.free()
		}
	}
	for i := 0; i < scram_eids.len; i++ {
		mut ep_sc := &Episode{}
		ep_sc_v := make_ep_for_split_test(scram_eids[i], scram_gids[i], frame, scram_ts[i])!
		unsafe {
			*ep_sc = ep_sc_v
		}
		ds_scram.add_episode(ep_sc)!
		ep_sc.destroy()
		unsafe { free(ep_sc) }
	}
	// 4 groups sorted by earliest -> [g-early(0bps), g-mid(2500bps), g-late(5000bps), g-last(7500bps)].
	// With train=5000, val=2500, test=2500: g-early/g-mid -> train, g-late -> validation, g-last -> test.
	mut sum_sc := ds_scram.assign_splits(SplitRule{
		strategy:       .chronological_group_cut
		seed:           19
		train_bps:      5000
		validation_bps: 2500
		test_bps:       2500
	})!
	defer {
		sum_sc.destroy()
	}
	verify_no_leakage(&sum_sc)!
	assert sum_sc.train_count() == 4
	assert sum_sc.validation_count() == 2
	assert sum_sc.test_count() == 2
	for i := 0; i < sum_sc.assignment_count(); i++ {
		assert_ad85_scrambled_expected(&sum_sc, i)!
	}

	// 6. Mixed-domain fallback comparator forms a strict total order (Adv-N2).
	t_d1_hi := provenance.from_device_clock(1, 200)!
	t_d2_lo := provenance.from_device_clock(2, 100)!
	t_d1_lo := provenance.from_device_clock(1, 100)!
	mut mixed := [
		GroupBucket{
			group_id: 'a'
			earliest: t_d1_hi
			orig_idx: 0
		},
		GroupBucket{
			group_id: 'b'
			earliest: t_d2_lo
			orig_idx: 1
		},
		GroupBucket{
			group_id: 'c'
			earliest: t_d1_lo
			orig_idx: 2
		},
	]
	defer {
		unsafe { mixed.free() }
	}
	sort_group_buckets_stable(mut mixed)
	// Domain 1 precedes Domain 2; within Domain 1, 100 precedes 200 -> [c, a, b].
	assert mixed[0].group_id == 'c'
	assert mixed[1].group_id == 'a'
	assert mixed[2].group_id == 'b'
}

fn assert_ad85_scrambled_expected(sum &SplitSummary, idx int) ! {
	mut a := sum.assignment_at(idx)!
	defer {
		a.destroy()
	}
	gid := a.group_id()
	expected := if gid == 'g-early' || gid == 'g-mid' {
		aieval.DatasetSplit.train
	} else if gid == 'g-late' {
		aieval.DatasetSplit.validation
	} else {
		aieval.DatasetSplit.test
	}
	assert a.split() == expected
}

fn test_hardening_timsort_extreme_timestamps_mixed_invalid_and_adversarial_runs() ! {
	// 1. Extreme u64 monotonic boundaries (0, 1, max_i64, max_i64+1, max_u64) with duplicate ties.
	t_zero := provenance.from_device_clock(7, u64(0))!
	t_one := provenance.from_device_clock(7, u64(1))!
	t_mid := provenance.from_device_clock(7, u64(max_i64))!
	t_mid1 := provenance.from_device_clock(7, u64(max_i64) + u64(1))!
	t_max := provenance.from_device_clock(7, max_u64)!
	mut ext_u64 := [
		GroupBucket{
			group_id: 'g-b'
			earliest: t_max
			orig_idx: 0
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t_max
			orig_idx: 1
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t_mid1
			orig_idx: 2
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t_mid
			orig_idx: 3
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t_zero
			orig_idx: 4
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t_zero
			orig_idx: 5
		},
		GroupBucket{
			group_id: 'g-a'
			earliest: t_one
			orig_idx: 6
		},
		GroupBucket{
			group_id: 'g-b'
			earliest: t_max
			orig_idx: 7
		},
	]
	defer {
		unsafe { ext_u64.free() }
	}
	assert_group_sort_matches_oracle(ext_u64)

	// 2. Extreme wall_utc timestamps (year 0001 to 9999 + 0ns / 999_999_999ns boundaries).
	w_min0 := provenance.from_wall(clock.new_timestamp(-62135596800, 0, 0, .utc_z, 9,
		.system_utc)!)!
	w_min1 := provenance.from_wall(clock.new_timestamp(-62135596800, 999_999_999, 0,
		.utc_z, 9, .system_utc)!)!
	w_max0 := provenance.from_wall(clock.new_timestamp(253402300799, 0, 0, .utc_z, 9,
		.system_utc)!)!
	w_max1 := provenance.from_wall(clock.new_timestamp(253402300799, 999_999_999, 0,
		.utc_z, 9, .system_utc)!)!
	mut ext_wall := [
		GroupBucket{
			group_id: 'w-a'
			earliest: w_max1
			orig_idx: 0
		},
		GroupBucket{
			group_id: 'w-a'
			earliest: w_min1
			orig_idx: 1
		},
		GroupBucket{
			group_id: 'w-a'
			earliest: w_max0
			orig_idx: 2
		},
		GroupBucket{
			group_id: 'w-a'
			earliest: w_min0
			orig_idx: 3
		},
		GroupBucket{
			group_id: 'w-a'
			earliest: w_min1
			orig_idx: 4
		},
	]
	defer {
		unsafe { ext_wall.free() }
	}
	assert_group_sort_matches_oracle(ext_wall)

	// 3. Fallback comparator strict total-order axioms across invalid SampleTime{}, wall_utc,
	//    monotonic_local, and multiple external_device domain IDs.
	t_inv := provenance.SampleTime{}
	t_dev1 := provenance.from_device_clock(1, 500)!
	t_dev2 := provenance.from_device_clock(2, 100)!
	mut dom_mix := [
		GroupBucket{
			group_id: 'z'
			earliest: t_dev2
			orig_idx: 0
		},
		GroupBucket{
			group_id: 'b'
			earliest: t_inv
			orig_idx: 1
		},
		GroupBucket{
			group_id: 'a'
			earliest: w_min0
			orig_idx: 2
		},
		GroupBucket{
			group_id: 'a'
			earliest: t_inv
			orig_idx: 3
		},
		GroupBucket{
			group_id: 'a'
			earliest: t_dev1
			orig_idx: 4
		},
		GroupBucket{
			group_id: 'b'
			earliest: t_inv
			orig_idx: 5
		},
	]
	defer {
		unsafe { dom_mix.free() }
	}
	// Verify reflexivity, antisymmetry, and transitivity on all triples.
	for i := 0; i < dom_mix.len; i++ {
		assert group_bucket_compare_fallback(dom_mix[i], dom_mix[i]) == 0
		for j := 0; j < dom_mix.len; j++ {
			cij := group_bucket_compare_fallback(dom_mix[i], dom_mix[j])
			cji := group_bucket_compare_fallback(dom_mix[j], dom_mix[i])
			assert cij == -cji
			for k := 0; k < dom_mix.len; k++ {
				cjk := group_bucket_compare_fallback(dom_mix[j], dom_mix[k])
				cik := group_bucket_compare_fallback(dom_mix[i], dom_mix[k])
				if cij <= 0 && cjk <= 0 {
					assert cik <= 0
				}
			}
		}
	}
	sort_group_buckets_stable(mut dom_mix)
	for i := 1; i < dom_mix.len; i++ {
		c := group_bucket_compare_fallback(dom_mix[i - 1], dom_mix[i])
		assert c <= 0
		if c == 0 {
			assert dom_mix[i - 1].orig_idx < dom_mix[i].orig_idx
		}
	}

	// 4. Genuine 4-run Timsort collapse sequence ([120, 80, 25, 20, 30, 16, 16, 40]):
	//    Each run is strictly monotonic (never interrupted by alternating group_id), so stack
	//    lengths genuinely trigger the 4-run collapse invariant (A <= B + C) while preserving stability.
	run_lens := [120, 80, 25, 20, 30, 16, 16, 40]
	defer {
		unsafe { run_lens.free() }
	}
	mut total := 0
	for rl in run_lens {
		total += rl
	}
	mut adv := []GroupBucket{cap: total}
	unsafe { adv.flags.set(.noslices) }
	defer {
		unsafe { adv.free() }
	}
	mut idx := 0
	for r_i := 0; r_i < run_lens.len; r_i++ {
		rl := run_lens[r_i]
		// Every run begins at ts=1000 (< previous run's tail >= 1070) so each boundary is an exact
		// run break, while elements inside each run are non-decreasing with ties on both ts and group_id.
		for k := 0; k < rl; k++ {
			ts := u64(1000 + (k / 2) * 10)
			gid := if k == 0 { 'g-a' } else { 'g-m' }
			adv << GroupBucket{
				group_id: gid
				earliest: provenance.from_device_clock(7, ts)!
				orig_idx: idx
			}
			idx++
		}
	}
	assert_group_sort_matches_oracle(adv)
}
