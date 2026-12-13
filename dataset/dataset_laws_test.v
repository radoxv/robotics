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

fn law_make_manifest() !DatasetManifest {
	mut p := [u8(0xde), 0xad]
	defer {
		unsafe { p.free() }
	}
	return new_dataset_manifest(DatasetManifestSpec{
		dataset_id:        'law-ds'
		version:           '1.0.0'
		license_spdx:      'MIT'
		canonical_path:    '/datasets/law-ds'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		provenance_issuer: 'law-oracle'
		provenance_digest: inspect.sha256_bytes(p)
		classification:    .public_data
		export_clearance:  .internal_only
		consent_verified:  false
		redacted:          false
	})
}

fn law_make_episode(ep_id string, grp_id string, ts_ns u64) !Episode {
	frame := spatial.new_frame_id('base_link')!
	t := provenance.from_device_clock(5, ts_ns)!
	mut payload := [u8(0x01), 0x02]
	defer {
		unsafe { payload.free() }
	}
	mut sf := &robotics.SensorFrame{}
	unsafe {
		*sf = robotics.new_sensor_frame(robotics.SensorFrameSpec{
			sensor_id:         'imu'
			frame:             frame
			source_id:         'dev.imu.01'
			observed_at:       t
			received_at:       t
			sequence:          1
			quality:           quality.valid()
			unit:              units.unit_scalar()
			max_payload_bytes: 64
		}, payload)!
	}
	defer {
		sf.destroy()
		unsafe { free(sf) }
	}
	mut s := &EpisodeSample{}
	unsafe {
		*s = new_present_sample(sf)!
	}
	defer {
		s.destroy()
		unsafe { free(s) }
	}
	mut arr := [s]
	defer {
		unsafe { arr.free() }
	}
	return new_episode(EpisodeSpec{
		episode_id: ep_id
		group_id:   grp_id
		frame:      frame
	}, arr, 8)
}

fn add_law_episode(mut ds Dataset, idx int) ! {
	grp := 'grp-${idx % 4}'
	ep_id := 'ep-${idx}'
	defer {
		unsafe {
			grp.free()
			ep_id.free()
		}
	}
	mut ep := &Episode{}
	unsafe {
		*ep = law_make_episode(ep_id, grp, u64(idx + 1) * 1000)!
	}
	defer {
		ep.destroy()
		unsafe { free(ep) }
	}
	ds.add_episode(ep)!
}

fn verify_assignment_at(s1 &SplitSummary, s2 &SplitSummary, idx int) ! {
	mut a1 := s1.assignment_at(idx)!
	mut a2 := s2.assignment_at(idx)!
	assert a1.episode_id() == a2.episode_id()
	assert a1.group_id() == a2.group_id()
	assert a1.split() == a2.split()
	a1.destroy()
	a2.destroy()
}

fn verify_seed_determinism(mut ds Dataset, seed u64) ! {
	rule := SplitRule{
		strategy:       .deterministic_group_hash
		seed:           seed
		train_bps:      6000
		validation_bps: 2000
		test_bps:       2000
	}
	mut s1 := &SplitSummary{}
	unsafe {
		*s1 = ds.assign_splits(rule)!
	}
	defer {
		s1.destroy()
		unsafe { free(s1) }
	}
	mut s2 := &SplitSummary{}
	unsafe {
		*s2 = ds.assign_splits(rule)!
	}
	defer {
		s2.destroy()
		unsafe { free(s2) }
	}
	assert !s1.group_leakage_detected()
	assert s1.train_count() + s1.validation_count() + s1.test_count() == ds.episode_count()
	verify_no_leakage(s1)!
	for idx := 0; idx < s1.assignment_count(); idx++ {
		verify_assignment_at(s1, s2, idx)!
	}
}

fn test_law_zero_group_leakage_and_determinism() ! {
	assert !allows_cross_split_leakage()
	assert !strips_provenance_on_split()

	mut man := &DatasetManifest{}
	unsafe {
		*man = law_make_manifest()!
	}
	defer {
		man.destroy()
		unsafe { free(man) }
	}
	mut ds := new_dataset(DatasetConfig{
		max_episodes:            16
		max_samples_per_episode: 8
		clock_domain:            .external_device
		clock_domain_id:         5
	}, man)!
	defer {
		ds.destroy()
	}

	for i := 0; i < 12; i++ {
		add_law_episode(mut ds, i)!
	}

	mut seeds := [u64(1), 42, 9999]
	defer {
		unsafe { seeds.free() }
	}
	for seed in seeds {
		verify_seed_determinism(mut ds, seed)!
	}

	// Chronological group cut also maintains zero leakage and exact episode sum
	mut sc := &SplitSummary{}
	unsafe {
		*sc = ds.assign_splits(SplitRule{
			strategy:       .chronological_group_cut
			seed:           0
			train_bps:      5000
			validation_bps: 2500
			test_bps:       2500
		})!
	}
	defer {
		sc.destroy()
		unsafe { free(sc) }
	}
	assert !sc.group_leakage_detected()
	assert sc.train_count() + sc.validation_count() + sc.test_count() == ds.episode_count()
	verify_no_leakage(sc)!
}

fn test_law_leakage_oracle_rejects_any_cross_split_group() ! {
	mut specs := [
		SplitAssignmentSpec{
			episode_id: 'a'
			group_id:   'shared'
			split:      aieval.DatasetSplit.train
		},
		SplitAssignmentSpec{
			episode_id: 'b'
			group_id:   'other'
			split:      aieval.DatasetSplit.validation
		},
		SplitAssignmentSpec{
			episode_id: 'c'
			group_id:   'shared'
			split:      aieval.DatasetSplit.validation
		},
	]
	defer {
		unsafe { specs.free() }
	}
	if _ := verify_assignments_no_leakage(specs) {
		assert false, 'leakage oracle must fail closed'
	} else {
		assert errors.code_of(err) == err_data_leakage
		errors.destroy_error(err)
	}
}
