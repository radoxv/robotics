module main

import ai.eval as aieval
import base.errors
import codec.schema
import drift_v
import geometry.spatial
import inspect
import kernels.units
import observations.provenance
import observations.quality
import robotics
import robotics.dataset
import security.privacy
import x.json2

fn drift_make_manifest(cls privacy.DataClassification, clr privacy.ExportClearance, consented bool, redacted bool) !dataset.DatasetManifest {
	mut p := [u8(0x01), 0x02, 0x03]
	defer {
		unsafe { p.free() }
	}
	return dataset.new_dataset_manifest(dataset.DatasetManifestSpec{
		dataset_id:        'drift-ds'
		version:           '1.0.0'
		license_spdx:      'Apache-2.0'
		canonical_path:    '/datasets/drift-ds'
		schema_version:    schema.SchemaVersion{
			major: 1
			minor: 0
			patch: 0
		}
		provenance_issuer: 'drift-oracle'
		provenance_digest: inspect.sha256_bytes(p)
		classification:    cls
		export_clearance:  clr
		consent_verified:  consented
		redacted:          redacted
	})
}

fn drift_make_episode(ep_id string, grp_id string, frame spatial.FrameId, ts_ns u64) !dataset.Episode {
	t := provenance.from_device_clock(7, ts_ns)!
	mut payload := [u8(0x10), 0x20]
	defer {
		unsafe { payload.free() }
	}
	mut sf := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'cam'
		frame:             frame
		source_id:         'dev.cam.01'
		observed_at:       t
		received_at:       t
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_byte()
		max_payload_bytes: 64
	}, payload)!
	defer {
		sf.destroy()
	}
	mut s := dataset.new_present_sample(&sf)!
	defer {
		s.destroy()
	}
	return dataset.new_episode(dataset.EpisodeSpec{
		episode_id: ep_id
		group_id:   grp_id
		frame:      frame
	}, [&s], 8)
}

fn run_robotics_dataset_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := true
	mut err_code := ''
	mut category := ''
	mut status := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut num_out := 0.0
	mut num_sec := 0.0
	mut before_rev := i64(0)
	mut after_rev := i64(0)
	mut bool_out := false
	mut bool_sec := false
	mut text_out := ''
	observed_writes := []string{}

	match op {
		'dataset_honest_predicates' {
			bool_out = dataset.allows_cross_split_leakage()
			bool_sec = dataset.strips_provenance_on_split()
		}
		'dataset_episode_missing_marked' {
			frame := spatial.new_frame_id('cam_front')!
			t1 := provenance.from_device_clock(7, 1000)!
			t2 := provenance.from_device_clock(7, 2000)!
			t3 := provenance.from_device_clock(7, 3000)!
			mut p := [u8(0xaa)]
			defer {
				unsafe { p.free() }
			}
			mut sf1 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
				sensor_id:         'cam'
				frame:             frame
				source_id:         'dev.cam.01'
				observed_at:       t1
				received_at:       t1
				sequence:          1
				quality:           quality.valid()
				unit:              units.unit_byte()
				max_payload_bytes: 64
			}, p)!
			defer {
				sf1.destroy()
			}
			mut sf3 := robotics.new_sensor_frame(robotics.SensorFrameSpec{
				sensor_id:         'cam'
				frame:             frame
				source_id:         'dev.cam.01'
				observed_at:       t3
				received_at:       t3
				sequence:          3
				quality:           quality.valid()
				unit:              units.unit_byte()
				max_payload_bytes: 64
			}, p)!
			defer {
				sf3.destroy()
			}
			mut s1 := dataset.new_present_sample(&sf1)!
			defer {
				s1.destroy()
			}
			mut s2 := dataset.new_missing_sample(frame, t2, .no_data)!
			defer {
				s2.destroy()
			}
			mut s3 := dataset.new_present_sample(&sf3)!
			defer {
				s3.destroy()
			}
			mut ep := dataset.new_episode(dataset.EpisodeSpec{
				episode_id: 'ep-miss'
				group_id:   'grp-1'
				frame:      frame
			}, [&s1, &s2, &s3], 8)!
			defer {
				ep.destroy()
			}
			int_out = i64(ep.present_count())
			int_sec = i64(ep.missing_count())
		}
		'dataset_reject_unredacted_pii' {
			if mut m := drift_make_manifest(.pii, .internal_only, true, false) {
				m.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'dataset_reject_bad_bps' {
			rule := dataset.SplitRule{
				strategy:       .deterministic_group_hash
				seed:           1
				train_bps:      5000
				validation_bps: 2000
				test_bps:       2000
			}
			if _ := rule.validate() {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'dataset_group_split_no_leakage' {
			frame := spatial.new_frame_id('cam_front')!
			mut man := drift_make_manifest(.public_data, .internal_only, false, false)!
			defer {
				man.destroy()
			}
			mut ds := dataset.new_dataset(dataset.DatasetConfig{
				max_episodes:            8
				max_samples_per_episode: 8
				clock_domain:            .external_device
				clock_domain_id:         7
			}, &man)!
			defer {
				ds.destroy()
			}
			for i := 0; i < 4; i++ {
				mut ep := drift_make_episode('ep-${i}', 'grp-${i % 2}', frame, u64(i + 1) * 1000)!
				ds.add_episode(&ep)!
				ep.destroy()
			}
			mut sum := ds.assign_splits(dataset.SplitRule{
				strategy:       .deterministic_group_hash
				seed:           7
				train_bps:      7000
				validation_bps: 1500
				test_bps:       1500
			})!
			defer {
				sum.destroy()
			}
			dataset.verify_no_leakage(&sum)!
			int_out = i64(sum.assignment_count())
			bool_out = sum.group_leakage_detected()
			bool_sec = (sum.train_count() + sum.validation_count() + sum.test_count()) == ds.episode_count()
		}
		'dataset_detect_leakage' {
			if _ := dataset.verify_assignments_no_leakage([
				dataset.SplitAssignmentSpec{
					episode_id: 'ep-1'
					group_id:   'grp-x'
					split:      aieval.DatasetSplit.train
				},
				dataset.SplitAssignmentSpec{
					episode_id: 'ep-2'
					group_id:   'grp-x'
					split:      aieval.DatasetSplit.test
				},
			]) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'dataset_duplicate_episode' {
			frame := spatial.new_frame_id('cam_front')!
			mut man := drift_make_manifest(.public_data, .internal_only, false, false)!
			defer {
				man.destroy()
			}
			mut ds := dataset.new_dataset(dataset.DatasetConfig{
				max_episodes:            8
				max_samples_per_episode: 8
				clock_domain:            .external_device
				clock_domain_id:         7
			}, &man)!
			defer {
				ds.destroy()
			}
			mut ep := drift_make_episode('dup-ep', 'grp-1', frame, 1000)!
			defer {
				ep.destroy()
			}
			ds.add_episode(&ep)!
			if _ := ds.add_episode(&ep) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'dataset_manifest_roundtrip' {
			mut man := drift_make_manifest(.internal, .internal_only, true, true)!
			defer {
				man.destroy()
			}
			mut buf := []u8{len: 512, cap: 512}
			defer {
				unsafe { buf.free() }
			}
			n := man.encode_into(mut buf)!
			mut dec := dataset.decode_manifest(buf[..n], 512)!
			defer {
				dec.destroy()
			}
			bool_out = dec.digest().equal(man.digest())
		}
		'dataset_manifest_undersized' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			mut man := drift_make_manifest(.internal, .internal_only, true, true)!
			defer {
				man.destroy()
			}
			mut dst := []u8{len: lim, cap: lim, init: u8(0x5a)}
			defer {
				unsafe { dst.free() }
			}
			if _ := man.encode_into(mut dst) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
			mut untouched := true
			for b in dst {
				if b != u8(0x5a) {
					untouched = false
					break
				}
			}
			bool_out = untouched
		}
		else {
			return error('unsupported operation: ${op}')
		}
	}

	mut obs_map := map[string]json2.Any{}
	obs_map['ok'] = json2.Any(ok)
	obs_map['error_code'] = json2.Any(err_code)
	obs_map['category'] = json2.Any(category)
	obs_map['status'] = json2.Any(status)
	obs_map['int_output'] = json2.Any(int_out)
	obs_map['int_secondary'] = json2.Any(int_sec)
	obs_map['num_output'] = json2.Any(num_out)
	obs_map['num_secondary'] = json2.Any(num_sec)
	obs_map['before_rev'] = json2.Any(before_rev)
	obs_map['after_rev'] = json2.Any(after_rev)
	obs_map['bool_output'] = json2.Any(bool_out)
	obs_map['bool_secondary'] = json2.Any(bool_sec)
	obs_map['text_output'] = json2.Any(text_out)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			obs.free()
			if err_code != '' {
				err_code.free()
			}
			if text_out != '' {
				text_out.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, observed_writes)
	}
}

fn test_robotics_dataset_contract() ! {
	cases := [
		'honest-no-leakage-and-provenance-predicates',
		'episode-preserves-present-and-missing-counts',
		'manifest-rejects-unredacted-pii',
		'split-rule-rejects-basis-points-not-10000',
		'assign-splits-keeps-shared-groups-leakage-free',
		'verify-assignments-detects-cross-split-group-leakage',
		'reject-duplicate-episode-id',
		'manifest-encode-decode-roundtrip',
		'manifest-encode-undersized-dst-atomic',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-dataset'
		test:     'tools.drift.tests.robotics_dataset_drift_test#test_robotics_dataset_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_dataset_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
