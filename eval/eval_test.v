module eval

import base.clock
import base.context as bctx
import base.errors
import codec.schema
import inspect
import kernels.stats
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import robotics.dataset
import simulation.robotics_sim
import time

struct MockEvalRunner {
mut:
	fail_idx int = -1
	idx      int
	vals     []f64
}

fn mock_eval_run(self voidptr, _ctx &bctx.Context, entry &ScenarioEntry, metrics []Metric) !ScenarioOutcome {
	mut mr := unsafe { &MockEvalRunner(self) }
	cur := mr.idx
	mr.idx++
	mut hv := []bool{len: metrics.len, cap: metrics.len}
	unsafe { hv.flags.set(.noslices) }
	defer {
		unsafe { hv.free() }
	}
	mut mv := []f64{len: metrics.len, cap: metrics.len}
	unsafe { mv.flags.set(.noslices) }
	defer {
		unsafe { mv.free() }
	}
	if cur == mr.fail_idx {
		for i := 0; i < metrics.len; i++ {
			hv[i] = false
			mv[i] = 0.0
		}
		return new_scenario_outcome(entry.scenario_id(), false, 'collision_limit_exceeded',
			hv, mv, false, inspect.Digest{})
	}
	for i := 0; i < metrics.len; i++ {
		hv[i] = true
		mv[i] = mr.vals[cur]
	}
	return new_scenario_outcome(entry.scenario_id(), true, '', hv, mv, false, inspect.Digest{})
}

fn gap_helper() robotics_sim.SimToRealGap {
	return robotics_sim.SimToRealGap{
		contact_model:           .rigid_impulse
		actuation_model:         .first_order_lag
		sensor_noise_model:      .gaussian_iid
		max_dt_s:                0.01
		known_unmodeled_effects: 'cable_drag'
	}
}

fn test_eval_honest_predicates_and_validation() ! {
	assert !certifies_real_world_safety()
	assert !treats_sim_pass_as_field_safe()

	// Wrong physical unit dimension rejected with err_unit_mismatch (221304)
	bad_metric := Metric{
		name:               'pos_err'
		kind:               .position_rmse
		unit:               units.unit_joule()
		direction:          .lower_is_better
		pass_threshold:     0.5
		baseline_value:     0.6
		max_regression_abs: 0.1
	}
	if _ := bad_metric.validate() {
		assert false, 'mismatched unit must fail'
	} else {
		assert errors.code_of(err) == err_unit_mismatch
		errors.destroy_error(err)
	}

	// Safety claim forbidden
	mut bad_specs := []ScenarioEntrySpec{cap: 1}
	unsafe { bad_specs.flags.set(.noslices) }
	defer {
		unsafe { bad_specs.free() }
	}
	bad_specs << ScenarioEntrySpec{
		scenario_id:     'sc-1'
		episode_id:      'ep-1'
		seed:            1
		sim_to_real_gap: gap_helper()
		safety_boundary: .unset
	}
	mut tags := []string{cap: 1}
	unsafe { tags.flags.set(.noslices) }
	defer {
		unsafe { (&array(&tags)).free() }
	}
	tags << 'nav'
	if mut sset := new_scenario_set('suite-bad', '1.0.0', bad_specs, tags, 4) {
		sset.destroy()
		assert false, 'unset safety boundary must fail'
	} else {
		assert errors.code_of(err) == err_safety_claim_forbidden
		errors.destroy_error(err)
	}

	// Duplicate scenario_id rejected
	mut dup_specs := []ScenarioEntrySpec{cap: 2}
	unsafe { dup_specs.flags.set(.noslices) }
	defer {
		unsafe { dup_specs.free() }
	}
	dup_specs << ScenarioEntrySpec{
		scenario_id:     'sc-dup'
		episode_id:      'ep-1'
		seed:            1
		sim_to_real_gap: gap_helper()
		safety_boundary: .no_safety_claim
	}
	dup_specs << ScenarioEntrySpec{
		scenario_id:     'sc-dup'
		episode_id:      'ep-2'
		seed:            2
		sim_to_real_gap: gap_helper()
		safety_boundary: .no_safety_claim
	}
	if mut sset := new_scenario_set('suite-dup', '1.0.0', dup_specs, tags, 4) {
		sset.destroy()
		assert false, 'duplicate scenario_id must fail'
	} else {
		assert errors.code_of(err) == err_duplicate_id
		errors.destroy_error(err)
	}

	// NaN metric value rejected
	mut hv := [true]
	mut mv := [math.nan()]
	defer {
		unsafe {
			hv.free()
			mv.free()
		}
	}
	if mut oc := new_scenario_outcome('sc-nan', true, '', hv, mv, false, inspect.Digest{}) {
		oc.destroy()
		assert false, 'NaN metric value must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}

fn test_run_evaluation_passed_regressed_singleton_and_failures() ! {
	mut specs := []ScenarioEntrySpec{cap: 2}
	unsafe { specs.flags.set(.noslices) }
	defer {
		unsafe { specs.free() }
	}
	specs << ScenarioEntrySpec{
		scenario_id:     'sc-01'
		episode_id:      'ep-01'
		seed:            101
		sim_to_real_gap: gap_helper()
		safety_boundary: .no_safety_claim
	}
	specs << ScenarioEntrySpec{
		scenario_id:     'sc-02'
		episode_id:      'ep-02'
		seed:            102
		sim_to_real_gap: gap_helper()
		safety_boundary: .no_safety_claim
	}
	mut tags := []string{cap: 1}
	unsafe { tags.flags.set(.noslices) }
	defer {
		unsafe { (&array(&tags)).free() }
	}
	tags << 'loc'
	mut sset := &ScenarioSet{}
	unsafe {
		*sset = new_scenario_set('suite-01', '1.0.0', specs, tags, 8)!
	}
	defer {
		sset.destroy()
		unsafe { free(sset) }
	}
	assert sset.is_valid()
	assert sset.len() == 2

	mut metrics := []Metric{cap: 1}
	unsafe { metrics.flags.set(.noslices) }
	defer {
		unsafe { metrics.free() }
	}
	metrics << Metric{
		name:               'position_rmse'
		kind:               .position_rmse
		unit:               units.unit_meter()
		direction:          .lower_is_better
		pass_threshold:     0.4
		baseline_value:     0.5
		max_regression_abs: 0.1
	}

	ctx := bctx.background()
	mut dig_bytes := [u8(1), 2, 3, 4]
	defer {
		unsafe { dig_bytes.free() }
	}
	m_dig := inspect.sha256_bytes(dig_bytes)

	// Passing run
	mut pass_vals := [0.2, 0.3]
	defer {
		unsafe { pass_vals.free() }
	}
	mut mr_pass := MockEvalRunner{
		vals: pass_vals
	}
	runner_pass := EvalRunnerRef{
		self:   &mr_pass
		run_fn: mock_eval_run
	}
	mut rpt_pass := run_evaluation(&ctx, 'model-a', '1.0', m_dig, sset, metrics, runner_pass)!
	defer {
		rpt_pass.destroy()
	}
	assert rpt_pass.is_valid()
	assert rpt_pass.is_sim_only_disclaimer()
	assert !rpt_pass.is_safety_certified()
	assert rpt_pass.overall_verdict() == .passed
	mut ms_pass := rpt_pass.summary_at(0)!
	defer {
		ms_pass.destroy()
	}
	assert math.abs((ms_pass.mean() or { -1.0 }) - 0.25) < 1e-12
	assert math.abs((ms_pass.baseline_delta() or { 0.0 }) - (-0.25)) < 1e-12

	// Regressed run
	mut reg_vals := [1.4, 1.6]
	defer {
		unsafe { reg_vals.free() }
	}
	mut mr_reg := MockEvalRunner{
		vals: reg_vals
	}
	runner_reg := EvalRunnerRef{
		self:   &mr_reg
		run_fn: mock_eval_run
	}
	mut rpt_reg := run_evaluation(&ctx, 'model-a', '1.0', m_dig, sset, metrics, runner_reg)!
	defer {
		rpt_reg.destroy()
	}
	assert rpt_reg.overall_verdict() == .regressed
	mut ms_reg := rpt_reg.summary_at(0)!
	defer {
		ms_reg.destroy()
	}
	assert !ms_reg.passed_threshold()

	// Explicit failure preservation
	mut mr_fail := MockEvalRunner{
		fail_idx: 1
		vals:     pass_vals
	}
	runner_fail := EvalRunnerRef{
		self:   &mr_fail
		run_fn: mock_eval_run
	}
	mut rpt_fail := run_evaluation(&ctx, 'model-a', '1.0', m_dig, sset, metrics, runner_fail)!
	defer {
		rpt_fail.destroy()
	}
	assert rpt_fail.total_scenarios() == 2
	assert rpt_fail.passed_scenarios() == 1
	assert rpt_fail.failed_scenarios() == 1
	assert rpt_fail.failure_count() == 1
	assert (rpt_fail.failure_at(0) or { '' }).contains('collision_limit_exceeded')
	assert rpt_fail.overall_verdict() == .regressed

	// Singleton inconclusive
	mut single_specs := []ScenarioEntrySpec{cap: 1}
	unsafe { single_specs.flags.set(.noslices) }
	defer {
		unsafe { single_specs.free() }
	}
	single_specs << specs[0]
	mut sset_single := &ScenarioSet{}
	unsafe {
		*sset_single = new_scenario_set('suite-single', '1.0.0', single_specs, tags,
			4)!
	}
	defer {
		sset_single.destroy()
		unsafe { free(sset_single) }
	}
	mut mr_single := MockEvalRunner{
		vals: pass_vals
	}
	runner_single := EvalRunnerRef{
		self:   &mr_single
		run_fn: mock_eval_run
	}
	mut rpt_single := run_evaluation(&ctx, 'model-a', '1.0', m_dig, sset_single, metrics,
		runner_single)!
	defer {
		rpt_single.destroy()
	}
	assert rpt_single.overall_verdict() == .inconclusive_sample_size
	mut ms_single := rpt_single.summary_at(0)!
	defer {
		ms_single.destroy()
	}
	assert ms_single.std_dev() == none
	assert ms_single.confidence_interval() == none
}

fn test_run_evaluation_on_split_guards() ! {
	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	frame := robotics.new_frame_id('cam')!
	mut payload := [u8(1), 2, 3, 4]
	defer {
		unsafe { payload.free() }
	}
	mut sf := &robotics.SensorFrame{}
	unsafe {
		*sf = robotics.new_sensor_frame(robotics.SensorFrameSpec{
			sensor_id:         'cam-0'
			frame:             frame
			source_id:         'dev.cam'
			observed_at:       t0
			received_at:       t0
			sequence:          1
			quality:           quality.valid()
			unit:              units.unit_byte()
			max_payload_bytes: 16
		}, payload)!
	}
	defer {
		sf.destroy()
		unsafe { free(sf) }
	}
	mut esamp := &dataset.EpisodeSample{}
	unsafe {
		*esamp = dataset.new_present_sample(sf)!
	}
	defer {
		esamp.destroy()
		unsafe { free(esamp) }
	}
	mut samps := []&dataset.EpisodeSample{cap: 1}
	unsafe { samps.flags.set(.noslices) }
	defer {
		unsafe { samps.free() }
	}
	samps << esamp

	mut ep1 := &dataset.Episode{}
	unsafe {
		*ep1 = dataset.new_episode(dataset.EpisodeSpec{
			episode_id: 'ep-eval-1'
			group_id:   'grp-a'
			frame:      frame
		}, samps, 8)!
	}
	defer {
		ep1.destroy()
		unsafe { free(ep1) }
	}
	mut ep2 := &dataset.Episode{}
	unsafe {
		*ep2 = dataset.new_episode(dataset.EpisodeSpec{
			episode_id: 'ep-eval-2'
			group_id:   'grp-b'
			frame:      frame
		}, samps, 8)!
	}
	defer {
		ep2.destroy()
		unsafe { free(ep2) }
	}

	mut dig_bytes := [u8(9), 8, 7]
	defer {
		unsafe { dig_bytes.free() }
	}
	ds_dig := inspect.sha256_bytes(dig_bytes)
	mut man := &dataset.DatasetManifest{}
	unsafe {
		*man = dataset.new_dataset_manifest(dataset.DatasetManifestSpec{
			dataset_id:        'ds-eval'
			version:           '1.0'
			license_spdx:      'Apache-2.0'
			canonical_path:    '/datasets/ds-eval'
			schema_version:    schema.SchemaVersion{
				major: 1
				minor: 0
				patch: 0
			}
			provenance_issuer: 'radoxv-lab'
			provenance_digest: ds_dig
			classification:    .internal
			export_clearance:  .internal_only
			redacted:          true
			consent_verified:  true
		})!
	}
	defer {
		man.destroy()
		unsafe { free(man) }
	}
	mut ds := dataset.new_dataset(dataset.DatasetConfig{
		max_episodes:            8
		max_samples_per_episode: 8
		clock_domain:            t0.domain()
		clock_domain_id:         t0.domain_id()
	}, man)!
	defer {
		ds.destroy()
	}
	ds.add_episode(ep1)!
	ds.add_episode(ep2)!

	mut split := &dataset.SplitSummary{}
	unsafe {
		*split = ds.assign_splits(dataset.SplitRule{
			strategy:       .deterministic_group_hash
			seed:           42
			train_bps:      0
			validation_bps: 0
			test_bps:       10000
		})!
	}
	defer {
		split.destroy()
		unsafe { free(split) }
	}

	mut specs := []ScenarioEntrySpec{cap: 1}
	unsafe { specs.flags.set(.noslices) }
	defer {
		unsafe { specs.free() }
	}
	specs << ScenarioEntrySpec{
		scenario_id:     'sc-ep1'
		episode_id:      'ep-eval-1'
		seed:            1
		sim_to_real_gap: gap_helper()
		safety_boundary: .no_safety_claim
	}
	mut tags := []string{cap: 1}
	unsafe { tags.flags.set(.noslices) }
	defer {
		unsafe { (&array(&tags)).free() }
	}
	tags << 'split'
	mut sset := &ScenarioSet{}
	unsafe {
		*sset = new_scenario_set('suite-split', '1.0', specs, tags, 4)!
	}
	defer {
		sset.destroy()
		unsafe { free(sset) }
	}
	mut metrics := []Metric{cap: 1}
	unsafe { metrics.flags.set(.noslices) }
	defer {
		unsafe { metrics.free() }
	}
	metrics << Metric{
		name:               'position_rmse'
		kind:               .position_rmse
		unit:               units.unit_meter()
		direction:          .lower_is_better
		pass_threshold:     1.0
		baseline_value:     1.0
		max_regression_abs: 0.5
	}
	ctx := bctx.background()
	mut vals := [0.2, 0.3]
	defer {
		unsafe { vals.free() }
	}
	mut mr := MockEvalRunner{
		vals: vals
	}
	runner := EvalRunnerRef{
		self:   &mr
		run_fn: mock_eval_run
	}

	// .train split rejected
	if mut r_bad := run_evaluation_on_split(&ctx, 'm', '1.0', ds_dig, sset, split,
		.train, metrics, runner) {
		r_bad.destroy()
		assert false, '.train split must be rejected'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	// .test split succeeds
	mut r_ok := run_evaluation_on_split(&ctx, 'm', '1.0', ds_dig, sset, split, .test,
		metrics, runner)!
	defer {
		r_ok.destroy()
	}
	assert r_ok.total_scenarios() == 1
}

fn mismatch_id_eval_run(_self voidptr, _ctx &bctx.Context, _entry &ScenarioEntry, metrics []Metric) !ScenarioOutcome {
	mut hv := []bool{len: metrics.len, cap: metrics.len, init: true}
	mut mv := []f64{len: metrics.len, cap: metrics.len, init: 0.1}
	defer {
		unsafe {
			hv.free()
			mv.free()
		}
	}
	return new_scenario_outcome('wrong-scenario-id', true, '', hv, mv, false, inspect.Digest{})
}

fn test_run_evaluation_rejects_mismatched_outcome_scenario_id() ! {
	mut specs := []ScenarioEntrySpec{cap: 1}
	unsafe { specs.flags.set(.noslices) }
	defer {
		unsafe { specs.free() }
	}
	specs << ScenarioEntrySpec{
		scenario_id:     'sc-expected'
		episode_id:      'ep-1'
		seed:            1
		sim_to_real_gap: gap_helper()
		safety_boundary: .no_safety_claim
	}
	mut tags := []string{cap: 1}
	unsafe { tags.flags.set(.noslices) }
	defer {
		unsafe { (&array(&tags)).free() }
	}
	tags << 'id-check'
	mut sset := &ScenarioSet{}
	unsafe {
		*sset = new_scenario_set('suite-id', '1.0', specs, tags, 4)!
	}
	defer {
		sset.destroy()
		unsafe { free(sset) }
	}
	mut metrics := []Metric{cap: 1}
	unsafe { metrics.flags.set(.noslices) }
	defer {
		unsafe { metrics.free() }
	}
	metrics << Metric{
		name:               'position_rmse'
		kind:               .position_rmse
		unit:               units.unit_meter()
		direction:          .lower_is_better
		pass_threshold:     1.0
		baseline_value:     1.0
		max_regression_abs: 0.5
	}
	ctx := bctx.background()
	mut dig_bytes := [u8(1), 2, 3]
	defer {
		unsafe { dig_bytes.free() }
	}
	m_dig := inspect.sha256_bytes(dig_bytes)
	runner := EvalRunnerRef{
		self:   unsafe { nil }
		run_fn: mismatch_id_eval_run
	}
	if mut r := run_evaluation(&ctx, 'm', '1.0', m_dig, sset, metrics, runner) {
		r.destroy()
		assert false, 'mismatched outcome.scenario_id must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}
}

struct MultiMetricMockRunner {
mut:
	idx  int
	rows [][]f64
}

fn multi_metric_mock_run(self voidptr, _ctx &bctx.Context, entry &ScenarioEntry, metrics []Metric) !ScenarioOutcome {
	mut mr := unsafe { &MultiMetricMockRunner(self) }
	cur := mr.idx
	mr.idx++
	mut hv := []bool{len: metrics.len, cap: metrics.len, init: true}
	mut mv := []f64{len: metrics.len, cap: metrics.len}
	unsafe {
		hv.flags.set(.noslices)
		mv.flags.set(.noslices)
	}
	defer {
		unsafe {
			hv.free()
			mv.free()
		}
	}
	for i := 0; i < metrics.len; i++ {
		mv[i] = mr.rows[cur][i]
	}
	return new_scenario_outcome(entry.scenario_id(), true, '', hv, mv, false, inspect.Digest{})
}

fn test_physical_metric_domains_delta_finiteness_episode_uniqueness_and_dataset_split_binding() ! {
	// F5: Test all 6 PhysicalMetricKind domains (valid passes; out-of-domain threshold or observation fails).
	all_metrics := [
		Metric{
			name:               'm_pos'
			kind:               .position_rmse
			unit:               units.unit_meter()
			direction:          .lower_is_better
			pass_threshold:     0.5
			baseline_value:     0.5
			max_regression_abs: 0.1
		},
		Metric{
			name:               'm_ori'
			kind:               .orientation_error_rad
			unit:               units.unit_scalar()
			direction:          .lower_is_better
			pass_threshold:     0.5
			baseline_value:     0.5
			max_regression_abs: 0.1
		},
		Metric{
			name:               'm_path'
			kind:               .path_completion_ratio
			unit:               units.unit_scalar()
			direction:          .higher_is_better
			pass_threshold:     0.8
			baseline_value:     0.85
			max_regression_abs: 0.1
		},
		Metric{
			name:               'm_col'
			kind:               .collision_count
			unit:               units.unit_scalar()
			direction:          .lower_is_better
			pass_threshold:     0.5 // fractional threshold allowed for mean collision count
			baseline_value:     0.5
			max_regression_abs: 0.5
		},
		Metric{
			name:               'm_energy'
			kind:               .energy_joules
			unit:               units.unit_joule()
			direction:          .lower_is_better
			pass_threshold:     100.0
			baseline_value:     100.0
			max_regression_abs: 10.0
		},
		Metric{
			name:               'm_lat'
			kind:               .control_latency_ms
			unit:               units.unit_millisecond()
			direction:          .lower_is_better
			pass_threshold:     20.0
			baseline_value:     20.0
			max_regression_abs: 5.0
		},
	]
	defer {
		unsafe { all_metrics.free() }
	}
	for m in all_metrics {
		m.validate()!
	}

	// Negative / out-of-range thresholds rejected by Metric.validate().
	bad_metrics := [
		Metric{
			...all_metrics[0]
			pass_threshold: -0.1
		},
		Metric{
			...all_metrics[1]
			baseline_value: -0.01
		},
		Metric{
			...all_metrics[2]
			pass_threshold: 1.05
		},
		Metric{
			...all_metrics[3]
			pass_threshold: -1.0
		},
		Metric{
			...all_metrics[4]
			baseline_value: -5.0
		},
		Metric{
			...all_metrics[5]
			pass_threshold: -0.5
		},
	]
	defer {
		unsafe { bad_metrics.free() }
	}
	for bm in bad_metrics {
		if _ := bm.validate() {
			assert false, 'out-of-domain threshold/baseline must fail'
		} else {
			assert errors.code_of(err) == err_invalid_config
			errors.destroy_error(err)
		}
	}

	// A6: Duplicate episode_id across distinct scenario_ids rejected in ScenarioSet.
	mut dup_ep_specs := [
		ScenarioEntrySpec{
			scenario_id:     'sc-a'
			episode_id:      'ep-same'
			seed:            1
			sim_to_real_gap: gap_helper()
			safety_boundary: .no_safety_claim
		},
		ScenarioEntrySpec{
			scenario_id:     'sc-b'
			episode_id:      'ep-same'
			seed:            2
			sim_to_real_gap: gap_helper()
			safety_boundary: .no_safety_claim
		},
	]
	defer {
		unsafe { dup_ep_specs.free() }
	}
	mut tags := ['domains']
	defer {
		unsafe { (&array(&tags)).free() }
	}
	if mut bad_ss := new_scenario_set('dup-ep', '1.0', dup_ep_specs, tags, 4) {
		bad_ss.destroy()
		assert false, 'duplicate episode_id must fail'
	} else {
		assert errors.code_of(err) == err_duplicate_id
		errors.destroy_error(err)
	}

	// Valid multi-metric run across all 6 PhysicalMetricKinds passes cleanly.
	mut specs := [
		ScenarioEntrySpec{
			scenario_id:     'sc-1'
			episode_id:      'ep-dom-1'
			seed:            1
			sim_to_real_gap: gap_helper()
			safety_boundary: .no_safety_claim
		},
		ScenarioEntrySpec{
			scenario_id:     'sc-2'
			episode_id:      'ep-dom-2'
			seed:            2
			sim_to_real_gap: gap_helper()
			safety_boundary: .no_safety_claim
		},
	]
	defer {
		unsafe { specs.free() }
	}
	mut sset := &ScenarioSet{}
	defer {
		sset.destroy()
		unsafe { free(sset) }
	}
	sset_v := new_scenario_set('suite-6', '1.0', specs, tags, 4)!
	unsafe {
		*sset = sset_v
	}
	ctx := bctx.background()
	d_bytes := [u8(1), 2, 3]
	defer {
		unsafe { d_bytes.free() }
	}
	m_dig := inspect.sha256_bytes(d_bytes)

	mut r0 := [0.2, 0.3, 0.9, 0.0, 50.0, 10.0]
	mut r1 := [0.3, 0.4, 0.95, 1.0, 60.0, 12.0]
	mut ok_rows := [r0, r1]
	defer {
		unsafe {
			r0.free()
			r1.free()
			ok_rows.free()
		}
	}
	mut mr_ok := MultiMetricMockRunner{
		rows: ok_rows
	}
	mut rpt_ok := run_evaluation(&ctx, 'm', '1.0', m_dig, sset, all_metrics, EvalRunnerRef{
		self:   &mr_ok
		run_fn: multi_metric_mock_run
	})!
	defer {
		rpt_ok.destroy()
	}
	assert rpt_ok.overall_verdict() == .passed

	// Out-of-domain observations rejected (negative RMSE, orientation > pi, ratio > 1, fractional collision, negative energy/latency).
	mut bad_obs_cases := [
		[-1.0, 0.3, 0.9, 0.0, 50.0, 10.0],
		[0.2, 3.2, 0.9, 0.0, 50.0, 10.0],
		[0.2, 0.3, 1.1, 0.0, 50.0, 10.0],
		[0.2, 0.3, 0.9, 0.5, 50.0, 10.0],
		[0.2, 0.3, 0.9, 0.0, -1.0, 10.0],
		[0.2, 0.3, 0.9, 0.0, 50.0, -0.5],
	]
	defer {
		for mut row in bad_obs_cases {
			unsafe { row.free() }
		}
		unsafe { bad_obs_cases.free() }
	}
	for cidx := 0; cidx < bad_obs_cases.len; cidx++ {
		mut br := [bad_obs_cases[cidx], r1]
		mut mr_b := MultiMetricMockRunner{
			rows: br
		}
		if mut r_bad := run_evaluation(&ctx, 'm', '1.0', m_dig, sset, all_metrics, EvalRunnerRef{
			self:   &mr_b
			run_fn: multi_metric_mock_run
		})
		{
			r_bad.destroy()
			unsafe { br.free() }
			assert false, 'out-of-domain metric observation must fail'
		} else {
			assert errors.code_of(err) == err_invalid_input
			errors.destroy_error(err)
		}
		unsafe { br.free() }
	}

	// A5: Non-finite delta rejected cleanly by build_metric_summary (even with finite mean and baseline).
	mut mom_big := stats.new_moments(.reject)!
	mom_big.add(1e308)!
	mom_big.add(1e308)!
	m_inf := Metric{
		name:               'm_inf'
		kind:               .position_rmse
		unit:               units.unit_meter()
		direction:          .lower_is_better
		pass_threshold:     1e308
		baseline_value:     -1e308
		max_regression_abs: 1.0
	}
	if mut ms_bad, _, _ := build_metric_summary(m_inf, mom_big) {
		ms_bad.destroy()
		assert false, '+Inf delta must fail'
	} else {
		assert errors.code_of(err) == err_invalid_input
		errors.destroy_error(err)
	}

	// A4: run_evaluation_on_dataset_split rejects a SplitSummary from a different/stale Dataset.
	f := robotics.new_frame_id('cam')!
	t0 := provenance.from_device_clock(7, 1000)!
	mut sm1 := &dataset.EpisodeSample{}
	defer {
		sm1.destroy()
		unsafe { free(sm1) }
	}
	sm1_v := dataset.new_missing_sample(f, t0, .comm_loss)!
	unsafe {
		*sm1 = sm1_v
	}
	mut s_arr := [sm1]
	defer {
		unsafe { s_arr.free() }
	}
	mut ep1 := &dataset.Episode{}
	defer {
		ep1.destroy()
		unsafe { free(ep1) }
	}
	ep1_v := dataset.new_episode(dataset.EpisodeSpec{
		episode_id: 'ep-dom-1'
		group_id:   'g-1'
		frame:      f
	}, s_arr, 4)!
	unsafe {
		*ep1 = ep1_v
	}
	mut ep2 := &dataset.Episode{}
	defer {
		ep2.destroy()
		unsafe { free(ep2) }
	}
	ep2_v := dataset.new_episode(dataset.EpisodeSpec{
		episode_id: 'ep-dom-2'
		group_id:   'g-2'
		frame:      f
	}, s_arr, 4)!
	unsafe {
		*ep2 = ep2_v
	}
	mut man := &dataset.DatasetManifest{}
	defer {
		man.destroy()
		unsafe { free(man) }
	}
	man_v := dataset.new_dataset_manifest(dataset.DatasetManifestSpec{
		dataset_id:        'ds-a4'
		version:           '1.0'
		license_spdx:      'MIT'
		canonical_path:    '/ds-a4'
		schema_version:    schema.SchemaVersion{
			major: 1
		}
		provenance_issuer: 'ci'
		provenance_digest: m_dig
		classification:    .internal
		export_clearance:  .internal_only
		consent_verified:  true
		redacted:          true
	})!
	unsafe {
		*man = man_v
	}
	mut ds1 := dataset.new_dataset(dataset.DatasetConfig{
		max_episodes:            4
		max_samples_per_episode: 4
		clock_domain:            .external_device
		clock_domain_id:         7
	}, man)!
	defer {
		ds1.destroy()
	}
	ds1.add_episode(ep1)!
	ds1.add_episode(ep2)!
	mut sp1 := ds1.assign_splits(dataset.SplitRule{
		strategy:       .deterministic_group_hash
		seed:           1
		train_bps:      0
		validation_bps: 0
		test_bps:       10000
	})!
	defer {
		sp1.destroy()
	}
	mut mr_ds := MultiMetricMockRunner{
		rows: ok_rows
	}
	mut r_ds_ok := run_evaluation_on_dataset_split(&ctx, mut ds1, 'm', '1.0', m_dig,
		sset, &sp1, .test, all_metrics, EvalRunnerRef{
			self:   &mr_ds
			run_fn: multi_metric_mock_run
		})!
	r_ds_ok.destroy()

	// Mutate ds1 (add a 3rd episode): sp1 is now stale and must fail closed.
	mut ep3 := &dataset.Episode{}
	defer {
		ep3.destroy()
		unsafe { free(ep3) }
	}
	ep3_v := dataset.new_episode(dataset.EpisodeSpec{
		episode_id: 'ep-dom-3'
		group_id:   'g-3'
		frame:      f
	}, s_arr, 4)!
	unsafe {
		*ep3 = ep3_v
	}
	ds1.add_episode(ep3)!
	mut mr_stale := MultiMetricMockRunner{
		rows: ok_rows
	}
	if mut r_stale := run_evaluation_on_dataset_split(&ctx, mut ds1, 'm', '1.0', m_dig,
		sset, &sp1, .test, all_metrics, EvalRunnerRef{
			self:   &mr_stale
			run_fn: multi_metric_mock_run
		})
	{
		r_stale.destroy()
		assert false, 'stale SplitSummary must fail run_evaluation_on_dataset_split'
	} else {
		assert errors.code_of(err) == err_invalid_input
		assert errors.category_of(err) == .conflict
		errors.destroy_error(err)
	}
}
