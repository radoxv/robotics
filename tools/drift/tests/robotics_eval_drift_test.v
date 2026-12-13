module main

import base.context as bctx
import base.errors
import drift_v
import inspect
import kernels.units
import math
import robotics.eval as reval
import simulation.robotics_sim
import x.json2

struct DriftEvalRunner {
mut:
	fail_idx int = -1
	idx      int
	vals     []f64
}

fn drift_eval_run(self voidptr, _ctx &bctx.Context, entry &reval.ScenarioEntry, metrics []reval.Metric) !reval.ScenarioOutcome {
	mut dr := unsafe { &DriftEvalRunner(self) }
	cur := dr.idx
	dr.idx++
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
	if cur == dr.fail_idx {
		for i := 0; i < metrics.len; i++ {
			hv[i] = false
			mv[i] = 0.0
		}
		return reval.new_scenario_outcome(entry.scenario_id(), false, 'sim_timeout',
			hv, mv, false, inspect.Digest{})
	}
	for i := 0; i < metrics.len; i++ {
		hv[i] = true
		mv[i] = dr.vals[cur]
	}
	return reval.new_scenario_outcome(entry.scenario_id(), true, '', hv, mv, false, inspect.Digest{})
}

fn drift_eval_gap() robotics_sim.SimToRealGap {
	return robotics_sim.SimToRealGap{
		contact_model:           .rigid_impulse
		actuation_model:         .first_order_lag
		sensor_noise_model:      .gaussian_iid
		max_dt_s:                0.01
		known_unmodeled_effects: 'cable_drag'
	}
}

fn verdict_str(v string) string {
	return v
}

fn run_robotics_eval_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'eval_honest_predicates' {
			bool_out = reval.certifies_real_world_safety()
			bool_sec = reval.treats_sim_pass_as_field_safe()
		}
		'eval_metric_unit_mismatch' {
			m := reval.Metric{
				name:               'pos_err'
				kind:               .position_rmse
				unit:               units.unit_joule()
				direction:          .lower_is_better
				pass_threshold:     0.5
				baseline_value:     0.6
				max_regression_abs: 0.1
			}
			if _ := m.validate() {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'eval_scenario_safety_claim' {
			mut specs := []reval.ScenarioEntrySpec{cap: 1}
			unsafe { specs.flags.set(.noslices) }
			defer {
				unsafe { specs.free() }
			}
			specs << reval.ScenarioEntrySpec{
				scenario_id:     'sc-1'
				episode_id:      'ep-1'
				seed:            1
				sim_to_real_gap: drift_eval_gap()
				safety_boundary: .unset
			}
			mut tags := []string{cap: 1}
			unsafe { tags.flags.set(.noslices) }
			defer {
				unsafe { tags.free() }
			}
			tags << 'nav'
			if mut ss := reval.new_scenario_set('s1', '1.0', specs, tags, 4) {
				ss.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'eval_duplicate_scenario' {
			mut specs := []reval.ScenarioEntrySpec{cap: 2}
			unsafe { specs.flags.set(.noslices) }
			defer {
				unsafe { specs.free() }
			}
			specs << reval.ScenarioEntrySpec{
				scenario_id:     'sc-dup'
				episode_id:      'ep-1'
				seed:            1
				sim_to_real_gap: drift_eval_gap()
				safety_boundary: .no_safety_claim
			}
			specs << reval.ScenarioEntrySpec{
				scenario_id:     'sc-dup'
				episode_id:      'ep-2'
				seed:            2
				sim_to_real_gap: drift_eval_gap()
				safety_boundary: .no_safety_claim
			}
			mut tags := []string{cap: 1}
			unsafe { tags.flags.set(.noslices) }
			defer {
				unsafe { tags.free() }
			}
			tags << 'nav'
			if mut ss := reval.new_scenario_set('s-dup', '1.0', specs, tags, 4) {
				ss.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'eval_reject_nan_metric' {
			mut hv := [true]
			mut mv := [math.nan()]
			defer {
				unsafe {
					hv.free()
					mv.free()
				}
			}
			if mut oc := reval.new_scenario_outcome('sc-nan', true, '', hv, mv, false,
				inspect.Digest{})
			{
				oc.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'eval_run_passed', 'eval_run_regressed', 'eval_singleton_inconclusive',
		'eval_preserves_failures' {
			n_sc := if op == 'eval_singleton_inconclusive' { 1 } else { 2 }
			mut specs := []reval.ScenarioEntrySpec{cap: n_sc}
			unsafe { specs.flags.set(.noslices) }
			defer {
				unsafe { specs.free() }
			}
			for i := 0; i < n_sc; i++ {
				specs << reval.ScenarioEntrySpec{
					scenario_id:     'sc-${i}'
					episode_id:      'ep-${i}'
					seed:            u64(i + 1)
					sim_to_real_gap: drift_eval_gap()
					safety_boundary: .no_safety_claim
				}
			}
			mut tags := []string{cap: 1}
			unsafe { tags.flags.set(.noslices) }
			defer {
				unsafe { tags.free() }
			}
			tags << 'eval'
			mut ss := reval.new_scenario_set('drift-suite', '1.0.0', specs, tags, 4)!
			defer {
				ss.destroy()
			}
			mut metrics := []reval.Metric{cap: 1}
			unsafe { metrics.flags.set(.noslices) }
			defer {
				unsafe { metrics.free() }
			}
			metrics << reval.Metric{
				name:               'position_rmse'
				kind:               .position_rmse
				unit:               units.unit_meter()
				direction:          .lower_is_better
				pass_threshold:     0.4
				baseline_value:     0.5
				max_regression_abs: 0.1
			}
			b_ctx := bctx.background()
			m_dig := inspect.sha256_bytes([u8(1), 2, 3])
			mut vals := if op == 'eval_run_regressed' { [1.4, 1.6] } else { [0.2, 0.3] }
			defer {
				unsafe { vals.free() }
			}
			mut dr := DriftEvalRunner{
				fail_idx: if op == 'eval_preserves_failures' { 1 } else { -1 }
				vals:     vals
			}
			runner := reval.EvalRunnerRef{
				self:   &dr
				run_fn: drift_eval_run
			}
			mut rpt := reval.run_evaluation(&b_ctx, 'drift-model', '1.0', m_dig, &ss,
				metrics, runner)!
			defer {
				rpt.destroy()
			}
			mut ms := rpt.summary_at(0)!
			defer {
				ms.destroy()
			}
			status = match rpt.overall_verdict() {
				.unset { 'unset' }
				.passed { 'passed' }
				.regressed { 'regressed' }
				.inconclusive_sample_size { 'inconclusive_sample_size' }
			}
			match op {
				'eval_run_passed' {
					num_out = ms.mean() or { 0.0 }
					num_sec = ms.baseline_delta() or { 0.0 }
					bool_out = rpt.is_sim_only_disclaimer()
					bool_sec = rpt.is_safety_certified()
				}
				'eval_run_regressed' {
					num_out = ms.mean() or { 0.0 }
					bool_out = ms.passed_threshold()
				}
				'eval_singleton_inconclusive' {
					bool_out = ms.std_dev() != none || ms.confidence_interval() != none
				}
				'eval_preserves_failures' {
					int_out = rpt.total_scenarios()
					int_sec = rpt.failed_scenarios()
				}
				else {}
			}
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

fn test_robotics_eval_contract() ! {
	cases := [
		'honest-no-real-world-safety-predicates',
		'metric-rejects-wrong-physical-unit-dimension',
		'scenario-rejects-unset-safety-boundary',
		'run-evaluation-passing-baseline-and-disclaimers',
		'run-evaluation-detects-baseline-regression',
		'singleton-sample-reports-inconclusive-no-fabricated-std',
		'run-evaluation-preserves-explicit-scenario-failures',
		'scenario-set-rejects-duplicate-ids',
		'run-evaluation-rejects-nan-metric-value',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-eval'
		test:     'tools.drift.tests.robotics_eval_drift_test#test_robotics_eval_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_eval_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
