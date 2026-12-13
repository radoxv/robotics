module eval

import base.context as bctx
import inspect
import kernels.random
import kernels.units
import math
import simulation.robotics_sim

struct LawRunner {
mut:
	idx  int
	vals []f64
}

fn law_run(self voidptr, _ctx &bctx.Context, entry &ScenarioEntry, metrics []Metric) !ScenarioOutcome {
	mut r := unsafe { &LawRunner(self) }
	v := r.vals[r.idx]
	r.idx++
	mut hv := []bool{len: metrics.len, cap: metrics.len, init: true}
	unsafe { hv.flags.set(.noslices) }
	defer {
		unsafe { hv.free() }
	}
	mut mv := []f64{len: metrics.len, cap: metrics.len, init: v}
	unsafe { mv.flags.set(.noslices) }
	defer {
		unsafe { mv.free() }
	}
	return new_scenario_outcome(entry.scenario_id(), true, '', hv, mv, false, inspect.Digest{})
}

fn make_law_spec(i int, gap robotics_sim.SimToRealGap) ScenarioEntrySpec {
	return ScenarioEntrySpec{
		scenario_id:     'law-sc-${i}'
		episode_id:      'law-ep-${i}'
		seed:            u64(i + 1)
		sim_to_real_gap: gap
		safety_boundary: .no_safety_claim
	}
}

fn test_law_physical_metric_aggregation_and_disclaimers() ! {
	mut rng := random.seeded(random.seed_from_u64(0x2213_2026_0001), .pcg32_v1)!
	n := 16
	gap := robotics_sim.SimToRealGap{
		contact_model:           .penalty_spring
		actuation_model:         .saturated_torque
		sensor_noise_model:      .gaussian_iid
		max_dt_s:                0.005
		known_unmodeled_effects: 'floor_compliance'
	}

	mut specs := []ScenarioEntrySpec{cap: n}
	unsafe { specs.flags.set(.noslices) }
	defer {
		for i := 0; i < specs.len; i++ {
			unsafe {
				specs[i].scenario_id.free()
				specs[i].episode_id.free()
			}
		}
		unsafe { specs.free() }
	}
	mut vals := []f64{cap: n}
	unsafe { vals.flags.set(.noslices) }
	defer {
		unsafe { vals.free() }
	}
	mut oracle_sum := 0.0
	mut oracle_min := math.inf(1)
	mut oracle_max := math.inf(-1)
	for i := 0; i < n; i++ {
		v := 0.1 + rng.next_f64_unit()! * 0.4
		vals << v
		oracle_sum += v
		if v < oracle_min {
			oracle_min = v
		}
		if v > oracle_max {
			oracle_max = v
		}
		specs << make_law_spec(i, gap)
	}
	oracle_mean := oracle_sum / f64(n)
	mut sq_dev := 0.0
	for v in vals {
		d := v - oracle_mean
		sq_dev += d * d
	}
	oracle_std := math.sqrt(sq_dev / f64(n - 1))
	oracle_half_w := 1.96 * oracle_std / math.sqrt(f64(n))

	mut tags := []string{cap: 1}
	unsafe { tags.flags.set(.noslices) }
	defer {
		unsafe { (&array(&tags)).free() }
	}
	tags << 'law'
	mut sset := new_scenario_set('law-suite', '1.0.0', specs, tags, 32)!
	defer {
		sset.destroy()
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
		baseline_value:     0.5
		max_regression_abs: 0.5
	}

	ctx := bctx.background()
	mut dig_bytes := [u8(1), 3, 3, 7]
	defer {
		unsafe { dig_bytes.free() }
	}
	m_dig := inspect.sha256_bytes(dig_bytes)
	mut lr := LawRunner{
		vals: vals
	}
	runner := EvalRunnerRef{
		self:   &lr
		run_fn: law_run
	}
	mut sset_ptr := &sset
	mut rpt := run_evaluation(&ctx, 'law-model', '1.0.0', m_dig, sset_ptr, metrics,
		runner)!
	defer {
		rpt.destroy()
	}

	assert rpt.is_sim_only_disclaimer()
	assert !rpt.is_safety_certified()
	mut ms := rpt.summary_at(0)!
	defer {
		ms.destroy()
	}
	assert ms.sample_count() == n
	assert math.abs((ms.mean() or { 0.0 }) - oracle_mean) < 1e-12
	assert math.abs((ms.min() or { 0.0 }) - oracle_min) < 1e-12
	assert math.abs((ms.max() or { 0.0 }) - oracle_max) < 1e-12
	assert math.abs((ms.std_dev() or { 0.0 }) - oracle_std) < 1e-12
	ci := ms.confidence_interval() or { return error('expected CI for n >= 2') }
	assert math.abs(ci.lower() - (oracle_mean - oracle_half_w)) < 1e-9
	assert math.abs(ci.upper() - (oracle_mean + oracle_half_w)) < 1e-9
}
