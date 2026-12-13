module fusion

import base.clock
import kernels.units
import math
import observations
import observations.provenance
import observations.quality
import robotics
import time

struct Lcg {
mut:
	s u64
}

fn (mut l Lcg) next() u64 {
	l.s = l.s * 6364136223846793005 + 1442695040888963407
	return l.s
}

fn (mut l Lcg) unit() f64 {
	v := l.next() >> 11
	return f64(v) / f64(u64(1) << 53)
}

fn test_law_ivw_and_ci_against_reference_oracle() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.destroy()
	unsafe { free(mc) }

	mut src := &provenance.Source{}
	mut mdl := &provenance.ModelRef{}
	unsafe {
		*src = provenance.new_source('law.fusion')!
		*mdl = provenance.new_model('law.model', '1.0', .weighted_fusion)!
	}
	defer {
		src.destroy()
		mdl.destroy()
		unsafe {
			free(src)
			free(mdl)
		}
	}
	f := robotics.new_frame_id('base_link')!

	cfg_ivw := FusionConfig{
		target_frame:          f
		unit:                  units.unit_meter()
		max_inputs:            8
		max_skew:              time.second
		max_age:               time.second
		correlation_policy:    .independent_inverse_variance
		outlier_policy:        .downweight_huber
		mahalanobis_threshold: 100.0
		min_usable_inputs:     2
		usability:             .valid_only
	}
	cfg_ci := FusionConfig{
		target_frame:          f
		unit:                  units.unit_meter()
		max_inputs:            8
		max_skew:              time.second
		max_age:               time.second
		correlation_policy:    .covariance_intersection
		outlier_policy:        .downweight_huber
		mahalanobis_threshold: 100.0
		min_usable_inputs:     2
		usability:             .valid_only
	}

	mut lcg := Lcg{
		s: u64(0x5eed2206)
	}
	for trial := 0; trial < 20; trial++ {
		n := 2 + int(lcg.next() % 5)
		mut samples := []FusionSample{cap: n}
		unsafe { samples.flags.set(.noslices) }
		defer {
			unsafe { samples.free() }
		}
		mut min_x := math.inf(1)
		mut max_x := math.inf(-1)
		mut min_v := math.inf(1)
		mut sum_w := 0.0
		mut sum_wx := 0.0
		for i := 0; i < n; i++ {
			x := -50.0 + 100.0 * lcg.unit()
			v := 0.1 + 10.0 * lcg.unit()
			if x < min_x {
				min_x = x
			}
			if x > max_x {
				max_x = x
			}
			if v < min_v {
				min_v = v
			}
			sum_w += 1.0 / v
			sum_wx += x / v
			samples << FusionSample{
				source_id:   'src'
				frame:       f
				observed_at: t0
				unit:        units.unit_meter()
				quality:     quality.valid()
				has_value:   true
				value:       x
				variance:    v
			}
		}
		mut input := &FusionInput{
			samples:      samples
			now:          t0
			fused_source: src
			fused_model:  mdl
		}

		// Independent IVW oracle.
		oracle_mu := sum_wx / sum_w
		oracle_var := 1.0 / sum_w
		mut res_ivw := &FusionResult{}
		mut est_ivw := &observations.Estimate[f64]{}
		unsafe {
			*res_ivw = fuse_scalar(cfg_ivw, input)!
			*est_ivw = res_ivw.estimate_clone()
		}
		mu_ivw := est_ivw.value() or { 0.0 }
		assert math.abs(mu_ivw - oracle_mu) < 1e-10
		assert math.abs(res_ivw.fused_variance() - oracle_var) < 1e-10
		assert res_ivw.fused_variance() <= min_v + 1e-12
		est_ivw.destroy()
		res_ivw.destroy()
		unsafe {
			free(est_ivw)
			free(res_ivw)
		}

		// Conservative Covariance Intersection law.
		mut res_ci := &FusionResult{}
		mut est_ci := &observations.Estimate[f64]{}
		unsafe {
			*res_ci = fuse_scalar(cfg_ci, input)!
			*est_ci = res_ci.estimate_clone()
		}
		mu_ci := est_ci.value() or { 0.0 }
		assert res_ci.fused_variance() >= min_v - 1e-12
		assert mu_ci >= min_x - 1e-12 && mu_ci <= max_x + 1e-12
		est_ci.destroy()
		res_ci.destroy()
		unsafe {
			free(est_ci)
			free(res_ci)
			free(input)
		}
	}
}
