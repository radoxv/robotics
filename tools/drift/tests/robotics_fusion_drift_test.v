module main

import base.clock
import base.errors
import drift_v
import kernels.units
import observations.provenance
import observations.quality
import robotics
import robotics.fusion
import time
import x.json2

fn run_robotics_fusion_case(mut ctx drift_v.DriftContext, case_id string) ! {
	op := ctx.when_str(case_id, 'operation')!
	mut ok := true
	mut err_code := ''
	mut category := ''
	mut int_out := i64(0)
	mut int_sec := i64(0)
	mut num_out := 0.0
	mut num_sec := 0.0
	mut bool_out := false
	observed_writes := []string{}

	mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
		1_000_000)!
	defer {
		mc.destroy()
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mut src := provenance.new_source('drift.fusion')!
	defer {
		src.destroy()
	}
	mut mdl := provenance.new_model('drift.fusion.model', '1.0', .weighted_fusion)!
	defer {
		mdl.destroy()
	}
	f := robotics.new_frame_id('base_link')!

	match op {
		'fusion_honest_predicate' {
			bool_out = fusion.assumes_uncorrelated_without_policy()
		}
		'fusion_independent_ivw' {
			x0 := ctx.when_any(case_id, 'num_input')!.f64()
			x1 := ctx.when_any(case_id, 'num_arg')!.f64()
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              500 * time.millisecond
				max_age:               1000 * time.millisecond
				correlation_policy:    .independent_inverse_variance
				outlier_policy:        .reject_mahalanobis
				mahalanobis_threshold: 3.0
				min_usable_inputs:     1
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       x0
					variance:    2.0
				},
				fusion.FusionSample{
					source_id:   's2'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       x1
					variance:    2.0
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t0
				fused_source: &src
				fused_model:  &mdl
			}
			mut res := fusion.fuse_scalar(cfg, &input)!
			defer {
				res.destroy()
			}
			mut est := res.estimate_clone()
			defer {
				est.destroy()
			}
			int_out = res.residuals_ref().used_inputs()
			num_out = est.value() or { 0.0 }
			num_sec = res.fused_variance()
			bool_out = res.fused_variance() < 2.0
		}
		'fusion_covariance_intersection' {
			x0 := ctx.when_any(case_id, 'num_input')!.f64()
			x1 := ctx.when_any(case_id, 'num_arg')!.f64()
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              500 * time.millisecond
				max_age:               1000 * time.millisecond
				correlation_policy:    .covariance_intersection
				outlier_policy:        .reject_mahalanobis
				mahalanobis_threshold: 3.0
				min_usable_inputs:     1
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       x0
					variance:    2.0
				},
				fusion.FusionSample{
					source_id:   's2'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       x1
					variance:    2.0
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t0
				fused_source: &src
				fused_model:  &mdl
			}
			mut res := fusion.fuse_scalar(cfg, &input)!
			defer {
				res.destroy()
			}
			mut est := res.estimate_clone()
			defer {
				est.destroy()
			}
			num_out = est.value() or { 0.0 }
			num_sec = res.fused_variance()
			bool_out = res.fused_variance() >= 2.0
		}
		'fusion_missing_not_zero' {
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              500 * time.millisecond
				max_age:               1000 * time.millisecond
				correlation_policy:    .independent_inverse_variance
				outlier_policy:        .reject_mahalanobis
				mahalanobis_threshold: 3.0
				min_usable_inputs:     1
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    2.0
				},
				fusion.FusionSample{
					source_id:   's2'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       12.0
					variance:    2.0
				},
				fusion.FusionSample{
					source_id:   's_miss'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   false
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t0
				fused_source: &src
				fused_model:  &mdl
			}
			mut res := fusion.fuse_scalar(cfg, &input)!
			defer {
				res.destroy()
			}
			mut est := res.estimate_clone()
			defer {
				est.destroy()
			}
			int_out = res.residuals_ref().used_inputs()
			int_sec = res.residuals_ref().missing_inputs()
			num_out = est.value() or { 0.0 }
			bool_out = int_sec == 1
		}
		'fusion_outlier_rejected' {
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              500 * time.millisecond
				max_age:               1000 * time.millisecond
				correlation_policy:    .independent_inverse_variance
				outlier_policy:        .reject_mahalanobis
				mahalanobis_threshold: 3.0
				min_usable_inputs:     1
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    1.0
				},
				fusion.FusionSample{
					source_id:   's2'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    1.0
				},
				fusion.FusionSample{
					source_id:   's_out'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       100.0
					variance:    1.0
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t0
				fused_source: &src
				fused_model:  &mdl
			}
			mut res := fusion.fuse_scalar(cfg, &input)!
			defer {
				res.destroy()
			}
			mut est := res.estimate_clone()
			defer {
				est.destroy()
			}
			int_out = res.residuals_ref().outlier_inputs()
			num_out = est.value() or { 0.0 }
			bool_out = int_out == 1
		}
		'fusion_fail_on_outlier' {
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              500 * time.millisecond
				max_age:               1000 * time.millisecond
				correlation_policy:    .independent_inverse_variance
				outlier_policy:        .fail_on_outlier
				mahalanobis_threshold: 3.0
				min_usable_inputs:     1
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    1.0
				},
				fusion.FusionSample{
					source_id:   's2'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    1.0
				},
				fusion.FusionSample{
					source_id:   's_out'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       100.0
					variance:    1.0
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t0
				fused_source: &src
				fused_model:  &mdl
			}
			if mut res := fusion.fuse_scalar(cfg, &input) {
				res.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'fusion_insufficient_inputs' {
			lim := int(ctx.when_int(case_id, 'int_limit')!)
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              500 * time.millisecond
				max_age:               1000 * time.millisecond
				correlation_policy:    .independent_inverse_variance
				outlier_policy:        .reject_mahalanobis
				mahalanobis_threshold: 3.0
				min_usable_inputs:     lim
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    1.0
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t0
				fused_source: &src
				fused_model:  &mdl
			}
			if mut res := fusion.fuse_scalar(cfg, &input) {
				res.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'fusion_unit_mismatch' {
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              500 * time.millisecond
				max_age:               1000 * time.millisecond
				correlation_policy:    .independent_inverse_variance
				outlier_policy:        .reject_mahalanobis
				mahalanobis_threshold: 3.0
				min_usable_inputs:     1
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_second()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    1.0
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t0
				fused_source: &src
				fused_model:  &mdl
			}
			if mut res := fusion.fuse_scalar(cfg, &input) {
				res.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'fusion_skew_exceeded' {
			mc.advance(800 * time.millisecond)!
			t1 := provenance.from_instant(mc.monotonic_now()!)!
			cfg := fusion.FusionConfig{
				target_frame:          f
				unit:                  units.unit_meter()
				max_inputs:            4
				max_skew:              100 * time.millisecond
				max_age:               2000 * time.millisecond
				correlation_policy:    .independent_inverse_variance
				outlier_policy:        .reject_mahalanobis
				mahalanobis_threshold: 3.0
				min_usable_inputs:     1
				usability:             .valid_only
			}
			mut samples := [
				fusion.FusionSample{
					source_id:   's1'
					frame:       f
					observed_at: t0
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       10.0
					variance:    1.0
				},
				fusion.FusionSample{
					source_id:   's2'
					frame:       f
					observed_at: t1
					unit:        units.unit_meter()
					quality:     quality.valid()
					has_value:   true
					value:       12.0
					variance:    1.0
				},
			]
			defer {
				unsafe { samples.free() }
			}
			input := fusion.FusionInput{
				samples:      samples
				now:          t1
				fused_source: &src
				fused_model:  &mdl
			}
			if mut res := fusion.fuse_scalar(cfg, &input) {
				res.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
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
	obs_map['int_output'] = json2.Any(int_out)
	obs_map['int_secondary'] = json2.Any(int_sec)
	obs_map['num_output'] = json2.Any(num_out)
	obs_map['num_secondary'] = json2.Any(num_sec)
	obs_map['bool_output'] = json2.Any(bool_out)
	obs := json2.Any(obs_map).json_str()
	defer {
		unsafe {
			obs.free()
			if err_code != '' {
				err_code.free()
			}
		}
	}
	ctx.check_projection(case_id, obs)!
	if !ctx.in_mutation {
		payload := json2.decode[json2.Any](obs)!
		ctx.record_observation_with_writes(case_id, payload, observed_writes)
	}
}

fn test_robotics_fusion_contract() ! {
	cases := [
		'honest-no-implicit-uncorrelated-predicate',
		'independent-inverse-variance-reduces-variance',
		'covariance-intersection-is-conservative',
		'missing-samples-counted-not-zero-filled',
		'mahalanobis-outlier-rejected-from-mean',
		'fail-on-outlier-policy-rejects-call',
		'reject-insufficient-usable-inputs',
		'reject-unit-mismatch',
		'reject-skew-exceeded',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-fusion'
		test:     'tools.drift.tests.robotics_fusion_drift_test#test_robotics_fusion_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_fusion_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
