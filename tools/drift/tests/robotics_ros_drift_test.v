module main

import base.clock
import base.context as bctx
import base.errors
import codec.interop
import codec.schema
import drift_v
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import robotics.ros
import time
import wire.dds
import x.json2

fn drift_ros_schema() !schema.Schema {
	return schema.new_schema('ros_sensor', schema.SchemaVersion{
		major: 1
		minor: 0
		patch: 0
	}, [
		schema.FieldSpec{
			id:          1
			name:        'data'
			kind:        .bytes_t
			requirement: .required
			max_bytes:   512
		},
	], schema.SchemaLimits{
		max_fields:     8
		max_name_bytes: 64
	})
}

fn drift_ros_qos(rel dds.ReliabilityKind) dds.Qos {
	return dds.Qos{
		reliability:   rel
		durability:    .volatile
		history:       .keep_last
		history_depth: 4
		deadline_ns:   1_000_000_000
		max_samples:   8
	}
}

fn drift_ros_frame(sid string) !robotics.SensorFrame {
	frame := spatial.new_frame_id('laser')!
	t := provenance.from_device_clock(7, 1_000_000_000)!
	mut payload := [u8(0x11), 0x22, 0x33, 0x44]
	defer {
		unsafe { payload.free() }
	}
	return robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         sid
		frame:             frame
		source_id:         'dev.laser.01'
		observed_at:       t
		received_at:       t
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_meter()
		max_payload_bytes: 512
	}, payload)
}

fn drift_lossy_encode(self voidptr, frame &robotics.SensorFrame, distro ros.RosDistro, mut dst []u8) !ros.ConversionReport {
	canon := ros.canonical_sensor_adapter()
	mut rep := canon.encode_into_fn(self, frame, distro, mut dst)!
	n := rep.bytes_converted()
	rep.destroy()
	return ros.new_conversion_report(true, 2, 'dropped covariance and frame suffix', distro,
		n)
}

fn drift_lossy_decode(self voidptr, payload []u8, distro ros.RosDistro, max_payload_bytes int) !ros.AdaptedMessage {
	canon := ros.canonical_sensor_adapter()
	mut msg := canon.decode_fn(self, payload, distro, max_payload_bytes)!
	defer {
		msg.destroy()
	}
	mut rep := ros.new_conversion_report(true, 2, 'dropped covariance and frame suffix', distro,
		payload.len)!
	defer {
		rep.destroy()
	}
	return ros.new_decoded_message(msg.frame_ref(), &rep)
}

fn run_robotics_ros_case(mut ctx drift_v.DriftContext, case_id string) ! {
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
		'ros_honest_predicates' {
			bool_out = ros.implements_native_rmw()
			bool_sec = ros.silently_drops_conversion_loss()
		}
		'ros_canonical_roundtrip' {
			sid := ctx.when_str(case_id, 'text_arg')!
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_node'
				namespace:   '/robot'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.new_abi_version(1, 0, 0, 0x99)!
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			})!
			defer {
				node.destroy()
			}
			mut sc := drift_ros_schema()!
			defer {
				sc.destroy()
			}
			q_be := drift_ros_qos(.best_effort)
			q_rel := drift_ros_qos(.reliable)
			mut topic := node.create_topic(dds.TopicSpec{
				name:              'scan'
				type_name:         'sensor_msgs/msg/LaserScan'
				qos:               q_be
				max_payload_bytes: 512
			}, &sc)!
			defer {
				topic.destroy()
			}
			mut pub_h := node.open_publisher(&topic, q_rel, ros.canonical_sensor_adapter(),
				.reject_lossy_conversion)!
			defer {
				pub_h.destroy()
			}
			mut sub_h := node.open_subscriber(&topic, q_be, ros.canonical_sensor_adapter(),
				.reject_lossy_conversion)!
			defer {
				sub_h.destroy()
			}
			mut b_ctx := bctx.background()
			mut sf := drift_ros_frame(sid)!
			defer {
				sf.destroy()
			}
			mut rcpt := pub_h.publish(mut b_ctx, &sf)!
			rcpt.destroy()
			mut msg, has := sub_h.read_next(mut b_ctx)!
			assert has
			text_out = msg.frame_ref().sensor_id().clone()
			bool_out = msg.report_ref().is_lossy()
			bool_sec = msg.frame_ref().payload_digest().equal(sf.payload_digest())
			msg.destroy()
		}
		'ros_qos_incompatible' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_qos'
				namespace:   '/robot'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.new_abi_version(1, 0, 0, 0x99)!
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			})!
			defer {
				node.destroy()
			}
			mut sc := drift_ros_schema()!
			defer {
				sc.destroy()
			}
			mut topic := node.create_topic(dds.TopicSpec{
				name:              'scan'
				type_name:         'sensor_msgs/msg/LaserScan'
				qos:               drift_ros_qos(.best_effort)
				max_payload_bytes: 512
			}, &sc)!
			defer {
				topic.destroy()
			}
			if mut sub_h := node.open_subscriber(&topic, drift_ros_qos(.reliable), ros.canonical_sensor_adapter(),
				.reject_lossy_conversion) {
				sub_h.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'ros_zero_local_abi' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			if mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_zero_abi'
				namespace:   '/robot'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.AbiVersion{
					major: 0
				}
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			}) {
				node.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'ros_abi_incompatible' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_abi'
				namespace:   '/robot'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.new_abi_version(1, 0, 0, 0x11)!
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			})!
			defer {
				node.destroy()
			}
			if _ := node.check_abi(interop.new_abi_version(2, 0, 0, 0x11)!) {
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'ros_lossy_denied' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_lossy_deny'
				namespace:   '/robot'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.new_abi_version(1, 0, 0, 0x11)!
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			})!
			defer {
				node.destroy()
			}
			mut sc := drift_ros_schema()!
			defer {
				sc.destroy()
			}
			mut topic := node.create_topic(dds.TopicSpec{
				name:              'scan'
				type_name:         'sensor_msgs/msg/LaserScan'
				qos:               drift_ros_qos(.reliable)
				max_payload_bytes: 512
			}, &sc)!
			defer {
				topic.destroy()
			}
			lossy := ros.MessageAdapterRef{
				self:           unsafe { nil }
				encode_into_fn: drift_lossy_encode
				decode_fn:      drift_lossy_decode
			}
			mut pub_h := node.open_publisher(&topic, drift_ros_qos(.reliable), lossy,
				.reject_lossy_conversion)!
			defer {
				pub_h.destroy()
			}
			mut b_ctx := bctx.background()
			mut sf := drift_ros_frame('scan-loss')!
			defer {
				sf.destroy()
			}
			if mut r := pub_h.publish(mut b_ctx, &sf) {
				r.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'ros_lossy_disclosed' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_lossy_allow'
				namespace:   '/robot'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.new_abi_version(1, 0, 0, 0x11)!
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			})!
			defer {
				node.destroy()
			}
			mut sc := drift_ros_schema()!
			defer {
				sc.destroy()
			}
			mut topic := node.create_topic(dds.TopicSpec{
				name:              'scan'
				type_name:         'sensor_msgs/msg/LaserScan'
				qos:               drift_ros_qos(.reliable)
				max_payload_bytes: 512
			}, &sc)!
			defer {
				topic.destroy()
			}
			lossy := ros.MessageAdapterRef{
				self:           unsafe { nil }
				encode_into_fn: drift_lossy_encode
				decode_fn:      drift_lossy_decode
			}
			mut pub_h := node.open_publisher(&topic, drift_ros_qos(.reliable), lossy,
				.allow_disclosed_loss)!
			defer {
				pub_h.destroy()
			}
			mut b_ctx := bctx.background()
			mut sf := drift_ros_frame('scan-loss-ok')!
			defer {
				sf.destroy()
			}
			mut rcpt := pub_h.publish(mut b_ctx, &sf)!
			bool_out = rcpt.report_ref().is_lossy()
			int_out = i64(rcpt.report_ref().dropped_fields_count())
			rcpt.destroy()
		}
		'ros_invalid_namespace' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			if mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_bad_ns'
				namespace:   'bad_ns'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.new_abi_version(1, 0, 0, 0x11)!
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			}) {
				node.destroy()
				ok = true
			} else {
				ok = false
				err_code = '${errors.code_of(err)}'
				category = errors.code_name(errors.category_of(err))
				errors.destroy_error(err)
			}
		}
		'ros_publish_closed' {
			mut mc := clock.new_manual_clock(clock.from_v_time(time.unix(1700000000),
				.manual)!, 1_000_000)!
			defer {
				mc.destroy()
			}
			clk := observe.manual_clock_ref(mc)!
			mut node := ros.new_node(ros.NodeConfig{
				name:        'drift_closed'
				namespace:   '/robot'
				distro:      .jazzy
				domain_id:   0
				abi_version: interop.new_abi_version(1, 0, 0, 0x11)!
				max_topics:  4
				max_writers: 4
				max_readers: 4
				clock:       clk
			})!
			defer {
				node.destroy()
			}
			mut sc := drift_ros_schema()!
			defer {
				sc.destroy()
			}
			mut topic := node.create_topic(dds.TopicSpec{
				name:              'scan'
				type_name:         'sensor_msgs/msg/LaserScan'
				qos:               drift_ros_qos(.reliable)
				max_payload_bytes: 512
			}, &sc)!
			defer {
				topic.destroy()
			}
			mut pub_h := node.open_publisher(&topic, drift_ros_qos(.reliable), ros.canonical_sensor_adapter(),
				.reject_lossy_conversion)!
			defer {
				pub_h.destroy()
			}
			pub_h.close()
			mut b_ctx := bctx.background()
			mut sf := drift_ros_frame('scan-closed')!
			defer {
				sf.destroy()
			}
			if mut r := pub_h.publish(mut b_ctx, &sf) {
				r.destroy()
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

fn test_robotics_ros_contract() ! {
	cases := [
		'honest-no-native-rmw-and-no-silent-loss-predicates',
		'canonical-adapter-lossless-pubsub-roundtrip',
		'subscriber-rejects-rxo-incompatible-qos',
		'node-rejects-zero-local-abi-version',
		'node-rejects-incompatible-abi-version',
		'lossy-conversion-denied-under-strict-policy',
		'lossy-conversion-disclosed-under-allow-policy',
		'node-rejects-non-canonical-namespace',
		'publish-fails-closed-after-close',
	]
	outcome := drift_v.run_drift_case(drift_v.RunOptions{
		contract: 'robotics-ros'
		test:     'tools.drift.tests.robotics_ros_drift_test#test_robotics_ros_contract'
		cases:    cases
	}, fn (mut ctx drift_v.DriftContext) ! {
		for cid in ctx.cases {
			run_robotics_ros_case(mut ctx, cid)!
		}
	})!
	assert outcome == 'passed'
}
