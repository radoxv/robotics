module ros

import base.clock
import base.context as bctx
import base.errors
import codec.interop
import codec.schema
import geometry.spatial
import kernels.units
import observations.provenance
import observations.quality
import observe
import robotics
import time
import wire.dds

fn make_test_schema() !schema.Schema {
	mut fields := [
		schema.FieldSpec{
			id:          1
			name:        'data'
			kind:        .bytes_t
			requirement: .required
			max_bytes:   1024
		},
	]
	defer {
		unsafe { fields.free() }
	}
	return schema.new_schema('sensor_msg', schema.SchemaVersion{
		major: 1
		minor: 0
		patch: 0
	}, fields, schema.SchemaLimits{
		max_fields:     16
		max_name_bytes: 64
	})
}

fn make_test_qos(rel dds.ReliabilityKind) dds.Qos {
	return dds.Qos{
		reliability:   rel
		durability:    .volatile
		history:       .keep_last
		history_depth: 4
		deadline_ns:   1_000_000_000
		max_samples:   8
	}
}

fn make_test_frame(sid string, payload []u8) !robotics.SensorFrame {
	frame := spatial.new_frame_id('laser')!
	t := provenance.from_device_clock(3, 1_500_000_000)!
	return robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         sid
		frame:             frame
		source_id:         'dev.laser.01'
		observed_at:       t
		received_at:       t
		sequence:          42
		quality:           quality.valid()
		unit:              units.unit_meter()
		max_payload_bytes: 512
	}, payload)
}

fn lossy_encode_into(self voidptr, frame &robotics.SensorFrame, distro RosDistro, mut dst []u8) !ConversionReport {
	mut rep := canonical_encode_into(self, frame, distro, mut dst)!
	bytes := rep.bytes_converted()
	rep.destroy()
	return new_conversion_report(true, 2, 'truncated covariance and frame suffix', distro,
		bytes)
}

fn lossy_decode(self voidptr, payload []u8, distro RosDistro, max_payload_bytes int) !AdaptedMessage {
	mut msg := canonical_decode(self, payload, distro, max_payload_bytes)!
	defer {
		msg.destroy()
	}
	mut rep := &ConversionReport{}
	unsafe {
		*rep = new_conversion_report(true, 2, 'truncated covariance and frame suffix',
			distro, payload.len)!
	}
	defer {
		rep.destroy()
		unsafe { free(rep) }
	}
	return new_decoded_message(msg.frame_ref(), rep)
}

fn test_ros_honest_predicates_and_config() ! {
	assert !implements_native_rmw()
	assert !silently_drops_conversion_loss()

	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	clk := observe.manual_clock_ref(mc)!

	// Zero ABI major must fail
	if mut n := new_node(NodeConfig{
		name:        'n1'
		namespace:   '/robot'
		distro:      .jazzy
		domain_id:   0
		abi_version: interop.AbiVersion{
			major: 0
		}
		max_topics:  8
		max_writers: 8
		max_readers: 8
		clock:       clk
	}) {
		n.destroy()
		assert false, 'zero abi major must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}

	// Non-canonical namespace must fail
	if mut n := new_node(NodeConfig{
		name:        'n1'
		namespace:   'no_leading_slash'
		distro:      .jazzy
		domain_id:   0
		abi_version: interop.new_abi_version(1, 0, 0, 123)!
		max_topics:  8
		max_writers: 8
		max_readers: 8
		clock:       clk
	}) {
		n.destroy()
		assert false, 'non-canonical namespace must fail'
	} else {
		assert errors.code_of(err) == err_invalid_config
		errors.destroy_error(err)
	}
}

fn check_ros_pubsub_roundtrip(mut node NodeRef, topic &TopicRef, mut pub_h RosPublisher, qos_best dds.Qos, sf &robotics.SensorFrame) ! {
	mut sub_h := node.open_subscriber(topic, qos_best, canonical_sensor_adapter(), .reject_lossy_conversion)!
	mut ctx := bctx.background()
	mut rcpt := pub_h.publish(mut ctx, sf)!
	assert rcpt.is_valid()
	assert !rcpt.report_ref().is_lossy()
	rcpt.destroy()

	mut msg, has := sub_h.read_next(mut ctx)!
	assert has
	assert msg.frame_ref().sensor_id() == 'scan-42'
	assert msg.frame_ref().payload_digest().equal(sf.payload_digest())
	assert !msg.report_ref().is_lossy()
	msg.destroy()

	mut empty_msg, has2 := sub_h.read_next(mut ctx)!
	empty_msg.destroy()
	assert !has2
	sub_h.destroy()
}

fn test_ros_canonical_roundtrip_qos_abi_and_loss() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	clk := observe.manual_clock_ref(mc)!
	abi := interop.new_abi_version(2, 1, 0, 0xabcdef)!

	mut node := &NodeRef{}
	unsafe {
		*node = new_node(NodeConfig{
			name:        'lidar_node'
			namespace:   '/robot'
			distro:      .jazzy
			domain_id:   0
			abi_version: abi
			max_topics:  8
			max_writers: 8
			max_readers: 8
			clock:       clk
		})!
	}
	defer {
		node.destroy()
		unsafe { free(node) }
	}

	node.check_abi(interop.new_abi_version(2, 0, 0, 0xabcdef)!)!
	if _ := node.check_abi(interop.new_abi_version(3, 0, 0, 0xabcdef)!) {
		assert false, 'incompatible abi must fail'
	} else {
		assert errors.code_of(err) == err_abi_incompatible
		errors.destroy_error(err)
	}

	mut sc := &schema.Schema{}
	unsafe {
		*sc = make_test_schema()!
	}
	defer {
		sc.destroy()
		unsafe { free(sc) }
	}
	qos_best := make_test_qos(.best_effort)
	qos_rel := make_test_qos(.reliable)

	mut topic := &TopicRef{}
	unsafe {
		*topic = node.create_topic(dds.TopicSpec{
			name:              'scan'
			type_name:         'sensor_msgs/msg/LaserScan'
			qos:               qos_best
			max_payload_bytes: 512
		}, sc)!
	}
	defer {
		topic.destroy()
		unsafe { free(topic) }
	}
	assert topic.name() == '/robot/scan'

	// Subscriber requesting reliable on best_effort topic must fail RxO check
	if mut bad_sub := node.open_subscriber(topic, qos_rel, canonical_sensor_adapter(),
		.reject_lossy_conversion) {
		bad_sub.destroy()
		assert false, 'rxo incompatible qos must fail'
	} else {
		assert errors.code_of(err) == err_qos_incompatible
		errors.destroy_error(err)
	}

	mut pub_h := node.open_publisher(topic, qos_rel, canonical_sensor_adapter(), .reject_lossy_conversion)!
	defer {
		pub_h.destroy()
	}

	mut ctx := bctx.background()
	mut payload := [u8(0xde), 0xad, 0xbe, 0xef]
	defer {
		unsafe { payload.free() }
	}
	mut sf := &robotics.SensorFrame{}
	unsafe {
		*sf = make_test_frame('scan-42', payload)!
	}
	defer {
		sf.destroy()
		unsafe { free(sf) }
	}
	check_ros_pubsub_roundtrip(mut node, topic, mut pub_h, qos_best, sf)!

	// Lossy adapter denied under .reject_lossy_conversion, allowed under .allow_disclosed_loss
	lossy_adapter := MessageAdapterRef{
		self:           unsafe { nil }
		encode_into_fn: lossy_encode_into
		decode_fn:      lossy_decode
	}
	mut pub_strict := node.open_publisher(topic, qos_rel, lossy_adapter, .reject_lossy_conversion)!
	defer {
		pub_strict.destroy()
	}
	if mut r := pub_strict.publish(mut ctx, sf) {
		r.destroy()
		assert false, 'lossy publish must fail under strict policy'
	} else {
		assert errors.code_of(err) == err_lossy_conversion_denied
		errors.destroy_error(err)
	}

	mut pub_allow := &RosPublisher{}
	unsafe {
		*pub_allow = node.open_publisher(topic, qos_rel, lossy_adapter, .allow_disclosed_loss)!
	}
	defer {
		pub_allow.destroy()
		unsafe { free(pub_allow) }
	}
	mut r_ok := pub_allow.publish(mut ctx, sf)!
	assert r_ok.report_ref().is_lossy()
	assert r_ok.report_ref().dropped_fields_count() == 2
	r_ok.destroy()

	// Publish after close fails closed
	pub_allow.close()
	if mut r := pub_allow.publish(mut ctx, sf) {
		r.destroy()
		assert false, 'publish after close must fail'
	} else {
		assert errors.code_of(err) == err_closed
		errors.destroy_error(err)
	}
}

fn test_ros_provenance_roundtrip_monotonic_loss_and_max_writers() ! {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	defer {
		mc.destroy()
		unsafe { free(mc) }
	}
	clk := observe.manual_clock_ref(mc)!
	mut node := new_node(NodeConfig{
		name:        'prov_node'
		namespace:   '/robot'
		distro:      .jazzy
		domain_id:   0
		abi_version: interop.AbiVersion{
			major: 1
			minor: 0
			patch: 0
		}
		max_topics:  4
		max_writers: 1
		max_readers: 4
		clock:       clk
	})!
	defer {
		node.destroy()
	}
	mut sch := make_test_schema()!
	defer {
		sch.destroy()
	}
	qos := make_test_qos(.reliable)
	mut topic := node.create_topic(dds.TopicSpec{
		name:              'imu'
		type_name:         'sensor_msgs/msg/Imu'
		qos:               qos
		max_payload_bytes: 256
	}, &sch)!
	defer {
		topic.destroy()
	}
	canon := canonical_sensor_adapter()

	// 1. max_writers enforcement and reclamation after pub.destroy()
	mut pub1 := node.open_publisher(&topic, qos, canon, .reject_lossy_conversion)!
	if mut pub2 := node.open_publisher(&topic, qos, canon, .reject_lossy_conversion) {
		pub2.destroy()
		pub1.destroy()
		assert false, 'exceeding max_writers must fail'
	} else {
		assert errors.code_of(err) == err_limit_exceeded
		errors.destroy_error(err)
	}
	pub1.destroy()
	mut pub_reclaimed := node.open_publisher(&topic, qos, canon, .reject_lossy_conversion)!
	defer {
		pub_reclaimed.destroy()
	}
	mut sub := node.open_subscriber(&topic, qos, canon, .reject_lossy_conversion)!
	defer {
		sub.destroy()
	}
	mut ctx := bctx.background()
	frame_id := spatial.new_frame_id('imu')!
	mut payload := [u8(1), 2, 3]
	defer {
		unsafe { payload.free() }
	}

	// 2. Lossless .wall_utc round-trip
	w1 := clock.new_timestamp(1700000300, 100_000_000, 0, .utc_z, 9, .system_utc)!
	w2 := clock.new_timestamp(1700000300, 250_000_000, 0, .utc_z, 9, .system_utc)!
	tw_obs := provenance.from_wall(w1)!
	tw_recv := provenance.from_wall(w2)!
	mut sf_wall := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'imu-w'
		frame:             frame_id
		source_id:         'dev.imu.01'
		observed_at:       tw_obs
		received_at:       tw_recv
		sequence:          1
		quality:           quality.valid()
		unit:              units.unit_meter()
		max_payload_bytes: 256
	}, payload)!
	defer {
		sf_wall.destroy()
	}
	mut pr_w := pub_reclaimed.publish(mut ctx, &sf_wall)!
	assert !pr_w.report_ref().is_lossy()
	pr_w.destroy()
	mut msg_w, has_w := sub.read_next(mut ctx)!
	assert has_w
	assert !msg_w.report_ref().is_lossy()
	assert msg_w.frame_ref().observed_at().compare_in_domain(tw_obs)! == 0
	assert msg_w.frame_ref().received_at().compare_in_domain(tw_recv)! == 0
	msg_w.destroy()

	// 3. Lossless .external_device with correlated wall timestamp & distinct obs != recv
	wd_obs := clock.new_timestamp(1700000400, 10_000_000, 0, .utc_z, 9, .manual)!
	wd_recv := clock.new_timestamp(1700000400, 35_000_000, 0, .utc_z, 9, .manual)!
	td_obs := provenance.from_device_clock_with_wall(9, 1_000_000, wd_obs)!
	td_recv := provenance.from_device_clock_with_wall(9, 26_000_000, wd_recv)!
	mut sf_dev := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'imu-d'
		frame:             frame_id
		source_id:         'dev.imu.02'
		observed_at:       td_obs
		received_at:       td_recv
		sequence:          2
		quality:           quality.valid()
		unit:              units.unit_meter()
		max_payload_bytes: 256
	}, payload)!
	defer {
		sf_dev.destroy()
	}
	mut pr_d := pub_reclaimed.publish(mut ctx, &sf_dev)!
	assert !pr_d.report_ref().is_lossy()
	pr_d.destroy()
	mut msg_d, has_d := sub.read_next(mut ctx)!
	assert has_d
	assert !msg_d.report_ref().is_lossy()
	assert msg_d.frame_ref().observed_at().compare_in_domain(td_obs)! == 0
	assert msg_d.frame_ref().received_at().compare_in_domain(td_recv)! == 0
	out_wd := msg_d.frame_ref().observed_at().wall() or {
		assert false, 'missing device wall timestamp'
		clock.Timestamp{}
	}
	assert out_wd.unix_seconds() == 1700000400 && out_wd.nanoseconds() == 10_000_000
	msg_d.destroy()

	// 4. .monotonic_local rejected under .reject_lossy_conversion, disclosed under .allow_disclosed_loss
	tm_obs := provenance.from_instant(clock.monotonic_now())!
	mut sf_mono := robotics.new_sensor_frame(robotics.SensorFrameSpec{
		sensor_id:         'imu-m'
		frame:             frame_id
		source_id:         'dev.imu.03'
		observed_at:       tm_obs
		received_at:       tm_obs
		sequence:          3
		quality:           quality.valid()
		unit:              units.unit_meter()
		max_payload_bytes: 256
	}, payload)!
	defer {
		sf_mono.destroy()
	}
	if mut pr_bad := pub_reclaimed.publish(mut ctx, &sf_mono) {
		pr_bad.destroy()
		assert false, 'monotonic_local must be rejected under .reject_lossy_conversion'
	} else {
		assert errors.code_of(err) == err_lossy_conversion_denied
		errors.destroy_error(err)
	}
	pub_reclaimed.close()
	pub_reclaimed.destroy()

	mut pub_allow := node.open_publisher(&topic, qos, canon, .allow_disclosed_loss)!
	defer {
		pub_allow.destroy()
	}
	mut pr_ok := pub_allow.publish(mut ctx, &sf_mono)!
	assert pr_ok.report_ref().is_lossy()
	assert pr_ok.report_ref().dropped_fields_count() == 1
	pr_ok.destroy()
}
