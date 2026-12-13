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

fn law_make_schema() !schema.Schema {
	mut fields := [
		schema.FieldSpec{
			id:          1
			name:        'payload'
			kind:        .bytes_t
			requirement: .required
			max_bytes:   512
		},
	]
	defer {
		unsafe { fields.free() }
	}
	return schema.new_schema('law_msg', schema.SchemaVersion{
		major: 1
		minor: 0
		patch: 0
	}, fields, schema.SchemaLimits{
		max_fields:     8
		max_name_bytes: 64
	})
}

fn law_lossy_enc(self voidptr, frame &robotics.SensorFrame, distro RosDistro, mut dst []u8) !ConversionReport {
	mut r := canonical_encode_into(self, frame, distro, mut dst)!
	n := r.bytes_converted()
	r.destroy()
	return new_conversion_report(true, 1, 'dropped intensity channel', distro, n)
}

fn law_lossy_dec(self voidptr, payload []u8, distro RosDistro, max_payload_bytes int) !AdaptedMessage {
	mut m := &AdaptedMessage{}
	unsafe {
		*m = canonical_decode(self, payload, distro, max_payload_bytes)!
	}
	defer {
		m.destroy()
		unsafe { free(m) }
	}
	mut r := &ConversionReport{}
	unsafe {
		*r = new_conversion_report(true, 1, 'dropped intensity channel', distro, payload.len)!
	}
	defer {
		r.destroy()
		unsafe { free(r) }
	}
	return new_decoded_message(m.frame_ref(), r)
}

fn publish_and_verify_law_frame(mut ctx bctx.Context, mut pub_c RosPublisher, mut sub_c RosSubscriber, frame_id spatial.FrameId, idx int) ! {
	t := provenance.from_device_clock(7, u64(idx + 1) * 10_000_000)!
	mut p := [u8(idx), u8(idx + 1), u8(idx + 2)]
	sid := 'cloud-${idx}'
	defer {
		unsafe {
			p.free()
			sid.free()
		}
	}
	mut sf := &robotics.SensorFrame{}
	unsafe {
		*sf = robotics.new_sensor_frame(robotics.SensorFrameSpec{
			sensor_id:         sid
			frame:             frame_id
			source_id:         'dev.cloud'
			observed_at:       t
			received_at:       t
			sequence:          u64(idx + 1)
			quality:           quality.valid()
			unit:              units.unit_meter()
			max_payload_bytes: 512
		}, p)!
	}
	defer {
		sf.destroy()
		unsafe { free(sf) }
	}
	mut rc := pub_c.publish(mut ctx, sf)!
	rc.destroy()
	mut msg, has := sub_c.read_next(mut ctx)!
	assert has
	assert msg.frame_ref().payload_digest().equal(sf.payload_digest())
	assert !msg.report_ref().is_lossy()
	msg.destroy()
}

fn check_law_ros_canonical(mut node NodeRef, topic &TopicRef, mut pub_c RosPublisher, qos_be dds.Qos, frame_id spatial.FrameId) ! {
	mut sub_c := node.open_subscriber(topic, qos_be, canonical_sensor_adapter(), .reject_lossy_conversion)!
	mut ctx := bctx.background()
	for i := 0; i < 4; i++ {
		publish_and_verify_law_frame(mut ctx, mut pub_c, mut sub_c, frame_id, i)!
	}
	sub_c.destroy()
}

fn check_law_ros_strict_sub(mut node NodeRef, topic &TopicRef, mut pub_l RosPublisher, qos_be dds.Qos, lossy MessageAdapterRef, sf0 &robotics.SensorFrame) ! {
	mut sub_strict := node.open_subscriber(topic, qos_be, lossy, .reject_lossy_conversion)!
	mut ctx := bctx.background()
	mut rc0 := pub_l.publish(mut ctx, sf0)!
	rc0.destroy()
	if mut bad_m, _ := sub_strict.read_next(mut ctx) {
		bad_m.destroy()
		assert false, 'strict subscriber must reject lossy decode'
	} else {
		assert errors.code_of(err) == err_lossy_conversion_denied
		errors.destroy_error(err)
	}
	sub_strict.destroy()
}

fn test_law_rxo_abi_and_lossy_disclosure() ! {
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
	abi := interop.new_abi_version(1, 2, 0, 0x11223344)!

	mut node := &NodeRef{}
	unsafe {
		*node = new_node(NodeConfig{
			name:        'law_node'
			namespace:   '/law'
			distro:      .humble
			domain_id:   0
			abi_version: abi
			max_topics:  4
			max_writers: 4
			max_readers: 4
			clock:       clk
		})!
	}
	defer {
		node.destroy()
		unsafe { free(node) }
	}

	// ABI minor >= consumer minor passes, lower minor or different major/hash fails
	node.check_abi(interop.new_abi_version(1, 1, 0, 0x11223344)!)!
	if _ := node.check_abi(interop.new_abi_version(1, 3, 0, 0x11223344)!) {
		assert false, 'higher consumer minor must fail'
	} else {
		assert errors.code_of(err) == err_abi_incompatible
		errors.destroy_error(err)
	}

	mut sc := &schema.Schema{}
	unsafe {
		*sc = law_make_schema()!
	}
	defer {
		sc.destroy()
		unsafe { free(sc) }
	}
	qos_be := dds.Qos{
		reliability:   .best_effort
		durability:    .volatile
		history:       .keep_last
		history_depth: 4
		deadline_ns:   500_000_000
		max_samples:   8
	}
	qos_rel := dds.Qos{
		reliability:   .reliable
		durability:    .volatile
		history:       .keep_last
		history_depth: 4
		deadline_ns:   500_000_000
		max_samples:   8
	}
	mut topic := &TopicRef{}
	unsafe {
		*topic = node.create_topic(dds.TopicSpec{
			name:              'obs'
			type_name:         'sensor_msgs/msg/PointCloud2'
			qos:               qos_be
			max_payload_bytes: 512
		}, sc)!
	}
	defer {
		topic.destroy()
		unsafe { free(topic) }
	}

	// Canonical lossless round-trip preserves payload and digest across multiple frames
	mut pub_c := &RosPublisher{}
	unsafe {
		*pub_c = node.open_publisher(topic, qos_rel, canonical_sensor_adapter(), .reject_lossy_conversion)!
	}
	defer {
		pub_c.destroy()
		unsafe { free(pub_c) }
	}
	frame_id := spatial.new_frame_id('base_link')!
	check_law_ros_canonical(mut node, topic, mut pub_c, qos_be, frame_id)!

	// Subscriber with .reject_lossy_conversion rejects lossy decode without delivering frame
	lossy := MessageAdapterRef{
		self:           unsafe { nil }
		encode_into_fn: law_lossy_enc
		decode_fn:      law_lossy_dec
	}
	mut pub_l := &RosPublisher{}
	unsafe {
		*pub_l = node.open_publisher(topic, qos_rel, lossy, .allow_disclosed_loss)!
	}
	defer {
		pub_l.destroy()
		unsafe { free(pub_l) }
	}
	t0 := provenance.from_device_clock(7, 50_000_000)!
	mut p0 := [u8(0xaa)]
	defer {
		unsafe { p0.free() }
	}
	mut sf0 := &robotics.SensorFrame{}
	unsafe {
		*sf0 = robotics.new_sensor_frame(robotics.SensorFrameSpec{
			sensor_id:         'lossy-0'
			frame:             frame_id
			source_id:         'dev.cloud'
			observed_at:       t0
			received_at:       t0
			sequence:          99
			quality:           quality.valid()
			unit:              units.unit_meter()
			max_payload_bytes: 512
		}, p0)!
	}
	defer {
		sf0.destroy()
		unsafe { free(sf0) }
	}
	check_law_ros_strict_sub(mut node, topic, mut pub_l, qos_be, lossy, sf0)!
}
