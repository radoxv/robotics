// Module ros implements the V6 `robotics.ros` surface: ROS 2 and micro-ROS
// interoperability adapter (NodeRef, TopicRef, RosPublisher, RosSubscriber,
// MessageAdapterRef) over wire.dds enforcing RxO QoS, codec.interop.AbiVersion
// compatibility, explicit message ownership, and lossy-conversion disclosure.
// Lifetime rule: NodeRef must outlive all TopicRef, RosPublisher, and RosSubscriber handles opened on it.
// Layer 1: imports robotics.
module ros

import base.context as bctx
import base.errors
import codec.interop
import codec.schema
import observe
import robotics
import security
import sync
import wire.dds

// Disjoint stable error codes for module robotics.ros (221500..221599).
pub const err_invalid_config = 221501
pub const err_uninitialized = 221502
pub const err_invalid_input = 221503
pub const err_qos_incompatible = 221504
pub const err_abi_incompatible = 221505
pub const err_lossy_conversion_denied = 221506
pub const err_adapter_failed = 221507
pub const err_closed = 221508
pub const err_limit_exceeded = 221509
pub const err_canceled = 221510
pub const err_deadline_exceeded = 221511
pub const err_not_implemented = 221599

// implements_native_rmw reports whether robotics.ros implements a native C/C++ RMW stack (always false).
pub fn implements_native_rmw() bool {
	return false
}

// silently_drops_conversion_loss reports whether message conversion drops fields silently (always false).
pub fn silently_drops_conversion_loss() bool {
	return false
}

// RosDistro declares the target ROS 2 or micro-ROS distribution profile. Zero value .unset fails closed.
pub enum RosDistro {
	unset
	humble
	iron
	jazzy
	kilted
	micro_ros_humble
	micro_ros_jazzy
}

// LossPolicy governs whether lossy message conversions fail closed or proceed with disclosed ConversionReport.
// Zero value .unset fails closed.
pub enum LossPolicy {
	unset
	reject_lossy_conversion
	allow_disclosed_loss
}

// ConversionReport discloses whether message conversion lost metadata or precision and how many fields were affected.
// Call destroy() idempotently under -gc none.
pub struct ConversionReport {
mut:
	lossy_val   bool
	dropped_cnt int
	summary_val string
	distro_val  RosDistro
	bytes_val   int
	initialized bool
}

// new_conversion_report constructs an owned ConversionReport for MessageAdapterRef callbacks.
pub fn new_conversion_report(lossy bool, dropped_fields_count int, loss_summary string, distro RosDistro, bytes_converted int) !ConversionReport {
	_ = lossy
	_ = dropped_fields_count
	_ = loss_summary
	_ = distro
	_ = bytes_converted
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &ConversionReport) is_valid() bool {
	return r.initialized
}

// is_lossy reports whether conversion dropped or truncated information.
pub fn (r &ConversionReport) is_lossy() bool {
	return r.lossy_val
}

// dropped_fields_count returns the count of dropped/truncated fields.
pub fn (r &ConversionReport) dropped_fields_count() int {
	return r.dropped_cnt
}

// loss_summary returns a borrowed view of r's loss disclosure summary.
pub fn (r &ConversionReport) loss_summary() string {
	return r.summary_val
}

// bytes_converted returns the encoded/decoded wire byte count.
pub fn (r &ConversionReport) bytes_converted() int {
	return r.bytes_val
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut r ConversionReport) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	if r.summary_val != '' {
		unsafe { r.summary_val.free() }
	}
	r = ConversionReport{}
}

// EncodeSensorIntoFn encodes frame into wire buffer dst and returns a ConversionReport disclosing any loss.
pub type EncodeSensorIntoFn = fn (self voidptr, frame &robotics.SensorFrame, distro RosDistro, mut dst []u8) !ConversionReport

// DecodeSensorFn decodes wire payload into an owned AdaptedMessage (single struct avoids V 0.5.3 multi-return fn-type C bug).
pub type DecodeSensorFn = fn (self voidptr, payload []u8, distro RosDistro, max_payload_bytes int) !AdaptedMessage

// MessageAdapterRef is a borrowed bidirectional ROS 2 message conversion vtable.
pub struct MessageAdapterRef {
pub:
	self           voidptr
	encode_into_fn EncodeSensorIntoFn = unsafe { nil }
	decode_fn      DecodeSensorFn     = unsafe { nil }
}

// validate rejects nil encode_into_fn or decode_fn fail-closed.
pub fn (a MessageAdapterRef) validate() ! {
	if a.encode_into_fn == unsafe { nil } || a.decode_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'message adapter callbacks must be non-nil')
	}
}

// canonical_sensor_adapter returns the built-in lossless binary SensorFrame MessageAdapterRef.
pub fn canonical_sensor_adapter() MessageAdapterRef {
	return MessageAdapterRef{}
}

// PublishReceipt pairs a wire.dds sequence number with the ConversionReport from RosPublisher.publish.
// Single owner; call destroy() idempotently under -gc none.
pub struct PublishReceipt {
mut:
	dds_seq_val u64
	report_val  ConversionReport
	initialized bool
}

// is_valid reports whether pr is initialized and not destroyed.
pub fn (pr &PublishReceipt) is_valid() bool {
	return pr.initialized
}

// dds_sequence returns the wire.dds sequence number written by publish.
pub fn (pr &PublishReceipt) dds_sequence() u64 {
	return pr.dds_seq_val
}

// report_ref returns a borrowed pointer to pr's ConversionReport.
pub fn (pr &PublishReceipt) report_ref() &ConversionReport {
	return &pr.report_val
}

// destroy releases pr's ConversionReport idempotently under -gc none.
pub fn (mut pr PublishReceipt) destroy() {
	if !pr.initialized {
		return
	}
	pr.initialized = false
	pr.report_val.destroy()
	pr = PublishReceipt{}
}

// AdaptedMessage pairs an owned decoded robotics.SensorFrame with its ConversionReport and DDS sequence.
// Single owner; call destroy() idempotently under -gc none.
pub struct AdaptedMessage {
mut:
	dds_seq_val u64
	initialized bool
	frame_val   robotics.SensorFrame
	report_val  ConversionReport
}

// new_decoded_message constructs an owned AdaptedMessage for DecodeSensorFn implementations (dds_sequence stamped by RosSubscriber).
pub fn new_decoded_message(frame &robotics.SensorFrame, report &ConversionReport) !AdaptedMessage {
	_ = frame
	_ = report
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &AdaptedMessage) is_valid() bool {
	return m.initialized
}

// dds_sequence returns the wire.dds sequence number of m.
pub fn (m &AdaptedMessage) dds_sequence() u64 {
	return m.dds_seq_val
}

// frame_ref returns a borrowed pointer to m's decoded robotics.SensorFrame.
pub fn (m &AdaptedMessage) frame_ref() &robotics.SensorFrame {
	return &m.frame_val
}

// report_ref returns a borrowed pointer to m's ConversionReport.
pub fn (m &AdaptedMessage) report_ref() &ConversionReport {
	return &m.report_val
}

// destroy releases owned SensorFrame and ConversionReport idempotently under -gc none.
pub fn (mut m AdaptedMessage) destroy() {
	if !m.initialized {
		return
	}
	m.initialized = false
	m.frame_val.destroy()
	m.report_val.destroy()
	m = AdaptedMessage{}
}

// NodeConfig configures a ROS 2 / micro-ROS NodeRef wrapping wire.dds.Participant.
// Zero value fails validate().
pub struct NodeConfig {
pub:
	name        string
	namespace   string
	distro      RosDistro
	domain_id   u32
	abi_version interop.AbiVersion
	max_topics  int
	max_writers int
	max_readers int
	clock       observe.ClockRef
}

// validate enforces node name, canonical /-prefixed namespace, distro, valid nonzero abi_version.major,
// positive limits, and valid ClockRef.
pub fn (c NodeConfig) validate() ! {
	if c.name == '' || !security.is_canonical_path(c.namespace) || c.distro == .unset
		|| c.abi_version.major == 0 || c.max_topics <= 0 || c.max_writers <= 0
		|| c.max_readers <= 0 || !c.clock.is_valid() {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid ros node config')
	}
}

// TopicRef wraps a wire.dds.Topic with ROS 2 type name, QoS, and schema version.
// Call destroy() idempotently under -gc none.
pub struct TopicRef {
mut:
	ros_name_val string
	ros_type_val string
	distro_val   RosDistro
	initialized  bool
	dds_topic    dds.Topic
}

// is_valid reports whether t is initialized and not destroyed.
pub fn (t &TopicRef) is_valid() bool {
	return t.initialized
}

// name returns a borrowed view of t's fully qualified ROS topic name.
pub fn (t &TopicRef) name() string {
	return t.ros_name_val
}

// ros_type returns a borrowed view of t's ROS interface type string.
pub fn (t &TopicRef) ros_type() string {
	return t.ros_type_val
}

// qos returns t's underlying wire.dds.Qos.
pub fn (t &TopicRef) qos() dds.Qos {
	return t.dds_topic.qos
}

// destroy releases the wrapped wire.dds.Topic and strings idempotently under -gc none.
pub fn (mut t TopicRef) destroy() {
	if !t.initialized {
		return
	}
	t.initialized = false
	t.dds_topic.destroy()
	if t.ros_name_val != '' {
		unsafe { t.ros_name_val.free() }
	}
	if t.ros_type_val != '' {
		unsafe { t.ros_type_val.free() }
	}
	t = TopicRef{}
}

// RosPublisher publishes robotics.SensorFrames over a wire.dds.DataWriter using an explicit MessageAdapterRef and LossPolicy.
// Call destroy() idempotently under -gc none.
pub struct RosPublisher {
mut:
	distro_val      RosDistro
	loss_policy_val LossPolicy
	max_bytes_val   int
	adapter_val     MessageAdapterRef
	initialized     bool
	writer          dds.DataWriter
	scratch         []u8
}

// is_valid reports whether p is initialized and not destroyed.
pub fn (p &RosPublisher) is_valid() bool {
	return p.initialized
}

// publish encodes frame via adapter, enforces LossPolicy, writes to DDS, and returns PublishReceipt.
pub fn (mut p RosPublisher) publish(mut ctx bctx.Context, frame &robotics.SensorFrame) !PublishReceipt {
	_ = ctx
	_ = frame
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// close closes the underlying DDS writer.
pub fn (mut p RosPublisher) close() {
	if !p.initialized {
		return
	}
	p.writer.close()
}

// destroy destroys the underlying DDS writer and releases scratch buffer idempotently under -gc none.
// Must be called BEFORE destroying the parent NodeRef.
pub fn (mut p RosPublisher) destroy() {
	if !p.initialized {
		return
	}
	p.initialized = false
	p.writer.destroy()
	unsafe { p.scratch.free() }
	p = RosPublisher{}
}

// RosSubscriber receives wire.dds samples and decodes owned AdaptedMessages under an explicit LossPolicy.
// Call destroy() idempotently under -gc none BEFORE destroying the parent NodeRef.
pub struct RosSubscriber {
mut:
	distro_val      RosDistro
	loss_policy_val LossPolicy
	max_bytes_val   int
	adapter_val     MessageAdapterRef
	initialized     bool
	reader          dds.DataReader
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &RosSubscriber) is_valid() bool {
	return s.initialized
}

// read_next reads and decodes the next sample: returns (msg, true) on data, (zero, false) when empty, or !error on loss violation/failure.
pub fn (mut s RosSubscriber) read_next(mut ctx bctx.Context) !(AdaptedMessage, bool) {
	_ = ctx
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// close closes the underlying DDS reader.
pub fn (mut s RosSubscriber) close() {
	if !s.initialized {
		return
	}
	s.reader.close()
}

// destroy destroys the underlying DDS reader idempotently under -gc none.
// Must be called BEFORE destroying the parent NodeRef.
pub fn (mut s RosSubscriber) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	s.reader.destroy()
	s = RosSubscriber{}
}

struct NodeState {
	cfg NodeConfig
mut:
	mtx         sync.Mutex
	participant dds.Participant
	closed      bool
}

// NodeRef is a mutex-guarded ROS 2 / micro-ROS node handle backed by wire.dds.Participant.
// Must outlive all child TopicRef, RosPublisher, and RosSubscriber handles.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct NodeRef {
mut:
	state &NodeState = unsafe { nil }
}

// new_node creates a validated NodeRef wrapping a wire.dds.Participant.
pub fn new_node(cfg NodeConfig) !NodeRef {
	cfg.validate()!
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether n is initialized and not destroyed.
pub fn (n &NodeRef) is_valid() bool {
	return n.state != unsafe { nil }
}

// check_abi verifies peer_abi compatibility against n's configured codec.interop.AbiVersion.
pub fn (mut n NodeRef) check_abi(peer_abi interop.AbiVersion) ! {
	_ = peer_abi
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// create_topic registers a typed, schema-versioned ROS 2 TopicRef on n's DDS participant.
pub fn (mut n NodeRef) create_topic(spec dds.TopicSpec, topic_schema &schema.Schema) !TopicRef {
	spec.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid dds topic spec')
	}
	_ = topic_schema
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// open_publisher opens a RosPublisher after verifying offered_qos compatibility with topic.
pub fn (mut n NodeRef) open_publisher(topic &TopicRef, offered_qos dds.Qos, adapter MessageAdapterRef, loss_policy LossPolicy) !RosPublisher {
	adapter.validate()!
	_ = topic
	_ = offered_qos
	_ = loss_policy
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// open_subscriber opens a RosSubscriber after verifying requested_qos RxO compatibility with topic.
pub fn (mut n NodeRef) open_subscriber(topic &TopicRef, requested_qos dds.Qos, adapter MessageAdapterRef, loss_policy LossPolicy) !RosSubscriber {
	adapter.validate()!
	_ = topic
	_ = requested_qos
	_ = loss_policy
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// close synchronizes and closes the underlying DDS participant.
pub fn (mut n NodeRef) close() {
	if n.state == unsafe { nil } {
		return
	}
	n.state.mtx.lock()
	n.state.closed = true
	n.state.participant.close()
	n.state.mtx.unlock()
}

fn destroy_node_state(mut st NodeState) {
	st.participant.destroy()
	if st.cfg.name != '' {
		unsafe { st.cfg.name.free() }
	}
	if st.cfg.namespace != '' {
		unsafe { st.cfg.namespace.free() }
	}
	st.mtx.destroy()
}

// destroy destroys the DDS participant, frees owned config strings, mutex, and heap state idempotently under -gc none.
// All child TopicRef, RosPublisher, and RosSubscriber handles must be destroyed first.
pub fn (mut n NodeRef) destroy() {
	if n.state == unsafe { nil } {
		return
	}
	n.state.mtx.lock()
	n.state.mtx.unlock()
	destroy_node_state(mut n.state)
	unsafe { free(n.state) }
	n.state = unsafe { nil }
}
