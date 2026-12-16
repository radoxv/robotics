// Module model implements the V6 `robotics.model` surface: validated robot
// kinematic trees (RobotModel, Link, JointSpec, ModelRef), a bounded
// DTD-rejecting URDF-subset parser for untrusted assets, static frame export
// into robotics.frames.TransformTree, and JointState limit validation.
// Layer 2: imports robotics, robotics.frames.
module model

import base.errors
import codec.schema
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import robotics.frames
import security
import state
import strconv

// Disjoint stable error codes for module robotics.model (220300..220399).
pub const err_invalid_config = 220301
pub const err_uninitialized = 220302
pub const err_invalid_input = 220303
pub const err_parse_failed = 220304
pub const err_digest_mismatch = 220305
pub const err_cycle_detected = 220306
pub const err_duplicate_name = 220307
pub const err_not_found = 220308
pub const err_limit_exceeded = 220309
pub const err_joint_out_of_limits = 220310
pub const err_unit_mismatch = 220311
pub const err_not_implemented = 220399

// issues_joint_commands reports whether robotics.model dispatches actuator commands (always false).
pub fn issues_joint_commands() bool {
	return false
}

// executes_untrusted_model_scripts reports whether model parsing executes embedded macros or scripts (always false).
pub fn executes_untrusted_model_scripts() bool {
	return false
}

// ParseLimits bounds untrusted robot model byte size, link/joint counts, names, and XML nesting depth.
// 0-heap pure value type. Zero value fails validate().
pub struct ParseLimits {
pub:
	max_bytes         int
	max_links         int
	max_joints        int
	max_name_bytes    int
	max_nesting_depth int
}

// validate rejects any non-positive parse limit fail-closed.
pub fn (l ParseLimits) validate() ! {
	if l.max_bytes <= 0 || l.max_links <= 0 || l.max_joints <= 0 || l.max_name_bytes <= 0
		|| l.max_nesting_depth <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'parse limits must be positive')
	}
}

// ModelRefSpec supplies borrowed provenance metadata for constructing a ModelRef.
pub struct ModelRefSpec {
pub:
	model_id          string
	version           string
	source_path       string
	digest            inspect.Digest
	provenance_issuer string
	schema_version    schema.SchemaVersion
}

// validate enforces non-empty metadata, canonical source_path, valid digest, and valid SchemaVersion.
pub fn (s ModelRefSpec) validate() ! {
	if s.model_id == '' || s.version == '' || !security.is_canonical_path(s.source_path)
		|| !s.digest.is_valid() || s.provenance_issuer == '' {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid model ref spec')
	}
	s.schema_version.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid model schema version')
	}
}

struct ModelRefState {
mut:
	id_val     string
	ver_val    string
	path_val   string
	digest_val inspect.Digest
	issuer_val string
	schema_val schema.SchemaVersion
}

// ModelRef is an owned provenance- and digest-bound robot model reference.
// Call destroy() idempotently under -gc none.
pub struct ModelRef {
mut:
	state &ModelRefState = unsafe { nil }
}

// new_model_ref validates spec and clones its owned identifiers.
pub fn new_model_ref(spec ModelRefSpec) !ModelRef {
	spec.validate()!
	return ModelRef{
		state: &ModelRefState{
			id_val:     spec.model_id.clone()
			ver_val:    spec.version.clone()
			path_val:   spec.source_path.clone()
			digest_val: spec.digest
			issuer_val: spec.provenance_issuer.clone()
			schema_val: spec.schema_version
		}
	}
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &ModelRef) is_valid() bool {
	return r.state != unsafe { nil }
}

// model_id returns a borrowed view of r's model identifier.
pub fn (r &ModelRef) model_id() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.id_val
}

// version returns a borrowed view of r's semantic version string.
pub fn (r &ModelRef) version() string {
	if r.state == unsafe { nil } {
		return ''
	}
	return r.state.ver_val
}

// digest returns r's expected SHA-256 Digest.
pub fn (r &ModelRef) digest() inspect.Digest {
	if r.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return r.state.digest_val
}

// verify_bytes checks that raw hashes to r's expected SHA-256 digest.
pub fn (r &ModelRef) verify_bytes(raw []u8) ! {
	if r.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized model ref')
	}
	actual := inspect.sha256_bytes(raw)
	if !actual.equal(r.state.digest_val) {
		return errors.new_literal(err_digest_mismatch, .corrupt, 'model bytes digest mismatch')
	}
}

// clone returns an independent owned copy of r.
pub fn (r &ModelRef) clone() ModelRef {
	if r.state == unsafe { nil } {
		return ModelRef{}
	}
	return ModelRef{
		state: &ModelRefState{
			id_val:     r.state.id_val.clone()
			ver_val:    r.state.ver_val.clone()
			path_val:   r.state.path_val.clone()
			digest_val: r.state.digest_val
			issuer_val: r.state.issuer_val.clone()
			schema_val: r.state.schema_val
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut r ModelRef) destroy() {
	if r.state == unsafe { nil } {
		return
	}
	if r.state.id_val != '' {
		unsafe { r.state.id_val.free() }
	}
	if r.state.ver_val != '' {
		unsafe { r.state.ver_val.free() }
	}
	if r.state.path_val != '' {
		unsafe { r.state.path_val.free() }
	}
	if r.state.issuer_val != '' {
		unsafe { r.state.issuer_val.free() }
	}
	unsafe { free(r.state) }
	r.state = unsafe { nil }
}

// InertiaSpec describes rigid-body mass and principal diagonal inertia moments.
// 0-heap pure value type. Zero value fails validate().
pub struct InertiaSpec {
pub:
	mass_kg f64
	ixx     f64
	iyy     f64
	izz     f64
	com     geometry.Point3
}

// validate checks positive finite mass/moments, physical triangle inequalities, and valid length-unit CoM.
pub fn (in_spec InertiaSpec) validate() ! {
	if !math.is_finite(in_spec.mass_kg) || in_spec.mass_kg <= 0.0 || !math.is_finite(in_spec.ixx)
		|| in_spec.ixx <= 0.0 || !math.is_finite(in_spec.iyy) || in_spec.iyy <= 0.0
		|| !math.is_finite(in_spec.izz) || in_spec.izz <= 0.0 || !in_spec.com.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid inertia spec')
	}
	if in_spec.ixx + in_spec.iyy < in_spec.izz || in_spec.iyy + in_spec.izz < in_spec.ixx
		|| in_spec.izz + in_spec.ixx < in_spec.iyy {
		return errors.new_literal(err_invalid_input, .invalid_input, 'inertia violates triangle inequality')
	}
}

// JointLimitsKind explicitly distinguishes bounded active joints from fixed zero-DOF joints.
// Zero value .unset fails closed so omitted JointLimits{} never validates as valid.
pub enum JointLimitsKind {
	unset
	bounded_active
	fixed_zero
}

// JointLimits specifies finite kinematic position, velocity, and effort limits for a descriptive JointSpec.
// 0-heap pure value type. Zero value fails validate() via kind == .unset.
pub struct JointLimits {
pub:
	kind         JointLimitsKind
	lower        f64
	upper        f64
	max_velocity f64
	max_effort   f64
}

// validate rejects .unset kind, enforces all-zero bounds for .fixed_zero, and finite ordered bounds for .bounded_active.
pub fn (jl JointLimits) validate() ! {
	if jl.kind == .unset {
		return errors.new_literal(err_invalid_input, .invalid_input, 'joint limits kind cannot be .unset')
	}
	if !math.is_finite(jl.lower) || !math.is_finite(jl.upper) || jl.lower > jl.upper
		|| !math.is_finite(jl.max_velocity) || jl.max_velocity < 0.0
		|| !math.is_finite(jl.max_effort) || jl.max_effort < 0.0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid joint limits')
	}
	if jl.kind == .fixed_zero
		&& (jl.lower != 0.0 || jl.upper != 0.0 || jl.max_velocity != 0.0 || jl.max_effort != 0.0) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'fixed_zero joint limits must be all zero')
	}
}

// LinkSpec supplies borrowed link geometry and inertia properties.
pub struct LinkSpec {
pub:
	name             string
	frame            spatial.FrameId
	has_inertia      bool
	inertia          InertiaSpec
	has_collision    bool
	collision_bounds geometry.Bounds3
	visual_asset_uri string
}

// validate checks non-empty link name, valid frame, and optional inertia/collision validity.
pub fn (l LinkSpec) validate() ! {
	if l.name == '' || !l.frame.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid link spec')
	}
	if l.has_inertia {
		l.inertia.validate()!
	}
	if l.has_collision && !l.collision_bounds.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid link collision bounds')
	}
}

struct LinkState {
mut:
	name_val      string
	frame_val     spatial.FrameId
	has_in        bool
	in_val        InertiaSpec
	has_col       bool
	col_bounds    geometry.Bounds3
	asset_uri_val string
}

// Link is an owned rigid body node in a RobotModel.
// Call destroy() idempotently under -gc none.
pub struct Link {
mut:
	state &LinkState = unsafe { nil }
}

// is_valid reports whether l is initialized and not destroyed.
pub fn (l &Link) is_valid() bool {
	return l.state != unsafe { nil }
}

// name returns a borrowed view of l's link name.
pub fn (l &Link) name() string {
	if l.state == unsafe { nil } {
		return ''
	}
	return l.state.name_val
}

// frame returns l's coordinate FrameId.
pub fn (l &Link) frame() spatial.FrameId {
	if l.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return l.state.frame_val
}

// inertia returns l's InertiaSpec, or none if unspecified.
pub fn (l &Link) inertia() ?InertiaSpec {
	if l.state == unsafe { nil } || !l.state.has_in {
		return none
	}
	return l.state.in_val
}

// collision_bounds returns l's collision Bounds3, or none if unspecified.
pub fn (l &Link) collision_bounds() ?geometry.Bounds3 {
	if l.state == unsafe { nil } || !l.state.has_col {
		return none
	}
	return l.state.col_bounds
}

// clone returns an independent owned copy of l.
pub fn (l &Link) clone() Link {
	if l.state == unsafe { nil } {
		return Link{}
	}
	return Link{
		state: &LinkState{
			name_val:      l.state.name_val.clone()
			frame_val:     l.state.frame_val
			has_in:        l.state.has_in
			in_val:        l.state.in_val
			has_col:       l.state.has_col
			col_bounds:    l.state.col_bounds
			asset_uri_val: l.state.asset_uri_val.clone()
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut l Link) destroy() {
	if l.state == unsafe { nil } {
		return
	}
	if l.state.name_val != '' {
		unsafe { l.state.name_val.free() }
	}
	if l.state.asset_uri_val != '' {
		unsafe { l.state.asset_uri_val.free() }
	}
	unsafe { free(l.state) }
	l.state = unsafe { nil }
}

// JointSpecInput supplies borrowed descriptive joint parameters (description only, never an actuation command).
pub struct JointSpecInput {
pub:
	name          string
	kind          robotics.JointKind
	parent_link   string
	child_link    string
	origin        spatial.Transform
	axis_x        f64
	axis_y        f64
	axis_z        f64
	limits        JointLimits
	position_unit units.Unit
	velocity_unit units.Unit
	effort_unit   units.Unit
}

// validate enforces non-empty names, non-self parent/child, valid origin/limits/units, and unit-norm axis for active joints.
pub fn (j JointSpecInput) validate() ! {
	if j.name == '' || j.kind == .unset || j.parent_link == '' || j.child_link == ''
		|| !j.origin.is_valid() || !j.position_unit.is_valid() || !j.velocity_unit.is_valid()
		|| !j.effort_unit.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid joint spec input')
	}
	if j.parent_link == j.child_link {
		return errors.new_literal(err_cycle_detected, .conflict, 'joint cannot connect a link to itself')
	}
	j.limits.validate()!
	if j.kind == .fixed && j.limits.kind != .fixed_zero {
		return errors.new_literal(err_invalid_input, .invalid_input, 'fixed joint requires JointLimitsKind.fixed_zero')
	}
	if j.kind == .prismatic && !j.position_unit.dimension().equals(units.unit_meter().dimension()) {
		return errors.new_literal(err_unit_mismatch, .conflict, 'prismatic joint position_unit must have length dimension')
	}
	if (j.kind == .revolute || j.kind == .continuous)
		&& !j.position_unit.dimension().equals(units.unit_scalar().dimension()) {
		return errors.new_literal(err_unit_mismatch, .conflict, 'rotational joint position_unit must be dimensionless radians')
	}
	if j.kind != .fixed {
		if !math.is_finite(j.axis_x) || !math.is_finite(j.axis_y) || !math.is_finite(j.axis_z) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint axis must be finite')
		}
		norm := math.sqrt(j.axis_x * j.axis_x + j.axis_y * j.axis_y + j.axis_z * j.axis_z)
		if !math.is_finite(norm) || math.abs(norm - 1.0) > 1e-6 {
			return errors.new_literal(err_invalid_input, .invalid_input, 'active joint axis must be unit norm')
		}
	}
}

struct JointSpecState {
mut:
	name_val     string
	kind_val     robotics.JointKind
	parent_val   string
	child_val    string
	origin_val   spatial.Transform
	ax_x         f64
	ax_y         f64
	ax_z         f64
	limits_val   JointLimits
	pos_unit_val units.Unit
	vel_unit_val units.Unit
	eff_unit_val units.Unit
}

// JointSpec is an owned descriptive joint connecting parent_link to child_link.
// Call destroy() idempotently under -gc none.
pub struct JointSpec {
mut:
	state &JointSpecState = unsafe { nil }
}

// validate verifies that j is validly constructed and well-formed.
pub fn (j &JointSpec) validate() ! {
	if j.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized joint spec')
	}
	j.state.limits_val.validate()!
}

// is_valid reports whether j is initialized and not destroyed.
pub fn (j &JointSpec) is_valid() bool {
	return j.state != unsafe { nil }
}

// name returns a borrowed view of j's name.
pub fn (j &JointSpec) name() string {
	if j.state == unsafe { nil } {
		return ''
	}
	return j.state.name_val
}

// kind returns j's JointKind.
pub fn (j &JointSpec) kind() robotics.JointKind {
	if j.state == unsafe { nil } {
		return .unset
	}
	return j.state.kind_val
}

// parent_link returns a borrowed view of j's parent link name.
pub fn (j &JointSpec) parent_link() string {
	if j.state == unsafe { nil } {
		return ''
	}
	return j.state.parent_val
}

// child_link returns a borrowed view of j's child link name.
pub fn (j &JointSpec) child_link() string {
	if j.state == unsafe { nil } {
		return ''
	}
	return j.state.child_val
}

// origin returns j's parent-to-child origin spatial.Transform.
pub fn (j &JointSpec) origin() spatial.Transform {
	if j.state == unsafe { nil } {
		return spatial.Transform{}
	}
	return j.state.origin_val
}

// limits returns j's descriptive JointLimits.
pub fn (j &JointSpec) limits() JointLimits {
	if j.state == unsafe { nil } {
		return JointLimits{}
	}
	return j.state.limits_val
}

// axis returns j's unit rotation/translation axis components (x, y, z).
pub fn (j &JointSpec) axis() (f64, f64, f64) {
	if j.state == unsafe { nil } {
		return 0.0, 0.0, 0.0
	}
	return j.state.ax_x, j.state.ax_y, j.state.ax_z
}

// position_unit returns j's position physical Unit.
pub fn (j &JointSpec) position_unit() units.Unit {
	if j.state == unsafe { nil } {
		return units.Unit{}
	}
	return j.state.pos_unit_val
}

// velocity_unit returns j's velocity physical Unit.
pub fn (j &JointSpec) velocity_unit() units.Unit {
	if j.state == unsafe { nil } {
		return units.Unit{}
	}
	return j.state.vel_unit_val
}

// effort_unit returns j's effort physical Unit.
pub fn (j &JointSpec) effort_unit() units.Unit {
	if j.state == unsafe { nil } {
		return units.Unit{}
	}
	return j.state.eff_unit_val
}

// clone returns an independent owned copy of j.
pub fn (j &JointSpec) clone() JointSpec {
	if j.state == unsafe { nil } {
		return JointSpec{}
	}
	return JointSpec{
		state: &JointSpecState{
			name_val:     j.state.name_val.clone()
			kind_val:     j.state.kind_val
			parent_val:   j.state.parent_val.clone()
			child_val:    j.state.child_val.clone()
			origin_val:   j.state.origin_val
			ax_x:         j.state.ax_x
			ax_y:         j.state.ax_y
			ax_z:         j.state.ax_z
			limits_val:   j.state.limits_val
			pos_unit_val: j.state.pos_unit_val
			vel_unit_val: j.state.vel_unit_val
			eff_unit_val: j.state.eff_unit_val
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut j JointSpec) destroy() {
	if j.state == unsafe { nil } {
		return
	}
	if j.state.name_val != '' {
		unsafe { j.state.name_val.free() }
	}
	if j.state.parent_val != '' {
		unsafe { j.state.parent_val.free() }
	}
	if j.state.child_val != '' {
		unsafe { j.state.child_val.free() }
	}
	unsafe { free(j.state) }
	j.state = unsafe { nil }
}

struct RobotModelState {
mut:
	ref_val  ModelRef
	root_val string
	rev_val  state.Revision
	links    []Link
	joints   []JointSpec
}

// RobotModel is an owned validated kinematic tree (acyclic single-root link/joint graph).
// Single owner; call destroy() idempotently under -gc none.
pub struct RobotModel {
mut:
	state &RobotModelState = unsafe { nil }
}

fn make_link_from_spec(ls LinkSpec) Link {
	return Link{
		state: &LinkState{
			name_val:      ls.name.clone()
			frame_val:     ls.frame
			has_in:        ls.has_inertia
			in_val:        ls.inertia
			has_col:       ls.has_collision
			col_bounds:    ls.collision_bounds
			asset_uri_val: ls.visual_asset_uri.clone()
		}
	}
}

fn make_joint_from_input(js JointSpecInput) JointSpec {
	return JointSpec{
		state: &JointSpecState{
			name_val:     js.name.clone()
			kind_val:     js.kind
			parent_val:   js.parent_link.clone()
			child_val:    js.child_link.clone()
			origin_val:   js.origin
			ax_x:         js.axis_x
			ax_y:         js.axis_y
			ax_z:         js.axis_z
			limits_val:   js.limits
			pos_unit_val: js.position_unit
			vel_unit_val: js.velocity_unit
			eff_unit_val: js.effort_unit
		}
	}
}

fn find_link_spec_index(links []LinkSpec, name string) int {
	for i := 0; i < links.len; i++ {
		if links[i].name == name {
			return i
		}
	}
	return -1
}

fn find_joint_input_index(joints []JointSpecInput, name string) int {
	for i := 0; i < joints.len; i++ {
		if joints[i].name == name {
			return i
		}
	}
	return -1
}

// new_robot_model validates links and joints as a single rooted acyclic kinematic tree.
pub fn new_robot_model(ref &ModelRef, root_link string, links []LinkSpec, joints []JointSpecInput, limits ParseLimits) !RobotModel {
	limits.validate()!
	if ref == unsafe { nil } || !ref.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized model ref')
	}
	if root_link == '' {
		return errors.new_literal(err_invalid_input, .invalid_input, 'root_link cannot be empty')
	}
	if root_link.len > limits.max_name_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'root_link exceeds max_name_bytes')
	}
	if links.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'robot model requires at least one link')
	}
	if links.len > limits.max_links || joints.len > limits.max_joints {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'link or joint count exceeds parse limits')
	}

	for i := 0; i < links.len; i++ {
		links[i].validate()!
		if links[i].name.len > limits.max_name_bytes {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'link name exceeds max_name_bytes')
		}
		for j := 0; j < i; j++ {
			if links[j].name == links[i].name {
				return errors.new_literal(err_duplicate_name, .conflict, 'duplicate link name')
			}
		}
	}

	root_idx := find_link_spec_index(links, root_link)
	if root_idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'root_link not found in links')
	}

	mut in_degree := []int{len: links.len, cap: links.len, init: 0}
	defer {
		unsafe { in_degree.free() }
	}

	for i := 0; i < joints.len; i++ {
		joints[i].validate()!
		if joints[i].name.len > limits.max_name_bytes
			|| joints[i].parent_link.len > limits.max_name_bytes
			|| joints[i].child_link.len > limits.max_name_bytes {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'joint name exceeds max_name_bytes')
		}
		for j := 0; j < i; j++ {
			if joints[j].name == joints[i].name {
				return errors.new_literal(err_duplicate_name, .conflict, 'duplicate joint name')
			}
		}
		p_idx := find_link_spec_index(links, joints[i].parent_link)
		if p_idx < 0 {
			return errors.new_literal(err_not_found, .not_found, 'joint parent_link not found in links')
		}
		c_idx := find_link_spec_index(links, joints[i].child_link)
		if c_idx < 0 {
			return errors.new_literal(err_not_found, .not_found, 'joint child_link not found in links')
		}
		if !joints[i].origin.parent_frame().equals(links[p_idx].frame)
			|| !joints[i].origin.child_frame().equals(links[c_idx].frame) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint origin transform frames must match parent and child link frames')
		}
		in_degree[c_idx]++
	}

	if joints.len != links.len - 1 || in_degree[root_idx] != 0 {
		return errors.new_literal(err_cycle_detected, .conflict, 'kinematic graph must be a single rooted tree')
	}
	for i := 0; i < links.len; i++ {
		if i != root_idx && in_degree[i] != 1 {
			return errors.new_literal(err_cycle_detected, .conflict, 'link has invalid in-degree in kinematic tree')
		}
	}

	// BFS from root_idx to verify all links are reachable (catches disconnected cycles).
	mut visited := []bool{len: links.len, cap: links.len, init: false}
	mut queue := []int{cap: links.len}
	unsafe { queue.flags.set(.noslices) }
	defer {
		unsafe {
			visited.free()
			queue.free()
		}
	}
	visited[root_idx] = true
	queue << root_idx
	mut q_head := 0
	for q_head < queue.len {
		cur := queue[q_head]
		q_head++
		cur_name := links[cur].name
		for j := 0; j < joints.len; j++ {
			if joints[j].parent_link == cur_name {
				c_idx := find_link_spec_index(links, joints[j].child_link)
				if c_idx >= 0 && !visited[c_idx] {
					visited[c_idx] = true
					queue << c_idx
				}
			}
		}
	}
	if queue.len != links.len {
		return errors.new_literal(err_cycle_detected, .conflict, 'disconnected cycle or unreachable link in kinematic graph')
	}

	mut owned_links := []Link{cap: links.len}
	unsafe { owned_links.flags.set(.noslices) }
	mut owned_joints := []JointSpec{cap: joints.len}
	unsafe { owned_joints.flags.set(.noslices) }
	mut ok := false
	defer {
		if !ok {
			for i := 0; i < owned_links.len; i++ {
				owned_links[i].destroy()
			}
			for i := 0; i < owned_joints.len; i++ {
				owned_joints[i].destroy()
			}
			unsafe {
				owned_links.free()
				owned_joints.free()
			}
		}
	}

	for i := 0; i < links.len; i++ {
		owned_links << make_link_from_spec(links[i])
	}

	for i := 0; i < joints.len; i++ {
		owned_joints << make_joint_from_input(joints[i])
	}

	ok = true
	return RobotModel{
		state: &RobotModelState{
			ref_val:  ref.clone()
			root_val: root_link.clone()
			rev_val:  state.new_revision(1)
			links:    owned_links
			joints:   owned_joints
		}
	}
}

fn ascii_lower(b u8) u8 {
	if b >= `A` && b <= `Z` {
		return b + 32
	}
	return b
}

fn matches_ci_at(raw []u8, pos int, pat string) bool {
	if pos + pat.len > raw.len {
		return false
	}
	for i := 0; i < pat.len; i++ {
		if ascii_lower(raw[pos + i]) != ascii_lower(pat[i]) {
			return false
		}
	}
	return true
}

fn contains_forbidden_dtd(raw []u8) bool {
	for i := 0; i < raw.len; i++ {
		if raw[i] == `<` && i + 1 < raw.len && raw[i + 1] == `!` {
			if matches_ci_at(raw, i, '<!doctype') || matches_ci_at(raw, i, '<!entity') {
				return true
			}
		}
	}
	return false
}

fn is_xml_space(b u8) bool {
	return b == ` ` || b == `\t` || b == `\r` || b == `\n`
}

fn is_xml_name_char(b u8) bool {
	return (b >= `a` && b <= `z`) || (b >= `A` && b <= `Z`) || (b >= `0` && b <= `9`)
		|| b == `_` || b == `-` || b == `:` || b == `.`
}

struct XmlAttr {
mut:
	name string
	val  string
}

fn free_xml_attrs(mut attrs []XmlAttr) {
	for i := 0; i < attrs.len; i++ {
		if attrs[i].name != '' {
			unsafe { attrs[i].name.free() }
		}
		if attrs[i].val != '' {
			unsafe { attrs[i].val.free() }
		}
	}
	unsafe { attrs.free() }
}

fn find_attr(attrs []XmlAttr, key string) ?string {
	for i := 0; i < attrs.len; i++ {
		if attrs[i].name == key {
			return attrs[i].val
		}
	}
	return none
}

fn bytes_to_cloned_string(raw []u8, start int, end int) string {
	n := end - start
	if n <= 0 {
		return ''
	}
	mut buf := unsafe { malloc(n + 1) }
	for i := 0; i < n; i++ {
		unsafe {
			buf[i] = raw[start + i]
		}
	}
	unsafe {
		buf[n] = 0
		return tos(buf, n)
	}
}

fn parse_finite_f64_str(s string) !f64 {
	mut start := 0
	mut end := s.len
	for start < end && is_xml_space(s[start]) {
		start++
	}
	for end > start && is_xml_space(s[end - 1]) {
		end--
	}
	if start >= end {
		return errors.new_literal(err_parse_failed, .corrupt, 'empty float in URDF')
	}
	if start == 0 && end == s.len {
		v := strconv.atof64(s) or {
			errors.destroy_error(err)
			return errors.new_literal(err_parse_failed, .corrupt, 'invalid float in URDF')
		}
		if !math.is_finite(v) {
			return errors.new_literal(err_parse_failed, .corrupt, 'non-finite float in URDF')
		}
		return v
	}
	sub := s[start..end]
	defer {
		unsafe { sub.free() }
	}
	v := strconv.atof64(sub) or {
		errors.destroy_error(err)
		return errors.new_literal(err_parse_failed, .corrupt, 'invalid float in URDF')
	}
	if !math.is_finite(v) {
		return errors.new_literal(err_parse_failed, .corrupt, 'non-finite float in URDF')
	}
	return v
}

fn parse_vec3_str(s string) !(f64, f64, f64) {
	mut vals := [3]f64{}
	mut count := 0
	mut i := 0
	for i < s.len {
		for i < s.len && is_xml_space(s[i]) {
			i++
		}
		if i >= s.len {
			break
		}
		start := i
		for i < s.len && !is_xml_space(s[i]) {
			i++
		}
		if count >= 3 {
			return errors.new_literal(err_parse_failed, .corrupt, 'expected 3 components in vec3')
		}
		tok := s[start..i]
		v := parse_finite_f64_str(tok) or {
			unsafe { tok.free() }
			return err
		}
		unsafe { tok.free() }
		vals[count] = v
		count++
	}
	if count != 3 {
		return errors.new_literal(err_parse_failed, .corrupt, 'expected 3 components in vec3')
	}
	return vals[0], vals[1], vals[2]
}

struct UrdfJointBuilder {
mut:
	active       bool
	name         string
	kind         robotics.JointKind
	parent_link  string
	child_link   string
	has_parent   bool
	has_child    bool
	origin_xyz   [3]f64
	origin_rpy   [3]f64
	axis_xyz     [3]f64
	has_limit    bool
	has_lower    bool
	has_upper    bool
	has_velocity bool
	has_effort   bool
	lower        f64
	upper        f64
	max_velocity f64
	max_effort   f64
}

fn (mut jb UrdfJointBuilder) reset() {
	if jb.name != '' {
		unsafe { jb.name.free() }
	}
	if jb.parent_link != '' {
		unsafe { jb.parent_link.free() }
	}
	if jb.child_link != '' {
		unsafe { jb.child_link.free() }
	}
	jb = UrdfJointBuilder{}
}

struct UrdfLinkBuilder {
mut:
	active      bool
	name        string
	has_inertia bool
	mass_kg     f64
	ixx         f64
	iyy         f64
	izz         f64
	com_xyz     [3]f64
	in_inertial bool
}

fn (mut lb UrdfLinkBuilder) reset() {
	if lb.name != '' {
		unsafe { lb.name.free() }
	}
	lb = UrdfLinkBuilder{}
}

struct UrdfParseState {
mut:
	tag_stack   []string
	link_specs  []LinkSpec
	joint_specs []JointSpecInput
	cur_link    UrdfLinkBuilder
	cur_joint   UrdfJointBuilder
	saw_robot   bool
}

fn (mut ps UrdfParseState) destroy() {
	ps.cur_link.reset()
	ps.cur_joint.reset()
	unsafe { ps.tag_stack.free() }
	for i := 0; i < ps.link_specs.len; i++ {
		if ps.link_specs[i].name != '' {
			unsafe { ps.link_specs[i].name.free() }
		}
		if ps.link_specs[i].visual_asset_uri != '' {
			unsafe { ps.link_specs[i].visual_asset_uri.free() }
		}
	}
	unsafe { ps.link_specs.free() }
	for i := 0; i < ps.joint_specs.len; i++ {
		if ps.joint_specs[i].name != '' {
			unsafe { ps.joint_specs[i].name.free() }
		}
		if ps.joint_specs[i].parent_link != '' {
			unsafe { ps.joint_specs[i].parent_link.free() }
		}
		if ps.joint_specs[i].child_link != '' {
			unsafe { ps.joint_specs[i].child_link.free() }
		}
	}
	unsafe { ps.joint_specs.free() }
}

fn parse_urdf_open_tag_attrs(raw []u8, start_pos int) !([]XmlAttr, bool, int) {
	mut pos := start_pos
	mut attrs := []XmlAttr{cap: 8}
	unsafe { attrs.flags.set(.noslices) }
	mut self_closing := false
	for {
		for pos < raw.len && is_xml_space(raw[pos]) {
			pos++
		}
		if pos >= raw.len {
			free_xml_attrs(mut attrs)
			return errors.new_literal(err_parse_failed, .corrupt, 'unclosed XML tag')
		}
		if raw[pos] == `/` {
			if pos + 1 >= raw.len || raw[pos + 1] != `>` {
				free_xml_attrs(mut attrs)
				return errors.new_literal(err_parse_failed, .corrupt, 'malformed self-closing XML tag')
			}
			pos += 2
			self_closing = true
			break
		}
		if raw[pos] == `>` {
			pos++
			break
		}
		a_start := pos
		for pos < raw.len && is_xml_name_char(raw[pos]) {
			pos++
		}
		if pos == a_start {
			free_xml_attrs(mut attrs)
			return errors.new_literal(err_parse_failed, .corrupt, 'malformed XML attribute name')
		}
		a_name := bytes_to_cloned_string(raw, a_start, pos)
		for pos < raw.len && is_xml_space(raw[pos]) {
			pos++
		}
		if pos >= raw.len || raw[pos] != `=` {
			unsafe { a_name.free() }
			free_xml_attrs(mut attrs)
			return errors.new_literal(err_parse_failed, .corrupt, 'expected = after XML attribute name')
		}
		pos++
		for pos < raw.len && is_xml_space(raw[pos]) {
			pos++
		}
		if pos >= raw.len || (raw[pos] != `"` && raw[pos] != `'`) {
			unsafe { a_name.free() }
			free_xml_attrs(mut attrs)
			return errors.new_literal(err_parse_failed, .corrupt, 'expected quoted XML attribute value')
		}
		quote := raw[pos]
		pos++
		v_start := pos
		for pos < raw.len && raw[pos] != quote {
			pos++
		}
		if pos >= raw.len {
			unsafe { a_name.free() }
			free_xml_attrs(mut attrs)
			return errors.new_literal(err_parse_failed, .corrupt, 'unterminated XML attribute value')
		}
		a_val := bytes_to_cloned_string(raw, v_start, pos)
		pos++
		if attrs.len >= attrs.cap {
			mut next_attrs := []XmlAttr{cap: attrs.cap * 2}
			unsafe { next_attrs.flags.set(.noslices) }
			for k := 0; k < attrs.len; k++ {
				next_attrs << attrs[k]
			}
			unsafe {
				attrs.free()
				attrs = next_attrs
			}
		}
		attrs << XmlAttr{
			name: a_name
			val:  a_val
		}
	}
	return attrs, self_closing, pos
}

fn handle_urdf_open_tag(mut ps UrdfParseState, tag_name string, attrs []XmlAttr, self_closing bool, limits ParseLimits) ! {
	if tag_name == 'robot' {
		if ps.tag_stack.len != 0 || ps.saw_robot {
			return errors.new_literal(err_parse_failed, .corrupt, 'robot must be the unique root XML element')
		}
		ps.saw_robot = true
	} else if !ps.saw_robot || ps.tag_stack.len == 0 {
		return errors.new_literal(err_parse_failed, .corrupt, 'expected <robot> root element')
	} else if tag_name == 'link' {
		if ps.cur_link.active || ps.cur_joint.active {
			return errors.new_literal(err_parse_failed, .corrupt, 'nested link or joint not allowed')
		}
		if ps.tag_stack.len == 1 {
			lname := find_attr(attrs, 'name') or {
				return errors.new_literal(err_parse_failed, .corrupt, 'link missing name attribute')
			}
			if self_closing {
				if ps.link_specs.len >= limits.max_links {
					return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'links exceed max_links')
				}
				frame := robotics.new_frame_id(lname) or {
					errors.destroy_error(err)
					return errors.new_literal(err_invalid_input, .invalid_input, 'invalid link frame id')
				}
				ps.link_specs << LinkSpec{
					name:  lname.clone()
					frame: frame
				}
			} else {
				ps.cur_link = UrdfLinkBuilder{
					active: true
					name:   lname.clone()
				}
			}
		}
	} else if tag_name == 'inertial' && ps.cur_link.active {
		ps.cur_link.has_inertia = true
		if !self_closing {
			ps.cur_link.in_inertial = true
		}
	} else if tag_name == 'mass' && ps.cur_link.active && ps.cur_link.in_inertial {
		m_str := find_attr(attrs, 'value') or {
			return errors.new_literal(err_parse_failed, .corrupt, 'mass missing value attribute')
		}
		ps.cur_link.mass_kg = parse_finite_f64_str(m_str)!
	} else if tag_name == 'inertia' && ps.cur_link.active && ps.cur_link.in_inertial {
		ixx_s := find_attr(attrs, 'ixx') or {
			return errors.new_literal(err_parse_failed, .corrupt, 'inertia missing ixx')
		}
		iyy_s := find_attr(attrs, 'iyy') or {
			return errors.new_literal(err_parse_failed, .corrupt, 'inertia missing iyy')
		}
		izz_s := find_attr(attrs, 'izz') or {
			return errors.new_literal(err_parse_failed, .corrupt, 'inertia missing izz')
		}
		ps.cur_link.ixx = parse_finite_f64_str(ixx_s)!
		ps.cur_link.iyy = parse_finite_f64_str(iyy_s)!
		ps.cur_link.izz = parse_finite_f64_str(izz_s)!
	} else if tag_name == 'origin' && ps.cur_link.active && ps.cur_link.in_inertial {
		if xyz_s := find_attr(attrs, 'xyz') {
			x, y, z := parse_vec3_str(xyz_s)!
			ps.cur_link.com_xyz = [x, y, z]!
		}
	} else if tag_name == 'joint' {
		if ps.cur_link.active || ps.cur_joint.active {
			return errors.new_literal(err_parse_failed, .corrupt, 'nested joint not allowed')
		}
		if ps.tag_stack.len == 1 {
			if self_closing {
				return errors.new_literal(err_parse_failed, .corrupt, 'joint cannot be self-closing')
			}
			jname := find_attr(attrs, 'name') or {
				return errors.new_literal(err_parse_failed, .corrupt, 'joint missing name attribute')
			}
			jtype := find_attr(attrs, 'type') or {
				return errors.new_literal(err_parse_failed, .corrupt, 'joint missing type attribute')
			}
			kind := match jtype {
				'fixed' { robotics.JointKind.fixed }
				'revolute' { robotics.JointKind.revolute }
				'continuous' { robotics.JointKind.continuous }
				'prismatic' { robotics.JointKind.prismatic }
				else {
					return errors.new_literal(err_parse_failed, .corrupt, 'unsupported joint type')
				}
			}
			ps.cur_joint = UrdfJointBuilder{
				active:   true
				name:     jname.clone()
				kind:     kind
				axis_xyz: [1.0, 0.0, 0.0]!
			}
		}
	} else if tag_name == 'parent' && ps.cur_joint.active {
		plink := find_attr(attrs, 'link') or {
			return errors.new_literal(err_parse_failed, .corrupt, 'parent missing link attribute')
		}
		if ps.cur_joint.parent_link != '' {
			unsafe { ps.cur_joint.parent_link.free() }
		}
		ps.cur_joint.parent_link = plink.clone()
		ps.cur_joint.has_parent = true
	} else if tag_name == 'child' && ps.cur_joint.active {
		clink := find_attr(attrs, 'link') or {
			return errors.new_literal(err_parse_failed, .corrupt, 'child missing link attribute')
		}
		if ps.cur_joint.child_link != '' {
			unsafe { ps.cur_joint.child_link.free() }
		}
		ps.cur_joint.child_link = clink.clone()
		ps.cur_joint.has_child = true
	} else if tag_name == 'origin' && ps.cur_joint.active {
		if xyz_s := find_attr(attrs, 'xyz') {
			x, y, z := parse_vec3_str(xyz_s)!
			ps.cur_joint.origin_xyz = [x, y, z]!
		}
		if rpy_s := find_attr(attrs, 'rpy') {
			r, p, y := parse_vec3_str(rpy_s)!
			ps.cur_joint.origin_rpy = [r, p, y]!
		}
	} else if tag_name == 'axis' && ps.cur_joint.active {
		xyz_s := find_attr(attrs, 'xyz') or {
			return errors.new_literal(err_parse_failed, .corrupt, 'axis missing xyz attribute')
		}
		x, y, z := parse_vec3_str(xyz_s)!
		ps.cur_joint.axis_xyz = [x, y, z]!
	} else if tag_name == 'limit' && ps.cur_joint.active {
		ps.cur_joint.has_limit = true
		if l_s := find_attr(attrs, 'lower') {
			ps.cur_joint.lower = parse_finite_f64_str(l_s)!
			ps.cur_joint.has_lower = true
		}
		if u_s := find_attr(attrs, 'upper') {
			ps.cur_joint.upper = parse_finite_f64_str(u_s)!
			ps.cur_joint.has_upper = true
		}
		if v_s := find_attr(attrs, 'velocity') {
			ps.cur_joint.max_velocity = parse_finite_f64_str(v_s)!
			ps.cur_joint.has_velocity = true
		}
		if e_s := find_attr(attrs, 'effort') {
			ps.cur_joint.max_effort = parse_finite_f64_str(e_s)!
			ps.cur_joint.has_effort = true
		}
	}

	if !self_closing {
		ps.tag_stack << tag_name.clone()
	}
}

fn handle_urdf_close_tag(mut ps UrdfParseState, close_name string, limits ParseLimits) ! {
	if ps.tag_stack.len == 0 || ps.tag_stack[ps.tag_stack.len - 1] != close_name {
		return errors.new_literal(err_parse_failed, .corrupt, 'mismatched closing XML tag')
	}
	mut popped := ps.tag_stack[ps.tag_stack.len - 1]
	ps.tag_stack.delete(ps.tag_stack.len - 1)
	unsafe { popped.free() }

	if close_name == 'inertial' && ps.cur_link.active {
		ps.cur_link.in_inertial = false
	} else if close_name == 'link' && ps.cur_link.active {
		if ps.link_specs.len >= limits.max_links {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'links exceed max_links')
		}
		frame := robotics.new_frame_id(ps.cur_link.name) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid link frame id')
		}
		com := geometry.new_point3(ps.cur_link.com_xyz[0], ps.cur_link.com_xyz[1],
			ps.cur_link.com_xyz[2], units.unit_meter())!
		ps.link_specs << LinkSpec{
			name:        ps.cur_link.name.clone()
			frame:       frame
			has_inertia: ps.cur_link.has_inertia
			inertia:     InertiaSpec{
				mass_kg: ps.cur_link.mass_kg
				ixx:     ps.cur_link.ixx
				iyy:     ps.cur_link.iyy
				izz:     ps.cur_link.izz
				com:     com
			}
		}
		ps.cur_link.reset()
	} else if close_name == 'joint' && ps.cur_joint.active {
		if ps.joint_specs.len >= limits.max_joints {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'joints exceed max_joints')
		}
		if !ps.cur_joint.has_parent || !ps.cur_joint.has_child {
			return errors.new_literal(err_parse_failed, .corrupt, 'joint missing parent or child')
		}
		p_frame := robotics.new_frame_id(ps.cur_joint.parent_link) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid parent frame id')
		}
		c_frame := robotics.new_frame_id(ps.cur_joint.child_link) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_input, .invalid_input, 'invalid child frame id')
		}
		pos_pt := geometry.new_point3(ps.cur_joint.origin_xyz[0], ps.cur_joint.origin_xyz[1],
			ps.cur_joint.origin_xyz[2], units.unit_meter())!
		rot_q := spatial.quaternion_from_euler(ps.cur_joint.origin_rpy[0], ps.cur_joint.origin_rpy[1],
			ps.cur_joint.origin_rpy[2], .zyx_intrinsic)!
		orig_tr := spatial.new_transform(p_frame, c_frame, pos_pt, rot_q)!
		pos_u := if ps.cur_joint.kind == .prismatic {
			units.unit_meter()
		} else {
			units.unit_scalar()
		}
		if (ps.cur_joint.kind == .revolute || ps.cur_joint.kind == .prismatic)
			&& (!ps.cur_joint.has_limit || !ps.cur_joint.has_lower || !ps.cur_joint.has_upper
				|| !ps.cur_joint.has_velocity || !ps.cur_joint.has_effort) {
			return errors.new_literal(err_parse_failed, .corrupt, 'revolute or prismatic joint missing required limit attributes')
		}
		j_lim := if ps.cur_joint.kind == .fixed {
			JointLimits{
				kind: .fixed_zero
			}
		} else if ps.cur_joint.kind == .continuous {
			JointLimits{
				kind:         .bounded_active
				lower:        if ps.cur_joint.has_lower { ps.cur_joint.lower } else { 0.0 }
				upper:        if ps.cur_joint.has_upper { ps.cur_joint.upper } else { 0.0 }
				max_velocity: if ps.cur_joint.has_velocity {
					ps.cur_joint.max_velocity
				} else {
					100.0
				}
				max_effort:   if ps.cur_joint.has_effort { ps.cur_joint.max_effort } else { 100.0 }
			}
		} else {
			JointLimits{
				kind:         .bounded_active
				lower:        ps.cur_joint.lower
				upper:        ps.cur_joint.upper
				max_velocity: ps.cur_joint.max_velocity
				max_effort:   ps.cur_joint.max_effort
			}
		}
		ps.joint_specs << JointSpecInput{
			name:          ps.cur_joint.name.clone()
			kind:          ps.cur_joint.kind
			parent_link:   ps.cur_joint.parent_link.clone()
			child_link:    ps.cur_joint.child_link.clone()
			origin:        orig_tr
			axis_x:        ps.cur_joint.axis_xyz[0]
			axis_y:        ps.cur_joint.axis_xyz[1]
			axis_z:        ps.cur_joint.axis_xyz[2]
			limits:        j_lim
			position_unit: pos_u
			velocity_unit: units.unit_scalar()
			effort_unit:   units.unit_scalar()
		}
		ps.cur_joint.reset()
	}
}

fn parse_urdf_tokens(raw []u8, limits ParseLimits, mut ps UrdfParseState) ! {
	mut pos := 0
	for pos < raw.len {
		for pos < raw.len && is_xml_space(raw[pos]) {
			pos++
		}
		if pos >= raw.len {
			break
		}
		if raw[pos] != `<` {
			return errors.new_literal(err_parse_failed, .corrupt, 'unexpected character outside XML tag')
		}
		if raw.len - pos >= 4 && raw[pos + 1] == `!` && raw[pos + 2] == `-` && raw[pos + 3] == `-` {
			pos += 4
			mut closed := false
			for raw.len - pos > 2 {
				if raw[pos] == `-` && raw[pos + 1] == `-` && raw[pos + 2] == `>` {
					pos += 3
					closed = true
					break
				}
				pos++
			}
			if !closed {
				return errors.new_literal(err_parse_failed, .corrupt, 'unclosed XML comment')
			}
			continue
		}
		if raw.len - pos >= 2 && raw[pos + 1] == `?` {
			pos += 2
			mut closed := false
			for raw.len - pos > 1 {
				if raw[pos] == `?` && raw[pos + 1] == `>` {
					pos += 2
					closed = true
					break
				}
				pos++
			}
			if !closed {
				return errors.new_literal(err_parse_failed, .corrupt, 'unclosed XML processing instruction')
			}
			continue
		}
		if raw.len - pos >= 2 && raw[pos + 1] == `!` {
			return errors.new_literal(err_parse_failed, .corrupt, 'forbidden XML declaration')
		}
		if raw.len - pos >= 2 && raw[pos + 1] == `/` {
			pos += 2
			for pos < raw.len && is_xml_space(raw[pos]) {
				pos++
			}
			name_start := pos
			for pos < raw.len && is_xml_name_char(raw[pos]) {
				pos++
			}
			if pos == name_start {
				return errors.new_literal(err_parse_failed, .corrupt, 'empty closing tag name')
			}
			close_name := bytes_to_cloned_string(raw, name_start, pos)
			for pos < raw.len && is_xml_space(raw[pos]) {
				pos++
			}
			if pos >= raw.len || raw[pos] != `>` {
				unsafe { close_name.free() }
				return errors.new_literal(err_parse_failed, .corrupt, 'malformed closing tag')
			}
			pos++
			handle_urdf_close_tag(mut ps, close_name, limits) or {
				unsafe { close_name.free() }
				return err
			}
			unsafe { close_name.free() }
			continue
		}

		pos++
		if ps.tag_stack.len >= limits.max_nesting_depth {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'XML nesting depth exceeds max_nesting_depth')
		}
		name_start := pos
		for pos < raw.len && is_xml_name_char(raw[pos]) {
			pos++
		}
		if pos == name_start {
			return errors.new_literal(err_parse_failed, .corrupt, 'empty XML tag name')
		}
		tag_name := bytes_to_cloned_string(raw, name_start, pos)
		mut attrs, self_closing, next_pos := parse_urdf_open_tag_attrs(raw, pos) or {
			unsafe { tag_name.free() }
			return err
		}
		pos = next_pos
		handle_urdf_open_tag(mut ps, tag_name, attrs, self_closing, limits) or {
			unsafe { tag_name.free() }
			free_xml_attrs(mut attrs)
			return err
		}
		unsafe { tag_name.free() }
		free_xml_attrs(mut attrs)
	}
}

fn parse_urdf_subset_with_state(raw []u8, ref &ModelRef, limits ParseLimits, mut ps UrdfParseState) !RobotModel {
	parse_urdf_tokens(raw, limits, mut ps)!

	if !ps.saw_robot || ps.tag_stack.len != 0 {
		return errors.new_literal(err_parse_failed, .corrupt, 'incomplete or unclosed URDF XML')
	}
	if ps.link_specs.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'URDF has no links')
	}

	mut in_deg := []int{len: ps.link_specs.len, cap: ps.link_specs.len, init: 0}
	for i := 0; i < ps.joint_specs.len; i++ {
		c_idx := find_link_spec_index(ps.link_specs, ps.joint_specs[i].child_link)
		if c_idx >= 0 {
			in_deg[c_idx]++
		}
	}
	mut root_idx := -1
	for i := 0; i < ps.link_specs.len; i++ {
		if in_deg[i] == 0 {
			if root_idx >= 0 {
				unsafe { in_deg.free() }
				return errors.new_literal(err_cycle_detected, .conflict, 'multiple root links in URDF')
			}
			root_idx = i
		}
	}
	unsafe { in_deg.free() }
	if root_idx < 0 {
		return errors.new_literal(err_cycle_detected, .conflict, 'no root link in URDF (cycle)')
	}

	return new_robot_model(ref, ps.link_specs[root_idx].name, ps.link_specs, ps.joint_specs,
		limits)
}

// parse_urdf_subset parses an untrusted bounded URDF-subset payload, rejecting DTD/ENTITY, excess depth, and digest mismatch.
pub fn parse_urdf_subset(raw []u8, ref &ModelRef, limits ParseLimits) !RobotModel {
	limits.validate()!
	if ref == unsafe { nil } || !ref.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized model ref')
	}
	if raw.len == 0 {
		return errors.new_literal(err_parse_failed, .corrupt, 'empty URDF payload')
	}
	if raw.len > limits.max_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'URDF payload exceeds max_bytes')
	}
	ref.verify_bytes(raw)!
	if contains_forbidden_dtd(raw) {
		return errors.new_literal(err_parse_failed, .corrupt, 'forbidden DTD or ENTITY declaration in URDF')
	}

	mut tag_stack := []string{cap: limits.max_nesting_depth}
	unsafe { tag_stack.flags.set(.noslices) }
	mut link_specs := []LinkSpec{cap: limits.max_links}
	unsafe { link_specs.flags.set(.noslices) }
	mut joint_specs := []JointSpecInput{cap: limits.max_joints}
	unsafe { joint_specs.flags.set(.noslices) }
	mut ps := &UrdfParseState{
		tag_stack:   tag_stack
		link_specs:  link_specs
		joint_specs: joint_specs
	}
	m := parse_urdf_subset_with_state(raw, ref, limits, mut ps) or {
		ps.destroy()
		unsafe { free(ps) }
		return err
	}
	ps.destroy()
	unsafe { free(ps) }
	return m
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &RobotModel) is_valid() bool {
	return m.state != unsafe { nil }
}

// root_link returns a borrowed view of m's root link name.
pub fn (m &RobotModel) root_link() string {
	if m.state == unsafe { nil } {
		return ''
	}
	return m.state.root_val
}

// revision returns m's state.Revision.
pub fn (m &RobotModel) revision() state.Revision {
	if m.state == unsafe { nil } {
		return state.Revision{}
	}
	return m.state.rev_val
}

// link_count returns the number of links in m.
pub fn (m &RobotModel) link_count() int {
	if m.state == unsafe { nil } {
		return 0
	}
	return m.state.links.len
}

// joint_count returns the number of joints in m.
pub fn (m &RobotModel) joint_count() int {
	if m.state == unsafe { nil } {
		return 0
	}
	return m.state.joints.len
}

// find_link returns an owned clone of the Link named name, or none if absent.
pub fn (m &RobotModel) find_link(name string) ?Link {
	if m.state == unsafe { nil } || name == '' {
		return none
	}
	for i := 0; i < m.state.links.len; i++ {
		if m.state.links[i].name() == name {
			return m.state.links[i].clone()
		}
	}
	return none
}

// find_joint returns an owned clone of the JointSpec named name, or none if absent.
pub fn (m &RobotModel) find_joint(name string) ?JointSpec {
	if m.state == unsafe { nil } || name == '' {
		return none
	}
	for i := 0; i < m.state.joints.len; i++ {
		if m.state.joints[i].name() == name {
			return m.state.joints[i].clone()
		}
	}
	return none
}

// link_at returns an owned clone of the Link at index.
pub fn (m &RobotModel) link_at(index int) !Link {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized robot model')
	}
	if index < 0 || index >= m.state.links.len {
		return errors.new_literal(err_not_found, .not_found, 'link index out of bounds')
	}
	return m.state.links[index].clone()
}

// joint_at returns an owned clone of the JointSpec at index.
pub fn (m &RobotModel) joint_at(index int) !JointSpec {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized robot model')
	}
	if index < 0 || index >= m.state.joints.len {
		return errors.new_literal(err_not_found, .not_found, 'joint index out of bounds')
	}
	return m.state.joints[index].clone()
}

// ref_clone returns an owned clone of m's ModelRef.
pub fn (m &RobotModel) ref_clone() ModelRef {
	if m.state == unsafe { nil } {
		return ModelRef{}
	}
	return m.state.ref_val.clone()
}

// populate_static_frames registers fixed joint origin transforms into tree at timestamp at, returning count registered.
pub fn (m &RobotModel) populate_static_frames(mut tree frames.TransformTree, at provenance.SampleTime) !int {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized robot model')
	}
	if !tree.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized transform tree')
	}
	if !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid sample time')
	}
	mut count := 0
	for i := 0; i < m.state.joints.len; i++ {
		if m.state.joints[i].kind() == .fixed {
			orig := m.state.joints[i].origin()
			tree.register_static(orig.parent_frame(), orig.child_frame(), orig, at, quality.valid())!
			count++
		}
	}
	return count
}

fn check_sample_against_joint(sample &robotics.JointSample, j &JointSpec) ! {
	if sample.kind() != j.kind() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'joint kind mismatch')
	}
	lim := j.limits()
	if pos := sample.position() {
		if !math.is_finite(pos) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint position must be finite')
		}
		ju := j.position_unit()
		su := sample.position_unit()
		if !su.dimension().equals(ju.dimension()) || su.scale() != ju.scale()
			|| su.offset() != ju.offset() {
			return errors.new_literal(err_unit_mismatch, .conflict, 'joint position unit mismatch')
		}
		if j.kind() != .continuous && (pos < lim.lower || pos > lim.upper) {
			return errors.new_literal(err_joint_out_of_limits, .invalid_input, 'joint position out of limits')
		}
	}
	if vel := sample.velocity() {
		if !math.is_finite(vel) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint velocity must be finite')
		}
		ju := j.velocity_unit()
		su := sample.velocity_unit()
		if !su.dimension().equals(ju.dimension()) || su.scale() != ju.scale()
			|| su.offset() != ju.offset() {
			return errors.new_literal(err_unit_mismatch, .conflict, 'joint velocity unit mismatch')
		}
		if math.abs(vel) > lim.max_velocity {
			return errors.new_literal(err_joint_out_of_limits, .invalid_input, 'joint velocity out of limits')
		}
	}
	if eff := sample.effort() {
		if !math.is_finite(eff) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'joint effort must be finite')
		}
		ju := j.effort_unit()
		su := sample.effort_unit()
		if !su.dimension().equals(ju.dimension()) || su.scale() != ju.scale()
			|| su.offset() != ju.offset() {
			return errors.new_literal(err_unit_mismatch, .conflict, 'joint effort unit mismatch')
		}
		if math.abs(eff) > lim.max_effort {
			return errors.new_literal(err_joint_out_of_limits, .invalid_input, 'joint effort out of limits')
		}
	}
}

// validate_joint_state verifies every joint in js exists in m and satisfies kinematic limits and units.
pub fn (m &RobotModel) validate_joint_state(js &robotics.JointState) ! {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized robot model')
	}
	if js == unsafe { nil } || !js.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized joint state')
	}
	n := js.len()
	for i := 0; i < n; i++ {
		mut sample := js.at(i)!
		sname := sample.name()
		mut found_idx := -1
		for k := 0; k < m.state.joints.len; k++ {
			if m.state.joints[k].name() == sname {
				found_idx = k
				break
			}
		}
		if found_idx < 0 {
			sample.destroy()
			return errors.new_literal(err_not_found, .not_found, 'joint in state not found in robot model')
		}
		check_sample_against_joint(&sample, &m.state.joints[found_idx]) or {
			sample.destroy()
			return err
		}
		sample.destroy()
	}
}

// destroy releases all links, joints, and ModelRef idempotently under -gc none.
pub fn (mut m RobotModel) destroy() {
	if m.state == unsafe { nil } {
		return
	}
	for i := 0; i < m.state.links.len; i++ {
		m.state.links[i].destroy()
	}
	for i := 0; i < m.state.joints.len; i++ {
		m.state.joints[i].destroy()
	}
	unsafe {
		m.state.links.free()
		m.state.joints.free()
	}
	m.state.ref_val.destroy()
	if m.state.root_val != '' {
		unsafe { m.state.root_val.free() }
	}
	unsafe { free(m.state) }
	m.state = unsafe { nil }
}
