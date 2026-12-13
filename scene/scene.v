// Module scene implements the V6 `robotics.scene` surface: versioned
// digital-twin scene graphs (Scene, SceneSnapshot), canonical path-sandboxed
// AssetRef with SHA-256 verification, bounded triangle Mesh, and Material.
// Layer 1: imports robotics.
module scene

import base.errors
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import robotics
import security
import state
import sync

// Disjoint stable error codes for module robotics.scene (220200..220299).
pub const err_invalid_config = 220201
pub const err_uninitialized = 220202
pub const err_invalid_input = 220203
pub const err_sandbox_violation = 220204
pub const err_digest_mismatch = 220205
pub const err_not_found = 220206
pub const err_cycle_detected = 220207
pub const err_unit_mismatch = 220208
pub const err_limit_exceeded = 220209
pub const err_duplicate_id = 220210
pub const err_not_implemented = 220299

// is_graphics_renderer reports whether robotics.scene implements a GPU/CPU graphics renderer (always false).
pub fn is_graphics_renderer() bool {
	return false
}

// allows_unsandboxed_asset_paths reports whether AssetRef permits arbitrary non-sandboxed paths (always false).
pub fn allows_unsandboxed_asset_paths() bool {
	return false
}

// AssetFormat identifies supported interoperable scene asset formats. Zero value .unset fails closed.
pub enum AssetFormat {
	unset
	usd_usda
	usd_usdc
	gltf_json
	obj_ascii
	stl_binary
}

// MaterialKind classifies physically-based surface material families. Zero value .unset fails closed.
pub enum MaterialKind {
	unset
	matte
	metallic_roughness
	glass
	emissive
}

// AssetSandboxPolicy bounds canonical asset paths, byte sizes, and mesh geometry complexity.
// 0-heap pure value type (borrows allowed_root). Zero value fails validate().
pub struct AssetSandboxPolicy {
pub:
	allowed_root         string
	max_asset_bytes      u64
	max_vertices         int
	max_triangles        int
	require_digest_match bool
}

// validate enforces canonical allowed_root and strictly positive byte, vertex, and triangle limits.
pub fn (p AssetSandboxPolicy) validate() ! {
	if !security.is_canonical_path(p.allowed_root) || p.max_asset_bytes == 0
		|| p.max_vertices <= 0 || p.max_triangles <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid asset sandbox policy')
	}
}

// AssetRefSpec supplies borrowed parameters to construct a sandboxed AssetRef.
pub struct AssetRefSpec {
pub:
	asset_id          string
	canonical_path    string
	format            AssetFormat
	digest            inspect.Digest
	size_bytes        u64
	provenance_issuer string
}

// validate enforces non-empty identifiers, canonical path syntax, non-unset format, valid digest, and positive size.
pub fn (s AssetRefSpec) validate() ! {
	if s.asset_id == '' || !security.is_canonical_path(s.canonical_path) || s.format == .unset
		|| !s.digest.is_valid() || s.size_bytes == 0 || s.provenance_issuer == '' {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid asset ref spec')
	}
}

struct AssetRefState {
mut:
	id_val     string
	path_val   string
	format_val AssetFormat
	digest_val inspect.Digest
	size_val   u64
	issuer_val string
}

// AssetRef is an owned sandbox-verified digital-twin asset reference with SHA-256 digest.
// Call destroy() idempotently under -gc none.
pub struct AssetRef {
mut:
	state &AssetRefState = unsafe { nil }
}

// new_asset_ref validates spec strictly against sandbox, rejecting traversal and root escapes.
pub fn new_asset_ref(spec AssetRefSpec, sandbox AssetSandboxPolicy) !AssetRef {
	sandbox.validate()!
	if !security.is_canonical_path(spec.canonical_path)
		|| !security.path_contains(sandbox.allowed_root, spec.canonical_path) {
		return errors.new_literal(err_sandbox_violation, .conflict, 'asset path violates sandbox policy')
	}
	spec.validate()!
	if spec.size_bytes > sandbox.max_asset_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'asset size exceeds sandbox max_asset_bytes')
	}
	return AssetRef{
		state: &AssetRefState{
			id_val:     spec.asset_id.clone()
			path_val:   spec.canonical_path.clone()
			format_val: spec.format
			digest_val: spec.digest
			size_val:   spec.size_bytes
			issuer_val: spec.provenance_issuer.clone()
		}
	}
}

// is_valid reports whether a is initialized and not destroyed.
pub fn (a &AssetRef) is_valid() bool {
	return a.state != unsafe { nil }
}

// asset_id returns a borrowed view of a's identifier.
pub fn (a &AssetRef) asset_id() string {
	if a.state == unsafe { nil } {
		return ''
	}
	return a.state.id_val
}

// canonical_path returns a borrowed view of a's sandboxed canonical path.
pub fn (a &AssetRef) canonical_path() string {
	if a.state == unsafe { nil } {
		return ''
	}
	return a.state.path_val
}

// format returns a's AssetFormat.
pub fn (a &AssetRef) format() AssetFormat {
	if a.state == unsafe { nil } {
		return .unset
	}
	return a.state.format_val
}

// digest returns a's SHA-256 Digest.
pub fn (a &AssetRef) digest() inspect.Digest {
	if a.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return a.state.digest_val
}

// size_bytes returns a's declared byte size.
pub fn (a &AssetRef) size_bytes() u64 {
	if a.state == unsafe { nil } {
		return 0
	}
	return a.state.size_val
}

// provenance_issuer returns a borrowed view of a's provenance issuer.
pub fn (a &AssetRef) provenance_issuer() string {
	if a.state == unsafe { nil } {
		return ''
	}
	return a.state.issuer_val
}

// verify_bytes verifies that raw matches a's declared size_bytes and SHA-256 digest.
pub fn (a &AssetRef) verify_bytes(raw []u8) ! {
	if a.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized asset ref')
	}
	if u64(raw.len) != a.state.size_val || !inspect.sha256_bytes(raw).equal(a.state.digest_val) {
		return errors.new_literal(err_digest_mismatch, .corrupt, 'asset bytes fail SHA-256 digest verification')
	}
}

// clone returns an independent owned copy of a.
pub fn (a &AssetRef) clone() AssetRef {
	if a.state == unsafe { nil } {
		return AssetRef{}
	}
	return AssetRef{
		state: &AssetRefState{
			id_val:     a.state.id_val.clone()
			path_val:   a.state.path_val.clone()
			format_val: a.state.format_val
			digest_val: a.state.digest_val
			size_val:   a.state.size_val
			issuer_val: a.state.issuer_val.clone()
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut a AssetRef) destroy() {
	if a.state == unsafe { nil } {
		return
	}
	if a.state.id_val != '' {
		unsafe { a.state.id_val.free() }
	}
	if a.state.path_val != '' {
		unsafe { a.state.path_val.free() }
	}
	if a.state.issuer_val != '' {
		unsafe { a.state.issuer_val.free() }
	}
	unsafe { free(a.state) }
	a.state = unsafe { nil }
}

// MaterialSpec supplies borrowed surface material parameters (albedo/roughness/metallic/opacity in [0, 1]).
pub struct MaterialSpec {
pub:
	id        string
	kind      MaterialKind
	albedo_r  f64
	albedo_g  f64
	albedo_b  f64
	roughness f64
	metallic  f64
	opacity   f64
}

// validate enforces non-empty id, non-unset kind, and finite [0, 1] unit-range parameters.
pub fn (m MaterialSpec) validate() ! {
	vals := [m.albedo_r, m.albedo_g, m.albedo_b, m.roughness, m.metallic, m.opacity]!
	if m.id == '' || m.kind == .unset {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid material spec')
	}
	for v in vals {
		if !math.is_finite(v) || v < 0.0 || v > 1.0 {
			return errors.new_literal(err_invalid_input, .invalid_input, 'material parameter must be finite in [0, 1]')
		}
	}
}

// Material is an owned validated scene material description.
// Call destroy() idempotently under -gc none.
pub struct Material {
mut:
	id_val      string
	kind_val    MaterialKind
	r_val       f64
	g_val       f64
	b_val       f64
	rough_val   f64
	metal_val   f64
	opacity_val f64
	initialized bool
}

// new_material validates spec and clones its identifier.
pub fn new_material(spec MaterialSpec) !Material {
	spec.validate()!
	return Material{
		id_val:      spec.id.clone()
		kind_val:    spec.kind
		r_val:       spec.albedo_r
		g_val:       spec.albedo_g
		b_val:       spec.albedo_b
		rough_val:   spec.roughness
		metal_val:   spec.metallic
		opacity_val: spec.opacity
		initialized: true
	}
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &Material) is_valid() bool {
	return m.initialized
}

// id returns a borrowed view of m's identifier.
pub fn (m &Material) id() string {
	return m.id_val
}

// kind returns m's MaterialKind.
pub fn (m &Material) kind() MaterialKind {
	return m.kind_val
}

// clone returns an independent owned copy of m.
pub fn (m &Material) clone() Material {
	if !m.initialized {
		return Material{}
	}
	return Material{
		id_val:      m.id_val.clone()
		kind_val:    m.kind_val
		r_val:       m.r_val
		g_val:       m.g_val
		b_val:       m.b_val
		rough_val:   m.rough_val
		metal_val:   m.metal_val
		opacity_val: m.opacity_val
		initialized: true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut m Material) destroy() {
	if !m.initialized {
		return
	}
	m.initialized = false
	if m.id_val != '' {
		unsafe { m.id_val.free() }
	}
	m = Material{}
}

// MeshSpec supplies borrowed triangle mesh geometry to validate against AssetSandboxPolicy.
pub struct MeshSpec {
pub:
	id          string
	frame       spatial.FrameId
	unit        units.Unit
	material_id string
	vertices    []geometry.Point3
	indices     []u32
}

// validate checks non-empty id, valid frame/length unit, non-empty vertex/triangle arrays, and in-bounds indices.
pub fn (s MeshSpec) validate() ! {
	if s.id == '' || !s.frame.is_valid() || !s.unit.is_valid()
		|| !s.unit.dimension().equals(units.unit_meter().dimension()) || s.vertices.len == 0
		|| s.indices.len == 0 || s.indices.len % 3 != 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid mesh spec')
	}
	for v in s.vertices {
		if !v.is_valid() {
			return errors.new_literal(err_invalid_input, .invalid_input, 'mesh contains invalid vertex')
		}
		if !v.unit().dimension().equals(s.unit.dimension()) || v.unit().scale() != s.unit.scale() {
			return errors.new_literal(err_unit_mismatch, .conflict, 'mesh vertex unit mismatches mesh unit')
		}
	}
	for idx in s.indices {
		if u64(idx) >= u64(s.vertices.len) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'mesh triangle index out of bounds')
		}
	}
}

struct MeshState {
mut:
	id_val     string
	frame_val  spatial.FrameId
	unit_val   units.Unit
	mat_id_val string
	bounds_val geometry.Bounds3
	digest_val inspect.Digest
	vertices   []geometry.Point3
	indices    []u32
}

// Mesh is an owned, sandbox-bounded triangle mesh with precomputed Bounds3 and SHA-256 digest.
// Call destroy() idempotently under -gc none.
pub struct Mesh {
mut:
	state &MeshState = unsafe { nil }
}

fn append_u32_le(mut buf []u8, v u32) {
	buf << u8(v & u32(0xff))
	buf << u8((v >> 8) & u32(0xff))
	buf << u8((v >> 16) & u32(0xff))
	buf << u8((v >> 24) & u32(0xff))
}

fn append_u64_le(mut buf []u8, v u64) {
	for i := 0; i < 8; i++ {
		buf << u8((v >> u64(i * 8)) & u64(0xff))
	}
}

fn append_f64_le(mut buf []u8, v f64) {
	norm := if v == 0.0 { 0.0 } else { v }
	append_u64_le(mut buf, math.f64_bits(norm))
}

fn append_str_len(mut buf []u8, s string) {
	append_u32_le(mut buf, u32(s.len))
	for i := 0; i < s.len; i++ {
		buf << s[i]
	}
}

// new_mesh validates vertices, triangle index bounds, unit consistency, and sandbox vertex/triangle limits.
pub fn new_mesh(spec MeshSpec, sandbox AssetSandboxPolicy) !Mesh {
	sandbox.validate()!
	spec.validate()!
	if spec.vertices.len > sandbox.max_vertices || (spec.indices.len / 3) > sandbox.max_triangles {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'mesh exceeds sandbox vertex or triangle limit')
	}
	mut min_x := spec.vertices[0].x()
	mut min_y := spec.vertices[0].y()
	mut min_z := spec.vertices[0].z()
	mut max_x := min_x
	mut max_y := min_y
	mut max_z := min_z
	for i := 1; i < spec.vertices.len; i++ {
		v := spec.vertices[i]
		if v.x() < min_x {
			min_x = v.x()
		}
		if v.y() < min_y {
			min_y = v.y()
		}
		if v.z() < min_z {
			min_z = v.z()
		}
		if v.x() > max_x {
			max_x = v.x()
		}
		if v.y() > max_y {
			max_y = v.y()
		}
		if v.z() > max_z {
			max_z = v.z()
		}
	}
	bounds := geometry.new_bounds3(min_x, min_y, min_z, max_x, max_y, max_z, spec.unit)!

	buf_cap := 4 + spec.id.len + 4 + spec.material_id.len + 8 + 4 + spec.vertices.len * 24 + 4 +
		spec.indices.len * 4
	mut buf := []u8{cap: buf_cap}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	append_str_len(mut buf, spec.id)
	append_str_len(mut buf, spec.material_id)
	append_f64_le(mut buf, spec.unit.scale())
	append_u32_le(mut buf, u32(spec.vertices.len))
	for v in spec.vertices {
		append_f64_le(mut buf, v.x())
		append_f64_le(mut buf, v.y())
		append_f64_le(mut buf, v.z())
	}
	append_u32_le(mut buf, u32(spec.indices.len))
	for idx in spec.indices {
		append_u32_le(mut buf, idx)
	}
	dig := inspect.sha256_bytes(buf)

	mut verts := []geometry.Point3{cap: spec.vertices.len}
	unsafe { verts.flags.set(.noslices) }
	for v in spec.vertices {
		verts << v
	}
	mut idxs := []u32{cap: spec.indices.len}
	unsafe { idxs.flags.set(.noslices) }
	for idx in spec.indices {
		idxs << idx
	}

	return Mesh{
		state: &MeshState{
			id_val:     spec.id.clone()
			frame_val:  spec.frame
			unit_val:   spec.unit
			mat_id_val: if spec.material_id != '' { spec.material_id.clone() } else { '' }
			bounds_val: bounds
			digest_val: dig
			vertices:   verts
			indices:    idxs
		}
	}
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &Mesh) is_valid() bool {
	return m.state != unsafe { nil }
}

// id returns a borrowed view of m's identifier.
pub fn (m &Mesh) id() string {
	if m.state == unsafe { nil } {
		return ''
	}
	return m.state.id_val
}

// unit returns m's physical length Unit.
pub fn (m &Mesh) unit() units.Unit {
	if m.state == unsafe { nil } {
		return units.Unit{}
	}
	return m.state.unit_val
}

// vertex_count returns the number of vertices in m.
pub fn (m &Mesh) vertex_count() int {
	if m.state == unsafe { nil } {
		return 0
	}
	return m.state.vertices.len
}

// triangle_count returns the number of triangles in m.
pub fn (m &Mesh) triangle_count() int {
	if m.state == unsafe { nil } {
		return 0
	}
	return m.state.indices.len / 3
}

// bounds returns m's axis-aligned 3D bounding box.
pub fn (m &Mesh) bounds() geometry.Bounds3 {
	if m.state == unsafe { nil } {
		return geometry.Bounds3{}
	}
	return m.state.bounds_val
}

// digest returns m's SHA-256 geometry Digest.
pub fn (m &Mesh) digest() inspect.Digest {
	if m.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return m.state.digest_val
}

// clone returns an independent owned copy of m.
pub fn (m &Mesh) clone() Mesh {
	if m.state == unsafe { nil } {
		return Mesh{}
	}
	mut verts := []geometry.Point3{cap: m.state.vertices.len}
	unsafe { verts.flags.set(.noslices) }
	for v in m.state.vertices {
		verts << v
	}
	mut idxs := []u32{cap: m.state.indices.len}
	unsafe { idxs.flags.set(.noslices) }
	for idx in m.state.indices {
		idxs << idx
	}
	return Mesh{
		state: &MeshState{
			id_val:     m.state.id_val.clone()
			frame_val:  m.state.frame_val
			unit_val:   m.state.unit_val
			mat_id_val: if m.state.mat_id_val != '' { m.state.mat_id_val.clone() } else { '' }
			bounds_val: m.state.bounds_val
			digest_val: m.state.digest_val
			vertices:   verts
			indices:    idxs
		}
	}
}

// destroy releases owned mesh arrays and strings idempotently under -gc none.
pub fn (mut m Mesh) destroy() {
	if m.state == unsafe { nil } {
		return
	}
	unsafe {
		m.state.vertices.free()
		m.state.indices.free()
	}
	if m.state.id_val != '' {
		unsafe { m.state.id_val.free() }
	}
	if m.state.mat_id_val != '' {
		unsafe { m.state.mat_id_val.free() }
	}
	unsafe { free(m.state) }
	m.state = unsafe { nil }
}

// SceneNodeSpec supplies borrowed parameters to upsert a node in a Scene.
pub struct SceneNodeSpec {
pub:
	id              string
	parent_id       string
	frame           spatial.FrameId
	local_transform spatial.Transform
	mesh_id         string
	asset_id        string
}

// validate enforces non-empty id, no self-parenting, valid frame and local_transform.
pub fn (s SceneNodeSpec) validate() ! {
	if s.id == '' || !s.frame.is_valid() || !s.local_transform.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid scene node spec')
	}
	if s.parent_id == s.id {
		return errors.new_literal(err_cycle_detected, .conflict, 'scene node cannot parent itself')
	}
}

struct SceneNodeState {
mut:
	id_val        string
	parent_id_val string
	frame_val     spatial.FrameId
	tr_val        spatial.Transform
	mesh_id_val   string
	asset_id_val  string
	rev_val       state.Revision
}

// SceneNode is an owned node entry in a Scene or SceneSnapshot.
// Call destroy() idempotently under -gc none.
pub struct SceneNode {
mut:
	state &SceneNodeState = unsafe { nil }
}

// is_valid reports whether n is initialized and not destroyed.
pub fn (n &SceneNode) is_valid() bool {
	return n.state != unsafe { nil }
}

// id returns a borrowed view of n's identifier.
pub fn (n &SceneNode) id() string {
	if n.state == unsafe { nil } {
		return ''
	}
	return n.state.id_val
}

// parent_id returns a borrowed view of n's parent node identifier (empty for root children).
pub fn (n &SceneNode) parent_id() string {
	if n.state == unsafe { nil } {
		return ''
	}
	return n.state.parent_id_val
}

// frame returns n's FrameId.
pub fn (n &SceneNode) frame() spatial.FrameId {
	if n.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return n.state.frame_val
}

// local_transform returns n's local spatial.Transform.
pub fn (n &SceneNode) local_transform() spatial.Transform {
	if n.state == unsafe { nil } {
		return spatial.Transform{}
	}
	return n.state.tr_val
}

// revision returns n's last-modified state.Revision.
pub fn (n &SceneNode) revision() state.Revision {
	if n.state == unsafe { nil } {
		return state.Revision{}
	}
	return n.state.rev_val
}

// clone returns an independent owned copy of n.
pub fn (n &SceneNode) clone() SceneNode {
	if n.state == unsafe { nil } {
		return SceneNode{}
	}
	return SceneNode{
		state: &SceneNodeState{
			id_val:        n.state.id_val.clone()
			parent_id_val: if n.state.parent_id_val != '' {
				n.state.parent_id_val.clone()
			} else {
				''
			}
			frame_val:     n.state.frame_val
			tr_val:        n.state.tr_val
			mesh_id_val:   if n.state.mesh_id_val != '' { n.state.mesh_id_val.clone() } else { '' }
			asset_id_val:  if n.state.asset_id_val != '' {
				n.state.asset_id_val.clone()
			} else {
				''
			}
			rev_val:       n.state.rev_val
		}
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut n SceneNode) destroy() {
	if n.state == unsafe { nil } {
		return
	}
	if n.state.id_val != '' {
		unsafe { n.state.id_val.free() }
	}
	if n.state.parent_id_val != '' {
		unsafe { n.state.parent_id_val.free() }
	}
	if n.state.mesh_id_val != '' {
		unsafe { n.state.mesh_id_val.free() }
	}
	if n.state.asset_id_val != '' {
		unsafe { n.state.asset_id_val.free() }
	}
	unsafe { free(n.state) }
	n.state = unsafe { nil }
}

// SceneConfig configures a versioned digital-twin Scene. Zero value fails validate().
pub struct SceneConfig {
pub:
	scene_id      string
	root_frame    spatial.FrameId
	unit          units.Unit
	convention    robotics.Convention
	max_nodes     int
	max_meshes    int
	max_materials int
	max_assets    int
	sandbox       AssetSandboxPolicy
}

// validate checks identifiers, root frame, length unit, convention, capacities, and sandbox policy.
pub fn (c SceneConfig) validate() ! {
	if c.scene_id == '' || !c.root_frame.is_valid() || !c.unit.is_valid()
		|| !c.unit.dimension().equals(units.unit_meter().dimension()) || c.convention == .unset
		|| c.max_nodes <= 0 || c.max_meshes <= 0 || c.max_materials <= 0 || c.max_assets <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid scene config')
	}
	c.sandbox.validate()!
}

struct SceneSnapshotState {
mut:
	scene_id_val string
	root_val     spatial.FrameId
	unit_val     units.Unit
	conv_val     robotics.Convention
	rev_val      state.Revision
	digest_val   inspect.Digest
	mesh_cnt     int
	asset_cnt    int
	nodes        []SceneNode
}

// SceneSnapshot is an immutable versioned point-in-time snapshot of a Scene preserving coordinate Convention.
// Call destroy() idempotently under -gc none.
pub struct SceneSnapshot {
mut:
	state &SceneSnapshotState = unsafe { nil }
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &SceneSnapshot) is_valid() bool {
	return s.state != unsafe { nil }
}

// scene_id returns a borrowed view of s's scene identifier.
pub fn (s &SceneSnapshot) scene_id() string {
	if s.state == unsafe { nil } {
		return ''
	}
	return s.state.scene_id_val
}

// root_frame returns s's root FrameId.
pub fn (s &SceneSnapshot) root_frame() spatial.FrameId {
	if s.state == unsafe { nil } {
		return spatial.FrameId{}
	}
	return s.state.root_val
}

// unit returns s's physical length Unit.
pub fn (s &SceneSnapshot) unit() units.Unit {
	if s.state == unsafe { nil } {
		return units.Unit{}
	}
	return s.state.unit_val
}

// convention returns s's physical coordinate-axis Convention.
pub fn (s &SceneSnapshot) convention() robotics.Convention {
	if s.state == unsafe { nil } {
		return .unset
	}
	return s.state.conv_val
}

// revision returns s's monotonic state.Revision.
pub fn (s &SceneSnapshot) revision() state.Revision {
	if s.state == unsafe { nil } {
		return state.Revision{}
	}
	return s.state.rev_val
}

// digest returns s's deterministic SHA-256 snapshot Digest.
pub fn (s &SceneSnapshot) digest() inspect.Digest {
	if s.state == unsafe { nil } {
		return inspect.Digest{}
	}
	return s.state.digest_val
}

// node_count returns the number of nodes in s.
pub fn (s &SceneSnapshot) node_count() int {
	if s.state == unsafe { nil } {
		return 0
	}
	return s.state.nodes.len
}

// node_at returns an owned clone of the SceneNode at index.
pub fn (s &SceneSnapshot) node_at(index int) !SceneNode {
	if s.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scene snapshot')
	}
	if index < 0 || index >= s.state.nodes.len {
		return errors.new_literal(err_not_found, .not_found, 'scene snapshot node index out of bounds')
	}
	return s.state.nodes[index].clone()
}

// find_node returns an owned clone of the node matching id, or none if absent.
pub fn (s &SceneSnapshot) find_node(id string) ?SceneNode {
	if s.state == unsafe { nil } || id == '' {
		return none
	}
	for i := 0; i < s.state.nodes.len; i++ {
		if s.state.nodes[i].state.id_val == id {
			return s.state.nodes[i].clone()
		}
	}
	return none
}

// destroy releases owned nodes and strings idempotently under -gc none.
pub fn (mut s SceneSnapshot) destroy() {
	if s.state == unsafe { nil } {
		return
	}
	for i := 0; i < s.state.nodes.len; i++ {
		s.state.nodes[i].destroy()
	}
	unsafe { s.state.nodes.free() }
	if s.state.scene_id_val != '' {
		unsafe { s.state.scene_id_val.free() }
	}
	unsafe { free(s.state) }
	s.state = unsafe { nil }
}

struct SceneState {
	cfg SceneConfig
mut:
	mtx       sync.Mutex
	rev       state.Revision
	assets    []AssetRef
	materials []Material
	meshes    []Mesh
	nodes     []SceneNode
}

// Scene is a mutex-guarded versioned digital-twin scene graph.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct Scene {
mut:
	state &SceneState = unsafe { nil }
}

// new_scene allocates an empty validated Scene at revision 1.
pub fn new_scene(cfg SceneConfig) !Scene {
	cfg.validate()!
	cloned_cfg := SceneConfig{
		scene_id:      cfg.scene_id.clone()
		root_frame:    cfg.root_frame
		unit:          cfg.unit
		convention:    cfg.convention
		max_nodes:     cfg.max_nodes
		max_meshes:    cfg.max_meshes
		max_materials: cfg.max_materials
		max_assets:    cfg.max_assets
		sandbox:       AssetSandboxPolicy{
			allowed_root:         cfg.sandbox.allowed_root.clone()
			max_asset_bytes:      cfg.sandbox.max_asset_bytes
			max_vertices:         cfg.sandbox.max_vertices
			max_triangles:        cfg.sandbox.max_triangles
			require_digest_match: cfg.sandbox.require_digest_match
		}
	}
	mut assets := []AssetRef{cap: cfg.max_assets}
	unsafe { assets.flags.set(.noslices) }
	mut materials := []Material{cap: cfg.max_materials}
	unsafe { materials.flags.set(.noslices) }
	mut meshes := []Mesh{cap: cfg.max_meshes}
	unsafe { meshes.flags.set(.noslices) }
	mut nodes := []SceneNode{cap: cfg.max_nodes}
	unsafe { nodes.flags.set(.noslices) }
	mut st := &SceneState{
		cfg:       cloned_cfg
		rev:       state.new_revision(1)
		assets:    assets
		materials: materials
		meshes:    meshes
		nodes:     nodes
	}
	st.mtx.init()
	return Scene{
		state: st
	}
}

// is_valid reports whether sc is initialized and not destroyed.
pub fn (sc &Scene) is_valid() bool {
	return sc.state != unsafe { nil }
}

fn (st &SceneState) find_asset_idx(id string) int {
	for i := 0; i < st.assets.len; i++ {
		if st.assets[i].state.id_val == id {
			return i
		}
	}
	return -1
}

fn (st &SceneState) find_material_idx(id string) int {
	for i := 0; i < st.materials.len; i++ {
		if st.materials[i].id_val == id {
			return i
		}
	}
	return -1
}

fn (st &SceneState) find_mesh_idx(id string) int {
	for i := 0; i < st.meshes.len; i++ {
		if st.meshes[i].state.id_val == id {
			return i
		}
	}
	return -1
}

fn (st &SceneState) find_node_idx(id string) int {
	for i := 0; i < st.nodes.len; i++ {
		if st.nodes[i].state.id_val == id {
			return i
		}
	}
	return -1
}

fn (mut st SceneState) advance_rev() !state.Revision {
	next_r := st.rev.next() or {
		errors.destroy_error(err)
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'scene revision overflow')
	}
	st.rev = next_r
	return next_r
}

// register_asset registers a sandbox-verified AssetRef and advances Scene revision.
pub fn (mut sc Scene) register_asset(asset &AssetRef) !state.Revision {
	if sc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scene')
	}
	if asset == unsafe { nil } || !asset.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized asset ref')
	}
	sc.state.mtx.lock()
	defer {
		sc.state.mtx.unlock()
	}
	if !security.path_contains(sc.state.cfg.sandbox.allowed_root, asset.state.path_val) {
		return errors.new_literal(err_sandbox_violation, .conflict, 'asset path violates scene sandbox policy')
	}
	if asset.state.size_val > sc.state.cfg.sandbox.max_asset_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'asset exceeds scene max_asset_bytes')
	}
	if sc.state.find_asset_idx(asset.state.id_val) >= 0 {
		return errors.new_literal(err_duplicate_id, .conflict, 'duplicate asset id')
	}
	if sc.state.assets.len >= sc.state.cfg.max_assets {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_assets exceeded')
	}
	rev := sc.state.advance_rev()!
	sc.state.assets << asset.clone()
	return rev
}

// register_material registers a validated Material and advances Scene revision.
pub fn (mut sc Scene) register_material(mat &Material) !state.Revision {
	if sc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scene')
	}
	if mat == unsafe { nil } || !mat.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized material')
	}
	sc.state.mtx.lock()
	defer {
		sc.state.mtx.unlock()
	}
	if sc.state.find_material_idx(mat.id_val) >= 0 {
		return errors.new_literal(err_duplicate_id, .conflict, 'duplicate material id')
	}
	if sc.state.materials.len >= sc.state.cfg.max_materials {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_materials exceeded')
	}
	rev := sc.state.advance_rev()!
	sc.state.materials << mat.clone()
	return rev
}

// register_mesh registers a validated Mesh matching Scene unit and advances Scene revision.
pub fn (mut sc Scene) register_mesh(mesh &Mesh) !state.Revision {
	if sc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scene')
	}
	if mesh == unsafe { nil } || !mesh.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized mesh')
	}
	sc.state.mtx.lock()
	defer {
		sc.state.mtx.unlock()
	}
	if !mesh.state.unit_val.dimension().equals(sc.state.cfg.unit.dimension())
		|| mesh.state.unit_val.scale() != sc.state.cfg.unit.scale() {
		return errors.new_literal(err_unit_mismatch, .conflict, 'mesh unit mismatches scene unit')
	}
	if mesh.state.vertices.len > sc.state.cfg.sandbox.max_vertices
		|| (mesh.state.indices.len / 3) > sc.state.cfg.sandbox.max_triangles {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'mesh exceeds scene sandbox limits')
	}
	if mesh.state.mat_id_val != '' && sc.state.find_material_idx(mesh.state.mat_id_val) < 0 {
		return errors.new_literal(err_not_found, .not_found, 'mesh material not registered in scene')
	}
	if sc.state.find_mesh_idx(mesh.state.id_val) >= 0 {
		return errors.new_literal(err_duplicate_id, .conflict, 'duplicate mesh id')
	}
	if sc.state.meshes.len >= sc.state.cfg.max_meshes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_meshes exceeded')
	}
	rev := sc.state.advance_rev()!
	sc.state.meshes << mesh.clone()
	return rev
}

// upsert_node inserts or updates a node while rejecting cycles, missing references, and unit mismatches.
pub fn (mut sc Scene) upsert_node(spec SceneNodeSpec) !state.Revision {
	if sc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scene')
	}
	spec.validate()!
	sc.state.mtx.lock()
	defer {
		sc.state.mtx.unlock()
	}
	if !spec.local_transform.unit().dimension().equals(sc.state.cfg.unit.dimension())
		|| spec.local_transform.unit().scale() != sc.state.cfg.unit.scale() {
		return errors.new_literal(err_unit_mismatch, .conflict, 'node local_transform unit mismatches scene unit')
	}
	if spec.parent_id != '' {
		if sc.state.find_node_idx(spec.parent_id) < 0 {
			return errors.new_literal(err_not_found, .not_found, 'parent node not found')
		}
		mut cur_id := spec.parent_id
		for _ in 0 .. sc.state.nodes.len + 1 {
			if cur_id == spec.id {
				return errors.new_literal(err_cycle_detected, .conflict, 'node reparenting would create a cycle')
			}
			pidx := sc.state.find_node_idx(cur_id)
			if pidx < 0 {
				break
			}
			next_parent := sc.state.nodes[pidx].state.parent_id_val
			if next_parent == '' {
				break
			}
			cur_id = next_parent
		}
	}
	mut expected_parent_frame := sc.state.cfg.root_frame
	if spec.parent_id != '' {
		pidx := sc.state.find_node_idx(spec.parent_id)
		expected_parent_frame = sc.state.nodes[pidx].state.frame_val
	}
	if !spec.local_transform.parent_frame().equals(expected_parent_frame)
		|| !spec.local_transform.child_frame().equals(spec.frame) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'node local_transform endpoints must match parent frame and node frame')
	}
	if spec.mesh_id != '' && sc.state.find_mesh_idx(spec.mesh_id) < 0 {
		return errors.new_literal(err_not_found, .not_found, 'mesh not found')
	}
	if spec.asset_id != '' && sc.state.find_asset_idx(spec.asset_id) < 0 {
		return errors.new_literal(err_not_found, .not_found, 'asset not found')
	}

	existing_idx := sc.state.find_node_idx(spec.id)
	if existing_idx < 0 && sc.state.nodes.len >= sc.state.cfg.max_nodes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'max_nodes exceeded')
	}
	rev := sc.state.advance_rev()!
	new_node := SceneNode{
		state: &SceneNodeState{
			id_val:        spec.id.clone()
			parent_id_val: if spec.parent_id != '' { spec.parent_id.clone() } else { '' }
			frame_val:     spec.frame
			tr_val:        spec.local_transform
			mesh_id_val:   if spec.mesh_id != '' { spec.mesh_id.clone() } else { '' }
			asset_id_val:  if spec.asset_id != '' { spec.asset_id.clone() } else { '' }
			rev_val:       rev
		}
	}
	if existing_idx >= 0 {
		sc.state.nodes[existing_idx].destroy()
		sc.state.nodes[existing_idx] = new_node
	} else {
		sc.state.nodes << new_node
	}
	return rev
}

// remove_node removes node id (rejecting removal if children depend on it) and advances revision.
pub fn (mut sc Scene) remove_node(id string) !state.Revision {
	if sc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scene')
	}
	if id == '' {
		return errors.new_literal(err_invalid_input, .invalid_input, 'node id must not be empty')
	}
	sc.state.mtx.lock()
	defer {
		sc.state.mtx.unlock()
	}
	idx := sc.state.find_node_idx(id)
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'node not found')
	}
	for i := 0; i < sc.state.nodes.len; i++ {
		if sc.state.nodes[i].state.parent_id_val == id {
			return errors.new_literal(err_cycle_detected, .conflict, 'cannot remove node that has child nodes')
		}
	}
	rev := sc.state.advance_rev()!
	sc.state.nodes[idx].destroy()
	for i := idx; i < sc.state.nodes.len - 1; i++ {
		sc.state.nodes[i] = sc.state.nodes[i + 1]
	}
	unsafe { sc.state.nodes.trim(sc.state.nodes.len - 1) }
	return rev
}

// revision returns sc's current monotonic state.Revision.
pub fn (mut sc Scene) revision() state.Revision {
	if sc.state == unsafe { nil } {
		return state.Revision{}
	}
	sc.state.mtx.lock()
	rev := sc.state.rev
	sc.state.mtx.unlock()
	return rev
}

fn clone_scene_node(n &SceneNode) SceneNode {
	return n.clone()
}

// snapshot captures an immutable digested SceneSnapshot of sc.
pub fn (mut sc Scene) snapshot() !SceneSnapshot {
	if sc.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scene')
	}
	sc.state.mtx.lock()
	defer {
		sc.state.mtx.unlock()
	}
	tag := 'robotics.scene.snapshot.v1'
	root_frame_name := sc.state.cfg.root_frame.name()
	defer {
		if root_frame_name != '' {
			unsafe { root_frame_name.free() }
		}
	}
	mut buf_cap := tag.len + 4 + sc.state.cfg.scene_id.len + 4 + root_frame_name.len + 32 + 4 + 8 +
		4 + 4 + 4
	for i := 0; i < sc.state.nodes.len; i++ {
		n := sc.state.nodes[i].state
		buf_cap += 4 + n.id_val.len + 4 + n.parent_id_val.len + 16 + 4 + n.mesh_id_val.len + 33 +
			4 + n.asset_id_val.len + 33 + 56 + 8
	}
	mut buf := []u8{cap: buf_cap}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	for i := 0; i < tag.len; i++ {
		buf << tag[i]
	}
	append_str_len(mut buf, sc.state.cfg.scene_id)
	append_str_len(mut buf, root_frame_name)
	u_dim := sc.state.cfg.unit.dimension()
	buf << u8(u_dim.length)
	buf << u8(u_dim.mass)
	buf << u8(u_dim.time)
	buf << u8(u_dim.current)
	buf << u8(u_dim.temperature)
	buf << u8(u_dim.amount)
	buf << u8(u_dim.luminous)
	buf << u8(u_dim.information)
	append_f64_le(mut buf, sc.state.cfg.unit.scale())
	append_f64_le(mut buf, sc.state.cfg.unit.offset())
	buf << if sc.state.cfg.unit.is_affine() { u8(1) } else { u8(0) }
	append_u32_le(mut buf, u32(sc.state.cfg.convention))
	append_u64_le(mut buf, sc.state.rev.value())
	append_u32_le(mut buf, u32(sc.state.meshes.len))
	append_u32_le(mut buf, u32(sc.state.assets.len))
	append_u32_le(mut buf, u32(sc.state.nodes.len))
	for i := 0; i < sc.state.nodes.len; i++ {
		n := sc.state.nodes[i].state
		append_str_len(mut buf, n.id_val)
		append_str_len(mut buf, n.parent_id_val)
		n_frame_name := n.frame_val.name()
		append_str_len(mut buf, n_frame_name)
		if n_frame_name != '' {
			unsafe { n_frame_name.free() }
		}
		append_str_len(mut buf, n.mesh_id_val)
		if n.mesh_id_val != '' {
			midx := sc.state.find_mesh_idx(n.mesh_id_val)
			if midx >= 0 {
				buf << u8(1)
				mdig := sc.state.meshes[midx].digest().bytes()
				for k := 0; k < 32; k++ {
					buf << mdig[k]
				}
			} else {
				buf << u8(0)
			}
		} else {
			buf << u8(0)
		}
		append_str_len(mut buf, n.asset_id_val)
		if n.asset_id_val != '' {
			aidx := sc.state.find_asset_idx(n.asset_id_val)
			if aidx >= 0 {
				buf << u8(1)
				adig := sc.state.assets[aidx].digest().bytes()
				for k := 0; k < 32; k++ {
					buf << adig[k]
				}
			} else {
				buf << u8(0)
			}
		} else {
			buf << u8(0)
		}
		tr_pos := n.tr_val.translation()
		tr_rot := n.tr_val.rotation()
		append_f64_le(mut buf, tr_pos.x())
		append_f64_le(mut buf, tr_pos.y())
		append_f64_le(mut buf, tr_pos.z())
		append_f64_le(mut buf, tr_rot.w())
		append_f64_le(mut buf, tr_rot.x())
		append_f64_le(mut buf, tr_rot.y())
		append_f64_le(mut buf, tr_rot.z())
		append_u64_le(mut buf, n.rev_val.value())
	}
	dig := inspect.sha256_bytes(buf)
	mut snap_nodes := []SceneNode{cap: sc.state.nodes.len}
	unsafe { snap_nodes.flags.set(.noslices) }
	for i := 0; i < sc.state.nodes.len; i++ {
		snap_nodes << clone_scene_node(&sc.state.nodes[i])
	}
	return SceneSnapshot{
		state: &SceneSnapshotState{
			scene_id_val: sc.state.cfg.scene_id.clone()
			root_val:     sc.state.cfg.root_frame
			unit_val:     sc.state.cfg.unit
			conv_val:     sc.state.cfg.convention
			rev_val:      sc.state.rev
			digest_val:   dig
			mesh_cnt:     sc.state.meshes.len
			asset_cnt:    sc.state.assets.len
			nodes:        snap_nodes
		}
	}
}

fn destroy_scene_state(mut st SceneState) {
	for i := 0; i < st.assets.len; i++ {
		st.assets[i].destroy()
	}
	for i := 0; i < st.materials.len; i++ {
		st.materials[i].destroy()
	}
	for i := 0; i < st.meshes.len; i++ {
		st.meshes[i].destroy()
	}
	for i := 0; i < st.nodes.len; i++ {
		st.nodes[i].destroy()
	}
	unsafe {
		st.assets.free()
		st.materials.free()
		st.meshes.free()
		st.nodes.free()
	}
	if st.cfg.scene_id != '' {
		unsafe { st.cfg.scene_id.free() }
	}
	if st.cfg.sandbox.allowed_root != '' {
		unsafe { st.cfg.sandbox.allowed_root.free() }
	}
	st.mtx.destroy()
}

// destroy releases all scene objects, owned config strings, mutex, and heap state idempotently under -gc none.
pub fn (mut sc Scene) destroy() {
	if sc.state == unsafe { nil } {
		return
	}
	sc.state.mtx.lock()
	sc.state.mtx.unlock()
	destroy_scene_state(mut sc.state)
	unsafe { free(sc.state) }
	sc.state = unsafe { nil }
}
