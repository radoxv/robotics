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

// AssetRef is an owned sandbox-verified digital-twin asset reference with SHA-256 digest.
// Call destroy() idempotently under -gc none.
pub struct AssetRef {
mut:
	id_val      string
	path_val    string
	format_val  AssetFormat
	digest_val  inspect.Digest
	size_val    u64
	issuer_val  string
	initialized bool
}

// new_asset_ref validates spec strictly against sandbox, rejecting traversal and root escapes.
pub fn new_asset_ref(spec AssetRefSpec, sandbox AssetSandboxPolicy) !AssetRef {
	sandbox.validate()!
	_ = spec
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether a is initialized and not destroyed.
pub fn (a &AssetRef) is_valid() bool {
	return a.initialized
}

// asset_id returns a borrowed view of a's identifier.
pub fn (a &AssetRef) asset_id() string {
	return a.id_val
}

// canonical_path returns a borrowed view of a's sandboxed canonical path.
pub fn (a &AssetRef) canonical_path() string {
	return a.path_val
}

// format returns a's AssetFormat.
pub fn (a &AssetRef) format() AssetFormat {
	return a.format_val
}

// digest returns a's SHA-256 Digest.
pub fn (a &AssetRef) digest() inspect.Digest {
	return a.digest_val
}

// size_bytes returns a's declared byte size.
pub fn (a &AssetRef) size_bytes() u64 {
	return a.size_val
}

// provenance_issuer returns a borrowed view of a's provenance issuer.
pub fn (a &AssetRef) provenance_issuer() string {
	return a.issuer_val
}

// verify_bytes verifies that raw matches a's declared size_bytes and SHA-256 digest.
pub fn (a &AssetRef) verify_bytes(raw []u8) ! {
	_ = raw
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of a.
pub fn (a &AssetRef) clone() AssetRef {
	return AssetRef{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut a AssetRef) destroy() {
	if !a.initialized {
		return
	}
	a.initialized = false
	if a.id_val != '' {
		unsafe { a.id_val.free() }
	}
	if a.path_val != '' {
		unsafe { a.path_val.free() }
	}
	if a.issuer_val != '' {
		unsafe { a.issuer_val.free() }
	}
	a = AssetRef{}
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
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	return Material{}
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

// Mesh is an owned, sandbox-bounded triangle mesh with precomputed Bounds3 and SHA-256 digest.
// Call destroy() idempotently under -gc none.
pub struct Mesh {
mut:
	id_val      string
	frame_val   spatial.FrameId
	unit_val    units.Unit
	mat_id_val  string
	bounds_val  geometry.Bounds3
	digest_val  inspect.Digest
	initialized bool
	vertices    []geometry.Point3
	indices     []u32
}

// new_mesh validates vertices, triangle index bounds, unit consistency, and sandbox vertex/triangle limits.
pub fn new_mesh(spec MeshSpec, sandbox AssetSandboxPolicy) !Mesh {
	sandbox.validate()!
	_ = spec
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &Mesh) is_valid() bool {
	return m.initialized
}

// id returns a borrowed view of m's identifier.
pub fn (m &Mesh) id() string {
	return m.id_val
}

// unit returns m's physical length Unit.
pub fn (m &Mesh) unit() units.Unit {
	return m.unit_val
}

// vertex_count returns the number of vertices in m.
pub fn (m &Mesh) vertex_count() int {
	return m.vertices.len
}

// triangle_count returns the number of triangles in m.
pub fn (m &Mesh) triangle_count() int {
	return m.indices.len / 3
}

// bounds returns m's axis-aligned 3D bounding box.
pub fn (m &Mesh) bounds() geometry.Bounds3 {
	return m.bounds_val
}

// digest returns m's SHA-256 geometry Digest.
pub fn (m &Mesh) digest() inspect.Digest {
	return m.digest_val
}

// clone returns an independent owned copy of m.
pub fn (m &Mesh) clone() Mesh {
	return Mesh{}
}

// destroy releases owned mesh arrays and strings idempotently under -gc none.
pub fn (mut m Mesh) destroy() {
	if !m.initialized {
		return
	}
	m.initialized = false
	unsafe {
		m.vertices.free()
		m.indices.free()
	}
	if m.id_val != '' {
		unsafe { m.id_val.free() }
	}
	if m.mat_id_val != '' {
		unsafe { m.mat_id_val.free() }
	}
	m = Mesh{}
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

// SceneNode is an owned node entry in a Scene or SceneSnapshot.
// Call destroy() idempotently under -gc none.
pub struct SceneNode {
mut:
	id_val        string
	parent_id_val string
	frame_val     spatial.FrameId
	tr_val        spatial.Transform
	mesh_id_val   string
	asset_id_val  string
	rev_val       state.Revision
	initialized   bool
}

// is_valid reports whether n is initialized and not destroyed.
pub fn (n &SceneNode) is_valid() bool {
	return n.initialized
}

// id returns a borrowed view of n's identifier.
pub fn (n &SceneNode) id() string {
	return n.id_val
}

// parent_id returns a borrowed view of n's parent node identifier (empty for root children).
pub fn (n &SceneNode) parent_id() string {
	return n.parent_id_val
}

// frame returns n's FrameId.
pub fn (n &SceneNode) frame() spatial.FrameId {
	return n.frame_val
}

// local_transform returns n's local spatial.Transform.
pub fn (n &SceneNode) local_transform() spatial.Transform {
	return n.tr_val
}

// revision returns n's last-modified state.Revision.
pub fn (n &SceneNode) revision() state.Revision {
	return n.rev_val
}

// clone returns an independent owned copy of n.
pub fn (n &SceneNode) clone() SceneNode {
	return SceneNode{}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut n SceneNode) destroy() {
	if !n.initialized {
		return
	}
	n.initialized = false
	if n.id_val != '' {
		unsafe { n.id_val.free() }
	}
	if n.parent_id_val != '' {
		unsafe { n.parent_id_val.free() }
	}
	if n.mesh_id_val != '' {
		unsafe { n.mesh_id_val.free() }
	}
	if n.asset_id_val != '' {
		unsafe { n.asset_id_val.free() }
	}
	n = SceneNode{}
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

// SceneSnapshot is an immutable versioned point-in-time snapshot of a Scene preserving coordinate Convention.
// Call destroy() idempotently under -gc none.
pub struct SceneSnapshot {
mut:
	scene_id_val string
	root_val     spatial.FrameId
	unit_val     units.Unit
	conv_val     robotics.Convention
	rev_val      state.Revision
	digest_val   inspect.Digest
	mesh_cnt     int
	asset_cnt    int
	initialized  bool
	nodes        []SceneNode
}

// is_valid reports whether s is initialized and not destroyed.
pub fn (s &SceneSnapshot) is_valid() bool {
	return s.initialized
}

// scene_id returns a borrowed view of s's scene identifier.
pub fn (s &SceneSnapshot) scene_id() string {
	return s.scene_id_val
}

// root_frame returns s's root FrameId.
pub fn (s &SceneSnapshot) root_frame() spatial.FrameId {
	return s.root_val
}

// unit returns s's physical length Unit.
pub fn (s &SceneSnapshot) unit() units.Unit {
	return s.unit_val
}

// convention returns s's physical coordinate-axis Convention.
pub fn (s &SceneSnapshot) convention() robotics.Convention {
	return s.conv_val
}

// revision returns s's monotonic state.Revision.
pub fn (s &SceneSnapshot) revision() state.Revision {
	return s.rev_val
}

// digest returns s's deterministic SHA-256 snapshot Digest.
pub fn (s &SceneSnapshot) digest() inspect.Digest {
	return s.digest_val
}

// node_count returns the number of nodes in s.
pub fn (s &SceneSnapshot) node_count() int {
	return s.nodes.len
}

// node_at returns an owned clone of the SceneNode at index.
pub fn (s &SceneSnapshot) node_at(index int) !SceneNode {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// find_node returns an owned clone of the node matching id, or none if absent.
pub fn (s &SceneSnapshot) find_node(id string) ?SceneNode {
	_ = id
	return none
}

// destroy releases owned nodes and strings idempotently under -gc none.
pub fn (mut s SceneSnapshot) destroy() {
	if !s.initialized {
		return
	}
	s.initialized = false
	for i := 0; i < s.nodes.len; i++ {
		s.nodes[i].destroy()
	}
	unsafe { s.nodes.free() }
	if s.scene_id_val != '' {
		unsafe { s.scene_id_val.free() }
	}
	s = SceneSnapshot{}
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
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether sc is initialized and not destroyed.
pub fn (sc &Scene) is_valid() bool {
	return sc.state != unsafe { nil }
}

// register_asset registers a sandbox-verified AssetRef and advances Scene revision.
pub fn (mut sc Scene) register_asset(asset &AssetRef) !state.Revision {
	_ = asset
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// register_material registers a validated Material and advances Scene revision.
pub fn (mut sc Scene) register_material(mat &Material) !state.Revision {
	_ = mat
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// register_mesh registers a validated Mesh matching Scene unit and advances Scene revision.
pub fn (mut sc Scene) register_mesh(mesh &Mesh) !state.Revision {
	_ = mesh
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// upsert_node inserts or updates a node while rejecting cycles, missing references, and unit mismatches.
pub fn (mut sc Scene) upsert_node(spec SceneNodeSpec) !state.Revision {
	_ = spec
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// remove_node removes node id (rejecting removal if children depend on it) and advances revision.
pub fn (mut sc Scene) remove_node(id string) !state.Revision {
	_ = id
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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

// snapshot captures an immutable digested SceneSnapshot of sc.
pub fn (mut sc Scene) snapshot() !SceneSnapshot {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
