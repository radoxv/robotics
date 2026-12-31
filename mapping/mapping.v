// Module mapping implements the V6 `robotics.mapping` surface: RAM-bounded
// observed spatial representations (OccupancyMap, OccupancyView, MapRef, and
// PointCloud) where .unknown is strictly distinct from .free and zero motion
// planning is performed.
// Layer 1: imports robotics.
module mapping

import base.errors
import collections.spatial as cspatial
import geometry
import geometry.spatial
import inspect
import kernels.units
import math
import memory
import observations.provenance
import observations.quality
import robotics
import state
import sync
import time

// Disjoint stable error codes for module robotics.mapping (220700..220799).
pub const err_invalid_config = 220701
pub const err_uninitialized = 220702
pub const err_invalid_input = 220703
pub const err_out_of_bounds = 220704
pub const err_memory_limit_exceeded = 220705
pub const err_frame_mismatch = 220706
pub const err_unit_mismatch = 220707
pub const err_stale_map = 220708
pub const err_clock_domain_mismatch = 220709
pub const err_limit_exceeded = 220710
pub const err_buffer_too_small = 220711
pub const err_not_implemented = 220799

// performs_motion_planning reports whether robotics.mapping executes operational path planning (always false).
pub fn performs_motion_planning() bool {
	return false
}

// treats_unknown_as_free reports whether unobserved occupancy cells are coerced to free space (always false).
pub fn treats_unknown_as_free() bool {
	return false
}

// CellState classifies observed 2D occupancy strictly separating .unknown from .free.
// Zero value .unset fails closed.
pub enum CellState {
	unset
	unknown
	free
	occupied
}

// OccupancyCounts tallies exact cell-state partition counts (unknown + free + occupied == width * height).
// 0-heap pure value type.
pub struct OccupancyCounts {
pub:
	unknown  int
	free     int
	occupied int
}

// OccupancyGridConfig configures bounded 2D occupancy map geometry, RAM ceiling, freshness, and probability thresholds.
// Zero value fails validate().
pub struct OccupancyGridConfig {
pub:
	map_id             string
	frame              spatial.FrameId
	unit               units.Unit
	width              int
	height             int
	resolution         f64
	origin_x           f64
	origin_y           f64
	max_memory_bytes   u64
	max_age            time.Duration
	occupied_threshold f64
	free_threshold     f64
}

// required_grid_bytes returns exact ABI-accurate payload storage bytes for a width x height OccupancyMap,
// rejecting cell counts exceeding max_int or overflowing u64.
pub fn required_grid_bytes(width int, height int) !u64 {
	if width <= 0 || height <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'occupancy grid dimensions must be positive')
	}
	cells := memory.checked_mul_u64(u64(width), u64(height)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'occupancy grid dimensions overflow')
	}
	if cells > u64(max_int) {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'occupancy grid cell count exceeds max_int')
	}
	per_cell := u64(sizeof(CellState)) + u64(sizeof(f32))
	return memory.checked_mul_u64(cells, per_cell) or {
		errors.destroy_error(err)
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'occupancy grid byte size overflow')
	}
}

// validate enforces positive dimensions, ABI-exact overflow-checked RAM budget, length unit, and 0 < free < 0.5 < occupied < 1.
pub fn (c OccupancyGridConfig) validate() ! {
	if c.map_id == '' || !c.frame.is_valid() || !c.unit.is_valid()
		|| !c.unit.dimension().equals(units.unit_meter().dimension()) || c.width <= 0
		|| c.height <= 0 || !math.is_finite(c.resolution) || c.resolution <= 0.0
		|| !math.is_finite(c.origin_x) || !math.is_finite(c.origin_y) || c.max_memory_bytes == 0
		|| i64(c.max_age) < 0 || !math.is_finite(c.occupied_threshold)
		|| !math.is_finite(c.free_threshold) || c.free_threshold <= 0.0
		|| c.free_threshold >= 0.5 || c.occupied_threshold <= 0.5 || c.occupied_threshold >= 1.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid occupancy grid config')
	}
	req := required_grid_bytes(c.width, c.height)!
	if req > c.max_memory_bytes {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'occupancy grid exceeds max_memory_bytes')
	}
}

// MapRef identifies a versioned, frame-bound spatial map snapshot with SHA-256 digest and RAM footprint.
// Call destroy() idempotently under -gc none.
pub struct MapRef {
mut:
	id_val      string
	rev_val     state.Revision
	frame_val   spatial.FrameId
	unit_val    units.Unit
	updated_val provenance.SampleTime
	max_age_val time.Duration
	digest_val  inspect.Digest
	mem_bytes   u64
	initialized bool
}

// is_valid reports whether r is initialized and not destroyed.
pub fn (r &MapRef) is_valid() bool {
	return r.initialized
}

// map_id returns a borrowed view of r's identifier.
pub fn (r &MapRef) map_id() string {
	return r.id_val
}

// revision returns r's monotonic state.Revision.
pub fn (r &MapRef) revision() state.Revision {
	return r.rev_val
}

// frame returns r's coordinate FrameId.
pub fn (r &MapRef) frame() spatial.FrameId {
	return r.frame_val
}

// unit returns r's physical length Unit.
pub fn (r &MapRef) unit() units.Unit {
	return r.unit_val
}

// updated_at returns r's last update SampleTime.
pub fn (r &MapRef) updated_at() provenance.SampleTime {
	return r.updated_val
}

// digest returns r's SHA-256 Digest.
pub fn (r &MapRef) digest() inspect.Digest {
	return r.digest_val
}

// memory_bytes returns the map's backing memory usage in bytes.
pub fn (r &MapRef) memory_bytes() u64 {
	return r.mem_bytes
}

// is_fresh_at reports whether r is within its max_age at now in the same clock domain.
pub fn (r &MapRef) is_fresh_at(now provenance.SampleTime) !bool {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'map ref is uninitialized')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	if !r.updated_val.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
	age := r.updated_val.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return false
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'map ref updated_at is in the future relative to now')
	}
	return i64(age) <= i64(r.max_age_val)
}

// clone returns an independent owned copy of r.
pub fn (r &MapRef) clone() MapRef {
	if !r.initialized {
		return MapRef{}
	}
	return MapRef{
		id_val:      r.id_val.clone()
		rev_val:     r.rev_val
		frame_val:   r.frame_val
		unit_val:    r.unit_val
		updated_val: r.updated_val
		max_age_val: r.max_age_val
		digest_val:  r.digest_val
		mem_bytes:   r.mem_bytes
		initialized: true
	}
}

// destroy releases owned strings idempotently under -gc none.
pub fn (mut r MapRef) destroy() {
	if !r.initialized {
		return
	}
	r.initialized = false
	if r.id_val != '' {
		unsafe { r.id_val.free() }
	}
	r = MapRef{}
}

// OccupancyView is an immutable point-in-time snapshot of an OccupancyMap.
// Single owner; call destroy() idempotently under -gc none.
pub struct OccupancyView {
mut:
	map_id_val  string
	frame_val   spatial.FrameId
	unit_val    units.Unit
	width_val   int
	height_val  int
	res_val     f64
	origin_x    f64
	origin_y    f64
	rev_val     state.Revision
	updated_val provenance.SampleTime
	max_age_val time.Duration
	digest_val  inspect.Digest
	initialized bool
	cells       []CellState
}

// is_valid reports whether v is initialized and not destroyed.
pub fn (v &OccupancyView) is_valid() bool {
	return v.initialized
}

// width returns v's grid width in cells.
pub fn (v &OccupancyView) width() int {
	return v.width_val
}

// height returns v's grid height in cells.
pub fn (v &OccupancyView) height() int {
	return v.height_val
}

// frame returns v's coordinate FrameId.
pub fn (v &OccupancyView) frame() spatial.FrameId {
	return v.frame_val
}

// unit returns v's physical length Unit.
pub fn (v &OccupancyView) unit() units.Unit {
	return v.unit_val
}

// resolution returns v's cell size in v.unit().
pub fn (v &OccupancyView) resolution() f64 {
	return v.res_val
}

// origin returns v's grid world origin (origin_x, origin_y).
pub fn (v &OccupancyView) origin() (f64, f64) {
	return v.origin_x, v.origin_y
}

// cell_to_world returns the world center (wx, wy) of in-bounds cell (gx, gy).
pub fn (v &OccupancyView) cell_to_world(gx int, gy int) !(f64, f64) {
	if !v.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy view is uninitialized')
	}
	if gx < 0 || gx >= v.width_val || gy < 0 || gy >= v.height_val {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'cell coordinates out of bounds')
	}
	wx := v.origin_x + (f64(gx) + 0.5) * v.res_val
	wy := v.origin_y + (f64(gy) + 0.5) * v.res_val
	if !math.is_finite(wx) || !math.is_finite(wy) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'cell world coordinates overflow f64')
	}
	return wx, wy
}

// revision returns v's state.Revision.
pub fn (v &OccupancyView) revision() state.Revision {
	return v.rev_val
}

// digest returns v's SHA-256 Digest.
pub fn (v &OccupancyView) digest() inspect.Digest {
	return v.digest_val
}

// cell_at returns the CellState at grid coordinates (gx, gy).
pub fn (v &OccupancyView) cell_at(gx int, gy int) !CellState {
	if !v.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy view is uninitialized')
	}
	if gx < 0 || gx >= v.width_val || gy < 0 || gy >= v.height_val {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'cell coordinates out of bounds')
	}
	return v.cells[gy * v.width_val + gx]
}

// world_to_cell converts world coordinates (wx, wy) in v's unit to grid indices (gx, gy).
pub fn (v &OccupancyView) world_to_cell(wx f64, wy f64) !(int, int) {
	if !v.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy view is uninitialized')
	}
	if !math.is_finite(wx) || !math.is_finite(wy) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'world coordinates must be finite')
	}
	if wx < v.origin_x || wy < v.origin_y {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'world coordinates out of grid bounds')
	}
	fx := math.floor((wx - v.origin_x) / v.res_val)
	fy := math.floor((wy - v.origin_y) / v.res_val)
	if !math.is_finite(fx) || !math.is_finite(fy) || fx < 0.0 || fy < 0.0
		|| fx >= f64(v.width_val) || fy >= f64(v.height_val) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'world coordinates out of grid bounds')
	}
	gx := int(fx)
	gy := int(fy)
	if gx < 0 || gx >= v.width_val || gy < 0 || gy >= v.height_val {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'world coordinates out of grid bounds')
	}
	return gx, gy
}

// counts returns the exact OccupancyCounts partition across all width * height cells.
pub fn (v &OccupancyView) counts() OccupancyCounts {
	if !v.initialized {
		return OccupancyCounts{}
	}
	mut unk := 0
	mut fre := 0
	mut occ := 0
	for c in v.cells {
		match c {
			.unknown { unk++ }
			.free { fre++ }
			.occupied { occ++ }
			.unset {}
		}
	}
	return OccupancyCounts{
		unknown:  unk
		free:     fre
		occupied: occ
	}
}

// is_fresh_at reports whether v is within max_age at now in the same clock domain.
pub fn (v &OccupancyView) is_fresh_at(now provenance.SampleTime) !bool {
	if !v.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy view is uninitialized')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	if !v.updated_val.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
	age := v.updated_val.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return false
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'occupancy view updated_at is in the future relative to now')
	}
	return i64(age) <= i64(v.max_age_val)
}

// destroy releases owned cells and strings idempotently under -gc none.
pub fn (mut v OccupancyView) destroy() {
	if !v.initialized {
		return
	}
	v.initialized = false
	unsafe { v.cells.free() }
	if v.map_id_val != '' {
		unsafe { v.map_id_val.free() }
	}
	v = OccupancyView{}
}

// PointCloudConfig bounds PointCloud capacity, RAM ceiling, frame, unit, and freshness.
// Zero value fails validate().
pub struct PointCloudConfig {
pub:
	frame            spatial.FrameId
	unit             units.Unit
	max_points       int
	max_memory_bytes u64
	max_age          time.Duration
	with_intensities bool
}

// validate enforces valid frame, length unit, positive max_points, and overflow-checked RAM budget.
pub fn (c PointCloudConfig) validate() ! {
	if !c.frame.is_valid() || !c.unit.is_valid()
		|| !c.unit.dimension().equals(units.unit_meter().dimension()) || c.max_points <= 0
		|| c.max_memory_bytes == 0 || i64(c.max_age) < 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid point cloud config')
	}
	per_pt := if c.with_intensities { u64(28) } else { u64(24) }
	req := memory.checked_mul_u64(u64(c.max_points), per_pt) or {
		errors.destroy_error(err)
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'point cloud byte size overflow')
	}
	if req > c.max_memory_bytes {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'point cloud exceeds max_memory_bytes')
	}
}

// PointCloud is an owned, RAM-bounded 3D point cloud in a single coordinate frame and physical length unit.
// Single owner; call destroy() idempotently under -gc none.
pub struct PointCloud {
mut:
	frame_val   spatial.FrameId
	unit_val    units.Unit
	obs_at      provenance.SampleTime
	qual_val    quality.Quality
	max_pts     int
	max_age_val time.Duration
	has_int     bool
	mem_bytes   u64
	initialized bool
	xs          []f64
	ys          []f64
	zs          []f64
	intensities []f32
}

fn units_equal_exact(a units.Unit, b units.Unit) bool {
	return a.dimension().equals(b.dimension()) && a.scale() == b.scale()
}

// new_point_cloud allocates a bounded empty PointCloud.
pub fn new_point_cloud(cfg PointCloudConfig, observed_at provenance.SampleTime, qual quality.Quality) !PointCloud {
	cfg.validate()!
	if !observed_at.is_valid() || !qual.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid observed_at or quality for point cloud')
	}
	per_pt := if cfg.with_intensities {
		u64(sizeof(f64) * 3 + sizeof(f32))
	} else {
		u64(sizeof(f64) * 3)
	}
	mem_bytes := u64(cfg.max_points) * per_pt
	mut xs := []f64{cap: cfg.max_points}
	mut ys := []f64{cap: cfg.max_points}
	mut zs := []f64{cap: cfg.max_points}
	unsafe {
		xs.flags.set(.noslices)
		ys.flags.set(.noslices)
		zs.flags.set(.noslices)
	}
	mut intensities := []f32{}
	if cfg.with_intensities {
		intensities = []f32{cap: cfg.max_points}
		unsafe { intensities.flags.set(.noslices) }
	}
	return PointCloud{
		frame_val:   cfg.frame
		unit_val:    cfg.unit
		obs_at:      observed_at
		qual_val:    qual
		max_pts:     cfg.max_points
		max_age_val: cfg.max_age
		has_int:     cfg.with_intensities
		mem_bytes:   mem_bytes
		initialized: true
		xs:          xs
		ys:          ys
		zs:          zs
		intensities: intensities
	}
}

// is_valid reports whether pc is initialized and not destroyed.
pub fn (pc &PointCloud) is_valid() bool {
	return pc.initialized
}

// len returns the current number of points stored in pc.
pub fn (pc &PointCloud) len() int {
	return pc.xs.len
}

// cap returns the maximum point capacity of pc.
pub fn (pc &PointCloud) cap() int {
	return pc.max_pts
}

// frame returns pc's coordinate FrameId.
pub fn (pc &PointCloud) frame() spatial.FrameId {
	return pc.frame_val
}

// unit returns pc's physical length Unit.
pub fn (pc &PointCloud) unit() units.Unit {
	return pc.unit_val
}

// observed_at returns pc's SampleTime.
pub fn (pc &PointCloud) observed_at() provenance.SampleTime {
	return pc.obs_at
}

// quality returns pc's observations.quality.Quality metadata.
pub fn (pc &PointCloud) quality() quality.Quality {
	return pc.qual_val
}

// max_age returns pc's freshness duration policy.
pub fn (pc &PointCloud) max_age() time.Duration {
	return pc.max_age_val
}

// has_intensities reports whether pc stores per-point intensities.
pub fn (pc &PointCloud) has_intensities() bool {
	return pc.has_int
}

// memory_bytes returns pc's reserved RAM footprint in bytes.
pub fn (pc &PointCloud) memory_bytes() u64 {
	return pc.mem_bytes
}

// intensity_at returns the finite intensity at index, failing closed if intensities are disabled.
pub fn (pc &PointCloud) intensity_at(index int) !f32 {
	if !pc.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	if !pc.has_int {
		return errors.new_literal(err_invalid_input, .invalid_input, 'point cloud has no intensities')
	}
	if index < 0 || index >= pc.intensities.len {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'point index out of bounds')
	}
	return pc.intensities[index]
}

// push_point appends a finite 3D point (and intensity when enabled), failing atomically on overflow or NaN.
pub fn (mut pc PointCloud) push_point(x f64, y f64, z f64, intensity f32) ! {
	if !pc.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	if !math.is_finite(x) || !math.is_finite(y) || !math.is_finite(z)
		|| (pc.has_int && !math.is_finite(f64(intensity))) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'point coordinates and intensity must be finite')
	}
	if pc.xs.len >= pc.max_pts {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'point cloud capacity exceeded')
	}
	pc.xs << x
	pc.ys << y
	pc.zs << z
	if pc.has_int {
		pc.intensities << intensity
	}
}

// point_at returns the geometry.Point3 at index.
pub fn (pc &PointCloud) point_at(index int) !geometry.Point3 {
	if !pc.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	if index < 0 || index >= pc.xs.len {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'point index out of bounds')
	}
	return geometry.new_point3(pc.xs[index], pc.ys[index], pc.zs[index], pc.unit_val)!
}

// bounds returns the axis-aligned geometry.Bounds3 enclosing all points in pc.
pub fn (pc &PointCloud) bounds() !geometry.Bounds3 {
	if !pc.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	if pc.xs.len == 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'cannot compute bounds of empty point cloud')
	}
	mut min_x := pc.xs[0]
	mut max_x := pc.xs[0]
	mut min_y := pc.ys[0]
	mut max_y := pc.ys[0]
	mut min_z := pc.zs[0]
	mut max_z := pc.zs[0]
	for i := 1; i < pc.xs.len; i++ {
		if pc.xs[i] < min_x {
			min_x = pc.xs[i]
		}
		if pc.xs[i] > max_x {
			max_x = pc.xs[i]
		}
		if pc.ys[i] < min_y {
			min_y = pc.ys[i]
		}
		if pc.ys[i] > max_y {
			max_y = pc.ys[i]
		}
		if pc.zs[i] < min_z {
			min_z = pc.zs[i]
		}
		if pc.zs[i] > max_z {
			max_z = pc.zs[i]
		}
	}
	return geometry.new_bounds3(min_x, min_y, min_z, max_x, max_y, max_z, pc.unit_val)!
}

// is_fresh_at reports whether pc is within max_age at now in the same clock domain.
pub fn (pc &PointCloud) is_fresh_at(now provenance.SampleTime) !bool {
	if !pc.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	if !pc.obs_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
	age := pc.obs_at.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return false
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'point cloud observed_at is in the future relative to now')
	}
	return i64(age) <= i64(pc.max_age_val)
}

// transform_into transforms all points in pc by tr into dst atomically, returning points written.
pub fn (pc &PointCloud) transform_into(tr spatial.Transform, mut dst PointCloud) !int {
	if !pc.initialized || !dst.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	if !tr.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'transform is invalid')
	}
	if !tr.child_frame().equals(pc.frame_val) || !tr.parent_frame().equals(dst.frame_val) {
		return errors.new_literal(err_frame_mismatch, .conflict, 'transform frames do not match source and destination point clouds')
	}
	if !units_equal_exact(tr.unit(), pc.unit_val) || !units_equal_exact(dst.unit_val, pc.unit_val) {
		return errors.new_literal(err_unit_mismatch, .conflict, 'unit mismatch in point cloud transform')
	}
	n := pc.xs.len
	if dst.cap() < n {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination point cloud capacity too small')
	}
	// A transformed coordinate can overflow even when the input point is valid.
	for i := 0; i < n; i++ {
		pt := geometry.new_point3(pc.xs[i], pc.ys[i], pc.zs[i], pc.unit_val)!
		_ = tr.apply_point(pt, pc.frame_val)!
	}
	for i := 0; i < n; i++ {
		pt := geometry.new_point3(pc.xs[i], pc.ys[i], pc.zs[i], pc.unit_val)!
		tpt := tr.apply_point(pt, pc.frame_val)!
		dst.write_cloud_point(i, CellPoint{
			x:         tpt.x()
			y:         tpt.y()
			z:         tpt.z()
			intensity: if dst.has_int && pc.has_int { pc.intensities[i] } else { f32(0.0) }
		})
	}
	dst.trim_cloud_points(n)
	dst.obs_at = pc.obs_at
	dst.qual_val = pc.qual_val
	return n
}

fn (mut pc PointCloud) write_cloud_point(i int, pt CellPoint) {
	if i < pc.xs.len {
		pc.xs[i] = pt.x
		pc.ys[i] = pt.y
		pc.zs[i] = pt.z
		if pc.has_int {
			pc.intensities[i] = pt.intensity
		}
	} else {
		pc.xs << pt.x
		pc.ys << pt.y
		pc.zs << pt.z
		if pc.has_int {
			pc.intensities << pt.intensity
		}
	}
}

fn (mut pc PointCloud) trim_cloud_points(n int) {
	pc.xs.trim(n)
	pc.ys.trim(n)
	pc.zs.trim(n)
	if pc.has_int {
		pc.intensities.trim(n)
	}
}

// destroy releases owned coordinate buffers idempotently under -gc none.
pub fn (mut pc PointCloud) destroy() {
	if !pc.initialized {
		return
	}
	pc.initialized = false
	unsafe {
		pc.xs.free()
		pc.ys.free()
		pc.zs.free()
		pc.intensities.free()
	}
	pc = PointCloud{}
}

struct OccupancyMapState {
	cfg       OccupancyGridConfig
	mem_bytes u64
mut:
	mtx        sync.Mutex
	rev        state.Revision
	updated_at provenance.SampleTime
	has_time   bool
	cells      []CellState
	log_odds   []f32
}

// OccupancyMap is a mutex-guarded RAM-bounded 2D occupancy grid initialized entirely to .unknown.
// Single owner (heap-stable mutex handle); call destroy() idempotently under -gc none.
pub struct OccupancyMap {
mut:
	state &OccupancyMapState = unsafe { nil }
}

// new_occupancy_map allocates a bounded OccupancyMap with every cell initialized to .unknown.
pub fn new_occupancy_map(cfg OccupancyGridConfig, initial_time provenance.SampleTime) !OccupancyMap {
	cfg.validate()!
	if !initial_time.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid initial_time for occupancy map')
	}
	_ = robotics.version
	mem := required_grid_bytes(cfg.width, cfg.height)!
	total := cfg.width * cfg.height
	mut cells := []CellState{len: total, cap: total, init: CellState.unknown}
	unsafe { cells.flags.set(.noslices) }
	mut log_odds := []f32{len: total, cap: total, init: f32(0.0)}
	unsafe { log_odds.flags.set(.noslices) }
	cloned_cfg := OccupancyGridConfig{
		map_id:             cfg.map_id.clone()
		frame:              cfg.frame
		unit:               cfg.unit
		width:              cfg.width
		height:             cfg.height
		resolution:         cfg.resolution
		origin_x:           cfg.origin_x
		origin_y:           cfg.origin_y
		max_memory_bytes:   cfg.max_memory_bytes
		max_age:            cfg.max_age
		occupied_threshold: cfg.occupied_threshold
		free_threshold:     cfg.free_threshold
	}
	mut st := &OccupancyMapState{
		cfg:        cloned_cfg
		mem_bytes:  mem
		rev:        state.new_revision(1)
		updated_at: initial_time
		has_time:   true
		cells:      cells
		log_odds:   log_odds
	}
	st.mtx.init()
	return OccupancyMap{
		state: st
	}
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &OccupancyMap) is_valid() bool {
	return m.state != unsafe { nil }
}

fn clamp_log_odds(v f64) f64 {
	if v < -20.0 {
		return -20.0
	}
	if v > 20.0 {
		return 20.0
	}
	return v
}

fn classify_log_odds(lo f64, cfg OccupancyGridConfig) CellState {
	p := 1.0 / (1.0 + math.exp(-lo))
	if p >= cfg.occupied_threshold {
		return .occupied
	}
	if p <= cfg.free_threshold {
		return .free
	}
	return .unknown
}

fn compute_map_digest(st &OccupancyMapState) inspect.Digest {
	id_bytes := st.cfg.map_id.bytes()
	defer {
		unsafe { id_bytes.free() }
	}
	total_len := id_bytes.len + 16 + st.cells.len
	mut buf := []u8{cap: total_len}
	unsafe { buf.flags.set(.noslices) }
	defer {
		unsafe { buf.free() }
	}
	for b in id_bytes {
		buf << b
	}
	rev_v := st.rev.value()
	for shift := 0; shift < 8; shift++ {
		buf << u8((rev_v >> (shift * 8)) & 0xff)
	}
	w_u := u32(st.cfg.width)
	h_u := u32(st.cfg.height)
	for shift := 0; shift < 4; shift++ {
		buf << u8((w_u >> (shift * 8)) & 0xff)
	}
	for shift := 0; shift < 4; shift++ {
		buf << u8((h_u >> (shift * 8)) & 0xff)
	}
	for c in st.cells {
		buf << u8(c)
	}
	return inspect.sha256_bytes(buf)
}

// set_cell_state updates cell (gx, gy) to st (rejecting .unset) and advances revision.
pub fn (mut m OccupancyMap) set_cell_state(gx int, gy int, st CellState, at provenance.SampleTime) !state.Revision {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy map is uninitialized')
	}
	if st == .unset {
		return errors.new_literal(err_invalid_input, .invalid_input, 'cell state must not be unset')
	}
	if !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid timestamp')
	}
	m.state.mtx.lock()
	defer {
		m.state.mtx.unlock()
	}
	if gx < 0 || gx >= m.state.cfg.width || gy < 0 || gy >= m.state.cfg.height {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'cell coordinates out of bounds')
	}
	if m.state.has_time && !m.state.updated_at.same_domain(at) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
	next_rev := m.state.rev.next()!
	idx := gy * m.state.cfg.width + gx
	occ := m.state.cfg.occupied_threshold
	fre := m.state.cfg.free_threshold
	m.state.cells[idx] = st
	m.state.log_odds[idx] = match st {
		.unset { f32(0.0) }
		.unknown { f32(0.0) }
		.free { f32(clamp_log_odds(math.log(fre / (1.0 - fre)) - 1.0)) }
		.occupied { f32(clamp_log_odds(math.log(occ / (1.0 - occ)) + 1.0)) }
	}
	m.state.rev = next_rev
	m.state.updated_at = at
	m.state.has_time = true
	return m.state.rev
}

// update_cell_log_odds applies a finite log-odds delta to cell (gx, gy) and updates its thresholded CellState.
pub fn (mut m OccupancyMap) update_cell_log_odds(gx int, gy int, delta f32, at provenance.SampleTime) !CellState {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy map is uninitialized')
	}
	if !math.is_finite(f64(delta)) || !at.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'log-odds delta must be finite and timestamp valid')
	}
	m.state.mtx.lock()
	defer {
		m.state.mtx.unlock()
	}
	if gx < 0 || gx >= m.state.cfg.width || gy < 0 || gy >= m.state.cfg.height {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'cell coordinates out of bounds')
	}
	if m.state.has_time && !m.state.updated_at.same_domain(at) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
	next_rev := m.state.rev.next()!
	idx := gy * m.state.cfg.width + gx
	lo := clamp_log_odds(f64(m.state.log_odds[idx]) + f64(delta))
	m.state.log_odds[idx] = f32(lo)
	new_st := classify_log_odds(lo, m.state.cfg)
	m.state.cells[idx] = new_st
	m.state.rev = next_rev
	m.state.updated_at = at
	m.state.has_time = true
	return new_st
}

// integrate_point_cloud marks in-bounds points from cloud as occupied after verifying frame, unit, and freshness.
pub fn (mut m OccupancyMap) integrate_point_cloud(cloud &PointCloud, now provenance.SampleTime) !int {
	if m.state == unsafe { nil } || cloud == unsafe { nil } || !cloud.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy map or point cloud is uninitialized')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	if !cloud.frame_val.equals(m.state.cfg.frame) {
		return errors.new_literal(err_frame_mismatch, .conflict, 'point cloud frame mismatches occupancy map frame')
	}
	if !units_equal_exact(cloud.unit_val, m.state.cfg.unit) {
		return errors.new_literal(err_unit_mismatch, .conflict, 'point cloud unit mismatches occupancy map unit')
	}
	if !cloud.obs_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'point cloud clock domain mismatch')
	}
	fresh := cloud.is_fresh_at(now)!
	if !fresh {
		return errors.new_literal(err_stale_map, .timeout, 'point cloud is stale')
	}
	m.state.mtx.lock()
	defer {
		m.state.mtx.unlock()
	}
	if m.state.has_time && !m.state.updated_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'occupancy map clock domain mismatch')
	}
	next_rev := m.state.rev.next()!
	mut updated := 0
	for i := 0; i < cloud.xs.len; i++ {
		if cloud.xs[i] < m.state.cfg.origin_x || cloud.ys[i] < m.state.cfg.origin_y {
			continue
		}
		fx := math.floor((cloud.xs[i] - m.state.cfg.origin_x) / m.state.cfg.resolution)
		fy := math.floor((cloud.ys[i] - m.state.cfg.origin_y) / m.state.cfg.resolution)
		if !math.is_finite(fx) || !math.is_finite(fy) || fx < 0.0 || fy < 0.0
			|| fx >= f64(m.state.cfg.width) || fy >= f64(m.state.cfg.height) {
			continue
		}
		gx := int(fx)
		gy := int(fy)
		if gx < 0 || gx >= m.state.cfg.width || gy < 0 || gy >= m.state.cfg.height {
			continue
		}
		idx := gy * m.state.cfg.width + gx
		lo := clamp_log_odds(f64(m.state.log_odds[idx]) + 2.0)
		m.state.log_odds[idx] = f32(lo)
		m.state.cells[idx] = classify_log_odds(lo, m.state.cfg)
		updated++
	}
	m.state.rev = next_rev
	m.state.updated_at = now
	m.state.has_time = true
	return updated
}

// morton_key computes the 2D Morton Z-order spatial key for in-bounds cell (gx, gy) via collections.spatial.
pub fn (mut m OccupancyMap) morton_key(gx int, gy int) !u64 {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy map is uninitialized')
	}
	m.state.mtx.lock()
	defer {
		m.state.mtx.unlock()
	}
	if gx < 0 || gx >= m.state.cfg.width || gy < 0 || gy >= m.state.cfg.height {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'cell coordinates out of bounds')
	}
	return cspatial.morton2(u32(gx), u32(gy))
}

// map_ref returns an owned MapRef summary of m's current revision and digest.
pub fn (mut m OccupancyMap) map_ref() !MapRef {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy map is uninitialized')
	}
	m.state.mtx.lock()
	defer {
		m.state.mtx.unlock()
	}
	digest := compute_map_digest(m.state)
	return MapRef{
		id_val:      m.state.cfg.map_id.clone()
		rev_val:     m.state.rev
		frame_val:   m.state.cfg.frame
		unit_val:    m.state.cfg.unit
		updated_val: m.state.updated_at
		max_age_val: m.state.cfg.max_age
		digest_val:  digest
		mem_bytes:   m.state.mem_bytes
		initialized: true
	}
}

// snapshot captures an immutable OccupancyView of m, verifying freshness at now.
pub fn (mut m OccupancyMap) snapshot(now provenance.SampleTime) !OccupancyView {
	if m.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'occupancy map is uninitialized')
	}
	if !now.is_valid() {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid now timestamp')
	}
	m.state.mtx.lock()
	defer {
		m.state.mtx.unlock()
	}
	if !m.state.updated_at.same_domain(now) {
		return errors.new_literal(err_clock_domain_mismatch, .conflict, 'clock domain mismatch')
	}
	age := m.state.updated_at.age_at(now) or {
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == provenance.err_overflow {
			return errors.new_literal(err_stale_map, .timeout, 'occupancy map is stale')
		}
		return errors.new_literal(err_invalid_input, .invalid_input, 'occupancy map updated_at is in the future relative to now')
	}
	if i64(age) > i64(m.state.cfg.max_age) {
		return errors.new_literal(err_stale_map, .timeout, 'occupancy map is stale')
	}
	mut cells_copy := []CellState{len: m.state.cells.len, cap: m.state.cells.len}
	unsafe { cells_copy.flags.set(.noslices) }
	for i := 0; i < m.state.cells.len; i++ {
		cells_copy[i] = m.state.cells[i]
	}
	digest := compute_map_digest(m.state)
	return OccupancyView{
		map_id_val:  m.state.cfg.map_id.clone()
		frame_val:   m.state.cfg.frame
		unit_val:    m.state.cfg.unit
		width_val:   m.state.cfg.width
		height_val:  m.state.cfg.height
		res_val:     m.state.cfg.resolution
		origin_x:    m.state.cfg.origin_x
		origin_y:    m.state.cfg.origin_y
		rev_val:     m.state.rev
		updated_val: m.state.updated_at
		max_age_val: m.state.cfg.max_age
		digest_val:  digest
		initialized: true
		cells:       cells_copy
	}
}

fn destroy_occupancy_map_state(mut st OccupancyMapState) {
	unsafe {
		st.cells.free()
		st.log_odds.free()
	}
	if st.cfg.map_id != '' {
		unsafe { st.cfg.map_id.free() }
	}
	st.mtx.destroy()
}

// destroy releases grid buffers, owned config strings, mutex, and heap state idempotently under -gc none.
pub fn (mut m OccupancyMap) destroy() {
	if m.state == unsafe { nil } {
		return
	}
	m.state.mtx.lock()
	m.state.mtx.unlock()
	destroy_occupancy_map_state(mut m.state)
	unsafe { free(m.state) }
	m.state = unsafe { nil }
}
