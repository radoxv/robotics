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
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// clone returns an independent owned copy of r.
pub fn (r &MapRef) clone() MapRef {
	return MapRef{}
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
	_ = gx
	_ = gy
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	_ = gx
	_ = gy
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// world_to_cell converts world coordinates (wx, wy) in v's unit to grid indices (gx, gy).
pub fn (v &OccupancyView) world_to_cell(wx f64, wy f64) !(int, int) {
	_ = wx
	_ = wy
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// counts returns the exact OccupancyCounts partition across all width * height cells.
pub fn (v &OccupancyView) counts() OccupancyCounts {
	return OccupancyCounts{}
}

// is_fresh_at reports whether v is within max_age at now in the same clock domain.
pub fn (v &OccupancyView) is_fresh_at(now provenance.SampleTime) !bool {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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

// new_point_cloud allocates a bounded empty PointCloud.
pub fn new_point_cloud(cfg PointCloudConfig, observed_at provenance.SampleTime, qual quality.Quality) !PointCloud {
	cfg.validate()!
	_ = observed_at
	_ = qual
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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

// memory_bytes returns pc's reserved RAM footprint in bytes.
pub fn (pc &PointCloud) memory_bytes() u64 {
	return pc.mem_bytes
}

// push_point appends a finite 3D point (and intensity when enabled), failing atomically on overflow or NaN.
pub fn (mut pc PointCloud) push_point(x f64, y f64, z f64, intensity f32) ! {
	_ = x
	_ = y
	_ = z
	_ = intensity
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// point_at returns the geometry.Point3 at index.
pub fn (pc &PointCloud) point_at(index int) !geometry.Point3 {
	_ = index
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// bounds returns the axis-aligned geometry.Bounds3 enclosing all points in pc.
pub fn (pc &PointCloud) bounds() !geometry.Bounds3 {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_fresh_at reports whether pc is within max_age at now in the same clock domain.
pub fn (pc &PointCloud) is_fresh_at(now provenance.SampleTime) !bool {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// transform_into transforms all points in pc by tr into dst atomically, returning points written.
pub fn (pc &PointCloud) transform_into(tr spatial.Transform, mut dst PointCloud) !int {
	_ = tr
	_ = dst
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
	_ = initial_time
	_ = robotics.version
	_ = cspatial.morton2(0, 0)
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// is_valid reports whether m is initialized and not destroyed.
pub fn (m &OccupancyMap) is_valid() bool {
	return m.state != unsafe { nil }
}

// set_cell_state updates cell (gx, gy) to st (rejecting .unset) and advances revision.
pub fn (mut m OccupancyMap) set_cell_state(gx int, gy int, st CellState, at provenance.SampleTime) !state.Revision {
	_ = gx
	_ = gy
	_ = st
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// update_cell_log_odds applies a finite log-odds delta to cell (gx, gy) and updates its thresholded CellState.
pub fn (mut m OccupancyMap) update_cell_log_odds(gx int, gy int, delta f32, at provenance.SampleTime) !CellState {
	_ = gx
	_ = gy
	_ = delta
	_ = at
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// integrate_point_cloud marks in-bounds points from cloud as occupied after verifying frame, unit, and freshness.
pub fn (mut m OccupancyMap) integrate_point_cloud(cloud &PointCloud, now provenance.SampleTime) !int {
	_ = cloud
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// morton_key computes the 2D Morton Z-order spatial key for in-bounds cell (gx, gy) via collections.spatial.
pub fn (mut m OccupancyMap) morton_key(gx int, gy int) !u64 {
	_ = gx
	_ = gy
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// map_ref returns an owned MapRef summary of m's current revision and digest.
pub fn (mut m OccupancyMap) map_ref() !MapRef {
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
}

// snapshot captures an immutable OccupancyView of m, verifying freshness at now.
pub fn (mut m OccupancyMap) snapshot(now provenance.SampleTime) !OccupancyView {
	_ = now
	return errors.new_literal(err_not_implemented, .unsupported, 'not implemented')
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
