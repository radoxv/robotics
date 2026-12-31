// Deterministic 3D voxel-grid centroid downsampling for PointCloud.
// Uses IEEE-754 binary64 math.floor(c / resolution) voxel indexing (never
// truncation toward zero, with negative subnormal-underflow handling), rejects
// non-finite or precision-losing coordinates before float-to-i64 casts,
// enforces explicit max_voxels and ABI payload max_memory_bytes ceilings before
// allocation, orders voxels canonically by (vx, vy, vz) and points within each
// voxel canonically by (x, y, z, intensity) for bit-exact permutation
// invariance, and computes compensated Neumaier centroids clamped to each
// cell's observed [min, max] span so every centroid stays inside its own voxel.
module mapping

import base.errors
import math
import memory

// Maximum exact integer voxel coordinate where adjacent unit steps remain
// distinct in IEEE-754 binary64 (2^53 - 1). Strictly inside [-2^62, 2^62)
// and [-2^63, 2^63) prior to float-to-i64 casts.
const max_exact_voxel_index_f64 = 9007199254740991.0
const max_voxel_table_entries = 268435456
const voxel_list_end = u32(0xffffffff)
const voxel_span_scale_threshold = 1e290
// Exact power-of-two scaling (2^-40 / 2^40) for extreme coordinate spans (> 1e290):
// shifts only the binary64 exponent (0 ULP rounding) and leaves >= 256x headroom
// below max_f64 even for count = 2^32 - 2 terms at max_f64.
const voxel_pow2_scale_down = 1.0 / 1099511627776.0
const voxel_pow2_scale_up = 1099511627776.0
const voxel_reseed_probe_threshold = 128
const voxel_max_reseeds = 4

// VoxelDownsampleConfig configures deterministic 3D voxel-grid centroid downsampling.
// max_memory_bytes bounds ABI payload storage bytes (excluding V runtime/allocator
// headers, matching PointCloudConfig.max_memory_bytes and OccupancyGridConfig.max_memory_bytes):
// peak temporary workspace + output PointCloud payload for voxel_downsample, or
// incremental temporary workspace payload for voxel_downsample_into.
// Zero value fails validate().
pub struct VoxelDownsampleConfig {
pub:
	resolution       f64
	max_voxels       int
	max_memory_bytes u64
}

// validate enforces finite positive resolution, positive max_voxels, and non-zero max_memory_bytes.
pub fn (c VoxelDownsampleConfig) validate() ! {
	if !math.is_finite(c.resolution) || c.resolution <= 0.0 || c.max_voxels <= 0
		|| c.max_memory_bytes == 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid voxel downsample config')
	}
}

struct VoxelBucket {
	vx i64
	vy i64
	vz i64
mut:
	head  u32
	count u32
}

struct CellPoint {
	x         f64
	y         f64
	z         f64
	intensity f32
}

struct VoxelWorkspace {
mut:
	next_pt        []u32
	voxels         []VoxelBucket
	ht_slots       []u32
	v_count        int
	max_cell_count int
	next_bytes     u64
	voxels_bytes   u64
	ht_bytes       u64
	hash_seed      u64
	reseed_count   int
}

fn (mut ws VoxelWorkspace) free_ht() {
	if ws.ht_slots.len > 0 || ws.ht_slots.cap > 0 {
		unsafe { ws.ht_slots.free() }
		ws.ht_slots = []u32{}
	}
	ws.ht_bytes = 0
}

fn (mut ws VoxelWorkspace) destroy() {
	ws.free_ht()
	if ws.voxels.len > 0 || ws.voxels.cap > 0 {
		unsafe { ws.voxels.free() }
		ws.voxels = []VoxelBucket{}
	}
	if ws.next_pt.len > 0 || ws.next_pt.cap > 0 {
		unsafe { ws.next_pt.free() }
		ws.next_pt = []u32{}
	}
	ws.v_count = 0
	ws.max_cell_count = 0
	ws.next_bytes = 0
	ws.voxels_bytes = 0
	ws.hash_seed = 0
	ws.reseed_count = 0
}

fn voxel_checked_mul(a u64, b u64) !u64 {
	return memory.checked_mul_u64(a, b) or {
		errors.destroy_error(err)
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'voxel memory byte size overflow')
	}
}

fn voxel_checked_add(a u64, b u64) !u64 {
	return memory.checked_add_u64(a, b) or {
		errors.destroy_error(err)
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'voxel memory byte size overflow')
	}
}

// Guard each individual array allocation against target int allocator bounds
// (with 64-byte headroom for V's managed array header on both 32-bit and 64-bit targets).
fn voxel_checked_alloc_bytes(count int, elem_size u64) !u64 {
	if count < 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'negative voxel allocation length')
	}
	bytes := voxel_checked_mul(u64(count), elem_size)!
	max_alloc := u64(max_int) - u64(64)
	if bytes > max_alloc {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'voxel array allocation exceeds target int limit')
	}
	return bytes
}

fn voxel_check_budget(bytes u64, limit u64) ! {
	if bytes > limit {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'voxel downsample exceeds max_memory_bytes')
	}
}

fn voxel_next_pow2_cap(min_slots int) !int {
	if min_slots <= 0 {
		return errors.new_literal(err_invalid_input, .invalid_input, 'invalid voxel table size')
	}
	max_slots := max_voxel_table_entries * 2
	if min_slots > max_slots {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'voxel hash table size exceeds limit')
	}
	mut cap := 4
	for cap < min_slots {
		if cap > max_slots / 2 {
			return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'voxel hash table size exceeds limit')
		}
		cap *= 2
	}
	return cap
}

fn voxel_point_bytes(with_intensities bool) u64 {
	return if with_intensities {
		u64(sizeof(f64) * 3 + sizeof(f32))
	} else {
		u64(sizeof(f64) * 3)
	}
}

// required_voxel_memory_bytes returns a conservative ABI-accurate payload upper
// bound in bytes (excluding V runtime/allocator headers, matching required_grid_bytes
// and PointCloudConfig.max_memory_bytes) covering peak temporary workspace and
// output PointCloud payload for voxel_downsample over point_count points capped
// at max_voxels distinct voxels.
pub fn required_voxel_memory_bytes(point_count int, max_voxels int, with_intensities bool) !u64 {
	if point_count < 0 || max_voxels <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid point_count or max_voxels')
	}
	per_pt := voxel_point_bytes(with_intensities)
	if point_count == 0 {
		return per_pt
	}
	if u64(point_count) >= u64(voxel_list_end) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'point count exceeds voxel indexer limit')
	}
	eff_v := if point_count < max_voxels { point_count } else { max_voxels }
	if eff_v > max_voxel_table_entries {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'max_voxels exceeds hash table limit')
	}
	next_bytes := voxel_checked_alloc_bytes(point_count, u64(sizeof(u32)))!
	mut b_cap := if eff_v < 64 { eff_v } else { 64 }
	mut ht_cap := voxel_next_pow2_cap(b_cap * 2)!
	mut b_bytes := voxel_checked_alloc_bytes(b_cap, u64(sizeof(VoxelBucket)))!
	mut ht_bytes := voxel_checked_alloc_bytes(ht_cap, u64(sizeof(u32)))!
	mut peak := voxel_checked_add(voxel_checked_add(next_bytes, b_bytes)!, ht_bytes)!

	need_ht := voxel_next_pow2_cap(eff_v * 2)!
	for b_cap < eff_v || ht_cap < need_ht {
		if b_cap < eff_v && (u64(b_cap) * 2 <= u64(ht_cap) || ht_cap >= need_ht) {
			new_b_cap := if b_cap > eff_v / 2 { eff_v } else { b_cap * 2 }
			new_b_bytes := voxel_checked_alloc_bytes(new_b_cap, u64(sizeof(VoxelBucket)))!
			grow_peak := voxel_checked_add(voxel_checked_add(next_bytes, voxel_checked_add(b_bytes,
				new_b_bytes)!)!, ht_bytes)!
			if grow_peak > peak {
				peak = grow_peak
			}
			b_cap = new_b_cap
			b_bytes = new_b_bytes
		} else {
			new_ht_cap := ht_cap * 2
			new_ht_bytes := voxel_checked_alloc_bytes(new_ht_cap, u64(sizeof(u32)))!
			rehash_peak := voxel_checked_add(voxel_checked_add(next_bytes, b_bytes)!,
				voxel_checked_add(ht_bytes, new_ht_bytes)!)!
			if rehash_peak > peak {
				peak = rehash_peak
			}
			ht_cap = new_ht_cap
			ht_bytes = new_ht_bytes
		}
	}

	cell_bytes := if point_count >= 3 {
		voxel_checked_alloc_bytes(point_count, u64(sizeof(CellPoint)))!
	} else {
		u64(0)
	}
	_ = voxel_checked_alloc_bytes(eff_v, u64(sizeof(f64)))!
	out_bytes := voxel_checked_mul(u64(eff_v), per_pt)!
	pass2 := voxel_checked_add(voxel_checked_add(voxel_checked_add(next_bytes, b_bytes)!,
		cell_bytes)!, out_bytes)!
	if pass2 > peak {
		peak = pass2
	}
	return peak
}

fn canonical_f64(v f64) f64 {
	return if v == 0.0 { 0.0 } else { v }
}

fn canonical_f32(v f32) f32 {
	return if v == f32(0.0) { f32(0.0) } else { v }
}

fn voxel_coord_1d(c f64, res f64) !i64 {
	if !math.is_finite(c) {
		return errors.new_literal(err_invalid_input, .invalid_input, 'point coordinate must be finite')
	}
	q := c / res
	if !math.is_finite(q) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'voxel coordinate quotient overflows f64')
	}
	// Strictly negative values whose quotient underflows to -0.0 belong to voxel -1.
	if c < 0.0 && q == 0.0 {
		return i64(-1)
	}
	f := math.floor(q)
	if !math.is_finite(f) || f < -max_exact_voxel_index_f64 || f > max_exact_voxel_index_f64 {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'voxel coordinate exceeds exact i64 precision range')
	}
	return i64(f)
}

fn splitmix64(x u64) u64 {
	mut z := x + u64(0x9e3779b97f4a7c15)
	z = (z ^ (z >> 30)) * u64(0xbf58476d1ce4e5b9)
	z = (z ^ (z >> 27)) * u64(0x94d049bb133111eb)
	return z ^ (z >> 31)
}

fn hash_voxel_key(vx i64, vy i64, vz i64, seed u64) u64 {
	mut h := splitmix64(u64(vx) ^ seed)
	h = splitmix64(h ^ u64(vy))
	return splitmix64(h ^ u64(vz))
}

fn (mut ws VoxelWorkspace) grow_buckets(max_possible int, mem_limit u64) ! {
	old_cap := ws.voxels.len
	new_cap := if old_cap > max_possible / 2 { max_possible } else { old_cap * 2 }
	new_bytes := voxel_checked_alloc_bytes(new_cap, u64(sizeof(VoxelBucket)))!
	peak := voxel_checked_add(voxel_checked_add(ws.next_bytes, voxel_checked_add(ws.voxels_bytes,
		new_bytes)!)!, ws.ht_bytes)!
	voxel_check_budget(peak, mem_limit)!
	mut grown := []VoxelBucket{len: new_cap, cap: new_cap}
	unsafe { grown.flags.set(.noslices) }
	for i := 0; i < ws.v_count; i++ {
		grown[i] = ws.voxels[i]
	}
	unsafe { ws.voxels.free() }
	ws.voxels = grown
	ws.voxels_bytes = new_bytes
}

fn (mut ws VoxelWorkspace) rehash_ht(new_cap int, new_seed u64, mem_limit u64) ! {
	new_bytes := voxel_checked_alloc_bytes(new_cap, u64(sizeof(u32)))!
	peak := voxel_checked_add(voxel_checked_add(ws.next_bytes, ws.voxels_bytes)!, voxel_checked_add(ws.ht_bytes,
		new_bytes)!)!
	voxel_check_budget(peak, mem_limit)!
	mut new_ht := []u32{len: new_cap, cap: new_cap}
	unsafe { new_ht.flags.set(.noslices) }
	mask := u64(new_cap - 1)
	for i := 0; i < ws.v_count; i++ {
		b := ws.voxels[i]
		mut pos := int(hash_voxel_key(b.vx, b.vy, b.vz, new_seed) & mask)
		for new_ht[pos] != 0 {
			pos = (pos + 1) & int(mask)
		}
		new_ht[pos] = u32(i + 1)
	}
	unsafe { ws.ht_slots.free() }
	ws.ht_slots = new_ht
	ws.ht_bytes = new_bytes
	ws.hash_seed = new_seed
}

fn (mut ws VoxelWorkspace) grow_ht(mem_limit u64) ! {
	old_cap := ws.ht_slots.len
	max_slots := max_voxel_table_entries * 2
	if old_cap > max_slots / 2 {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'voxel hash table size exceeds limit')
	}
	ws.rehash_ht(old_cap * 2, ws.hash_seed, mem_limit)!
}

fn (mut ws VoxelWorkspace) try_reseed_ht(mem_limit u64) {
	if ws.reseed_count >= voxel_max_reseeds || ws.ht_slots.len == 0 {
		return
	}
	next_seed := splitmix64(ws.hash_seed ^ u64(ws.v_count) ^ u64(ws.reseed_count + 1))
	ws.rehash_ht(ws.ht_slots.len, next_seed, mem_limit) or {
		errors.destroy_error(err)
		return
	}
	ws.reseed_count++
}

fn (mut ws VoxelWorkspace) build_groups(src &PointCloud, cfg VoxelDownsampleConfig) ! {
	n := src.xs.len
	if u64(n) >= u64(voxel_list_end) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'point count exceeds voxel indexer limit')
	}
	max_possible := if n < cfg.max_voxels { n } else { cfg.max_voxels }
	if max_possible > max_voxel_table_entries {
		return errors.new_literal(err_memory_limit_exceeded, .limit_exceeded, 'max_voxels exceeds hash table limit')
	}
	init_b_cap := if max_possible < 64 { max_possible } else { 64 }
	init_ht_cap := voxel_next_pow2_cap(init_b_cap * 2)!
	next_bytes := voxel_checked_alloc_bytes(n, u64(sizeof(u32)))!
	voxels_bytes := voxel_checked_alloc_bytes(init_b_cap, u64(sizeof(VoxelBucket)))!
	ht_bytes := voxel_checked_alloc_bytes(init_ht_cap, u64(sizeof(u32)))!
	init_total := voxel_checked_add(voxel_checked_add(next_bytes, voxels_bytes)!, ht_bytes)!
	voxel_check_budget(init_total, cfg.max_memory_bytes)!

	mut ok := false
	defer {
		if !ok {
			ws.destroy()
		}
	}
	ws.next_pt = []u32{len: n, cap: n}
	ws.voxels = []VoxelBucket{len: init_b_cap, cap: init_b_cap}
	ws.ht_slots = []u32{len: init_ht_cap, cap: init_ht_cap}
	unsafe {
		ws.next_pt.flags.set(.noslices)
		ws.voxels.flags.set(.noslices)
		ws.ht_slots.flags.set(.noslices)
	}
	ws.next_bytes = next_bytes
	ws.voxels_bytes = voxels_bytes
	ws.ht_bytes = ht_bytes
	// Per-call seed derived from stack/heap address + cardinality; output remains
	// 100% deterministic because voxels are sorted canonically after grouping.
	ws.hash_seed = splitmix64(u64(voidptr(&ws)) ^ u64(n))

	res := cfg.resolution
	has_int := src.has_int
	for i := 0; i < n; i++ {
		if has_int && !math.is_finite(f64(src.intensities[i])) {
			return errors.new_literal(err_invalid_input, .invalid_input, 'point intensity must be finite')
		}
		vx := voxel_coord_1d(src.xs[i], res)!
		vy := voxel_coord_1d(src.ys[i], res)!
		vz := voxel_coord_1d(src.zs[i], res)!

		mut h := hash_voxel_key(vx, vy, vz, ws.hash_seed)
		mut mask := u64(ws.ht_slots.len - 1)
		mut pos := int(h & mask)
		mut found := -1
		mut probes := 0
		for {
			slot := ws.ht_slots[pos]
			if slot == 0 {
				break
			}
			bi := int(slot - 1)
			b := ws.voxels[bi]
			if b.vx == vx && b.vy == vy && b.vz == vz {
				found = bi
				break
			}
			pos = (pos + 1) & int(mask)
			probes++
		}
		if found >= 0 {
			ws.next_pt[i] = ws.voxels[found].head
			ws.voxels[found].head = u32(i)
			ws.voxels[found].count++
			c := int(ws.voxels[found].count)
			if c > ws.max_cell_count {
				ws.max_cell_count = c
			}
			if probes > voxel_reseed_probe_threshold {
				ws.try_reseed_ht(cfg.max_memory_bytes)
			}
		} else {
			if ws.v_count >= cfg.max_voxels {
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'distinct voxel count exceeds max_voxels')
			}
			if ws.v_count >= ws.voxels.len {
				ws.grow_buckets(max_possible, cfg.max_memory_bytes)!
			}
			mut need_relocate := false
			if u64(ws.v_count + 1) * 2 > u64(ws.ht_slots.len) {
				ws.grow_ht(cfg.max_memory_bytes)!
				need_relocate = true
			} else if probes > voxel_reseed_probe_threshold {
				prev_seed := ws.hash_seed
				ws.try_reseed_ht(cfg.max_memory_bytes)
				if ws.hash_seed != prev_seed {
					need_relocate = true
				}
			}
			if need_relocate {
				h = hash_voxel_key(vx, vy, vz, ws.hash_seed)
				mask = u64(ws.ht_slots.len - 1)
				pos = int(h & mask)
				for ws.ht_slots[pos] != 0 {
					pos = (pos + 1) & int(mask)
				}
			}
			bi := ws.v_count
			ws.voxels[bi] = VoxelBucket{
				vx:    vx
				vy:    vy
				vz:    vz
				head:  u32(i)
				count: u32(1)
			}
			ws.next_pt[i] = voxel_list_end
			ws.ht_slots[pos] = u32(bi + 1)
			ws.v_count++
			if ws.max_cell_count < 1 {
				ws.max_cell_count = 1
			}
		}
	}
	ws.free_ht()
	ok = true
}

fn voxel_bucket_less(a VoxelBucket, b VoxelBucket) bool {
	if a.vx != b.vx {
		return a.vx < b.vx
	}
	if a.vy != b.vy {
		return a.vy < b.vy
	}
	return a.vz < b.vz
}

fn insertion_sort_voxels(mut voxels []VoxelBucket, lo int, hi int) {
	for i := lo + 1; i <= hi; i++ {
		key := voxels[i]
		mut j := i - 1
		for j >= lo && voxel_bucket_less(key, voxels[j]) {
			voxels[j + 1] = voxels[j]
			j--
		}
		voxels[j + 1] = key
	}
}

fn sift_down_voxels(mut voxels []VoxelBucket, lo int, n int, start int) {
	mut root := start
	for {
		child := root * 2 + 1
		if child >= n {
			break
		}
		mut swap_i := root
		if voxel_bucket_less(voxels[lo + swap_i], voxels[lo + child]) {
			swap_i = child
		}
		if child + 1 < n && voxel_bucket_less(voxels[lo + swap_i], voxels[lo + child + 1]) {
			swap_i = child + 1
		}
		if swap_i == root {
			break
		}
		tmp := voxels[lo + root]
		voxels[lo + root] = voxels[lo + swap_i]
		voxels[lo + swap_i] = tmp
		root = swap_i
	}
}

fn heapsort_voxels(mut voxels []VoxelBucket, lo int, hi int) {
	n := hi - lo + 1
	if n <= 1 {
		return
	}
	for start := (n - 2) / 2; start >= 0; start-- {
		sift_down_voxels(mut voxels, lo, n, start)
	}
	for end := n - 1; end > 0; end-- {
		tmp := voxels[lo]
		voxels[lo] = voxels[lo + end]
		voxels[lo + end] = tmp
		sift_down_voxels(mut voxels, lo, end, 0)
	}
}

fn introsort_voxels(mut voxels []VoxelBucket, lo_in int, hi_in int, depth_in int) {
	mut lo := lo_in
	mut hi := hi_in
	mut depth := depth_in
	for hi - lo >= 16 {
		if depth <= 0 {
			heapsort_voxels(mut voxels, lo, hi)
			return
		}
		depth--
		mid := lo + (hi - lo) / 2
		if voxel_bucket_less(voxels[mid], voxels[lo]) {
			t := voxels[lo]
			voxels[lo] = voxels[mid]
			voxels[mid] = t
		}
		if voxel_bucket_less(voxels[hi], voxels[lo]) {
			t := voxels[lo]
			voxels[lo] = voxels[hi]
			voxels[hi] = t
		}
		if voxel_bucket_less(voxels[hi], voxels[mid]) {
			t := voxels[mid]
			voxels[mid] = voxels[hi]
			voxels[hi] = t
		}
		pivot := voxels[mid]
		mut i := lo
		mut j := hi
		for {
			for voxel_bucket_less(voxels[i], pivot) {
				i++
			}
			for voxel_bucket_less(pivot, voxels[j]) {
				j--
			}
			if i >= j {
				break
			}
			t := voxels[i]
			voxels[i] = voxels[j]
			voxels[j] = t
			i++
			j--
		}
		if j - lo < hi - (j + 1) {
			introsort_voxels(mut voxels, lo, j, depth)
			lo = j + 1
		} else {
			introsort_voxels(mut voxels, j + 1, hi, depth)
			hi = j
		}
	}
	insertion_sort_voxels(mut voxels, lo, hi)
}

fn floor_log2_x2(n int) int {
	mut d := 0
	mut v := n
	for v > 1 {
		v /= 2
		d++
	}
	return d * 2
}

fn sort_voxels_in_place(mut voxels []VoxelBucket, v_count int) {
	if v_count <= 1 {
		return
	}
	introsort_voxels(mut voxels, 0, v_count - 1, floor_log2_x2(v_count))
}

fn cell_point_less(a CellPoint, b CellPoint, has_int bool) bool {
	if a.x != b.x {
		return a.x < b.x
	}
	if a.y != b.y {
		return a.y < b.y
	}
	if a.z != b.z {
		return a.z < b.z
	}
	if has_int && a.intensity != b.intensity {
		return a.intensity < b.intensity
	}
	return false
}

fn insertion_sort_points(mut pts []CellPoint, lo int, hi int, has_int bool) {
	for i := lo + 1; i <= hi; i++ {
		key := pts[i]
		mut j := i - 1
		for j >= lo && cell_point_less(key, pts[j], has_int) {
			pts[j + 1] = pts[j]
			j--
		}
		pts[j + 1] = key
	}
}

fn sift_down_points(mut pts []CellPoint, lo int, n int, start int, has_int bool) {
	mut root := start
	for {
		child := root * 2 + 1
		if child >= n {
			break
		}
		mut swap_i := root
		if cell_point_less(pts[lo + swap_i], pts[lo + child], has_int) {
			swap_i = child
		}
		if child + 1 < n && cell_point_less(pts[lo + swap_i], pts[lo + child + 1], has_int) {
			swap_i = child + 1
		}
		if swap_i == root {
			break
		}
		tmp := pts[lo + root]
		pts[lo + root] = pts[lo + swap_i]
		pts[lo + swap_i] = tmp
		root = swap_i
	}
}

fn heapsort_points(mut pts []CellPoint, lo int, hi int, has_int bool) {
	n := hi - lo + 1
	if n <= 1 {
		return
	}
	for start := (n - 2) / 2; start >= 0; start-- {
		sift_down_points(mut pts, lo, n, start, has_int)
	}
	for end := n - 1; end > 0; end-- {
		tmp := pts[lo]
		pts[lo] = pts[lo + end]
		pts[lo + end] = tmp
		sift_down_points(mut pts, lo, end, 0, has_int)
	}
}

fn introsort_points(mut pts []CellPoint, lo_in int, hi_in int, depth_in int, has_int bool) {
	mut lo := lo_in
	mut hi := hi_in
	mut depth := depth_in
	for hi - lo >= 16 {
		if depth <= 0 {
			heapsort_points(mut pts, lo, hi, has_int)
			return
		}
		depth--
		mid := lo + (hi - lo) / 2
		if cell_point_less(pts[mid], pts[lo], has_int) {
			t := pts[lo]
			pts[lo] = pts[mid]
			pts[mid] = t
		}
		if cell_point_less(pts[hi], pts[lo], has_int) {
			t := pts[lo]
			pts[lo] = pts[hi]
			pts[hi] = t
		}
		if cell_point_less(pts[hi], pts[mid], has_int) {
			t := pts[mid]
			pts[mid] = pts[hi]
			pts[hi] = t
		}
		pivot := pts[mid]
		mut i := lo
		mut j := hi
		for {
			for cell_point_less(pts[i], pivot, has_int) {
				i++
			}
			for cell_point_less(pivot, pts[j], has_int) {
				j--
			}
			if i >= j {
				break
			}
			t := pts[i]
			pts[i] = pts[j]
			pts[j] = t
			i++
			j--
		}
		if j - lo < hi - (j + 1) {
			introsort_points(mut pts, lo, j, depth, has_int)
			lo = j + 1
		} else {
			introsort_points(mut pts, j + 1, hi, depth, has_int)
			hi = j
		}
	}
	insertion_sort_points(mut pts, lo, hi, has_int)
}

fn sort_cell_points(mut pts []CellPoint, count int, has_int bool) {
	if count <= 1 {
		return
	}
	introsort_points(mut pts, 0, count - 1, floor_log2_x2(count), has_int)
}

fn neumaier_add(sum f64, comp f64, v f64) (f64, f64) {
	t := sum + v
	mut c := comp
	if math.abs(sum) >= math.abs(v) {
		c += (sum - t) + v
	} else {
		c += (v - t) + sum
	}
	return t, c
}

fn clamp_canonical_f64(mean f64, min_v f64, max_v f64) f64 {
	mut m := if math.is_finite(mean) { mean } else { min_v }
	if m < min_v {
		m = min_v
	} else if m > max_v {
		m = max_v
	}
	return canonical_f64(m)
}

fn reduce_cell_centroid(pts []CellPoint, count int, has_int bool) (f64, f64, f64, f32) {
	min_x := pts[0].x
	max_x := pts[count - 1].x
	mut min_y := pts[0].y
	mut max_y := min_y
	mut min_z := pts[0].z
	mut max_z := min_z
	mut min_i := if has_int { f64(pts[0].intensity) } else { 0.0 }
	mut max_i := min_i
	for j := 1; j < count; j++ {
		py := pts[j].y
		if py < min_y {
			min_y = py
		}
		if py > max_y {
			max_y = py
		}
		pz := pts[j].z
		if pz < min_z {
			min_z = pz
		}
		if pz > max_z {
			max_z = pz
		}
		if has_int {
			pi := f64(pts[j].intensity)
			if pi < min_i {
				min_i = pi
			}
			if pi > max_i {
				max_i = pi
			}
		}
	}
	scale_x := (max_x - min_x) > voxel_span_scale_threshold
	scale_y := (max_y - min_y) > voxel_span_scale_threshold
	scale_z := (max_z - min_z) > voxel_span_scale_threshold
	mut sx := 0.0
	mut cx_comp := 0.0
	mut sy := 0.0
	mut cy_comp := 0.0
	mut sz := 0.0
	mut cz_comp := 0.0
	mut si := 0.0
	mut ci_comp := 0.0
	for j := 0; j < count; j++ {
		if min_x != max_x {
			dx := if scale_x {
				(pts[j].x - min_x) * voxel_pow2_scale_down
			} else {
				pts[j].x - min_x
			}
			sx, cx_comp = neumaier_add(sx, cx_comp, dx)
		}
		if min_y != max_y {
			dy := if scale_y {
				(pts[j].y - min_y) * voxel_pow2_scale_down
			} else {
				pts[j].y - min_y
			}
			sy, cy_comp = neumaier_add(sy, cy_comp, dy)
		}
		if min_z != max_z {
			dz := if scale_z {
				(pts[j].z - min_z) * voxel_pow2_scale_down
			} else {
				pts[j].z - min_z
			}
			sz, cz_comp = neumaier_add(sz, cz_comp, dz)
		}
		if has_int && min_i != max_i {
			// Accumulate original f32 intensities directly in f64 (unshifted) so
			// mixed-sign cancellations like [-2^100, 1.0, +2^100] preserve the exact
			// residual in Neumaier compensation; count * max_f32 << max_f64.
			si, ci_comp = neumaier_add(si, ci_comp, f64(pts[j].intensity))
		}
	}
	fcount := f64(count)
	rx := if min_x == max_x {
		min_x
	} else if scale_x {
		clamp_canonical_f64(min_x + ((sx + cx_comp) / fcount) * voxel_pow2_scale_up, min_x,
			max_x)
	} else {
		clamp_canonical_f64(min_x + (sx + cx_comp) / fcount, min_x, max_x)
	}
	ry := if min_y == max_y {
		min_y
	} else if scale_y {
		clamp_canonical_f64(min_y + ((sy + cy_comp) / fcount) * voxel_pow2_scale_up, min_y,
			max_y)
	} else {
		clamp_canonical_f64(min_y + (sy + cy_comp) / fcount, min_y, max_y)
	}
	rz := if min_z == max_z {
		min_z
	} else if scale_z {
		clamp_canonical_f64(min_z + ((sz + cz_comp) / fcount) * voxel_pow2_scale_up, min_z,
			max_z)
	} else {
		clamp_canonical_f64(min_z + (sz + cz_comp) / fcount, min_z, max_z)
	}
	mut ri := f32(0.0)
	if has_int {
		if min_i == max_i {
			ri = canonical_f32(f32(min_i))
		} else {
			mi := clamp_canonical_f64((si + ci_comp) / fcount, min_i, max_i)
			ri = canonical_f32(f32(mi))
		}
	}
	return rx, ry, rz, ri
}

fn reduce_pair_coord(a f64, b f64) f64 {
	ca := canonical_f64(a)
	cb := canonical_f64(b)
	if ca == cb {
		return ca
	}
	min_v := if ca < cb { ca } else { cb }
	max_v := if ca < cb { cb } else { ca }
	return clamp_canonical_f64(min_v + (max_v - min_v) * 0.5, min_v, max_v)
}

fn reduce_pair_intensity(a f32, b f32) f32 {
	ca := f64(canonical_f32(a))
	cb := f64(canonical_f32(b))
	if ca == cb {
		return canonical_f32(f32(ca))
	}
	min_v := if ca < cb { ca } else { cb }
	max_v := if ca < cb { cb } else { ca }
	mean := clamp_canonical_f64((ca + cb) * 0.5, min_v, max_v)
	return canonical_f32(f32(mean))
}

fn cloud_point(src &PointCloud, i int) CellPoint {
	return CellPoint{
		x:         src.xs[i]
		y:         src.ys[i]
		z:         src.zs[i]
		intensity: if src.has_int { src.intensities[i] } else { f32(0.0) }
	}
}

fn canonical_cloud_point(src &PointCloud, i int) CellPoint {
	point := cloud_point(src, i)
	return CellPoint{
		x:         canonical_f64(point.x)
		y:         canonical_f64(point.y)
		z:         canonical_f64(point.z)
		intensity: canonical_f32(point.intensity)
	}
}

fn voxel_centroid(src &PointCloud, ws &VoxelWorkspace, k int, mut cell_pts []CellPoint) CellPoint {
	has_int := src.has_int
	b := ws.voxels[k]
	count := int(b.count)
	if count == 1 {
		return canonical_cloud_point(src, int(b.head))
	}
	if count == 2 {
		p0 := cloud_point(src, int(b.head))
		p1 := cloud_point(src, int(ws.next_pt[b.head]))
		return CellPoint{
			x:         reduce_pair_coord(p0.x, p1.x)
			y:         reduce_pair_coord(p0.y, p1.y)
			z:         reduce_pair_coord(p0.z, p1.z)
			intensity: reduce_pair_intensity(p0.intensity, p1.intensity)
		}
	}
	mut cur := b.head
	mut filled := 0
	for cur != voxel_list_end {
		cell_pts[filled] = canonical_cloud_point(src, int(cur))
		filled++
		cur = ws.next_pt[cur]
	}
	sort_cell_points(mut cell_pts, count, has_int)
	rx, ry, rz, ri := reduce_cell_centroid(cell_pts, count, has_int)
	return CellPoint{
		x:         rx
		y:         ry
		z:         rz
		intensity: ri
	}
}

fn emit_centroids(src &PointCloud, ws &VoxelWorkspace, mut cell_pts []CellPoint, mut out_xs []f64, mut out_ys []f64, mut out_zs []f64, mut out_ints []f32) {
	for k := 0; k < ws.v_count; k++ {
		center := voxel_centroid(src, ws, k, mut cell_pts)
		out_xs[k] = center.x
		out_ys[k] = center.y
		out_zs[k] = center.z
		if src.has_int {
			out_ints[k] = center.intensity
		}
	}
}

fn write_cloud_centroids(src &PointCloud, mut dst PointCloud, mut ws VoxelWorkspace, mut cell_pts []CellPoint) {
	aliased := src.xs.data == dst.xs.data
	for k := 0; k < ws.v_count; k++ {
		center := voxel_centroid(src, &ws, k, mut cell_pts)
		// Voxel member sets are disjoint, so writing at the head cannot spoil
		// an unread voxel even when the two clouds are the same.
		destination := if aliased { int(ws.voxels[k].head) } else { k }
		dst.write_cloud_point(destination, center)
	}
	if aliased {
		// The membership lists are no longer needed. Reuse their storage to track
		// each centroid's current slot while moving the outputs into canonical order.
		for i := 0; i < ws.next_pt.len; i++ {
			ws.next_pt[i] = voxel_list_end
		}
		for k := 0; k < ws.v_count; k++ {
			ws.next_pt[ws.voxels[k].head] = u32(k)
		}
		for k := 0; k < ws.v_count; k++ {
			head := int(ws.voxels[k].head)
			if head != k {
				center := cloud_point(&dst, head)
				dst.write_cloud_point(head, cloud_point(&dst, k))
				dst.write_cloud_point(k, center)
				displaced := ws.next_pt[k]
				if displaced != voxel_list_end {
					ws.voxels[displaced].head = u32(head)
				}
				ws.next_pt[head] = displaced
				ws.next_pt[k] = u32(k)
			}
		}
	}
	dst.trim_cloud_points(ws.v_count)
}

// voxel_downsample returns a new RAM-bounded PointCloud containing one centroid
// per occupied 3D voxel under IEEE-754 binary64 (floor(x/res), floor(y/res),
// floor(z/res)), ordered canonically by (vx, vy, vz) and bit-exact invariant to
// input point permutation. Preserves frame, unit, observed_at, quality, max_age,
// and intensity presence. Enforces cfg.max_memory_bytes on peak ABI payload
// bytes (workspace + output PointCloud, excluding V runtime/allocator headers).
// Single owner; call destroy() idempotently under -gc none.
pub fn voxel_downsample(src &PointCloud, cfg VoxelDownsampleConfig) !PointCloud {
	if src == unsafe { nil } || !src.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	cfg.validate()!
	per_pt := voxel_point_bytes(src.has_int)
	if src.xs.len == 0 {
		voxel_check_budget(per_pt, cfg.max_memory_bytes)!
		return new_point_cloud(PointCloudConfig{
			frame:            src.frame_val
			unit:             src.unit_val
			max_points:       1
			max_memory_bytes: cfg.max_memory_bytes
			max_age:          src.max_age_val
			with_intensities: src.has_int
		}, src.obs_at, src.qual_val)!
	}

	mut ws := VoxelWorkspace{}
	defer {
		ws.destroy()
	}
	ws.build_groups(src, cfg)!

	v_count := ws.v_count
	cell_bytes := if ws.max_cell_count >= 3 {
		voxel_checked_alloc_bytes(ws.max_cell_count, u64(sizeof(CellPoint)))!
	} else {
		u64(0)
	}
	_ = voxel_checked_alloc_bytes(v_count, u64(sizeof(f64)))!
	out_bytes := voxel_checked_mul(u64(v_count), per_pt)!
	live_ws := voxel_checked_add(ws.next_bytes, ws.voxels_bytes)!
	pass2_total := voxel_checked_add(voxel_checked_add(live_ws, cell_bytes)!, out_bytes)!
	voxel_check_budget(pass2_total, cfg.max_memory_bytes)!

	sort_voxels_in_place(mut ws.voxels, v_count)

	mut cell_pts := []CellPoint{}
	if ws.max_cell_count >= 3 {
		cell_pts = []CellPoint{len: ws.max_cell_count, cap: ws.max_cell_count}
		unsafe { cell_pts.flags.set(.noslices) }
	}
	defer {
		unsafe { cell_pts.free() }
	}

	mut out_xs := []f64{len: v_count, cap: v_count}
	mut out_ys := []f64{len: v_count, cap: v_count}
	mut out_zs := []f64{len: v_count, cap: v_count}
	unsafe {
		out_xs.flags.set(.noslices)
		out_ys.flags.set(.noslices)
		out_zs.flags.set(.noslices)
	}
	mut out_ints := []f32{}
	if src.has_int {
		out_ints = []f32{len: v_count, cap: v_count}
		unsafe { out_ints.flags.set(.noslices) }
	}

	emit_centroids(src, &ws, mut cell_pts, mut out_xs, mut out_ys, mut out_zs, mut out_ints)

	return PointCloud{
		frame_val:   src.frame_val
		unit_val:    src.unit_val
		obs_at:      src.obs_at
		qual_val:    src.qual_val
		max_pts:     v_count
		max_age_val: src.max_age_val
		has_int:     src.has_int
		mem_bytes:   out_bytes
		initialized: true
		xs:          out_xs
		ys:          out_ys
		zs:          out_zs
		intensities: out_ints
	}
}

// voxel_downsample_into downsamples src into caller-owned dst atomically, returning
// the number of voxel centroids written. Self-aliasing (src == &dst) is supported.
// Updates dst's observed_at and quality from src while preserving dst's caller-configured
// max_age freshness policy (consistent with PointCloud.transform_into).
// cfg.max_memory_bytes bounds incremental temporary workspace ABI payload bytes
// (empty src allocates 0 temporary bytes); existing src/dst storage is not charged.
// Leaves dst completely untouched on any error.
pub fn voxel_downsample_into(src &PointCloud, mut dst PointCloud, cfg VoxelDownsampleConfig) !int {
	if src == unsafe { nil } || !src.initialized || !dst.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'point cloud is uninitialized')
	}
	cfg.validate()!
	if !dst.frame_val.equals(src.frame_val) {
		return errors.new_literal(err_frame_mismatch, .conflict, 'point cloud frame mismatch in voxel downsample')
	}
	if !units_equal_exact(dst.unit_val, src.unit_val) {
		return errors.new_literal(err_unit_mismatch, .conflict, 'point cloud unit mismatch in voxel downsample')
	}
	if dst.has_int != src.has_int {
		return errors.new_literal(err_invalid_input, .invalid_input, 'point cloud intensity mode mismatch in voxel downsample')
	}
	if src.xs.len == 0 {
		dst.xs.clear()
		dst.ys.clear()
		dst.zs.clear()
		if dst.has_int {
			dst.intensities.clear()
		}
		dst.obs_at = src.obs_at
		dst.qual_val = src.qual_val
		return 0
	}

	mut ws := VoxelWorkspace{}
	defer {
		ws.destroy()
	}
	ws.build_groups(src, cfg)!

	v_count := ws.v_count
	if dst.cap() < v_count {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination point cloud capacity too small')
	}
	per_pt := voxel_point_bytes(src.has_int)
	cell_bytes := if ws.max_cell_count >= 3 {
		voxel_checked_alloc_bytes(ws.max_cell_count, u64(sizeof(CellPoint)))!
	} else {
		u64(0)
	}
	_ = voxel_checked_alloc_bytes(v_count, u64(sizeof(f64)))!
	// Preserve the existing memory-budget acceptance boundary for callers.
	tmp_bytes := voxel_checked_mul(u64(v_count), per_pt)!
	live_ws := voxel_checked_add(ws.next_bytes, ws.voxels_bytes)!
	pass2_total := voxel_checked_add(voxel_checked_add(live_ws, cell_bytes)!, tmp_bytes)!
	voxel_check_budget(pass2_total, cfg.max_memory_bytes)!

	sort_voxels_in_place(mut ws.voxels, v_count)

	mut stack := [16]CellPoint{}
	if ws.max_cell_count <= stack.len {
		// Borrow stack storage without V's mutable fixed-array heap promotion.
		mut cell_pts := []CellPoint{}
		unsafe {
			cell_pts.data = voidptr(stack)
			cell_pts.len = ws.max_cell_count
			cell_pts.cap = ws.max_cell_count
			cell_pts.flags = .nofree | .nogrow
		}
		write_cloud_centroids(src, mut dst, mut ws, mut cell_pts)
	} else {
		// vlint:allow(mem-into-direct-alloc): Canonical reduction must sort a whole voxel's points without mutating the source or overwriting unread aliased input.
		mut cell_pts := []CellPoint{len: ws.max_cell_count}
		defer {
			unsafe { cell_pts.free() }
		}
		write_cloud_centroids(src, mut dst, mut ws, mut cell_pts)
	}
	dst.obs_at = src.obs_at
	dst.qual_val = src.qual_val
	return v_count
}
