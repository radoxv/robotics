module mapping

import base.clock
import geometry
import geometry.spatial
import kernels.units
import math
import observations.provenance
import observations.quality
import robotics
import time

struct Lcg {
mut:
	s u64
}

fn (mut l Lcg) next() u64 {
	l.s = l.s * 6364136223846793005 + 1442695040888963407
	return l.s
}

fn (mut l Lcg) unit() f64 {
	v := l.next() >> 11
	return f64(v) / f64(u64(1) << 53)
}

fn make_t0() !provenance.SampleTime {
	mut mc := &clock.ManualClock{}
	unsafe {
		*mc = clock.new_manual_clock(clock.from_v_time(time.unix(1700000000), .manual)!,
			1_000_000)!
	}
	t0 := provenance.from_instant(mc.monotonic_now()!)!
	mc.destroy()
	unsafe { free(mc) }
	return t0
}

fn test_law_cell_conservation_and_point_cloud_round_trip() ! {
	t0 := make_t0()!
	f_map := robotics.new_frame_id('map')!
	f_sensor := robotics.new_frame_id('sensor')!

	w := 8
	h := 6
	req := required_grid_bytes(w, h)!
	cfg := OccupancyGridConfig{
		map_id:             'law-grid'
		frame:              f_map
		unit:               units.unit_meter()
		width:              w
		height:             h
		resolution:         0.25
		origin_x:           0.0
		origin_y:           0.0
		max_memory_bytes:   req
		max_age:            time.second
		occupied_threshold: 0.65
		free_threshold:     0.35
	}
	mut om := &OccupancyMap{}
	unsafe {
		*om = new_occupancy_map(cfg, t0)!
	}
	defer {
		om.destroy()
		unsafe { free(om) }
	}

	mut lcg := Lcg{
		s: u64(0x5eed2207)
	}
	for step := 0; step < 30; step++ {
		gx := int(lcg.next() % u64(w))
		gy := int(lcg.next() % u64(h))
		delta := f32(-3.0 + 6.0 * lcg.unit())
		om.update_cell_log_odds(gx, gy, delta, t0)!
		mut snap := &OccupancyView{}
		unsafe {
			*snap = om.snapshot(t0)!
		}
		c := snap.counts()
		assert c.unknown + c.free + c.occupied == w * h
		snap.destroy()
		unsafe { free(snap) }
	}

	// PointCloud rigid transform round-trip law: T^-1(T(p)) == p.
	pc_cfg_s := PointCloudConfig{
		frame:            f_sensor
		unit:             units.unit_meter()
		max_points:       16
		max_memory_bytes: 1024
		max_age:          time.second
		with_intensities: false
	}
	pc_cfg_m := PointCloudConfig{
		frame:            f_map
		unit:             units.unit_meter()
		max_points:       16
		max_memory_bytes: 1024
		max_age:          time.second
		with_intensities: false
	}
	mut pc_s := &PointCloud{}
	mut pc_m := &PointCloud{}
	mut pc_rt := &PointCloud{}
	unsafe {
		*pc_s = new_point_cloud(pc_cfg_s, t0, quality.valid())!
		*pc_m = new_point_cloud(pc_cfg_m, t0, quality.valid())!
		*pc_rt = new_point_cloud(pc_cfg_s, t0, quality.valid())!
	}
	defer {
		pc_s.destroy()
		pc_m.destroy()
		pc_rt.destroy()
		unsafe {
			free(pc_s)
			free(pc_m)
			free(pc_rt)
		}
	}
	for i := 0; i < 10; i++ {
		pc_s.push_point(-5.0 + 10.0 * lcg.unit(), -5.0 + 10.0 * lcg.unit(), -5.0 +
			10.0 * lcg.unit(), 0.0)!
	}

	q := spatial.quaternion_from_euler(0.3, -0.4, 1.1, .zyx_intrinsic)!
	tr := spatial.new_transform(f_map, f_sensor, geometry.new_point3(1.5, -2.25, 0.75,
		units.unit_meter())!, q)!
	tr_inv := tr.inverse()!
	pc_s.transform_into(tr, mut pc_m)!
	pc_m.transform_into(tr_inv, mut pc_rt)!

	assert pc_rt.len() == pc_s.len()
	for i := 0; i < pc_s.len(); i++ {
		p0 := pc_s.point_at(i)!
		p1 := pc_rt.point_at(i)!
		assert math.abs(p0.x() - p1.x()) < 1e-10
		assert math.abs(p0.y() - p1.y()) < 1e-10
		assert math.abs(p0.z() - p1.z()) < 1e-10
	}
}

struct OraclePoint {
	vx        i64
	vy        i64
	vz        i64
	x         f64
	y         f64
	z         f64
	intensity f32
}

struct OracleVoxel {
	vx        i64
	vy        i64
	vz        i64
	cx        f64
	cy        f64
	cz        f64
	intensity f32
	count     int
}

fn oracle_floor_idx(c f64, res f64) i64 {
	q := c / res
	if c < 0.0 && q == 0.0 {
		return i64(-1)
	}
	return i64(math.floor(q))
}

fn oracle_pt_less(a OraclePoint, b OraclePoint) bool {
	if a.vx != b.vx {
		return a.vx < b.vx
	}
	if a.vy != b.vy {
		return a.vy < b.vy
	}
	if a.vz != b.vz {
		return a.vz < b.vz
	}
	if a.x != b.x {
		return a.x < b.x
	}
	if a.y != b.y {
		return a.y < b.y
	}
	if a.z != b.z {
		return a.z < b.z
	}
	return a.intensity < b.intensity
}

fn oracle_neumaier(sum f64, comp f64, v f64) (f64, f64) {
	t := sum + v
	mut c := comp
	if math.abs(sum) >= math.abs(v) {
		c += (sum - t) + v
	} else {
		c += (v - t) + sum
	}
	return t, c
}

fn oracle_hypot3(dx f64, dy f64, dz f64) f64 {
	ax := math.abs(dx)
	ay := math.abs(dy)
	az := math.abs(dz)
	m := math.max(ax, math.max(ay, az))
	if m == 0.0 {
		return 0.0
	}
	sx := ax / m
	sy := ay / m
	sz := az / m
	return m * math.sqrt(sx * sx + sy * sy + sz * sz)
}

// Independent reference O(N^2) insertion-sort + compensated-group oracle (shares zero
// production logic with mapping/voxel.v).
fn oracle_voxel_downsample(xs []f64, ys []f64, zs []f64, ints []f32, has_int bool, res f64) []OracleVoxel {
	n := xs.len
	if n == 0 {
		return []OracleVoxel{}
	}
	mut pts := []OraclePoint{len: n, cap: n}
	unsafe { pts.flags.set(.noslices) }
	defer {
		unsafe { pts.free() }
	}
	for i := 0; i < n; i++ {
		cx := if xs[i] == 0.0 { 0.0 } else { xs[i] }
		cy := if ys[i] == 0.0 { 0.0 } else { ys[i] }
		cz := if zs[i] == 0.0 { 0.0 } else { zs[i] }
		ci := if has_int {
			if ints[i] == f32(0.0) { f32(0.0) } else { ints[i] }
		} else {
			f32(0.0)
		}
		pts[i] = OraclePoint{
			vx:        oracle_floor_idx(cx, res)
			vy:        oracle_floor_idx(cy, res)
			vz:        oracle_floor_idx(cz, res)
			x:         cx
			y:         cy
			z:         cz
			intensity: ci
		}
	}
	// Plain insertion sort for complete independence from Introsort.
	for i := 1; i < n; i++ {
		key := pts[i]
		mut j := i - 1
		for j >= 0 && oracle_pt_less(key, pts[j]) {
			pts[j + 1] = pts[j]
			j--
		}
		pts[j + 1] = key
	}

	mut out := []OracleVoxel{cap: n}
	unsafe { out.flags.set(.noslices) }
	scale_down := 1.0 / 1099511627776.0
	scale_up := 1099511627776.0
	mut i := 0
	for i < n {
		vx := pts[i].vx
		vy := pts[i].vy
		vz := pts[i].vz
		mut j := i + 1
		for j < n && pts[j].vx == vx && pts[j].vy == vy && pts[j].vz == vz {
			j++
		}
		k := j - i
		mut min_x := pts[i].x
		mut max_x := pts[i].x
		mut min_y := pts[i].y
		mut max_y := pts[i].y
		mut min_z := pts[i].z
		mut max_z := pts[i].z
		mut min_i := if has_int { f64(pts[i].intensity) } else { 0.0 }
		mut max_i := min_i
		for p := i + 1; p < j; p++ {
			if pts[p].x < min_x {
				min_x = pts[p].x
			}
			if pts[p].x > max_x {
				max_x = pts[p].x
			}
			if pts[p].y < min_y {
				min_y = pts[p].y
			}
			if pts[p].y > max_y {
				max_y = pts[p].y
			}
			if pts[p].z < min_z {
				min_z = pts[p].z
			}
			if pts[p].z > max_z {
				max_z = pts[p].z
			}
			if has_int {
				iv := f64(pts[p].intensity)
				if iv < min_i {
					min_i = iv
				}
				if iv > max_i {
					max_i = iv
				}
			}
		}
		sc_x := (max_x - min_x) > 1e290
		sc_y := (max_y - min_y) > 1e290
		sc_z := (max_z - min_z) > 1e290
		mut sx := 0.0
		mut cx_c := 0.0
		mut sy := 0.0
		mut cy_c := 0.0
		mut sz := 0.0
		mut cz_c := 0.0
		mut si := 0.0
		mut ci_c := 0.0
		for p := i; p < j; p++ {
			dx := if sc_x { (pts[p].x - min_x) * scale_down } else { pts[p].x - min_x }
			dy := if sc_y { (pts[p].y - min_y) * scale_down } else { pts[p].y - min_y }
			dz := if sc_z { (pts[p].z - min_z) * scale_down } else { pts[p].z - min_z }
			sx, cx_c = oracle_neumaier(sx, cx_c, dx)
			sy, cy_c = oracle_neumaier(sy, cy_c, dy)
			sz, cz_c = oracle_neumaier(sz, cz_c, dz)
			if has_int {
				si, ci_c = oracle_neumaier(si, ci_c, f64(pts[p].intensity))
			}
		}
		mut cx := if min_x == max_x {
			min_x
		} else if sc_x {
			min_x + ((sx + cx_c) / f64(k)) * scale_up
		} else {
			min_x + (sx + cx_c) / f64(k)
		}
		mut cy := if min_y == max_y {
			min_y
		} else if sc_y {
			min_y + ((sy + cy_c) / f64(k)) * scale_up
		} else {
			min_y + (sy + cy_c) / f64(k)
		}
		mut cz := if min_z == max_z {
			min_z
		} else if sc_z {
			min_z + ((sz + cz_c) / f64(k)) * scale_up
		} else {
			min_z + (sz + cz_c) / f64(k)
		}
		if cx < min_x {
			cx = min_x
		} else if cx > max_x {
			cx = max_x
		}
		if cy < min_y {
			cy = min_y
		} else if cy > max_y {
			cy = max_y
		}
		if cz < min_z {
			cz = min_z
		} else if cz > max_z {
			cz = max_z
		}
		mut ci := f32(0.0)
		if has_int {
			if min_i == max_i {
				ci = f32(min_i)
			} else {
				mut mi := (si + ci_c) / f64(k)
				if mi < min_i {
					mi = min_i
				} else if mi > max_i {
					mi = max_i
				}
				ci = f32(mi)
			}
		}
		out << OracleVoxel{
			vx:        vx
			vy:        vy
			vz:        vz
			cx:        if cx == 0.0 { 0.0 } else { cx }
			cy:        if cy == 0.0 { 0.0 } else { cy }
			cz:        if cz == 0.0 { 0.0 } else { cz }
			intensity: if ci == f32(0.0) { f32(0.0) } else { ci }
			count:     k
		}
		i = j
	}
	return out
}

fn verify_cloud_against_oracle(t0 provenance.SampleTime, f_map spatial.FrameId, xs []f64, ys []f64, zs []f64, ints []f32, has_int bool, res f64, mut lcg Lcg) ! {
	n := xs.len
	cap_pts := if n > 0 { n } else { 1 }
	mem_pc := u64(cap_pts) * u64(32) + u64(64)
	pc_cfg := PointCloudConfig{
		frame:            f_map
		unit:             units.unit_meter()
		max_points:       cap_pts
		max_memory_bytes: mem_pc
		max_age:          time.second
		with_intensities: has_int
	}
	mut pc := &PointCloud{}
	unsafe {
		*pc = new_point_cloud(pc_cfg, t0, quality.valid())!
	}
	defer {
		pc.destroy()
		unsafe { free(pc) }
	}
	for i := 0; i < n; i++ {
		iv := if has_int { ints[i] } else { f32(0.0) }
		pc.push_point(xs[i], ys[i], zs[i], iv)!
	}

	req := required_voxel_memory_bytes(n, cap_pts, has_int)!
	vcfg := VoxelDownsampleConfig{
		resolution:       res
		max_voxels:       cap_pts
		max_memory_bytes: req
	}
	mut out0 := &PointCloud{}
	unsafe {
		*out0 = voxel_downsample(pc, vcfg)!
	}
	defer {
		out0.destroy()
		unsafe { free(out0) }
	}

	// Verify voxel_downsample_into produces bit-exact identical output.
	mut dst := &PointCloud{}
	unsafe {
		*dst = new_point_cloud(pc_cfg, t0, quality.valid())!
	}
	defer {
		dst.destroy()
		unsafe { free(dst) }
	}
	written := voxel_downsample_into(pc, mut dst, vcfg)!
	assert written == out0.len()
	for k := 0; k < out0.len(); k++ {
		assert math.f64_bits(dst.xs[k]) == math.f64_bits(out0.xs[k])
		assert math.f64_bits(dst.ys[k]) == math.f64_bits(out0.ys[k])
		assert math.f64_bits(dst.zs[k]) == math.f64_bits(out0.zs[k])
		if has_int {
			assert math.f32_bits(dst.intensities[k]) == math.f32_bits(out0.intensities[k])
		}
	}

	// Compare against independent differential oracle.
	ref := oracle_voxel_downsample(xs, ys, zs, ints, has_int, res)
	defer {
		unsafe { ref.free() }
	}
	assert out0.len() == ref.len
	coord_tol := 1e-12 * math.max(res, 1e-12)
	mut prev_vx := i64(0)
	mut prev_vy := i64(0)
	mut prev_vz := i64(0)
	for k := 0; k < ref.len; k++ {
		p := out0.point_at(k)!
		assert math.abs(p.x() - ref[k].cx) <= coord_tol
		assert math.abs(p.y() - ref[k].cy) <= coord_tol
		assert math.abs(p.z() - ref[k].cz) <= coord_tol
		if has_int {
			assert math.abs(f64(out0.intensity_at(k)!) - f64(ref[k].intensity)) <= 1e-5 * math.max(1.0,
				math.abs(f64(ref[k].intensity)))
		}
		// Geometric invariant 1: every emitted centroid falls strictly inside its own voxel cell.
		ovx := oracle_floor_idx(p.x(), res)
		ovy := oracle_floor_idx(p.y(), res)
		ovz := oracle_floor_idx(p.z(), res)
		assert ovx == ref[k].vx && ovy == ref[k].vy && ovz == ref[k].vz
		// Strict canonical ascending (vx, vy, vz) order verified directly on emitted output.
		if k > 0 {
			assert prev_vx < ovx || (prev_vx == ovx && prev_vy < ovy)
				|| (prev_vx == ovx && prev_vy == ovy && prev_vz < ovz)
		}
		prev_vx = ovx
		prev_vy = ovy
		prev_vz = ovz
	}

	// Geometric invariant 2: every input point lies within cell diameter sqrt(3) * res of its centroid,
	// and every input point maps to an emitted output voxel.
	max_diam := math.sqrt(3.0) * res * (1.0 + 1e-12) + 1e-12
	for i := 0; i < n; i++ {
		vx := oracle_floor_idx(xs[i], res)
		vy := oracle_floor_idx(ys[i], res)
		vz := oracle_floor_idx(zs[i], res)
		mut lo := 0
		mut hi := out0.len() - 1
		mut idx := -1
		for lo <= hi {
			mid := lo + (hi - lo) / 2
			mvx := oracle_floor_idx(out0.xs[mid], res)
			mvy := oracle_floor_idx(out0.ys[mid], res)
			mvz := oracle_floor_idx(out0.zs[mid], res)
			if mvx == vx && mvy == vy && mvz == vz {
				idx = mid
				break
			}
			if mvx < vx || (mvx == vx && mvy < vy) || (mvx == vx && mvy == vy && mvz < vz) {
				lo = mid + 1
			} else {
				hi = mid - 1
			}
		}
		assert idx >= 0
		dist := oracle_hypot3(xs[i] - out0.xs[idx], ys[i] - out0.ys[idx], zs[i] - out0.zs[idx])
		assert dist <= max_diam
	}

	// Permutation invariance law: 4 random Fisher-Yates permutations must yield BIT-EXACT
	// identical IEEE-754 bit patterns (including +0.0 vs -0.0).
	if n >= 2 {
		mut perm := []int{len: n, cap: n}
		unsafe { perm.flags.set(.noslices) }
		defer {
			unsafe { perm.free() }
		}
		for i := 0; i < n; i++ {
			perm[i] = i
		}
		for _ in 0 .. 4 {
			for i := n - 1; i > 0; i-- {
				j := int(lcg.next() % u64(i + 1))
				t := perm[i]
				perm[i] = perm[j]
				perm[j] = t
			}
			mut pc_p := &PointCloud{}
			unsafe {
				*pc_p = new_point_cloud(pc_cfg, t0, quality.valid())!
			}
			for i := 0; i < n; i++ {
				src_i := perm[i]
				iv := if has_int { ints[src_i] } else { f32(0.0) }
				pc_p.push_point(xs[src_i], ys[src_i], zs[src_i], iv)!
			}
			mut out_p := &PointCloud{}
			unsafe {
				*out_p = voxel_downsample(pc_p, vcfg)!
			}
			assert out_p.len() == out0.len()
			for k := 0; k < out0.len(); k++ {
				assert math.f64_bits(out_p.xs[k]) == math.f64_bits(out0.xs[k])
				assert math.f64_bits(out_p.ys[k]) == math.f64_bits(out0.ys[k])
				assert math.f64_bits(out_p.zs[k]) == math.f64_bits(out0.zs[k])
				if has_int {
					assert math.f32_bits(out_p.intensities[k]) == math.f32_bits(out0.intensities[k])
				}
			}
			out_p.destroy()
			pc_p.destroy()
			unsafe {
				free(out_p)
				free(pc_p)
			}
		}
	}
}

fn test_law_voxel_downsample_oracle_and_permutation_invariance() ! {
	t0 := make_t0()!
	f_map := robotics.new_frame_id('map')!
	mut lcg := Lcg{
		s: u64(0x5eed8301)
	}

	// 1. Empty cloud.
	empty_f64 := []f64{}
	empty_f32 := []f32{}
	verify_cloud_against_oracle(t0, f_map, empty_f64, empty_f64, empty_f64, empty_f32,
		false, 0.1, mut lcg)!
	verify_cloud_against_oracle(t0, f_map, empty_f64, empty_f64, empty_f64, empty_f32,
		true, 0.1, mut lcg)!

	// 2. Single-point negative cloud.
	one_x := [-0.03]
	one_y := [0.04]
	one_z := [-0.001]
	one_i := [f32(42.5)]
	defer {
		unsafe {
			one_x.free()
			one_y.free()
			one_z.free()
			one_i.free()
		}
	}
	verify_cloud_against_oracle(t0, f_map, one_x, one_y, one_z, one_i, true, 0.1, mut
		lcg)!

	// 3. All points in a single negative voxel (40 points, testing introsort + Neumaier).
	mut same_x := []f64{len: 40, cap: 40}
	mut same_y := []f64{len: 40, cap: 40}
	mut same_z := []f64{len: 40, cap: 40}
	mut same_i := []f32{len: 40, cap: 40}
	unsafe {
		same_x.flags.set(.noslices)
		same_y.flags.set(.noslices)
		same_z.flags.set(.noslices)
		same_i.flags.set(.noslices)
	}
	defer {
		unsafe {
			same_x.free()
			same_y.free()
			same_z.free()
			same_i.free()
		}
	}
	for i := 0; i < 40; i++ {
		same_x[i] = -0.99 + 0.98 * lcg.unit()
		same_y[i] = -0.99 + 0.98 * lcg.unit()
		same_z[i] = -0.99 + 0.98 * lcg.unit()
		same_i[i] = f32(-10.0 + 20.0 * lcg.unit())
	}
	verify_cloud_against_oracle(t0, f_map, same_x, same_y, same_z, same_i, true, 1.0, mut
		lcg)!

	// 4. All points in distinct voxels (100 points, negative & positive, hits dynamic table growth).
	mut dist_x := []f64{len: 100, cap: 100}
	mut dist_y := []f64{len: 100, cap: 100}
	mut dist_z := []f64{len: 100, cap: 100}
	mut dist_i := []f32{len: 100, cap: 100}
	unsafe {
		dist_x.flags.set(.noslices)
		dist_y.flags.set(.noslices)
		dist_z.flags.set(.noslices)
		dist_i.flags.set(.noslices)
	}
	defer {
		unsafe {
			dist_x.free()
			dist_y.free()
			dist_z.free()
			dist_i.free()
		}
	}
	for i := 0; i < 100; i++ {
		dist_x[i] = f64(i - 50) + 0.37
		dist_y[i] = f64((i % 10) - 5) + 0.11
		dist_z[i] = f64((i % 7) - 3) + 0.89
		dist_i[i] = f32(i) * f32(0.25)
	}
	verify_cloud_against_oracle(t0, f_map, dist_x, dist_y, dist_z, dist_i, false, 0.5, mut
		lcg)!

	// 5. Randomized multi-resolution clouds around the origin (-eps, +eps) and [-1.5, +1.5], with & without intensities.
	resolutions := [0.05, 0.1, 0.5]
	mut rx := []f64{len: 180, cap: 180}
	mut ry := []f64{len: 180, cap: 180}
	mut rz := []f64{len: 180, cap: 180}
	mut ri := []f32{len: 180, cap: 180}
	unsafe {
		rx.flags.set(.noslices)
		ry.flags.set(.noslices)
		rz.flags.set(.noslices)
		ri.flags.set(.noslices)
	}
	defer {
		unsafe {
			resolutions.free()
			rx.free()
			ry.free()
			rz.free()
			ri.free()
		}
	}
	for res in resolutions {
		for i := 0; i < 180; i++ {
			if i < 40 {
				// Tight cluster around origin (-res, +res) including exact -0.0 / +0.0.
				rx[i] = if i == 0 {
					-0.0
				} else if i == 1 {
					0.0
				} else {
					(-1.0 + 2.0 * lcg.unit()) * res * 0.95
				}
				ry[i] = (-1.0 + 2.0 * lcg.unit()) * res * 0.95
				rz[i] = (-1.0 + 2.0 * lcg.unit()) * res * 0.95
			} else {
				rx[i] = -1.5 + 3.0 * lcg.unit()
				ry[i] = -1.5 + 3.0 * lcg.unit()
				rz[i] = -1.5 + 3.0 * lcg.unit()
			}
			ri[i] = f32(-5.0 + 10.0 * lcg.unit())
		}
		verify_cloud_against_oracle(t0, f_map, rx, ry, rz, ri, true, res, mut lcg)!
		verify_cloud_against_oracle(t0, f_map, rx, ry, rz, ri, false, res, mut lcg)!
	}
}
