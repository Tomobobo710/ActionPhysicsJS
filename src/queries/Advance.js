Queries._advance = function (support, placedMover, start, dirX, dirY, dirZ, fullLen) {
    const ux = dirX / fullLen, uy = dirY / fullLen, uz = dirZ / fullLen;
    let traveled = 0, safe = 0;            // safe: the furthest distance known to be separated

    let lastGoodNx = -ux, lastGoodNy = -uy, lastGoodNz = -uz;
    const place = function (d) { placedMover.position.set(start.x + ux * d, start.y + uy * d, start.z + uz * d); support.refresh(); };

    for (let iter = 0; iter < 160; iter++) {
        const result = Queries._gjk.run(support);
        if (result.overlapping) {
            if (iter === 0 || traveled <= safe) {
                // overlapping where it started: the penetration answer
                const epaResult = Queries._epa.run(support, result.simplex);
                return Queries._finishHit(start, dirX, dirY, dirZ, traveled, fullLen, epaResult.normal.x, epaResult.normal.y, epaResult.normal.z);
            }
            // The last step went past the contact (see below). Bisect between the last separated distance and here.
            let lo = safe, hi = traveled;
            for (let k = 0; k < 40 && hi - lo > 1e-6; k++) {
                const mid = (lo + hi) / 2;
                place(mid);
                const r = Queries._gjk.run(support);
                if (r.overlapping) { hi = mid; continue; }
                lo = mid; lastGoodNx = r.normal.x; lastGoodNy = r.normal.y; lastGoodNz = r.normal.z;
                if (r.distance < 1e-4) break;
            }
            return Queries._finishHit(start, dirX, dirY, dirZ, lo, fullLen, lastGoodNx, lastGoodNy, lastGoodNz);
        }
        if (result.distance < 1e-4) {
            return Queries._finishHit(start, dirX, dirY, dirZ, traveled, fullLen, lastGoodNx, lastGoodNy, lastGoodNz);
        }
        lastGoodNx = result.normal.x; lastGoodNy = result.normal.y; lastGoodNz = result.normal.z;
        safe = traveled;
        // Conservative advancement: the gap can only close as fast as the motion heads INTO it. Stepping the raw gap
        // along the sweep stalls when sliding past a nearby surface (a 1 mm gap -> 1 mm steps until the iteration cap,
        // which then reported no hit). So step gap / closing rate; not closing at all = this sweep can't hit it.
        // That step can pass the contact when the nearest feature changes on the way (glancing past a corner); the
        // overlap is caught on the next run and bisected back above.
        const nl = Math.sqrt(lastGoodNx * lastGoodNx + lastGoodNy * lastGoodNy + lastGoodNz * lastGoodNz) || 1;
        const closing = -(lastGoodNx * ux + lastGoodNy * uy + lastGoodNz * uz) / nl;
        if (closing <= 1e-6) return null;
        let step = result.distance / closing;
        if (traveled + step > fullLen) {
            // the end of the sweep: make sure the shape really is clear there (it may have glanced into something)
            if (traveled >= fullLen) return null;
            step = fullLen - traveled;
            traveled = fullLen; place(traveled);
            const r = Queries._gjk.run(support);
            if (!r.overlapping && r.distance >= 1e-4) return null;
            if (!r.overlapping) return Queries._finishHit(start, dirX, dirY, dirZ, traveled, fullLen, r.normal.x, r.normal.y, r.normal.z);
            continue;                                                    // overlapping: bisect on the next pass
        }
        traveled += step;
        place(traveled);
    }
    return null;
};

Queries._finishHit = function (start, dirX, dirY, dirZ, traveled, fullLen, nx, ny, nz) {
    const fraction = traveled / fullLen;
    return {
        point: new Vector3(start.x + dirX * fraction, start.y + dirY * fraction, start.z + dirZ * fraction),
        normal: new Vector3(nx, ny, nz),
        distance: traveled,
        fraction: fraction
    };
};

Queries._rayIntersectsAABB = function (start, end, aabb) {
    let tmin = 0, tmax = 1;
    const dirs = [end.x - start.x, end.y - start.y, end.z - start.z];
    const starts = [start.x, start.y, start.z];
    const mins = [aabb.min.x, aabb.min.y, aabb.min.z];
    const maxs = [aabb.max.x, aabb.max.y, aabb.max.z];
    for (let axis = 0; axis < 3; axis++) {
        const d = dirs[axis], s = starts[axis];
        if (Math.abs(d) < 1e-12) {
            if (s < mins[axis] || s > maxs[axis]) return false;
            continue;
        }
        let t1 = (mins[axis] - s) / d, t2 = (maxs[axis] - s) / d;
        if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; }
        if (t1 > tmin) tmin = t1;
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) return false;
    }
    return true;
};

Queries._sweptAABBMayHit = function (start, end, radius, aabb) {
    const expanded = Queries._scratchExpandedAABB;
    expanded.copy(aabb).expandInPlace(radius);
    return Queries._rayIntersectsAABB(start, end, expanded);
};
