Queries.shapeIntersect = function (bodies, shape, start, end, rotation, ignore) {
    const dirX = end.x - start.x, dirY = end.y - start.y, dirZ = end.z - start.z;
    const fullLen = Math.sqrt(dirX * dirX + dirY * dirY + dirZ * dirZ);

    if (fullLen < 1e-12) return Queries._overlapTest(bodies, shape, start, rotation, ignore);
    const localAABB = Queries._scratchLocalAABB;
    shape.localAABBInto(localAABB);
    const radius = Math.sqrt(
        Math.max(localAABB.min.x * localAABB.min.x, localAABB.max.x * localAABB.max.x) +
        Math.max(localAABB.min.y * localAABB.min.y, localAABB.max.y * localAABB.max.y) +
        Math.max(localAABB.min.z * localAABB.min.z, localAABB.max.z * localAABB.max.z)
    );

    let best = null, bestFraction = Infinity;
    for (let i = 0; i < bodies.length; i++) {
        const body = bodies[i];
        if (Queries._isIgnored(body, ignore)) continue;
        const aabb = body.getAABB();
        if (!Queries._sweptAABBMayHit(start, end, radius, aabb)) continue;

        const hit = Queries._sweepShapeVsBody(shape, rotation, start, dirX, dirY, dirZ, fullLen, body);
        if (hit && hit.fraction < bestFraction) { bestFraction = hit.fraction; best = hit; best.body = body; }
    }
    return best;
};

Queries._sweepShapeVsBody = function (shape, rotation, start, dirX, dirY, dirZ, fullLen, body) {
    if (Queries._isCompound(body.shape)) {
        return Queries._sweepShapeVsCompound(shape, rotation, start, dirX, dirY, dirZ, fullLen, body);
    }
    if (Queries._isMesh(body.shape)) {
        return Queries._sweepShapeVsMesh(shape, rotation, start, dirX, dirY, dirZ, fullLen, body);
    }
    const placedShape = Queries._scratchPlacedA;
    placedShape.shape = shape;
    placedShape.position = Queries._scratchPos.set(start.x, start.y, start.z);
    placedShape.rotation = rotation || Queries._identityQuat;

    const placedBody = Queries._scratchPlacedB;
    placedBody.shape = body.shape;
    placedBody.position = Queries._scratchPlacedBPos.copy(body.position);
    placedBody.rotation = body.rotation;

    const support = Queries._scratchSupport;
    support.a = placedShape; support.b = placedBody;
    support._invRotA.copy(placedShape.rotation).invert();
    support._invRotB.copy(body.rotation).invert();

    return Queries._advance(support, placedShape, start, dirX, dirY, dirZ, fullLen);
};

Queries._localSweptAABBInto = function (out, body, start, dirX, dirY, dirZ, pad) {
    const invRot = Queries._scratchInvRot.copy(body.rotation).invert();
    out.setEmpty();
    for (let k = 0; k < 2; k++) {
        const wx = start.x + (k ? dirX : 0), wy = start.y + (k ? dirY : 0), wz = start.z + (k ? dirZ : 0);
        Queries._scratchCorner.set(wx - body.position.x, wy - body.position.y, wz - body.position.z);
        invRot.transformVectorInPlace(Queries._scratchCorner);
        const cx = Queries._scratchCorner.x, cy = Queries._scratchCorner.y, cz = Queries._scratchCorner.z;
        if (cx < out.min.x) out.min.x = cx; if (cx > out.max.x) out.max.x = cx;
        if (cy < out.min.y) out.min.y = cy; if (cy > out.max.y) out.max.y = cy;
        if (cz < out.min.z) out.min.z = cz; if (cz > out.max.z) out.max.z = cz;
    }
    out.min.x -= pad; out.min.y -= pad; out.min.z -= pad;
    out.max.x += pad; out.max.y += pad; out.max.z += pad;
    return out;
};

Queries._sweepShapeVsCompound = function (shape, rotation, start, dirX, dirY, dirZ, fullLen, body) {
    const compound = body.shape;
    let best = null, bestFraction = Infinity;

    let indices = null;
    if (compound.children.length > Midphase.SMALL_MESH_TRIS) {
        const bvh = ActionPhysics.ensureShapeBVH(compound);
        Queries._localSweptAABBInto(Queries._scratchLocalAABB, body, start, dirX, dirY, dirZ, Queries._sweptShapeRadius(shape));
        indices = Queries._scratchLeafList; indices.length = 0;
        bvh.query(Queries._scratchLocalAABB, function (i) { indices.push(i); });
    }
    const count = indices ? indices.length : compound.children.length;
    const childIndices = indices ? indices.slice() : null;

    for (let k = 0; k < count; k++) {
        const child = compound.children[childIndices ? childIndices[k] : k];

        if (Queries._isMesh(child.shape) || Queries._isCompound(child.shape)) {
            const sub = Queries._childAsBody(body, child);
            const hit = Queries._sweepShapeVsBody(shape, rotation, start, dirX, dirY, dirZ, fullLen, sub);
            if (hit && hit.fraction < bestFraction) { bestFraction = hit.fraction; best = hit; }
            continue;
        }

        const placedChild = Queries._placedChildInto(Queries._scratchCompoundChild, body, child);

        const placedShape = Queries._scratchPlacedA;
        placedShape.shape = shape;
        placedShape.position = Queries._scratchPos.set(start.x, start.y, start.z);
        placedShape.rotation = rotation || Queries._identityQuat;

        const support = Queries._scratchSupport;
        support.a = placedShape; support.b = placedChild;
        support._invRotA.copy(placedShape.rotation).invert();
        support._invRotB.copy(placedChild.rotation).invert();

        const hit = Queries._advance(support, placedShape, start, dirX, dirY, dirZ, fullLen);
        if (hit && hit.fraction < bestFraction) { bestFraction = hit.fraction; best = hit; }
    }
    return best;
};

// ---- exact swept box / sphere vs one triangle (used by _sweepShapeVsMesh) ----
// Everything is in the MESH's frame. A contact counts at a gap of EPS, the gap the solver's conservative advancement
// stops at, so the two agree. Results: 0 = no hit in this sweep, 1 = hit (T.t, T.nx/ny/nz: normal from the triangle
// toward the mover, unnormalised), 2 = already within EPS at the start (ask the solver).
Queries._SWEEP_EPS = 1e-4;
Queries._sweepTriOut = { t: 0, nx: 0, ny: 0, nz: 0, ox: 0, oy: 0, oz: 0, dx: 0, dy: 0, dz: 0, ax: [0, 0, 0, 0, 0, 0, 0, 0, 0], h: [0, 0, 0], r: 0 };
Queries._sweepRot = new Quaternion(0, 0, 0, 1);
Queries._sweepVec = new Vector3();

Queries._sweepTriSetup = function (shape, rotation, start, dirX, dirY, dirZ, body) {
    const T = Queries._sweepTriOut;
    Queries._rayToLocal(start, dirX, dirY, dirZ, body);
    T.ox = Queries._rayLocalO.x; T.oy = Queries._rayLocalO.y; T.oz = Queries._rayLocalO.z;
    T.dx = Queries._rayLocalD.x; T.dy = Queries._rayLocalD.y; T.dz = Queries._rayLocalD.z;
    if (shape.type === 'sphere') { T.r = shape.radius; return; }
    // the box's axes in the mesh frame: inverse(meshRot) * boxRot
    const q = Queries._sweepRot.copy(body.rotation).invert();
    if (rotation) q.multiplyQuaternions(q.clone ? q.clone() : new Quaternion(q.x, q.y, q.z, q.w), rotation);
    const v = Queries._sweepVec;
    for (let i = 0; i < 3; i++) {
        v.set(i === 0 ? 1 : 0, i === 1 ? 1 : 0, i === 2 ? 1 : 0);
        q.transformVectorInPlace(v);
        T.ax[i * 3] = v.x; T.ax[i * 3 + 1] = v.y; T.ax[i * 3 + 2] = v.z;
    }
    T.h[0] = shape.halfWidth; T.h[1] = shape.halfHeight; T.h[2] = shape.halfDepth;
};

// Swept separating-axis test: box (centre o, axes ax, half extents h) moving by d, against triangle abc.
// 13 axes: 3 box faces, the triangle normal, 9 box-edge x triangle-edge. For each, the time window where the
// projections overlap; the latest entry is the time of impact and its axis the contact normal.
Queries._sweepBoxTri = function (A, B, C, T) {
    const EPS = Queries._SWEEP_EPS, ax = T.ax, h = T.h;
    const e0x = B.x - A.x, e0y = B.y - A.y, e0z = B.z - A.z;
    const e1x = C.x - B.x, e1y = C.y - B.y, e1z = C.z - B.z;
    const e2x = A.x - C.x, e2y = A.y - C.y, e2z = A.z - C.z;
    let tEnter = -Infinity, tExit = Infinity, nx = 0, ny = 0, nz = 0;
    // returns false when this axis proves a miss
    const axis = function (lx, ly, lz) {
        const len = Math.sqrt(lx * lx + ly * ly + lz * lz);
        if (len < 1e-9) return true;                                  // degenerate (parallel edges): no information
        lx /= len; ly /= len; lz /= len;
        const pa = A.x * lx + A.y * ly + A.z * lz, pb = B.x * lx + B.y * ly + B.z * lz, pc = C.x * lx + C.y * ly + C.z * lz;
        const tmin = Math.min(pa, pb, pc), tmax = Math.max(pa, pb, pc);
        const r = h[0] * Math.abs(ax[0] * lx + ax[1] * ly + ax[2] * lz) + h[1] * Math.abs(ax[3] * lx + ax[4] * ly + ax[5] * lz) + h[2] * Math.abs(ax[6] * lx + ax[7] * ly + ax[8] * lz);
        const s0 = T.ox * lx + T.oy * ly + T.oz * lz, w = T.dx * lx + T.dy * ly + T.dz * lz;
        const lo = tmin - r - EPS, hi = tmax + r + EPS;               // box centre's projection must be in [lo, hi]
        let t0, t1, sgn;
        if (Math.abs(w) < 1e-15) {
            if (s0 < lo || s0 > hi) return false;
            t0 = -Infinity; t1 = Infinity; sgn = s0 < (tmin + tmax) / 2 ? -1 : 1;
        } else {
            t0 = (lo - s0) / w; t1 = (hi - s0) / w;
            sgn = -1;                                                  // entering through lo: box is on the low side
            if (t0 > t1) { const tt = t0; t0 = t1; t1 = tt; sgn = 1; }
        }
        if (t0 > tEnter) { tEnter = t0; nx = sgn * lx; ny = sgn * ly; nz = sgn * lz; }
        if (t1 < tExit) tExit = t1;
        return tEnter <= tExit && tExit >= 0 && tEnter <= 1;
    };
    // triangle normal
    if (!axis(e0y * e1z - e0z * e1y, e0z * e1x - e0x * e1z, e0x * e1y - e0y * e1x)) return 0;
    // box faces
    for (let i = 0; i < 3; i++) if (!axis(ax[i * 3], ax[i * 3 + 1], ax[i * 3 + 2])) return 0;
    // edge x edge
    for (let i = 0; i < 3; i++) {
        const ux = ax[i * 3], uy = ax[i * 3 + 1], uz = ax[i * 3 + 2];
        if (!axis(uy * e0z - uz * e0y, uz * e0x - ux * e0z, ux * e0y - uy * e0x)) return 0;
        if (!axis(uy * e1z - uz * e1y, uz * e1x - ux * e1z, ux * e1y - uy * e1x)) return 0;
        if (!axis(uy * e2z - uz * e2y, uz * e2x - ux * e2z, ux * e2y - uy * e2x)) return 0;
    }
    if (tEnter <= 0) return 2;                                         // within EPS (or overlapping) already
    T.t = tEnter; T.nx = nx; T.ny = ny; T.nz = nz;
    return 1;
};

// Swept sphere (centre o, radius r) moving by d against triangle abc: the face, else the edges (capsules), else the
// corners (spheres). Radius is grown by EPS to match the solver's contact gap.
Queries._sweepSphereTri = function (A, B, C, T) {
    const R = T.r + Queries._SWEEP_EPS, ox = T.ox, oy = T.oy, oz = T.oz, dx = T.dx, dy = T.dy, dz = T.dz;
    // touching already? (closest point on the triangle within R)
    const cp = Queries._closestOnTri(ox, oy, oz, A, B, C);
    if ((ox - cp[0]) * (ox - cp[0]) + (oy - cp[1]) * (oy - cp[1]) + (oz - cp[2]) * (oz - cp[2]) <= R * R) return 2;
    let best = Infinity, nx = 0, ny = 0, nz = 0;
    // face
    const e0x = B.x - A.x, e0y = B.y - A.y, e0z = B.z - A.z, e1x = C.x - A.x, e1y = C.y - A.y, e1z = C.z - A.z;
    let fx = e0y * e1z - e0z * e1y, fy = e0z * e1x - e0x * e1z, fz = e0x * e1y - e0y * e1x;
    const fl = Math.sqrt(fx * fx + fy * fy + fz * fz);
    if (fl > 1e-12) {
        fx /= fl; fy /= fl; fz /= fl;
        const d0 = (ox - A.x) * fx + (oy - A.y) * fy + (oz - A.z) * fz, w = dx * fx + dy * fy + dz * fz;
        const side = d0 >= 0 ? 1 : -1;
        if (Math.abs(d0) > R && w * side < 0) {
            const t = (d0 - side * R) / -w;
            if (t >= 0 && t <= 1) {
                const px = ox + dx * t - side * R * fx, py = oy + dy * t - side * R * fy, pz = oz + dz * t - side * R * fz;
                if (Queries._inTri(px, py, pz, A, B, C, fx, fy, fz)) { best = t; nx = side * fx; ny = side * fy; nz = side * fz; }
            }
        }
    }
    if (best === Infinity) {
        // edges as capsules (Ericson, ray vs cylinder, kept between the end caps)
        const E = [[A, B], [B, C], [C, A]];
        for (let k = 0; k < 3; k++) {
            const P = E[k][0], Q = E[k][1];
            const sx = Q.x - P.x, sy = Q.y - P.y, sz = Q.z - P.z, mx = ox - P.x, my = oy - P.y, mz = oz - P.z;
            const md = mx * sx + my * sy + mz * sz, nd = dx * sx + dy * sy + dz * sz, dd = sx * sx + sy * sy + sz * sz;
            const nn = dx * dx + dy * dy + dz * dz, mn = mx * dx + my * dy + mz * dz, kk = mx * mx + my * my + mz * mz - R * R;
            const a = dd * nn - nd * nd;
            if (Math.abs(a) < 1e-14) continue;
            const b = dd * mn - nd * md, c = dd * kk - md * md, disc = b * b - a * c;
            if (disc < 0) continue;
            const t = (-b - Math.sqrt(disc)) / a;
            if (t < 0 || t > 1 || t >= best) continue;
            const sp = md + t * nd;
            if (sp < 0 || sp > dd) continue;
            const u = sp / dd, cx = ox + dx * t, cy = oy + dy * t, cz = oz + dz * t;
            best = t; nx = cx - (P.x + sx * u); ny = cy - (P.y + sy * u); nz = cz - (P.z + sz * u);
        }
        // corners
        for (const V of [A, B, C]) {
            const t = Queries._raySphereAt(ox - V.x, oy - V.y, oz - V.z, dx, dy, dz, R);
            if (t !== null && t <= 1 && t < best) { best = t; nx = ox + dx * t - V.x; ny = oy + dy * t - V.y; nz = oz + dz * t - V.z; }
        }
    }
    if (best === Infinity) return 0;
    T.t = best; T.nx = nx; T.ny = ny; T.nz = nz;
    return 1;
};

Queries._raySphereAt = function (mx, my, mz, dx, dy, dz, r) {
    const a = dx * dx + dy * dy + dz * dz;
    if (a < 1e-14) return null;
    const b = mx * dx + my * dy + mz * dz, c = mx * mx + my * my + mz * mz - r * r, disc = b * b - a * c;
    if (disc < 0) return null;
    const t = (-b - Math.sqrt(disc)) / a;
    return t >= 0 ? t : null;
};

// is p (on the plane of abc, normal n) inside the triangle
Queries._inTri = function (px, py, pz, A, B, C, nx, ny, nz) {
    const s = function (P, Q) {
        const ex = Q.x - P.x, ey = Q.y - P.y, ez = Q.z - P.z, vx = px - P.x, vy = py - P.y, vz = pz - P.z;
        return (ey * vz - ez * vy) * nx + (ez * vx - ex * vz) * ny + (ex * vy - ey * vx) * nz;
    };
    return s(A, B) >= 0 && s(B, C) >= 0 && s(C, A) >= 0;
};

// closest point on triangle abc to p (Ericson 5.1.5)
Queries._closestOnTri = function (px, py, pz, A, B, C) {
    const abx = B.x - A.x, aby = B.y - A.y, abz = B.z - A.z, acx = C.x - A.x, acy = C.y - A.y, acz = C.z - A.z;
    const apx = px - A.x, apy = py - A.y, apz = pz - A.z;
    const d1 = abx * apx + aby * apy + abz * apz, d2 = acx * apx + acy * apy + acz * apz;
    if (d1 <= 0 && d2 <= 0) return [A.x, A.y, A.z];
    const bpx = px - B.x, bpy = py - B.y, bpz = pz - B.z;
    const d3 = abx * bpx + aby * bpy + abz * bpz, d4 = acx * bpx + acy * bpy + acz * bpz;
    if (d3 >= 0 && d4 <= d3) return [B.x, B.y, B.z];
    const vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) { const v = d1 / (d1 - d3); return [A.x + abx * v, A.y + aby * v, A.z + abz * v]; }
    const cpx = px - C.x, cpy = py - C.y, cpz = pz - C.z;
    const d5 = abx * cpx + aby * cpy + abz * cpz, d6 = acx * cpx + acy * cpy + acz * cpz;
    if (d6 >= 0 && d5 <= d6) return [C.x, C.y, C.z];
    const vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) { const w = d2 / (d2 - d6); return [A.x + acx * w, A.y + acy * w, A.z + acz * w]; }
    const va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
        const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return [B.x + (C.x - B.x) * w, B.y + (C.y - B.y) * w, B.z + (C.z - B.z) * w];
    }
    const den = 1 / (va + vb + vc), v = vb * den, w = vc * den;
    return [A.x + abx * v + acx * w, A.y + aby * v + acy * w, A.z + abz * v + acz * w];
};

Queries._sweepShapeVsMesh = function (shape, rotation, start, dirX, dirY, dirZ, fullLen, body) {
    const meshShape = body.shape;
    const a = Queries._scratchTriA, b = Queries._scratchTriB, c = Queries._scratchTriC;
    let best = null, bestFraction = Infinity;

    let indices = null;
    if (meshShape.triangleCount > Midphase.SMALL_MESH_TRIS) {
        const bvh = ActionPhysics.ensureShapeBVH(meshShape);
        Queries._localSweptAABBInto(Queries._scratchLocalAABB, body, start, dirX, dirY, dirZ, Queries._sweptShapeRadius(shape));
        indices = Queries._scratchLeafList; indices.length = 0;
        bvh.query(Queries._scratchLocalAABB, function (i) { indices.push(i); });
    }
    const count = indices ? indices.length : meshShape.triangleCount;

    // Box and sphere: an exact swept test per triangle in the mesh's frame (Queries._sweepBoxTri / _sweepSphereTri).
    // A triangle the shape already touches at the start (within the solver's contact gap) still goes to the solver below,
    // so resting / penetrating contacts are answered exactly as before.
    const fast = shape.type === 'box' ? 1 : shape.type === 'sphere' ? 2 : 0;
    if (fast) Queries._sweepTriSetup(shape, rotation, start, dirX, dirY, dirZ, body);
    const T = Queries._sweepTriOut;

    for (let k = 0; k < count; k++) {
        meshShape.triangleAt(indices ? indices[k] : k, a, b, c);
        if (fast) {
            const r = fast === 1 ? Queries._sweepBoxTri(a, b, c, T) : Queries._sweepSphereTri(a, b, c, T);
            if (r === 0) continue;                                    // misses within this sweep
            if (r === 1) {                                            // hit at T.t (0..1) with local normal T.n*
                if (T.t < bestFraction) {
                    const n = Queries._rayNormal.set(T.nx, T.ny, T.nz);
                    body.rotation.transformVectorInPlace(n);
                    const l = Math.sqrt(n.x * n.x + n.y * n.y + n.z * n.z) || 1;
                    best = Queries._finishHit(start, dirX, dirY, dirZ, T.t * fullLen, fullLen, n.x / l, n.y / l, n.z / l);
                    bestFraction = T.t;
                }
                continue;
            }
            // r === 2: touching at the start: the solver answers
        }
        const placedTri = Queries._placedTriangleInto(Queries._scratchCompoundChild, body, Queries._scratchTriangleShape, a, b, c);

        const placedShape = Queries._scratchPlacedA;
        placedShape.shape = shape;
        placedShape.position = Queries._scratchPos.set(start.x, start.y, start.z);
        placedShape.rotation = rotation || Queries._identityQuat;

        const support = Queries._scratchSupport;
        support.a = placedShape; support.b = placedTri;
        support._invRotA.copy(placedShape.rotation).invert();
        support._invRotB.copy(placedTri.rotation).invert();

        const hit = Queries._advance(support, placedShape, start, dirX, dirY, dirZ, fullLen);
        if (hit && hit.fraction < bestFraction) { bestFraction = hit.fraction; best = hit; }
    }
    return best;
};

Queries._sweptShapeRadius = function (shape) {
    const lb = Queries._scratchExpandedAABB;
    shape.localAABBInto(lb);
    return Math.sqrt(
        Math.max(lb.min.x * lb.min.x, lb.max.x * lb.max.x) +
        Math.max(lb.min.y * lb.min.y, lb.max.y * lb.max.y) +
        Math.max(lb.min.z * lb.min.z, lb.max.z * lb.max.z)
    );
};

Queries._overlapTest = function (bodies, shape, start, rotation, ignore) {
    const localAABB = Queries._scratchLocalAABB;
    shape.localAABBInto(localAABB);
    const radius = Math.sqrt(
        Math.max(localAABB.min.x * localAABB.min.x, localAABB.max.x * localAABB.max.x) +
        Math.max(localAABB.min.y * localAABB.min.y, localAABB.max.y * localAABB.max.y) +
        Math.max(localAABB.min.z * localAABB.min.z, localAABB.max.z * localAABB.max.z)
    );
    const rot = rotation || Queries._identityQuat;

    for (let i = 0; i < bodies.length; i++) {
        const body = bodies[i];
        if (Queries._isIgnored(body, ignore)) continue;
        if (Queries._isCompound(body.shape)) {
            const hit = Queries._overlapTestCompound(shape, start, rot, body);
            if (hit) return hit;
            continue;
        }
        if (Queries._isMesh(body.shape)) {
            const hit = Queries._overlapTestMesh(shape, start, rot, body);
            if (hit) return hit;
            continue;
        }
        const aabb = body.getAABB();
        const expanded = Queries._scratchExpandedAABB;
        expanded.copy(aabb).expandInPlace(radius);
        if (start.x < expanded.min.x || start.x > expanded.max.x ||
            start.y < expanded.min.y || start.y > expanded.max.y ||
            start.z < expanded.min.z || start.z > expanded.max.z) continue;

        const hit = Queries._overlapTestOne(shape, start, rot, body);
        if (hit) return hit;
    }
    return null;
};

Queries._overlapTestOne = function (shape, start, rotation, body) {
    const placedShape = Queries._scratchPlacedA;
    placedShape.shape = shape;
    placedShape.position = start;
    placedShape.rotation = rotation;

    const placedBody = Queries._scratchPlacedB;
    placedBody.shape = body.shape;
    placedBody.position = Queries._scratchPlacedBPos.copy(body.position);
    placedBody.rotation = body.rotation;

    const support = Queries._scratchSupport;
    support.a = placedShape; support.b = placedBody;
    support._invRotA.copy(rotation).invert();
    support._invRotB.copy(body.rotation).invert();

    const gjkResult = Queries._gjk.run(support);
    if (!gjkResult.overlapping) return null;
    const epaResult = Queries._epa.run(support, gjkResult.simplex);
    return { point: epaResult.pointA, normal: epaResult.normal, distance: 0, fraction: 0, body: body };
};

Queries._localOverlapAABBInto = function (out, body, start, shape) {
    const r = Queries._sweptShapeRadius(shape);
    Queries._scratchCorner.set(start.x - body.position.x, start.y - body.position.y, start.z - body.position.z);
    Queries._scratchInvRot.copy(body.rotation).invert().transformVectorInPlace(Queries._scratchCorner);
    out.min.x = Queries._scratchCorner.x - r; out.max.x = Queries._scratchCorner.x + r;
    out.min.y = Queries._scratchCorner.y - r; out.max.y = Queries._scratchCorner.y + r;
    out.min.z = Queries._scratchCorner.z - r; out.max.z = Queries._scratchCorner.z + r;
    return out;
};

Queries._overlapTestCompound = function (shape, start, rotation, body) {
    const compound = body.shape;
    let indices = null;
    if (compound.children.length > Midphase.SMALL_MESH_TRIS) {
        const bvh = ActionPhysics.ensureShapeBVH(compound);
        Queries._localOverlapAABBInto(Queries._scratchLocalAABB, body, start, shape);
        indices = Queries._scratchLeafList; indices.length = 0;
        bvh.query(Queries._scratchLocalAABB, function (i) { indices.push(i); });
    }
    const children = compound.children;
    const count = indices ? indices.length : children.length;
    const childIndices = indices ? indices.slice() : null;
    for (let k = 0; k < count; k++) {
        const child = children[childIndices ? childIndices[k] : k];

        if (Queries._isMesh(child.shape) || Queries._isCompound(child.shape)) {
            const sub = Queries._childAsBody(body, child);
            const hit = Queries._isMesh(child.shape)
                ? Queries._overlapTestMesh(shape, start, rotation, sub)
                : Queries._overlapTestCompound(shape, start, rotation, sub);
            if (hit) return { point: hit.point, normal: hit.normal, distance: 0, fraction: 0, body: body };
            continue;
        }

        const placedChild = Queries._placedChildInto(Queries._scratchCompoundChild, body, child);
        const placedShape = Queries._scratchPlacedA;
        placedShape.shape = shape;
        placedShape.position = start;
        placedShape.rotation = rotation;

        const support = Queries._scratchSupport;
        support.a = placedShape; support.b = placedChild;
        support._invRotA.copy(rotation).invert();
        support._invRotB.copy(placedChild.rotation).invert();

        const gjkResult = Queries._gjk.run(support);
        if (!gjkResult.overlapping) continue;
        const epaResult = Queries._epa.run(support, gjkResult.simplex);
        return { point: epaResult.pointA, normal: epaResult.normal, distance: 0, fraction: 0, body: body };
    }
    return null;
};

Queries._overlapTestMesh = function (shape, start, rotation, body) {
    const meshShape = body.shape;
    const a = Queries._scratchTriA, b = Queries._scratchTriB, c = Queries._scratchTriC;
    let indices = null;
    if (meshShape.triangleCount > Midphase.SMALL_MESH_TRIS) {
        const bvh = ActionPhysics.ensureShapeBVH(meshShape);
        Queries._localOverlapAABBInto(Queries._scratchLocalAABB, body, start, shape);
        indices = Queries._scratchLeafList; indices.length = 0;
        bvh.query(Queries._scratchLocalAABB, function (i) { indices.push(i); });
    }
    const count = indices ? indices.length : meshShape.triangleCount;
    for (let k = 0; k < count; k++) {
        meshShape.triangleAt(indices ? indices[k] : k, a, b, c);
        const placedTri = Queries._placedTriangleInto(Queries._scratchCompoundChild, body, Queries._scratchTriangleShape, a, b, c);
        const placedShape = Queries._scratchPlacedA;
        placedShape.shape = shape;
        placedShape.position = start;
        placedShape.rotation = rotation;

        const support = Queries._scratchSupport;
        support.a = placedShape; support.b = placedTri;
        support._invRotA.copy(rotation).invert();
        support._invRotB.copy(placedTri.rotation).invert();

        const gjkResult = Queries._gjk.run(support);
        if (!gjkResult.overlapping) continue;
        const epaResult = Queries._epa.run(support, gjkResult.simplex);
        return { point: epaResult.pointA, normal: epaResult.normal, distance: 0, fraction: 0, body: body };
    }
    return null;
};
