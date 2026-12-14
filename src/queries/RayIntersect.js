Queries.rayIntersect = function (bodies, start, end, ignore) {
    const dirX = end.x - start.x, dirY = end.y - start.y, dirZ = end.z - start.z;
    const fullLen = Math.sqrt(dirX * dirX + dirY * dirY + dirZ * dirZ);
    if (fullLen < 1e-12) return null;

    let best = null, bestFraction = Infinity;
    for (let i = 0; i < bodies.length; i++) {
        const body = bodies[i];
        if (Queries._isIgnored(body, ignore)) continue;
        const aabb = body.getAABB();
        if (!Queries._rayIntersectsAABB(start, end, aabb)) continue;

        const hit = Queries._sweepPointVsBody(start, dirX, dirY, dirZ, fullLen, body);
        if (hit && hit.fraction < bestFraction) { bestFraction = hit.fraction; best = hit; best.body = body; }
    }
    return best;
};

Queries.rayIntersectAll = function (bodies, start, end, ignore) {
    const dirX = end.x - start.x, dirY = end.y - start.y, dirZ = end.z - start.z;
    const fullLen = Math.sqrt(dirX * dirX + dirY * dirY + dirZ * dirZ);
    const out = [];
    if (fullLen < 1e-12) return out;

    for (let i = 0; i < bodies.length; i++) {
        const body = bodies[i];
        if (Queries._isIgnored(body, ignore)) continue;
        if (!Queries._rayIntersectsAABB(start, end, body.getAABB())) continue;

        const hit = Queries._sweepPointVsBody(start, dirX, dirY, dirZ, fullLen, body);
        if (hit) { hit.body = body; out.push(hit); }
    }
    out.sort(function (a, b) { return a.fraction - b.fraction; });
    return out;
};

Queries.rayIntersectBody = function (start, end, body) {
    const dirX = end.x - start.x, dirY = end.y - start.y, dirZ = end.z - start.z;
    const fullLen = Math.sqrt(dirX * dirX + dirY * dirY + dirZ * dirZ);
    if (fullLen < 1e-12) return null;
    return Queries._sweepPointVsBody(start, dirX, dirY, dirZ, fullLen, body);
};

// Rays. A ray is answered with a direct, exact ray test where the shape has one (triangle meshes, box, sphere, capsule):
// one formula per shape / per candidate triangle, exact face normals. Anything else, and a ray that STARTS inside a solid
// primitive (where the solver's penetration normal is the established answer), goes to the general solver: a point swept
// with GJK conservative advancement (_sweepPointVsBodySolver). Normals face back along the ray (outward from what was hit).
Queries._sweepPointVsBody = function (start, dirX, dirY, dirZ, fullLen, body) {
    if (Queries._isCompound(body.shape)) {
        return Queries._sweepPointVsCompound(start, dirX, dirY, dirZ, fullLen, body);
    }
    if (Queries._isMesh(body.shape)) {
        return Queries._sweepPointVsMesh(start, dirX, dirY, dirZ, fullLen, body);
    }
    const type = body.shape.type;
    if (type === 'box' || type === 'sphere' || type === 'capsule') {
        const r = Queries._rayPrimitive(start, dirX, dirY, dirZ, fullLen, body);
        if (r !== undefined) return r;   // undefined: started inside, let the solver answer
    }
    return Queries._sweepPointVsBodySolver(start, dirX, dirY, dirZ, fullLen, body);
};

Queries._rayLocalO = new Vector3();
Queries._rayLocalD = new Vector3();
Queries._rayNormal = new Vector3();
Queries._rayInvRot = new Quaternion(0, 0, 0, 1);

// start + dir (world) -> the body's frame, into _rayLocalO / _rayLocalD
Queries._rayToLocal = function (start, dirX, dirY, dirZ, body) {
    const inv = Queries._rayInvRot.copy(body.rotation).invert();
    const o = Queries._rayLocalO.set(start.x - body.position.x, start.y - body.position.y, start.z - body.position.z);
    inv.transformVectorInPlace(o);
    const d = Queries._rayLocalD.set(dirX, dirY, dirZ);
    inv.transformVectorInPlace(d);
};

// a hit at parameter t (0..1 along dir) with a LOCAL normal -> the usual hit object
Queries._rayHit = function (start, dirX, dirY, dirZ, fullLen, body, t, nx, ny, nz) {
    const n = Queries._rayNormal.set(nx, ny, nz);
    body.rotation.transformVectorInPlace(n);
    const l = Math.sqrt(n.x * n.x + n.y * n.y + n.z * n.z) || 1;
    return Queries._finishHit(start, dirX, dirY, dirZ, t * fullLen, fullLen, n.x / l, n.y / l, n.z / l);
};

// box / sphere / capsule. Returns a hit, null (miss) or undefined (the ray starts inside: use the solver).
Queries._rayPrimitive = function (start, dirX, dirY, dirZ, fullLen, body) {
    Queries._rayToLocal(start, dirX, dirY, dirZ, body);
    const o = Queries._rayLocalO, d = Queries._rayLocalD, sh = body.shape;
    if (sh.type === 'box') {
        // slab test
        const h = [sh.halfWidth, sh.halfHeight, sh.halfDepth], O = [o.x, o.y, o.z], D = [d.x, d.y, d.z];
        let tIn = -Infinity, tOut = Infinity, axis = -1, sign = 0;
        for (let k = 0; k < 3; k++) {
            if (Math.abs(D[k]) < 1e-12) { if (O[k] < -h[k] || O[k] > h[k]) return null; continue; }
            let t1 = (-h[k] - O[k]) / D[k], t2 = (h[k] - O[k]) / D[k], s = -1;
            if (t1 > t2) { const tmp = t1; t1 = t2; t2 = tmp; s = 1; }
            if (t1 > tIn) { tIn = t1; axis = k; sign = s; }
            if (t2 < tOut) tOut = t2;
            if (tIn > tOut) return null;
        }
        if (tOut < 0) return null;
        if (tIn < 0) return undefined;                 // inside
        if (tIn > 1) return null;
        return Queries._rayHit(start, dirX, dirY, dirZ, fullLen, body, tIn, axis === 0 ? sign : 0, axis === 1 ? sign : 0, axis === 2 ? sign : 0);
    }
    if (sh.type === 'sphere') {
        const r = sh.radius;
        if (o.x * o.x + o.y * o.y + o.z * o.z <= r * r) return r > 0 ? undefined : null;
        const t = Queries._raySphereT(o.x, o.y, o.z, d.x, d.y, d.z, 0, r);
        if (t === null || t > 1) return null;
        return Queries._rayHit(start, dirX, dirY, dirZ, fullLen, body, t, o.x + d.x * t, o.y + d.y * t, o.z + d.z * t);
    }
    // capsule: segment y in [-hl, hl], radius r
    const r = sh.radius, hl = sh.segmentHalfLength;
    const cy = Math.max(-hl, Math.min(hl, o.y));
    if (o.x * o.x + (o.y - cy) * (o.y - cy) + o.z * o.z <= r * r) return undefined;
    let best = Infinity, nx = 0, ny = 0, nz = 0;
    // the side: infinite cylinder, kept where the hit is between the caps
    const a = d.x * d.x + d.z * d.z;
    if (a > 1e-14) {
        const b = o.x * d.x + o.z * d.z, c = o.x * o.x + o.z * o.z - r * r, disc = b * b - a * c;
        if (disc >= 0) {
            const t = (-b - Math.sqrt(disc)) / a, y = o.y + d.y * t;
            if (t >= 0 && y >= -hl && y <= hl) { best = t; nx = o.x + d.x * t; ny = 0; nz = o.z + d.z * t; }
        }
    }
    // the end caps
    for (const ey of [-hl, hl]) {
        const t = Queries._raySphereT(o.x, o.y, o.z, d.x, d.y, d.z, ey, r);
        if (t !== null && t < best) { best = t; nx = o.x + d.x * t; ny = o.y + d.y * t - ey; nz = o.z + d.z * t; }
    }
    if (best > 1) return null;
    return Queries._rayHit(start, dirX, dirY, dirZ, fullLen, body, best, nx, ny, nz);
};

// first t >= 0 where o + t d meets the sphere at (0, cy, 0) radius r, or null
Queries._raySphereT = function (ox, oy, oz, dx, dy, dz, cy, r) {
    const py = oy - cy, a = dx * dx + dy * dy + dz * dz;
    if (a < 1e-14) return null;
    const b = ox * dx + py * dy + oz * dz, c = ox * ox + py * py + oz * oz - r * r, disc = b * b - a * c;
    if (disc < 0) return null;
    const t = (-b - Math.sqrt(disc)) / a;
    return t >= 0 ? t : null;
};

// the general solver path (any convex shape)
Queries._sweepPointVsBodySolver = function (start, dirX, dirY, dirZ, fullLen, body) {
    const pointShape = Queries._scratchPointShape;
    const placedPoint = Queries._scratchPlacedA;
    placedPoint.shape = pointShape;
    placedPoint.position = Queries._scratchPos.set(start.x, start.y, start.z);
    placedPoint.rotation = Queries._identityQuat;

    const placedBody = Queries._scratchPlacedB;
    placedBody.shape = body.shape;
    placedBody.position = Queries._scratchPlacedBPos.copy(body.position);
    placedBody.rotation = body.rotation;

    const support = Queries._scratchSupport;
    support.a = placedPoint; support.b = placedBody;
    support._invRotA.copy(Queries._identityQuat);
    support._invRotB.copy(body.rotation).invert();

    return Queries._advance(support, placedPoint, start, dirX, dirY, dirZ, fullLen);
};

Queries._localRayAABBInto = function (out, body, start, dirX, dirY, dirZ, fullLen) {
    const ex = start.x, ey = start.y, ez = start.z;
    const fx = start.x + dirX, fy = start.y + dirY, fz = start.z + dirZ;
    const invRot = Queries._scratchInvRot.copy(body.rotation).invert();
    out.setEmpty();
    for (let k = 0; k < 2; k++) {
        const wx = k ? fx : ex, wy = k ? fy : ey, wz = k ? fz : ez;
        Queries._scratchCorner.set(wx - body.position.x, wy - body.position.y, wz - body.position.z);
        invRot.transformVectorInPlace(Queries._scratchCorner);
        const cx = Queries._scratchCorner.x, cy = Queries._scratchCorner.y, cz = Queries._scratchCorner.z;
        if (cx < out.min.x) out.min.x = cx; if (cx > out.max.x) out.max.x = cx;
        if (cy < out.min.y) out.min.y = cy; if (cy > out.max.y) out.max.y = cy;
        if (cz < out.min.z) out.min.z = cz; if (cz > out.max.z) out.max.z = cz;
    }
    return out;
};

Queries._sweepPointVsCompound = function (start, dirX, dirY, dirZ, fullLen, body) {
    const shape = body.shape;
    let best = null, bestFraction = Infinity;

    let indices = null;
    if (shape.children.length > Midphase.SMALL_MESH_TRIS) {
        const bvh = ActionPhysics.ensureShapeBVH(shape);
        Queries._localRayAABBInto(Queries._scratchLocalAABB, body, start, dirX, dirY, dirZ, fullLen);
        indices = Queries._scratchLeafList; indices.length = 0;
        bvh.query(Queries._scratchLocalAABB, function (i) { indices.push(i); });
    }
    const count = indices ? indices.length : shape.children.length;

    const childIndices = indices ? indices.slice() : null;
    for (let k = 0; k < count; k++) {
        const child = shape.children[childIndices ? childIndices[k] : k];

        const ct = child.shape.type;
        if (Queries._isMesh(child.shape) || Queries._isCompound(child.shape) || ct === 'box' || ct === 'sphere' || ct === 'capsule') {
            const sub = Queries._childAsBody(body, child);
            const hit = Queries._sweepPointVsBody(start, dirX, dirY, dirZ, fullLen, sub);
            if (hit && hit.fraction < bestFraction) { bestFraction = hit.fraction; best = hit; }
            continue;
        }

        const placedChild = Queries._placedChildInto(Queries._scratchCompoundChild, body, child);

        const placedPoint = Queries._scratchPlacedA;
        placedPoint.shape = Queries._scratchPointShape;
        placedPoint.position = Queries._scratchPos.set(start.x, start.y, start.z);
        placedPoint.rotation = Queries._identityQuat;

        const support = Queries._scratchSupport;
        support.a = placedPoint; support.b = placedChild;
        support._invRotA.copy(Queries._identityQuat);
        support._invRotB.copy(placedChild.rotation).invert();

        const hit = Queries._advance(support, placedPoint, start, dirX, dirY, dirZ, fullLen);
        if (hit && hit.fraction < bestFraction) { bestFraction = hit.fraction; best = hit; }
    }
    return best;
};

Queries._childAsBody = function (parentBody, child) {
    const pos = new Vector3();
    parentBody.rotation.transformVectorInto(child.localPosition, pos);
    pos.addInPlace(parentBody.position);
    const rot = new Quaternion();
    rot.multiplyQuaternions(parentBody.rotation, child.localRotation);
    return {
        shape: child.shape,
        position: pos,
        rotation: rot,
        getAABB: function () { return parentBody.getAABB(); }
    };
};

Queries._sweepPointVsMesh = function (start, dirX, dirY, dirZ, fullLen, body) {
    // Möller–Trumbore against the BVH's candidate triangles, in the mesh's own frame. Two-sided (a mesh is a surface).
    const shape = body.shape, V = shape.vertices, I = shape.indices;
    Queries._rayToLocal(start, dirX, dirY, dirZ, body);
    const ox = Queries._rayLocalO.x, oy = Queries._rayLocalO.y, oz = Queries._rayLocalO.z;
    const lx = Queries._rayLocalD.x, ly = Queries._rayLocalD.y, lz = Queries._rayLocalD.z;
    let bestT = 1, found = false, bnx = 0, bny = 0, bnz = 0;
    const test = function (i) {
        const A = V[I[i * 3]], B = V[I[i * 3 + 1]], C = V[I[i * 3 + 2]];
        const e1x = B.x - A.x, e1y = B.y - A.y, e1z = B.z - A.z, e2x = C.x - A.x, e2y = C.y - A.y, e2z = C.z - A.z;
        const px = ly * e2z - lz * e2y, py = lz * e2x - lx * e2z, pz = lx * e2y - ly * e2x;
        const det = e1x * px + e1y * py + e1z * pz;
        if (Math.abs(det) < 1e-14) return;
        const f = 1 / det, sx = ox - A.x, sy = oy - A.y, sz = oz - A.z;
        const u = f * (sx * px + sy * py + sz * pz);
        if (u < 0 || u > 1) return;
        const qx = sy * e1z - sz * e1y, qy = sz * e1x - sx * e1z, qz = sx * e1y - sy * e1x;
        const v = f * (lx * qx + ly * qy + lz * qz);
        if (v < 0 || u + v > 1) return;
        const t = f * (e2x * qx + e2y * qy + e2z * qz);
        if (t < 0 || t > bestT) return;
        let nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
        if (nx * lx + ny * ly + nz * lz > 0) { nx = -nx; ny = -ny; nz = -nz; }   // face back along the ray
        bestT = t; found = true; bnx = nx; bny = ny; bnz = nz;
    };
    if (shape.triangleCount > Midphase.SMALL_MESH_TRIS) {
        const bvh = ActionPhysics.ensureShapeBVH(shape);
        Queries._localRayAABBInto(Queries._scratchLocalAABB, body, start, dirX, dirY, dirZ, fullLen);
        bvh.query(Queries._scratchLocalAABB, test);
    } else {
        for (let i = 0; i < shape.triangleCount; i++) test(i);
    }
    if (!found) return null;
    return Queries._rayHit(start, dirX, dirY, dirZ, fullLen, body, bestT, bnx, bny, bnz);
};
