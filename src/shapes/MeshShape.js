class MeshShape extends Shape {
    constructor(vertices, indices) {
        super('mesh');
        this.vertices = vertices;
        this.indices = indices;
        this.triangleCount = (indices.length / 3) | 0;
        // A mesh's shape is fixed at construction (to change it, build a new MeshShape), so its local bounds are
        // computed once here. Moving or rotating the body doesn't touch them: RigidBody._recomputeAABB rotates these
        // local bounds into the world every step.
        const box = this._localAABB = new AABB();
        for (let i = 0; i < vertices.length; i++) {
            const p = vertices[i];
            if (p.x < box.min.x) box.min.x = p.x;
            if (p.y < box.min.y) box.min.y = p.y;
            if (p.z < box.min.z) box.min.z = p.z;
            if (p.x > box.max.x) box.max.x = p.x;
            if (p.y > box.max.y) box.max.y = p.y;
            if (p.z > box.max.z) box.max.z = p.z;
        }
    }

    triangleAt(i, outA, outB, outC) {
        const base = i * 3;
        const va = this.vertices[this.indices[base]];
        const vb = this.vertices[this.indices[base + 1]];
        const vc = this.vertices[this.indices[base + 2]];
        outA.copy(va); outB.copy(vb); outC.copy(vc);
    }

    supportInto(out, direction) {
        throw new Error('MeshShape.supportInto: dispatch per-triangle, a mesh is not itself convex');
    }

    localAABBInto(out) {
        const box = this._localAABB;
        out.min.x = box.min.x; out.min.y = box.min.y; out.min.z = box.min.z;
        out.max.x = box.max.x; out.max.y = box.max.y; out.max.z = box.max.z;
        return out;
    }

    volume() { return 0; }

    computeMassData() {
        return { mass: 0, inertia: new Matrix3().zero(), centerOfMass: new Vector3(0, 0, 0) };
    }
}

ActionPhysics.MeshShape = MeshShape;
