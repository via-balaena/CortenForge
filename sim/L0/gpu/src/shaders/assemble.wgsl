// assemble.wgsl — Constraint assembly for the GPU physics pipeline.
//
// Reads contacts from the collision pipeline (PipelineContact buffer) and
// produces constraint rows for the Newton solver: Jacobians (efc_J),
// diagonal regularisation (efc_D), and reference acceleration (efc_aref).
//
// One thread per contact, @workgroup_size(256). Each thread:
//   1. Reads one PipelineContact from the raw f32 buffer.
//   2. Computes an orthonormal tangent frame from the contact normal.
//   3. Emits pyramidal friction rows (condim-dependent row count).
//   4. Computes impedance-based regularisation and KBIP reference accel.
//
// Friction model: pyramidal (MJX-compatible).
//   condim=1 → 1 row  (frictionless normal)
//   condim=3 → 4 rows (2 tangents x 2 facets)
//   condim=4 → 6 rows (2 tangents + 1 torsional x 2 facets)
//
// Jacobian layout: FREE JOINTS ONLY (6 DOFs per body).
//   DOFs 0..3 = translational (world-frame linear velocity)
//   DOFs 3..6 = rotational    (world-frame angular velocity)

// ── Struct definitions ──────────────────────────────────────────────

struct AssemblyParams {
    nv: u32,
    max_contacts: u32,
    max_constraints: u32,
    nbody: u32,
    timestep: f32,
    impratio: f32,
    solref_timeconst: f32,
    solref_dampratio: f32,
    solimp_d0: f32,
    solimp_dwidth: f32,
    solimp_width: f32,
    solimp_midpoint: f32,
    solimp_power: f32,
    n_env: u32,
    _pad1: f32,
    _pad2: f32,
};

struct BodyModel {
    parent: u32,
    depth: u32,
    jnt_adr: u32,
    jnt_num: u32,
    dof_adr: u32,
    dof_num: u32,
    mocap_id: u32,
    rootid: u32,
    pos: vec4<f32>,
    quat: vec4<f32>,
    ipos: vec4<f32>,
    iquat: vec4<f32>,
    inertia: vec4<f32>,
};

struct GeomModel {
    body_id: u32,
    geom_type: u32,
    contype: u32,
    conaffinity: u32,
    pos: vec4<f32>,
    quat: vec4<f32>,
    size: vec4<f32>,
    friction: vec4<f32>,
    sdf_meta_idx: u32,
    condim: u32,
    _pad0: u32,
    _pad1: u32,
};

// NOTE: PipelineContact is NOT declared as a struct because WGSL does not
// support vec3 in storage buffer structs (alignment mismatch). Instead we
// read 12 raw f32 values per contact from the flat buffer. See binding
// group 2, binding 0.

// ── Bindings ────────────────────────────────────────────────────────

// Group 0: Assembly parameters (uniform)
@group(0) @binding(0) var<uniform> params: AssemblyParams;

// Group 1: Static model data (read-only)
@group(1) @binding(0) var<storage, read> geoms: array<GeomModel>;
@group(1) @binding(1) var<storage, read> bodies: array<BodyModel>;
@group(1) @binding(2) var<storage, read> body_invweight0: array<vec4<f32>>;

// Group 2: Collision pipeline outputs + runtime state (read-only)
//   contact_buf: flat f32 array, 12 floats per contact (48 bytes).
//     [0..3]  = point.xyz, depth
//     [4..7]  = normal.xyz, geom1 (bitcast<u32>)
//     [8..11] = friction.xyz, geom2 (bitcast<u32>)
@group(2) @binding(0) var<storage, read> contact_buf: array<f32>;
@group(2) @binding(1) var<storage, read_write> contact_count_buf: array<atomic<u32>>;
@group(2) @binding(2) var<storage, read> body_xpos: array<vec4<f32>>;
@group(2) @binding(3) var<storage, read> body_xquat: array<vec4<f32>>;
@group(2) @binding(4) var<storage, read> qvel: array<f32>;

// Group 3: Constraint outputs (read-write)
//   efc_J:  row-major Jacobian, shape [max_constraints, nv]
//   efc_D:  diagonal regularisation, shape [max_constraints]
//   efc_aref: reference acceleration, shape [max_constraints]
//   constraint_count: atomic counter for allocated rows
@group(3) @binding(0) var<storage, read_write> efc_J: array<f32>;
@group(3) @binding(1) var<storage, read_write> efc_D: array<f32>;
@group(3) @binding(2) var<storage, read_write> efc_aref: array<f32>;
@group(3) @binding(3) var<storage, read_write> constraint_count: array<atomic<u32>>;

// ── Helper: quaternion to rotation matrix ───────────────────────────

/// Convert unit quaternion (x,y,z,w) to 3x3 rotation matrix (column-major).
fn quat_to_mat3(q: vec4<f32>) -> mat3x3<f32> {
    let x = q.x;
    let y = q.y;
    let z = q.z;
    let w = q.w;

    let x2 = x + x;
    let y2 = y + y;
    let z2 = z + z;

    let xx = x * x2;
    let xy = x * y2;
    let xz = x * z2;
    let yy = y * y2;
    let yz = y * z2;
    let zz = z * z2;
    let wx = w * x2;
    let wy = w * y2;
    let wz = w * z2;

    return mat3x3<f32>(
        vec3<f32>(1.0 - (yy + zz), xy + wz, xz - wy),   // column 0
        vec3<f32>(xy - wz, 1.0 - (xx + zz), yz + wx),    // column 1
        vec3<f32>(xz + wy, yz - wx, 1.0 - (xx + yy)),    // column 2
    );
}

// ── Helper: tangent frame from normal ───────────────────────────────

/// Compute orthonormal tangent vectors from a contact normal.
/// Returns [t1, t2] such that {normal, t1, t2} form a right-handed frame.
///
/// GPU tangent-frame convention: picks `(1, 0, 0)` (or `(0, 1, 0)` when
/// `|normal.x| > 0.9`) as reference axis. This agrees with MuJoCo's
/// `mju_makeFrame` on axis-aligned normals (such as a Z-up plane) and differs
/// by an in-plane rotation on oblique normals.
fn compute_tangent_frame(normal: vec3<f32>) -> array<vec3<f32>, 2> {
    // Choose reference axis that is not nearly parallel to the normal.
    let ref_axis = select(vec3<f32>(1.0, 0.0, 0.0),
                          vec3<f32>(0.0, 1.0, 0.0),
                          abs(normal.x) > 0.9);
    let t1 = normalize(cross(normal, ref_axis));
    let t2 = cross(normal, t1);
    return array<vec3<f32>, 2>(t1, t2);
}

// ── Helper: read one PipelineContact from raw f32 buffer ────────────

struct ContactData {
    point: vec3<f32>,
    depth: f32,
    normal: vec3<f32>,
    geom1: u32,
    friction: vec3<f32>,
    geom2: u32,
};

fn read_contact(ci: u32) -> ContactData {
    let base = ci * 12u;
    var c: ContactData;
    c.point   = vec3<f32>(contact_buf[base + 0u],
                          contact_buf[base + 1u],
                          contact_buf[base + 2u]);
    c.depth   = contact_buf[base + 3u];
    c.normal  = vec3<f32>(contact_buf[base + 4u],
                          contact_buf[base + 5u],
                          contact_buf[base + 6u]);
    c.geom1   = bitcast<u32>(contact_buf[base + 7u]);
    c.friction = vec3<f32>(contact_buf[base + 8u],
                           contact_buf[base + 9u],
                           contact_buf[base + 10u]);
    c.geom2   = bitcast<u32>(contact_buf[base + 11u]);
    return c;
}

// ── Helper: zero a Jacobian row ─────────────────────────────────────

fn zero_row(row: u32) {
    let base = row * params.nv;
    for (var k = 0u; k < params.nv; k++) {
        efc_J[base + k] = 0.0;
    }
}

// ── Helper: write Jacobian entries for one body ─────────────────────

/// Write Jacobian entries for body B into a given row.
///
/// `direction` is the force direction (normal, facet, or torsional).
/// `sign` is -1 for body1 (reaction), +1 for body2 (action).
/// `row` is the constraint row index.
/// `body_id` is the contact's body; the entries go to its weld body's dofs.
/// `contact_pt` is the world-space contact point.
/// `normal` is the contact normal (used for torsional angular term).
/// `mu_torsional` is the torsional friction coefficient (0 if not torsional).
/// `torsional_sign` is +1 or -1 for the torsional facet direction.
/// `is_torsional` selects between pure-direction Jacobian (false) and
///   torsional Jacobian (true) which has a different angular term.
fn write_jacobian_body(
    env_id: u32,
    row: u32,
    body_id: u32,
    sign: f32,
    direction: vec3<f32>,
    contact_pt: vec3<f32>,
    normal: vec3<f32>,
    mu_torsional: f32,
    torsional_sign: f32,
    is_torsional: bool,
) {
    // The body's weld body: the nearest body at or above it with joints
    // (MuJoCo's `body_weldid`, `user_objects.cc:2393`), whose dofs move it and
    // in whose frame they turn, as MuJoCo's `mj_jac` takes it
    // (`engine_core_util.c:186-187`). Welded to the world, it has no columns.
    var weld = body_id;
    loop {
        if weld == 0u || bodies[weld].dof_num > 0u { break; }
        weld = bodies[weld].parent;
    }
    if weld == 0u { return; }

    // `row` is ABSOLUTE (env_id·max_constraints + local row), so efc_J indexing
    // below is automatically env-strided. body_xpos/body_xquat are per-env state,
    // so index them at env_id·nbody; `bodies` is shared model data (bare index).
    let dof_adr = bodies[weld].dof_adr;
    let body_off = env_id * params.nbody + weld;
    // The arm as it is, as the CPU's Jacobian (`mj_jac`) takes it.
    let r = contact_pt - body_xpos[body_off].xyz;
    let rot = quat_to_mat3(body_xquat[body_off]);

    let base = row * params.nv;

    if is_torsional {
        // Torsional facet: translational part is the normal direction,
        // angular part includes the torsional friction term.
        efc_J[base + dof_adr + 0u] += sign * normal.x;
        efc_J[base + dof_adr + 1u] += sign * normal.y;
        efc_J[base + dof_adr + 2u] += sign * normal.z;

        // Angular DOFs: dot(normal, cross(omega_i, r)) +/- mu_t * dot(normal, omega_i)
        for (var i = 0u; i < 3u; i++) {
            let omega_i = rot[i]; // column i of rotation matrix
            let torque_arm = dot(normal, cross(omega_i, r));
            let torsion_term = torsional_sign * mu_torsional * dot(normal, omega_i);
            efc_J[base + dof_adr + 3u + i] += sign * (torque_arm + torsion_term);
        }
    } else {
        // Sliding or frictionless: Jacobian in the given direction.
        efc_J[base + dof_adr + 0u] += sign * direction.x;
        efc_J[base + dof_adr + 1u] += sign * direction.y;
        efc_J[base + dof_adr + 2u] += sign * direction.z;

        // Angular DOFs: dot(direction, cross(omega_i, r))
        for (var i = 0u; i < 3u; i++) {
            let omega_i = rot[i]; // column i of rotation matrix
            efc_J[base + dof_adr + 3u + i] += sign * dot(direction, cross(omega_i, r));
        }
    }
}

// ── Helper: impedance sigmoid ───────────────────────────────────────

/// Compute impedance value from violation depth using the solimp sigmoid.
fn compute_impedance(violation: f32) -> f32 {
    let d0 = params.solimp_d0;
    let dwidth = params.solimp_dwidth;
    let width = params.solimp_width;
    let midpoint = params.solimp_midpoint;
    let power = params.solimp_power;

    // Degenerate width: return midpoint of impedance range.
    if width <= 1e-10 {
        return 0.5 * (d0 + dwidth);
    }

    let x = min(violation / width, 1.0);

    if x >= 1.0 {
        return dwidth;
    }
    if x <= 0.0 {
        return d0;
    }

    // Sigmoid interpolation between d0 and dwidth.
    var y: f32;
    if abs(power - 1.0) < 1e-12 {
        // Linear case.
        y = x;
    } else if x <= midpoint {
        // Left branch: y = x^p / midpoint^(p-1)
        y = pow(x, power) / pow(midpoint, power - 1.0);
    } else {
        // Right branch: y = 1 - (1-x)^p / (1-midpoint)^(p-1)
        y = 1.0 - pow(1.0 - x, power) / pow(1.0 - midpoint, power - 1.0);
    }

    let imp = d0 + y * (dwidth - d0);
    return clamp(imp, 0.0001, 0.9999);
}

// ── Helper: compute D and aref for one row ──────────────────────────

/// Compute regularisation (D) and reference acceleration (aref) for a
/// single constraint row.
///
/// `row` — constraint row index.
/// `depth` — penetration depth (>= 0).
/// `body1` — body index for geom1.
/// `body2` — body index for geom2.
/// `is_pyramidal` — true for friction facet rows (scale bodyweight by 1+mu^2).
/// `mu` — friction coefficient for bodyweight scaling.
fn compute_D_aref(
    env_id: u32,
    row: u32,
    depth: f32,
    body1: u32,
    body2: u32,
    is_pyramidal: bool,
    mu: f32,
) {
    let nv = params.nv;

    // ── Impedance from violation depth ──
    let violation = depth;
    let pos = -depth; // negative = penetration
    let imp = compute_impedance(violation);

    // ── diagApprox (bodyweight) ──
    // World body (id=0) has invweight0 = 0 implicitly (buffer must be
    // initialised with 0 for body 0).
    var bw = 0.0;
    if body1 != 0u {
        bw += body_invweight0[body1].x;
    }
    if body2 != 0u {
        bw += body_invweight0[body2].x;
    }
    if is_pyramidal {
        bw *= (1.0 + mu * mu);
    }
    let diag = max(bw, 1e-15);

    // ── Regularisation ──
    var R = max((1.0 - imp) * diag / imp, 1e-15);

    // Pyramidal facet R (the CPU's `regularize_cones`, MuJoCo's
    // `mj_makeImpedance`): every facet's R is Rpy = 2·mu_reg²·R, with
    // R1 = R/impratio and mu_reg = mu·√(R1/R). All facets of a contact share
    // the same bodyweight + impedance, so the per-row R here is the CPU's R
    // of the contact's first facet. Unlike the CPU's, it is kept at 1e-15 or
    // more, as every other row's is: see `gpu_tiny_pyramidal_facet_keeps_its_r_floor`.
    if is_pyramidal {
        let r1 = R / max(params.impratio, 1e-15);
        let mu_reg = mu * sqrt(r1 / R);
        R = max(2.0 * mu_reg * mu_reg * R, 1e-15);
    }

    let D_val = 1.0 / R;

    // ── KBIP (stiffness + damping from solref) ──
    let dmax = clamp(params.solimp_dwidth, 0.0001, 0.9999);
    let timeconst = max(params.solref_timeconst, 2.0 * params.timestep);
    let dampratio = params.solref_dampratio;
    let K = 1.0 / max(dmax * dmax * timeconst * timeconst
                       * dampratio * dampratio, 1e-15);
    let B = 2.0 / max(dmax * timeconst, 1e-15);

    // ── Velocity: vel = J_row . qvel ──
    // `base` is env-strided because `row` is absolute; qvel is per-env state.
    let base = row * nv;
    let qvel_off = env_id * nv;
    var vel = 0.0;
    for (var k = 0u; k < nv; k++) {
        vel += efc_J[base + k] * qvel[qvel_off + k];
    }

    // ── Reference acceleration ──
    let aref_val = -B * vel - K * imp * pos;

    // ── Store ──
    efc_D[row] = D_val;
    efc_aref[row] = aref_val;
}

// ── Main entry point ────────────────────────────────────────────────

@compute @workgroup_size(256)
fn assemble_constraints(@builtin(global_invocation_id) gid: vec3<u32>) {
    let ci = gid.x;
    let env_id = gid.y;
    if env_id >= params.n_env {
        return;
    }

    // 1. Bounds check: clamp atomic count to per-env capacity so overflow in
    //    collision never reads past this env's contact slice into another env.
    let n_contacts = min(atomicLoad(&contact_count_buf[env_id]), params.max_contacts);
    if ci >= n_contacts {
        return;
    }

    // 2. Read contact from raw f32 buffer at this env's contact slot.
    let contact = read_contact(env_id * params.max_contacts + ci);

    // 3. Look up geom properties.
    let g1 = geoms[contact.geom1];
    let g2 = geoms[contact.geom2];
    let condim = min(g1.condim, g2.condim);

    // MuJoCo convention: body2 is the "pushed" body (gets +1 sign).
    // Normal points FROM body1 TO body2.
    //
    // The GPU SDF-plane shader outputs normal = plane_normal (upward for
    // ground). For SDF-plane: geom1 = SDF (free body), geom2 = plane (world).
    // The normal (0,0,1) already points FROM the contact surface TOWARD the
    // plane, which is FROM the free body TO the world — same direction as
    // FROM lower-index body TO higher-index body.
    //
    // We swap body indices so body1 = lower (world), body2 = higher (free
    // body). The normal stays unchanged because it already points from
    // the lower-index body toward the higher-index body.
    //
    // GPU SDF-plane narrowphase emits (geom1 = SDF, geom2 = plane) with the
    // upward plane normal; swapping body indices puts the lower body first
    // without negating the normal. SDF-SDF pairs are pre-ordered by body index
    // in `build_pair_plan` so `body1 <= body2` already holds.
    var normal = contact.normal;
    var body1 = g1.body_id;
    var body2 = g2.body_id;
    if body1 > body2 {
        let tmp = body1;
        body1 = body2;
        body2 = tmp;
        // Normal already points from the lower body toward the higher body
        // (plane normal = upward = from world toward free body). No negate.
    }

    // 4. Compute tangent frame.
    let tangents = compute_tangent_frame(normal);
    let t1 = tangents[0];
    let t2 = tangents[1];

    // 5. Determine row count from condim.
    var n_rows: u32;
    switch condim {
        case 1u: { n_rows = 1u; } // frictionless
        case 3u: { n_rows = 4u; } // 2 tangents x 2 facets
        case 4u: { n_rows = 6u; } // (2 tangents + 1 torsional) x 2 facets
        default: { n_rows = 4u; } // fallback to condim=3
    }

    // 6. Atomically allocate constraint rows within THIS env's row block.
    let local_row_start = atomicAdd(&constraint_count[env_id], n_rows);
    if local_row_start + n_rows > params.max_constraints {
        return;
    }
    // Absolute row base = env_id·max_constraints + local. Used as `row` for every
    // emit below, so all efc_J/efc_D/efc_aref indexing is automatically env-strided
    // (the row-major [max_constraints, nv] layout makes env k's block start here).
    let row_start = env_id * params.max_constraints + local_row_start;

    // 7. Friction coefficients from the contact.
    let mu_slide = contact.friction.x;
    let mu_torsion = contact.friction.y;

    // ── Emit rows ───────────────────────────────────────────────────

    if condim == 1u {
        // ── FRICTIONLESS: single normal row ──
        let row = row_start;
        zero_row(row);

        // Jacobian: direction = normal
        write_jacobian_body(env_id, row, body1, -1.0, normal, contact.point,
                            normal, 0.0, 0.0, false);
        write_jacobian_body(env_id, row, body2,  1.0, normal, contact.point,
                            normal, 0.0, 0.0, false);

        compute_D_aref(env_id, row, contact.depth, body1, body2, false, 0.0);

    } else {
        // ── PYRAMIDAL SLIDING FACETS (condim >= 3) ──
        // 2 tangent directions x 2 facet signs = 4 rows.
        var row_idx = 0u;
        for (var td = 0u; td < 2u; td++) {
            let tangent_d = select(t1, t2, td == 1u);
            for (var facet = 0u; facet < 2u; facet++) {
                let facet_sign = select(1.0, -1.0, facet == 1u);
                let facet_dir = normal + facet_sign * mu_slide * tangent_d;
                let row = row_start + row_idx;

                zero_row(row);

                write_jacobian_body(env_id, row, body1, -1.0, facet_dir, contact.point,
                                    normal, 0.0, 0.0, false);
                write_jacobian_body(env_id, row, body2,  1.0, facet_dir, contact.point,
                                    normal, 0.0, 0.0, false);

                compute_D_aref(env_id, row, contact.depth, body1, body2, true, mu_slide);

                row_idx += 1u;
            }
        }

        // ── TORSIONAL FACETS (condim >= 4) ──
        if condim >= 4u {
            for (var facet = 0u; facet < 2u; facet++) {
                let facet_sign = select(1.0, -1.0, facet == 1u);
                let row = row_start + row_idx;

                zero_row(row);

                // Torsional: translational Jacobian is normal, angular
                // Jacobian includes +/- mu_t * dot(normal, omega_i).
                write_jacobian_body(env_id, row, body1, -1.0, normal, contact.point,
                                    normal, mu_torsion, facet_sign, true);
                write_jacobian_body(env_id, row, body2,  1.0, normal, contact.point,
                                    normal, mu_torsion, facet_sign, true);

                // Diagonal/R-scaling uses mu_slide (mu[0]) for ALL pyramidal
                // facets — the CPU's `regularize_cones` and bw_py both key
                // off mu[0], NOT the per-direction coefficient. Only the Jacobian
                // above uses mu_torsion.
                compute_D_aref(env_id, row, contact.depth, body1, body2, true, mu_slide);

                row_idx += 1u;
            }
        }
    }
}
