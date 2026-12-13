// The constitutive law, per element: `sim-soft`'s compressible Yeoh, which is
// its neo-Hookean when C₂ = 0 (`sim/L0/soft/src/material/yeoh.rs`,
// `neo_hookean.rs`):
//
//     Ψ(F) = μ/2 (I₁ − 3) − μ ln J + C₂ (I₁ − 3)² + λ/2 (ln J)²
//     P(F) = μ (F − F⁻ᵀ) + 4 C₂ (I₁ − 3) F + λ ln J F⁻ᵀ
//
// plus a deviatoric Kelvin–Voigt viscosity η, the material's own loss:
//
//     σ_v = 2η dev D,   D = sym(Ḟ F⁻¹),   P_v = σ_v cof F
//
// It is stress from the rate of deformation, so it vanishes at rest. It does
// not move a frictionless seated reading; a frictional one depends on the path
// it took, which the viscosity changes (plan §16p).
//
// It is written in the displacement gradient `H = F − I` (plan §6): each
// quantity that is zero at rest (`J − 1`, `I₁ − 3`, `F − F⁻ᵀ`, `ln J`) is built
// from `H` directly, never as a difference of two numbers near 1.
//
// Selective averaged nodal pressure (plan §15c) evaluates the terms carrying
// μ and C₂ per element and averages only the λ term over nodes, so the two
// parts are written separately: "the μ terms" and "the λ term". A volumetric
// stabilization takes part of the λ term at each element's own volume instead
// (plan §16y, `shared/anp.rs`).

/// One element's material. `#[repr(C)]` with five scalars (20 bytes at
/// `f32`), so it can sit in a GPU buffer as is.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// Shear modulus μ (Pa).
    pub mu: R,
    /// Lamé's first parameter λ (Pa): the volumetric stiffness.
    pub lambda: R,
    /// Yeoh's C₂ (Pa). Zero gives neo-Hookean.
    pub c2: R,
    /// The deviatoric Kelvin–Voigt viscosity η (Pa·s). Zero gives an
    /// elastic material.
    pub viscosity: R,
    /// Mass density ρ (kg/m³).
    pub density: R,
}

/// Whether a dilation `J − 1` means an inverted or degenerate volume,
/// `J ≤ 0`.
///
/// An explicit comparison, never a `NaN` test: WGSL lets an implementation
/// assume `NaN` and infinity never occur (plan §13d rule 2), so an inversion
/// must be caught before it reaches `ln J`.
#[must_use]
pub const fn is_inverted(dilation: R) -> bool {
    dilation <= -1.0
}

/// The dilation `J − 1`, or 0 where `J ≤ 0`.
///
/// The guard for the operand of `ln J` and `1 / J`: both arms of a WGSL
/// `select` are evaluated, so the operand is guarded, not the result. An
/// inverted element's stress is then finite and meaningless; [`is_inverted`]
/// is what reports it.
#[must_use]
pub const fn guarded_dilation(dilation: R) -> R {
    if dilation > -1.0 { dilation } else { 0.0 }
}

/// `ln(1 + x)` for `x > −1`, without forming `1 + x` where `x` is small:
/// `x` less its [`ln_1p_correction`] for `|x| ≤ 0.25`, and [`ln`] of `1 + x`
/// elsewhere.
#[must_use]
pub fn ln_1p(x: R) -> R {
    let series = x - ln_1p_correction(x);
    let direct = ln(1.0 + x);
    if x.abs() <= 0.25 { series } else { direct }
}

/// `x − ln(1 + x)`, for the `x` its callers give it: in `[√½ − 1, √2 − 1)`
/// from [`ln`], and in `[−0.25, 0.25]` from [`ln_1p`].
///
/// `ln(1 + x)` is then `x` less this small correction, so its rounding error
/// falls on the correction alone (fdlibm's arrangement). With
/// `s = x / (2 + x)`, `ln(1 + x) = 2 atanh(s)` and `2s = x − s·x`, so the
/// correction is `x²/2 − s (x²/2 + R)` with `R = 2 (s²/3 + s⁴/5 + …)`, summed
/// here to `s²⁰/21`. Over those `x`, `|s| ≤ 0.172`, and the first term left
/// out is below `10⁻¹⁸` of `ln(1 + x)`. Further out it is not: at `x = −0.42`,
/// `|s|` is 0.266 and that term about `10⁻¹⁴`.
// The coefficients are 1/3, 1/5, …, 1/21 to f64 precision, more than f32
// holds; the partial sums are named for the power each starts at.
#[allow(clippy::excessive_precision, clippy::similar_names)]
#[must_use]
pub fn ln_1p_correction(x: R) -> R {
    let s = x / (2.0 + x);
    let z = s * s;
    // Horner's rule, from the s²¹ term down: `tail_k` sums the terms from
    // `sᵏ / k` on, divided by `sᵏ`.
    let tail_19 = 0.047_619_047_619_047_616 * z + 0.052_631_578_947_368_42;
    let tail_17 = tail_19 * z + 0.058_823_529_411_764_705;
    let tail_15 = tail_17 * z + 0.066_666_666_666_666_67;
    let tail_13 = tail_15 * z + 0.076_923_076_923_076_93;
    let tail_11 = tail_13 * z + 0.090_909_090_909_090_91;
    let tail_9 = tail_11 * z + 0.111_111_111_111_111_11;
    let tail_7 = tail_9 * z + 0.142_857_142_857_142_85;
    let tail_5 = tail_7 * z + 0.2;
    let tail_3 = tail_5 * z + 0.333_333_333_333_333_3;
    let r = 2.0 * z * tail_3;
    let half_square = 0.5 * x * x;
    half_square - s * (half_square + r)
}

/// `ln v`, written here rather than left to each backend's logarithm, so the
/// CPU and the GPU evaluate the same expression. The subset has no `ln`.
///
/// `v` is clamped to `[2⁻¹²⁶, 2¹²⁷]`, f32's normal range, at both
/// precisions. Outside it the result saturates, at about −87.3 and 88.0: an
/// infinite or overflowing `J` reads 88.0, at f64 too. A run that blows up
/// still stops, on its monitors and step estimate (`RunError::NonFinite`),
/// not on this. On the CPU and in PTX a `NaN` stays a `NaN`; WGSL's `clamp`
/// makes no such promise, and WGSL may assume no `NaN` occurs, so callers
/// guard the operand (plan §13d rule 2). Then `v = m · 2ᵉ` with `m` in
/// `[√½, √2)`, found by scaling with powers of two, which is exact:
/// - seven steps of [`ln_scale_down`] bring a `v ≥ 1` below 2;
/// - seven of [`ln_scale_up`] bring a `v < 1` to 1 or above;
/// - one halves an `m ≥ √2`.
///
/// No step can overflow: it multiplies by `2ᵏ` only once `v < 2`.
/// `ln v = e ln 2 + ln m`. Here `f = m − 1` is exact (Sterbenz's lemma),
/// `ln m = f − c` with `c` its [`ln_1p_correction`], and `ln 2` is split in
/// two so that `e` times the high part, 15 bits, is exact. They are added as
/// fdlibm adds them, the small terms first: `e ln2_high − ((c − e ln2_low) − f)`.
// The subset has no `std` constants, so √2 is a literal (`approx_constant`),
// and fdlibm's low part of `ln 2` keeps every digit it prints
// (`excessive_precision`), which each precision rounds for itself.
#[allow(clippy::excessive_precision, clippy::approx_constant)]
#[must_use]
pub fn ln(v: R) -> R {
    let v0 = v.clamp(1.175_494_350_822_287_5e-38, 1.701_411_834_604_692_3e38);
    let [v1, e1] = ln_scale_down(v0, 0.0, 5.421_010_862_427_522e-20, 64.0);
    let [v2, e2] = ln_scale_down(v1, e1, 2.328_306_436_538_696_3e-10, 32.0);
    let [v3, e3] = ln_scale_down(v2, e2, 0.000_015_258_789_062_5, 16.0);
    let [v4, e4] = ln_scale_down(v3, e3, 0.003_906_25, 8.0);
    let [v5, e5] = ln_scale_down(v4, e4, 0.062_5, 4.0);
    let [v6, e6] = ln_scale_down(v5, e5, 0.25, 2.0);
    let [v7, e7] = ln_scale_down(v6, e6, 0.5, 1.0);
    let [v8, e8] = ln_scale_up(v7, e7, 18_446_744_073_709_551_616.0, 64.0);
    let [v9, e9] = ln_scale_up(v8, e8, 4_294_967_296.0, 32.0);
    let [v10, e10] = ln_scale_up(v9, e9, 65_536.0, 16.0);
    let [v11, e11] = ln_scale_up(v10, e10, 256.0, 8.0);
    let [v12, e12] = ln_scale_up(v11, e11, 16.0, 4.0);
    let [v13, e13] = ln_scale_up(v12, e12, 4.0, 2.0);
    let [v14, e14] = ln_scale_up(v13, e13, 2.0, 1.0);
    let high = v14 >= 1.414_213_562_373_095_1;
    let m = if high { v14 * 0.5 } else { v14 };
    let e = if high { e14 + 1.0 } else { e14 };
    let f = m - 1.0;
    e * 0.693_145_751_953_125 - ((ln_1p_correction(f) - e * 1.428_606_820_309_417_232e-6) - f)
}

/// One of [`ln`]'s steps down: `[v · 2⁻ᵏ, e + k]` where that scaled `v` is
/// still at least 1, else `[v, e]`. `inverse` is `2⁻ᵏ`.
#[must_use]
pub const fn ln_scale_down(v: R, e: R, inverse: R, k: R) -> [R; 2] {
    let scaled = v * inverse;
    let take = scaled >= 1.0;
    [if take { scaled } else { v }, if take { e + k } else { e }]
}

/// One of [`ln`]'s steps up: `[v · 2ᵏ, e − k]` where that scaled `v` is
/// still below 2, else `[v, e]`. `power` is `2ᵏ`; `v` is below 2 here, so
/// the product is finite.
#[must_use]
pub const fn ln_scale_up(v: R, e: R, power: R, k: R) -> [R; 2] {
    let scaled = v * power;
    let take = scaled < 2.0;
    [if take { scaled } else { v }, if take { e - k } else { e }]
}

/// `J − 1 = det(I + H) − 1`, by expansion: `tr H + m₂(H) + det H`, with
/// `m₂` the sum of `H`'s principal 2×2 minors.
#[must_use]
pub const fn gradient_dilation(h: [R; 9]) -> R {
    mat3_trace(h) + (mat3_principal_minors(h) + mat3_det(h))
}

/// `cof F = cof(I + H) = (1 + tr H) I − Hᵀ + cof H`, the cofactor of the
/// deformation gradient, which is `J F⁻ᵀ`.
#[must_use]
pub const fn deformation_cofactor(h: [R; 9]) -> [R; 9] {
    mat3_add_scaled_identity(
        mat3_sub(mat3_cofactor(h), mat3_transpose(h)),
        1.0 + mat3_trace(h),
    )
}

/// The μ terms of the first Piola–Kirchhoff stress:
/// `μ (F − F⁻ᵀ) + 4 C₂ (I₁ − 3) F`.
///
/// `F − F⁻ᵀ = (J F − cof F) / J`, and
/// `J F − cof F = H + Hᵀ + (m₂ + det H) I + (J − 1) H − cof H`, every term of
/// which vanishes at rest. `I₁ − 3 = 2 tr H + ‖H‖²`. The Yeoh term is added
/// to the neo-Hookean one, not folded into a combined coefficient, so C₂ = 0
/// adds exactly zero.
#[must_use]
pub const fn first_piola_mu_terms(h: [R; 9], material: Material) -> [R; 9] {
    let beyond_trace = mat3_principal_minors(h) + mat3_det(h);
    let dilation = guarded_dilation(mat3_trace(h) + beyond_trace);
    let numerator = mat3_add_scaled_identity(
        mat3_sub(
            mat3_add(mat3_add(h, mat3_transpose(h)), mat3_scale(h, dilation)),
            mat3_cofactor(h),
        ),
        beyond_trace,
    );
    let neo_hookean = mat3_scale(numerator, material.mu / (1.0 + dilation));
    let i1_minus_3 = 2.0 * mat3_trace(h) + mat3_frobenius_squared(h);
    let yeoh = mat3_scale(
        mat3_add_scaled_identity(h, 1.0),
        4.0 * material.c2 * i1_minus_3,
    );
    mat3_add(neo_hookean, yeoh)
}

/// The viscous first Piola–Kirchhoff stress, `P_v = 2η dev(D) cof F`, from the
/// displacement gradient `h = F − I` and its rate `rate = Ḟ`.
///
/// `D = sym(L)` with `L = Ḟ F⁻¹ = Ḟ (cof F)ᵀ / J`, and `P_v = J σ_v F⁻ᵀ =
/// σ_v cof F`. Its power, `P_v : Ḟ = 2η J |dev D|²`, is never negative, and it
/// vanishes for a rigid motion (`D = 0`) and for a pure change of volume
/// (`dev D = 0`).
#[must_use]
pub const fn first_piola_viscous(h: [R; 9], rate: [R; 9], viscosity: R) -> [R; 9] {
    let cofactor = deformation_cofactor(h);
    let jacobian = 1.0 + guarded_dilation(gradient_dilation(h));
    let velocity_gradient = mat3_scale(mat3_mul(rate, mat3_transpose(cofactor)), 1.0 / jacobian);
    let stretching = mat3_scale(
        mat3_add(velocity_gradient, mat3_transpose(velocity_gradient)),
        0.5,
    );
    let deviator = mat3_add_scaled_identity(stretching, -mat3_trace(stretching) / 3.0);
    mat3_mul(mat3_scale(deviator, 2.0 * viscosity), cofactor)
}

/// The full first Piola–Kirchhoff stress, `P(F)`.
///
/// The μ terms plus the λ term `λ ln J F⁻ᵀ`. The explicit solver does not
/// use it (it averages the λ term over nodes); it is the definition the split
/// must add up to.
#[must_use]
pub fn first_piola(h: [R; 9], material: Material) -> [R; 9] {
    let dilation = guarded_dilation(gradient_dilation(h));
    let lambda_term = mat3_scale(
        deformation_cofactor(h),
        material.lambda * ln_1p(dilation) / (1.0 + dilation),
    );
    mat3_add(first_piola_mu_terms(h, material), lambda_term)
}

/// The μ terms' energy density, `μ/2 (I₁ − 3) − μ ln J + C₂ (I₁ − 3)²`,
/// as `μ/2 ‖H‖² − μ (m₂ + det H) + μ ((J − 1) − ln J) + C₂ (I₁ − 3)²`.
#[must_use]
pub fn energy_density_mu_terms(h: [R; 9], material: Material) -> R {
    let beyond_trace = mat3_principal_minors(h) + mat3_det(h);
    let dilation = guarded_dilation(mat3_trace(h) + beyond_trace);
    let squared = mat3_frobenius_squared(h);
    let i1_minus_3 = 2.0 * mat3_trace(h) + squared;
    0.5 * material.mu * squared - material.mu * beyond_trace
        + material.mu * (dilation - ln_1p(dilation))
        + material.c2 * i1_minus_3 * i1_minus_3
}

/// The λ term's energy density at dilation `J − 1`: `λ/2 (ln J)²`.
#[must_use]
pub fn energy_density_lambda_term(dilation: R, lambda: R) -> R {
    let ln_j = ln_1p(guarded_dilation(dilation));
    0.5 * lambda * ln_j * ln_j
}

/// The full energy density `Ψ(F)`.
#[must_use]
pub fn energy_density(h: [R; 9], material: Material) -> R {
    energy_density_mu_terms(h, material)
        + energy_density_lambda_term(gradient_dilation(h), material.lambda)
}

/// The λ term's pressure at dilation `J − 1`: `U′(J) = λ ln J / J`, where
/// `U = λ/2 (ln J)²`.
#[must_use]
pub fn pressure_lambda_term(dilation: R, lambda: R) -> R {
    let guarded = guarded_dilation(dilation);
    lambda * ln_1p(guarded) / (1.0 + guarded)
}
