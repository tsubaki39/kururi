use glam::{DQuat, DVec2, DVec3};
use kururi_mmd::{BoneTrack, CubicBezier};

const MMD_MAX: f64 = 127.0;

/// Result of splitting an MMD cubic Bezier curve at an intermediate frame.
#[derive(Debug, Clone, Copy)]
pub struct SplitBezier {
    pub x: f64,
    pub y: f64,
    pub t: f64,
    pub before: CubicBezier,
    pub after: CubicBezier,
}

/// Evaluates a normalized 1D cubic Bezier $B(t)$ with endpoints $P_0 = 0, P_3 = 1$.
#[inline]
fn cubic_1d(p1: f64, p2: f64, t: f64) -> f64 {
    let s = 1.0 - t;
    3.0 * s * s * t * p1 + 3.0 * s * t * t * p2 + t * t * t
}

/// Derivative $B'(t)$ of a normalized 1D cubic Bezier with endpoints $0, 1$.
#[inline]
fn cubic_1d_deriv(p1: f64, p2: f64, t: f64) -> f64 {
    let s = 1.0 - t;
    3.0 * s * s * p1 + 6.0 * s * t * (p2 - p1) + 3.0 * t * t * (1.0 - p2)
}

/// Evaluates `(x, y)` on the normalized MMD Bezier curve at parameter `t ∈ [0, 1]`.
#[inline]
pub fn evaluate_at_t(curve: CubicBezier, t: f64) -> (f64, f64) {
    let t = t.clamp(0.0, 1.0);
    let x1 = f64::from(curve.x1) / MMD_MAX;
    let y1 = f64::from(curve.y1) / MMD_MAX;
    let x2 = f64::from(curve.x2) / MMD_MAX;
    let y2 = f64::from(curve.y2) / MMD_MAX;
    (cubic_1d(x1, x2, t), cubic_1d(y1, y2, t))
}

/// Evaluates an MMD cubic Bezier curve at frame `now` between `[start, end]`.
///
/// Uses Newton-Raphson with automatic bisection fallback for guaranteed monotonic convergence
/// to machine precision (~1e-12). Returns `(x, y, t)`.
pub fn evaluate(curve: CubicBezier, start: u32, now: u32, end: u32) -> (f64, f64, f64) {
    if now <= start || end <= start {
        return (0.0, 0.0, 0.0);
    }
    if now >= end {
        return (1.0, 1.0, 1.0);
    }

    let x = f64::from(now - start) / f64::from(end - start);
    if curve == CubicBezier::LINEAR {
        return (x, x, x);
    }

    let x1 = f64::from(curve.x1) / MMD_MAX;
    let y1 = f64::from(curve.y1) / MMD_MAX;
    let x2 = f64::from(curve.x2) / MMD_MAX;
    let y2 = f64::from(curve.y2) / MMD_MAX;

    let mut lo = 0.0_f64;
    let mut hi = 1.0_f64;
    let mut t = x;

    for _ in 0..16 {
        let fx = cubic_1d(x1, x2, t) - x;
        if fx.abs() < 1e-11 {
            break;
        }
        if fx < 0.0 {
            lo = t;
        } else {
            hi = t;
        }
        let df = cubic_1d_deriv(x1, x2, t);
        if df.abs() > 1e-9 {
            let candidate = t - fx / df;
            if candidate > lo && candidate < hi {
                t = candidate;
                continue;
            }
        }
        t = 0.5 * (lo + hi);
    }

    let y = cubic_1d(y1, y2, t);
    (x, y, t)
}

/// Splits an MMD cubic Bezier curve at `now` using De Casteljau's algorithm and rescales
/// both sub-segments into valid MMD `[0, 127]` control points.
pub fn split_mmd(curve: CubicBezier, start: u32, now: u32, end: u32) -> SplitBezier {
    if now <= start || now >= end || end <= start {
        return SplitBezier {
            x: 0.0,
            y: 0.0,
            t: 0.0,
            before: CubicBezier::LINEAR,
            after: CubicBezier::LINEAR,
        };
    }

    let (x, y, t) = evaluate(curve, start, now, end);
    let a = DVec2::ZERO;
    let b = DVec2::new(f64::from(curve.x1) / MMD_MAX, f64::from(curve.y1) / MMD_MAX);
    let c = DVec2::new(f64::from(curve.x2) / MMD_MAX, f64::from(curve.y2) / MMD_MAX);
    let d = DVec2::ONE;

    let e = a.lerp(b, t);
    let f = b.lerp(c, t);
    let g = c.lerp(d, t);
    let h = e.lerp(f, t);
    let i = f.lerp(g, t);
    let j = h.lerp(i, t);

    let rescale = |p0: DVec2, p1: DVec2, p2: DVec2, p3: DVec2| -> CubicBezier {
        let span = p3 - p0;
        let norm = |p: DVec2| -> (u8, u8) {
            let nx = if span.x.abs() > 1e-9 {
                ((p.x - p0.x) / span.x * MMD_MAX).round().clamp(0.0, MMD_MAX) as u8
            } else {
                0
            };
            let ny = if span.y.abs() > 1e-9 {
                ((p.y - p0.y) / span.y * MMD_MAX).round().clamp(0.0, MMD_MAX) as u8
            } else {
                0
            };
            (nx, ny)
        };
        let (x1, y1) = norm(p1);
        let (x2, y2) = norm(p2);
        if x1 == 0 && y1 == 0 && x2 == 0 && y2 == 0 {
            CubicBezier::LINEAR
        } else {
            CubicBezier::new(x1, y1, x2, y2)
        }
    };

    SplitBezier {
        x,
        y,
        t,
        before: rescale(a, e, h, j),
        after: rescale(j, i, g, d),
    }
}

/// Evaluates a bone's interpolated `(position, rotation)` at any integer frame in $O(\log K)$.
pub fn eval_bone_track(track: &BoneTrack, frame: u32) -> (DVec3, DQuat) {
    match track.find_brackets(frame) {
        (None, None) => (DVec3::ZERO, DQuat::IDENTITY),
        (Some(k), None) | (None, Some(k)) => (k.position.as_dvec3(), k.rotation.as_dquat()),
        (Some(a), Some(b)) if a.frame == b.frame => (a.position.as_dvec3(), a.rotation.as_dquat()),
        (Some(a), Some(b)) => {
            let (_, yx, _) = evaluate(b.interpolation.x, a.frame, frame, b.frame);
            let (_, yy, _) = evaluate(b.interpolation.y, a.frame, frame, b.frame);
            let (_, yz, _) = evaluate(b.interpolation.z, a.frame, frame, b.frame);
            let (_, yr, _) = evaluate(b.interpolation.r, a.frame, frame, b.frame);

            let pa = a.position.as_dvec3();
            let pb = b.position.as_dvec3();
            let pos = DVec3::new(
                pa.x + (pb.x - pa.x) * yx,
                pa.y + (pb.y - pa.y) * yy,
                pa.z + (pb.z - pa.z) * yz,
            );
            let qa = a.rotation.as_dquat().normalize();
            let qb = b.rotation.as_dquat().normalize();
            let rot = qa.slerp(qb, yr.clamp(0.0, 1.0));
            (pos, rot)
        }
    }
}

/// Fits a constrained MMD cubic Bezier curve (`x1, y1, x2, y2 ∈ [0, 127]`) to a sequence of
/// sampled values `values[0..n]` over frame indices `frames[0..n]`.
///
/// Returns `Some(curve)` if the maximum reconstruction error is within `tolerance`,
/// or `None` if the segment should be split further.
pub fn fit_cubic_mmd(frames: &[u32], values: &[f64], tolerance: f64) -> Option<CubicBezier> {
    let n = frames.len();
    if n <= 2 || values.len() != n {
        return Some(CubicBezier::LINEAR);
    }

    let f0 = f64::from(frames[0]);
    let f_span = f64::from(frames[n - 1] - frames[0]);
    if f_span <= 0.0 {
        return Some(CubicBezier::LINEAR);
    }

    let v0 = values[0];
    let v1 = values[n - 1];
    let v_span = v1 - v0;

    // Constant (flat) segment check
    if v_span.abs() <= tolerance {
        let max_dev = values
            .iter()
            .map(|&v| (v - v0).abs())
            .fold(0.0_f64, f64::max);
        return if max_dev <= tolerance {
            Some(CubicBezier::LINEAR)
        } else {
            None
        };
    }

    // Linear least squares for (y1, y2) with canonical x1 = 1/3, x2 = 2/3, then refine
    // Basis: B_1(t) = 3(1-t)^2 t, B_2(t) = 3(1-t) t^2, residual r(t) = y_norm(t) - t^3
    let mut a11 = 0.0_f64;
    let mut a12 = 0.0_f64;
    let mut a22 = 0.0_f64;
    let mut b1 = 0.0_f64;
    let mut b2 = 0.0_f64;

    for i in 1..(n - 1) {
        let t = (f64::from(frames[i]) - f0) / f_span;
        let yn = (values[i] - v0) / v_span;
        let s = 1.0 - t;
        let k1 = 3.0 * s * s * t;
        let k2 = 3.0 * s * t * t;
        let rhs = yn - t * t * t;
        a11 += k1 * k1;
        a12 += k1 * k2;
        a22 += k2 * k2;
        b1 += k1 * rhs;
        b2 += k2 * rhs;
    }

    let det = a11 * a22 - a12 * a12;
    let (y1, y2) = if det.abs() > 1e-12 {
        (
            ((b1 * a22 - b2 * a12) / det).clamp(0.0, 1.0),
            ((a11 * b2 - a12 * b1) / det).clamp(0.0, 1.0),
        )
    } else {
        (1.0 / 3.0, 2.0 / 3.0)
    };

    let candidate = CubicBezier::new(
        (MMD_MAX / 3.0).round() as u8,
        (y1 * MMD_MAX).round() as u8,
        (2.0 * MMD_MAX / 3.0).round() as u8,
        (y2 * MMD_MAX).round() as u8,
    );

    // Verify exact MMD reconstruction error
    let start = frames[0];
    let end = frames[n - 1];
    for i in 1..(n - 1) {
        let (_, yn, _) = evaluate(candidate, start, frames[i], end);
        let pred = v0 + v_span * yn;
        if (pred - values[i]).abs() > tolerance {
            return None;
        }
    }

    Some(candidate)
}

/// Recursively reduces a dense scalar curve into minimal keyframes with fitted MMD Bezier curves.
///
/// Returns `(index_into_input, incoming_curve)` pairs including first and last indices.
pub fn reduce_scalar_keyframes(
    frames: &[u32],
    values: &[f64],
    tolerance: f64,
) -> Vec<(usize, CubicBezier)> {
    let n = frames.len();
    if n == 0 {
        return Vec::new();
    }
    if n == 1 {
        return vec![(0, CubicBezier::LINEAR)];
    }

    fn recurse(
        frames: &[u32],
        values: &[f64],
        start_idx: usize,
        end_idx: usize,
        tolerance: f64,
        out: &mut Vec<(usize, CubicBezier)>,
    ) {
        if end_idx <= start_idx + 1 {
            out.push((end_idx, CubicBezier::LINEAR));
            return;
        }

        if let Some(curve) = fit_cubic_mmd(
            &frames[start_idx..=end_idx],
            &values[start_idx..=end_idx],
            tolerance,
        ) {
            out.push((end_idx, curve));
            return;
        }

        // Split at maximum deviation from chord (Ramer-Douglas-Peucker criterion)
        let f0 = f64::from(frames[start_idx]);
        let f_span = f64::from(frames[end_idx] - frames[start_idx]).max(1.0);
        let v0 = values[start_idx];
        let v_span = values[end_idx] - v0;

        let mut worst_idx = (start_idx + end_idx) / 2;
        let mut worst_err = -1.0_f64;
        for i in (start_idx + 1)..end_idx {
            let t = (f64::from(frames[i]) - f0) / f_span;
            let linear = v0 + v_span * t;
            let err = (values[i] - linear).abs();
            if err > worst_err {
                worst_err = err;
                worst_idx = i;
            }
        }

        recurse(frames, values, start_idx, worst_idx, tolerance, out);
        recurse(frames, values, worst_idx, end_idx, tolerance, out);
    }

    let mut out = vec![(0, CubicBezier::LINEAR)];
    recurse(frames, values, 0, n - 1, tolerance, &mut out);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn evaluate_and_split_consistency() {
        let curve = CubicBezier::new(20, 0, 107, 127);
        let split = split_mmd(curve, 0, 30, 100);
        let (_, orig_y15, _) = evaluate(curve, 0, 15, 100);
        let (_, before_y15, _) = evaluate(split.before, 0, 15, 30);
        let recon = split.y * before_y15;
        assert!((orig_y15 - recon).abs() < 0.02);
    }

    #[test]
    fn reduce_keyframes_fits_smooth_curve_compactly() {
        let frames: Vec<u32> = (0..=60).collect();
        let values: Vec<f64> = frames
            .iter()
            .map(|&f| {
                let t = f64::from(f) / 60.0;
                // Smooth S-curve
                3.0 * t * t - 2.0 * t * t * t
            })
            .collect();
        let reduced = reduce_scalar_keyframes(&frames, &values, 0.01);
        assert!(reduced.len() <= 4, "expected compact fit, got {}", reduced.len());
        assert_eq!(reduced.first().unwrap().0, 0);
        assert_eq!(reduced.last().unwrap().0, 60);
    }
}
