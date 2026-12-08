use std::f64::consts::TAU;

use glam::DQuat;

/// First-order exponential low-pass filter using `Option<f64>` state (no sentinel bug on negative values).
#[derive(Debug, Clone)]
pub struct LowPassFilter {
    alpha: f64,
    prev_raw: Option<f64>,
    prev_filtered: Option<f64>,
}

impl LowPassFilter {
    pub fn new(alpha: f64) -> Self {
        Self {
            alpha: alpha.clamp(1e-6, 1.0),
            prev_raw: None,
            prev_filtered: None,
        }
    }

    pub fn last_raw(&self) -> Option<f64> {
        self.prev_raw
    }

    pub fn filter(&mut self, value: f64, alpha: f64) -> f64 {
        self.alpha = alpha.clamp(1e-6, 1.0);
        let filtered = match self.prev_filtered {
            None => value,
            Some(prev) => self.alpha * value + (1.0 - self.alpha) * prev,
        };
        self.prev_raw = Some(value);
        self.prev_filtered = Some(filtered);
        filtered
    }

    pub fn hold(&mut self, value: f64) -> f64 {
        self.prev_raw = Some(value);
        self.prev_filtered = Some(value);
        value
    }
}

/// Adaptive 1-Euro low-pass filter for scalar signals.
#[derive(Debug, Clone)]
pub struct OneEuroFilter {
    freq: f64,
    min_cutoff: f64,
    beta: f64,
    d_cutoff: f64,
    x_filter: LowPassFilter,
    dx_filter: LowPassFilter,
    last_time: Option<f64>,
}

impl OneEuroFilter {
    pub fn new(freq: f64, min_cutoff: f64, beta: f64, d_cutoff: f64) -> Self {
        let freq = freq.max(1e-3);
        let min_cutoff = min_cutoff.max(1e-4);
        let d_cutoff = d_cutoff.max(1e-4);
        let mut f = Self {
            freq,
            min_cutoff,
            beta: beta.max(0.0),
            d_cutoff,
            x_filter: LowPassFilter::new(1.0),
            dx_filter: LowPassFilter::new(1.0),
            last_time: None,
        };
        let a_min = f.alpha(min_cutoff);
        let a_d = f.alpha(d_cutoff);
        f.x_filter = LowPassFilter::new(a_min);
        f.dx_filter = LowPassFilter::new(a_d);
        f
    }

    #[inline]
    fn alpha(&self, cutoff: f64) -> f64 {
        let te = 1.0 / self.freq;
        let tau = 1.0 / (TAU * cutoff);
        1.0 / (1.0 + tau / te)
    }

    /// Filters a new scalar sample at `timestamp` (in seconds).
    pub fn filter(&mut self, value: f64, timestamp: f64) -> f64 {
        if let Some(prev_t) = self.last_time {
            let dt = timestamp - prev_t;
            if dt > 1e-9 {
                self.freq = 1.0 / dt;
            }
        }
        self.last_time = Some(timestamp);

        let dx = match self.x_filter.last_raw() {
            None => 0.0,
            Some(prev) => {
                if (prev - value).abs() < 1e-12 {
                    return self.x_filter.hold(value);
                }
                (value - prev) * self.freq
            }
        };
        let edx = self.dx_filter.filter(dx, self.alpha(self.d_cutoff));
        let cutoff = self.min_cutoff + self.beta * edx.abs();
        self.x_filter.filter(value, self.alpha(cutoff))
    }
}

/// Adaptive 1-Euro filter directly in quaternion space $SO(3)$ using angular velocity & SLERP.
///
/// Avoids Euler gimbal lock and $\pm 180^\circ$ wraparound discontinuities.
#[derive(Debug, Clone)]
pub struct QuatOneEuroFilter {
    freq: f64,
    min_cutoff: f64,
    beta: f64,
    d_cutoff: f64,
    prev_raw: Option<DQuat>,
    prev_filtered: Option<DQuat>,
    speed_filter: LowPassFilter,
    last_time: Option<f64>,
}

impl QuatOneEuroFilter {
    pub fn new(freq: f64, min_cutoff: f64, beta: f64, d_cutoff: f64) -> Self {
        Self {
            freq: freq.max(1e-3),
            min_cutoff: min_cutoff.max(1e-4),
            beta: beta.max(0.0),
            d_cutoff: d_cutoff.max(1e-4),
            prev_raw: None,
            prev_filtered: None,
            speed_filter: LowPassFilter::new(1.0),
            last_time: None,
        }
    }

    #[inline]
    fn alpha(&self, cutoff: f64) -> f64 {
        let te = 1.0 / self.freq;
        let tau = 1.0 / (TAU * cutoff);
        (1.0 / (1.0 + tau / te)).clamp(1e-6, 1.0)
    }

    /// Filters a unit quaternion sample at `timestamp` (in seconds).
    pub fn filter(&mut self, q: DQuat, timestamp: f64) -> DQuat {
        let mut q = q.normalize();
        if let Some(prev_t) = self.last_time {
            let dt = timestamp - prev_t;
            if dt > 1e-9 {
                self.freq = 1.0 / dt;
            }
        }
        self.last_time = Some(timestamp);

        let (prev_raw, prev_filt) = match (self.prev_raw, self.prev_filtered) {
            (Some(r), Some(f)) => (r, f),
            _ => {
                self.prev_raw = Some(q);
                self.prev_filtered = Some(q);
                return q;
            }
        };

        // Ensure shortest hemisphere relative to previous filtered orientation
        if prev_filt.dot(q) < 0.0 {
            q = -q;
        }
        let dot_raw = prev_raw.dot(q).abs().clamp(0.0, 1.0);
        let angular_speed = (2.0 * dot_raw.acos()) * self.freq;
        let filtered_speed = self
            .speed_filter
            .filter(angular_speed, self.alpha(self.d_cutoff));
        let cutoff = self.min_cutoff + self.beta * filtered_speed;
        let a = self.alpha(cutoff);

        let out = prev_filt.slerp(q, a).normalize();
        self.prev_raw = Some(q);
        self.prev_filtered = Some(out);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_euro_handles_negative_values_without_resetting() {
        let mut f = OneEuroFilter::new(30.0, 1.0, 0.0, 1.0);
        let y0 = f.filter(-10.0, 0.0);
        let y1 = f.filter(-20.0, 1.0 / 30.0);
        assert!((y0 - (-10.0)).abs() < 1e-9);
        // Must smooth between -10 and -20, NOT reset to -20!
        assert!(y1 < -10.0 && y1 > -19.5, "got {y1}");
    }

    #[test]
    fn quat_one_euro_smooths_across_180_boundary() {
        let mut f = QuatOneEuroFilter::new(30.0, 1.5, 0.0, 1.0);
        let q1 = DQuat::from_rotation_y(175.0_f64.to_radians());
        let q2 = DQuat::from_rotation_y((-175.0_f64).to_radians());
        let out1 = f.filter(q1, 0.0);
        let out2 = f.filter(q2, 1.0 / 30.0);
        // Shortest path across 180 deg is 10 deg, so filtered output stays near ±180 deg, not 0 deg!
        let angle_to_q1 = 2.0 * out1.dot(out2).abs().clamp(0.0, 1.0).acos().to_degrees();
        assert!(angle_to_q1 < 10.0, "unexpected jump of {angle_to_q1} deg");
    }
}
