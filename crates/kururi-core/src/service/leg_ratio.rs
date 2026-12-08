use crate::rig::SizingRig;

/// Computed sizing scale factors for a single character dataset.
#[derive(Debug, Clone, Copy)]
pub struct LegRatios {
    pub original_xz_ratio: f64,
    pub original_y_ratio: f64,
    pub heads_tall_ratio: f64,
    /// Effective XZ scaling applied to movement bones (shared across multi-character jobs).
    pub xz_ratio: f64,
    /// Effective Y scaling applied to movement bones.
    pub y_ratio: f64,
}

impl Default for LegRatios {
    fn default() -> Self {
        Self {
            original_xz_ratio: 1.0,
            original_y_ratio: 1.0,
            heads_tall_ratio: 1.0,
            xz_ratio: 1.0,
            y_ratio: 1.0,
        }
    }
}

/// Computes raw anatomical leg-length & proportion ratios between source and target rigs.
pub fn compute_raw_leg_ratios(org_rig: &SizingRig, rep_rig: &SizingRig) -> LegRatios {
    let required = ["左足", "左ひざ", "左足首", "センター"];
    let has_all = required
        .iter()
        .all(|&b| org_rig.id(b).is_some() && rep_rig.id(b).is_some());

    if !has_all {
        return LegRatios::default();
    }

    let org_p = org_rig.proportions;
    let rep_p = rep_rig.proportions;

    let xz = (rep_p.leg_length / org_p.leg_length.max(1e-6)).clamp(0.05, 10.0);
    let y = (rep_p.leg_y_span / org_p.leg_y_span.max(1e-6)).clamp(0.05, 10.0);
    let ht = (org_p.heads_tall / rep_p.heads_tall.max(1e-6)).clamp(0.1, 10.0);

    LegRatios {
        original_xz_ratio: xz,
        original_y_ratio: y,
        heads_tall_ratio: ht,
        xz_ratio: xz,
        y_ratio: y,
    }
}

/// Harmonizes XZ ratios across all datasets in a single or multi-character job.
pub fn finalize_group_leg_ratios(ratios: &mut [LegRatios], move_correction_ratio: f64) {
    if ratios.is_empty() {
        return;
    }
    let mul = move_correction_ratio.max(0.0);
    if ratios.len() == 1 {
        ratios[0].xz_ratio = ratios[0].original_xz_ratio * mul;
        ratios[0].y_ratio = ratios[0].original_y_ratio;
    } else {
        let mean_xz: f64 =
            ratios.iter().map(|r| r.original_xz_ratio).sum::<f64>() / (ratios.len() as f64);
        let shared_xz = mean_xz.min(1.2) * mul;
        for r in ratios.iter_mut() {
            r.xz_ratio = shared_xz;
            r.y_ratio = r.original_y_ratio;
        }
    }
}
