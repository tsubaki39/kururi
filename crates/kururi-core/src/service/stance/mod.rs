pub mod arm;
pub mod center;
pub mod leg;
pub mod shoulder;
pub mod trunk;
pub mod twist;

use kururi_mmd::VmdMotion;

use crate::config::{QualityOptions, StanceOptions};
use crate::rig::SizingRig;
use crate::service::leg_ratio::LegRatios;

/// Outcome metadata from running stance passes on a single character dataset.
#[derive(Debug, Clone, Default)]
pub struct StanceResult {
    pub arm_sizing_skipped: bool,
    pub executed_passes: Vec<&'static str>,
}

/// Runs all enabled stance retargeting passes in strict anatomical dependency order.
#[allow(clippy::too_many_arguments)]
pub fn execute_stance_sizing(
    org_rig: &SizingRig,
    rep_rig: &SizingRig,
    org_motion: &VmdMotion,
    rep_motion: &mut VmdMotion,
    ratios: LegRatios,
    stance: &StanceOptions,
    quality: &QualityOptions,
) -> StanceResult {
    let mut res = StanceResult::default();
    if rep_motion.bone_frame_count() == 0 {
        return res;
    }

    if stance.enabled {
        if stance.center_xz {
            center::adjust_center_xz(org_rig, rep_rig, org_motion, rep_motion, ratios);
            res.executed_passes.push("center_xz");
        }
        if stance.upper_body {
            trunk::adjust_upper_body(org_rig, rep_rig, rep_motion);
            res.executed_passes.push("upper_body");
        }
        if stance.lower_body {
            trunk::adjust_lower_body(org_rig, rep_rig, rep_motion);
            res.executed_passes.push("lower_body");
        }
        if stance.leg_ik {
            leg::adjust_leg_ik_stance(org_rig, rep_rig, org_motion, rep_motion);
            res.executed_passes.push("leg_ik");
        }
        if stance.toe {
            leg::adjust_toe_stance(org_rig, rep_rig, rep_motion);
            res.executed_passes.push("toe");
        }
        if stance.toe_ik {
            leg::adjust_toe_ik_stance(org_rig, rep_rig, rep_motion);
            res.executed_passes.push("toe_ik");
        }
    }

    let can_arm = (org_rig.can_arm_sizing && rep_rig.can_arm_sizing)
        || stance.skip_arm_structure_check;
    if can_arm {
        if stance.enabled && stance.shoulder {
            shoulder::adjust_shoulder_stance(org_rig, rep_rig, rep_motion);
            res.executed_passes.push("shoulder");
        }
        if stance.arm_stance {
            arm::adjust_arm_stance(org_rig, rep_rig, rep_motion);
            res.executed_passes.push("arm_stance");
        }
        if stance.twist_dispersion {
            twist::spread_twist(rep_rig, rep_motion, quality);
            res.executed_passes.push("twist_dispersion");
        }
        if stance.enabled && stance.center_y {
            center::adjust_center_y(org_rig, rep_rig, org_motion, rep_motion, ratios);
            res.executed_passes.push("center_y");
        }
    } else {
        res.arm_sizing_skipped = true;
    }

    res
}
