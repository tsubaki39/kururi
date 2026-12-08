use std::collections::BTreeMap;

use kururi_mmd::{MorphKeyframe, MorphTrack, VmdMotion};

use crate::config::MorphRule;

/// Applies morph rename, scale, 1-to-many split, and many-to-1 additive merge rules.
///
/// Rules are evaluated against a snapshot of the original morph tracks so chained or
/// swapped names (e.g. `A -> B`, `B -> A`) behave deterministically without clobbering.
pub fn apply_morph_rules(motion: &mut VmdMotion, rules: &[MorphRule]) -> usize {
    if rules.is_empty() || motion.morphs.is_empty() {
        return 0;
    }

    let mut original_sources: BTreeMap<String, MorphTrack> = BTreeMap::new();
    let mut accumulated: BTreeMap<String, BTreeMap<u32, f32>> = BTreeMap::new();

    for rule in rules {
        if let Some(track) = motion.morphs.get(&rule.source) {
            original_sources
                .entry(rule.source.clone())
                .or_insert_with(|| track.clone());
        }
        if rule.source != rule.target
            && let Some(track) = motion.morphs.get(&rule.target)
        {
            let map = accumulated.entry(rule.target.clone()).or_default();
            for kf in track.keyframes() {
                map.entry(kf.frame).or_insert(kf.weight);
            }
        }
    }

    for rule in rules {
        motion.morphs.remove(&rule.source);
        motion.morphs.remove(&rule.target);
    }

    let mut applied = 0usize;
    for rule in rules {
        let Some(src_track) = original_sources.get(&rule.source) else {
            continue;
        };
        let target_map = accumulated.entry(rule.target.clone()).or_default();
        for kf in src_track.keyframes() {
            let scaled = kf.weight * rule.scale;
            *target_map.entry(kf.frame).or_insert(0.0) += scaled;
        }
        applied += 1;
    }

    for (target_name, frame_map) in accumulated {
        let mut track = MorphTrack::new();
        let kfs: Vec<MorphKeyframe> = frame_map
            .into_iter()
            .map(|(frame, weight)| MorphKeyframe { frame, weight })
            .collect();
        track.set_keyframes(kfs);
        motion.morphs.insert(target_name, track);
    }

    applied
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_track(pairs: &[(u32, f32)]) -> MorphTrack {
        let mut t = MorphTrack::new();
        for &(frame, weight) in pairs {
            t.insert(MorphKeyframe { frame, weight });
        }
        t
    }

    #[test]
    fn morph_one_to_many_and_many_to_one_merge() {
        let mut motion = VmdMotion::default();
        motion
            .morphs
            .insert("A".into(), make_track(&[(0, 1.0), (5, 0.5)]));
        motion
            .morphs
            .insert("B".into(), make_track(&[(5, 0.25), (10, 0.8)]));

        let rules = vec![
            MorphRule {
                source: "A".into(),
                target: "B".into(),
                scale: 0.5,
            },
            MorphRule {
                source: "A".into(),
                target: "C".into(),
                scale: 2.0,
            },
        ];

        apply_morph_rules(&mut motion, &rules);
        assert!(!motion.morphs.contains_key("A"));
        assert!((motion.morphs["B"].evaluate(0) - 0.5).abs() < 1e-6);
        assert!((motion.morphs["B"].evaluate(5) - 0.5).abs() < 1e-6); // 0.25 + 0.5*0.5
        assert!((motion.morphs["B"].evaluate(10) - 0.8).abs() < 1e-6);
        assert!((motion.morphs["C"].evaluate(0) - 2.0).abs() < 1e-6);
        assert!((motion.morphs["C"].evaluate(5) - 1.0).abs() < 1e-6);
    }
}
