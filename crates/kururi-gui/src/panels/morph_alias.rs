use egui::RichText;
use kururi_core::MorphRule;

use crate::panels::{card, card_header, empty_state_box, pill_badge, sub_card};
use crate::state::AppState;
use crate::theme::Palette;

pub fn show(ui: &mut egui::Ui, state: &mut AppState, p: &Palette) {
    ui.horizontal_wrapped(|ui| {
        for idx in 0..state.datasets.len() {
            if ui
                .selectable_label(
                    state.selected_dataset == idx,
                    format!("{} #{}", tr!("sizing.character"), idx + 1),
                )
                .clicked()
            {
                state.selected_dataset = idx;
            }
        }
    });
    ui.add_space(8.0);

    let ds_idx = state.selected_dataset.min(state.datasets.len() - 1);
    let ds = &mut state.datasets[ds_idx];

    egui::ScrollArea::vertical().show(ui, |ui| {
        // Card 1: Full-width Morph Remapping Section
        card(ui, p, |ui| {
            card_header(ui, p, tr!("morph.section"), |ui| {
                if ui.button(tr!("morph.fill_missing")).clicked()
                    && let (Some(mm), Some(tm)) = (&ds.motion_meta, &ds.target_meta)
                {
                    for m_name in &mm.morph_names {
                        let missing = !tm.morph_names.iter().any(|x| x == m_name);
                        let already = ds.morphs.iter().any(|r| &r.source == m_name);
                        if missing && !already {
                            ds.morphs.push(MorphRule {
                                source: m_name.clone(),
                                target: String::new(),
                                scale: 1.0,
                            });
                        }
                    }
                }
                if ui.button(tr!("morph.add_rule")).clicked() {
                    ds.morphs.push(MorphRule {
                        source: String::new(),
                        target: String::new(),
                        scale: 1.0,
                    });
                }
            });

            if let (Some(mm), Some(tm)) = (&ds.motion_meta, &ds.target_meta) {
                let missing_cnt = mm
                    .morph_names
                    .iter()
                    .filter(|m| !tm.morph_names.iter().any(|x| x == *m))
                    .count();
                pill_badge(
                    ui,
                    tr!(
                        "morph.coverage",
                        total = mm.morph_names.len(),
                        matched = mm.morph_names.len().saturating_sub(missing_cnt),
                        missing = missing_cnt
                    ),
                    if missing_cnt == 0 { p.success } else { p.warn },
                    if missing_cnt == 0 {
                        p.success_bg
                    } else {
                        p.warn_bg
                    },
                );
                ui.add_space(6.0);
            }

            if ds.morphs.is_empty() {
                empty_state_box(ui, p, tr!("morph.empty_hint"));
            } else {
                let target_morphs: Vec<String> = ds
                    .target_meta
                    .as_ref()
                    .map(|m| m.morph_names.clone())
                    .unwrap_or_default();

                let mut to_remove = None;
                for (i, rule) in ds.morphs.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("#{}", i + 1))
                                .size(12.5)
                                .color(p.text_muted),
                        );
                        ui.add_sized(
                            [180.0, 26.0],
                            egui::TextEdit::singleline(&mut rule.source)
                                .hint_text(tr!("morph.hint_source")),
                        );
                        ui.label(RichText::new("→").color(p.text_muted));
                        ui.add_sized(
                            [180.0, 26.0],
                            egui::TextEdit::singleline(&mut rule.target)
                                .hint_text(tr!("morph.hint_target")),
                        );
                        if !target_morphs.is_empty() {
                            egui::ComboBox::from_id_salt(format!("tgt_morph_{ds_idx}_{i}"))
                                .selected_text(tr!("btn.pick"))
                                .width(92.0)
                                .show_ui(ui, |ui| {
                                    for tm in &target_morphs {
                                        ui.selectable_value(&mut rule.target, tm.clone(), tm);
                                    }
                                });
                        }
                        ui.add(egui::Slider::new(&mut rule.scale, 0.0..=3.0).step_by(0.05));
                        if ui.add_sized([26.0, 26.0], egui::Button::new("×")).clicked() {
                            to_remove = Some(i);
                        }
                    });
                }
                if let Some(idx) = to_remove {
                    ds.morphs.remove(idx);
                }
            }
        });

        ui.add_space(12.0);

        // Card 2: Full-width Custom Bone Aliases Section
        card(ui, p, |ui| {
            card_header(ui, p, tr!("alias.section"), |ui| {
                if ui.button(tr!("alias.add_target")).clicked() {
                    ds.target_aliases.push((String::new(), String::new()));
                }
                if ui.button(tr!("alias.add_source")).clicked() {
                    ds.source_aliases.push((String::new(), String::new()));
                }
            });

            if let Some(tm) = &ds.target_meta
                && !tm.missing_standard_bones.is_empty()
            {
                pill_badge(
                    ui,
                    tr!(
                        "alias.missing_standard_bones",
                        list = tm.missing_standard_bones.join(", ")
                    ),
                    p.warn,
                    p.warn_bg,
                );
                ui.add_space(6.0);
            }

            if ds.source_aliases.is_empty() && ds.target_aliases.is_empty() {
                empty_state_box(ui, p, tr!("alias.empty_hint"));
            } else {
                if !ds.source_aliases.is_empty() {
                    sub_card(ui, p, |ui| {
                        ui.label(
                            RichText::new(tr!("alias.source_header"))
                                .strong()
                                .color(p.text_secondary),
                        );
                        ui.add_space(4.0);
                        let mut rm = None;
                        for (i, (alias, canonical)) in ds.source_aliases.iter_mut().enumerate() {
                            ui.horizontal(|ui| {
                                ui.add_sized(
                                    [200.0, 26.0],
                                    egui::TextEdit::singleline(alias)
                                        .hint_text(tr!("alias.hint_model_bone")),
                                );
                                ui.label(RichText::new("→").color(p.text_muted));
                                ui.add_sized(
                                    [200.0, 26.0],
                                    egui::TextEdit::singleline(canonical)
                                        .hint_text(tr!("alias.hint_canonical_mmd")),
                                );
                                if ui.add_sized([26.0, 26.0], egui::Button::new("×")).clicked() {
                                    rm = Some(i);
                                }
                            });
                        }
                        if let Some(i) = rm {
                            ds.source_aliases.remove(i);
                        }
                    });
                    ui.add_space(8.0);
                }

                if !ds.target_aliases.is_empty() {
                    sub_card(ui, p, |ui| {
                        ui.label(
                            RichText::new(tr!("alias.target_header"))
                                .strong()
                                .color(p.text_secondary),
                        );
                        ui.add_space(4.0);
                        let mut rm = None;
                        for (i, (alias, canonical)) in ds.target_aliases.iter_mut().enumerate() {
                            ui.horizontal(|ui| {
                                ui.add_sized(
                                    [200.0, 26.0],
                                    egui::TextEdit::singleline(alias)
                                        .hint_text(tr!("alias.hint_model_bone")),
                                );
                                ui.label(RichText::new("→").color(p.text_muted));
                                ui.add_sized(
                                    [200.0, 26.0],
                                    egui::TextEdit::singleline(canonical)
                                        .hint_text(tr!("alias.hint_canonical_mmd")),
                                );
                                if ui.add_sized([26.0, 26.0], egui::Button::new("×")).clicked() {
                                    rm = Some(i);
                                }
                            });
                        }
                        if let Some(i) = rm {
                            ds.target_aliases.remove(i);
                        }
                    });
                }
            }
        });
    });
}
