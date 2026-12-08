use kururi_core::MorphRule;

use crate::i18n_ui::UiText;
use crate::state::AppState;

pub fn show(ui: &mut egui::Ui, state: &mut AppState, t: &UiText) {
    ui.horizontal(|ui| {
        for idx in 0..state.datasets.len() {
            if ui
                .selectable_label(
                    state.selected_dataset == idx,
                    format!("{} #{}", t.lbl_character, idx + 1),
                )
                .clicked()
            {
                state.selected_dataset = idx;
            }
        }
    });
    ui.separator();

    let ds_idx = state.selected_dataset.min(state.datasets.len() - 1);
    let ds = &mut state.datasets[ds_idx];

    egui::ScrollArea::vertical().show(ui, |ui| {
        // Morph Remapping Section
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.strong(t.lbl_morph_section);
                if ui.button(t.lbl_morph_add_rule).clicked() {
                    ds.morphs.push(MorphRule {
                        source: String::new(),
                        target: String::new(),
                        scale: 1.0,
                    });
                }
                if ui.button(t.lbl_morph_fill_missing).clicked()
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
            });

            // Quick visual summary of motion morph availability in target model
            if let (Some(mm), Some(tm)) = (&ds.motion_meta, &ds.target_meta) {
                let missing_cnt = mm
                    .morph_names
                    .iter()
                    .filter(|m| !tm.morph_names.iter().any(|x| x == *m))
                    .count();
                ui.weak(format!(
                    "Motion morphs: {} total | ● {} matched | ▲ {} missing in target",
                    mm.morph_names.len(),
                    mm.morph_names.len().saturating_sub(missing_cnt),
                    missing_cnt
                ));
            }

            let target_morphs: Vec<String> = ds
                .target_meta
                .as_ref()
                .map(|m| m.morph_names.clone())
                .unwrap_or_default();

            let mut to_remove = None;
            for (i, rule) in ds.morphs.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("#{}:", i + 1));
                    ui.add_sized([140.0, 20.0], egui::TextEdit::singleline(&mut rule.source).hint_text("Source morph"));
                    ui.label("->");
                    ui.add_sized([140.0, 20.0], egui::TextEdit::singleline(&mut rule.target).hint_text("Target morph"));
                    if !target_morphs.is_empty() {
                        egui::ComboBox::from_id_salt(format!("tgt_morph_{ds_idx}_{i}"))
                            .selected_text("Pick")
                            .width(90.0)
                            .show_ui(ui, |ui| {
                                for tm in &target_morphs {
                                    ui.selectable_value(&mut rule.target, tm.clone(), tm);
                                }
                            });
                    }
                    ui.add(egui::Slider::new(&mut rule.scale, 0.0..=3.0).step_by(0.05));
                    if ui.small_button("X").clicked() {
                        to_remove = Some(i);
                    }
                });
            }
            if let Some(idx) = to_remove {
                ds.morphs.remove(idx);
            }
        });

        ui.add_space(10.0);

        // Custom Bone Aliases Section
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(t.lbl_alias_section);
            if let Some(tm) = &ds.target_meta
                && !tm.missing_standard_bones.is_empty()
            {
                ui.colored_label(
                    egui::Color32::from_rgb(240, 180, 90),
                    format!(
                        "Target missing standard bones: {}",
                        tm.missing_standard_bones.join(", ")
                    ),
                );
            }

            ui.horizontal(|ui| {
                if ui.button(t.lbl_alias_add_source).clicked() {
                    ds.source_aliases.push((String::new(), String::new()));
                }
                if ui.button(t.lbl_alias_add_target).clicked() {
                    ds.target_aliases.push((String::new(), String::new()));
                }
            });

            if !ds.source_aliases.is_empty() {
                ui.label("Source Model Aliases:");
                let mut rm = None;
                for (i, (alias, canonical)) in ds.source_aliases.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.add_sized([160.0, 20.0], egui::TextEdit::singleline(alias).hint_text("Model bone"));
                        ui.label("->");
                        ui.add_sized([160.0, 20.0], egui::TextEdit::singleline(canonical).hint_text("Canonical MMD"));
                        if ui.small_button("X").clicked() {
                            rm = Some(i);
                        }
                    });
                }
                if let Some(i) = rm {
                    ds.source_aliases.remove(i);
                }
            }

            if !ds.target_aliases.is_empty() {
                ui.label("Target Model Aliases:");
                let mut rm = None;
                for (i, (alias, canonical)) in ds.target_aliases.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.add_sized([160.0, 20.0], egui::TextEdit::singleline(alias).hint_text("Model bone"));
                        ui.label("->");
                        ui.add_sized([160.0, 20.0], egui::TextEdit::singleline(canonical).hint_text("Canonical MMD"));
                        if ui.small_button("X").clicked() {
                            rm = Some(i);
                        }
                    });
                }
                if let Some(i) = rm {
                    ds.target_aliases.remove(i);
                }
            }
        });
    });
}
