use crate::state::AppState;

pub fn show(ui: &mut egui::Ui, state: &mut AppState) {
    let ds_idx = state.selected_dataset.min(state.datasets.len() - 1);

    egui::ScrollArea::vertical().show(ui, |ui| {
        // Per-character Rigid Body Collision Avoidance
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.strong(format!(
                    "{} ({} #{})",
                    tr!("arm.avoidance_section"),
                    tr!("sizing.character"),
                    ds_idx + 1
                ));
                for idx in 0..state.datasets.len() {
                    if ui
                        .selectable_label(state.selected_dataset == idx, format!("#{}", idx + 1))
                        .clicked()
                    {
                        state.selected_dataset = idx;
                    }
                }
            });

            let ds = &mut state.datasets[ds_idx];
            ui.checkbox(&mut ds.avoidance.enabled, tr!("arm.avoidance_enable"));
            ui.add_enabled_ui(ds.avoidance.enabled, |ui| {
                ui.checkbox(&mut ds.avoidance.auto_head, tr!("arm.avoidance_auto_head"));
                ui.horizontal(|ui| {
                    ui.label(tr!("arm.avoidance_margin"));
                    ui.add(
                        egui::Slider::new(&mut ds.avoidance.margin_scale, 0.85..=1.50)
                            .step_by(0.01),
                    );
                });

                ui.add_space(4.0);
                ui.label(tr!("arm.avoidance_rbs"));

                if let Some(meta) = &ds.target_meta {
                    if meta.static_rigidbodies.is_empty() {
                        ui.weak(tr!("arm.no_static_rbs"));
                    } else {
                        egui::ScrollArea::vertical()
                            .id_salt("rb_scroll")
                            .max_height(150.0)
                            .show(ui, |ui| {
                                ui.horizontal_wrapped(|ui| {
                                    for rb_name in &meta.static_rigidbodies {
                                        let mut selected = ds
                                            .avoidance
                                            .target_rigidbodies
                                            .iter()
                                            .any(|r| r == rb_name);
                                        if ui.checkbox(&mut selected, rb_name).changed() {
                                            if selected {
                                                ds.avoidance
                                                    .target_rigidbodies
                                                    .push(rb_name.clone());
                                            } else {
                                                ds.avoidance
                                                    .target_rigidbodies
                                                    .retain(|r| r != rb_name);
                                            }
                                        }
                                    }
                                });
                            });
                    }
                } else {
                    ui.weak(tr!("arm.load_target_pmx_hint"));
                }
            });
        });

        ui.add_space(10.0);

        // Shared Cross-Character Arm Alignment
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(tr!("arm.alignment_section"));
            ui.checkbox(&mut state.arm_alignment.enabled, tr!("arm.alignment_enable"));
            ui.add_enabled_ui(state.arm_alignment.enabled, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut state.arm_alignment.wrist, tr!("arm.align_wrist"));
                    ui.checkbox(&mut state.arm_alignment.finger, tr!("arm.align_finger"));
                    ui.checkbox(&mut state.arm_alignment.floor, tr!("arm.align_floor"));
                    ui.checkbox(
                        &mut state.arm_alignment.allow_shoulder_ik,
                        tr!("arm.allow_shoulder_ik"),
                    );
                });

                egui::Grid::new("align_sliders")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label(tr!("arm.wrist_dist"));
                        ui.add(
                            egui::Slider::new(&mut state.arm_alignment.wrist_distance, 0.3..=6.0)
                                .step_by(0.1),
                        );
                        ui.end_row();

                        ui.label(tr!("arm.finger_dist"));
                        ui.add(
                            egui::Slider::new(&mut state.arm_alignment.finger_distance, 0.3..=5.0)
                                .step_by(0.1),
                        );
                        ui.end_row();

                        ui.label(tr!("arm.floor_dist"));
                        ui.add(
                            egui::Slider::new(&mut state.arm_alignment.floor_distance, 0.3..=5.0)
                                .step_by(0.1),
                        );
                        ui.end_row();

                        ui.label(tr!("arm.blend_window"));
                        ui.add(
                            egui::Slider::new(&mut state.arm_alignment.blend_window, 0.05..=1.0)
                                .step_by(0.05),
                        );
                        ui.end_row();
                    });
            });
        });
    });
}
