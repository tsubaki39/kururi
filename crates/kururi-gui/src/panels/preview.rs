use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::mpsc::Sender;

use egui::{Align, Color32, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use glam::{DMat4, DVec3, DVec4};
use kururi_core::collision::RigidBodyWorldTransform;
use kururi_core::kinematics::eval_chain_fk;
use kururi_core::{RigRigidBody, SizingRig};
use kururi_mmd::{RigidBodyShape, VmdMotion};

use crate::panels::primary_button;
use crate::state::{AppState, LogLevel, PreviewCamera, PreviewMode};
use crate::theme::Palette;
use crate::worker::{UiEvent, spawn_preview_build};

/// Standard anatomical bone connections rendered in the 3D skeleton preview.
const SKELETON_EDGES: &[(&str, &str)] = &[
    ("センター", "上半身"),
    ("上半身", "上半身2"),
    ("上半身2", "首"),
    ("上半身", "首"),
    ("首", "頭"),
    ("頭", "頭頂実体"),
    ("上半身2", "左肩"),
    ("左肩", "左腕"),
    ("左腕", "左ひじ"),
    ("左ひじ", "左手首"),
    ("上半身2", "右肩"),
    ("右肩", "右腕"),
    ("右腕", "右ひじ"),
    ("右ひじ", "右手首"),
    ("センター", "下半身"),
    ("下半身", "左足"),
    ("左足", "左ひざ"),
    ("左ひざ", "左足首"),
    ("左足首", "左つま先実体"),
    ("下半身", "右足"),
    ("右足", "右ひざ"),
    ("右ひざ", "右足首"),
    ("右足首", "右つま先実体"),
];

pub fn show(
    ui: &mut egui::Ui,
    ctx: &egui::Context,
    state: &mut AppState,
    p: &Palette,
    tx: &Sender<UiEvent>,
) {
    let col_src = Color32::from_rgb(59, 130, 246);
    let col_tgt = Color32::from_rgb(16, 185, 129);
    let col_rb = Color32::from_rgb(245, 158, 11);

    // Compact elevated toolbar card
    Frame::new()
        .fill(p.card_bg)
        .stroke(Stroke::new(1.0, p.border))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::symmetric(14, 10))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                if primary_button(ui, p, !state.is_busy, tr!("preview.load")).clicked() {
                    match state.to_job_config() {
                        Ok(cfg) => {
                            state.is_busy = true;
                            state.progress_message = tr!("preview.building").into();
                            spawn_preview_build(
                                cfg,
                                state.selected_dataset,
                                state.locale,
                                tx.clone(),
                                ctx.clone(),
                            );
                        }
                        Err(err) => {
                            state.show_logs = true;
                            state.push_log(LogLevel::Error, err);
                        }
                    }
                }

                ui.separator();
                ui.selectable_value(
                    &mut state.preview_mode,
                    PreviewMode::SideBySide,
                    tr!("preview.mode_side"),
                );
                ui.selectable_value(
                    &mut state.preview_mode,
                    PreviewMode::Overlay,
                    tr!("preview.mode_overlay"),
                );
                ui.selectable_value(
                    &mut state.preview_mode,
                    PreviewMode::TargetOnly,
                    tr!("preview.mode_target"),
                );
                ui.separator();
                ui.checkbox(&mut state.preview_show_rigidbodies, tr!("preview.show_rb"));

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.button(tr!("preview.reset_cam")).clicked() {
                        state.preview_camera = PreviewCamera::default();
                    }
                    if ui.button(tr!("preview.view_side")).clicked() {
                        state.preview_camera.yaw = FRAC_PI_2;
                        state.preview_camera.pitch = 0.08;
                    }
                    if ui.button(tr!("preview.view_front")).clicked() {
                        state.preview_camera.yaw = 0.0;
                        state.preview_camera.pitch = 0.08;
                    }
                });
            });

            ui.add_space(6.0);

            // Playback scrubber + colored legend dots
            let max_frame = state
                .preview_bundle
                .as_ref()
                .map(|b| b.max_frame)
                .unwrap_or(0);
            ui.horizontal_wrapped(|ui| {
                let play_lbl = if state.preview_playing {
                    tr!("preview.pause")
                } else {
                    tr!("preview.play")
                };
                if ui.button(play_lbl).clicked() && max_frame > 0 {
                    state.preview_playing = !state.preview_playing;
                }
                ui.label(tr!("preview.frame"));
                ui.add(egui::Slider::new(
                    &mut state.preview_frame,
                    0..=max_frame.max(1),
                ));

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    for (col, label) in [
                        (col_rb, tr!("preview.legend_rb")),
                        (col_tgt, tr!("preview.legend_target")),
                        (col_src, tr!("preview.legend_source")),
                    ] {
                        ui.label(RichText::new(label).size(12.0).color(p.text_secondary));
                        let (dot_r, _) = ui.allocate_exact_size(Vec2::splat(9.0), Sense::hover());
                        ui.painter().circle_filled(dot_r.center(), 4.0, col);
                    }
                });
            });
        });

    ui.add_space(10.0);

    let max_frame = state
        .preview_bundle
        .as_ref()
        .map(|b| b.max_frame)
        .unwrap_or(0);
    if state.preview_playing && max_frame > 0 {
        state.preview_frame = (state.preview_frame + 1) % (max_frame + 1);
        ctx.request_repaint_after(std::time::Duration::from_millis(33));
    }

    // 3D viewport area
    let avail = ui.available_size();
    let (rect, response) =
        ui.allocate_exact_size(avail.max(Vec2::new(200.0, 260.0)), Sense::click_and_drag());

    // Orbit / pan / zoom mouse interaction
    if response.dragged_by(egui::PointerButton::Primary) {
        let delta = response.drag_delta();
        state.preview_camera.yaw -= f64::from(delta.x) * 0.008;
        state.preview_camera.pitch = (state.preview_camera.pitch + f64::from(delta.y) * 0.008)
            .clamp(-1.45, 1.45);
    }
    if response.dragged_by(egui::PointerButton::Secondary) {
        let delta = response.drag_delta();
        let scale = state.preview_camera.distance * 0.002;
        state.preview_camera.target[0] -= f64::from(delta.x) * scale;
        state.preview_camera.target[1] += f64::from(delta.y) * scale;
    }
    if response.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll.abs() > 0.1 {
            state.preview_camera.distance = (state.preview_camera.distance
                * (1.0 - f64::from(scroll) * 0.0015))
                .clamp(4.0, 180.0);
        }
    }
    if response.double_clicked() {
        state.preview_camera = PreviewCamera::default();
    }

    let painter = ui.painter_at(rect);
    let bg = if state.dark_mode {
        Color32::from_rgb(16, 20, 28)
    } else {
        Color32::from_rgb(236, 240, 247)
    };
    painter.rect_filled(rect, 10.0, bg);
    painter.rect_stroke(
        rect,
        10.0,
        Stroke::new(1.0, p.border),
        egui::StrokeKind::Inside,
    );

    let vp = build_orbit_vp(&state.preview_camera, rect);
    draw_ground_grid(&painter, rect, &vp, state.dark_mode);

    // Subtle bottom-left controls HUD pill
    let hud_bg = if state.dark_mode {
        Color32::from_rgba_unmultiplied(24, 29, 39, 210)
    } else {
        Color32::from_rgba_unmultiplied(255, 255, 255, 225)
    };
    let hint_galley = painter.layout_no_wrap(
        tr!("preview.hint").to_owned(),
        egui::FontId::proportional(11.5),
        p.text_secondary,
    );
    let hint_pos = Pos2::new(rect.left() + 14.0, rect.bottom() - hint_galley.size().y - 12.0);
    let hint_bg = Rect::from_min_size(
        Pos2::new(hint_pos.x - 8.0, hint_pos.y - 4.0),
        hint_galley.size() + Vec2::new(16.0, 8.0),
    );
    painter.rect_filled(hint_bg, 6.0, hud_bg);
    painter.rect_stroke(
        hint_bg,
        6.0,
        Stroke::new(1.0, p.border),
        egui::StrokeKind::Inside,
    );
    painter.galley(hint_pos, hint_galley, p.text_secondary);

    let Some(bundle) = &state.preview_bundle else {
        // High-contrast floating card pill for empty viewport state (never obscured by grid lines)
        let msg_galley = painter.layout_no_wrap(
            tr!("preview.empty").to_owned(),
            egui::FontId::proportional(14.0),
            p.text_primary,
        );
        let pill_rect = Rect::from_center_size(
            rect.center(),
            msg_galley.size() + Vec2::new(36.0, 22.0),
        );
        painter.rect_filled(pill_rect, 10.0, hud_bg);
        painter.rect_stroke(
            pill_rect,
            10.0,
            Stroke::new(1.0, p.border),
            egui::StrokeKind::Inside,
        );
        let text_pos = Pos2::new(
            pill_rect.center().x - msg_galley.size().x * 0.5,
            pill_rect.center().y - msg_galley.size().y * 0.5,
        );
        painter.galley(text_pos, msg_galley, p.text_primary);
        return;
    };

    let fno = state.preview_frame;
    let (org_shift, rep_shift) = match state.preview_mode {
        PreviewMode::SideBySide => (DVec3::new(-7.5, 0.0, 0.0), DVec3::new(7.5, 0.0, 0.0)),
        PreviewMode::Overlay | PreviewMode::TargetOnly => (DVec3::ZERO, DVec3::ZERO),
    };

    if state.preview_mode != PreviewMode::TargetOnly {
        draw_skeleton(
            &painter,
            rect,
            &vp,
            &bundle.org_rig,
            &bundle.org_motion,
            fno,
            org_shift,
            col_src,
        );
    }

    draw_skeleton(
        &painter,
        rect,
        &vp,
        &bundle.rep_rig,
        &bundle.rep_motion,
        fno,
        rep_shift,
        col_tgt,
    );

    if state.preview_show_rigidbodies {
        let rb_color = Color32::from_rgba_unmultiplied(245, 158, 11, 190);
        if let Some(head_rb) = &bundle.rep_rig.head_avoidance_sphere {
            draw_rigidbody_wireframe(
                &painter,
                rect,
                &vp,
                &bundle.rep_rig,
                &bundle.rep_motion,
                fno,
                rep_shift,
                head_rb,
                rb_color,
            );
        }
        let ds_idx = state.selected_dataset.min(state.datasets.len() - 1);
        let selected_names = &state.datasets[ds_idx].avoidance.target_rigidbodies;
        for rb in &bundle.rep_rig.rigidbodies {
            if selected_names
                .iter()
                .any(|n| rb.name == *n || rb.name.contains(n))
            {
                draw_rigidbody_wireframe(
                    &painter,
                    rect,
                    &vp,
                    &bundle.rep_rig,
                    &bundle.rep_motion,
                    fno,
                    rep_shift,
                    rb,
                    rb_color,
                );
            }
        }
    }
}

/// Builds a combined right-handed View-Projection matrix for the interactive orbit camera.
pub fn build_orbit_vp(cam: &PreviewCamera, rect: Rect) -> DMat4 {
    let target = DVec3::from_array(cam.target);
    let cp = cam.pitch.cos();
    let sp = cam.pitch.sin();
    let cy = cam.yaw.cos();
    let sy = cam.yaw.sin();
    // MMD models face -Z, so yaw=0 places camera at -Z looking toward +Z
    let eye = target + DVec3::new(sy * cp, sp, -cy * cp) * cam.distance;

    let forward = (target - eye).normalize_or_zero();
    let side = forward.cross(DVec3::Y).normalize_or_zero();
    let up = side.cross(forward);
    let view = DMat4::from_rows(
        side.extend(0.0),
        up.extend(0.0),
        (-forward).extend(0.0),
        DVec4::W,
    ) * DMat4::from_translation(-eye);

    let aspect = (f64::from(rect.width()) / f64::from(rect.height()).max(1.0)).max(0.1);
    let half_rad = (35.0_f64 * 0.5).to_radians();
    let cotan = half_rad.cos() / half_rad.sin();
    let near = 0.1_f64;
    let far = 500.0_f64;
    let clip = far - near;
    let proj = DMat4::from_rows(
        DVec4::new(cotan / aspect, 0.0, 0.0, 0.0),
        DVec4::new(0.0, cotan, 0.0, 0.0),
        DVec4::new(0.0, 0.0, -(near + far) / clip, -(2.0 * near * far) / clip),
        DVec4::new(0.0, 0.0, -1.0, 0.0),
    );
    proj * view
}

/// Projects a 3D world point onto 2D viewport screen coordinates.
pub fn project_point(vp: &DMat4, rect: Rect, world: DVec3) -> Option<Pos2> {
    let clip = *vp * world.extend(1.0);
    if !clip.w.is_finite() || clip.w <= 0.05 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if !ndc.is_finite() {
        return None;
    }
    let x = rect.left() + ((ndc.x + 1.0) * 0.5) as f32 * rect.width();
    let y = rect.bottom() - ((ndc.y + 1.0) * 0.5) as f32 * rect.height();
    Some(Pos2::new(x, y))
}

fn draw_ground_grid(painter: &egui::Painter, rect: Rect, vp: &DMat4, dark: bool) {
    let col = if dark {
        Color32::from_rgba_unmultiplied(90, 100, 120, 70)
    } else {
        Color32::from_rgba_unmultiplied(120, 130, 150, 90)
    };
    let stroke = Stroke::new(1.0, col);
    for i in -8..=8 {
        let v = f64::from(i) * 2.5;
        if let (Some(a), Some(b)) = (
            project_point(vp, rect, DVec3::new(v, 0.0, -20.0)),
            project_point(vp, rect, DVec3::new(v, 0.0, 20.0)),
        ) {
            painter.line_segment([a, b], stroke);
        }
        if let (Some(a), Some(b)) = (
            project_point(vp, rect, DVec3::new(-20.0, 0.0, v)),
            project_point(vp, rect, DVec3::new(20.0, 0.0, v)),
        ) {
            painter.line_segment([a, b], stroke);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_skeleton(
    painter: &egui::Painter,
    rect: Rect,
    vp: &DMat4,
    rig: &SizingRig,
    motion: &VmdMotion,
    fno: u32,
    world_shift: DVec3,
    color: Color32,
) {
    let bone_stroke = Stroke::new(2.2, color);
    let mut drawn_joints = Vec::new();

    for &(from_name, to_name) in SKELETON_EDGES {
        if from_name == "上半身" && to_name == "首" && rig.id("上半身2").is_some() {
            continue;
        }
        let (Some(ch_a), Some(ch_b)) = (rig.chain_to_root(from_name), rig.chain_to_root(to_name))
        else {
            continue;
        };
        let pa = eval_chain_fk(rig, &ch_a, motion, fno, None).last_pos() + world_shift;
        let pb = eval_chain_fk(rig, &ch_b, motion, fno, None).last_pos() + world_shift;
        if let (Some(sa), Some(sb)) = (project_point(vp, rect, pa), project_point(vp, rect, pb)) {
            painter.line_segment([sa, sb], bone_stroke);
            drawn_joints.push(sa);
            drawn_joints.push(sb);
        }
    }
    for j in drawn_joints {
        painter.circle_filled(j, 3.0, color);
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_rigidbody_wireframe(
    painter: &egui::Painter,
    rect: Rect,
    vp: &DMat4,
    rig: &SizingRig,
    motion: &VmdMotion,
    fno: u32,
    world_shift: DVec3,
    rb: &RigRigidBody,
    color: Color32,
) {
    let Some(chain) = rig.chain_to_root(&rig.bone(rb.bone_id).canonical_name) else {
        return;
    };
    let pose = eval_chain_fk(rig, &chain, motion, fno, None);
    let xform = RigidBodyWorldTransform::evaluate(rb, rig.bone(rb.bone_id).rest_position, pose.last_mat());
    let stroke = Stroke::new(1.2, color);

    let draw_ring = |mat: &DMat4, radius: f64, y_off: f64, axis_mode: u8| {
        let segs = 16;
        for i in 0..segs {
            let a0 = TAU * f64::from(i) / f64::from(segs);
            let a1 = TAU * f64::from(i + 1) / f64::from(segs);
            let pt = |a: f64| match axis_mode {
                0 => DVec3::new(a.cos() * radius, y_off, a.sin() * radius),
                1 => DVec3::new(a.cos() * radius, a.sin() * radius + y_off, 0.0),
                _ => DVec3::new(0.0, a.sin() * radius + y_off, a.cos() * radius),
            };
            let w0 = mat.transform_point3(pt(a0)) + world_shift;
            let w1 = mat.transform_point3(pt(a1)) + world_shift;
            if let (Some(s0), Some(s1)) = (project_point(vp, rect, w0), project_point(vp, rect, w1))
            {
                painter.line_segment([s0, s1], stroke);
            }
        }
    };

    match rb.shape {
        RigidBodyShape::Sphere => {
            let r = rb.size.x.max(0.1);
            draw_ring(&xform.bone_aligned_matrix, r, 0.0, 0);
            draw_ring(&xform.bone_aligned_matrix, r, 0.0, 1);
            draw_ring(&xform.bone_aligned_matrix, r, 0.0, 2);
        }
        RigidBodyShape::Capsule => {
            let r = rb.size.x.max(0.1);
            let hh = (rb.size.y * 0.5).max(0.0);
            draw_ring(&xform.rotated_matrix, r, -hh, 0);
            draw_ring(&xform.rotated_matrix, r, hh, 0);
            draw_ring(&xform.rotated_matrix, r, 0.0, 1);
        }
        RigidBodyShape::Box => {
            let s = rb.size;
            let corners = [
                DVec3::new(-s.x, -s.y, -s.z),
                DVec3::new(s.x, -s.y, -s.z),
                DVec3::new(s.x, s.y, -s.z),
                DVec3::new(-s.x, s.y, -s.z),
                DVec3::new(-s.x, -s.y, s.z),
                DVec3::new(s.x, -s.y, s.z),
                DVec3::new(s.x, s.y, s.z),
                DVec3::new(-s.x, s.y, s.z),
            ];
            let edges = [
                (0, 1),
                (1, 2),
                (2, 3),
                (3, 0),
                (4, 5),
                (5, 6),
                (6, 7),
                (7, 4),
                (0, 4),
                (1, 5),
                (2, 6),
                (3, 7),
            ];
            for (ia, ib) in edges {
                let w0 = xform.rotated_matrix.transform_point3(corners[ia]) + world_shift;
                let w1 = xform.rotated_matrix.transform_point3(corners[ib]) + world_shift;
                if let (Some(s0), Some(s1)) =
                    (project_point(vp, rect, w0), project_point(vp, rect, w1))
                {
                    painter.line_segment([s0, s1], stroke);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orbit_camera_projects_origin_inside_viewport() {
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::new(800.0, 600.0));
        let cam = PreviewCamera::default();
        let vp = build_orbit_vp(&cam, rect);
        let p = project_point(&vp, rect, DVec3::new(0.0, 9.5, 0.0)).expect("projected center");
        assert!(rect.contains(p), "expected point inside rect: {p:?}");
        assert!((p.x - 400.0).abs() < 2.0);
        assert!((p.y - 300.0).abs() < 2.0);
    }
}
