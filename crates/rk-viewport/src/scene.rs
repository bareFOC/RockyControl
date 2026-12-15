//! `three-d` PBR scene, URDF mesh/primitive builder, wireframe ghost renderer, and studio floor grid.

use std::collections::HashMap;
use std::sync::Arc;

use rk_model::nalgebra::{Isometry3, Matrix4};
use rk_model::{AssetBundle, KinematicRig, LinkVisual, UpAxis, VisualShape};
use rk_proto::{HEAT_TINT_THRESHOLD_MA, MAX_JOINTS, RATED_CURRENT_MA};
use three_d::{
    AmbientLight, Blend, Camera, ClearState, ColorMaterial, Context, CpuMaterial, CpuMesh, Cull,
    DepthTest, DirectionalLight, Gm, Mat4, Mesh, Object, PhysicalMaterial, RenderStates,
    RenderTarget, ScissorBox, Srgba, Viewport, WriteMask, degrees, radians, vec3,
};

use crate::camera::OrbitState;

pub(crate) const GRID_STEP_M: f32 = 0.02;
pub(crate) const MAJOR_GRID_STEP_M: f32 = 0.20;
const DOT_RADIUS_M: f32 = 0.0014;
const MAJOR_DOT_RADIUS_M: f32 = 0.0022;
const DOT_GRID_RADIUS_M: f32 = 1.24;
const MAJOR_DOT_GRID_RADIUS_M: f32 = 1.14;
const DOT_Y_M: f32 = 0.0011;
const MAJOR_DOT_Y_M: f32 = 0.00128;

/// Snapshot passed each frame into the `PaintCallback` to render the 3D scene.
#[derive(Clone)]
pub struct ViewportFrameData {
    pub measured_transforms: HashMap<String, Isometry3<f32>>,
    pub target_transforms: HashMap<String, Isometry3<f32>>,
    pub joint_positions: Vec<(usize, [f32; 3])>,
    pub show_ghost: bool,
    pub show_grid: bool,
    pub show_joint_markers: bool,
    pub selected_joint: usize,
    pub current_ma: [u16; MAX_JOINTS],
    pub estop_active: bool,
    /// True while a fall event is active; overrides all other per-joint tints.
    pub fall_event_active: bool,
    /// Monotonic wall time (seconds) from the egui context, used for the fall pulse.
    pub time_sec: f64,
    pub orbit: OrbitState,
    pub marker_radius: f32,
    /// Ground-plane world displacement `[x, y, z]` from plant telemetry.
    /// Used to scroll the tiled floor grid smoothly underneath the centered robot
    /// so walking and turning stay locked to world grid coordinates.
    pub world_offset: [f32; 3],
    /// Live robot heading angle around world `+Y` (radians; positive = CCW / left turn).
    /// Rotates the dotted floor grid and arena markings by `-world_yaw_rad` around `(0, 0, 0)`
    /// beneath the robot-centered viewport so turning feels physically grounded.
    pub world_yaw_rad: f32,
    /// Moving-average filtered robot Center of Gravity `[x, z]` on the arena floor (m).
    /// Translates the floor center crosshairs and inner stance circle together with the
    /// turntable camera's rotational axis so orbiting always spins around Rocky's CoG.
    pub cross_center_xz: [f32; 2],
    /// Selects obsidian dark studio lighting/backdrop/floor vs daylight light studio.
    pub dark_mode: bool,
}

/// Computes the modulo-wrapped `(scroll_x, scroll_z)` translation applied to the
/// tiled studio floor grid so walking forward (`+Z`) glides grid lines smoothly
/// backward (`-Z`) beneath the centered robot without seam pops.
pub(crate) fn grid_scroll_xz(world_offset: [f32; 3], step: f32) -> (f32, f32) {
    if !step.is_finite() || step <= 1e-6 {
        return (0.0, 0.0);
    }
    let wrap = |v: f32| {
        if !v.is_finite() {
            return 0.0;
        }
        let half = step * 0.5;
        -((v + half).rem_euclid(step) - half)
    };
    (wrap(world_offset[0]), wrap(world_offset[2]))
}

/// Computes the world-to-viewport transform for the 2 cm dotted floor lattice:
/// wraps world displacement modulo `step` in world XZ first, then rotates by
/// `-world_yaw_rad` around the origin cross `(0, 0, 0)`.
pub(crate) fn floor_grid_transform(world_offset: [f32; 3], world_yaw_rad: f32, step: f32) -> Mat4 {
    let yaw = if world_yaw_rad.is_finite() {
        world_yaw_rad
    } else {
        0.0
    };
    let (scroll_x, scroll_z) = grid_scroll_xz(world_offset, step);
    Mat4::from_angle_y(radians(-yaw)) * Mat4::from_translation(vec3(scroll_x, 0.0, scroll_z))
}

/// Computes the world-to-viewport transform for the outer arena ring
/// and North heading marker: rotates by `-world_yaw_rad` around the ring's
/// own center, then translates onto `cross_center_xz` so it stays strictly
/// concentric with the inner stance circle and floor center cross.
pub(crate) fn arena_ring_transform(cross_center_xz: [f32; 2], world_yaw_rad: f32) -> Mat4 {
    let yaw = if world_yaw_rad.is_finite() {
        world_yaw_rad
    } else {
        0.0
    };
    center_cross_transform(cross_center_xz) * Mat4::from_angle_y(radians(-yaw))
}

/// Translates the floor center crosshairs and inner stance circle onto the
/// moving-average filtered robot Center of Gravity `[x, z]` on the floor plane.
pub(crate) fn center_cross_transform(cross_center_xz: [f32; 2]) -> Mat4 {
    let cx = if cross_center_xz[0].is_finite() {
        cross_center_xz[0]
    } else {
        0.0
    };
    let cz = if cross_center_xz[1].is_finite() {
        cross_center_xz[1]
    } else {
        0.0
    };
    Mat4::from_translation(vec3(cx, 0.0, cz))
}

struct SolidVisualItem {
    link_name: String,
    joint_index: Option<usize>,
    local_offset: Isometry3<f32>,
    base_rgba: [f32; 4],
    mesh: Gm<Mesh, PhysicalMaterial>,
    ghost_mesh: Gm<Mesh, ColorMaterial>,
    ghost_wire: Gm<Mesh, ColorMaterial>,
}

pub(crate) struct SceneResources {
    td_ctx: Context,
    items: Vec<SolidVisualItem>,
    joint_markers: Vec<Gm<Mesh, ColorMaterial>>,
    /// `(mesh, wrap_step_m)` layers for the 2 cm minor dots and 20 cm black locomotion dots.
    floor_grid: Vec<(Gm<Mesh, ColorMaterial>, f32)>,
    center_markers: Vec<Gm<Mesh, ColorMaterial>>,
    outer_ring: Vec<Gm<Mesh, ColorMaterial>>,
    floor_plate: Gm<Mesh, PhysicalMaterial>,
    key_light: DirectionalLight,
    fill_light: DirectionalLight,
    rim_light: DirectionalLight,
    ambient_light: AmbientLight,
    applied_dark_mode: Option<bool>,
    pub(crate) rig_generation: u64,
}

impl SceneResources {
    pub(crate) fn new(
        gl: Arc<glow::Context>,
        rig: &KinematicRig,
        bundle: &AssetBundle,
        generation: u64,
    ) -> Result<Self, String> {
        let td_ctx = Context::from_gl_context(gl)
            .map_err(|e| format!("Failed to wrap glow context in three-d: {e:?}"))?;

        let items = build_visual_items(&td_ctx, rig, bundle);
        let joint_markers = build_joint_marker_pool(&td_ctx, MAX_JOINTS);
        let (floor_grid, center_markers, outer_ring) = build_floor_grid_and_rings(&td_ctx);

        // Grounding Robo-One arena mat disc under the robot (cylinder axis +X -> rotate +90 deg Z to +Y)
        let mut disc_cpu = CpuMesh::cylinder(64);
        let disc_mat = Mat4::from_translation(vec3(0.0, -0.014, 0.0))
            * Mat4::from_angle_z(degrees(90.0))
            * Mat4::from_nonuniform_scale(0.012, 0.94, 0.94);
        disc_cpu.transform(disc_mat).ok();
        disc_cpu.compute_normals();
        let floor_plate = Gm::new(
            Mesh::new(&td_ctx, &disc_cpu),
            PhysicalMaterial::new_opaque(
                &td_ctx,
                &CpuMaterial {
                    albedo: Srgba::new(224, 230, 238, 255),
                    roughness: 0.86,
                    metallic: 0.04,
                    ..Default::default()
                },
            ),
        );

        // 3-point daylight robotics studio lighting
        let key_light =
            DirectionalLight::new(&td_ctx, 2.1, Srgba::new(255, 250, 242, 255), vec3(-1.4, -2.2, -1.6));
        let fill_light =
            DirectionalLight::new(&td_ctx, 1.05, Srgba::new(205, 224, 250, 255), vec3(1.8, -0.8, 1.0));
        let rim_light =
            DirectionalLight::new(&td_ctx, 1.15, Srgba::new(180, 218, 245, 255), vec3(0.3, -0.7, 2.0));
        let ambient_light = AmbientLight::new(&td_ctx, 0.62, Srgba::new(240, 245, 252, 255));

        Ok(Self {
            td_ctx,
            items,
            joint_markers,
            floor_grid,
            center_markers,
            outer_ring,
            floor_plate,
            key_light,
            fill_light,
            rim_light,
            ambient_light,
            applied_dark_mode: None,
            rig_generation: generation,
        })
    }

    pub(crate) fn rebuild_rig(&mut self, rig: &KinematicRig, bundle: &AssetBundle, generation: u64) {
        self.items = build_visual_items(&self.td_ctx, rig, bundle);
        self.rig_generation = generation;
    }

    /// Updates floor plate, dotted grid, arena markings, and 3-point studio lighting
    /// when toggling between Light (Daylight) and Dark (Obsidian) studio modes.
    fn apply_studio_theme(&mut self, dark_mode: bool) {
        if self.applied_dark_mode == Some(dark_mode) {
            return;
        }
        self.applied_dark_mode = Some(dark_mode);

        if dark_mode {
            // Deep matte obsidian-slate arena disc so Rocky's white chassis has crisp figure-ground contrast
            self.floor_plate.material.albedo = Srgba::new(26, 33, 45, 255);
            self.floor_plate.material.roughness = 0.90;
            self.floor_plate.material.metallic = 0.06;

            // 2 cm minor dots (subtle engineered slate) + 20 cm major locomotion dots (crisp bright silver-white)
            if let Some((minor, _)) = self.floor_grid.get_mut(0) {
                minor.material.color = Srgba::new(66, 80, 102, 255);
            }
            if let Some((major, _)) = self.floor_grid.get_mut(1) {
                major.material.color = Srgba::new(220, 232, 246, 255);
            }

            // Center crosshairs & inner stance ring
            if let Some(x_axis) = self.center_markers.get_mut(0) {
                x_axis.material.color = Srgba::new(239, 104, 104, 255);
            }
            if let Some(z_axis) = self.center_markers.get_mut(1) {
                z_axis.material.color = Srgba::new(56, 189, 248, 255);
            }
            for seg in self.center_markers.iter_mut().skip(2) {
                seg.material.color = Srgba::new(78, 95, 120, 255);
            }

            // Outer competition ring + 8 radial ticks (index 48 is the +Z North tick)
            for (idx, seg) in self.outer_ring.iter_mut().enumerate() {
                seg.material.color = if idx == 48 {
                    Srgba::new(251, 146, 60, 255)
                } else {
                    Srgba::new(56, 189, 248, 255)
                };
            }

            // Sculpted 3-point dark studio lighting (avoids blowing out white armor panels)
            self.key_light.intensity = 1.75;
            self.key_light.color = Srgba::new(255, 249, 240, 255);
            self.fill_light.intensity = 0.78;
            self.fill_light.color = Srgba::new(175, 206, 248, 255);
            self.rim_light.intensity = 1.35;
            self.rim_light.color = Srgba::new(165, 214, 255, 255);
            self.ambient_light.intensity = 0.38;
            self.ambient_light.color = Srgba::new(182, 198, 222, 255);
        } else {
            // Daylight Engineering Studio floor & black 20 cm locomotion dots
            self.floor_plate.material.albedo = Srgba::new(224, 230, 238, 255);
            self.floor_plate.material.roughness = 0.86;
            self.floor_plate.material.metallic = 0.04;

            if let Some((minor, _)) = self.floor_grid.get_mut(0) {
                minor.material.color = Srgba::new(152, 166, 188, 255);
            }
            if let Some((major, _)) = self.floor_grid.get_mut(1) {
                major.material.color = Srgba::new(18, 20, 24, 255);
            }

            if let Some(x_axis) = self.center_markers.get_mut(0) {
                x_axis.material.color = Srgba::new(210, 82, 82, 255);
            }
            if let Some(z_axis) = self.center_markers.get_mut(1) {
                z_axis.material.color = Srgba::new(2, 132, 199, 255);
            }
            for seg in self.center_markers.iter_mut().skip(2) {
                seg.material.color = Srgba::new(148, 163, 184, 255);
            }

            for (idx, seg) in self.outer_ring.iter_mut().enumerate() {
                seg.material.color = if idx == 48 {
                    Srgba::new(234, 88, 12, 255)
                } else {
                    Srgba::new(15, 118, 178, 255)
                };
            }

            self.key_light.intensity = 2.1;
            self.key_light.color = Srgba::new(255, 250, 242, 255);
            self.fill_light.intensity = 1.05;
            self.fill_light.color = Srgba::new(205, 224, 250, 255);
            self.rim_light.intensity = 1.15;
            self.rim_light.color = Srgba::new(180, 218, 245, 255);
            self.ambient_light.intensity = 0.62;
            self.ambient_light.color = Srgba::new(240, 245, 252, 255);
        }
    }

    pub(crate) fn render(
        &mut self,
        viewport: Viewport,
        scissor: ScissorBox,
        screen_w: u32,
        screen_h: u32,
        frame: &ViewportFrameData,
    ) {
        self.apply_studio_theme(frame.dark_mode);
        let near = (frame.orbit.distance * 0.015).clamp(0.01, 0.2);
        let far = (frame.orbit.distance * 25.0).clamp(15.0, 120.0);
        let mut camera = Camera::new_perspective(
            viewport,
            frame.orbit.eye_position(),
            frame.orbit.target_vec(),
            frame.orbit.up_vec(),
            degrees(42.0),
            near,
            far,
        );
        camera.set_viewport(viewport);

        // Keep the dotted floor lattice (2 cm minor + 20 cm major dots) world-locked while
        // translating the arena mat disc, center cross, inner stance ring, and yaw-rotated
        // outer competition ring together onto Rocky's filtered Center of Gravity.
        for (layer, wrap_step) in &mut self.floor_grid {
            layer.set_transformation(floor_grid_transform(
                frame.world_offset,
                frame.world_yaw_rad,
                *wrap_step,
            ));
        }
        let cross_transform = center_cross_transform(frame.cross_center_xz);
        self.floor_plate.set_transformation(cross_transform);
        for marker in &mut self.center_markers {
            marker.set_transformation(cross_transform);
        }
        let ring_transform = arena_ring_transform(frame.cross_center_xz, frame.world_yaw_rad);
        for ring in &mut self.outer_ring {
            ring.set_transformation(ring_transform);
        }

        // Update solid measured transforms + current heat-tinting + selection highlight
        for item in &mut self.items {
            if let Some(iso) = frame.measured_transforms.get(&item.link_name) {
                let world = iso * item.local_offset;
                item.mesh.set_transformation(iso_to_mat4(&world));
            }

            let mut r = item.base_rgba[0];
            let mut g = item.base_rgba[1];
            let mut b = item.base_rgba[2];
            let mut emissive = Srgba::BLACK;

            if frame.fall_event_active {
                // Highest-priority tint: pulsing red fall alarm overrides heat/selection.
                let (ar, ag, ab) = fall_albedo_rgb();
                r = ar;
                g = ag;
                b = ab;
                emissive = fall_emissive(frame.time_sec);
            } else if let Some(j_idx) = item.joint_index {
                let ma = frame.current_ma[j_idx];
                if ma >= HEAT_TINT_THRESHOLD_MA {
                    let t = ((ma - HEAT_TINT_THRESHOLD_MA) as f32
                        / (RATED_CURRENT_MA - HEAT_TINT_THRESHOLD_MA).max(1) as f32)
                        .clamp(0.0, 1.0);
                    // Orange (245, 158, 11) -> Crimson Red (239, 58, 58)
                    let hr = 0.96;
                    let hg = 0.62 * (1.0 - t) + 0.16 * t;
                    let hb = 0.06 * (1.0 - t) + 0.14 * t;
                    let blend = 0.55 + 0.45 * t;
                    r = r * (1.0 - blend) + hr * blend;
                    g = g * (1.0 - blend) + hg * blend;
                    b = b * (1.0 - blend) + hb * blend;
                    emissive = Srgba::new(
                        (115.0 * (0.4 + 0.6 * t)) as u8,
                        (35.0 * (1.0 - t)) as u8,
                        12,
                        255,
                    );
                } else if j_idx == frame.selected_joint {
                    // Subtle cerulean selection highlight for daylight legibility
                    r = (r * 0.86 + 0.01 * 0.14).clamp(0.0, 1.0);
                    g = (g * 0.86 + 0.52 * 0.14).clamp(0.0, 1.0);
                    b = (b * 0.86 + 0.78 * 0.14).clamp(0.0, 1.0);
                    emissive = Srgba::new(2, 22, 36, 255);
                }
            }

            item.mesh.material.albedo = Srgba::new(
                (r.clamp(0.0, 1.0) * 255.0) as u8,
                (g.clamp(0.0, 1.0) * 255.0) as u8,
                (b.clamp(0.0, 1.0) * 255.0) as u8,
                255,
            );
            item.mesh.material.emissive = emissive;

            if frame.show_ghost {
                if let Some(iso) = frame.target_transforms.get(&item.link_name) {
                    let world = iso * item.local_offset;
                    let m = iso_to_mat4(&world);
                    item.ghost_mesh.set_transformation(m);
                    item.ghost_wire.set_transformation(m);
                }
            }
        }

        let clear = if frame.dark_mode {
            if frame.estop_active {
                ClearState::color_and_depth(0.200, 0.065, 0.085, 1.0, 1.0)
            } else {
                ClearState::color_and_depth(0.067, 0.086, 0.118, 1.0, 1.0)
            }
        } else if frame.estop_active {
            ClearState::color_and_depth(0.973, 0.902, 0.910, 1.0, 1.0)
        } else {
            ClearState::color_and_depth(0.914, 0.933, 0.957, 1.0, 1.0)
        };

        let lights: [&dyn three_d::Light; 4] = [
            &self.key_light,
            &self.fill_light,
            &self.rim_light,
            &self.ambient_light,
        ];

        let target = RenderTarget::screen(&self.td_ctx, screen_w, screen_h);
        target.clear_partially(scissor, clear);

        let mut opaque_objs: Vec<&dyn Object> = Vec::with_capacity(
            self.items.len()
                + self.floor_grid.len()
                + self.center_markers.len()
                + self.outer_ring.len()
                + 1,
        );
        opaque_objs.push(&self.floor_plate);
        if frame.show_grid {
            for (layer, _) in &self.floor_grid {
                opaque_objs.push(layer);
            }
            for marker in &self.center_markers {
                opaque_objs.push(marker);
            }
            for ring in &self.outer_ring {
                opaque_objs.push(ring);
            }
        }
        for item in &self.items {
            opaque_objs.push(&item.mesh);
        }

        target.render_partially(scissor, &camera, opaque_objs, &lights);

        if frame.show_joint_markers && !frame.joint_positions.is_empty() {
            let count = frame.joint_positions.len().min(self.joint_markers.len());
            for (slot, &(j_idx, pos)) in frame.joint_positions.iter().take(count).enumerate() {
                let is_sel = j_idx == frame.selected_joint;
                let r = if is_sel {
                    frame.marker_radius * 1.45
                } else {
                    frame.marker_radius
                };
                self.joint_markers[slot].set_transformation(
                    Mat4::from_translation(vec3(pos[0], pos[1], pos[2])) * Mat4::from_scale(r),
                );
                self.joint_markers[slot].material.color = if is_sel {
                    Srgba::new(2, 132, 199, 255)
                } else {
                    Srgba::new(217, 119, 6, 235)
                };
            }
            let marker_objs: Vec<&dyn Object> = self.joint_markers[..count]
                .iter()
                .map(|m| m as &dyn Object)
                .collect();
            target.render_partially(scissor, &camera, marker_objs, &[]);
        }

        if frame.show_ghost {
            let mut ghost_objs: Vec<&dyn Object> = Vec::with_capacity(self.items.len() * 2);
            for item in &self.items {
                ghost_objs.push(&item.ghost_mesh);
                ghost_objs.push(&item.ghost_wire);
            }
            target.render_partially(scissor, &camera, ghost_objs, &[]);
        }
    }
}

fn build_joint_marker_pool(ctx: &Context, count: usize) -> Vec<Gm<Mesh, ColorMaterial>> {
    let sphere_cpu = CpuMesh::sphere(12);
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        let mut mat = ColorMaterial::new_opaque(
            ctx,
            &CpuMaterial {
                albedo: Srgba::new(245, 158, 11, 255),
                ..Default::default()
            },
        );
        mat.render_states = RenderStates {
            write_mask: WriteMask::COLOR_AND_DEPTH,
            depth_test: DepthTest::Always,
            ..Default::default()
        };
        out.push(Gm::new(Mesh::new(ctx, &sphere_cpu), mat));
    }
    out
}

fn build_visual_items(
    ctx: &Context,
    rig: &KinematicRig,
    bundle: &AssetBundle,
) -> Vec<SolidVisualItem> {
    let mut items = Vec::with_capacity(rig.visuals.len());
    for vis in &rig.visuals {
        let (solid_cpu, wire_cpu, _pick_radius) = build_link_meshes(vis, bundle, rig.up_axis);

        let lower = vis.link_name.to_ascii_lowercase();
        let is_accent = lower.contains("forearm") || lower.contains("shoulder");
        let is_metal_joint = lower.contains("hip")
            || lower.contains("neck")
            || lower.contains("knee")
            || lower.contains("elbow")
            || lower.contains("ankle");
        let solid_mat = PhysicalMaterial::new_opaque(
            ctx,
            &CpuMaterial {
                albedo: Srgba::new(
                    (vis.rgba[0].clamp(0.0, 1.0) * 255.0) as u8,
                    (vis.rgba[1].clamp(0.0, 1.0) * 255.0) as u8,
                    (vis.rgba[2].clamp(0.0, 1.0) * 255.0) as u8,
                    255,
                ),
                roughness: if is_metal_joint {
                    0.35
                } else if is_accent {
                    0.48
                } else {
                    0.62
                },
                metallic: if is_metal_joint { 0.65 } else { 0.06 },
                ..Default::default()
            },
        );

        let mut ghost_mat = ColorMaterial::new_transparent(
            ctx,
            &CpuMaterial {
                albedo: Srgba::new(2, 132, 199, 44),
                ..Default::default()
            },
        );
        ghost_mat.render_states = RenderStates {
            write_mask: WriteMask::COLOR,
            depth_test: DepthTest::LessOrEqual,
            blend: Blend::TRANSPARENCY,
            cull: Cull::None,
        };

        let mut ghost_wire_mat = ColorMaterial::new_transparent(
            ctx,
            &CpuMaterial {
                albedo: Srgba::new(2, 132, 199, 220),
                ..Default::default()
            },
        );
        ghost_wire_mat.render_states = RenderStates {
            write_mask: WriteMask::COLOR,
            depth_test: DepthTest::LessOrEqual,
            blend: Blend::TRANSPARENCY,
            cull: Cull::None,
        };

        items.push(SolidVisualItem {
            link_name: vis.link_name.clone(),
            joint_index: vis.joint_index,
            local_offset: vis.local_offset,
            base_rgba: vis.rgba,
            mesh: Gm::new(Mesh::new(ctx, &solid_cpu), solid_mat),
            ghost_mesh: Gm::new(Mesh::new(ctx, &solid_cpu), ghost_mat),
            ghost_wire: Gm::new(Mesh::new(ctx, &wire_cpu), ghost_wire_mat),
        });
    }
    items
}

fn build_link_meshes(
    vis: &LinkVisual,
    bundle: &AssetBundle,
    up_axis: UpAxis,
) -> (CpuMesh, CpuMesh, f32) {
    match &vis.shape {
        VisualShape::Box(size) => {
            let mut solid = CpuMesh::cube();
            let sx = size[0].max(0.005) * 0.5;
            let sy = size[1].max(0.005) * 0.5;
            let sz = size[2].max(0.005) * 0.5;
            let _ = solid.transform(Mat4::from_nonuniform_scale(sx, sy, sz));
            solid.compute_normals();
            let wire = build_box_wireframe_mesh(sx * 1.02, sy * 1.02, sz * 1.02, 0.0032);
            let r = size[0].max(size[1]).max(size[2]) * 0.55;
            (solid, wire, r.max(0.05))
        }
        VisualShape::Cylinder { radius, length } => {
            // three-d CpuMesh::cylinder is along +X from 0..1 with radius 1.
            // Standard ROS Z-Up URDFs orient <cylinder> along local +Z; Y-Up URDFs along local +Y.
            let mut solid = CpuMesh::cylinder(24);
            let rad = radius.max(0.005);
            let len = length.max(0.005);
            let (m, wire) = match up_axis {
                UpAxis::YUp => (
                    Mat4::from_translation(vec3(0.0, -len * 0.5, 0.0))
                        * Mat4::from_angle_z(degrees(90.0))
                        * Mat4::from_nonuniform_scale(len, rad, rad),
                    build_box_wireframe_mesh(rad * 1.03, len * 0.52, rad * 1.03, 0.003),
                ),
                UpAxis::ZUp => (
                    Mat4::from_translation(vec3(0.0, 0.0, -len * 0.5))
                        * Mat4::from_angle_y(degrees(-90.0))
                        * Mat4::from_nonuniform_scale(len, rad, rad),
                    build_box_wireframe_mesh(rad * 1.03, rad * 1.03, len * 0.52, 0.003),
                ),
            };
            let _ = solid.transform(m);
            solid.compute_normals();
            (solid, wire, rad.max(len * 0.5).max(0.05))
        }
        VisualShape::Sphere { radius } => {
            let mut solid = CpuMesh::sphere(18);
            let rad = radius.max(0.005);
            let _ = solid.transform(Mat4::from_scale(rad));
            solid.compute_normals();
            let wire = build_box_wireframe_mesh(rad * 1.02, rad * 1.02, rad * 1.02, 0.003);
            (solid, wire, rad.max(0.05))
        }
        VisualShape::Mesh { filename, scale } => {
            // Load STL/OBJ from the in-memory AssetBundle via three-d-asset
            if let Some((path, bytes)) = bundle.resolve_mesh_bytes(filename) {
                let mut raw = three_d_asset::io::RawAssets::new();
                raw.insert(path.to_string(), bytes.to_vec());
                if let Ok(mut cpu_mesh) = raw.deserialize::<CpuMesh>(path) {
                    let _ = cpu_mesh.transform(Mat4::from_nonuniform_scale(
                        scale[0], scale[1], scale[2],
                    ));
                    compute_smooth_stl_normals(&mut cpu_mesh);
                    let aabb = cpu_mesh.compute_aabb();
                    let sz = aabb.size();
                    let hx = (sz.x * 0.5).max(0.02);
                    let hy = (sz.y * 0.5).max(0.02);
                    let hz = (sz.z * 0.5).max(0.02);
                    let mut wire = build_box_wireframe_mesh(hx, hy, hz, 0.003);
                    let center = aabb.center();
                    let _ = wire.transform(Mat4::from_translation(center));
                    let r = hx.max(hy).max(hz).max(0.06);
                    return (cpu_mesh, wire, r);
                }
            }
            // Fallback proxy block when a standalone .urdf references external STL/OBJ files
            let mut fallback = CpuMesh::cube();
            let _ = fallback.transform(Mat4::from_scale(0.045));
            fallback.compute_normals();
            let wire = build_box_wireframe_mesh(0.048, 0.048, 0.048, 0.003);
            (fallback, wire, 0.07)
        }
    }
}

/// Computes angle-aware smooth normals for unindexed STL triangle soups by welding
/// coincident vertices within a 50-degree crease threshold.
fn compute_smooth_stl_normals(cpu_mesh: &mut CpuMesh) {
    cpu_mesh.compute_normals();
    if !matches!(cpu_mesh.indices, three_d_asset::Indices::None) {
        return;
    }
    let positions = cpu_mesh.positions.to_f32();
    let Some(face_normals) = cpu_mesh.normals.as_ref() else {
        return;
    };
    if positions.len() != face_normals.len() || positions.is_empty() {
        return;
    }

    let mut groups: HashMap<[i32; 3], Vec<usize>> = HashMap::with_capacity(positions.len() / 3);
    for (idx, p) in positions.iter().enumerate() {
        let key = [
            (p.x * 10_000.0).round() as i32,
            (p.y * 10_000.0).round() as i32,
            (p.z * 10_000.0).round() as i32,
        ];
        groups.entry(key).or_default().push(idx);
    }

    const CREASE_COS: f32 = 0.8829; // cos(28 deg): smooth curves, crisp flat plates
    let mut smooth = Vec::with_capacity(face_normals.len());
    for (idx, p) in positions.iter().enumerate() {
        let n_self = face_normals[idx];
        let key = [
            (p.x * 10_000.0).round() as i32,
            (p.y * 10_000.0).round() as i32,
            (p.z * 10_000.0).round() as i32,
        ];
        let mut acc = vec3(0.0, 0.0, 0.0);
        if let Some(neighbors) = groups.get(&key) {
            for &nb in neighbors {
                let n_nb = face_normals[nb];
                let dot = n_self.x * n_nb.x + n_self.y * n_nb.y + n_self.z * n_nb.z;
                if dot >= CREASE_COS {
                    acc += n_nb;
                }
            }
        }
        let len2 = acc.x * acc.x + acc.y * acc.y + acc.z * acc.z;
        smooth.push(if len2 > 1e-10 {
            acc / len2.sqrt()
        } else {
            n_self
        });
    }
    cpu_mesh.normals = Some(smooth);
}

/// Builds a crisp 12-edge 3D wireframe cage compatible with both Desktop OpenGL and WebGL2.
fn build_box_wireframe_mesh(hx: f32, hy: f32, hz: f32, thickness: f32) -> CpuMesh {
    let corners = [
        vec3(-hx, -hy, -hz),
        vec3(hx, -hy, -hz),
        vec3(hx, hy, -hz),
        vec3(-hx, hy, -hz),
        vec3(-hx, -hy, hz),
        vec3(hx, -hy, hz),
        vec3(hx, hy, hz),
        vec3(-hx, hy, hz),
    ];
    let edges = [
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ];

    let mut positions = Vec::with_capacity(edges.len() * 24);
    let mut indices: Vec<u32> = Vec::with_capacity(edges.len() * 36);
    let base_cube = CpuMesh::cube();
    let cube_pos = base_cube.positions.to_f32();
    let cube_idx = base_cube.indices.to_u32().unwrap_or_default();

    for (a, b) in edges {
        let pa = corners[a];
        let pb = corners[b];
        let mid = (pa + pb) * 0.5;
        let d = pb - pa;
        let sx = if d.x.abs() > 1e-4 { d.x.abs() * 0.5 } else { thickness };
        let sy = if d.y.abs() > 1e-4 { d.y.abs() * 0.5 } else { thickness };
        let sz = if d.z.abs() > 1e-4 { d.z.abs() * 0.5 } else { thickness };

        let base_v = positions.len() as u32;
        for v in &cube_pos {
            positions.push(vec3(mid.x + v.x * sx, mid.y + v.y * sy, mid.z + v.z * sz));
        }
        for idx in &cube_idx {
            indices.push(base_v + *idx);
        }
    }

    CpuMesh {
        positions: three_d::Positions::F32(positions),
        indices: three_d::Indices::U32(indices),
        ..Default::default()
    }
}

/// Builds a single batched `CpuMesh` containing small flat hexagonal dots on a
/// uniform `step`-spaced XZ lattice clipped to a circular radius `max_radius` at height `y`.
/// Winding is strictly CCW viewed from `+Y` so every dot faces upward in WebGL2.
fn build_dotted_grid_mesh(max_radius: f32, step: f32, dot_radius: f32, y: f32) -> CpuMesh {
    const SIDES: usize = 6;
    let count = (max_radius / step).ceil() as i32;
    let r2 = max_radius * max_radius;
    let est_dots = ((std::f32::consts::PI * r2) / (step * step)).ceil() as usize + 64;
    let mut positions = Vec::with_capacity(est_dots * (SIDES + 1));
    let mut indices = Vec::with_capacity(est_dots * SIDES * 3);

    let mut ring = [(0.0_f32, 0.0_f32); SIDES];
    for (k, slot) in ring.iter_mut().enumerate() {
        let a = (k as f32) * std::f32::consts::TAU / (SIDES as f32);
        *slot = (dot_radius * a.cos(), -dot_radius * a.sin());
    }

    for ix in -count..=count {
        let cx = ix as f32 * step;
        let cx2 = cx * cx;
        for iz in -count..=count {
            let cz = iz as f32 * step;
            if cx2 + cz * cz > r2 {
                continue;
            }
            let base = positions.len() as u32;
            positions.push(vec3(cx, y, cz));
            for &(ox, oz) in &ring {
                positions.push(vec3(cx + ox, y, cz + oz));
            }
            for k in 0..SIDES as u32 {
                let next = (k + 1) % (SIDES as u32);
                indices.push(base);
                indices.push(base + 1 + k);
                indices.push(base + 1 + next);
            }
        }
    }

    CpuMesh {
        positions: three_d::Positions::F32(positions),
        indices: three_d::Indices::U32(indices),
        ..Default::default()
    }
}

fn build_floor_grid_and_rings(
    ctx: &Context,
) -> (
    Vec<(Gm<Mesh, ColorMaterial>, f32)>,
    Vec<Gm<Mesh, ColorMaterial>>,
    Vec<Gm<Mesh, ColorMaterial>>,
) {
    let mut grid_lines = Vec::new();
    let mut center_markers = Vec::new();
    let mut outer_ring = Vec::new();

    let dot_mat = ColorMaterial::new_opaque(
        ctx,
        &CpuMaterial {
            albedo: Srgba::new(152, 166, 188, 255),
            ..Default::default()
        },
    );
    let major_dot_mat = ColorMaterial::new_opaque(
        ctx,
        &CpuMaterial {
            albedo: Srgba::new(18, 20, 24, 255),
            ..Default::default()
        },
    );
    let ring_outer_mat = ColorMaterial::new_opaque(
        ctx,
        &CpuMaterial {
            albedo: Srgba::new(15, 118, 178, 255),
            ..Default::default()
        },
    );
    let ring_inner_mat = ColorMaterial::new_opaque(
        ctx,
        &CpuMaterial {
            albedo: Srgba::new(148, 163, 184, 255),
            ..Default::default()
        },
    );
    let north_mat = ColorMaterial::new_opaque(
        ctx,
        &CpuMaterial {
            albedo: Srgba::new(234, 88, 12, 255),
            ..Default::default()
        },
    );
    let x_axis_mat = ColorMaterial::new_opaque(
        ctx,
        &CpuMaterial {
            albedo: Srgba::new(210, 82, 82, 255),
            ..Default::default()
        },
    );
    let z_axis_mat = ColorMaterial::new_opaque(
        ctx,
        &CpuMaterial {
            albedo: Srgba::new(2, 132, 199, 255),
            ..Default::default()
        },
    );

    // Uniform fine 2 cm dotted floor lattice (wraps every 2 cm so outer edge never pops)
    let dot_mesh = build_dotted_grid_mesh(DOT_GRID_RADIUS_M, GRID_STEP_M, DOT_RADIUS_M, DOT_Y_M);
    grid_lines.push((Gm::new(Mesh::new(ctx, &dot_mesh), dot_mat), GRID_STEP_M));

    // Coincident 20 cm black locomotion reference dots (wraps every 20 cm in lockstep with 2 cm dots)
    let major_dot_mesh = build_dotted_grid_mesh(
        MAJOR_DOT_GRID_RADIUS_M,
        MAJOR_GRID_STEP_M,
        MAJOR_DOT_RADIUS_M,
        MAJOR_DOT_Y_M,
    );
    grid_lines.push((
        Gm::new(Mesh::new(ctx, &major_dot_mesh), major_dot_mat),
        MAJOR_GRID_STEP_M,
    ));

    // Robot-aligned center crosshairs (fixed at origin, never rotates with heading)
    let mut ox = CpuMesh::cube();
    let _ = ox.transform(
        Mat4::from_translation(vec3(0.0, 0.0015, 0.0))
            * Mat4::from_nonuniform_scale(0.32, 0.0010, 0.0026),
    );
    center_markers.push(Gm::new(Mesh::new(ctx, &ox), x_axis_mat));

    let mut oz = CpuMesh::cube();
    let _ = oz.transform(
        Mat4::from_translation(vec3(0.0, 0.0015, 0.0))
            * Mat4::from_nonuniform_scale(0.0026, 0.0010, 0.32),
    );
    center_markers.push(Gm::new(Mesh::new(ctx, &oz), z_axis_mat));

    // Helper to build a segmented circular ring into a chosen layer
    let push_ring = |target: &mut Vec<Gm<Mesh, ColorMaterial>>,
                     radius: f32,
                     half_width: f32,
                     segments: usize,
                     mat: &ColorMaterial| {
        let seg_len = std::f32::consts::TAU * radius / segments as f32;
        for s in 0..segments {
            let a0 = (s as f32 + 0.5) * std::f32::consts::TAU / segments as f32;
            let cx = radius * a0.sin();
            let cz = radius * a0.cos();
            let mut seg = CpuMesh::cube();
            let _ = seg.transform(
                Mat4::from_translation(vec3(cx, 0.0018, cz))
                    * Mat4::from_angle_y(radians(a0))
                    * Mat4::from_nonuniform_scale(seg_len * 0.54, 0.0012, half_width),
            );
            target.push(Gm::new(Mesh::new(ctx, &seg), mat.clone()));
        }
    };
    // Inner stance circle stays fixed with the robot-aligned center cross
    push_ring(&mut center_markers, 0.34, 0.0045, 36, &ring_inner_mat);
    // Outer Robo-One competition boundary ring rotates with the dotted floor grid
    push_ring(&mut outer_ring, 0.88, 0.012, 48, &ring_outer_mat);

    // 8 radial heading ticks around the outer competition ring; +Z (North) highlighted in orange
    for k in 0..8 {
        let angle = k as f32 * std::f32::consts::FRAC_PI_4;
        let is_cardinal = k % 2 == 0;
        let is_front = k == 0;
        let r_mid = if is_front { 0.80 } else if is_cardinal { 0.82 } else { 0.84 };
        let half_len = if is_front { 0.075 } else if is_cardinal { 0.055 } else { 0.032 };
        let half_w = if is_front { 0.015 } else if is_cardinal { 0.009 } else { 0.005 };
        let cx = r_mid * angle.sin();
        let cz = r_mid * angle.cos();
        let mut tick = CpuMesh::cube();
        let _ = tick.transform(
            Mat4::from_translation(vec3(cx, 0.0024, cz))
                * Mat4::from_angle_y(radians(angle))
                * Mat4::from_nonuniform_scale(half_w, 0.0015, half_len),
        );
        outer_ring.push(Gm::new(
            Mesh::new(ctx, &tick),
            if is_front {
                north_mat.clone()
            } else {
                ring_outer_mat.clone()
            },
        ));
    }

    (grid_lines, center_markers, outer_ring)
}

/// Base albedo (linear 0..1) applied to every solid mesh during a fall alarm.
fn fall_albedo_rgb() -> (f32, f32, f32) {
    (0.85, 0.06, 0.06)
}

/// 0.5 + 0.5*sin(2*pi*2*t): a deterministic 2 Hz pulse in [0, 1].
fn fall_pulse(time_sec: f64) -> f32 {
    let phase = time_sec * std::f64::consts::TAU * 2.0;
    (0.5 + 0.5 * phase.sin()) as f32
}

/// Emissive red channel pulses; green/blue stay dark so the mesh reads unmistakably red.
fn fall_emissive(time_sec: f64) -> Srgba {
    let pulse = fall_pulse(time_sec);
    Srgba::new((200.0 * pulse) as u8, 0, 0, 255)
}

fn iso_to_mat4(iso: &Isometry3<f32>) -> Mat4 {
    let m: Matrix4<f32> = iso.to_homogeneous();
    let s = m.as_slice();
    Mat4::new(
        s[0], s[1], s[2], s[3],
        s[4], s[5], s[6], s[7],
        s[8], s[9], s[10], s[11],
        s[12], s[13], s[14], s[15],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fall_emissive_red_exceeds_non_fall_and_pulses_with_time() {
        // Non-fall meshes start from a black emissive (no active tint).
        let non_fall_red = Srgba::BLACK.r;

        // Across a full 2 Hz cycle the fall emissive red channel is always brighter
        // than the non-fall value and takes on distinct values as time advances.
        let mut samples = [0u8; 3];
        for (i, &t) in [0.0_f64, 0.125, 0.25].iter().enumerate() {
            let red = fall_emissive(t).r;
            assert!(
                red > non_fall_red,
                "fall emissive red {red} must exceed non-fall {non_fall_red} at t={t}"
            );
            samples[i] = red;
        }

        // Pulse must vary with time_sec (peak at t=0.125s, midpoint at t=0.0s/0.25s for 2 Hz).
        assert!(
            samples[1] > samples[0],
            "emissive red must pulse: peak {} > midpoint {}",
            samples[1], samples[0]
        );
    }

    #[test]
    fn fall_albedo_is_dominantly_red() {
        let (r, g, b) = fall_albedo_rgb();
        assert!(r > 0.8 && g < 0.1 && b < 0.1);
    }

    #[test]
    fn grid_scroll_wraps_smoothly_and_moves_opposite_robot_displacement() {
        // Walking forward (+Z) scrolls the 2 cm dotted grid backward (-Z)
        let (sx, sz) = grid_scroll_xz([0.004, 0.0, 0.006], GRID_STEP_M);
        assert!((sx + 0.004).abs() < 1e-6);
        assert!((sz + 0.006).abs() < 1e-6);

        // Wrapping across a full 2 cm cell boundary stays strictly within [-step/2, +step/2]
        let (sx2, sz2) = grid_scroll_xz([0.024, 0.0, 0.026], GRID_STEP_M);
        assert!((sx2 - sx).abs() < 1e-5, "periodic wrap must repeat every 2 cm cell");
        assert!((sz2 - sz).abs() < 1e-5, "periodic wrap must repeat every 2 cm cell");

        // Non-finite telemetry falls back cleanly to zero
        assert_eq!(grid_scroll_xz([f32::NAN, 0.0, f32::INFINITY], GRID_STEP_M), (0.0, 0.0));
    }

    #[test]
    fn dotted_grid_mesh_uses_uniform_2cm_pitch_and_aligned_20cm_black_dots() {
        let mesh = build_dotted_grid_mesh(DOT_GRID_RADIUS_M, GRID_STEP_M, DOT_RADIUS_M, DOT_Y_M);
        let verts = match &mesh.positions {
            three_d::Positions::F32(v) => v,
            _ => panic!("expected F32 dot positions"),
        };
        let tris = match &mesh.indices {
            three_d::Indices::U32(idx) => idx.len() / 3,
            _ => panic!("expected U32 dot indices"),
        };
        assert_eq!(verts.len() % 7, 0, "each hexagonal dot uses 1 center + 6 rim vertices");
        let dot_count = verts.len() / 7;
        assert!(
            dot_count > 10_000 && dot_count < 16_000,
            "2 cm circular lattice across r=1.24 m should have ~12k dots (got {dot_count})"
        );
        assert_eq!(tris, dot_count * 6);
        // Verify first triangle faces upward (+Y)
        let n = (verts[1] - verts[0]).cross(verts[2] - verts[0]);
        assert!(n.y > 0.0, "dot faces must be wound CCW facing +Y (got ny={})", n.y);

        // Verify 20 cm black dots are built on the exact 10x sub-lattice and stay aligned during scroll
        let major = build_dotted_grid_mesh(
            MAJOR_DOT_GRID_RADIUS_M,
            MAJOR_GRID_STEP_M,
            MAJOR_DOT_RADIUS_M,
            MAJOR_DOT_Y_M,
        );
        let major_verts = match &major.positions {
            three_d::Positions::F32(v) => v,
            _ => panic!("expected F32 major dot positions"),
        };
        let major_count = major_verts.len() / 7;
        assert!(
            major_count > 80 && major_count < 140,
            "20 cm circular lattice across r=1.14 m should have ~100 dots (got {major_count})"
        );
        // For any displacement, major 20 cm scroll and minor 2 cm scroll must remain congruent mod 2 cm
        for &offset in &[0.0_f32, 0.053, 0.099, 0.101, 0.237, -0.146] {
            let (_, sz_minor) = grid_scroll_xz([0.0, 0.0, offset], GRID_STEP_M);
            let (_, sz_major) = grid_scroll_xz([0.0, 0.0, offset], MAJOR_GRID_STEP_M);
            let diff = (sz_major - sz_minor).rem_euclid(GRID_STEP_M);
            let err = diff.min(GRID_STEP_M - diff);
            assert!(
                err < 1e-5,
                "20 cm major dot scroll ({sz_major}) must stay aligned to 2 cm minor lattice ({sz_minor}) at offset={offset}"
            );
        }
    }

    #[test]
    fn turning_rotates_dotted_grid_and_cross_around_origin_and_preserves_forward_scroll() {
        use three_d::vec4;

        // Turning 90 deg left (+PI/2) rotates world North (+Z) to the robot's right (-X)
        // while keeping the exact center of the cross (0, 0, 0) fixed.
        let ring_m = arena_ring_transform([0.0, 0.0], std::f32::consts::FRAC_PI_2);
        let origin_p = ring_m * vec4(0.0, 0.0015, 0.0, 1.0);
        assert!(origin_p.x.abs() < 1e-6 && origin_p.z.abs() < 1e-6);
        let north_p = ring_m * vec4(0.0, 0.0, 0.88, 1.0);
        assert!((north_p.x + 0.88).abs() < 1e-5 && north_p.z.abs() < 1e-5);

        // Walking forward by +5 mm while facing 90 deg left advances world_offset.x = +0.005 m;
        // floor_grid_transform must move the dot at (0, 0, 0) backward (-Z) by -0.005 m in viewport space.
        let grid_m = floor_grid_transform([0.005, 0.0, 0.0], std::f32::consts::FRAC_PI_2, GRID_STEP_M);
        let dot_p = grid_m * vec4(0.0, 0.0, 0.0, 1.0);
        assert!(
            dot_p.x.abs() < 1e-5 && (dot_p.z + 0.005).abs() < 1e-5,
            "expected dot to glide -0.005 m in viewport Z when walking forward at +90 deg yaw, got {:?}",
            dot_p
        );
    }

    #[test]
    fn center_cross_transform_tracks_filtered_cog_and_sanitizes_non_finite() {
        use three_d::vec4;

        let m = center_cross_transform([0.04, -0.16]);
        let p = m * vec4(0.0, 0.0015, 0.0, 1.0);
        assert!((p.x - 0.04).abs() < 1e-6);
        assert!((p.y - 0.0015).abs() < 1e-6);
        assert!((p.z + 0.16).abs() < 1e-6);

        let safe = center_cross_transform([f32::NAN, f32::INFINITY]);
        let p_safe = safe * vec4(0.0, 0.0015, 0.0, 1.0);
        assert!(p_safe.x.abs() < 1e-6 && p_safe.z.abs() < 1e-6);
    }

    #[test]
    fn outer_ring_stays_concentric_with_inner_ring_and_mat_under_cog_shift_and_yaw() {
        use three_d::vec4;

        let cog = [0.07_f32, -0.14_f32];
        let yaw = std::f32::consts::FRAC_PI_2;
        let inner_m = center_cross_transform(cog);
        let outer_m = arena_ring_transform(cog, yaw);

        // Both transforms share the exact same center on the arena floor.
        let inner_center = inner_m * vec4(0.0, 0.0, 0.0, 1.0);
        let outer_center = outer_m * vec4(0.0, 0.0, 0.0, 1.0);
        assert!((inner_center.x - cog[0]).abs() < 1e-6 && (inner_center.z - cog[1]).abs() < 1e-6);
        assert!((outer_center.x - cog[0]).abs() < 1e-6 && (outer_center.z - cog[1]).abs() < 1e-6);

        // North tick on the r=0.88 m outer ring rotates around the shifted center, not (0, 0).
        let north_p = outer_m * vec4(0.0, 0.0, 0.88, 1.0);
        assert!((north_p.x - (cog[0] - 0.88)).abs() < 1e-5);
        assert!((north_p.z - cog[1]).abs() < 1e-5);

        // Radial gap between inner ring (0.34 m) and outer ring (0.88 m) stays 0.54 m around 360 deg.
        for k in 0..8 {
            let a = (k as f32) * std::f32::consts::FRAC_PI_4;
            let p_in = inner_m * vec4(0.34 * a.sin(), 0.0, 0.34 * a.cos(), 1.0);
            let p_out = outer_m * vec4(0.88 * a.sin(), 0.0, 0.88 * a.cos(), 1.0);
            let r_in = ((p_in.x - cog[0]).powi(2) + (p_in.z - cog[1]).powi(2)).sqrt();
            let r_out = ((p_out.x - cog[0]).powi(2) + (p_out.z - cog[1]).powi(2)).sqrt();
            assert!((r_in - 0.34).abs() < 1e-5);
            assert!((r_out - 0.88).abs() < 1e-5);
            assert!(((r_out - r_in) - 0.54).abs() < 1e-5);
        }

        // Non-finite inputs fall back cleanly to identity.
        let safe = arena_ring_transform([f32::NAN, f32::INFINITY], f32::NAN);
        let safe_p = safe * vec4(0.0, 0.0, 0.88, 1.0);
        assert!(safe_p.x.abs() < 1e-6 && (safe_p.z - 0.88).abs() < 1e-5);
    }
}
