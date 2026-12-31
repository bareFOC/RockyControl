//! URDF parsing (`urdf-rs`), forward kinematics (`k::Chain<f32>`), up-axis detection, and AABB grounding.

use std::collections::HashMap;

use rk_control::JointCalibration;
use rk_proto::MAX_JOINTS;
use k::InverseKinematicsSolver as _;
use k::nalgebra::{self, Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

/// Vertical coordinate convention of a URDF model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum UpAxis {
    /// Y-up convention (e.g. bundled `rocky_mk1.urdf` / graphics-native exports).
    YUp,
    /// Standard ROS / SolidWorks / Fusion360 / Onshape URDF convention (+Z is up).
    ZUp,
}

impl UpAxis {
    pub const fn label(self) -> &'static str {
        match self {
            Self::YUp => "Y-Up",
            Self::ZUp => "Z-Up (ROS)",
        }
    }

    /// Root rotation aligning the URDF frame into the Y-up 3D viewport frame.
    ///
    /// For standard ROS Z-Up (`+X` forward, `+Y` left, `+Z` up), maps:
    /// - URDF `+X` (front) -> Viewport `+Z` (Front camera side)
    /// - URDF `+Y` (left)  -> Viewport `+X` (viewer's right when facing Front)
    /// - URDF `+Z` (up)    -> Viewport `+Y` (world vertical up)
    pub fn root_rotation(self) -> UnitQuaternion<f32> {
        match self {
            Self::YUp => UnitQuaternion::identity(),
            Self::ZUp => {
                UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -std::f32::consts::FRAC_PI_2)
                    * UnitQuaternion::from_axis_angle(
                        &Vector3::x_axis(),
                        -std::f32::consts::FRAC_PI_2,
                    )
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    Revolute,
    Continuous,
    Prismatic,
}

impl JointKind {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Revolute => "revolute",
            Self::Continuous => "continuous",
            Self::Prismatic => "prismatic",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LimbGroup {
    HeadTorso,
    LeftArm,
    RightArm,
    LeftLeg,
    RightLeg,
}

impl LimbGroup {
    pub fn label(self) -> &'static str {
        match self {
            Self::HeadTorso => "Head & Torso",
            Self::LeftArm => "Left Arm",
            Self::RightArm => "Right Arm",
            Self::LeftLeg => "Left Leg",
            Self::RightLeg => "Right Leg",
        }
    }

    pub const ALL: [Self; 5] = [
        Self::HeadTorso,
        Self::LeftArm,
        Self::RightArm,
        Self::LeftLeg,
        Self::RightLeg,
    ];
}

#[derive(Clone, Debug)]
pub struct JointMeta {
    pub index: usize,
    pub name: String,
    pub label: String,
    pub kind: JointKind,
    pub group: LimbGroup,
    pub parent_link: String,
    pub child_link: String,
    pub axis: [f32; 3],
    pub origin_xyz: [f32; 3],
    pub default_min_rad: f32,
    pub default_max_rad: f32,
    pub default_rad: f32,
}

#[derive(Clone, Debug)]
pub struct LinkSummary {
    pub name: String,
    pub parent_link: Option<String>,
    pub joint_name: Option<String>,
    pub joint_index: Option<usize>,
    pub visual_count: usize,
    pub mesh_refs: Vec<String>,
}

#[derive(Clone, Debug)]
pub enum VisualShape {
    Box([f32; 3]),
    Cylinder { radius: f32, length: f32 },
    Sphere { radius: f32 },
    Mesh { filename: String, scale: [f32; 3] },
}

#[derive(Clone, Debug)]
pub struct LinkVisual {
    pub link_name: String,
    pub joint_index: Option<usize>,
    pub local_offset: Isometry3<f32>,
    pub shape: VisualShape,
    pub rgba: [f32; 4],
    /// Exact scaled vertex AABB `(min, max)` in the visual's local frame (before `local_offset`).
    /// Populated for STL/OBJ meshes from `AssetBundle` so assembly-baked STLs ground accurately.
    pub local_aabb: Option<([f32; 3], [f32; 3])>,
}

impl LinkVisual {
    /// Returns the visual geometry's world-space center, accounting for `local_aabb`
    /// on assembly-baked STL/OBJ meshes where `local_offset` sits at the assembly origin.
    pub fn world_center(&self, link_iso: &Isometry3<f32>) -> Point3<f32> {
        let world = link_iso * self.local_offset;
        if let Some((bmin, bmax)) = self.local_aabb {
            world.transform_point(&Point3::new(
                0.5 * (bmin[0] + bmax[0]),
                0.5 * (bmin[1] + bmax[1]),
                0.5 * (bmin[2] + bmax[2]),
            ))
        } else {
            Point3::from(world.translation.vector)
        }
    }

    /// Computes the exact minimum world-Y of this visual geometry under `world = link_iso * local_offset`.
    pub fn world_min_y(&self, link_iso: &Isometry3<f32>) -> f32 {
        let world = link_iso * self.local_offset;
        if let Some((bmin, bmax)) = self.local_aabb {
            let c = Point3::new(
                0.5 * (bmin[0] + bmax[0]),
                0.5 * (bmin[1] + bmax[1]),
                0.5 * (bmin[2] + bmax[2]),
            );
            let hx = 0.5 * (bmax[0] - bmin[0]);
            let hy = 0.5 * (bmax[1] - bmin[1]);
            let hz = 0.5 * (bmax[2] - bmin[2]);
            let wc = world.transform_point(&c);
            let r = world.rotation.to_rotation_matrix();
            let half_y = r[(1, 0)].abs() * hx + r[(1, 1)].abs() * hy + r[(1, 2)].abs() * hz;
            return wc.y - half_y;
        }
        match self.shape {
            VisualShape::Box(s) => {
                let r = world.rotation.to_rotation_matrix();
                let half_y = 0.5
                    * (r[(1, 0)].abs() * s[0]
                        + r[(1, 1)].abs() * s[1]
                        + r[(1, 2)].abs() * s[2]);
                world.translation.y - half_y
            }
            VisualShape::Cylinder { radius, length } => {
                world.translation.y - radius.max(length * 0.5)
            }
            VisualShape::Sphere { radius } => world.translation.y - radius,
            VisualShape::Mesh { .. } => {
                // Without mesh bytes, fall back to the actual link joint origin rather than
                // assembly-baked `local_offset` so upper-body links never pin grounding at y = 0.
                link_iso.translation.y
            }
        }
    }
}

/// Forward kinematics evaluator backed by `urdf-rs` + `k::Chain<f32>`.
pub struct KinematicRig {
    pub robot_name: String,
    pub chain: k::Chain<f32>,
    pub joints: Vec<JointMeta>,
    pub links: Vec<LinkSummary>,
    pub visuals: Vec<LinkVisual>,
    pub up_axis: UpAxis,
    /// Maps each `chain` DOF index to `(actuator_index, mimic_scale)`.
    pub chain_joint_map: Vec<(usize, f32)>,
    /// Root height above floor so any uploaded robot stands cleanly grounded on `y = 0`.
    pub root_y_offset: f32,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
}

impl KinematicRig {
    pub fn from_urdf_xml(xml: &str) -> Result<Self, String> {
        Self::from_urdf_xml_with_up(xml, None)
    }

    /// Parses the URDF from `bundle` and extracts exact STL/OBJ mesh bounds from the
    /// bundled mesh files so dynamic foot grounding and camera framing match the true meshes.
    pub fn from_bundle(bundle: &crate::AssetBundle) -> Result<Self, String> {
        let mut rig = Self::from_urdf_xml(&bundle.urdf_xml)?;
        rig.apply_bundle_mesh_bounds(bundle);
        Ok(rig)
    }

    /// Populates exact scaled vertex AABBs for every `VisualShape::Mesh` present in `bundle`
    /// and refreshes static grounding and bounding extents.
    pub fn apply_bundle_mesh_bounds(&mut self, bundle: &crate::AssetBundle) {
        let mut any_updated = false;
        for vis in &mut self.visuals {
            if let VisualShape::Mesh { filename, scale } = &vis.shape {
                if let Some((path, bytes)) = bundle.resolve_mesh_bytes(filename) {
                    if let Some(aabb) = compute_mesh_aabb(path, bytes, *scale) {
                        vis.local_aabb = Some(aabb);
                        any_updated = true;
                    }
                }
            }
        }
        if any_updated {
            self.recompute_grounding();
        }
    }

    pub fn from_urdf_xml_with_up(xml: &str, up_override: Option<UpAxis>) -> Result<Self, String> {
        let robot =
            urdf_rs::read_from_string(xml).map_err(|e| format!("Failed to parse URDF XML: {e}"))?;

        // Build top-level material lookup table (`<robot><material name="..."><color .../></material>`)
        let mut material_colors: HashMap<String, [f32; 4]> = HashMap::new();
        for mat in &robot.materials {
            if let Some(c) = &mat.color {
                material_colors.insert(
                    mat.name.clone(),
                    [
                        c.rgba[0] as f32,
                        c.rgba[1] as f32,
                        c.rgba[2] as f32,
                        c.rgba[3] as f32,
                    ],
                );
            }
        }

        // Build k::Chain<f32> via explicit k::NodeBuilder tree from urdf_rs::Robot
        let mut child_to_joint: HashMap<String, &urdf_rs::Joint> = HashMap::new();
        let mut parent_to_children: HashMap<String, Vec<&urdf_rs::Joint>> = HashMap::new();
        for j in &robot.joints {
            child_to_joint.insert(j.child.link.clone(), j);
            parent_to_children
                .entry(j.parent.link.clone())
                .or_default()
                .push(j);
        }

        let root_link_name = robot
            .links
            .iter()
            .find(|l| !child_to_joint.contains_key(&l.name))
            .map(|l| l.name.clone())
            .or_else(|| robot.links.first().map(|l| l.name.clone()))
            .ok_or_else(|| "URDF contains no links".to_string())?;

        let root_node = k::Node::new(
            k::NodeBuilder::<f32>::new()
                .name(&root_link_name)
                .joint_type(k::JointType::Fixed)
                .finalize(),
        );

        let mut joint_metas: Vec<JointMeta> = Vec::new();
        let mut link_to_joint_idx: HashMap<String, usize> = HashMap::new();
        let mut raw_chain_entries: Vec<(Option<usize>, Option<(String, f32)>)> = Vec::new();

        fn attach_children(
            parent_link: &str,
            parent_node: &k::Node<f32>,
            parent_to_children: &HashMap<String, Vec<&urdf_rs::Joint>>,
            joint_metas: &mut Vec<JointMeta>,
            link_to_joint_idx: &mut HashMap<String, usize>,
            raw_chain_entries: &mut Vec<(Option<usize>, Option<(String, f32)>)>,
        ) {
            let Some(children) = parent_to_children.get(parent_link) else {
                return;
            };
            for j in children {
                let xyz = j.origin.xyz;
                let rpy = j.origin.rpy;
                let rot = UnitQuaternion::from_euler_angles(
                    rpy[0] as f32,
                    rpy[1] as f32,
                    rpy[2] as f32,
                );
                let trans = Translation3::new(xyz[0] as f32, xyz[1] as f32, xyz[2] as f32);

                let axis_raw = [j.axis.xyz[0] as f32, j.axis.xyz[1] as f32, j.axis.xyz[2] as f32];
                let axis_vec = Vector3::new(axis_raw[0], axis_raw[1], axis_raw[2]);
                let unit_axis = nalgebra::Unit::try_new(axis_vec, 1e-6)
                    .unwrap_or_else(|| nalgebra::Unit::new_normalize(Vector3::z()));

                let kind_opt = match j.joint_type {
                    urdf_rs::JointType::Revolute => Some(JointKind::Revolute),
                    urdf_rs::JointType::Continuous => Some(JointKind::Continuous),
                    urdf_rs::JointType::Prismatic => Some(JointKind::Prismatic),
                    _ => None,
                };

                let mut builder = k::NodeBuilder::<f32>::new()
                    .name(&j.child.link)
                    .translation(trans)
                    .rotation(rot);

                if let Some(kind) = kind_opt.filter(|_| joint_metas.len() < MAX_JOINTS) {
                    let (lo, hi) = match kind {
                        JointKind::Continuous => {
                            let min_r = (j.limit.lower as f32).clamp(-3.1416, 3.1416);
                            let max_r = (j.limit.upper as f32).clamp(-3.1416, 3.1416);
                            if min_r < max_r {
                                (min_r, max_r)
                            } else {
                                (-std::f32::consts::PI, std::f32::consts::PI)
                            }
                        }
                        JointKind::Revolute => {
                            let min_r = (j.limit.lower as f32).clamp(-3.1416, 3.1416);
                            let max_r = (j.limit.upper as f32).clamp(-3.1416, 3.1416);
                            if min_r < max_r {
                                (min_r, max_r)
                            } else {
                                (-1.57, 1.57)
                            }
                        }
                        JointKind::Prismatic => {
                            let min_d = (j.limit.lower as f32).clamp(-2.0, 2.0);
                            let max_d = (j.limit.upper as f32).clamp(-2.0, 2.0);
                            if min_d < max_d {
                                (min_d, max_d)
                            } else {
                                (-0.15, 0.15)
                            }
                        }
                    };

                    builder = match kind {
                        JointKind::Prismatic => builder
                            .joint_type(k::JointType::Linear { axis: unit_axis })
                            .limits(Some(k::joint::Range::new(lo, hi))),
                        JointKind::Revolute | JointKind::Continuous => builder
                            .joint_type(k::JointType::Rotational { axis: unit_axis })
                            .limits(Some(k::joint::Range::new(lo, hi))),
                    };

                    if let Some(mimic) = &j.mimic {
                        let mult = mimic.multiplier.unwrap_or(1.0) as f32;
                        raw_chain_entries.push((None, Some((mimic.joint.clone(), mult))));
                    } else {
                        let idx = joint_metas.len();
                        let default_rad = if kind == JointKind::Prismatic {
                            0.0_f32.clamp(lo, hi)
                        } else {
                            default_stance_angle(&j.name).clamp(lo, hi)
                        };
                        joint_metas.push(JointMeta {
                            index: idx,
                            name: j.name.clone(),
                            label: prettify_joint_name(&j.name),
                            kind,
                            group: classify_limb_group(&j.name),
                            parent_link: j.parent.link.clone(),
                            child_link: j.child.link.clone(),
                            axis: [unit_axis.x, unit_axis.y, unit_axis.z],
                            origin_xyz: [xyz[0] as f32, xyz[1] as f32, xyz[2] as f32],
                            default_min_rad: lo,
                            default_max_rad: hi,
                            default_rad,
                        });
                        link_to_joint_idx.insert(j.child.link.clone(), idx);
                        raw_chain_entries.push((Some(idx), None));
                    }
                } else {
                    builder = builder.joint_type(k::JointType::Fixed);
                }

                let child_node = k::Node::new(builder.finalize());
                child_node.set_parent(parent_node);

                attach_children(
                    &j.child.link,
                    &child_node,
                    parent_to_children,
                    joint_metas,
                    link_to_joint_idx,
                    raw_chain_entries,
                );
            }
        }

        attach_children(
            &root_link_name,
            &root_node,
            &parent_to_children,
            &mut joint_metas,
            &mut link_to_joint_idx,
            &mut raw_chain_entries,
        );

        let mut has_follower = vec![false; joint_metas.len()];
        for (_, mimic_opt) in &raw_chain_entries {
            if let Some((target_name, _)) = mimic_opt {
                if let Some(m) = joint_metas.iter().find(|jm| jm.name == *target_name) {
                    has_follower[m.index] = true;
                }
            }
        }
        for (idx, has) in has_follower.iter().enumerate() {
            if *has {
                joint_metas[idx].default_min_rad *= 2.0;
                joint_metas[idx].default_max_rad *= 2.0;
                joint_metas[idx].default_rad *= 2.0;
            }
        }
        let chain_joint_map: Vec<(usize, f32)> = raw_chain_entries
            .into_iter()
            .map(|(act_opt, mimic_opt)| {
                if let Some(act) = act_opt {
                    let scale = if has_follower[act] { 0.5_f32 } else { 1.0_f32 };
                    (act, scale)
                } else if let Some((target_name, mult)) = mimic_opt {
                    let act = joint_metas
                        .iter()
                        .find(|jm| jm.name == target_name)
                        .map(|jm| jm.index)
                        .unwrap_or(0);
                    (act, 0.5_f32 * mult)
                } else {
                    (0, 0.0_f32)
                }
            })
            .collect();

        let chain = k::Chain::from_root(root_node);

        // Extract link summaries & visual geometries with full top-level material resolution
        let mut visuals = Vec::new();
        let mut links = Vec::with_capacity(robot.links.len());

        for link in &robot.links {
            let joint_index = link_to_joint_idx.get(&link.name).copied();
            let parent_joint = child_to_joint.get(&link.name).copied();
            let mut mesh_refs = Vec::new();

            if link.visual.is_empty() {
                visuals.push(LinkVisual {
                    link_name: link.name.clone(),
                    joint_index,
                    local_offset: Isometry3::identity(),
                    shape: VisualShape::Box([0.05, 0.05, 0.05]),
                    rgba: [0.32, 0.37, 0.44, 1.0],
                    local_aabb: None,
                });
            } else {
                for vis in &link.visual {
                    let xyz = vis.origin.xyz;
                    let rpy = vis.origin.rpy;
                    let local_offset = Isometry3::from_parts(
                        Translation3::new(xyz[0] as f32, xyz[1] as f32, xyz[2] as f32),
                        UnitQuaternion::from_euler_angles(
                            rpy[0] as f32,
                            rpy[1] as f32,
                            rpy[2] as f32,
                        ),
                    );
                    let shape = match &vis.geometry {
                        urdf_rs::Geometry::Box { size } => {
                            VisualShape::Box([size[0] as f32, size[1] as f32, size[2] as f32])
                        }
                        urdf_rs::Geometry::Cylinder { radius, length } => VisualShape::Cylinder {
                            radius: *radius as f32,
                            length: *length as f32,
                        },
                        urdf_rs::Geometry::Sphere { radius } => VisualShape::Sphere {
                            radius: *radius as f32,
                        },
                        urdf_rs::Geometry::Mesh { filename, scale } => {
                            let s = scale
                                .map(|v| [v[0] as f32, v[1] as f32, v[2] as f32])
                                .unwrap_or([1.0, 1.0, 1.0]);
                            mesh_refs.push(filename.clone());
                            VisualShape::Mesh {
                                filename: filename.clone(),
                                scale: s,
                            }
                        }
                        _ => VisualShape::Box([0.06, 0.06, 0.06]),
                    };

                    let rgba = vis
                        .material
                        .as_ref()
                        .and_then(|m| {
                            m.color
                                .as_ref()
                                .map(|c| {
                                    [
                                        c.rgba[0] as f32,
                                        c.rgba[1] as f32,
                                        c.rgba[2] as f32,
                                        c.rgba[3] as f32,
                                    ]
                                })
                                .or_else(|| material_colors.get(&m.name).copied())
                        })
                        .unwrap_or([0.36, 0.42, 0.50, 1.0]);

                    visuals.push(LinkVisual {
                        link_name: link.name.clone(),
                        joint_index,
                        local_offset,
                        shape,
                        rgba,
                        local_aabb: None,
                    });
                }
            }

            links.push(LinkSummary {
                name: link.name.clone(),
                parent_link: parent_joint.map(|j| j.parent.link.clone()),
                joint_name: parent_joint.map(|j| j.name.clone()),
                joint_index,
                visual_count: link.visual.len(),
                mesh_refs,
            });
        }

        let detected_up = up_override.unwrap_or_else(|| detect_up_axis(&robot, &chain));

        let mut rig = Self {
            robot_name: robot.name,
            chain,
            joints: joint_metas,
            links,
            visuals,
            up_axis: detected_up,
            chain_joint_map,
            root_y_offset: 0.0,
            bounds_min: [-0.3, 0.0, -0.3],
            bounds_max: [0.3, 1.2, 0.3],
        };
        rig.recompute_grounding();
        Ok(rig)
    }

    pub fn set_up_axis(&mut self, up_axis: UpAxis) {
        if self.up_axis != up_axis {
            self.up_axis = up_axis;
            self.recompute_grounding();
        }
    }

    /// Computes accurate visual AABB in default pose and grounds the lowest point at `y = 0`.
    pub fn recompute_grounding(&mut self) {
        self.root_y_offset = 0.0;
        let pose = self.default_pose();
        let transforms = self.compute_link_transforms(&pose);

        let mut min_v = Vector3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY);
        let mut max_v = Vector3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY);

        for vis in &self.visuals {
            let Some(iso) = transforms.get(&vis.link_name) else {
                continue;
            };
            let world = iso * vis.local_offset;
            if let Some((bmin, bmax)) = vis.local_aabb {
                for &x in &[bmin[0], bmax[0]] {
                    for &y in &[bmin[1], bmax[1]] {
                        for &z in &[bmin[2], bmax[2]] {
                            let p = world.transform_point(&Point3::new(x, y, z));
                            min_v.x = min_v.x.min(p.x);
                            min_v.y = min_v.y.min(p.y);
                            min_v.z = min_v.z.min(p.z);
                            max_v.x = max_v.x.max(p.x);
                            max_v.y = max_v.y.max(p.y);
                            max_v.z = max_v.z.max(p.z);
                        }
                    }
                }
                continue;
            }
            if matches!(vis.shape, VisualShape::Mesh { .. }) {
                // Assembly-baked STLs without loaded mesh bytes: use the actual link joint origin.
                let lp = iso.translation.vector;
                for &pad in &[-0.04_f32, 0.04_f32] {
                    min_v.x = min_v.x.min(lp.x + pad);
                    min_v.y = min_v.y.min(lp.y + pad);
                    min_v.z = min_v.z.min(lp.z + pad);
                    max_v.x = max_v.x.max(lp.x + pad);
                    max_v.y = max_v.y.max(lp.y + pad);
                    max_v.z = max_v.z.max(lp.z + pad);
                }
                continue;
            }
            let half = match vis.shape {
                VisualShape::Box(s) => Vector3::new(s[0] * 0.5, s[1] * 0.5, s[2] * 0.5),
                VisualShape::Cylinder { radius, length } => match self.up_axis {
                    UpAxis::YUp => Vector3::new(radius, length * 0.5, radius),
                    UpAxis::ZUp => Vector3::new(radius, radius, length * 0.5),
                },
                VisualShape::Sphere { radius } => Vector3::new(radius, radius, radius),
                VisualShape::Mesh { .. } => unreachable!(),
            };
            for &sx in &[-1.0_f32, 1.0_f32] {
                for &sy in &[-1.0_f32, 1.0_f32] {
                    for &sz in &[-1.0_f32, 1.0_f32] {
                        let p = world.transform_point(&Point3::new(
                            sx * half.x,
                            sy * half.y,
                            sz * half.z,
                        ));
                        min_v.x = min_v.x.min(p.x);
                        min_v.y = min_v.y.min(p.y);
                        min_v.z = min_v.z.min(p.z);
                        max_v.x = max_v.x.max(p.x);
                        max_v.y = max_v.y.max(p.y);
                        max_v.z = max_v.z.max(p.z);
                    }
                }
            }
        }

        if min_v.y.is_finite() && max_v.y.is_finite() {
            self.root_y_offset = -min_v.y;
            self.bounds_min = [min_v.x, 0.0, min_v.z];
            self.bounds_max = [max_v.x, (max_v.y - min_v.y).max(0.05), max_v.z];
        } else {
            self.root_y_offset = 0.0;
            self.bounds_min = [-0.25, 0.0, -0.25];
            self.bounds_max = [0.25, 1.0, 0.25];
        }
    }

    pub fn bounds_center(&self) -> [f32; 3] {
        [
            0.5 * (self.bounds_min[0] + self.bounds_max[0]),
            0.5 * (self.bounds_min[1] + self.bounds_max[1]),
            0.5 * (self.bounds_min[2] + self.bounds_max[2]),
        ]
    }

    pub fn bounds_radius(&self) -> f32 {
        let dx = self.bounds_max[0] - self.bounds_min[0];
        let dy = self.bounds_max[1] - self.bounds_min[1];
        let dz = self.bounds_max[2] - self.bounds_min[2];
        (0.5 * (dx * dx + dy * dy + dz * dz).sqrt()).clamp(0.15, 10.0)
    }

    /// Evaluates full 3D world poses for every link in the URDF using `k::Chain<f32>`.
    pub fn compute_link_transforms(
        &self,
        angles_rad: &[f32; MAX_JOINTS],
    ) -> HashMap<String, Isometry3<f32>> {
        self.compute_link_transforms_with_tilt(angles_rad, 0.0, 0.0, 0.0)
    }

    /// Evaluates full 3D world poses with live IMU torso `(pitch_rad, roll_rad)` tilt
    /// and dynamic lowest-point foot grounding so the stance foot stays planted on `y = 0`.
    pub fn compute_link_transforms_with_tilt(
        &self,
        angles_rad: &[f32; MAX_JOINTS],
        pitch_rad: f32,
        roll_rad: f32,
        yaw_rad: f32,
    ) -> HashMap<String, Isometry3<f32>> {
        let (map, _) = self.compute_link_transforms_with_root(angles_rad, pitch_rad, roll_rad, yaw_rad);
        map
    }

    fn compute_link_transforms_with_root(
        &self,
        angles_rad: &[f32; MAX_JOINTS],
        pitch_rad: f32,
        roll_rad: f32,
        yaw_rad: f32,
    ) -> (HashMap<String, Isometry3<f32>>, Isometry3<f32>) {
        let dof = self.chain.dof();
        let positions: Vec<f32> = (0..dof)
            .map(|d| {
                if let Some(&(act_idx, scale)) = self.chain_joint_map.get(d) {
                    angles_rad.get(act_idx).copied().unwrap_or(0.0_f32) * scale
                } else {
                    angles_rad.get(d).copied().unwrap_or(0.0_f32)
                }
            })
            .collect();
        let _ = self.chain.set_joint_positions_clamped(&positions);
        self.chain.update_transforms();

        let base_rot = self.up_axis.root_rotation();
        // Pitch tilts torso forward (+X axis in Y-Up world); roll tilts sideways (+Z axis)
        let tilt_rot = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), pitch_rad)
            * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), -roll_rad);
        // Heading is a world-Y rotation applied outside the torso tilt.
        let yaw_rot = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), yaw_rad);
        let combined_rot = yaw_rot * tilt_rot * base_rot;

        let mut raw_map = HashMap::with_capacity(self.visuals.len() + self.links.len() + 2);
        for node in self.chain.iter() {
            let maybe_link_name = node.link().as_ref().map(|l| l.name.clone());
            let link_name = maybe_link_name.unwrap_or_else(|| node.joint().name.clone());
            let iso = node.world_transform().unwrap_or_else(Isometry3::identity);
            raw_map.insert(link_name, iso);
        }

        // Dynamic foot grounding: keep the lowest visual point resting cleanly on the arena floor y = 0
        let prelim_iso = Isometry3::from_parts(Translation3::identity(), combined_rot);
        let mut min_y = f32::INFINITY;
        for vis in &self.visuals {
            if let Some(iso) = raw_map.get(&vis.link_name) {
                let link_world = prelim_iso * iso;
                min_y = min_y.min(vis.world_min_y(&link_world));
            }
        }
        let ground_y = if min_y.is_finite() {
            -min_y
        } else {
            self.root_y_offset
        };

        let root_iso = Isometry3::from_parts(Translation3::new(0.0, ground_y, 0.0), combined_rot);
        let mut map = HashMap::with_capacity(raw_map.len());
        for (name, iso) in raw_map {
            map.insert(name, root_iso * iso);
        }
        (map, root_iso)
    }

    /// Returns `(world_pivot, world_unit_axis)` for a movable joint given current link transforms.
    pub fn joint_world_pivot_and_axis(
        &self,
        joint_idx: usize,
        transforms: &HashMap<String, Isometry3<f32>>,
    ) -> Option<(Point3<f32>, Vector3<f32>)> {
        let jm = self.joints.get(joint_idx)?;
        let iso = transforms.get(&jm.child_link)?;
        let pivot = Point3::from(iso.translation.vector);
        let local_axis = Vector3::new(jm.axis[0], jm.axis[1], jm.axis[2]);
        let world_axis = (iso.rotation * local_axis)
            .try_normalize(1e-6)
            .unwrap_or_else(Vector3::y);
        Some((pivot, world_axis))
    }

    /// Returns true if `link_name` is a leaf/limb end-effector suited for multi-joint IK dragging.
    pub fn is_ik_end_effector(&self, link_name: &str) -> bool {
        let lower = link_name.to_ascii_lowercase();
        lower.contains("forearm")
            || lower.contains("hand")
            || lower.contains("wrist")
            || lower.contains("gripper")
            || lower.contains("foot")
    }

    /// Solves position-only damped-least-squares Jacobian IK (`k::JacobianIkSolver`)
    /// so dragging an arm/hand or foot link directly on the 3D robot moves the entire limb naturally.
    pub fn solve_limb_ik(
        &self,
        target_link: &str,
        current_angles: &[f32; MAX_JOINTS],
        world_target: Point3<f32>,
        pitch_rad: f32,
        roll_rad: f32,
        calibration: &[JointCalibration],
    ) -> Option<[f32; MAX_JOINTS]> {
        self.solve_limb_ik_with_yaw(
            target_link,
            current_angles,
            world_target,
            pitch_rad,
            roll_rad,
            0.0,
            calibration,
        )
    }

    /// Yaw-aware variant of [`Self::solve_limb_ik`] used by the viewport so IK
    /// targets are transformed through the same world-Y heading as the rendered robot.
    pub fn solve_limb_ik_with_yaw(
        &self,
        target_link: &str,
        current_angles: &[f32; MAX_JOINTS],
        world_target: Point3<f32>,
        pitch_rad: f32,
        roll_rad: f32,
        yaw_rad: f32,
        calibration: &[JointCalibration],
    ) -> Option<[f32; MAX_JOINTS]> {
        let (_, root_iso) = self.compute_link_transforms_with_root(current_angles, pitch_rad, roll_rad, yaw_rad);
        let end_node = self.chain.find(target_link)?;
        let serial = k::SerialChain::from_end(end_node);
        if serial.dof() == 0 {
            return None;
        }

        let local_target_pt = root_iso.inverse_transform_point(&world_target);
        let cur_end = serial.end_transform();
        let target_iso = Isometry3::from_parts(Translation3::from(local_target_pt.coords), cur_end.rotation);

        let solver = k::JacobianIkSolver::new(0.005_f32, 0.05_f32, 0.5_f32, 32);
        let constraints = k::Constraints {
            position_x: true,
            position_y: true,
            position_z: true,
            rotation_x: false,
            rotation_y: false,
            rotation_z: false,
            ignored_joint_names: vec!["waist_yaw".to_string()],
        };
        let _ = solver.solve_with_constraints(&serial, &target_iso, &constraints);

        let solved_positions = self.chain.joint_positions();
        let mut out = *current_angles;
        for (i, &val) in solved_positions.iter().enumerate() {
            if i < self.joints.len() && val.is_finite() {
                let (lo, hi) = calibration
                    .get(i)
                    .map(|c| (c.min_rad, c.max_rad))
                    .unwrap_or((self.joints[i].default_min_rad, self.joints[i].default_max_rad));
                out[i] = val.clamp(lo, hi);
            }
        }
        Some(out)
    }

    /// Generates predicted 3D link-origin sweeps (`+delta_rad` and `-delta_rad`) for
    /// every actuated joint relative to `base_angles`, for use with
    /// [`crate::motion_match::match_moved_joint`].
    pub fn candidate_sweeps(
        &self,
        base_angles: &[f32; MAX_JOINTS],
        delta_rad: f32,
    ) -> Vec<crate::motion_match::CandidateSweep> {
        let delta = delta_rad.abs().max(1e-3_f32);
        let base_map = self.compute_link_transforms(base_angles);
        let mut link_names: Vec<&str> = base_map.keys().map(String::as_str).collect();
        link_names.sort_unstable();
        let base_pts: Vec<[f32; 3]> = link_names
            .iter()
            .map(|n| {
                let t = base_map[*n].translation.vector;
                [t.x, t.y, t.z]
            })
            .collect();

        let mut sweeps = Vec::with_capacity(self.joints.len() * 2);
        for j in &self.joints {
            for sign in [1_i8, -1_i8] {
                let mut nudged = *base_angles;
                nudged[j.index] = (base_angles[j.index] + (sign as f32) * delta)
                    .clamp(j.default_min_rad, j.default_max_rad);
                let after_map = self.compute_link_transforms(&nudged);
                let mut before_pts = Vec::new();
                let mut after_pts = Vec::new();
                for (name, bp) in link_names.iter().zip(base_pts.iter()) {
                    let Some(iso) = after_map.get(*name) else {
                        continue;
                    };
                    let t = iso.translation.vector;
                    let ap = [t.x, t.y, t.z];
                    let d2 = (ap[0] - bp[0]).powi(2)
                        + (ap[1] - bp[1]).powi(2)
                        + (ap[2] - bp[2]).powi(2);
                    if d2 > 1e-8_f32 {
                        before_pts.push(*bp);
                        after_pts.push(ap);
                    }
                }
                sweeps.push(crate::motion_match::CandidateSweep {
                    joint_index: j.index,
                    sign,
                    before_pts,
                    after_pts,
                });
            }
        }
        sweeps
    }

    pub fn default_calibration(&self) -> Vec<JointCalibration> {
        self.joints
            .iter()
            .map(|j| JointCalibration {
                zero_offset_rad: 0.0,
                inverted: false,
                min_rad: j.default_min_rad,
                max_rad: j.default_max_rad,
                ..Default::default()
            })
            .collect()
    }

    pub fn default_pose(&self) -> [f32; MAX_JOINTS] {
        let mut pose = [0.0_f32; MAX_JOINTS];
        for j in &self.joints {
            pose[j.index] = j.default_rad;
        }
        pose
    }

    /// Resolves a joint by exact URDF name or canonical limb alias (e.g. `l_knee_pitch` -> `l_knee_upper`).
    pub fn find_joint_with_alias(&self, name: &str) -> Option<&JointMeta> {
        if let Some(j) = self.joints.iter().find(|jm| jm.name == name) {
            return Some(j);
        }
        let alias = match name {
            "l_knee_pitch" => Some("l_knee_upper"),
            "r_knee_pitch" => Some("r_knee_upper"),
            "l_elbow_pitch" => Some("l_elbow_upper"),
            "r_elbow_pitch" => Some("r_elbow_upper"),
            "l_knee_upper" => Some("l_knee_pitch"),
            "r_knee_upper" => Some("r_knee_pitch"),
            "l_elbow_upper" => Some("l_elbow_pitch"),
            "r_elbow_upper" => Some("r_elbow_pitch"),
            _ => None,
        };
        alias.and_then(|alt| self.joints.iter().find(|jm| jm.name == alt))
    }
}

/// Automatically detects whether a URDF was authored in standard ROS Z-Up or Y-Up.
fn detect_up_axis(robot: &urdf_rs::Robot, chain: &k::Chain<f32>) -> UpAxis {
    chain.update_transforms();
    let (mut min_y, mut max_y) = (f32::INFINITY, f32::NEG_INFINITY);
    let (mut min_z, mut max_z) = (f32::INFINITY, f32::NEG_INFINITY);
    for node in chain.iter() {
        let iso = node.world_transform().unwrap_or_else(Isometry3::identity);
        let t = iso.translation.vector;
        min_y = min_y.min(t.y);
        max_y = max_y.max(t.y);
        min_z = min_z.min(t.z);
        max_z = max_z.max(t.z);
    }

    let y_span = if min_y.is_finite() { max_y - min_y } else { 0.0 };
    let z_span = if min_z.is_finite() { max_z - min_z } else { 0.0 };

    let z_axes = robot
        .joints
        .iter()
        .filter(|j| j.axis.xyz[2].abs() > 0.7 && j.name.to_ascii_lowercase().contains("yaw"))
        .count();
    let y_axes = robot
        .joints
        .iter()
        .filter(|j| j.axis.xyz[1].abs() > 0.7 && j.name.to_ascii_lowercase().contains("yaw"))
        .count();

    if z_axes > y_axes {
        UpAxis::ZUp
    } else if y_axes > z_axes && y_span > z_span * 1.15 {
        UpAxis::YUp
    } else if z_span >= y_span * 0.85 {
        UpAxis::ZUp
    } else {
        UpAxis::YUp
    }
}

fn classify_limb_group(name: &str) -> LimbGroup {
    let lower = name.to_ascii_lowercase();
    if lower.starts_with("l_") && (lower.contains("shoulder") || lower.contains("elbow") || lower.contains("arm") || lower.contains("wrist")) {
        LimbGroup::LeftArm
    } else if lower.starts_with("r_") && (lower.contains("shoulder") || lower.contains("elbow") || lower.contains("arm") || lower.contains("wrist")) {
        LimbGroup::RightArm
    } else if lower.starts_with("l_") && (lower.contains("hip") || lower.contains("knee") || lower.contains("ankle") || lower.contains("leg")) {
        LimbGroup::LeftLeg
    } else if lower.starts_with("r_") && (lower.contains("hip") || lower.contains("knee") || lower.contains("ankle") || lower.contains("leg")) {
        LimbGroup::RightLeg
    } else {
        LimbGroup::HeadTorso
    }
}

fn prettify_joint_name(name: &str) -> String {
    name.split('_')
        .map(|part| match part {
            "l" => "L".to_string(),
            "r" => "R".to_string(),
            other => {
                let mut chars = other.chars();
                match chars.next() {
                    Some(c) => format!("{}{}", c.to_ascii_uppercase(), chars.as_str()),
                    None => String::new(),
                }
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn default_stance_angle(name: &str) -> f32 {
    match name {
        // Upright relaxed arms: stretched straight down along the sides with tiny anti-clip roll.
        "l_shoulder_pitch" | "r_shoulder_pitch" => 0.0,
        "l_shoulder_roll" => 0.03,
        "r_shoulder_roll" => -0.03,
        "l_elbow_pitch" | "r_elbow_pitch" => 0.0,
        "l_elbow_upper" | "r_elbow_upper" => 0.0,
        "l_hip_pitch" | "r_hip_pitch" => -0.15,
        "l_hip_roll" => 0.03,
        "r_hip_roll" => -0.03,
        "l_knee_pitch" | "r_knee_pitch" => 0.30,
        "l_knee_upper" | "r_knee_upper" => 0.15,
        "l_ankle_pitch" | "r_ankle_pitch" => -0.15,
        "l_ankle_roll" => -0.03,
        "r_ankle_roll" => 0.03,
        _ => 0.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::AssetBundle;

    #[test]
    fn zup_root_rotation_faces_viewport_front_plus_z() {
        let rot = UpAxis::ZUp.root_rotation();
        let fwd = rot * Vector3::x();
        let left = rot * Vector3::y();
        let up = rot * Vector3::z();

        assert!((fwd - Vector3::z()).norm() < 1e-5, "URDF +X forward must map to viewport +Z Front, got {fwd:?}");
        assert!((left - Vector3::x()).norm() < 1e-5, "URDF +Y left must map to viewport +X, got {left:?}");
        assert!((up - Vector3::y()).norm() < 1e-5, "URDF +Z up must map to viewport +Y, got {up:?}");
    }

    #[test]
    fn bundled_humanoid_resolves_knee_and_elbow_aliases() {
        let bundle = AssetBundle::bundled_humanoid();
        let rig = KinematicRig::from_urdf_xml(&bundle.urdf_xml).expect("bundled humanoid URDF parses");
        assert!(rig.find_joint_with_alias("l_knee_pitch").is_some());
        assert!(rig.find_joint_with_alias("r_knee_pitch").is_some());
        assert!(rig.find_joint_with_alias("l_elbow_pitch").is_some());
        assert!(rig.find_joint_with_alias("r_elbow_pitch").is_some());
    }

    #[test]
    fn bundled_humanoid_feet_stay_grounded_when_crouching_and_stretching() {
        let bundle = AssetBundle::bundled_humanoid();
        let rig = KinematicRig::from_bundle(&bundle).expect("bundled humanoid rig parses");

        let foot_vis = rig
            .visuals
            .iter()
            .find(|v| v.link_name == "Foot_Left_1")
            .expect("Foot_Left_1 visual exists");
        assert!(foot_vis.local_aabb.is_some(), "STL mesh AABB must be populated");

        let l_hip = rig.find_joint_with_alias("l_hip_pitch").unwrap().index;
        let r_hip = rig.find_joint_with_alias("r_hip_pitch").unwrap().index;
        let l_knee = rig.find_joint_with_alias("l_knee_pitch").unwrap().index;
        let r_knee = rig.find_joint_with_alias("r_knee_pitch").unwrap().index;
        let l_ank = rig.find_joint_with_alias("l_ankle_pitch").unwrap().index;
        let r_ank = rig.find_joint_with_alias("r_ankle_pitch").unwrap().index;

        // Test straight stretch, nominal stance, and deep crouch: foot sole must stay on y = 0.
        for &(hip, knee, ank, label) in &[
            (-0.04_f32, 0.08_f32, -0.04_f32, "tall stretch"),
            (-0.18_f32, 0.36_f32, -0.18_f32, "nominal stance"),
            (-0.55_f32, 1.10_f32, -0.55_f32, "deep crouch"),
        ] {
            let mut pose = rig.default_pose();
            pose[l_hip] = hip;
            pose[r_hip] = hip;
            pose[l_knee] = knee;
            pose[r_knee] = knee;
            pose[l_ank] = ank;
            pose[r_ank] = ank;
            let tf = rig.compute_link_transforms(&pose);
            let foot_iso = tf.get("Foot_Left_1").expect("Foot_Left_1 transform");
            let sole_y = foot_vis.world_min_y(foot_iso);
            assert!(
                sole_y.abs() < 0.002,
                "{label}: foot sole must remain planted on y = 0 (got sole_y={sole_y:.5} m)"
            );
        }
    }
}

/// Computes exact scaled local vertex AABB `(min, max)` from raw STL (binary or ASCII)
/// or Wavefront OBJ mesh bytes with zero extra crate dependencies.
fn compute_mesh_aabb(path: &str, bytes: &[u8], scale: [f32; 3]) -> Option<([f32; 3], [f32; 3])> {
    let lower = path.to_ascii_lowercase();
    if lower.ends_with(".obj") {
        return parse_obj_aabb(bytes, scale);
    }
    parse_stl_aabb(bytes, scale).or_else(|| parse_obj_aabb(bytes, scale))
}

fn parse_stl_aabb(bytes: &[u8], scale: [f32; 3]) -> Option<([f32; 3], [f32; 3])> {
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    let mut count = 0usize;

    // Binary STL: 80-byte header + u32 triangle count + 50 bytes per triangle
    if bytes.len() >= 84 {
        let ntri = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if ntri > 0 && bytes.len() == 84usize.saturating_add(ntri.saturating_mul(50)) {
            for t in 0..ntri {
                let base = 84 + t * 50;
                for v in 0..3 {
                    let o = base + 12 + v * 12;
                    let x = f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]])
                        * scale[0];
                    let y = f32::from_le_bytes([
                        bytes[o + 4],
                        bytes[o + 5],
                        bytes[o + 6],
                        bytes[o + 7],
                    ]) * scale[1];
                    let z = f32::from_le_bytes([
                        bytes[o + 8],
                        bytes[o + 9],
                        bytes[o + 10],
                        bytes[o + 11],
                    ]) * scale[2];
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        min[0] = min[0].min(x);
                        min[1] = min[1].min(y);
                        min[2] = min[2].min(z);
                        max[0] = max[0].max(x);
                        max[1] = max[1].max(y);
                        max[2] = max[2].max(z);
                        count += 1;
                    }
                }
            }
            return (count > 0).then_some((min, max));
        }
    }

    // ASCII STL fallback (`vertex x y z`)
    let text = std::str::from_utf8(bytes).ok()?;
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("vertex") {
            let mut parts = rest.split_whitespace();
            if let (Some(xs), Some(ys), Some(zs)) = (parts.next(), parts.next(), parts.next()) {
                if let (Ok(x), Ok(y), Ok(z)) =
                    (xs.parse::<f32>(), ys.parse::<f32>(), zs.parse::<f32>())
                {
                    let (sx, sy, sz) = (x * scale[0], y * scale[1], z * scale[2]);
                    if sx.is_finite() && sy.is_finite() && sz.is_finite() {
                        min[0] = min[0].min(sx);
                        min[1] = min[1].min(sy);
                        min[2] = min[2].min(sz);
                        max[0] = max[0].max(sx);
                        max[1] = max[1].max(sy);
                        max[2] = max[2].max(sz);
                        count += 1;
                    }
                }
            }
        }
    }
    (count > 0).then_some((min, max))
}

fn parse_obj_aabb(bytes: &[u8], scale: [f32; 3]) -> Option<([f32; 3], [f32; 3])> {
    let text = std::str::from_utf8(bytes).ok()?;
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    let mut count = 0usize;
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("v ") {
            let mut parts = rest.split_whitespace();
            if let (Some(xs), Some(ys), Some(zs)) = (parts.next(), parts.next(), parts.next()) {
                if let (Ok(x), Ok(y), Ok(z)) =
                    (xs.parse::<f32>(), ys.parse::<f32>(), zs.parse::<f32>())
                {
                    let (sx, sy, sz) = (x * scale[0], y * scale[1], z * scale[2]);
                    if sx.is_finite() && sy.is_finite() && sz.is_finite() {
                        min[0] = min[0].min(sx);
                        min[1] = min[1].min(sy);
                        min[2] = min[2].min(sz);
                        max[0] = max[0].max(sx);
                        max[1] = max[1].max(sy);
                        max[2] = max[2].max(sz);
                        count += 1;
                    }
                }
            }
        }
    }
    (count > 0).then_some((min, max))
}

