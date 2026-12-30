//! The colliders as the editor viewport draws them: each enabled one as a
//! loop of world lines in its object's plane, sensors and selected objects in
//! their own colours. Rebuilt when a collider or its object changes; other
//! objects moving costs only a look at the journals.
//!
//! An outline is placed as the simulation places the body: the object's own
//! `Transform` X, Y and roll (parents and scale take no part), with the
//! collider's offset turned with it.

use std::collections::HashSet;

use engine_backend::scene::solid_cells::{solid_cells_of, solid_cells_revision};
use engine_backend::subsystems::render::EditorLines;
use pulsar_scenedb::{ChangeCursor, ChangeRead, ComponentChange, Entity, World};
use pulsar_world_registry::pulsar_scene_model::attachments::{ComponentOwner, enabled_components};
use pulsar_world_registry::pulsar_scene_model::shown::is_shown;
use pulsar_world_registry::pulsar_scene_model::{Parent, Selected, Transform, Visibility};

use crate::components::*;
use crate::shapes;

const SOLID_COLOR: [f32; 4] = [0.45, 0.9, 0.45, 1.0];
const SENSOR_COLOR: [f32; 4] = [0.35, 0.75, 1.0, 1.0];
const SELECTED_COLOR: [f32; 4] = [1.0, 0.72, 0.16, 1.0];
/// Segments of a full circle.
const CIRCLE_SEGMENTS: usize = 32;

/// The outline of `collider` in its object's space: points, and whether the
/// last joins the first.
pub(crate) fn outline(collider: &Collider2DComponent) -> (Vec<[f32; 2]>, bool) {
    let (mut points, closed) = centred(collider);
    let [x, y] = shapes::offset(collider);
    for p in &mut points {
        *p = [p[0] + x, p[1] + y];
    }
    (points, closed)
}

/// The outline around the shape's own origin.
fn centred(collider: &Collider2DComponent) -> (Vec<[f32; 2]>, bool) {
    use std::f32::consts::{PI, TAU};
    let radius = collider.radius.max(1e-3);
    let points = match collider.shape {
        Shape2D::Box => {
            let [x, y] = collider.half_extents.map(|h| h.max(1e-3));
            vec![[-x, -y], [x, -y], [x, y], [-x, y]]
        }
        Shape2D::Circle => arc([0.0, 0.0], radius, 0.0, TAU, CIRCLE_SEGMENTS),
        Shape2D::Capsule => {
            let h = collider.half_height.max(1e-3);
            let half = CIRCLE_SEGMENTS / 2;
            // Each cap includes its far end; the loop's edges are the sides.
            let cap = |y: f32, from: f32| {
                let step = PI / half as f32;
                arc([0.0, y], radius, from, PI + step, half + 1)
            };
            let mut points = cap(h, 0.0);
            points.extend(cap(-h, PI));
            points
        }
        Shape2D::Polygon => hull(collider),
        Shape2D::Chain => {
            let points = shapes::points(collider);
            return (points.iter().map(|p| [p.x, p.y]).collect(), false);
        }
        // Drawn from the object's content ([`cell_edges`]), not as one loop.
        Shape2D::Cells => Vec::new(),
    };
    (points, true)
}

/// The borders of the solid cells of `owner`: each side of a solid cell with no
/// solid cell beyond it, moved by the collider's offset.
fn cell_edges(world: &World, owner: Entity, offset: [f32; 2]) -> Vec<[[f32; 2]; 2]> {
    let Some(solid) = solid_cells_of(world, owner) else {
        return Vec::new();
    };
    let cells: HashSet<[i32; 2]> = solid.cells.iter().copied().collect();
    let [w, h] = solid.cell;
    let mut edges = Vec::new();
    for &[x, y] in &solid.cells {
        let at = |x: i32, y: i32| [x as f32 * w + offset[0], y as f32 * h + offset[1]];
        for (beyond, from, to) in [
            ([x, y - 1], at(x, y), at(x + 1, y)),
            ([x + 1, y], at(x + 1, y), at(x + 1, y + 1)),
            ([x, y + 1], at(x + 1, y + 1), at(x, y + 1)),
            ([x - 1, y], at(x, y + 1), at(x, y)),
        ] {
            if !cells.contains(&beyond) {
                edges.push([from, to]);
            }
        }
    }
    edges
}

/// The collider's outline as line segments in its object's space.
fn segments(world: &World, owner: Entity, collider: &Collider2DComponent) -> Vec<[[f32; 2]; 2]> {
    if collider.shape == Shape2D::Cells {
        return cell_edges(world, owner, shapes::offset(collider));
    }
    let (points, closed) = outline(collider);
    let edges = if closed {
        points.len()
    } else {
        points.len().saturating_sub(1)
    };
    (0..edges)
        .map(|i| [points[i], points[(i + 1) % points.len()]])
        .collect()
}

/// The corners of a polygon collider as the simulation builds it.
fn hull(collider: &Collider2DComponent) -> Vec<[f32; 2]> {
    let Some(shape) = shapes::builder(collider) else {
        return Vec::new();
    };
    let built = shape.build();
    let Some(polygon) = built.shape().as_convex_polygon() else {
        return Vec::new();
    };
    polygon.points().iter().map(|p| [p.x, p.y]).collect()
}

/// `segments` points of the circle around `centre`, from angle `from` over
/// `sweep` radians, the end excluded.
fn arc(centre: [f32; 2], radius: f32, from: f32, sweep: f32, segments: usize) -> Vec<[f32; 2]> {
    (0..segments)
        .map(|i| {
            let angle = from + sweep * i as f32 / segments as f32;
            [
                centre[0] + radius * angle.cos(),
                centre[1] + radius * angle.sin(),
            ]
        })
        .collect()
}

/// Every shown collider of `world` as line segments (two vertices each).
pub(crate) fn collider_lines(world: &World) -> Vec<helio::WorldVertex> {
    let mut lines = Vec::new();
    for (_, owner, collider) in enabled_components::<Collider2DComponent>(world) {
        if !collider.enabled || !is_shown(world, owner) {
            continue;
        }
        let Some(transform) = world.get::<Transform>(owner).map(|t| t.load()) else {
            continue;
        };
        let color = if world.get::<Selected>(owner).is_some() {
            SELECTED_COLOR
        } else if collider.sensor {
            SENSOR_COLOR
        } else {
            SOLID_COLOR
        };
        let (sin, cos) = f64::from(transform.rotation[2]).to_radians().sin_cos();
        let [x, y, z] = transform.position;
        for segment in segments(world, owner, collider) {
            for [px, py] in segment {
                let (px, py) = (f64::from(px), f64::from(py));
                let point = [x + px * cos - py * sin, y + px * sin + py * cos, z];
                lines.push(helio::WorldVertex::new(point, color));
            }
        }
    }
    lines
}

/// The editor line set: rebuilds when what it shows may have changed.
pub(crate) struct ColliderLines {
    cursors: Vec<ChangeCursor>,
    scratch: Vec<ComponentChange>,
    /// The world revision at the last poll; a smaller one means the world was
    /// replaced, and the cursors with it.
    revision: u64,
    /// The collider instances at the last build, and their objects: what a
    /// change must be about to matter.
    instances: HashSet<Entity>,
    owners: HashSet<Entity>,
    /// The objects with a cells collider, and their content's revision at the
    /// last build: content changes are in no journal watched here.
    cells: Vec<(Entity, Option<u64>)>,
    drawn: Option<Vec<helio::WorldVertex>>,
}

impl ColliderLines {
    pub(crate) fn new(world: &World) -> Self {
        Self {
            cursors: vec![
                world.open_change_cursor::<Collider2DComponent>(),
                world.open_change_cursor::<ComponentOwner>(),
                world.open_change_cursor_coalesced::<Transform>(),
                world.open_change_cursor::<Visibility>(),
                world.open_change_cursor::<Selected>(),
                world.open_change_cursor::<Parent>(),
            ],
            scratch: Vec::new(),
            revision: world.revision(),
            instances: HashSet::new(),
            owners: HashSet::new(),
            cells: Vec::new(),
            drawn: None,
        }
    }
}

impl EditorLines for ColliderLines {
    fn poll(&mut self, world: &World) -> Option<Vec<helio::WorldVertex>> {
        if world.revision() < self.revision {
            *self = Self::new(world);
        }
        self.revision = world.revision();
        let mut changed = self.drawn.is_none();
        // With no collider to outline, what moves is not looked at: a level can
        // move thousands of objects a frame. The first collider to come builds
        // the lines whatever these cursors missed.
        let watched = if self.drawn.is_some() && self.owners.is_empty() {
            2
        } else {
            self.cursors.len()
        };
        for (index, cursor) in self.cursors[..watched].iter_mut().enumerate() {
            self.scratch.clear();
            changed |= world.read_changes(cursor, &mut self.scratch) == ChangeRead::Overflowed;
            changed |= self.scratch.iter().any(|change| match index {
                // A collider appeared, changed or went.
                0 => true,
                // Attached, detached, enabled or disabled.
                1 => {
                    self.instances.contains(&change.entity)
                        || world.get::<Collider2DComponent>(change.entity).is_some()
                }
                // A flag or a parent, of an owner or of any object above it
                // (the lines are compared below).
                3 | 5 => true,
                // An owner moved, or was selected.
                _ => self.owners.contains(&change.entity),
            });
        }
        changed |= self
            .cells
            .iter()
            .any(|&(owner, revision)| solid_cells_revision(world, owner) != revision);
        if !changed {
            return None;
        }
        self.instances.clear();
        self.owners.clear();
        self.cells.clear();
        for (instance, owner, collider) in enabled_components::<Collider2DComponent>(world) {
            self.instances.insert(instance);
            self.owners.insert(owner);
            if collider.shape == Shape2D::Cells {
                self.cells.push((owner, solid_cells_revision(world, owner)));
            }
        }
        let lines = collider_lines(world);
        if self.drawn.as_ref() == Some(&lines) {
            return None;
        }
        self.drawn = Some(lines.clone());
        Some(lines)
    }
}

/// The plugin's editor line set over `world`.
pub(crate) fn new_collider_lines(world: &World) -> Box<dyn EditorLines> {
    Box::new(ColliderLines::new(world))
}

#[cfg(test)]
mod tests {
    use super::*;
    use pulsar_world_registry::pulsar_scene_model::TransformValue;
    use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};

    #[test]
    fn each_shape_has_an_outline_of_its_extent() {
        let extent = |c: Collider2DComponent| {
            let (points, closed) = outline(&c);
            let max = |axis: usize| points.iter().map(|p| p[axis]).fold(f32::MIN, f32::max);
            (max(0), max(1), closed)
        };
        let capsule = Collider2DComponent {
            shape: Shape2D::Capsule,
            half_height: 2.0,
            radius: 0.5,
            ..Default::default()
        };
        let (x, y, closed) = extent(capsule);
        assert!((x - 0.5).abs() < 1e-4 && (y - 2.5).abs() < 1e-4 && closed);
        let points = vec![[0.0, 0.0], [3.0, 0.0], [0.0, 2.0], [0.5, 0.5]];
        let polygon = Collider2DComponent {
            shape: Shape2D::Polygon,
            points: points.clone(),
            ..Default::default()
        };
        assert_eq!(
            outline(&polygon).0.len(),
            3,
            "the inner point is not a corner"
        );
        assert_eq!(extent(polygon), (3.0, 2.0, true));
        let chain = Collider2DComponent {
            shape: Shape2D::Chain,
            points,
            ..Default::default()
        };
        assert_eq!(extent(chain), (3.0, 2.0, false));
    }

    #[test]
    fn an_offset_moves_every_shapes_outline_and_turns_with_the_object() {
        let points = vec![[0.0, 0.0], [3.0, 0.0], [0.0, 2.0]];
        for shape in [
            Shape2D::Box,
            Shape2D::Circle,
            Shape2D::Capsule,
            Shape2D::Polygon,
            Shape2D::Chain,
        ] {
            let at = |offset| {
                outline(&Collider2DComponent {
                    shape,
                    offset,
                    points: points.clone(),
                    ..Default::default()
                })
                .0
            };
            let (plain, moved) = (at([0.0; 2]), at([5.0, -2.0]));
            assert_eq!(plain.len(), moved.len(), "{shape:?}");
            for (a, b) in plain.iter().zip(&moved) {
                assert!(
                    (b[0] - a[0] - 5.0).abs() < 1e-4 && (b[1] - a[1] + 2.0).abs() < 1e-4,
                    "{shape:?}: {a:?} {b:?}"
                );
            }
        }

        // A quarter turn: an offset along the object's x is up in the world.
        let mut world = World::new();
        let owner = world.spawn();
        world.insert(
            owner,
            Transform::new(TransformValue {
                rotation: [0.0, 0.0, 90.0],
                scale: [3.0, 3.0, 1.0],
                ..TransformValue::default()
            }),
        );
        let instance = attachments::spawn_instance(
            &mut world,
            owner,
            NewInstance::new(COLLIDER_2D_CLASS_NAME),
        )
        .unwrap();
        world.insert(
            instance,
            Collider2DComponent {
                offset: [4.0, 0.0],
                ..Default::default()
            },
        );
        for vertex in collider_lines(&world) {
            assert!((vertex.position.x.abs() - 0.5).abs() < 1e-4, "{vertex:?}");
            assert!((vertex.position.y - 4.0).abs() < 0.5 + 1e-4, "{vertex:?}");
        }
    }

    #[test]
    fn a_collider_is_outlined_where_its_object_is() {
        let mut world = World::new();
        let mut lines = ColliderLines::new(&world);
        let owner = world.spawn();
        world.insert(
            owner,
            Transform::new(TransformValue {
                position: [10.0, 5.0, 2.0],
                rotation: [0.0, 0.0, 90.0],
                ..TransformValue::default()
            }),
        );
        let instance = attachments::spawn_instance(
            &mut world,
            owner,
            NewInstance::new(COLLIDER_2D_CLASS_NAME),
        )
        .unwrap();
        world.insert(
            instance,
            Collider2DComponent {
                half_extents: [2.0, 1.0],
                ..Default::default()
            },
        );
        let drawn = lines.poll(&world).expect("first poll draws");
        assert_eq!(drawn.len(), 8, "four edges");
        for vertex in &drawn {
            // Turned a quarter: 1 wide either side, 2 high.
            assert!((vertex.position.x - 10.0).abs() < 1.0 + 1e-6, "{vertex:?}");
            assert!((vertex.position.y - 5.0).abs() < 2.0 + 1e-6, "{vertex:?}");
            assert_eq!(vertex.position.z, 2.0);
        }
        assert!(lines.poll(&world).is_none(), "nothing changed");
        world
            .get_mut::<Transform>(owner)
            .unwrap()
            .get_mut()
            .position[0] = 20.0;
        let moved = lines.poll(&world).expect("its object moved");
        assert!(moved.iter().all(|v| v.position.x > 18.0), "{moved:?}");
        world
            .get_mut::<Collider2DComponent>(instance)
            .unwrap()
            .enabled = false;
        assert_eq!(lines.poll(&world), Some(Vec::new()));
    }
}
