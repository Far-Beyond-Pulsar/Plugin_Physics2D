//! The drag handles of 2D colliders and joints: where they are, and what
//! dragging one does to its component. The maths only; the editor tool mode
//! (`collider_mode`) draws them and follows the pointer.
//!
//! Positions are in the object's space unless said: turned by its roll about
//! its position, as the simulation places bodies (the scale takes no part).

// Built for tests without the editor, which is the only caller of some of it.
#![cfg_attr(not(feature = "editor"), allow(dead_code))]

use crate::components::*;

/// The smallest half size, radius or half height a drag leaves.
const MIN_SIZE: f32 = 0.01;

/// Which part of a shape or joint a handle moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Handle {
    /// A side or corner of a box: -1, 0 or 1 along x and y.
    Box(i8, i8),
    /// The rim of a circle.
    Radius,
    /// The side of a capsule.
    CapsuleSide,
    /// An end of a capsule.
    CapsuleEnd,
    /// A corner of a polygon or chain.
    Point(usize),
    /// The middle of the edge after a point: dragging it adds a corner.
    Midpoint(usize),
    /// A joint's point on its object.
    Anchor,
    /// A joint's point in the world, when it is not automatic and joins the
    /// world.
    ConnectedAnchor,
}

/// What a drag writes: a property of the component and its new value.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Value {
    Pair([f32; 2]),
    Number(f32),
    Points(Vec<[f32; 2]>),
}

impl Value {
    pub(crate) fn boxed(&self) -> Box<dyn std::any::Any> {
        match self {
            Self::Pair(v) => Box::new(*v),
            Self::Number(v) => Box::new(*v),
            Self::Points(v) => Box::new(v.clone()),
        }
    }
}

pub(crate) type Writes = Vec<(&'static str, Value)>;

fn add(a: [f32; 2], b: [f32; 2]) -> [f32; 2] {
    [a[0] + b[0], a[1] + b[1]]
}

fn sub(a: [f32; 2], b: [f32; 2]) -> [f32; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

/// The handles of `collider`, in its object's space.
pub(crate) fn collider_handles(collider: &Collider2DComponent) -> Vec<(Handle, [f32; 2])> {
    let at = |x: f32, y: f32| add([x, y], collider.offset);
    let radius = collider.radius.max(MIN_SIZE);
    match collider.shape {
        Shape2D::Box => {
            let [x, y] = collider.half_extents.map(|h| h.max(MIN_SIZE));
            let mut handles = Vec::with_capacity(8);
            for sx in [-1i8, 0, 1] {
                for sy in [-1i8, 0, 1] {
                    if (sx, sy) != (0, 0) {
                        let p = at(f32::from(sx) * x, f32::from(sy) * y);
                        handles.push((Handle::Box(sx, sy), p));
                    }
                }
            }
            handles
        }
        Shape2D::Circle => [[radius, 0.0], [0.0, radius], [-radius, 0.0], [0.0, -radius]]
            .map(|[x, y]| (Handle::Radius, at(x, y)))
            .to_vec(),
        Shape2D::Capsule => {
            let end = collider.half_height.max(MIN_SIZE) + radius;
            vec![
                (Handle::CapsuleSide, at(-radius, 0.0)),
                (Handle::CapsuleSide, at(radius, 0.0)),
                (Handle::CapsuleEnd, at(0.0, end)),
                (Handle::CapsuleEnd, at(0.0, -end)),
            ]
        }
        Shape2D::Polygon | Shape2D::Chain => {
            let points = &collider.points;
            let mut handles: Vec<_> = points
                .iter()
                .enumerate()
                .map(|(i, &p)| (Handle::Point(i), add(p, collider.offset)))
                .collect();
            let edges = match collider.shape {
                Shape2D::Chain => points.len().saturating_sub(1),
                _ if points.len() > 2 => points.len(),
                _ => 0,
            };
            for i in 0..edges {
                let (a, b) = (points[i], points[(i + 1) % points.len()]);
                let middle = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
                handles.push((Handle::Midpoint(i), add(middle, collider.offset)));
            }
            handles
        }
        // The content's cells are edited where the content is.
        Shape2D::Cells => Vec::new(),
    }
}

/// What dragging `handle` of `collider` to `to` (object space) writes.
/// `collider` is as the drag found it, so a drag does not build on itself.
pub(crate) fn drag_collider(
    collider: &Collider2DComponent,
    handle: Handle,
    to: [f32; 2],
) -> Writes {
    let local = sub(to, collider.offset);
    match handle {
        Handle::Box(sx, sy) => {
            // The side opposite the dragged one stays where it is.
            let mut half = collider.half_extents.map(|h| h.max(MIN_SIZE));
            let mut offset = collider.offset;
            for (axis, side) in [sx, sy].into_iter().enumerate() {
                if side == 0 {
                    continue;
                }
                let side = f32::from(side);
                let fixed = offset[axis] - side * half[axis];
                let size = ((to[axis] - fixed) * side).max(2.0 * MIN_SIZE);
                half[axis] = size * 0.5;
                offset[axis] = fixed + side * half[axis];
            }
            vec![
                ("half_extents", Value::Pair(half)),
                ("offset", Value::Pair(offset)),
            ]
        }
        Handle::Radius => vec![(
            "radius",
            Value::Number(local[0].hypot(local[1]).max(MIN_SIZE)),
        )],
        Handle::CapsuleSide => vec![("radius", Value::Number(local[0].abs().max(MIN_SIZE)))],
        Handle::CapsuleEnd => vec![(
            "half_height",
            Value::Number((local[1].abs() - collider.radius).max(MIN_SIZE)),
        )],
        Handle::Point(i) => {
            let mut points = collider.points.clone();
            let Some(point) = points.get_mut(i) else {
                return Vec::new();
            };
            *point = local;
            vec![("points", Value::Points(points))]
        }
        Handle::Midpoint(i) => {
            let mut points = collider.points.clone();
            if i >= points.len() {
                return Vec::new();
            }
            points.insert(i + 1, local);
            vec![("points", Value::Points(points))]
        }
        Handle::Anchor | Handle::ConnectedAnchor => Vec::new(),
    }
}

/// What removing the corner `handle` writes; `None` when it is not a corner or
/// the shape needs it (a polygon keeps three, a chain two).
pub(crate) fn remove_point(collider: &Collider2DComponent, handle: Handle) -> Option<Writes> {
    let Handle::Point(i) = handle else {
        return None;
    };
    let needed = match collider.shape {
        Shape2D::Polygon => 3,
        Shape2D::Chain => 2,
        _ => return None,
    };
    if collider.points.len() <= needed || i >= collider.points.len() {
        return None;
    }
    let mut points = collider.points.clone();
    points.remove(i);
    Some(vec![("points", Value::Points(points))])
}

/// What dragging a joint's `handle` to `to` writes: the anchor in the object's
/// space, the connected anchor in the world.
pub(crate) fn drag_joint(handle: Handle, to: [f32; 2]) -> Writes {
    match handle {
        Handle::Anchor => vec![("anchor", Value::Pair(to))],
        Handle::ConnectedAnchor => vec![("connected_anchor", Value::Pair(to))],
        _ => Vec::new(),
    }
}

/// An object's placement as the simulation reads it: x, y and roll in degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Pose2D {
    pub(crate) position: [f64; 2],
    pub(crate) roll: f32,
}

impl Pose2D {
    pub(crate) fn to_world(self, local: [f32; 2]) -> [f64; 2] {
        let (sin, cos) = f64::from(self.roll).to_radians().sin_cos();
        let [x, y] = local.map(f64::from);
        [
            self.position[0] + x * cos - y * sin,
            self.position[1] + x * sin + y * cos,
        ]
    }

    pub(crate) fn to_local(self, world: [f64; 2]) -> [f32; 2] {
        let (sin, cos) = f64::from(self.roll).to_radians().sin_cos();
        let (x, y) = (world[0] - self.position[0], world[1] - self.position[1]);
        [(x * cos + y * sin) as f32, (-x * sin + y * cos) as f32]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair(writes: &Writes, name: &str) -> [f32; 2] {
        match writes.iter().find(|(n, _)| *n == name) {
            Some((_, Value::Pair(v))) => *v,
            other => panic!("{name}: {other:?}"),
        }
    }

    #[test]
    fn dragging_a_box_side_keeps_the_opposite_side() {
        let collider = Collider2DComponent {
            half_extents: [1.0, 2.0],
            offset: [0.5, 0.0],
            ..Default::default()
        };
        let writes = drag_collider(&collider, Handle::Box(1, 0), [3.5, 9.0]);
        // The left side was at -0.5 and stays; the right one goes to 3.5.
        assert_eq!(pair(&writes, "half_extents"), [2.0, 2.0]);
        assert_eq!(pair(&writes, "offset"), [1.5, 0.0]);
        // Dragged past the other side, the box stops at its smallest.
        let writes = drag_collider(&collider, Handle::Box(1, 0), [-5.0, 0.0]);
        assert_eq!(pair(&writes, "half_extents")[0], MIN_SIZE);
    }

    #[test]
    fn a_midpoint_drag_adds_a_corner_and_a_polygon_keeps_three() {
        let collider = Collider2DComponent {
            shape: Shape2D::Polygon,
            points: vec![[0.0, 0.0], [2.0, 0.0], [0.0, 2.0]],
            ..Default::default()
        };
        assert_eq!(collider_handles(&collider).len(), 6);
        let writes = drag_collider(&collider, Handle::Midpoint(2), [-1.0, 1.0]);
        let Value::Points(points) = &writes[0].1 else {
            panic!("{writes:?}");
        };
        assert_eq!(points[3], [-1.0, 1.0]);
        assert!(remove_point(&collider, Handle::Point(0)).is_none());
    }

    #[test]
    fn a_turned_object_maps_points_there_and_back() {
        let pose = Pose2D {
            position: [10.0, 5.0],
            roll: 90.0,
        };
        let world = pose.to_world([2.0, 0.0]);
        assert!((world[0] - 10.0).abs() < 1e-6 && (world[1] - 7.0).abs() < 1e-6);
        let local = pose.to_local(world);
        assert!((local[0] - 2.0).abs() < 1e-5 && local[1].abs() < 1e-5);
    }
}
