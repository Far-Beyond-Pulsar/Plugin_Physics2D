//! A collider component's shape as Rapier's, shared by the simulation and the
//! editor outlines.

use rapier2d::prelude::*;

use crate::components::*;

/// The smallest size a shape may have, world units.
const MIN_SIZE: f32 = 1e-3;

/// The finite points of the collider.
pub(crate) fn points(collider: &Collider2DComponent) -> Vec<Vector> {
    collider
        .points
        .iter()
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .map(|p| Vector::new(p[0], p[1]))
        .collect()
}

/// The collider's offset from its object; a part that is not finite is none.
pub(crate) fn offset(collider: &Collider2DComponent) -> [f32; 2] {
    collider.offset.map(|v| if v.is_finite() { v } else { 0.0 })
}

/// Whether `points` enclose an area (not all on one line).
fn has_area(points: &[Vector]) -> bool {
    let Some(&first) = points.first() else {
        return false;
    };
    let Some(along) = points
        .iter()
        .map(|&p| p - first)
        .find(|d| d.length_squared() > MIN_SIZE * MIN_SIZE)
    else {
        return false;
    };
    points
        .iter()
        .any(|&p| along.perp_dot(p - first).abs() > MIN_SIZE * along.length())
}

/// The collider's shape at its offset from the body; `None` when its points do
/// not make one.
pub(crate) fn builder(collider: &Collider2DComponent) -> Option<ColliderBuilder> {
    let [x, y] = offset(collider);
    Some(shape(collider)?.translation(Vector::new(x, y)))
}

fn shape(collider: &Collider2DComponent) -> Option<ColliderBuilder> {
    let radius = collider.radius.max(MIN_SIZE);
    match collider.shape {
        Shape2D::Box => {
            let [x, y] = collider.half_extents.map(|h| h.max(MIN_SIZE));
            Some(ColliderBuilder::cuboid(x, y))
        }
        Shape2D::Circle => Some(ColliderBuilder::ball(radius)),
        Shape2D::Capsule => Some(ColliderBuilder::capsule_y(
            collider.half_height.max(MIN_SIZE),
            radius,
        )),
        Shape2D::Polygon => {
            let points = points(collider);
            if !has_area(&points) {
                return None;
            }
            ColliderBuilder::convex_hull(&points)
        }
        Shape2D::Chain => {
            let points = points(collider);
            (points.len() >= 2).then(|| ColliderBuilder::polyline(points, None))
        }
    }
}
