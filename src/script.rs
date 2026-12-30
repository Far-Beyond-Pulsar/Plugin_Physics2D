//! What scripts and Blueprints ask of the running 2D simulation: the pushes of
//! `RigidBody2DComponent` and the `physics2d::` queries.
//!
//! Queries see the colliders as the last step left them, so before the first
//! step of a play they find nothing. `layers` names collision layers of the
//! project, separated by commas; empty is every layer. `ignore` is an object to
//! pass through, usually the one that asks. Sensors are passed through.

use glam::Vec3;
use pulsar_scenedb::{Entity, World};
use pulsar_script_vm::{Host, NativeBuilder, NativeFn, Obj};
use pulsar_world_registry::pulsar_scene_model::attachments::ComponentOwner;
use rapier2d::parry::shape::{Ball, Cuboid, Shape};
use rapier2d::prelude::*;

use crate::sim::{Session, with_session};

/// The 2D part of a script's vector.
pub(crate) fn flat(v: Vec3) -> Vector {
    Vector::new(finite(v.x), finite(v.y))
}

/// A script's number; zero for one that is not (a division by zero), which
/// would take the body and its object with it.
pub(crate) fn finite(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

/// The object of the body component `component`.
fn owner(world: &World, component: Entity) -> Result<Entity, String> {
    world
        .get::<ComponentOwner>(component)
        .map(ComponentOwner::entity)
        .ok_or_else(|| "the RigidBody2DComponent belongs to no object".to_string())
}

/// Change the body of `component`'s object, if it is simulated. `change` sets
/// its flag when it gave the body a force, which the next step takes back.
pub(crate) fn body(
    world: &World,
    component: Entity,
    change: impl FnOnce(&mut RigidBody, &mut bool),
) -> Result<(), String> {
    let owner = owner(world, component)?;
    with_session(world, |session| {
        let Some(&handle) = session.owners.get(&owner) else {
            return;
        };
        let Some(body) = session.bodies.get_mut(handle) else {
            return;
        };
        let mut forced = false;
        change(body, &mut forced);
        if forced && !session.forced.contains(&handle) {
            session.forced.push(handle);
        }
    });
    Ok(())
}

/// Read the body of `component`'s object; the default while it is not simulated.
pub(crate) fn read<T: Default>(
    world: &World,
    component: Entity,
    ask: impl FnOnce(&RigidBody) -> T,
) -> Result<T, String> {
    let owner = owner(world, component)?;
    let found = with_session(world, |session| {
        let handle = session.owners.get(&owner)?;
        session.bodies.get(*handle).map(ask)
    });
    Ok(found.flatten().unwrap_or_default())
}

/// Run `ask` over the solid colliders `layers` selects, `ignore`'s left out.
fn query<T>(
    session: &Session,
    layers: &str,
    ignore: Entity,
    ask: impl FnOnce(&QueryPipeline<'_>) -> T,
) -> T {
    let groups = InteractionGroups::new(
        Group::ALL,
        Group::from_bits_retain(session.layers.mask(layers)),
        InteractionTestMode::And,
    );
    let others =
        |handle: ColliderHandle, _: &Collider| session.owner_of_collider(handle) != Some(ignore);
    let filter = QueryFilter::new()
        .exclude_sensors()
        .groups(groups)
        .predicate(&others);
    ask(&session.broad_phase.as_query_pipeline(
        session.narrow_phase.query_dispatcher(),
        &session.bodies,
        &session.colliders,
        filter,
    ))
}

/// The first solid collider on the line from `start` to `end`: its object, the
/// point, the surface's normal and the distance there.
pub(crate) fn cast_ray(
    world: &World,
    start: Vec3,
    end: Vec3,
    layers: &str,
    ignore: Entity,
) -> Option<(Entity, Vec3, Vec3, f64)> {
    let line = flat(end - start);
    let length = line.length();
    if !length.is_finite() || length <= 0.0 {
        return None;
    }
    let ray = Ray::new(flat(start), line / length);
    with_session(world, |session| {
        query(session, layers, ignore, |pipeline| {
            let (collider, hit) = pipeline.cast_ray_and_get_normal(&ray, length, true)?;
            let at = ray.point_at(hit.time_of_impact);
            Some((
                session.owner_of_collider(collider)?,
                Vec3::new(at.x, at.y, start.z),
                Vec3::new(hit.normal.x, hit.normal.y, 0.0),
                f64::from(hit.time_of_impact),
            ))
        })
    })
    .flatten()
}

/// The objects with a solid collider touching `shape` at `center`, each once.
pub(crate) fn overlapping(
    world: &World,
    center: Vec3,
    shape: &dyn Shape,
    layers: &str,
    ignore: Entity,
) -> Vec<Entity> {
    with_session(world, |session| {
        query(session, layers, ignore, |pipeline| {
            let at = Pose::new(flat(center), 0.0);
            let mut objects = Vec::new();
            for (collider, _) in pipeline.intersect_shape(at, shape) {
                if let Some(owner) = session.owner_of_collider(collider)
                    && !objects.contains(&owner)
                {
                    objects.push(owner);
                }
            }
            objects
        })
    })
    .unwrap_or_default()
}

/// What the plugin's root registers.
pub(crate) fn all() -> Vec<NativeFn> {
    vec![raycast(), overlap_circle(), overlap_box()]
}

fn node(name: &str, title: &str, doc: &str) -> NativeBuilder {
    NativeFn::builder(name)
        .doc(doc)
        .attr("category", "Physics 2D")
        .attr("display_name", title)
}

fn raycast() -> NativeFn {
    node(
        "physics2d::raycast",
        "Raycast 2D",
        "The first solid 2D collider on the line from `start` to `end`. Without one, \
         `hit` is false and `point` is `end`.",
    )
    .attr("outputs", "hit,object,point,normal,distance")
    .params(["start", "end", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, start: Obj<Vec3>, end: Obj<Vec3>, layers: String, ignore: Entity| {
            match cast_ray(host.world(), start.0, end.0, &layers, ignore) {
                Some((object, point, normal, distance)) => {
                    (true, object, Obj(point), Obj(normal), distance)
                }
                None => (
                    false,
                    Entity::DANGLING,
                    Obj(end.0),
                    Obj(Vec3::ZERO),
                    f64::from(flat(end.0 - start.0).length()),
                ),
            }
        },
    )
}

fn overlap_circle() -> NativeFn {
    node(
        "physics2d::overlap_circle",
        "Overlap Circle 2D",
        "The objects with a solid 2D collider in a circle, each once.",
    )
    .attr("outputs", "objects")
    .params(["center", "radius", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, center: Obj<Vec3>, radius: f64, layers: String, ignore: Entity| {
            let ball = Ball::new((radius as f32).max(1e-3));
            overlapping(host.world(), center.0, &ball, &layers, ignore)
        },
    )
}

fn overlap_box() -> NativeFn {
    node(
        "physics2d::overlap_box",
        "Overlap Box 2D",
        "The objects with a solid 2D collider in a box along the world's axes, each \
         once. `size` is its full width and height.",
    )
    .attr("outputs", "objects")
    .params(["center", "size", "layers", "ignore"])
    .side_effect_free()
    .build(
        |host: &mut Host, center: Obj<Vec3>, size: Obj<Vec3>, layers: String, ignore: Entity| {
            let half = (flat(size.0) * 0.5).abs().max(Vector::splat(1e-3));
            overlapping(host.world(), center.0, &Cuboid::new(half), &layers, ignore)
        },
    )
}
