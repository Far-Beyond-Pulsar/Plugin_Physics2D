//! The platformer character: its input becomes a body's velocity, its ground
//! contact is read back, and its camera is kept on it and inside the level.

use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::pulsar_scene_model::Transform;
use pulsar_world_registry::pulsar_scene_model::attachments::{self, ComponentOwner};
use rapier2d::prelude::*;

use crate::components::*;
use crate::sim::Session;

/// The camera class the character keeps on itself.
const CAMERA: &str = "CameraComponent";
/// How far in front of the 2D plane the orthographic eye stands.
const EYE_Z: f32 = 10.0;
/// A contact normal this close to straight up is ground.
const GROUND_NORMAL: f32 = 0.6;

/// One enabled character as the frame found it.
pub(crate) struct Driver {
    owner: Entity,
    instance: Entity,
    state: Character2DComponent,
}

/// The enabled characters.
pub(crate) fn collect(world: &World) -> Vec<Driver> {
    world
        .query::<(&Character2DComponent, &ComponentOwner)>()
        .filter(|(_, (c, link))| c.enabled && link.is_enabled())
        .map(|(instance, (c, link))| Driver {
            owner: link.entity(),
            instance,
            state: c.clone(),
        })
        .collect()
}

/// Before the step: the walk and the jump.
pub(crate) fn drive(session: &mut Session, drivers: &[Driver]) {
    for d in drivers {
        let Some(&handle) = session.owners.get(&d.owner) else {
            continue;
        };
        let Some(body) = session.bodies.get_mut(handle) else {
            continue;
        };
        let mut velocity = body.linvel();
        velocity.x = d.state.move_input.clamp(-1.0, 1.0) * d.state.walk_speed;
        if d.state.jump && d.state.grounded {
            velocity.y = d.state.jump_speed;
        }
        body.set_linvel(velocity, true);
    }
}

/// Whether any collider of the body touches something beneath it.
fn grounded(session: &Session, handle: RigidBodyHandle) -> bool {
    let Some(body) = session.bodies.get(handle) else {
        return false;
    };
    body.colliders().iter().any(|&collider| {
        session
            .narrow_phase
            .contact_pairs_with(collider)
            .any(|pair| {
                pair.has_any_active_contact()
                    && pair.manifolds.iter().any(|m| {
                        // The normal points from the first collider to the second.
                        let up = if pair.collider1 == collider {
                            -m.data.normal.y
                        } else {
                            m.data.normal.y
                        };
                        !m.points.is_empty() && up > GROUND_NORMAL
                    })
            })
    })
}

/// After the step: what the body stands on, the spent jump, and the camera.
pub(crate) fn settle(world: &mut World, session: &Session, drivers: &[Driver]) {
    for d in drivers {
        let Some(&handle) = session.owners.get(&d.owner) else {
            continue;
        };
        let on_ground = grounded(session, handle);
        // A jump request lasts one step: asked in the air it is not kept for the landing.
        let spent = d.state.jump;
        if on_ground != d.state.grounded || spent {
            if let Some(mut c) = world.get_mut::<Character2DComponent>(d.instance) {
                c.grounded = on_ground;
                c.jump = false;
            }
        }
        place_camera(world, d);
    }
}

/// Stand the owner's camera over the character, inside the bounds. The camera
/// is placed through its `eye_offset`, which is in the owner's space.
fn place_camera(world: &mut World, d: &Driver) {
    let has_camera = attachments::instances(world, d.owner)
        .iter()
        .any(|i| attachments::meta(world, *i).is_some_and(|m| m.class_name == CAMERA));
    if !has_camera {
        return;
    }
    let Some(position) = world.get::<Transform>(d.owner).map(|t| t.load().position) else {
        return;
    };
    let half_height = pulsar_world_registry::get_component_property(
        world,
        d.owner,
        CAMERA,
        0,
        "orthographic_size",
    )
    .ok()
    .and_then(|v| v.as_f64())
    .unwrap_or(7.0) as f32;
    let half_width = half_height * d.state.camera_aspect.max(0.1);
    let mut eye = [position[0] as f32, position[1] as f32 + d.state.camera_lift];
    if d.state.clamp_camera {
        let (lo, hi) = (d.state.camera_bounds_min, d.state.camera_bounds_max);
        eye[0] = clamp_view(eye[0], lo[0], hi[0], half_width);
        eye[1] = clamp_view(eye[1], lo[1], hi[1], half_height);
    }
    let offset = [
        eye[0] - position[0] as f32,
        eye[1] - position[1] as f32,
        EYE_Z - position[2] as f32,
    ];
    let current =
        pulsar_world_registry::get_component_property(world, d.owner, CAMERA, 0, "eye_offset")
            .ok()
            .and_then(|v| serde_json::from_value::<[f32; 3]>(v).ok());
    if current.is_some_and(|c| c.iter().zip(offset).all(|(a, b)| (a - b).abs() < 1e-4)) {
        return;
    }
    if let Err(error) = pulsar_world_registry::set_component_property(
        world,
        d.owner,
        CAMERA,
        0,
        "eye_offset",
        serde_json::json!(offset),
    ) {
        tracing::warn!("character2d: {CAMERA}.eye_offset: {error}");
    }
}

/// `centre` kept so a view `half` wide either side stays inside `lo..hi`; a
/// view larger than the bounds is centred on them.
fn clamp_view(centre: f32, lo: f32, hi: f32, half: f32) -> f32 {
    if hi - lo <= 2.0 * half {
        (lo + hi) * 0.5
    } else {
        centre.clamp(lo + half, hi - half)
    }
}

#[cfg(test)]
mod tests {
    use super::clamp_view;

    #[test]
    fn the_view_stays_inside_the_bounds() {
        assert_eq!(clamp_view(0.0, -50.0, 50.0, 10.0), 0.0);
        assert_eq!(clamp_view(48.0, -50.0, 50.0, 10.0), 40.0);
        assert_eq!(clamp_view(-90.0, -50.0, 50.0, 10.0), -40.0);
        assert_eq!(
            clamp_view(5.0, -5.0, 5.0, 10.0),
            0.0,
            "a view wider than the map is centred"
        );
    }
}
