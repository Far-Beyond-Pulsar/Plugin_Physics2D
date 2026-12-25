//! The platformer character: its input becomes a body's velocity, its ground
//! contact is read back, and its camera is kept on it and inside the level.
//!
//! On a platform the walk is measured from the platform, and the character
//! keeps the platform's speed when it leaves it. A platform is what the level
//! moves: a kinematic body, or a body a joint holds. A loose body (a crate) is
//! ground like any other.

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

/// Before the step (kinematic bodies already aimed): the walk and the jump.
/// `seconds` is the length of the step to come.
pub(crate) fn drive(session: &mut Session, drivers: &[Driver], seconds: f32) {
    for d in drivers {
        let Some(&handle) = session.owners.get(&d.owner) else {
            continue;
        };
        if let Some(platform) = ground(session, handle, seconds) {
            session.carried.insert(d.owner, platform);
        }
        // In the air, what it last stood on still carries it.
        let carried = session
            .carried
            .get(&d.owner)
            .copied()
            .unwrap_or_else(|| Vector::new(0.0, 0.0));
        let Some(body) = session.bodies.get_mut(handle) else {
            continue;
        };
        let mut velocity = body.linvel();
        velocity.x = carried.x + d.state.move_input.clamp(-1.0, 1.0) * d.state.walk_speed;
        if d.state.jump && d.state.grounded {
            velocity.y = carried.y + d.state.jump_speed;
        }
        body.set_linvel(velocity, true);
    }
}

/// Where the body stands on something: its own collider and the one beneath.
fn supports(
    session: &Session,
    handle: RigidBodyHandle,
) -> impl Iterator<Item = (ColliderHandle, ColliderHandle)> + '_ {
    let own = session.bodies.get(handle).map(|body| body.colliders());
    own.unwrap_or_default().iter().flat_map(move |&collider| {
        session
            .narrow_phase
            .contact_pairs_with(collider)
            .filter(move |pair| {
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
            .map(move |pair| {
                let under = if pair.collider1 == collider {
                    pair.collider2
                } else {
                    pair.collider1
                };
                (collider, under)
            })
    })
}

/// What the body stands on: `None` in the air, else the velocity of the
/// platform under it (zero on anything that is not one).
fn ground(session: &Session, handle: RigidBodyHandle, seconds: f32) -> Option<Vector> {
    let mut standing = None;
    for (own, under) in supports(session, handle) {
        let Some(own) = session.colliders.get(own) else {
            continue;
        };
        let aabb = own.compute_aabb();
        let feet = Vector::new((aabb.mins.x + aabb.maxs.x) * 0.5, aabb.mins.y);
        match platform_velocity(session, under, feet, seconds) {
            Some(velocity) => return Some(velocity),
            None => standing = Some(Vector::new(0.0, 0.0)),
        }
    }
    standing
}

/// The velocity at the point `at` of the platform that `under` belongs to;
/// `None` if it is not one.
fn platform_velocity(
    session: &Session,
    under: ColliderHandle,
    at: Vector,
    seconds: f32,
) -> Option<Vector> {
    let handle = session.colliders.get(under)?.parent()?;
    let body = session.bodies.get(handle)?;
    if body.is_kinematic() {
        // Where the point goes in the step to come.
        let local = body.position().inverse_transform_point(at);
        return Some((body.next_position().transform_point(local) - at) / seconds);
    }
    let held = body.is_dynamic()
        && session
            .impulse_joints
            .iter()
            .any(|(_, joint)| joint.body1() == handle || joint.body2() == handle);
    held.then(|| body.velocity_at_point(at))
}

/// After the step: what the body stands on, the spent jump, and the camera.
pub(crate) fn settle(world: &mut World, session: &Session, drivers: &[Driver]) {
    for d in drivers {
        let Some(&handle) = session.owners.get(&d.owner) else {
            continue;
        };
        let on_ground = supports(session, handle).next().is_some();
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
    use super::*;
    use crate::sim::tests::{attach, object};
    use pulsar_events::EventHub;
    use pulsar_world_registry::{ComponentRuntimeState, tick_live_components};

    /// A character standing on a wide platform at the origin.
    struct Level {
        world: World,
        state: ComponentRuntimeState,
        hub: EventHub,
        platform: Entity,
        hero: Entity,
    }

    impl Level {
        fn new(platform_body: BodyType2D, joint: Option<Joint2DComponent>) -> Self {
            let mut world = World::new();
            let platform = object(&mut world, 0.0, 0.0);
            attach(
                &mut world,
                platform,
                COLLIDER_2D_CLASS_NAME,
                Collider2DComponent {
                    half_extents: [30.0, 0.5],
                    ..Default::default()
                },
            );
            attach(
                &mut world,
                platform,
                RIGID_BODY_2D_CLASS_NAME,
                RigidBody2DComponent {
                    body_type: platform_body,
                    ..Default::default()
                },
            );
            if let Some(joint) = joint {
                attach(&mut world, platform, JOINT_2D_CLASS_NAME, joint);
            }
            let hero = object(&mut world, 0.0, 1.0);
            attach(
                &mut world,
                hero,
                COLLIDER_2D_CLASS_NAME,
                Collider2DComponent {
                    friction: 0.0,
                    ..Default::default()
                },
            );
            attach(
                &mut world,
                hero,
                RIGID_BODY_2D_CLASS_NAME,
                RigidBody2DComponent {
                    fixed_rotation: true,
                    ..Default::default()
                },
            );
            attach(
                &mut world,
                hero,
                CHARACTER_2D_CLASS_NAME,
                Character2DComponent {
                    walk_speed: 2.0,
                    jump_speed: 8.0,
                    ..Default::default()
                },
            );
            Self {
                world,
                state: ComponentRuntimeState::default(),
                hub: EventHub::new(),
                platform,
                hero,
            }
        }

        /// Run `frames`, moving the platform's transform by `velocity`.
        fn run(&mut self, frames: usize, velocity: [f64; 2]) {
            for _ in 0..frames {
                if velocity != [0.0; 2] {
                    let mut t = self.world.get_mut::<Transform>(self.platform).unwrap();
                    let position = &mut t.get_mut().position;
                    position[0] += velocity[0] / 60.0;
                    position[1] += velocity[1] / 60.0;
                }
                tick_live_components(&mut self.world, &self.hub, 1.0 / 60.0, 1, &mut self.state);
            }
        }

        fn at(&self, e: Entity) -> [f64; 3] {
            self.world.get::<Transform>(e).unwrap().load().position
        }

        fn character(&mut self) -> Entity {
            attachments::instances(&self.world, self.hero)
                .into_iter()
                .find(|i| self.world.get::<Character2DComponent>(*i).is_some())
                .unwrap()
        }

        fn set(&mut self, change: impl FnOnce(&mut Character2DComponent)) {
            let instance = self.character();
            change(
                &mut self
                    .world
                    .get_mut::<Character2DComponent>(instance)
                    .unwrap(),
            );
        }

        /// How far the hero goes in `frames`.
        fn travel(&mut self, frames: usize, velocity: [f64; 2]) -> f64 {
            let from = self.at(self.hero)[0];
            self.run(frames, velocity);
            self.at(self.hero)[0] - from
        }
    }

    #[test]
    fn a_character_rides_a_platform_and_walks_at_its_speed_on_it() {
        let mut level = Level::new(BodyType2D::Kinematic, None);
        level.run(30, [0.0; 2]);
        let still = level.travel(60, [3.0, 0.0]);
        assert!((still - 3.0).abs() < 0.1, "it rides: {still}");
        level.set(|c| c.move_input = 1.0);
        let forward = level.travel(60, [3.0, 0.0]);
        assert!((forward - 5.0).abs() < 0.1, "walking adds to it: {forward}");
        level.set(|c| c.move_input = -1.0);
        let back = level.travel(60, [3.0, 0.0]);
        assert!((back - 1.0).abs() < 0.1, "and takes from it: {back}");
        // On a platform that stands still it walks as on the ground.
        level.run(2, [0.0; 2]);
        let ground = level.travel(30, [0.0; 2]);
        assert!((ground + 1.0).abs() < 0.1, "{ground}");
    }

    #[test]
    fn a_character_walks_over_the_ground_and_stops_at_a_wall() {
        let mut level = Level::new(BodyType2D::Kinematic, None);
        // A collider with no body is static. Its near face is at x = 2.5, so
        // the character (half a unit wide) stops at x = 2.
        let wall = object(&mut level.world, 3.0, 1.5);
        attach(
            &mut level.world,
            wall,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent {
                half_extents: [0.5, 1.0],
                ..Default::default()
            },
        );
        level.run(30, [0.0; 2]);
        level.set(|c| c.move_input = 1.0);
        let walked = level.travel(30, [0.0; 2]);
        assert!((walked - 1.0).abs() < 0.1, "it walks: {walked}");
        level.run(150, [0.0; 2]);
        let at = level.at(level.hero);
        assert!((at[0] - 2.0).abs() < 0.1, "the wall holds it: {at:?}");
        assert!((at[1] - 1.0).abs() < 0.1, "still on the ground: {at:?}");
    }

    #[test]
    fn a_jump_keeps_the_platforms_speed_until_it_lands() {
        let mut level = Level::new(BodyType2D::Kinematic, None);
        level.run(30, [0.0; 2]);
        level.run(10, [3.0, 0.0]);
        level.set(|c| c.jump = true);
        level.run(10, [3.0, 0.0]);
        assert!(level.at(level.hero)[1] > 1.5, "{:?}", level.at(level.hero));
        // The platform stops; the character, in the air, does not.
        let flight = level.travel(30, [0.0; 2]);
        assert!((flight - 1.5).abs() < 0.1, "{flight}");
        level.run(120, [0.0; 2]);
        assert!((level.at(level.hero)[1] - 1.0).abs() < 0.1, "landed");
        let after = level.travel(30, [0.0; 2]);
        assert!(after.abs() < 0.05, "it stands: {after}");
    }

    #[test]
    fn a_character_rides_a_platform_a_motor_drives() {
        let lift = Joint2DComponent {
            kind: Joint2DKind::Slider,
            motor_enabled: true,
            // Along the axis.
            motor_speed: -2.0,
            motor_max_force: 100_000.0,
            ..Default::default()
        };
        let mut level = Level::new(BodyType2D::Dynamic, Some(lift));
        level.run(30, [0.0; 2]);
        let from = level.at(level.platform)[0];
        let ridden = level.travel(60, [0.0; 2]);
        let driven = level.at(level.platform)[0] - from;
        assert!((driven - 2.0).abs() < 0.1, "{driven}");
        assert!((ridden - driven).abs() < 0.1, "{ridden} on {driven}");
    }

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
