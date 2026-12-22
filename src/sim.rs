//! The 2D simulation: one Rapier world per session, a body per object that
//! plays, stepped by one system and written back to `Transform`.
//!
//! SceneDB stays the source of truth for the level; the session resource is
//! rebuilt on every play and dropped at its end. It runs on the frame thread:
//! a 2D level's bodies are few and cheap next to the 3D simulation's.

use std::collections::HashMap;

use engine_backend::scene::class_spec::{ActorCx, SessionScope, WorldActor};
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::instances::resolve_instance;
use pulsar_world_registry::pulsar_scene_model::Transform;
use pulsar_world_registry::{System, SystemContext, systems::COMPONENTS};
use rapier2d::prelude::*;

use crate::character;
use crate::components::*;

/// The gravity of a level that sets none, metres per second squared.
pub(crate) const GRAVITY: [f32; 2] = [0.0, -9.81];
/// The keys of the level's `world_settings` holding its gravity, x then y
/// (World Settings, "Physics 2D"). The 3D physics plugin's `gravity` is its
/// own, so a level that set it keeps the 2D world it had.
pub(crate) const GRAVITY_KEYS: [&str; 2] = ["gravity2d_x", "gravity2d_y"];
/// A frame longer than this is simulated as this long (a hitch must not
/// throw bodies through colliders).
const MAX_STEP: f32 = 1.0 / 20.0;

pub(crate) const STEP: System = System::new("pulsar.physics2d.step", run).after(&[COMPONENTS]);

/// One session's Rapier world.
pub(crate) struct Session {
    pub(crate) pipeline: PhysicsPipeline,
    params: IntegrationParameters,
    islands: IslandManager,
    broad_phase: DefaultBroadPhase,
    pub(crate) narrow_phase: NarrowPhase,
    pub(crate) bodies: RigidBodySet,
    pub(crate) colliders: ColliderSet,
    impulse_joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    ccd: CCDSolver,
    /// The body of each simulated object.
    pub(crate) owners: HashMap<Entity, RigidBodyHandle>,
}

impl Default for Session {
    fn default() -> Self {
        Self {
            pipeline: PhysicsPipeline::new(),
            params: IntegrationParameters::default(),
            islands: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd: CCDSolver::new(),
            owners: HashMap::new(),
        }
    }
}

impl Session {
    fn step(&mut self, gravity: [f32; 2], seconds: f32) {
        self.params.dt = seconds;
        self.pipeline.step(
            Vector::new(gravity[0], gravity[1]),
            &self.params,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.ccd,
            &(),
            &(),
        );
    }

    fn remove(&mut self, owner: Entity) {
        if let Some(handle) = self.owners.remove(&owner) {
            self.bodies.remove(
                handle,
                &mut self.islands,
                &mut self.colliders,
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                true,
            );
        }
    }
}

/// The level's gravity as its settings hold it; each axis that is absent or
/// not a number is the default's.
fn gravity_of(scope: &SessionScope) -> [f32; 2] {
    std::array::from_fn(|axis| {
        scope
            .setting(GRAVITY_KEYS[axis])
            .and_then(serde_json::Value::as_f64)
            .map(|v| v as f32)
            .filter(|v| v.is_finite())
            .unwrap_or(GRAVITY[axis])
    })
}

/// Add `owner` to the simulation from its sibling components. Idempotent: the
/// body's and the collider's `begin_play` both call it.
fn add(world: &World, scope: &mut SessionScope, owner: Entity) {
    let body_component = resolve_instance(world, owner, RIGID_BODY_2D_CLASS_NAME, 0)
        .and_then(|e| world.get::<RigidBody2DComponent>(e).cloned())
        .filter(|b| b.enabled);
    let collider_component = resolve_instance(world, owner, COLLIDER_2D_CLASS_NAME, 0)
        .and_then(|e| world.get::<Collider2DComponent>(e).cloned())
        .filter(|c| c.enabled);
    if body_component.is_none() && collider_component.is_none() {
        return;
    }
    let Some(transform) = world.get::<Transform>(owner).map(|t| t.load()) else {
        return;
    };
    let session = scope.get_or_insert_with(Session::default);
    if session.owners.contains_key(&owner) {
        return;
    }
    let translation = Vector::new(transform.position[0] as f32, transform.position[1] as f32);
    let angle = transform.rotation[2].to_radians();
    let builder = match &body_component {
        Some(b) if b.body_type == BodyType2D::Dynamic => RigidBodyBuilder::dynamic()
            .gravity_scale(b.gravity_scale)
            .linear_damping(b.linear_damping)
            .angular_damping(b.angular_damping)
            .lock_rotations_if(b.fixed_rotation),
        Some(b) if b.body_type == BodyType2D::Kinematic => {
            RigidBodyBuilder::kinematic_position_based()
        }
        _ => RigidBodyBuilder::fixed(),
    };
    let handle = session
        .bodies
        .insert(builder.translation(translation).rotation(angle).build());
    if let Some(c) = &collider_component {
        let shape = match c.shape {
            Shape2D::Box => {
                ColliderBuilder::cuboid(c.half_extents[0].max(1e-3), c.half_extents[1].max(1e-3))
            }
            Shape2D::Circle => ColliderBuilder::ball(c.radius.max(1e-3)),
        };
        let collider = shape
            .friction(c.friction)
            .restitution(c.restitution)
            .density(c.density)
            .sensor(c.sensor)
            .build();
        session
            .colliders
            .insert_with_parent(collider, handle, &mut session.bodies);
    }
    session.owners.insert(owner, handle);
}

/// `lock_rotations` only when `locked`.
trait LockIf {
    fn lock_rotations_if(self, locked: bool) -> Self;
}
impl LockIf for RigidBodyBuilder {
    fn lock_rotations_if(self, locked: bool) -> Self {
        if locked { self.lock_rotations() } else { self }
    }
}

macro_rules! lifecycle {
    ($($component:ty),*) => {$(
        impl WorldActor for $component {
            fn begin_play(world: &mut World, cx: &mut ActorCx<'_>, _instance: Entity) {
                let owner = cx.entity;
                add(world, cx.session(), owner);
            }
            fn end_play(_world: &mut World, cx: &mut ActorCx<'_>) {
                let owner = cx.entity;
                let scope = cx.session();
                let empty = scope.resource_mut::<Session>().map(|s| {
                    s.remove(owner);
                    s.owners.is_empty()
                });
                if empty == Some(true) {
                    scope.remove_resource::<Session>();
                }
            }
        }
    )*};
}
lifecycle!(RigidBody2DComponent, Collider2DComponent);

/// Aim each kinematic body at where its object's transform now is; the step
/// gives it the velocity that gets it there, which is what pushes others.
fn follow_transforms(world: &World, session: &mut Session) {
    for (&owner, &handle) in &session.owners {
        let Some(body) = session.bodies.get_mut(handle) else {
            continue;
        };
        if !body.is_kinematic() {
            continue;
        }
        let Some(t) = world.get::<Transform>(owner).map(|t| t.load()) else {
            continue;
        };
        body.set_next_kinematic_position(Pose::new(
            Vector::new(t.position[0] as f32, t.position[1] as f32),
            t.rotation[2].to_radians(),
        ));
    }
}

/// One frame: step the world and write each dynamic body back to its object.
fn run(ctx: &mut SystemContext<'_>) {
    profiling::profile_scope!("Physics2D::Tick");
    let seconds = ctx.delta_seconds.min(MAX_STEP);
    let world: &mut World = &mut *ctx.world;
    let scope = ctx.runtime.scope_mut();
    let gravity = gravity_of(scope);
    let Some(session) = scope.resource_mut::<Session>() else {
        return;
    };
    if seconds <= 0.0 {
        return;
    }
    let drivers = character::collect(world);
    character::drive(session, &drivers);
    follow_transforms(world, session);
    session.step(gravity, seconds);
    character::settle(world, session, &drivers);
    for (&owner, &handle) in &session.owners {
        let Some(body) = session.bodies.get(handle) else {
            continue;
        };
        if !body.is_dynamic() {
            continue;
        }
        if let Some(mut t) = world.get_mut::<Transform>(owner) {
            let p = body.translation();
            let t = t.get_mut();
            t.position[0] = f64::from(p.x);
            t.position[1] = f64::from(p.y);
            t.rotation[2] = body.rotation().angle().to_degrees();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pulsar_events::EventHub;
    use pulsar_scenedb::Component;
    use pulsar_world_registry::pulsar_scene_model::TransformValue;
    use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};
    use pulsar_world_registry::{ComponentRuntimeState, tick_live_components};

    fn attach<T: Component>(world: &mut World, owner: Entity, class: &str, value: T) {
        let instance = attachments::spawn_instance(world, owner, NewInstance::new(class)).unwrap();
        world.insert(instance, value);
    }

    fn object(world: &mut World, x: f64, y: f64) -> Entity {
        let e = world.spawn();
        world.insert(
            e,
            Transform::new(TransformValue {
                position: [x, y, 0.0],
                ..TransformValue::default()
            }),
        );
        e
    }

    #[test]
    fn a_box_falls_onto_a_static_collider_in_the_plane() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ground = object(&mut world, 0.0, 0.0);
        attach(
            &mut world,
            ground,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent {
                half_extents: [20.0, 0.5],
                ..Default::default()
            },
        );
        let crate_ = object(&mut world, 0.0, 5.0);
        attach(
            &mut world,
            crate_,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent::default(),
        );
        attach(
            &mut world,
            crate_,
            RIGID_BODY_2D_CLASS_NAME,
            RigidBody2DComponent::default(),
        );
        for _ in 0..240 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        let t = world.get::<Transform>(crate_).unwrap().load().position;
        assert!(t[1] < 5.0, "it fell: {t:?}");
        assert!(
            (t[1] - 1.0).abs() < 0.1,
            "it rests on the ground (top at 0.5, half 0.5): {t:?}"
        );
        assert_eq!(t[2], 0.0, "Z is untouched");
        assert_eq!(
            world.get::<Transform>(ground).unwrap().load().position,
            [0.0; 3]
        );
    }

    /// One dynamic body in a level with `settings`: where it is after a second.
    fn fall(settings: serde_json::Value) -> [f64; 3] {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        state.set_settings(settings);
        let ball = object(&mut world, 0.0, 0.0);
        attach(
            &mut world,
            ball,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent::default(),
        );
        attach(
            &mut world,
            ball,
            RIGID_BODY_2D_CLASS_NAME,
            RigidBody2DComponent::default(),
        );
        for _ in 0..60 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        world.get::<Transform>(ball).unwrap().load().position
    }

    #[test]
    fn a_kinematic_body_follows_its_transform_and_carries_what_stands_on_it() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let platform = object(&mut world, 0.0, 0.0);
        attach(
            &mut world,
            platform,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent {
                half_extents: [3.0, 0.5],
                ..Default::default()
            },
        );
        attach(
            &mut world,
            platform,
            RIGID_BODY_2D_CLASS_NAME,
            RigidBody2DComponent {
                body_type: BodyType2D::Kinematic,
                ..Default::default()
            },
        );
        let crate_ = object(&mut world, 0.0, 1.0);
        attach(
            &mut world,
            crate_,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent::default(),
        );
        attach(
            &mut world,
            crate_,
            RIGID_BODY_2D_CLASS_NAME,
            RigidBody2DComponent::default(),
        );
        // Gravity does not move it.
        for _ in 0..30 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        assert_eq!(
            world.get::<Transform>(platform).unwrap().load().position,
            [0.0; 3]
        );
        // Raised one unit a second.
        for frame in 1..=120 {
            world
                .get_mut::<Transform>(platform)
                .unwrap()
                .get_mut()
                .position[1] = f64::from(frame) / 60.0;
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        let at = |world: &World, e| world.get::<Transform>(e).unwrap().load().position;
        assert_eq!(at(&world, platform)[1], 2.0, "the script's value is kept");
        let top = at(&world, crate_)[1];
        assert!((top - 3.0).abs() < 0.15, "the crate rides it: {top}");
    }

    #[test]
    fn the_levels_gravity_moves_its_bodies() {
        let default = fall(serde_json::Value::Null);
        assert!(
            default[1] < -4.0 && default[0] == 0.0,
            "default gravity: {default:?}"
        );
        // The 3D plugin's `gravity` is not the 2D world's.
        let other = fall(serde_json::json!({ "gravity": [0.0, 0.0, 0.0] }));
        assert_eq!(other, default);
        let none = fall(serde_json::json!({ "gravity2d_y": 0.0 }));
        assert_eq!(none, [0.0; 3], "no gravity");
        let sideways = fall(serde_json::json!({ "gravity2d_x": 9.81, "gravity2d_y": 0.0 }));
        assert!(sideways[0] > 4.0 && sideways[1] == 0.0, "{sideways:?}");
        let up = fall(serde_json::json!({ "gravity2d_y": 1.62 }));
        assert!(
            up[1] > 0.5 && up[1] < -default[1],
            "weak and upwards: {up:?}"
        );
    }
}
