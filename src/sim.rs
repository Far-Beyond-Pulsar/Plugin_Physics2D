//! The 2D simulation: one Rapier world per session, a body per object that
//! plays, stepped by one system and written back to `Transform`.
//!
//! SceneDB stays the source of truth for the level; the session resource is
//! rebuilt on every play and dropped at its end. It runs on the frame thread:
//! a 2D level's bodies are few and cheap next to the 3D simulation's.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError, Weak};

use engine_backend::scene::class_spec::{ActorCx, SessionScope, WorldActor};
use pulsar_events::EventHub;
use pulsar_events::contacts::{ContactChange, Impact};
use pulsar_scenedb::{Entity, World};
use pulsar_world_registry::instances::resolve_instance;
use pulsar_world_registry::pulsar_scene_model::Transform;
use pulsar_world_registry::{System, SystemContext, systems::COMPONENTS};
use rapier2d::prelude::*;

use crate::character;
use crate::components::*;
use crate::events::{self, Collector, EventIds, Touch};
use crate::joints::{Broken, Joint, Names};
use crate::layers::Layers;
use crate::shapes;

/// The gravity of a level that sets none, metres per second squared.
pub(crate) const GRAVITY: [f32; 2] = [0.0, -9.81];
/// The keys of the level's `world_settings` holding its gravity, x then y
/// (World Settings, "Physics 2D"). The 3D physics plugin's `gravity` is its
/// own, so a level that set it keeps the 2D world it had.
pub(crate) const GRAVITY_KEYS: [&str; 2] = ["gravity2d_x", "gravity2d_y"];
/// A frame longer than this is simulated as this long (a hitch must not
/// throw bodies through colliders).
const MAX_STEP: f32 = 1.0 / 20.0;
/// Who the contacts this simulation reports come from.
const PRODUCER: &str = pulsar_plugins::origin!();

pub(crate) const STEP: System = System::new("pulsar.physics2d.step", run).after(&[COMPONENTS]);

/// A session's simulation, as the session's scope holds it: it lives as long
/// as the scope keeps it.
pub(crate) struct Running(Arc<Mutex<Session>>);

impl Default for Running {
    fn default() -> Self {
        Self(Arc::new(Mutex::new(Session::default())))
    }
}

impl Running {
    pub(crate) fn lock(&self) -> MutexGuard<'_, Session> {
        self.0.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// The session's handle.
    pub(crate) fn share(&self) -> Arc<Mutex<Session>> {
        Arc::clone(&self.0)
    }
}

/// The running simulation, on an entity of its own, where scripts
/// find it ([`with_session`]). Weak: the session ends with its scope.
pub(crate) struct Here(Weak<Mutex<Session>>);

/// Keep [`Here`] in the world. On its own entity, not on a simulated object:
/// a script that destroys that object must not lose the others the simulation
/// until the next step. Nothing to do on most frames.
pub(crate) fn show(world: &mut World, running: &Arc<Mutex<Session>>) {
    let found = world
        .query::<&Here>()
        .next()
        .map(|(entity, here)| (entity, here.0.ptr_eq(&Arc::downgrade(running))));
    let entity = match found {
        Some((_, true)) => return,
        // The last play's.
        Some((entity, false)) => entity,
        None => world.spawn(),
    };
    world.insert(entity, Here(Arc::downgrade(running)));
}

/// Run `ask` on `world`'s simulation; `None` while nothing is simulated.
pub(crate) fn with_session<T>(world: &World, ask: impl FnOnce(&mut Session) -> T) -> Option<T> {
    let running = world.query::<&Here>().next()?.1.0.upgrade()?;
    let mut session = running.lock().unwrap_or_else(PoisonError::into_inner);
    Some(ask(&mut session))
}

/// One session's Rapier world.
pub(crate) struct Session {
    pub(crate) pipeline: PhysicsPipeline,
    pub(crate) params: IntegrationParameters,
    pub(crate) islands: IslandManager,
    pub(crate) broad_phase: DefaultBroadPhase,
    pub(crate) narrow_phase: NarrowPhase,
    pub(crate) bodies: RigidBodySet,
    pub(crate) colliders: ColliderSet,
    pub(crate) impulse_joints: ImpulseJointSet,
    pub(crate) multibody_joints: MultibodyJointSet,
    ccd: CCDSolver,
    /// The body of each simulated object.
    pub(crate) owners: HashMap<Entity, RigidBodyHandle>,
    /// The velocity of the platform each character last stood on.
    pub(crate) carried: HashMap<Entity, Vector>,
    /// The joints playing components ask for, by component instance.
    pub(crate) joints: HashMap<Entity, Joint>,
    /// The colliders made of their object's solid cells, by object.
    cells: HashMap<Entity, CellsCollider>,
    /// Joints that broke and have not been told of yet.
    pub(crate) broken: Vec<Broken>,
    /// Bodies came or went since the joints were last connected.
    bodies_changed: bool,
    /// The object names joints look up.
    pub(crate) names: Names,
    /// Whose each collider is, for events.
    tags: HashMap<ColliderHandle, Tag>,
    /// Colliders removed since the last step, whose tags the step's "stopped
    /// touching" events still need.
    gone: Vec<ColliderHandle>,
    /// Solid pairs that started touching in the last step, reported with the
    /// next step's impulse added (contact is found a little early).
    new_hits: Vec<(ColliderHandle, ColliderHandle, Impact, f32)>,
    collector: Collector,
    /// The project's collision layers, read when the session starts.
    pub(crate) layers: Layers,
    /// Bodies a script pushed with a force for the step to come.
    pub(crate) forced: Vec<RigidBodyHandle>,
    /// The hub the events are registered on, and their ids there.
    events: Option<(EventHub, EventIds)>,
}

/// A collider that follows its object's solid cells.
struct CellsCollider {
    collider: ColliderHandle,
    /// The content's revision the shape was built from.
    revision: Option<u64>,
}

/// Whose a collider is.
#[derive(Clone, Copy)]
struct Tag {
    owner: Entity,
    component: Entity,
    sensor: bool,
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
            carried: HashMap::new(),
            joints: HashMap::new(),
            cells: HashMap::new(),
            broken: Vec::new(),
            bodies_changed: false,
            names: Names::default(),
            tags: HashMap::new(),
            gone: Vec::new(),
            new_hits: Vec::new(),
            collector: Collector::default(),
            layers: Layers::from_config(engine_state::settings::global_config()),
            events: None,
            forced: Vec::new(),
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
            &self.collector,
        );
        // A script's force lasts the one step.
        for handle in self.forced.drain(..) {
            if let Some(body) = self.bodies.get_mut(handle) {
                body.reset_forces(false);
                body.reset_torques(false);
            }
        }
    }

    /// Whose `collider` is.
    pub(crate) fn owner_of_collider(&self, collider: ColliderHandle) -> Option<Entity> {
        self.tags.get(&collider).map(|tag| tag.owner)
    }

    /// Where and how hard `a` and `b` touch after the last step.
    fn impact(&self, a: ColliderHandle, b: ColliderHandle) -> Impact {
        let mut impact = Impact::default();
        let Some(pair) = self.narrow_phase.contact_pair(a, b) else {
            return impact;
        };
        let Some(first) = self.colliders.get(pair.collider1) else {
            return impact;
        };
        let pose = *first.position();
        let (mut point, mut normal, mut count) = (Vector::ZERO, Vector::ZERO, 0u32);
        for manifold in pair.solver_manifolds() {
            if manifold.data.solver_contacts.is_empty() {
                continue;
            }
            normal += manifold.data.normal;
            for contact in &manifold.points {
                let local = manifold
                    .subshape_pos1()
                    .map_or(contact.local_p1, |shape| *shape * contact.local_p1);
                point += pose * local;
                count += 1;
            }
        }
        if count > 0 {
            let point = point / count as f32;
            impact.point = [f64::from(point.x), f64::from(point.y), 0.0];
        }
        // The manifold's normal points from the first collider to the second.
        let into_a = if pair.collider1 == a {
            -normal.normalize_or_zero()
        } else {
            normal.normalize_or_zero()
        };
        impact.normal = [f64::from(into_a.x), f64::from(into_a.y), 0.0];
        impact.impulse = f64::from(pair.total_impulse_magnitude());
        impact
    }

    /// How much of the speed `a` and `b` meet at they leave each other with.
    fn bounce(&self, a: ColliderHandle, b: ColliderHandle) -> f32 {
        let pair = self.narrow_phase.contact_pair(a, b);
        let manifolds = pair.into_iter().flat_map(|pair| pair.solver_manifolds());
        manifolds.map(|m| m.data.restitution).fold(0.0, f32::max)
    }

    /// How much faster a newton-second along `impact`'s normal makes
    /// `collider`'s body there, metres per second: an impulse times this of
    /// both bodies is how much it changed the speed they meet at.
    fn gives(&self, collider: ColliderHandle, impact: &Impact) -> f64 {
        let body = self
            .colliders
            .get(collider)
            .and_then(|collider| self.bodies.get(collider.parent()?))
            .filter(|body| body.is_dynamic());
        let Some(body) = body else { return 0.0 };
        let mass = body.mass_properties();
        let [point, normal] =
            [impact.point, impact.normal].map(|[x, y, _]| Vector::new(x as f32, y as f32));
        let turn = (point - body.center_of_mass()).perp_dot(normal);
        let along = normal.dot(mass.effective_inv_mass * normal);
        f64::from(along + turn * turn * mass.effective_world_inv_inertia)
    }

    /// The hits that started a step ago, with this step's impulse.
    fn settled_hits(&mut self) -> Vec<ContactChange> {
        let mut changes = Vec::new();
        for (a, b, mut impact, bounce) in std::mem::take(&mut self.new_hits) {
            if let Some(pair) = self.narrow_phase.contact_pair(a, b) {
                if pair.has_any_active_contact() {
                    impact.impulse += f64::from(pair.total_impulse_magnitude());
                }
            }
            let gives = self.gives(a, &impact) + self.gives(b, &impact);
            impact.speed = impact.impulse * gives / f64::from(1.0 + bounce);
            if let (Some(x), Some(y)) = (self.tags.get(&a), self.tags.get(&b)) {
                if x.owner != y.owner {
                    changes.push(ContactChange::Hit {
                        a: x.owner.bits(),
                        b: y.owner.bits(),
                        impact,
                    });
                }
            }
        }
        changes
    }

    /// Publish what started and stopped touching, and what broke, in the last
    /// step.
    fn report(&mut self, hub: &EventHub) {
        if self.events.as_ref().is_none_or(|(on, _)| !on.ptr_eq(hub)) {
            self.events = Some((hub.clone(), events::register_all(hub)));
        }
        let happened = self
            .collector
            .0
            .lock()
            .map(|mut events| std::mem::take(&mut *events))
            .unwrap_or_default();
        // Before this step's own events: an end must follow its start.
        let mut contacts = self.settled_hits();
        let mut started_solid = Vec::new();
        if let Some((_, ids)) = &self.events {
            for event in happened {
                let (Some(&a), Some(&b)) = (
                    self.tags.get(&event.collider1()),
                    self.tags.get(&event.collider2()),
                ) else {
                    continue;
                };
                let touch = Touch::of(a.sensor || b.sensor, event.started());
                events::publish(hub, ids, touch, a.owner, a.component, b.owner);
                events::publish(hub, ids, touch, b.owner, b.component, a.owner);
                if a.owner == b.owner {
                    continue;
                }
                let (owner_a, owner_b) = (a.owner.bits(), b.owner.bits());
                match touch {
                    Touch::TriggerEnter => contacts.push(ContactChange::OverlapBegan {
                        a: owner_a,
                        b: owner_b,
                    }),
                    Touch::TriggerExit => contacts.push(ContactChange::OverlapEnded {
                        a: owner_a,
                        b: owner_b,
                        removed: event.removed(),
                    }),
                    Touch::CollisionEnter => {
                        started_solid.push((event.collider1(), event.collider2()));
                    }
                    Touch::CollisionExit => contacts.push(ContactChange::TouchEnded {
                        a: owner_a,
                        b: owner_b,
                    }),
                }
            }
        }
        for (a, b) in started_solid {
            let impact = self.impact(a, b);
            self.new_hits.push((a, b, impact, self.bounce(a, b)));
        }
        hub.report_contacts(PRODUCER, &contacts);
        if let Some((_, ids)) = &self.events {
            for joint in self.broken.drain(..) {
                events::publish_broken(hub, ids, joint.owner, joint.component, joint.other);
            }
        }
        for collider in self.gone.drain(..) {
            self.tags.remove(&collider);
        }
    }

    /// Nothing is simulated or asked for.
    pub(crate) fn is_empty(&self) -> bool {
        self.owners.is_empty() && self.joints.is_empty()
    }

    fn remove(&mut self, owner: Entity) {
        self.carried.remove(&owner);
        self.cells.remove(&owner);
        if let Some(handle) = self.owners.remove(&owner) {
            self.bodies_changed = true;
            if let Some(body) = self.bodies.get(handle) {
                self.gone.extend_from_slice(body.colliders());
            }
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

impl Drop for Session {
    fn drop(&mut self) {
        // What was overlapping no longer is, to whoever outlives the session.
        if let Some((hub, _)) = &self.events {
            hub.end_contacts(PRODUCER);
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
fn add(world: &mut World, scope: &mut SessionScope, owner: Entity) {
    let body_component = resolve_instance(world, owner, RIGID_BODY_2D_CLASS_NAME, 0)
        .and_then(|e| world.get::<RigidBody2DComponent>(e).cloned())
        .filter(|b| b.enabled);
    let collider_component = resolve_instance(world, owner, COLLIDER_2D_CLASS_NAME, 0)
        .and_then(|e| Some((e, world.get::<Collider2DComponent>(e).cloned()?)))
        .filter(|(_, c)| c.enabled);
    if body_component.is_none() && collider_component.is_none() {
        return;
    }
    let Some(transform) = world.get::<Transform>(owner).map(|t| t.load()) else {
        return;
    };
    let running = scope.get_or_insert_with(Running::default).share();
    let mut guard = running.lock().unwrap_or_else(PoisonError::into_inner);
    let session = &mut *guard;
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
    let shape = collider_component.as_ref().and_then(|(instance, c)| {
        // Off until its cells are there ([`follow_cells`]).
        if c.shape == Shape2D::Cells {
            let [x, y] = shapes::offset(c);
            let shape = ColliderBuilder::ball(1.0)
                .translation(Vector::new(x, y))
                .enabled(false);
            return Some((*instance, c, shape));
        }
        let shape = shapes::builder(c);
        if shape.is_none() {
            tracing::warn!(
                "physics2d: a {:?} collider needs more points to make a shape",
                c.shape
            );
        }
        Some((*instance, c, shape?))
    });
    if let Some((instance, c, shape)) = shape {
        let collider = shape
            .friction(c.friction)
            .restitution(c.restitution)
            .density(c.density)
            .sensor(c.sensor)
            .collision_groups(session.layers.groups(&c.layer))
            .active_events(ActiveEvents::COLLISION_EVENTS)
            // By default Rapier skips pairs with no dynamic body: a trigger
            // must see a kinematic platform or character. Two static
            // colliders are still not tested.
            .active_collision_types(
                ActiveCollisionTypes::default()
                    | ActiveCollisionTypes::KINEMATIC_FIXED
                    | ActiveCollisionTypes::KINEMATIC_KINEMATIC,
            )
            .build();
        let collider = session
            .colliders
            .insert_with_parent(collider, handle, &mut session.bodies);
        if c.shape == Shape2D::Cells {
            session.cells.insert(
                owner,
                CellsCollider {
                    collider,
                    revision: None,
                },
            );
        }
        session.tags.insert(
            collider,
            Tag {
                owner,
                component: instance,
                sensor: c.sensor,
            },
        );
    }
    session.owners.insert(owner, handle);
    session.bodies_changed = true;
    follow_cells(world, session);
    drop(guard);
    show(world, &running);
}

/// Rebuild each cells collider whose content changed since it was built: a
/// tile set that finished loading, a tile a script painted or removed. A
/// revision is compared per collider, so a frame with no change reads no cell.
fn follow_cells(world: &World, session: &mut Session) {
    for (&owner, held) in &mut session.cells {
        let revision = engine_backend::scene::solid_cells::solid_cells_revision(world, owner);
        if held.revision == revision {
            continue;
        }
        held.revision = revision;
        // What rests on a tile that goes must fall, asleep or not.
        for pair in session.narrow_phase.contact_pairs_with(held.collider) {
            let other = if pair.collider1 == held.collider {
                pair.collider2
            } else {
                pair.collider1
            };
            if let Some(body) = session.colliders.get(other).and_then(|c| c.parent()) {
                session.islands.wake_up(&mut session.bodies, body, true);
            }
        }
        let Some(collider) = session.colliders.get_mut(held.collider) else {
            continue;
        };
        match shapes::cells(world, owner) {
            Some(shape) => {
                collider.set_shape(shape);
                collider.set_enabled(true);
            }
            None => collider.set_enabled(false),
        }
    }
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
                let empty = scope.resource_mut::<Running>().map(|running| {
                    let mut session = running.lock();
                    session.remove(owner);
                    session.is_empty()
                });
                if empty == Some(true) {
                    scope.remove_resource::<Running>();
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
    let Some(running) = scope
        .resource_mut::<Running>()
        .map(|running| running.share())
    else {
        return;
    };
    if seconds <= 0.0 {
        return;
    }
    show(world, &running);
    let mut guard = running.lock().unwrap_or_else(PoisonError::into_inner);
    let session = &mut *guard;
    let renamed = session.names.changed(world);
    if std::mem::take(&mut session.bodies_changed) || renamed {
        session.connect_joints(world);
    }
    session.follow_joint_settings(world);
    let drivers = character::collect(world);
    follow_cells(world, session);
    follow_transforms(world, session);
    character::drive(session, &drivers, seconds);
    session.step(gravity, seconds);
    session.break_joints();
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
    // After the write-back, so a handler sees where things are.
    session.report(ctx.events);
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::script;
    use engine_backend::scene::solid_cells::{SolidCells, SolidCellsRegistration};
    use pulsar_events::gamma::{Channel, DynValue, SubscribeOptions};
    use pulsar_events::{EventHub, FlushPoint};
    use pulsar_scenedb::Component;
    use pulsar_world_registry::pulsar_scene_model::TransformValue;
    use pulsar_world_registry::pulsar_scene_model::attachments::{self, NewInstance};
    use pulsar_world_registry::{ComponentRuntimeState, tick_live_components};

    pub(crate) fn attach<T: Component>(world: &mut World, owner: Entity, class: &str, value: T) {
        let instance = attachments::spawn_instance(world, owner, NewInstance::new(class)).unwrap();
        world.insert(instance, value);
    }

    pub(crate) fn object(world: &mut World, x: f64, y: f64) -> Entity {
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

    /// A content of cells, standing for a plugin's.
    struct TestCells(Vec<[i32; 2]>);

    pulsar_plugins::inventory::submit! {
        SolidCellsRegistration {
            origin: pulsar_plugins::origin!(),
            name: "physics2d.test",
            revision: |world, owner| world.get::<TestCells>(owner).map(|c| c.0.len() as u64),
            cells: |world, owner| {
                world.get::<TestCells>(owner).map(|c| SolidCells {
                    cell: [1.0, 1.0],
                    cells: c.0.clone(),
                })
            },
        }
    }

    #[test]
    fn a_box_rests_on_solid_cells_and_falls_when_they_go() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ground = object(&mut world, 0.0, 0.0);
        // Cells from -5 to 5 along X, their top at 0.
        world.insert(ground, TestCells((-5..5).map(|x| [x, -1]).collect()));
        attach(
            &mut world,
            ground,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent {
                shape: Shape2D::Cells,
                ..Default::default()
            },
        );
        let crate_ = object(&mut world, 0.0, 3.0);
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
        let height = |world: &World| world.get::<Transform>(crate_).unwrap().load().position[1];
        // Long enough to settle and fall asleep.
        for _ in 0..600 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        let rest = height(&world);
        assert!((rest - 0.5).abs() < 0.1, "it rests on the cells: {rest}");
        world.insert(ground, TestCells(Vec::new()));
        for _ in 0..60 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        assert!(height(&world) < rest - 1.0, "the cells went: it falls");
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

    #[test]
    fn scripts_push_bodies_and_find_colliders() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        state.set_settings(serde_json::json!({ "gravity2d_y": 0.0 }));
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
            RigidBody2DComponent {
                linear_damping: 0.0,
                ..Default::default()
            },
        );
        let body = resolve_instance(&world, ball, RIGID_BODY_2D_CLASS_NAME, 0).unwrap();
        let tick = |world: &mut World, state: &mut ComponentRuntimeState| {
            tick_live_components(world, &hub, 1.0 / 60.0, 1, state);
        };
        tick(&mut world, &mut state);
        script::body(&world, body, |b, _| {
            b.set_linvel(Vector::new(6.0, 0.0), true)
        })
        .unwrap();
        for _ in 0..60 {
            tick(&mut world, &mut state);
        }
        let at = world.get::<Transform>(ball).unwrap().load().position;
        assert!(
            (at[0] - 6.0).abs() < 0.2,
            "a second at six a second: {at:?}"
        );

        let from = glam::Vec3::new(-5.0, 0.0, 0.0);
        let to = glam::Vec3::new(20.0, 0.0, 0.0);
        let (hit, point, normal, _) =
            script::cast_ray(&world, from, to, "", Entity::DANGLING).expect("the ball");
        assert_eq!(hit, ball);
        assert!(
            (f64::from(point.x) - (at[0] - 0.5)).abs() < 0.05,
            "{point:?}"
        );
        assert!(normal.x < -0.9, "{normal:?}");
        assert!(
            script::cast_ray(&world, from, to, "", ball).is_none(),
            "ignored"
        );
        let near = glam::Vec3::new(at[0] as f32, 0.0, 0.0);
        let circle = rapier2d::parry::shape::Ball::new(1.0);
        assert_eq!(
            script::overlapping(&world, near, &circle, "", Entity::DANGLING),
            [ball]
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

    /// Everything `entity` hears of `touch`: the `other` of each event.
    fn listen(
        hub: &EventHub,
        touch: Touch,
        entity: Entity,
    ) -> (std::sync::Arc<std::sync::Mutex<Vec<DynValue>>>, impl Sized) {
        listen_named(hub, &touch.qualified_name(), entity)
    }

    /// Everything `entity` hears of the event `name`: the `other` of each.
    pub(crate) fn listen_named(
        hub: &EventHub,
        name: &str,
        entity: Entity,
    ) -> (
        std::sync::Arc<std::sync::Mutex<Vec<DynValue>>>,
        impl Sized + use<>,
    ) {
        let id = hub
            .descriptor_by_name(name)
            .expect("registered in the physics2d namespace")
            .id;
        let heard = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let log = std::sync::Arc::clone(&heard);
        let subscription = hub.bus().subscribe_dyn(
            id,
            SubscribeOptions::channel(Channel::Entity(entity.bits())),
            move |event| log.lock().unwrap().push(event.fields[2].clone()),
        );
        (heard, subscription)
    }

    #[test]
    fn landing_is_a_collision_and_passing_through_a_sensor_a_trigger() {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let _ = events::register_all(&hub);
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
        let zone = object(&mut world, 0.0, 3.0);
        attach(
            &mut world,
            zone,
            COLLIDER_2D_CLASS_NAME,
            Collider2DComponent {
                half_extents: [2.0, 0.5],
                sensor: true,
                ..Default::default()
            },
        );
        let crate_ = object(&mut world, 0.0, 6.0);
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
        let (entered, _a) = listen(&hub, Touch::TriggerEnter, zone);
        let (left, _b) = listen(&hub, Touch::TriggerExit, zone);
        let (seen, _c) = listen(&hub, Touch::TriggerEnter, crate_);
        let (landed, _d) = listen(&hub, Touch::CollisionEnter, crate_);
        let (lifted, _e) = listen(&hub, Touch::CollisionExit, ground);
        for _ in 0..180 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
            hub.flush(FlushPoint::AfterSystems);
        }
        let other = |e: Entity| vec![DynValue::U64(e.bits())];
        assert_eq!(*entered.lock().unwrap(), other(crate_));
        assert_eq!(*left.lock().unwrap(), other(crate_));
        assert_eq!(*seen.lock().unwrap(), other(zone), "both sides hear it");
        assert_eq!(*landed.lock().unwrap(), other(ground));
        assert!(lifted.lock().unwrap().is_empty());
        // Taking the crate away ends the contact.
        for instance in attachments::instances(&world, crate_) {
            attachments::detach(&mut world, instance);
        }
        for _ in 0..2 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
            hub.flush(FlushPoint::AfterSystems);
        }
        assert_eq!(*lifted.lock().unwrap(), other(crate_));
    }

    #[test]
    fn a_collider_falls_through_the_layer_it_ignores() {
        let config = engine_state::settings::global_config();
        crate::layers::register(config);
        let owner = config
            .owner_handle(engine_state::settings::NS_PROJECT, crate::layers::OWNER)
            .unwrap();
        // Only these tests name these layers, and others use Default.
        owner.set("layers", "Ghost, Floor").unwrap();
        owner.set("ignored_layer_pairs", "Ghost/Floor").unwrap();

        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let on = |layer: &str, half_extents: [f32; 2]| Collider2DComponent {
            layer: layer.to_string(),
            half_extents,
            ..Default::default()
        };
        let floor = object(&mut world, 0.0, 0.0);
        attach(
            &mut world,
            floor,
            COLLIDER_2D_CLASS_NAME,
            on("Floor", [20.0, 0.5]),
        );
        let bodies = [("Ghost", -3.0), ("Default", 3.0)].map(|(layer, x)| {
            let e = object(&mut world, x, 3.0);
            attach(&mut world, e, COLLIDER_2D_CLASS_NAME, on(layer, [0.5, 0.5]));
            attach(
                &mut world,
                e,
                RIGID_BODY_2D_CLASS_NAME,
                RigidBody2DComponent::default(),
            );
            e
        });
        for _ in 0..180 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        let [ghost, solid] = bodies.map(|e| world.get::<Transform>(e).unwrap().load().position[1]);
        assert!(ghost < -5.0, "it passed through: {ghost}");
        assert!((solid - 1.0).abs() < 0.1, "it landed: {solid}");
    }

    /// Drop a box with `shape` at `at` onto `ground` and return where it is
    /// after three seconds.
    fn drop_onto(
        ground: Collider2DComponent,
        shape: Collider2DComponent,
        at: [f64; 2],
    ) -> [f64; 3] {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let floor = object(&mut world, 0.0, 0.0);
        attach(&mut world, floor, COLLIDER_2D_CLASS_NAME, ground);
        let body = object(&mut world, at[0], at[1]);
        attach(&mut world, body, COLLIDER_2D_CLASS_NAME, shape);
        attach(
            &mut world,
            body,
            RIGID_BODY_2D_CLASS_NAME,
            RigidBody2DComponent {
                fixed_rotation: true,
                ..Default::default()
            },
        );
        for _ in 0..180 {
            tick_live_components(&mut world, &hub, 1.0 / 60.0, 1, &mut state);
        }
        world.get::<Transform>(body).unwrap().load().position
    }

    #[test]
    fn capsules_polygons_and_chains_collide() {
        let slab = || Collider2DComponent {
            half_extents: [20.0, 0.5],
            ..Default::default()
        };
        // Half height 1 and radius 0.5: the centre rests 1.5 above the top.
        let capsule = Collider2DComponent {
            shape: Shape2D::Capsule,
            half_height: 1.0,
            radius: 0.5,
            ..Default::default()
        };
        let at = drop_onto(slab(), capsule, [0.0, 4.0]);
        assert!((at[1] - 2.0).abs() < 0.1, "capsule: {at:?}");

        // A triangle whose base is 1 below its origin.
        let triangle = Collider2DComponent {
            shape: Shape2D::Polygon,
            points: vec![[-1.0, -1.0], [1.0, -1.0], [0.0, 1.0]],
            ..Default::default()
        };
        let at = drop_onto(slab(), triangle, [0.0, 4.0]);
        assert!((at[1] - 1.5).abs() < 0.1, "polygon: {at:?}");

        // A valley of line segments holds a circle at its bottom.
        let valley = Collider2DComponent {
            shape: Shape2D::Chain,
            points: vec![[-6.0, 3.0], [-2.0, 0.0], [2.0, 0.0], [6.0, 3.0]],
            ..Default::default()
        };
        let ball = Collider2DComponent {
            shape: Shape2D::Circle,
            ..Default::default()
        };
        let at = drop_onto(valley, ball, [0.0, 3.0]);
        assert!((at[1] - 0.5).abs() < 0.1, "chain: {at:?}");

        // Points on one line make no polygon.
        let flat = Collider2DComponent {
            shape: Shape2D::Polygon,
            points: vec![[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]],
            ..Default::default()
        };
        assert!(shapes::builder(&flat).is_none());
    }

    #[test]
    fn an_offset_collider_collides_where_it_is_drawn() {
        let slab = || Collider2DComponent {
            half_extents: [20.0, 0.5],
            ..Default::default()
        };
        // The box sits 2 below its object, so the object rests 2 higher.
        let at = drop_onto(
            slab(),
            Collider2DComponent {
                offset: [0.0, -2.0],
                ..Default::default()
            },
            [0.0, 6.0],
        );
        assert!((at[1] - 3.0).abs() < 0.1, "{at:?}");

        // The floor itself may be offset: its top is at 4.5.
        let at = drop_onto(
            Collider2DComponent {
                offset: [0.0, 4.0],
                ..slab()
            },
            Collider2DComponent::default(),
            [0.0, 8.0],
        );
        assert!((at[1] - 5.0).abs() < 0.1, "{at:?}");

        // Sideways: an object left of a narrow floor lands on it with its
        // collider, and falls without the offset.
        let narrow = || Collider2DComponent::default();
        let reaching = Collider2DComponent {
            offset: [3.0, 0.0],
            ..Default::default()
        };
        let at = drop_onto(narrow(), reaching, [-3.0, 3.0]);
        assert!((at[1] - 1.0).abs() < 0.1, "{at:?}");
        let at = drop_onto(narrow(), Collider2DComponent::default(), [-3.0, 3.0]);
        assert!(at[1] < -5.0, "{at:?}");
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
