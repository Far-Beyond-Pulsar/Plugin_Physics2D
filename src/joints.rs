//! Joints between a body and another's, or the world: each is kept while its
//! component plays and made in Rapier as soon as both bodies exist.

use std::collections::HashMap;

use engine_backend::scene::class_spec::{ActorCx, WorldActor};
use pulsar_scenedb::{ChangeCursor, ChangeRead, ComponentChange, Entity, World};
use pulsar_world_registry::pulsar_scene_model::{Name, SceneWorldExt as _};
use rapier2d::prelude::*;

use crate::components::*;
use crate::sim::{Running, Session};
use std::sync::PoisonError;

/// How closely a motor holds its speed (up to its force): high enough that it
/// does so within a step.
const MOTOR_GAIN: f32 = 1.0e4;

/// The stiffness (Hz) of a joint that can break against its limits.
///
/// Rapier's limit rows push only in a substep that begins past the limit, and
/// it keeps the last substep's impulse only. At the default joint stiffness a
/// body resting on a stop sits within rounding of it, so that impulse is often
/// nothing. This soft, it rests a few hundredths of a millimetre past the stop
/// and the row carries the load in every substep.
const BREAKABLE_STOP_HZ: f32 = 60.0;

/// A joint a playing component asks for.
pub(crate) struct Joint {
    owner: Entity,
    cfg: Joint2DComponent,
    /// The joint in Rapier, once made.
    made: Option<Made>,
}

#[derive(Clone, Copy)]
struct Made {
    handle: ImpulseJointHandle,
    /// The fixed body standing for the world, if the other end is the world.
    anchor: Option<RigidBodyHandle>,
    /// The connected object.
    other: Option<Entity>,
}

/// A joint that broke in the last step, to be told.
pub(crate) struct Broken {
    pub(crate) owner: Entity,
    /// The joint component.
    pub(crate) component: Entity,
    pub(crate) other: Option<Entity>,
}

/// One direction a joint pushes along, as the solver has it: what a unit
/// impulse does to the two bodies, and the impulse it gave.
#[derive(Clone, Copy)]
struct Row {
    lin: Vector,
    ang1: f32,
    ang2: f32,
    impulse: f32,
}

/// Objects by name, for the joints that name one: searched the first time
/// one asks, and again only after names change.
#[derive(Default)]
pub(crate) struct Names {
    cursor: Option<ChangeCursor>,
    by_name: Option<HashMap<String, Entity>>,
    scratch: Vec<ComponentChange>,
    /// How often the world was searched.
    #[cfg(test)]
    pub(crate) searches: u32,
}

impl Names {
    /// Whether a name was added, changed or removed since the last look.
    pub(crate) fn changed(&mut self, world: &World) -> bool {
        let Some(cursor) = &mut self.cursor else {
            return false;
        };
        self.scratch.clear();
        let overflowed = world.read_changes(cursor, &mut self.scratch) == ChangeRead::Overflowed;
        let changed = overflowed || !self.scratch.is_empty();
        if changed {
            self.by_name = None;
        }
        changed
    }

    /// The object with the id `name`, else the first one called that.
    fn find(&mut self, world: &World, name: &str) -> Option<Entity> {
        if self.cursor.is_none() {
            self.cursor = Some(world.open_change_cursor::<Name>());
        }
        if self.by_name.is_none() {
            #[cfg(test)]
            {
                self.searches += 1;
            }
            let mut by_name = HashMap::new();
            for (entity, name) in world.query::<&Name>() {
                by_name.entry(name.0.clone()).or_insert(entity);
            }
            self.by_name = Some(by_name);
        }
        world
            .entity_for(name)
            .or_else(|| self.by_name.as_ref()?.get(name).copied())
    }
}

impl Session {
    /// Make every wanted joint whose bodies exist and that is not already
    /// made. Called when bodies or joints come or go, or names change.
    pub(crate) fn connect_joints(&mut self, world: &World) {
        // Never look a name up in a stale list.
        self.names.changed(world);
        let mut joints = std::mem::take(&mut self.joints);
        for joint in joints.values_mut() {
            if joint
                .made
                .is_some_and(|made| self.impulse_joints.get(made.handle).is_some())
            {
                continue;
            }
            // A removed body took its joint with it.
            self.unmake(joint);
            self.make(world, joint);
        }
        self.joints = joints;
    }

    /// Take the settings that may change during play (a Blueprint drives a
    /// motor) from the components.
    pub(crate) fn follow_joint_settings(&mut self, world: &World) {
        for (&instance, joint) in &mut self.joints {
            let Some(now) = world.get::<Joint2DComponent>(instance) else {
                continue;
            };
            let against_a_stop = breaks_against_a_stop(&joint.cfg);
            joint.cfg.break_force = now.break_force;
            joint.cfg.break_torque = now.break_torque;
            if against_a_stop != breaks_against_a_stop(&joint.cfg)
                && let Some(made) = joint.made
                && let Some(rapier) = self.impulse_joints.get_mut(made.handle, true)
            {
                stiffen(&mut rapier.data, &joint.cfg);
            }
            let motor = |c: &Joint2DComponent| {
                (
                    c.motor_enabled,
                    c.motor_speed.to_bits(),
                    c.motor_max_force.to_bits(),
                )
            };
            if motor(now) == motor(&joint.cfg) {
                continue;
            }
            joint.cfg.motor_enabled = now.motor_enabled;
            joint.cfg.motor_speed = now.motor_speed;
            joint.cfg.motor_max_force = now.motor_max_force;
            // Changing a joint wakes its bodies.
            if let Some(made) = joint.made
                && let Some(rapier) = self.impulse_joints.get_mut(made.handle, true)
            {
                drive(&mut rapier.data, &joint.cfg);
            }
        }
    }

    /// Forget the joint of the component instance `instance`.
    pub(crate) fn unjoin(&mut self, instance: Entity) {
        if let Some(mut joint) = self.joints.remove(&instance) {
            self.unmake(&mut joint);
        }
    }

    /// Remove every joint that carried more than it can in the last step. It
    /// stays gone until its component begins play again.
    pub(crate) fn break_joints(&mut self) {
        // The impulses left on a joint are those of the last substep.
        let substep = self.params.dt / self.params.num_solver_iterations.max(1) as f32;
        let overloaded: Vec<Entity> = self
            .joints
            .iter()
            .filter(|(_, joint)| self.overloaded(joint, substep))
            .map(|(&instance, _)| instance)
            .collect();
        for instance in overloaded {
            let Some(mut joint) = self.joints.remove(&instance) else {
                continue;
            };
            let other = joint.made.and_then(|made| made.other);
            self.unmake(&mut joint);
            self.broken.push(Broken {
                owner: joint.owner,
                component: instance,
                other,
            });
        }
    }

    fn overloaded(&self, joint: &Joint, substep: f32) -> bool {
        let over = |load: f32, limit: f32| limit > 0.0 && load > limit;
        let cfg = &joint.cfg;
        if !(cfg.break_force > 0.0 || cfg.break_torque > 0.0) || substep <= 0.0 {
            return false;
        }
        joint
            .made
            .and_then(|made| self.impulse_joints.get(made.handle))
            .and_then(|joint| self.load(joint, substep))
            .is_some_and(|(force, torque)| {
                over(force, cfg.break_force) || over(torque, cfg.break_torque)
            })
    }

    /// The force, and the torque about the anchor, `joint` carried over the
    /// last substep.
    ///
    /// Rapier keeps one impulse per solver row, and makes each row after the
    /// locked ones independent of them (Gram-Schmidt over the mass matrix), so
    /// the rows are rebuilt the same way before their impulses are added.
    fn load(&self, joint: &ImpulseJoint, substep: f32) -> Option<(f32, f32)> {
        let body1 = self.bodies.get(joint.body1())?;
        let body2 = self.bodies.get(joint.body2())?;
        let data = &joint.data;
        let locked = data.locked_axes;
        let limited = data.limit_axes & !locked;
        let motored = data.motor_axes & !locked;
        // A spring or rope has one row, along the line between its anchors.
        if data.coupled_axes.intersects(JointAxesMask::LIN_AXES) {
            let mut impulse = 0.0;
            if motored.contains(JointAxesMask::LIN_X) {
                impulse += data.motors[0].impulse;
            }
            if limited.contains(JointAxesMask::LIN_X) {
                impulse += data.limits[0].impulse;
            }
            return Some((impulse.abs() / substep, 0.0));
        }

        let frame1 = *body1.position() * data.local_frame1;
        let frame2 = *body2.position() * data.local_frame2;
        let (sin, cos) = frame1.rotation.angle().sin_cos();
        let axes = [Vector::new(cos, sin), Vector::new(-sin, cos)];
        let r1 = frame2.translation - body1.center_of_mass();
        let r2 = frame2.translation - body2.center_of_mass();
        let row = |axis: usize, impulse: f32| match axes.get(axis) {
            Some(&along) => Row {
                lin: along,
                ang1: r1.perp_dot(along),
                ang2: r2.perp_dot(along),
                impulse,
            },
            None => Row {
                lin: Vector::new(0.0, 0.0),
                ang1: 1.0,
                ang2: 1.0,
                impulse,
            },
        };
        // Rapier's order: the angle first, then x and y.
        const AXES: [(usize, JointAxesMask); 3] = [
            (2, JointAxesMask::ANG_X),
            (0, JointAxesMask::LIN_X),
            (1, JointAxesMask::LIN_Y),
        ];
        let mut rows = Vec::with_capacity(6);
        for (axis, mask) in AXES {
            if locked.contains(mask) {
                rows.push(row(axis, joint.impulses[axis]));
            }
        }
        let locks = rows.len();
        for (axis, mask) in AXES {
            if limited.contains(mask) {
                rows.push(row(axis, data.limits[axis].impulse));
            }
        }
        let (mass1, mass2) = (body1.mass_properties(), body2.mass_properties());
        let inv_mass = mass1.effective_inv_mass + mass2.effective_inv_mass;
        let (inertia1, inertia2) = (
            mass1.effective_world_inv_inertia,
            mass2.effective_world_inv_inertia,
        );
        let dot = |a: Row, b: Row| {
            a.lin.dot(inv_mass * b.lin) + inertia1 * a.ang1 * b.ang1 + inertia2 * a.ang2 * b.ang2
        };
        for j in 0..locks {
            let base = rows[j];
            let length = dot(base, base);
            if length == 0.0 {
                continue;
            }
            for other in &mut rows[j + 1..] {
                let share = dot(*other, base) / length;
                other.lin -= base.lin * share;
                other.ang1 -= base.ang1 * share;
                other.ang2 -= base.ang2 * share;
            }
        }
        // Motor rows are solved as they are.
        for (axis, mask) in AXES {
            if motored.contains(mask) {
                rows.push(row(axis, data.motors[axis].impulse));
            }
        }
        let mut force = Vector::new(0.0, 0.0);
        let mut turn = 0.0;
        for row in rows {
            force += row.lin * row.impulse;
            turn += row.ang1 * row.impulse;
        }
        // What is left of the turning once the force at the anchor is taken out.
        let torque = turn - r1.perp_dot(force);
        Some((force.length() / substep, torque.abs() / substep))
    }

    fn unmake(&mut self, joint: &mut Joint) {
        let Some(Made { handle, anchor, .. }) = joint.made.take() else {
            return;
        };
        self.impulse_joints.remove(handle, true);
        if let Some(anchor) = anchor {
            self.bodies.remove(
                anchor,
                &mut self.islands,
                &mut self.colliders,
                &mut self.impulse_joints,
                &mut self.multibody_joints,
                true,
            );
        }
    }

    fn make(&mut self, world: &World, joint: &mut Joint) {
        let cfg = &joint.cfg;
        let Some(&body1) = self.owners.get(&joint.owner) else {
            return;
        };
        let mut connected = None;
        let other = if cfg.connected_object.is_empty() {
            None
        } else {
            // A name nothing has yet, or an object with no body yet, waits.
            let found = self
                .names
                .find(world, &cfg.connected_object)
                .and_then(|entity| Some((entity, self.owners.get(&entity).copied()?)));
            match found {
                Some((entity, body2)) if body2 != body1 => {
                    connected = Some(entity);
                    Some(body2)
                }
                _ => return,
            }
        };
        let Some(pose1) = self.bodies.get(body1).map(|b| *b.position()) else {
            return;
        };
        let finite = |v: [f32; 2]| v.map(|c| if c.is_finite() { c } else { 0.0 });
        let [ax, ay] = finite(cfg.anchor);
        let [bx, by] = finite(cfg.connected_anchor);
        let (anchor1, given) = (Vector::new(ax, ay), Vector::new(bx, by));
        let world1 = pose1.transform_point(anchor1);
        let (body2, anchor2, angle2, world_body) = match other {
            Some(body2) => {
                let Some(pose2) = self.bodies.get(body2).map(|b| *b.position()) else {
                    return;
                };
                let anchor2 = if cfg.auto_connected_anchor {
                    pose2.inverse_transform_point(world1)
                } else {
                    given
                };
                (body2, anchor2, pose2.rotation.angle(), None)
            }
            None => {
                let at = if cfg.auto_connected_anchor {
                    world1
                } else {
                    given
                };
                let body = self
                    .bodies
                    .insert(RigidBodyBuilder::fixed().translation(at).build());
                (body, Vector::new(0.0, 0.0), 0.0, Some(body))
            }
        };
        let handle = self.impulse_joints.insert(
            body1,
            body2,
            data(cfg, anchor1, anchor2, pose1.rotation.angle() - angle2),
            true,
        );
        joint.made = Some(Made {
            handle,
            anchor: world_body,
            other: connected,
        });
    }
}

/// The Rapier joint of `cfg`. `turned` is how far the first body is turned
/// from the second now: the joint keeps the angle they have.
fn data(cfg: &Joint2DComponent, anchor1: Vector, anchor2: Vector, turned: f32) -> GenericJoint {
    let length = cfg.length.max(0.0);
    let limits = cfg.limits_enabled.then(|| {
        [
            cfg.limit_min.min(cfg.limit_max),
            cfg.limit_min.max(cfg.limit_max),
        ]
    });
    let mut axis_angle = 0.0;
    let mut data: GenericJoint = match cfg.kind {
        Joint2DKind::Pin => {
            let mut joint = RevoluteJointBuilder::new();
            if let Some(range) = limits {
                joint = joint.limits(range.map(f32::to_radians));
            }
            joint.build().into()
        }
        Joint2DKind::Weld => FixedJointBuilder::new().build().into(),
        Joint2DKind::Slider => {
            let [x, y] = cfg.axis;
            if x.is_finite() && y.is_finite() && (x, y) != (0.0, 0.0) {
                axis_angle = y.atan2(x);
            }
            let mut joint = PrismaticJointBuilder::new(Vector::new(1.0, 0.0));
            if let Some(range) = limits {
                joint = joint.limits(range);
            }
            joint.build().into()
        }
        Joint2DKind::Spring => SpringJointBuilder::new(length, cfg.stiffness, cfg.damping)
            .build()
            .into(),
        Joint2DKind::Rope => RopeJointBuilder::new(length).build().into(),
    };
    data.set_local_frame1(Pose::new(anchor1, axis_angle));
    data.set_local_frame2(Pose::new(anchor2, axis_angle + turned));
    data.set_contacts_enabled(cfg.collide_connected);
    stiffen(&mut data, cfg);
    drive(&mut data, cfg);
    data
}

/// Whether a limit's load has to be read to break `cfg`'s joint.
fn breaks_against_a_stop(cfg: &Joint2DComponent) -> bool {
    (cfg.break_force > 0.0 || cfg.break_torque > 0.0)
        && cfg.limits_enabled
        && matches!(cfg.kind, Joint2DKind::Pin | Joint2DKind::Slider)
}

/// Give `data` the stiffness `cfg` asks for.
fn stiffen(data: &mut GenericJoint, cfg: &Joint2DComponent) {
    data.softness = GenericJoint::default().softness;
    if breaks_against_a_stop(cfg) {
        data.softness.natural_frequency = BREAKABLE_STOP_HZ;
    }
}

/// Set or clear the motor of `data` as `cfg` asks. Only pins and sliders have
/// one.
fn drive(data: &mut GenericJoint, cfg: &Joint2DComponent) {
    let (axis, speed) = match cfg.kind {
        Joint2DKind::Pin => (JointAxis::AngX, cfg.motor_speed.to_radians()),
        Joint2DKind::Slider => (JointAxis::LinX, cfg.motor_speed),
        Joint2DKind::Weld | Joint2DKind::Spring | Joint2DKind::Rope => return,
    };
    if !cfg.motor_enabled {
        data.motor_axes.remove(axis.into());
        return;
    }
    let finite = |v: f32| if v.is_finite() { v } else { 0.0 };
    data.set_motor_velocity(axis, finite(speed), MOTOR_GAIN);
    data.set_motor_max_force(axis, finite(cfg.motor_max_force).max(0.0));
}

impl WorldActor for Joint2DComponent {
    fn begin_play(world: &mut World, cx: &mut ActorCx<'_>, instance: Entity) {
        let owner = cx.entity;
        let Some(cfg) = world
            .get::<Joint2DComponent>(instance)
            .filter(|c| c.enabled)
            .cloned()
        else {
            return;
        };
        let running = cx.session().get_or_insert_with(Running::default).share();
        let mut session = running.lock().unwrap_or_else(PoisonError::into_inner);
        session.unjoin(instance);
        session.joints.insert(
            instance,
            Joint {
                owner,
                cfg,
                made: None,
            },
        );
        session.connect_joints(world);
    }

    fn end_play(_world: &mut World, cx: &mut ActorCx<'_>) {
        let Some(instance) = cx.instance else {
            return;
        };
        let scope = cx.session();
        let empty = scope.resource_mut::<Running>().map(|running| {
            let mut session = running.lock();
            session.unjoin(instance);
            session.is_empty()
        });
        if empty == Some(true) {
            scope.remove_resource::<Running>();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::tests::{attach, object};
    use pulsar_events::gamma::DynValue;
    use pulsar_events::{EventHub, FlushPoint};
    use pulsar_world_registry::pulsar_scene_model::{Transform, attachments};
    use pulsar_world_registry::{ComponentRuntimeState, tick_live_components};

    /// Change the joint component of `owner`, as a script would.
    fn set_joint(world: &mut World, owner: Entity, change: impl FnOnce(&mut Joint2DComponent)) {
        let instance = attachments::instances(world, owner)
            .into_iter()
            .find(|i| world.get::<Joint2DComponent>(*i).is_some())
            .unwrap();
        change(&mut world.get_mut::<Joint2DComponent>(instance).unwrap());
    }

    struct Level {
        world: World,
        state: ComponentRuntimeState,
        hub: EventHub,
    }

    impl Level {
        fn new() -> Self {
            Self {
                world: World::new(),
                state: ComponentRuntimeState::default(),
                hub: EventHub::new(),
            }
        }

        /// A unit box at `x, y`, dynamic or static, with `joint` if given.
        fn crate_(
            &mut self,
            x: f64,
            y: f64,
            fixed: bool,
            joint: Option<Joint2DComponent>,
        ) -> Entity {
            let e = object(&mut self.world, x, y);
            attach(
                &mut self.world,
                e,
                COLLIDER_2D_CLASS_NAME,
                Collider2DComponent::default(),
            );
            attach(
                &mut self.world,
                e,
                RIGID_BODY_2D_CLASS_NAME,
                RigidBody2DComponent {
                    body_type: if fixed {
                        BodyType2D::Static
                    } else {
                        BodyType2D::Dynamic
                    },
                    ..Default::default()
                },
            );
            if let Some(joint) = joint {
                attach(&mut self.world, e, JOINT_2D_CLASS_NAME, joint);
            }
            e
        }

        fn run(&mut self, frames: usize) {
            for _ in 0..frames {
                tick_live_components(&mut self.world, &self.hub, 1.0 / 60.0, 1, &mut self.state);
                // As the game loop does: events are queued until a flush.
                self.hub.flush(FlushPoint::AfterSystems);
            }
        }

        fn at(&self, e: Entity) -> [f64; 3] {
            self.world.get::<Transform>(e).unwrap().load().position
        }
    }

    #[test]
    fn a_pin_to_the_world_swings_about_it() {
        let mut level = Level::new();
        let bob = level.crate_(
            2.0,
            0.0,
            false,
            Some(Joint2DComponent {
                anchor: [-2.0, 0.0],
                ..Default::default()
            }),
        );
        level.run(30);
        let at = level.at(bob);
        assert!(at[1] < -0.5, "it swung down: {at:?}");
        let radius = at[0].hypot(at[1]);
        assert!((radius - 2.0).abs() < 0.05, "about the pin: {radius}");
    }

    #[test]
    fn a_pin_motor_turns_at_its_speed_and_follows_changes() {
        let mut level = Level::new();
        let wheel = |max_force: f32| Joint2DComponent {
            motor_enabled: true,
            motor_speed: 90.0,
            motor_max_force: max_force,
            ..Default::default()
        };
        let turning = level.crate_(0.0, 0.0, false, Some(wheel(1000.0)));
        let stalled = level.crate_(10.0, 0.0, false, Some(wheel(0.0)));
        let roll = |level: &Level, e| level.world.get::<Transform>(e).unwrap().load().rotation[2];
        level.run(60);
        let turned = roll(&level, turning);
        assert!((turned + 90.0).abs() < 5.0, "clockwise: {turned}");
        assert!(roll(&level, stalled).abs() < 1.0, "no force, no turn");

        // What a Blueprint writes during play is followed.
        set_joint(&mut level.world, turning, |c| c.motor_speed = -90.0);
        level.run(60);
        let back = roll(&level, turning);
        assert!(back.abs() < 5.0, "back where it began: {back}");
    }

    #[test]
    fn a_slider_motor_moves_along_its_axis() {
        let mut level = Level::new();
        let slider = level.crate_(
            0.0,
            0.0,
            false,
            Some(Joint2DComponent {
                kind: Joint2DKind::Slider,
                motor_enabled: true,
                motor_speed: -2.0,
                ..Default::default()
            }),
        );
        level.run(60);
        let at = level.at(slider);
        assert!((at[0] - 2.0).abs() < 0.1 && at[1].abs() < 0.05, "{at:?}");
        set_joint(&mut level.world, slider, |c| c.motor_speed = 0.0);
        level.run(30);
        let held = level.at(slider);
        level.run(30);
        assert!((level.at(slider)[0] - held[0]).abs() < 0.01, "stopped");
    }

    /// A welded unit box (mass 1, weight 9.81) with these limits.
    fn weld(to: &str, anchor: [f32; 2], force: f32, torque: f32) -> Joint2DComponent {
        Joint2DComponent {
            kind: Joint2DKind::Weld,
            connected_object: to.to_string(),
            anchor,
            break_force: force,
            break_torque: torque,
            ..Default::default()
        }
    }

    #[test]
    fn a_joint_breaks_over_its_force_and_says_so_once() {
        let mut level = Level::new();
        let _ = crate::events::register_all(&level.hub);
        let weak = level.crate_(0.0, 0.0, false, Some(weld("", [0.0; 2], 5.0, 0.0)));
        let strong = level.crate_(10.0, 0.0, false, Some(weld("", [0.0; 2], 30.0, 0.0)));
        // Boxes already at the end of ropes from (x, 0).
        let mut hung = |x: f32, force: f32| {
            let rope = Joint2DComponent {
                kind: Joint2DKind::Rope,
                auto_connected_anchor: false,
                connected_anchor: [x, 0.0],
                length: 3.0,
                break_force: force,
                ..Default::default()
            };
            level.crate_(f64::from(x), -3.0, false, Some(rope))
        };
        let (snapped, holds) = (hung(20.0, 5.0), hung(30.0, 50.0));
        let (hub, name) = (level.hub.clone(), crate::events::joint_broken_name());
        let (heard, _a) = crate::sim::tests::listen_named(&hub, &name, weak);
        let (quiet, _b) = crate::sim::tests::listen_named(&hub, &name, strong);
        level.run(90);
        assert!(level.at(weak)[1] < -5.0, "{:?}", level.at(weak));
        assert!(level.at(strong)[1].abs() < 0.05, "{:?}", level.at(strong));
        assert!(level.at(snapped)[1] < -6.0, "{:?}", level.at(snapped));
        assert!(
            (level.at(holds)[1] + 3.0).abs() < 0.15,
            "{:?}",
            level.at(holds)
        );
        // Once, with no connected object: the world.
        assert_eq!(*heard.lock().unwrap(), vec![DynValue::U64(0)]);
        assert!(quiet.lock().unwrap().is_empty());
    }

    #[test]
    fn a_slider_resting_on_its_stop_breaks_over_its_force() {
        for (limit, breaks) in [(8.0, true), (30.0, false)] {
            let mut level = Level::new();
            // Along gravity, with stops so close that reaching one is no blow.
            let slider = level.crate_(
                0.0,
                0.0,
                false,
                Some(Joint2DComponent {
                    kind: Joint2DKind::Slider,
                    axis: [0.0, 1.0],
                    limits_enabled: true,
                    limit_min: -1.0e-5,
                    limit_max: 1.0e-5,
                    break_force: limit,
                    ..Default::default()
                }),
            );
            level.run(60);
            let at = level.at(slider);
            assert_eq!(at[1] < -1.0, breaks, "{limit}: {at:?}");
        }
    }

    #[test]
    fn a_joint_breaks_over_its_torque_about_the_anchor() {
        let mut level = Level::new();
        // Held 2 to the left of the body: its weight turns the joint with 19.6.
        let weak = level.crate_(0.0, 0.0, false, Some(weld("", [-2.0, 0.0], 0.0, 10.0)));
        let strong = level.crate_(10.0, 0.0, false, Some(weld("", [-2.0, 0.0], 30.0, 40.0)));
        level.run(60);
        assert!(level.at(weak)[1] < -2.0, "{:?}", level.at(weak));
        assert!(level.at(strong)[1].abs() < 0.1, "{:?}", level.at(strong));
    }

    #[test]
    fn a_chain_of_bodies_breaks_at_the_joint_that_is_over() {
        // post - near - far, welded in a row: the near joint carries 19.6 and
        // the far box's 14.7 of torque, the far joint 9.81 and none.
        for (near_torque, near_breaks) in [(25.0, false), (10.0, true)] {
            let mut level = Level::new();
            let _ = crate::events::register_all(&level.hub);
            let post = level.crate_(0.0, 0.0, true, None);
            level.world.insert(post, Name("post".to_string()));
            let near = level.crate_(
                1.5,
                0.0,
                false,
                Some(weld("post", [0.0; 2], 30.0, near_torque)),
            );
            level.world.insert(near, Name("near".to_string()));
            let far = level.crate_(3.0, 0.0, false, Some(weld("near", [0.0; 2], 18.0, 5.0)));
            let (hub, name) = (level.hub.clone(), crate::events::joint_broken_name());
            let (near_heard, _a) = crate::sim::tests::listen_named(&hub, &name, near);
            let (far_heard, _b) = crate::sim::tests::listen_named(&hub, &name, far);
            level.run(60);
            let expected = if near_breaks {
                vec![DynValue::U64(post.bits())]
            } else {
                Vec::new()
            };
            assert_eq!(*near_heard.lock().unwrap(), expected);
            assert!(far_heard.lock().unwrap().is_empty(), "the far joint holds");
            assert_eq!(level.at(near)[1] < -1.0, near_breaks);
        }
    }

    #[test]
    fn a_weld_to_a_named_object_holds_a_body_in_the_air_until_it_is_removed() {
        let mut level = Level::new();
        // The joint begins before the object it names has a body.
        let held = level.crate_(
            3.0,
            5.0,
            false,
            Some(Joint2DComponent {
                kind: Joint2DKind::Weld,
                connected_object: "post".to_string(),
                ..Default::default()
            }),
        );
        let post = level.crate_(0.0, 5.0, true, None);
        level.world.insert(post, Name("post".to_string()));
        level.run(90);
        let at = level.at(held);
        assert!(
            (at[0] - 3.0).abs() < 0.05 && (at[1] - 5.0).abs() < 0.1,
            "welded where it was: {at:?}"
        );
        for instance in attachments::instances(&level.world, held) {
            if level.world.get::<Joint2DComponent>(instance).is_some() {
                attachments::detach(&mut level.world, instance);
            }
        }
        level.run(60);
        assert!(level.at(held)[1] < 2.0, "it falls once unwelded");
    }

    /// A copy has the name of what it was copied from, but its own id.
    #[test]
    fn a_joint_finds_its_object_by_id_before_name() {
        use pulsar_world_registry::pulsar_scene_model::StableId;
        let mut world = World::new();
        let [first, copy] = ["first", "copy"].map(|id| {
            let entity = world.spawn();
            world.insert(entity, StableId(id.to_string()));
            world.insert(entity, Name("Frame".to_string()));
            entity
        });
        let mut names = Names::default();
        assert_eq!(names.find(&world, "first"), Some(first));
        assert_eq!(names.find(&world, "copy"), Some(copy));
        assert!(names.find(&world, "Frame").is_some());
        assert_eq!(names.find(&world, "nobody"), None);
    }

    #[test]
    fn names_are_searched_once_until_one_changes() {
        let mut level = Level::new();
        let weld = |name: &str| Joint2DComponent {
            kind: Joint2DKind::Weld,
            connected_object: name.to_string(),
            ..Default::default()
        };
        let held = level.crate_(3.0, 5.0, false, Some(weld("post")));
        level.crate_(9.0, 5.0, false, Some(weld("missing")));
        let post = level.crate_(0.0, 5.0, true, None);
        level.world.insert(post, Name("elsewhere".to_string()));
        level.run(2);
        let searches = |level: &mut Level| {
            level
                .state
                .scope_mut()
                .resource_mut::<Running>()
                .unwrap()
                .lock()
                .names
                .searches
        };
        assert_eq!(searches(&mut level), 1);
        // Bodies come and go: the names are not searched again.
        for x in 0..3 {
            let extra = level.crate_(20.0 + f64::from(x), 0.0, true, None);
            level.run(2);
            for instance in attachments::instances(&level.world, extra) {
                attachments::detach(&mut level.world, instance);
            }
            level.run(2);
        }
        assert_eq!(searches(&mut level), 1);
        // A rename is found without any body changing.
        level.world.insert(post, Name("post".to_string()));
        level.run(90);
        assert_eq!(searches(&mut level), 2);
        assert!(level.at(held)[1] > 3.0, "welded: {:?}", level.at(held));
    }

    #[test]
    fn a_rope_lets_a_body_fall_its_length_and_a_slider_keeps_it_on_its_axis() {
        let mut level = Level::new();
        let hung = level.crate_(
            0.0,
            0.0,
            false,
            Some(Joint2DComponent {
                kind: Joint2DKind::Rope,
                length: 3.0,
                ..Default::default()
            }),
        );
        let sliding = level.crate_(
            10.0,
            0.0,
            false,
            Some(Joint2DComponent {
                kind: Joint2DKind::Slider,
                axis: [1.0, 1.0],
                ..Default::default()
            }),
        );
        level.run(240);
        let at = level.at(hung);
        assert!((at[1] + 3.0).abs() < 0.15, "the rope holds: {at:?}");
        let at = level.at(sliding);
        assert!(at[1] < -1.0, "it slid down: {at:?}");
        assert!(
            ((at[0] - 10.0) - at[1]).abs() < 0.05,
            "along the diagonal: {at:?}"
        );
    }
}
