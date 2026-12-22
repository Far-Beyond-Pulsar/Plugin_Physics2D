//! Joints between a body and another's, or the world: each is kept while its
//! component plays and made in Rapier as soon as both bodies exist.

use std::collections::HashMap;

use engine_backend::scene::class_spec::{ActorCx, WorldActor};
use pulsar_scenedb::{ChangeCursor, ChangeRead, ComponentChange, Entity, World};
use pulsar_world_registry::pulsar_scene_model::Name;
use rapier2d::prelude::*;

use crate::components::*;
use crate::sim::Session;

/// A joint a playing component asks for.
pub(crate) struct Joint {
    owner: Entity,
    cfg: Joint2DComponent,
    /// The Rapier joint, and the fixed body standing for the world if the
    /// other end is the world.
    made: Option<(ImpulseJointHandle, Option<RigidBodyHandle>)>,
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

    /// The first object called `name`.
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
        self.by_name.as_ref()?.get(name).copied()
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
                .is_some_and(|(handle, _)| self.impulse_joints.get(handle).is_some())
            {
                continue;
            }
            // A removed body took its joint with it.
            self.unmake(joint);
            self.make(world, joint);
        }
        self.joints = joints;
    }

    /// Forget the joint of the component instance `instance`.
    pub(crate) fn unjoin(&mut self, instance: Entity) {
        if let Some(mut joint) = self.joints.remove(&instance) {
            self.unmake(&mut joint);
        }
    }

    fn unmake(&mut self, joint: &mut Joint) {
        let Some((handle, anchor)) = joint.made.take() else {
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
        let other = if cfg.connected_object.is_empty() {
            None
        } else {
            // A name nothing has yet, or an object with no body yet, waits.
            let found = self
                .names
                .find(world, &cfg.connected_object)
                .and_then(|entity| self.owners.get(&entity).copied());
            match found {
                Some(body2) if body2 != body1 => Some(body2),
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
        joint.made = Some((handle, world_body));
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
    data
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
        let session = cx.session().get_or_insert_with(Session::default);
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
        let empty = scope.resource_mut::<Session>().map(|s| {
            s.unjoin(instance);
            s.is_empty()
        });
        if empty == Some(true) {
            scope.remove_resource::<Session>();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::tests::{attach, object};
    use pulsar_events::EventHub;
    use pulsar_world_registry::pulsar_scene_model::{Transform, attachments};
    use pulsar_world_registry::{ComponentRuntimeState, tick_live_components};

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
                .resource_mut::<Session>()
                .unwrap()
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
