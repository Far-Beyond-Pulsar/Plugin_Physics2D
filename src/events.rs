//! The `physics2d` events: what starts and stops touching and which joints
//! broke, for Blueprints and other subscribers, under Gamma's `physics2d` namespace
//! (`physics2d::Collider2DComponent.collision_enter`).
//!
//! `collision_*` is between two solid colliders, `trigger_*` when either is a
//! sensor. Both sides hear it, each on its object's entity channel and on its
//! collider instance's channel. The fields are `entity` (this object),
//! `component` (its collider) and `other` (the object touched). Static
//! colliders do not report each other.
//!
//! `physics2d::Joint2DComponent.joint_broken` is heard on the joint's object
//! and joint instance channels, with the same fields; `component` is the joint
//! and `other` the object it held to (0: the world).

use std::sync::Mutex;

use pulsar_events::gamma::{Channel, DynEvent, DynValue, EventDescriptor, FieldType};
use pulsar_events::{EventCategory, EventHub};
use pulsar_scenedb::Entity;
use pulsar_world_registry::ComponentEventRegistration;
use pulsar_world_registry::pulsar_script_vm::{EventDecl, EventField, Type};
use rapier2d::prelude::*;

use crate::components::{COLLIDER_2D_CLASS_NAME, JOINT_2D_CLASS_NAME};

/// The Gamma namespace of the plugin's events.
pub const NAMESPACE: &str = "physics2d";

const FIELDS: [&str; 3] = ["entity", "component", "other"];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Touch {
    CollisionEnter,
    CollisionExit,
    TriggerEnter,
    TriggerExit,
}

impl Touch {
    pub(crate) const ALL: [Self; 4] = [
        Self::CollisionEnter,
        Self::CollisionExit,
        Self::TriggerEnter,
        Self::TriggerExit,
    ];

    pub(crate) fn of(sensor: bool, started: bool) -> Self {
        match (sensor, started) {
            (false, true) => Self::CollisionEnter,
            (false, false) => Self::CollisionExit,
            (true, true) => Self::TriggerEnter,
            (true, false) => Self::TriggerExit,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::CollisionEnter => "collision_enter",
            Self::CollisionExit => "collision_exit",
            Self::TriggerEnter => "trigger_enter",
            Self::TriggerExit => "trigger_exit",
        }
    }

    /// The name inside the namespace: `Collider2DComponent.event`.
    fn local_name(self) -> String {
        format!("{COLLIDER_2D_CLASS_NAME}.{}", self.name())
    }

    /// The name scripts use.
    pub(crate) fn qualified_name(self) -> String {
        format!("{NAMESPACE}::{}", self.local_name())
    }

    fn descriptor(self) -> EventDescriptor {
        EventDescriptor::dynamic_in(
            NAMESPACE,
            self.local_name(),
            FIELDS.map(|field| (field, FieldType::U64)),
        )
        .expect("`physics2d` is not a reserved namespace")
    }

    fn declaration(self) -> EventDecl {
        EventDecl {
            name: self.qualified_name(),
            fields: FIELDS
                .map(|field| EventField::new(field, Type::Entity))
                .to_vec(),
        }
    }
}

const JOINT_BROKEN: &str = "joint_broken";

fn joint_local_name() -> String {
    format!("{JOINT_2D_CLASS_NAME}.{JOINT_BROKEN}")
}

/// The name scripts use for a broken joint.
pub(crate) fn joint_broken_name() -> String {
    format!("{NAMESPACE}::{}", joint_local_name())
}

fn joint_descriptor() -> EventDescriptor {
    EventDescriptor::dynamic_in(
        NAMESPACE,
        joint_local_name(),
        FIELDS.map(|field| (field, FieldType::U64)),
    )
    .expect("`physics2d` is not a reserved namespace")
}

inventory::submit! {
    ComponentEventRegistration {
        class_name: JOINT_2D_CLASS_NAME,
        descriptor: joint_descriptor,
        declaration: || EventDecl {
            name: joint_broken_name(),
            fields: FIELDS
                .map(|field| EventField::new(field, Type::Entity))
                .to_vec(),
        },
    }
}

macro_rules! offered {
    ($($touch:ident),*) => {$(
        inventory::submit! {
            ComponentEventRegistration {
                class_name: COLLIDER_2D_CLASS_NAME,
                descriptor: || Touch::$touch.descriptor(),
                declaration: || Touch::$touch.declaration(),
            }
        }
    )*};
}
offered!(CollisionEnter, CollisionExit, TriggerEnter, TriggerExit);

/// The events' ids on one hub: [`Touch::ALL`]'s, then the broken joint's.
pub(crate) type EventIds = [Option<u64>; 5];

/// Register the events on `hub` (idempotent) and return their ids.
pub(crate) fn register_all(hub: &EventHub) -> EventIds {
    std::array::from_fn(|index| {
        let descriptor = match Touch::ALL.get(index) {
            Some(touch) => touch.descriptor(),
            None => joint_descriptor(),
        };
        match hub.register(descriptor, EventCategory::Simulation) {
            Ok(id) => Some(id),
            Err(error) => {
                tracing::warn!(index, %error, "2D physics event could not be registered");
                None
            }
        }
    })
}

/// Tell `owner`, through its collider `component`, that it started or stopped
/// touching `other`.
pub(crate) fn publish(
    hub: &EventHub,
    ids: &EventIds,
    touch: Touch,
    owner: Entity,
    component: Entity,
    other: Entity,
) {
    send(hub, ids[touch as usize], owner, component, other.bits());
}

/// Tell `owner`, through its joint `component`, that the joint broke. `other`
/// is what it held to; none is the world.
pub(crate) fn publish_broken(
    hub: &EventHub,
    ids: &EventIds,
    owner: Entity,
    component: Entity,
    other: Option<Entity>,
) {
    let other = other.map_or(0, |e| e.bits());
    send(hub, ids[Touch::ALL.len()], owner, component, other);
}

/// Publish on the object's and the component's channels.
fn send(hub: &EventHub, id: Option<u64>, owner: Entity, component: Entity, other: u64) {
    let Some(id) = id else {
        return;
    };
    for channel in [owner, component] {
        let fields = vec![
            DynValue::U64(owner.bits()),
            DynValue::U64(component.bits()),
            DynValue::U64(other),
        ];
        if let Err(error) =
            hub.publish_dyn(Channel::Entity(channel.bits()), DynEvent::new(id, fields))
        {
            tracing::warn!(event = id, %error, "2D physics event was refused");
        }
    }
}

/// Collects the step's collision events; Rapier calls it from inside the step.
#[derive(Default)]
pub(crate) struct Collector(pub(crate) Mutex<Vec<CollisionEvent>>);

impl EventHandler for Collector {
    fn handle_collision_event(
        &self,
        _bodies: &RigidBodySet,
        _colliders: &ColliderSet,
        event: CollisionEvent,
        _contact_pair: Option<&ContactPair>,
    ) {
        if let Ok(mut events) = self.0.lock() {
            events.push(event);
        }
    }

    fn handle_contact_force_event(
        &self,
        _dt: Real,
        _bodies: &RigidBodySet,
        _colliders: &ColliderSet,
        _contact_pair: &ContactPair,
        _total_force_magnitude: Real,
    ) {
    }
}
