//! The 2D physics classes.

use engine_class_derive::{engine_class, world_component};
use pulsar_reflection::Reflectable;
use serde::{Deserialize, Serialize};

pub const RIGID_BODY_2D_CLASS_NAME: &str = "RigidBody2DComponent";
pub const COLLIDER_2D_CLASS_NAME: &str = "Collider2DComponent";

/// How a body takes part in the simulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum BodyType2D {
    /// Moved by forces, gravity and collisions.
    #[default]
    Dynamic,
    /// Never moves.
    Static,
}

/// A collider's shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum Shape2D {
    /// A rectangle of `half_extents`, turning with the object.
    #[default]
    Box,
    /// A disc of `radius`.
    Circle,
}

/// A 2D body: the object's x, y and roll are simulated while it plays.
#[engine_class(category = "Physics 2D", clone, debug, serialize, deserialize)]
#[category("Body", category_color = "#FF6B6B")]
#[serde(default)]
pub struct RigidBody2DComponent {
    #[property(category = "Body")]
    pub enabled: bool,
    #[property(category = "Body")]
    pub body_type: BodyType2D,
    #[property(min = -100.0, max = 100.0, step = 0.1, category = "Body")]
    pub gravity_scale: f32,
    #[property(min = 0.0, max = 1000.0, step = 0.01, category = "Body")]
    pub linear_damping: f32,
    #[property(min = 0.0, max = 1000.0, step = 0.01, category = "Body")]
    pub angular_damping: f32,
    /// The body never turns (a platformer character).
    #[property(category = "Body")]
    pub fixed_rotation: bool,
}

impl Default for RigidBody2DComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            body_type: BodyType2D::Dynamic,
            gravity_scale: 1.0,
            linear_damping: 0.0,
            angular_damping: 0.05,
            fixed_rotation: false,
        }
    }
}

/// A 2D collision shape. With no body on the object it is static.
#[engine_class(category = "Physics 2D", clone, debug, serialize, deserialize)]
#[category("Shape", category_color = "#4ECDC4")]
#[category("Material", category_color = "#F4C542")]
#[serde(default)]
pub struct Collider2DComponent {
    #[property(category = "Shape")]
    pub enabled: bool,
    #[property(category = "Shape")]
    pub shape: Shape2D,
    /// Half width and half height, world units (box).
    #[property(category = "Shape")]
    pub half_extents: [f32; 2],
    /// Radius, world units (circle).
    #[property(min = 0.001, max = 10000.0, step = 0.01, category = "Shape")]
    pub radius: f32,
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Material")]
    pub friction: f32,
    #[property(min = 0.0, max = 1.0, step = 0.01, category = "Material")]
    pub restitution: f32,
    #[property(min = 0.0, max = 1000.0, step = 0.1, category = "Material")]
    pub density: f32,
    /// Detects overlaps, does not push.
    #[property(category = "Shape")]
    pub sensor: bool,
}

impl Default for Collider2DComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            shape: Shape2D::Box,
            half_extents: [0.5, 0.5],
            radius: 0.5,
            friction: 0.5,
            restitution: 0.0,
            density: 1.0,
            sensor: false,
        }
    }
}

#[world_component]
impl RigidBody2DComponent {}

#[world_component]
impl Collider2DComponent {}
