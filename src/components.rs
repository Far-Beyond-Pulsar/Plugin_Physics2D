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
    /// Moved by writing the object's transform (a moving platform, a door):
    /// it pushes dynamic bodies and nothing pushes it.
    Kinematic,
}

/// A collider's shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum Shape2D {
    /// A rectangle of `half_extents`, turning with the object.
    #[default]
    Box,
    /// A disc of `radius`.
    Circle,
    /// An upright pill: a segment of `half_height` either side of the centre,
    /// rounded by `radius`.
    Capsule,
    /// The convex hull of `points` (three or more).
    Polygon,
    /// The open line through `points` in order: terrain. It has no area or
    /// mass, so give it to static or kinematic objects.
    Chain,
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
    /// Radius, world units (circle and capsule).
    #[property(min = 0.001, max = 10000.0, step = 0.01, category = "Shape")]
    pub radius: f32,
    /// Half the straight part of a capsule, world units.
    #[property(min = 0.001, max = 10000.0, step = 0.01, category = "Shape")]
    pub half_height: f32,
    /// The corners of a polygon or chain, in the object's space.
    #[property(category = "Shape")]
    pub points: Vec<[f32; 2]>,
    #[property(min = 0.0, max = 10.0, step = 0.01, category = "Material")]
    pub friction: f32,
    #[property(min = 0.0, max = 1.0, step = 0.01, category = "Material")]
    pub restitution: f32,
    #[property(min = 0.0, max = 1000.0, step = 0.1, category = "Material")]
    pub density: f32,
    /// Detects overlaps, does not push.
    #[property(category = "Shape")]
    pub sensor: bool,
    /// The collision layer it is on (Project Settings, "Physics 2D"); empty:
    /// `Default`.
    #[property(category = "Shape")]
    pub layer: String,
}

impl Default for Collider2DComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            shape: Shape2D::Box,
            half_extents: [0.5, 0.5],
            radius: 0.5,
            half_height: 0.5,
            points: Vec::new(),
            friction: 0.5,
            restitution: 0.0,
            density: 1.0,
            sensor: false,
            layer: String::new(),
        }
    }
}

#[world_component]
impl RigidBody2DComponent {}

#[world_component]
impl Collider2DComponent {}

pub const CHARACTER_2D_CLASS_NAME: &str = "Character2DComponent";

/// A platformer character: what the player or a Blueprint asks of a 2D body.
///
/// Blueprints write `move_input` and `jump`; each frame the physics step turns
/// them into the body's horizontal speed and a jump when the body stands on
/// something. The class also keeps the object's orthographic camera (a
/// `CameraComponent` on the same object) on the character and inside the
/// level, so the view never shows past the map.
#[engine_class(category = "Physics 2D", clone, debug, serialize, deserialize)]
#[category("Character", category_color = "#F4A261")]
#[category("Camera", category_color = "#5AA0E0")]
#[serde(default)]
pub struct Character2DComponent {
    #[property(category = "Character")]
    pub enabled: bool,
    /// Horizontal speed at full input, world units per second.
    #[property(min = 0.0, max = 100.0, step = 0.1, category = "Character")]
    pub walk_speed: f32,
    /// Upward speed a jump starts with, world units per second.
    #[property(min = 0.0, max = 100.0, step = 0.1, category = "Character")]
    pub jump_speed: f32,
    /// Where to walk, -1 (left) to 1 (right): set by the player's input.
    #[property(min = -1.0, max = 1.0, step = 0.01, category = "Character")]
    pub move_input: f32,
    /// Jump on the next frame the body is grounded; cleared when it does.
    #[property(category = "Character")]
    pub jump: bool,
    /// The body stands on something (written by the simulation).
    #[property(category = "Character")]
    pub grounded: bool,
    /// Keep the camera inside `camera_bounds_min`..`camera_bounds_max`.
    #[property(category = "Camera")]
    pub clamp_camera: bool,
    /// Lowest and leftmost world point the view may show.
    #[property(category = "Camera")]
    pub camera_bounds_min: [f32; 2],
    /// Highest and rightmost world point the view may show.
    #[property(category = "Camera")]
    pub camera_bounds_max: [f32; 2],
    /// The view's width over its height, to keep its sides inside the bounds.
    #[property(min = 0.5, max = 5.0, step = 0.01, category = "Camera")]
    pub camera_aspect: f32,
    /// How far above the character the view is centred, world units.
    #[property(min = -50.0, max = 50.0, step = 0.1, category = "Camera")]
    pub camera_lift: f32,
}

impl Default for Character2DComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            walk_speed: 6.0,
            jump_speed: 11.0,
            move_input: 0.0,
            jump: false,
            grounded: false,
            clamp_camera: true,
            camera_bounds_min: [-1000.0, -1000.0],
            camera_bounds_max: [1000.0, 1000.0],
            camera_aspect: 16.0 / 9.0,
            camera_lift: 2.0,
        }
    }
}

#[world_component]
impl Character2DComponent {}
