//! The 2D physics classes.

use engine_class_derive::{engine_class, world_component};
use glam::Vec3;
use pulsar_reflection::Reflectable;
use pulsar_scenedb::{Entity, World};
use serde::{Deserialize, Serialize};

use crate::script;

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
    /// The solid cells of the object's content, such as a tilemap's solid
    /// tiles. The cells follow the content while the level plays. It has no
    /// mass, so give it to static or kinematic objects.
    Cells,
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
    /// Where the shape sits from the object, in the object's space and turned
    /// with it (x, y, world units). Like the shape's sizes, the object's scale
    /// does not change it.
    #[property(category = "Shape")]
    pub offset: [f32; 2],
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
            offset: [0.0; 2],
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

/// What scripts and Blueprints ask of a playing body. Vectors are in the 2D
/// plane: their Z is ignored (and zero when returned). Nothing happens while
/// the object is not simulated, and forces and impulses move dynamic bodies
/// only. A `Character2DComponent` sets its body's horizontal velocity from
/// `move_input` every frame, so set that for a character instead.
#[pulsar_scenedb::component_methods]
impl RigidBody2DComponent {
    /// Make the body move at `velocity` (units per second) from now on.
    #[world_method(category = "Physics 2D")]
    fn set_velocity(world: &mut World, entity: Entity, velocity: Vec3) -> Result<(), String> {
        script::body(world, entity, |body, _| {
            body.set_linvel(script::flat(velocity), true)
        })
    }

    /// The velocity the body moves at, units per second.
    #[world_method(category = "Physics 2D")]
    fn velocity(world: &World, entity: Entity) -> Result<Vec3, String> {
        script::read(world, entity, |body| {
            let v = body.linvel();
            Vec3::new(v.x, v.y, 0.0)
        })
    }

    /// Turn at `degrees_per_second`, counterclockwise.
    #[world_method(category = "Physics 2D")]
    fn set_angular_velocity(
        world: &mut World,
        entity: Entity,
        degrees_per_second: f32,
    ) -> Result<(), String> {
        script::body(world, entity, |body, _| {
            body.set_angvel(script::finite(degrees_per_second).to_radians(), true)
        })
    }

    /// How fast the body turns, degrees per second counterclockwise.
    #[world_method(category = "Physics 2D")]
    fn angular_velocity(world: &World, entity: Entity) -> Result<f32, String> {
        script::read(world, entity, |body| body.angvel().to_degrees())
    }

    /// Hit the body at its centre of mass: its velocity changes at once by
    /// `impulse` divided by its mass.
    #[world_method(category = "Physics 2D")]
    fn add_impulse(world: &mut World, entity: Entity, impulse: Vec3) -> Result<(), String> {
        script::body(world, entity, |body, _| {
            body.apply_impulse(script::flat(impulse), true)
        })
    }

    /// Hit the body at `point` (world position): off its centre of mass, it
    /// spins too.
    #[world_method(category = "Physics 2D")]
    fn add_impulse_at(
        world: &mut World,
        entity: Entity,
        impulse: Vec3,
        point: Vec3,
    ) -> Result<(), String> {
        script::body(world, entity, |body, _| {
            body.apply_impulse_at_point(script::flat(impulse), script::flat(point), true)
        })
    }

    /// Spin the body at once; positive is counterclockwise.
    #[world_method(category = "Physics 2D")]
    fn add_torque_impulse(world: &mut World, entity: Entity, impulse: f32) -> Result<(), String> {
        script::body(world, entity, |body, _| {
            body.apply_torque_impulse(script::finite(impulse), true)
        })
    }

    /// Push the body with `force` for this frame. Call it every frame to keep
    /// pushing; the result does not depend on the frame rate.
    #[world_method(category = "Physics 2D")]
    fn add_force(world: &mut World, entity: Entity, force: Vec3) -> Result<(), String> {
        script::body(world, entity, |body, forced| {
            body.add_force(script::flat(force), true);
            *forced = true;
        })
    }
}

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

pub const JOINT_2D_CLASS_NAME: &str = "Joint2DComponent";

/// How a joint constrains its two bodies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Reflectable, Default)]
pub enum Joint2DKind {
    /// Turns about the anchor: a wheel, a door, a chain link. Limits are
    /// angles in degrees from the start.
    #[default]
    Pin,
    /// Holds the bodies as they are.
    Weld,
    /// Slides along `axis` without turning. Limits are distances.
    Slider,
    /// Pulls the anchors `length` apart with `stiffness` and `damping`.
    Spring,
    /// Keeps the anchors at most `length` apart.
    Rope,
}

/// A joint between this object's body and another's, or the world.
#[engine_class(category = "Physics 2D", clone, debug, serialize, deserialize)]
#[category("Joint", category_color = "#F4C542")]
#[category("Limits", category_color = "#A78BFA")]
#[category("Motor", category_color = "#FF6B6B", default_collapsed = true)]
#[category("Spring", category_color = "#4ECDC4", default_collapsed = true)]
#[category("Breaking", category_color = "#E76F51", default_collapsed = true)]
#[serde(default)]
pub struct Joint2DComponent {
    #[property(category = "Joint")]
    pub enabled: bool,
    #[property(category = "Joint")]
    pub kind: Joint2DKind,
    /// The object this joint connects to, by id or name. Empty: the world.
    #[property(category = "Joint")]
    pub connected_object: String,
    /// The joint's point on this object, in its space.
    #[property(category = "Joint")]
    pub anchor: [f32; 2],
    /// Take the other end to be where `anchor` is when play starts.
    #[property(category = "Joint")]
    pub auto_connected_anchor: bool,
    /// The other end when not automatic: in the connected object's space, or
    /// a world position.
    #[property(category = "Joint")]
    pub connected_anchor: [f32; 2],
    /// The slider's direction, in this object's space.
    #[property(category = "Joint")]
    pub axis: [f32; 2],
    /// Whether the two joined bodies still collide.
    #[property(category = "Joint")]
    pub collide_connected: bool,
    #[property(category = "Limits")]
    pub limits_enabled: bool,
    #[property(min = -100000.0, max = 100000.0, step = 0.1, category = "Limits")]
    pub limit_min: f32,
    #[property(min = -100000.0, max = 100000.0, step = 0.1, category = "Limits")]
    pub limit_max: f32,
    /// Drive a pin or a slider at `motor_speed`. Other kinds have no motor.
    #[property(category = "Motor")]
    pub motor_enabled: bool,
    /// Degrees per second (pin) or units per second (slider), measured as the
    /// limits are: the other end relative to this object. A positive speed
    /// turns this object clockwise, or slides it against `axis`.
    #[property(min = -100000.0, max = 100000.0, step = 0.1, category = "Motor")]
    pub motor_speed: f32,
    /// The most torque (pin) or force (slider) the motor may use.
    #[property(min = 0.0, max = 1000000.0, step = 1.0, category = "Motor")]
    pub motor_max_force: f32,
    /// The force at which the joint breaks, for good while it plays. Zero:
    /// never. A body of mass 1 at rest weighs 9.81.
    #[property(min = 0.0, max = 1000000.0, step = 1.0, category = "Breaking")]
    pub break_force: f32,
    /// The torque about the anchor at which the joint breaks. Zero: never.
    #[property(min = 0.0, max = 1000000.0, step = 1.0, category = "Breaking")]
    pub break_torque: f32,
    /// A spring's rest length, or a rope's longest.
    #[property(min = 0.0, max = 100000.0, step = 0.01, category = "Spring")]
    pub length: f32,
    #[property(min = 0.0, max = 1000000.0, step = 0.1, category = "Spring")]
    pub stiffness: f32,
    #[property(min = 0.0, max = 1000000.0, step = 0.1, category = "Spring")]
    pub damping: f32,
}

impl Default for Joint2DComponent {
    fn default() -> Self {
        Self {
            enabled: true,
            kind: Joint2DKind::Pin,
            connected_object: String::new(),
            anchor: [0.0; 2],
            auto_connected_anchor: true,
            connected_anchor: [0.0; 2],
            axis: [1.0, 0.0],
            collide_connected: false,
            limits_enabled: false,
            limit_min: -45.0,
            limit_max: 45.0,
            motor_enabled: false,
            motor_speed: 0.0,
            motor_max_force: 1000.0,
            break_force: 0.0,
            break_torque: 0.0,
            length: 1.0,
            stiffness: 100.0,
            damping: 5.0,
        }
    }
}

#[world_component]
impl Joint2DComponent {}
