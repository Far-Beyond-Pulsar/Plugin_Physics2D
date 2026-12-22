//! What the 2D physics plugin adds to the level editor (the `editor`
//! feature).

use ui_level_editor::LevelEditorState;
use ui_level_editor::commands::{CommandResult, TypedComponent};
use ui_level_editor::extend::{CreateEntry, WorldSettingField, WorldSettingKind, add_object};
use ui_level_editor::scene_edit::{ObjectType, Transform};

use crate::components::*;
use crate::sim::{GRAVITY, GRAVITY_KEYS};

/// Everything the plugin registers for the editor.
pub(crate) fn build(p: &mut pulsar_plugins::PluginBuilder) {
    for entry in [ENTRY_STATIC, ENTRY_BOX, ENTRY_TRIGGER, ENTRY_CHARACTER] {
        p.add(CreateEntry {
            origin: p.origin(),
            id: entry.id,
            menu_label: Some(entry.label),
            environment_label: None,
            quick_add: None,
            offered: None,
            order: entry.order,
            create: entry.create,
        });
    }

    for (axis, (id, label)) in [
        ("physics2d.gravity_x", "Gravity X"),
        ("physics2d.gravity_y", "Gravity Y"),
    ]
    .into_iter()
    .enumerate()
    {
        p.add(WorldSettingField {
            origin: p.origin(),
            id,
            section: "Physics 2D",
            label,
            order: axis as i32,
            key: GRAVITY_KEYS[axis],
            kind: WorldSettingKind::Number {
                default: f64::from(GRAVITY[axis]),
                unit: "m/s²",
                min: None,
            },
        });
    }
}

/// One entry of the Create menu.
struct Entry {
    id: &'static str,
    label: fn() -> String,
    order: i32,
    create: fn(&mut LevelEditorState) -> CommandResult,
}

const ENTRY_STATIC: Entry = Entry {
    id: "physics2d.static_collider",
    label: || "2D Static Collider".to_string(),
    order: 520,
    create: |state| add(state, "Ground 2D", vec![TypedComponent::new(ground())]),
};
const ENTRY_BOX: Entry = Entry {
    id: "physics2d.body",
    label: || "2D Physics Box".to_string(),
    order: 521,
    create: |state| {
        add(
            state,
            "Physics Box 2D",
            vec![
                TypedComponent::new(RigidBody2DComponent::default()),
                TypedComponent::new(Collider2DComponent::default()),
            ],
        )
    },
};
const ENTRY_TRIGGER: Entry = Entry {
    id: "physics2d.trigger",
    label: || "2D Trigger Area".to_string(),
    order: 522,
    create: |state| {
        let area = Collider2DComponent {
            sensor: true,
            half_extents: [1.0, 1.0],
            ..Default::default()
        };
        add(state, "Trigger 2D", vec![TypedComponent::new(area)])
    },
};
const ENTRY_CHARACTER: Entry = Entry {
    id: "physics2d.character",
    label: || "2D Character".to_string(),
    order: 523,
    create: |state| {
        // A character does not tip over.
        let body = RigidBody2DComponent {
            fixed_rotation: true,
            ..Default::default()
        };
        let shape = Collider2DComponent {
            shape: Shape2D::Capsule,
            half_height: 0.4,
            radius: 0.4,
            friction: 0.0,
            ..Default::default()
        };
        add(
            state,
            "Character 2D",
            vec![
                TypedComponent::new(body),
                TypedComponent::new(shape),
                TypedComponent::new(Character2DComponent::default()),
            ],
        )
    },
};

/// The floor a static collider starts as: wide and low.
fn ground() -> Collider2DComponent {
    Collider2DComponent {
        half_extents: [5.0, 0.5],
        ..Default::default()
    }
}

/// Add an object holding `components` at the origin of the 2D world (or
/// where the menu was opened).
fn add(state: &mut LevelEditorState, name: &str, components: Vec<TypedComponent>) -> CommandResult {
    add_object(
        state,
        name,
        ObjectType::Empty,
        Transform::default(),
        components,
    )
}
