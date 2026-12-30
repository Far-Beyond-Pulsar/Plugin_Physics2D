//! What the 2D physics plugin adds to the level editor (the `editor`
//! feature).

use ui_level_editor::LevelEditorState;
use ui_level_editor::commands::{CommandResult, TypedComponent};
use ui_level_editor::extend::{
    CreateEntry, ToolModeRegistration, WorldSettingField, WorldSettingKind, add_object,
};
use ui_level_editor::scene_edit::{ObjectType, Transform};

use crate::collider_mode::ColliderMode;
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

    // Drag handles for colliders and joints, in the mode picker.
    p.add(ToolModeRegistration {
        origin: p.origin(),
        id: "physics2d.colliders",
        order: 18,
        make: || Box::new(ColliderMode),
    });

    let gravity: [(&str, fn() -> String); 2] = [
        ("physics2d.gravity_x", || {
            rust_i18n::t!("Physics2D.Settings.GravityX").into_owned()
        }),
        ("physics2d.gravity_y", || {
            rust_i18n::t!("Physics2D.Settings.GravityY").into_owned()
        }),
    ];
    for (axis, (id, label)) in gravity.into_iter().enumerate() {
        p.add(WorldSettingField {
            origin: p.origin(),
            id,
            section: "Physics 2D",
            section_title: || rust_i18n::t!("Physics2D.Settings.Section").into_owned(),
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
    label: || rust_i18n::t!("Physics2D.Create.StaticCollider").into_owned(),
    order: 520,
    create: |state| add(state, "Ground 2D", vec![TypedComponent::new(ground())]),
};
const ENTRY_BOX: Entry = Entry {
    id: "physics2d.body",
    label: || rust_i18n::t!("Physics2D.Create.Box").into_owned(),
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
    label: || rust_i18n::t!("Physics2D.Create.Trigger").into_owned(),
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
    label: || rust_i18n::t!("Physics2D.Create.Character").into_owned(),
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
