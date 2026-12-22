//! What the 2D physics plugin adds to the level editor (the `editor`
//! feature).

use ui_level_editor::extend::{WorldSettingField, WorldSettingKind};

use crate::sim::{GRAVITY, GRAVITY_KEYS};

/// Everything the plugin registers for the editor.
pub(crate) fn build(p: &mut pulsar_plugins::PluginBuilder) {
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
