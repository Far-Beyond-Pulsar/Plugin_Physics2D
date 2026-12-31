//! Physics 2D (`pulsar.physics2d`): 2D rigid bodies and colliders for sprite
//! worlds. The plugin owns components and a simulation, no render pass: the
//! step writes the object's `Transform` (x, y and roll), which the sprites
//! plugin's rows already read.

pulsar_plugins::installed!("pulsar-plugin.toml", build);

// The level editor UI's text (`locales/`).
#[cfg(feature = "editor")]
rust_i18n::i18n!("locales", fallback = "en");

#[cfg(test)]
mod bench;
mod character;
#[cfg(feature = "editor")]
mod collider_mode;
mod components;
#[cfg(feature = "editor")]
mod editor;
mod events;
#[cfg(any(feature = "editor", test))]
mod handles;
mod joints;
mod layers;
#[cfg(feature = "gpu")]
mod outline;
mod script;
mod shapes;
mod sim;

pub use components::*;
pub use layers::DEFAULT_LAYER;

/// Everything the plugin registers.
pub fn build(p: &mut pulsar_plugins::PluginBuilder) {
    // The property categories, translated where shown (`locales/`).
    #[cfg(feature = "editor")]
    pulsar_plugins::translations!(p);
    use engine_backend::scene::class_spec::ActorTable;
    use engine_backend::scene::{ClassSpec, ComponentsBuilder};
    p.components().class::<RigidBody2DComponent>(ClassSpec {
        systems: &[sim::STEP],
        actor: Some(ActorTable::of_world::<RigidBody2DComponent>()),
        ..ClassSpec::default()
    });
    p.components().class::<Collider2DComponent>(ClassSpec {
        actor: Some(ActorTable::of_world::<Collider2DComponent>()),
        ..ClassSpec::default()
    });
    p.components().class::<Joint2DComponent>(ClassSpec {
        requires: &[RIGID_BODY_2D_CLASS_NAME],
        actor: Some(ActorTable::of_world::<Joint2DComponent>()),
        ..ClassSpec::default()
    });
    p.components().class::<Character2DComponent>(ClassSpec {
        requires: &[RIGID_BODY_2D_CLASS_NAME, COLLIDER_2D_CLASS_NAME],
        ..ClassSpec::default()
    });
    // Copied with the object it holds on to, a joint holds on to the copy.
    p.add(pulsar_world_registry::ObjectReferenceRegistration {
        origin: p.origin(),
        class_name: "Joint2DComponent",
        visit: |value, visit| {
            if let Some(it) = value.downcast_mut::<Joint2DComponent>() {
                visit(&mut it.connected_object);
            }
        },
    });
    // The simulation reports contacts (`BeginOverlap`, `EndOverlap`, `Hit`).
    p.add(
        engine_backend::scene::game_hooks::ContactProducerRegistration {
            origin: p.origin(),
            name: "physics2d.contacts",
        },
    );
    // The `physics2d::` queries of scripts and Blueprints.
    p.add(pulsar_world_registry::ScriptFunctionsRegistration {
        origin: p.origin(),
        namespace: "physics2d",
        functions: script::all,
    });
    // The project's `physics2d` settings (collision layers).
    p.add(pulsar_settings::project::ProjectSettingsRegistration {
        origin: p.origin(),
        name: "physics2d.layers",
        register: layers::register,
    });
    // The colliders' outlines in an editor viewport.
    #[cfg(feature = "gpu")]
    p.add(
        engine_backend::subsystems::render::EditorLinesRegistration {
            origin: p.origin(),
            name: "physics2d.colliders",
            new: outline::new_collider_lines,
        },
    );
    #[cfg(feature = "editor")]
    editor::build(p);
}

#[cfg(feature = "dll")]
plugin_editor_api::export_library_plugin!();

#[cfg(test)]
mod tests {
    #[test]
    fn every_registration_resolves_to_the_plugin() {
        let ours: Vec<_> = pulsar_plugins::contributions()
            .into_iter()
            .filter(|s| s.origin == pulsar_plugins::origin!())
            .collect();
        assert!(ours.iter().any(|s| s.category == "component.class"));
        for s in &ours {
            assert_eq!(
                pulsar_plugins::plugin_of(s.origin).map(|p| p.id.as_str()),
                Some("pulsar.physics2d"),
                "{s:?}"
            );
        }
    }
}
