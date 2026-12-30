//! Collision layers: the project names them and lists the pairs that do not
//! touch (`project.physics2d`); a collider names the layer it is on.
//!
//! Without settings there is only `Default` and everything collides. A layer's
//! place in the list is its bit in Rapier's 32-bit groups.

use engine_state::settings::{ConfigManager, FieldType, NS_PROJECT, NamespaceSchema, SchemaEntry};
use rapier2d::prelude::{Group, InteractionGroups, InteractionTestMode};

/// The project settings owner.
pub(crate) const OWNER: &str = "physics2d";
const NAMES: &str = "layers";
const IGNORED: &str = "ignored_layer_pairs";

/// The layer of a collider that names none.
pub const DEFAULT_LAYER: &str = "Default";
/// Rapier's groups are 32-bit masks.
const MAX_LAYERS: usize = 32;

/// The project's layers, resolved.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Layers {
    names: Vec<String>,
    /// Each layer's filter bits.
    filters: Vec<u32>,
}

impl Default for Layers {
    fn default() -> Self {
        Self::parse("", "")
    }
}

impl Layers {
    /// `names` is comma-separated (`Default` is always first and need not be
    /// listed); `ignored` is comma-separated `A/B` pairs that do not touch.
    pub(crate) fn parse(names: &str, ignored: &str) -> Self {
        let mut all = vec![DEFAULT_LAYER.to_string()];
        for name in names.split(',').map(str::trim).filter(|n| !n.is_empty()) {
            if all.iter().any(|known| known == name) {
                continue;
            }
            if all.len() == MAX_LAYERS {
                tracing::warn!("physics2d: more than {MAX_LAYERS} layers; `{name}` is left out");
                continue;
            }
            all.push(name.to_string());
        }
        let mut layers = Self {
            filters: vec![u32::MAX; all.len()],
            names: all,
        };
        for pair in ignored.split(',').map(str::trim).filter(|p| !p.is_empty()) {
            let both = pair
                .split_once('/')
                .and_then(|(a, b)| Some((layers.index(a.trim())?, layers.index(b.trim())?)));
            let Some((a, b)) = both else {
                tracing::warn!("physics2d: ignored pair `{pair}` does not name two layers");
                continue;
            };
            layers.filters[a] &= !(1 << b);
            layers.filters[b] &= !(1 << a);
        }
        layers
    }

    /// The project's layers as `config` holds them.
    pub(crate) fn from_config(config: &ConfigManager) -> Self {
        let text = |key: &str| {
            config
                .get(NS_PROJECT, OWNER, key)
                .ok()
                .and_then(|v| v.as_str().ok().map(str::to_owned))
                .unwrap_or_default()
        };
        Self::parse(&text(NAMES), &text(IGNORED))
    }

    fn index(&self, name: &str) -> Option<usize> {
        self.names.iter().position(|known| known == name)
    }

    /// The bits of the layers `names` lists, comma-separated; empty is every
    /// layer. An unknown name is no layer, so a typo finds nothing.
    pub(crate) fn mask(&self, names: &str) -> u32 {
        let mut listed = names
            .split(',')
            .map(str::trim)
            .filter(|n| !n.is_empty())
            .peekable();
        if listed.peek().is_none() {
            return u32::MAX;
        }
        listed.fold(0, |mask, name| match self.index(name) {
            Some(index) => mask | (1 << index),
            None => {
                tracing::warn!("physics2d: no layer `{name}` in the project");
                mask
            }
        })
    }

    /// The groups of a collider on layer `name`; an unknown or empty name is
    /// the default layer.
    pub(crate) fn groups(&self, name: &str) -> InteractionGroups {
        let name = name.trim();
        let index = match self.index(name) {
            Some(index) => index,
            None => {
                if !name.is_empty() {
                    tracing::warn!("physics2d: no layer `{name}` in the project; using Default");
                }
                0
            }
        };
        InteractionGroups::new(
            Group::from_bits_retain(1 << index),
            Group::from_bits_retain(self.filters[index]),
            InteractionTestMode::And,
        )
    }
}

fn text(description: &str, label: &str, placeholder: &str) -> SchemaEntry {
    SchemaEntry::new(description, "")
        .label(label)
        .page("Collision")
        .field_type(FieldType::TextInput {
            placeholder: Some(placeholder.to_string()),
            multiline: false,
        })
}

/// Register the `project.physics2d` settings.
pub(crate) fn register(config: &'static ConfigManager) {
    let schema = NamespaceSchema::new("Physics 2D", "What collides in the 2D world")
        .setting(
            NAMES,
            text(
                "The collision layers 2D colliders can name, comma-separated. `Default` always \
                 exists",
                "Collision Layers",
                "Player, Enemy, Pickup",
            ),
        )
        .setting(
            IGNORED,
            text(
                "Pairs of layers that do not touch each other, comma-separated as A/B",
                "Ignored Layer Pairs",
                "Player/Pickup, Enemy/Enemy",
            ),
        );
    let _ = config.register(NS_PROJECT, OWNER, schema);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layers_touch_unless_their_pair_is_ignored() {
        let layers = Layers::parse(
            "Player, Enemy",
            "Enemy/Enemy, Player / Default, Nope/Player",
        );
        let meet = |a: &str, b: &str| layers.groups(a).test(layers.groups(b));
        assert!(meet("Player", "Enemy") && meet("Player", "Player"));
        assert!(!meet("Enemy", "Enemy"));
        assert!(!meet("Player", "") && !meet("Default", "Player"));
        assert!(meet("Typo", "Enemy"), "an unknown name is Default");
    }

    #[test]
    fn a_query_mask_holds_the_listed_layers() {
        let layers = Layers::parse("Player, Enemy", "");
        assert_eq!(layers.mask(" "), u32::MAX);
        assert_eq!(layers.mask("Player, Enemy"), 0b110);
        assert_eq!(layers.mask("Typo"), 0);
    }

    #[test]
    fn without_settings_everything_touches() {
        let layers = Layers::from_config(Box::leak(Box::new(ConfigManager::new())));
        assert!(layers.groups("").test(layers.groups("Anything")));
    }
}
