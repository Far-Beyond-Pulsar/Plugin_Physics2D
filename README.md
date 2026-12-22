# Plugin_Physics2D

2D rigid bodies and colliders (Rapier 2D) for sprite worlds: their components and the simulation that moves the object's transform.

`pulsar.physics2d` ("Physics 2D") is a plugin of
[Pulsar-Native](https://github.com/Far-Beyond-Pulsar/Pulsar-Native), the engine and editor that renders with
[Helio](https://github.com/Far-Beyond-Pulsar/Helio). Pulsar-Native vendors this repository as a git submodule
at `plugins/vendor/physics2d`; it builds only inside a Pulsar-Native checkout.

## What it owns

| Crate | Path | What |
|---|---|---|
| `physics2d_plugin` | `./` (`src/`) | The plugin's root crate and its only crate: `RigidBody2DComponent` and `Collider2DComponent` (`components.rs`; also `Joint2DComponent`, `joints.rs`), the per-session Rapier 2D world and the `pulsar.physics2d.step` system (`sim.rs`); `build` in `lib.rs` registers them |

- It owns **no render pass**: the step writes the object's `Transform` X, Y and roll, which the sprites plugin's rows already read. Z is never touched.
- **Requires**: nothing. A project enables or disables it in its `Pulsar.toml` (`[plugins]`).
- The editor gets four Create menu entries (static collider, physics box, trigger area, character), the colliders drawn as outlines in the viewport, and World Settings fields for gravity (`gravity2d_x`, `gravity2d_y`).
- Collider shapes: box, circle, capsule, convex polygon and chain (an open line, for terrain). A collider may sit at an `offset` from its object, turned with it; the object's scale changes neither shape nor offset.
- Collision layers: the project names them and lists the pairs that do not touch (Project Settings, "Physics 2D"); a collider names its `layer`.
- Kinematic bodies follow the object's transform (moving platforms, doors).
- A `Character2DComponent` rides platforms (kinematic bodies, and bodies a joint holds): it walks relative to what it stands on and keeps that speed when it jumps or walks off.
- Blueprint events on `Collider2DComponent`: `collision_enter`/`exit` and, when either side is a sensor, `trigger_enter`/`exit` (namespace `physics2d`).
- `Joint2DComponent` joins a body to another object's (by name) or the world: pin, weld, slider, spring and rope. A pin or slider can have a motor (speed and most torque or force, which Blueprints may change during play), and breaks over `break_force` or `break_torque` (zero: never), which sends `joint_broken`.
- See `.agents/2D_PLAN.md` in Pulsar-Native.

## Building and testing

From a Pulsar-Native checkout: `cargo check -p physics2d_plugin --tests`.

## License

[MPL-2.0](LICENSE).
