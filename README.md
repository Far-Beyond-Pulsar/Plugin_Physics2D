# Physics 2D

Physics for sprite worlds: rigid bodies, colliders, joints, trigger areas and a character controller (Rapier 2D).

## Getting started

1. Open your project in the Pulsar editor.
2. In the Files drawer, create a **Pulsar 2D Level** and open it.
3. From the level editor's Create menu, add a **2D Static Collider** for the ground and a **2D Physics Box** above it.
4. Play the level. The box falls and rests on the ground.

## What you need

- [Pulsar-Native](https://github.com/Far-Beyond-Pulsar/Pulsar-Native). The plugin comes with its source (`plugins/vendor/physics2d`), so there is nothing else to download. It is on by default. To turn it off for a project, add `"pulsar.physics2d" = false` under `[plugins]` in the project's `Pulsar.toml`.

## What you can do

- The editor gets four Create menu entries (static collider, physics box, trigger area, character), the colliders drawn as outlines in the viewport, and World Settings fields for gravity (`gravity2d_x`, `gravity2d_y`).
- Collider shapes: box, circle, capsule, convex polygon and chain (an open line, for terrain). A collider may sit at an `offset` from its object, turned with it; the object's scale changes neither shape nor offset.
- Collision layers: the project names them and lists the pairs that do not touch (Project Settings, "Physics 2D"); a collider names its `layer`.
- Kinematic bodies follow the object's transform (moving platforms, doors).
- A `Character2DComponent` rides platforms (kinematic bodies, and bodies a joint holds): it walks relative to what it stands on and keeps that speed when it jumps or walks off.
- Blueprint events on `Collider2DComponent`: `collision_enter`/`exit` and, when either side is a sensor, `trigger_enter`/`exit` (namespace `physics2d`).
- `Joint2DComponent` joins a body to another object's (by name) or the world: pin, weld, slider, spring and rope. A pin or slider can have a motor (speed and most torque or force, which Blueprints may change during play), and breaks over `break_force` or `break_torque` (zero: never), which sends `joint_broken`.

## For developers

Pulsar-Native vendors this repository as a git submodule at `plugins/vendor/physics2d`. It builds only inside a Pulsar-Native checkout.

| Crate | Path | What |
|---|---|---|
| `physics2d_plugin` | `./` (`src/`) | The plugin's root crate and its only crate: `RigidBody2DComponent` and `Collider2DComponent` (`components.rs`; also `Joint2DComponent`, `joints.rs`), the per-session Rapier 2D world and the `pulsar.physics2d.step` system (`sim.rs`); `build` in `lib.rs` registers them |

- It owns **no render pass**: the step writes the object's `Transform` X, Y and roll, which the sprites plugin's rows already read. Z is never touched.
- See `.agents/2D_PLAN.md` in Pulsar-Native.

### Building and testing

From a Pulsar-Native checkout: `cargo check -p physics2d_plugin --tests`.

### License

[MPL-2.0](LICENSE).
