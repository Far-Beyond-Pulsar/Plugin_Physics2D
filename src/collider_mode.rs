//! The "2D Colliders" tool mode: drag handles for the selected object's
//! `Collider2DComponent` and `Joint2DComponent`, in the front view. A drag
//! shows as it goes and is one undo step on release; with the secondary
//! modifier (Ctrl, or Cmd on macOS), a click on a polygon or chain corner
//! removes it. Away from a handle the pointer does what it does in Level Edit.

use engine_backend::scene::SceneWorldExt;
use pulsar_scenedb::{Component, Entity, World};
use pulsar_world_registry::pulsar_scene_model::Transform;
use pulsar_world_registry::pulsar_scene_model::attachments;
use ui_level_editor::commands::{CommandResult, SceneCommand, execute_command};
use ui_level_editor::extend::ExtensionCommand;
use ui_level_editor::scene_edit::{components, objects};
use ui_level_editor::tool_modes::EditorCommand;
use ui_level_editor::{
    LevelEditorState, OverlayDepth, OverlayLine, OverlayPoint, PointerKind, StatusReadout,
    ToolMode, ToolModeContext, ToolModeId, ToolOverlay, ToolPointerEvent, ToolPointerResult,
};

use crate::components::*;
use crate::handles::{self, Handle, Pose2D, Writes};

pub(crate) const COLLIDER_MODE: ToolModeId = ToolModeId("physics2d.colliders");

/// How near the pointer must be to a handle, in pixels.
const GRAB_PIXELS: f64 = 9.0;
const HANDLE_COLOR: [f32; 4] = [1.0, 0.72, 0.16, 1.0];
const MIDPOINT_COLOR: [f32; 4] = [1.0, 0.72, 0.16, 0.55];
const JOINT_COLOR: [f32; 4] = [0.95, 0.35, 0.35, 1.0];

/// The component a handle belongs to.
#[derive(Clone, Debug, PartialEq)]
struct Target {
    object_id: String,
    /// The component's index in its object's list.
    index: usize,
    class: &'static str,
}

/// A handle of the selection, where it is in the world.
struct Placed {
    target: Target,
    handle: Handle,
    at: [f64; 3],
}

/// A drag under way: what it found, so it can be computed afresh from the
/// pointer and put back.
#[derive(Clone)]
pub(crate) struct Drag {
    target: Target,
    handle: Handle,
    pose: Pose2D,
    /// The collider as the drag found it (`None`: a joint's handle).
    collider: Option<Collider2DComponent>,
    /// The properties the drag writes, with their values before it.
    before: Writes,
    after: Writes,
}

/// The mode's state.
#[derive(Clone, Default)]
pub(crate) struct ColliderTool {
    drag: Option<Drag>,
}

ui_level_editor::plugin_state!(ColliderTool);

fn components_of<T: Component>(
    world: &World,
    owner: Entity,
) -> impl Iterator<Item = (usize, &T)> + '_ {
    attachments::instances(world, owner)
        .iter()
        .enumerate()
        .filter_map(|(index, &instance)| Some((index, world.get::<T>(instance)?)))
        .collect::<Vec<_>>()
        .into_iter()
}

fn pose_of(world: &World, owner: Entity) -> Option<(Pose2D, f64)> {
    let t = world.get::<Transform>(owner)?.load();
    let pose = Pose2D {
        position: [t.position[0], t.position[1]],
        roll: t.rotation[2],
    };
    Some((pose, t.position[2]))
}

/// The handles of the selected object; none while it is locked or hidden.
fn selected_handles(state: &LevelEditorState) -> Vec<Placed> {
    let mut placed = Vec::new();
    let Some(object_id) = state.scene.selected_object() else {
        return placed;
    };
    let world = state.scene.world();
    let Some(owner) = world.entity_for(&object_id) else {
        return placed;
    };
    if objects::get_object_visibility(&world, &object_id)
        .is_some_and(|(visible, locked)| !visible || locked)
    {
        return placed;
    }
    let Some((pose, z)) = pose_of(&world, owner) else {
        return placed;
    };
    let mut push = |index, class, handle, [x, y]: [f64; 2]| {
        placed.push(Placed {
            target: Target {
                object_id: object_id.clone(),
                index,
                class,
            },
            handle,
            at: [x, y, z],
        });
    };
    for (index, joint) in components_of::<Joint2DComponent>(&world, owner) {
        push(
            index,
            JOINT_2D_CLASS_NAME,
            Handle::Anchor,
            pose.to_world(joint.anchor),
        );
        if !joint.auto_connected_anchor && joint.connected_object.is_empty() {
            let [x, y] = joint.connected_anchor.map(f64::from);
            push(index, JOINT_2D_CLASS_NAME, Handle::ConnectedAnchor, [x, y]);
        }
    }
    for (index, collider) in components_of::<Collider2DComponent>(&world, owner) {
        for (handle, local) in handles::collider_handles(collider) {
            push(index, COLLIDER_2D_CLASS_NAME, handle, pose.to_world(local));
        }
    }
    placed
}

/// The world point under the pointer and the world size of a pixel, in a view
/// looking straight at the 2D plane; `None` in any other view.
fn pointer_world(event: &ToolPointerEvent, ctx: &ToolModeContext) -> Option<([f64; 2], f64)> {
    let half_height = f64::from(ctx.state.editor.view_ortho_half_height?);
    if ctx.camera.yaw.abs() > 1e-3 || ctx.camera.pitch.abs() > 1e-3 {
        return None;
    }
    let (width, height) = (
        f64::from(ctx.viewport.width),
        f64::from(ctx.viewport.height),
    );
    if !(width > 0.0 && height > 0.0) {
        return None;
    }
    let half_width = half_height * width / height;
    let at = [
        ctx.camera.position[0] + (f64::from(event.norm_x) * 2.0 - 1.0) * half_width,
        ctx.camera.position[1] + (1.0 - f64::from(event.norm_y) * 2.0) * half_height,
    ];
    Some((at, 2.0 * half_height / height))
}

/// The handle under the pointer: the nearest within reach, a corner or side
/// before a midpoint.
fn grabbed(state: &LevelEditorState, at: [f64; 2], pixel: f64) -> Option<Placed> {
    let reach = GRAB_PIXELS * pixel;
    selected_handles(state)
        .into_iter()
        .filter_map(|p| {
            let distance = (p.at[0] - at[0]).hypot(p.at[1] - at[1]);
            (distance <= reach).then_some((p, distance))
        })
        .min_by(|(a, x), (b, y)| {
            let middle = |p: &Placed| matches!(p.handle, Handle::Midpoint(_));
            middle(a).cmp(&middle(b)).then(x.total_cmp(y))
        })
        .map(|(p, _)| p)
}

/// Write `writes` to the component, without an undo step.
fn write(state: &mut LevelEditorState, target: &Target, writes: &Writes) -> bool {
    let mut written = false;
    {
        let mut world = state.scene.world_mut();
        for (property, value) in writes {
            written |= components::update_live_component_property(
                &mut world,
                &target.object_id,
                target.class,
                target.index,
                property,
                value.boxed(),
            )
            .is_ok();
        }
    }
    if written {
        state.scene.bump_revision(true);
    }
    written
}

/// The values the properties `writes` changes hold now.
fn current(state: &LevelEditorState, target: &Target, writes: &Writes) -> Writes {
    let world = state.scene.world();
    let Some(owner) = world.entity_for(&target.object_id) else {
        return Vec::new();
    };
    let Some(&instance) = attachments::instances(&world, owner).get(target.index) else {
        return Vec::new();
    };
    let collider = world.get::<Collider2DComponent>(instance);
    let joint = world.get::<Joint2DComponent>(instance);
    writes
        .iter()
        .filter_map(|(property, _)| {
            use handles::Value;
            let value = match *property {
                "half_extents" => Value::Pair(collider?.half_extents),
                "offset" => Value::Pair(collider?.offset),
                "radius" => Value::Number(collider?.radius),
                "half_height" => Value::Number(collider?.half_height),
                "points" => Value::Points(collider?.points.clone()),
                "anchor" => Value::Pair(joint?.anchor),
                "connected_anchor" => Value::Pair(joint?.connected_anchor),
                _ => return None,
            };
            Some((*property, value))
        })
        .collect()
}

/// A finished drag as one undo step.
struct EditShape {
    target: Target,
    writes: Writes,
}

impl ExtensionCommand for EditShape {
    fn label(&self) -> String {
        rust_i18n::t!("Physics2D.Colliders.Edit").to_string()
    }

    fn scope(&self, _world: &World) -> Vec<String> {
        vec![self.target.object_id.clone()]
    }

    fn apply(self: Box<Self>, state: &mut LevelEditorState) -> CommandResult {
        if write(state, &self.target, &self.writes) {
            CommandResult::ok(vec![self.target.object_id])
        } else {
            CommandResult::noop("The component could not be changed")
        }
    }

    fn describe(&self) -> String {
        format!("EditShape({:?})", self.target)
    }
}

/// Keep what a drag showed: put the values it found back, then write the new
/// ones as a command, so undo returns to them.
fn commit(state: &mut LevelEditorState, target: Target, before: &Writes, after: Writes) {
    if after.is_empty() || *before == after {
        return;
    }
    write(state, &target, before);
    execute_command(
        state,
        SceneCommand::Extension(Box::new(EditShape {
            target,
            writes: after,
        })),
    );
}

fn finish(state: &mut LevelEditorState) {
    if let Some(drag) = state.editor.plugins.get_mut::<ColliderTool>().drag.take() {
        commit(state, drag.target, &drag.before, drag.after);
    }
}

fn cancel(state: &mut LevelEditorState) -> bool {
    let Some(drag) = state.editor.plugins.get_mut::<ColliderTool>().drag.take() else {
        return false;
    };
    write(state, &drag.target, &drag.before);
    true
}

fn press(event: &ToolPointerEvent, ctx: &mut ToolModeContext) -> ToolPointerResult {
    // A release that never came.
    finish(ctx.state);
    let mods = event.holding_mods;
    if ctx.state.play.pie.active || mods.alt || mods.shift {
        return ToolPointerResult::PassThrough;
    }
    let Some((at, pixel)) = pointer_world(event, ctx) else {
        return ToolPointerResult::PassThrough;
    };
    let Some(placed) = grabbed(ctx.state, at, pixel) else {
        return ToolPointerResult::PassThrough;
    };
    let (collider, pose) = {
        let world = ctx.state.scene.world();
        let Some(owner) = world.entity_for(&placed.target.object_id) else {
            return ToolPointerResult::PassThrough;
        };
        let collider = attachments::instances(&world, owner)
            .get(placed.target.index)
            .and_then(|&instance| world.get::<Collider2DComponent>(instance).cloned());
        let Some((pose, _)) = pose_of(&world, owner) else {
            return ToolPointerResult::PassThrough;
        };
        (collider, pose)
    };
    if mods.secondary() {
        if let Some(after) = collider
            .as_ref()
            .and_then(|c| handles::remove_point(c, placed.handle))
        {
            let before = current(ctx.state, &placed.target, &after);
            commit(ctx.state, placed.target, &before, after);
        }
        return ToolPointerResult::Consumed;
    }
    ctx.state.editor.plugins.get_mut::<ColliderTool>().drag = Some(Drag {
        target: placed.target,
        handle: placed.handle,
        pose,
        collider,
        before: Vec::new(),
        after: Vec::new(),
    });
    ToolPointerResult::Consumed
}

fn follow(event: &ToolPointerEvent, ctx: &mut ToolModeContext) -> ToolPointerResult {
    let Some(mut drag) = ctx
        .state
        .editor
        .plugins
        .get_or_default::<ColliderTool>()
        .drag
    else {
        return ToolPointerResult::PassThrough;
    };
    let Some((at, _)) = pointer_world(event, ctx) else {
        return ToolPointerResult::Consumed;
    };
    let after = match (&drag.collider, drag.handle) {
        (_, Handle::ConnectedAnchor) => {
            handles::drag_joint(drag.handle, [at[0] as f32, at[1] as f32])
        }
        (_, Handle::Anchor) => handles::drag_joint(drag.handle, drag.pose.to_local(at)),
        (Some(collider), handle) => {
            handles::drag_collider(collider, handle, drag.pose.to_local(at))
        }
        (None, _) => Vec::new(),
    };
    // The first move notes what there was to put back.
    if drag.before.is_empty() {
        drag.before = current(ctx.state, &drag.target, &after);
    }
    write(ctx.state, &drag.target, &after);
    drag.after = after;
    ctx.state.editor.plugins.get_mut::<ColliderTool>().drag = Some(drag);
    ToolPointerResult::Consumed
}

#[derive(Clone, Copy, Default)]
pub(crate) struct ColliderMode;

impl ToolMode for ColliderMode {
    fn id(&self) -> ToolModeId {
        COLLIDER_MODE
    }

    // Not in the picker: it works on the selection in Level Edit.
    fn listed(&self) -> bool {
        false
    }

    fn applies_to_selection(&self, state: &LevelEditorState) -> bool {
        !selected_handles(state).is_empty()
    }

    fn label(&self) -> String {
        rust_i18n::t!("Physics2D.Colliders.Mode").to_string()
    }

    fn icon(&self) -> ui::IconName {
        ui::IconName::FrameSelect
    }

    fn description(&self) -> String {
        rust_i18n::t!("Physics2D.Colliders.Description").to_string()
    }

    fn on_mode_entered(&mut self, _: &mut ToolModeContext) {}

    fn on_mode_exited(&mut self, ctx: &mut ToolModeContext) {
        cancel(ctx.state);
    }

    fn status(&self, _: &ToolModeContext) -> Option<StatusReadout> {
        Some(StatusReadout {
            text: rust_i18n::t!("Physics2D.Colliders.Hint").to_string(),
            tooltip: None,
        })
    }

    fn overlay(&self, state: &LevelEditorState) -> ToolOverlay {
        let mut overlay = ToolOverlay::default();
        for placed in selected_handles(state) {
            let (color, size) = match placed.handle {
                Handle::Midpoint(_) => (MIDPOINT_COLOR, 6.0),
                Handle::Anchor | Handle::ConnectedAnchor => (JOINT_COLOR, 10.0),
                _ => (HANDLE_COLOR, 9.0),
            };
            // A joint to the world: a line from the body's anchor to it.
            if placed.handle == Handle::ConnectedAnchor
                && let Some(anchor) = overlay.points.last()
            {
                overlay.lines.push(OverlayLine {
                    from: anchor.position,
                    to: placed.at,
                    color: JOINT_COLOR,
                    width: 1.0,
                    depth: OverlayDepth::OnTop,
                });
            }
            overlay.points.push(OverlayPoint {
                position: placed.at,
                color,
                size,
                depth: OverlayDepth::OnTop,
            });
        }
        overlay
    }

    fn on_pointer(
        &mut self,
        event: &ToolPointerEvent,
        ctx: &mut ToolModeContext,
    ) -> ToolPointerResult {
        let left = event.button == Some(gpui::MouseButton::Left);
        match event.kind {
            PointerKind::Down if left => press(event, ctx),
            PointerKind::Drag => follow(event, ctx),
            PointerKind::Up if left => {
                if ctx
                    .state
                    .editor
                    .plugins
                    .get_or_default::<ColliderTool>()
                    .drag
                    .is_none()
                {
                    return ToolPointerResult::PassThrough;
                }
                finish(ctx.state);
                ToolPointerResult::Consumed
            }
            _ => ToolPointerResult::PassThrough,
        }
    }

    fn on_command(&mut self, command: EditorCommand, ctx: &mut ToolModeContext) -> bool {
        command == EditorCommand::Cancel && cancel(ctx.state)
    }

    fn clone_box(&self) -> Box<dyn ToolMode> {
        Box::new(*self)
    }
}
