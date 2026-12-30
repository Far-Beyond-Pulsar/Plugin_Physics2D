//! What a frame of the 2D simulation costs with many bodies at rest and awake,
//! through the system a game runs: reading the World, the step, and writing
//! the transforms back.
//!
//! cargo test --release -p physics2d_plugin what_bodies_cost -- --ignored --nocapture

use std::time::Instant;

use pulsar_events::EventHub;
use pulsar_scenedb::World;
use pulsar_world_registry::{ComponentRuntimeState, tick_live_components};

use crate::components::*;
use crate::sim::tests::{attach, object};

#[test]
#[ignore = "benchmark"]
fn what_bodies_cost() {
    for count in [100usize, 500, 2000] {
        let mut world = World::new();
        let (mut state, hub) = (ComponentRuntimeState::default(), EventHub::new());
        let ground = object(&mut world, 0.0, 0.0);
        let floor = Collider2DComponent {
            half_extents: [200.0, 0.5],
            ..Default::default()
        };
        attach(&mut world, ground, COLLIDER_2D_CLASS_NAME, floor);
        // Columns of five boxes, apart from each other.
        for i in 0..count {
            let (column, row) = (i / 5, i % 5);
            let x = column as f64 * 1.5 - 150.0;
            let body = object(&mut world, x, 1.0 + row as f64 * 1.01);
            attach(
                &mut world,
                body,
                COLLIDER_2D_CLASS_NAME,
                Collider2DComponent::default(),
            );
            attach(
                &mut world,
                body,
                RIGID_BODY_2D_CLASS_NAME,
                RigidBody2DComponent::default(),
            );
        }
        let mut tick = |world: &mut World| {
            let start = Instant::now();
            tick_live_components(world, &hub, 1.0 / 60.0, 1, &mut state);
            start.elapsed().as_secs_f64() * 1e3
        };
        let median = |mut times: Vec<f64>| {
            times.sort_by(f64::total_cmp);
            times[times.len() / 2]
        };
        tick(&mut world);
        // Falling and settling, then asleep.
        let moving = median((0..60).map(|_| tick(&mut world)).collect());
        for _ in 0..600 {
            tick(&mut world);
        }
        let rest = median((0..300).map(|_| tick(&mut world)).collect());
        println!("STEP2D {count} bodies: {moving:.4} ms settling, {rest:.4} ms at rest");
    }
}
