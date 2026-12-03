pub mod main_camera;
pub mod scene;
mod pan_orbit_input;

use bevy::prelude::*;

pub struct AppPlugin;

impl Plugin for AppPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((
            DefaultPlugins,
            scene::scene_plugin,
            main_camera::main_camera_plugin,
        ));
    }
}