pub mod main_camera;
pub mod scene;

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