use bevy::camera_controller::pan_orbit_camera::controller::component::PanOrbitCamera;
use bevy::{
  camera_controller::pan_orbit_camera::prelude::*,
  prelude::*,
};
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseMotion};
use std::f32::consts::FRAC_PI_2;

pub const DEFAULT_FOV: f32 = std::f32::consts::FRAC_PI_4;
const PITCH_LIMIT: f32 = FRAC_PI_2 - 0.01;
const REANCHOR_DISTANCE: f32 = 6.0;

#[derive(Component)]
#[require(Camera3d, PanOrbitCamera)]
struct MainCamera;

#[derive(States, Default, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CameraMode {
    #[default]
    PanOrbit,
    FreeFly,
}

pub fn main_camera_plugin(app: &mut App){
    app
    .init_state::<CameraMode>()
    .add_plugins(DefaultPanOrbitCameraPlugins)
    .add_systems(
        Startup, (
            spawn_camera,
        )
    )
    .add_systems(Update, drive_pan_orbit_input);
}

fn spawn_camera(mut commands: Commands){
    let mut projection = PerspectiveProjection::default();
    projection.fov = DEFAULT_FOV;

    commands.spawn((
        MainCamera,
        Projection::Perspective(projection),
        Transform::from_xyz(-10., 0., 8.).looking_at(Vec3::ZERO, Vec3::Z),
    ));
}

fn drive_pan_orbit_input(
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mouse_motion: Res<AccumulatedMouseMotion>,
    mouse_scroll: Res<AccumulatedMouseScroll>,
    mut orbit_cams: Query<&mut PanOrbitCamera, With<MainCamera>>,
) {
    let left_held = mouse_buttons.pressed(MouseButton::Left);
    let right_held = mouse_buttons.pressed(MouseButton::Right);
    let scrolling = mouse_scroll.delta.y.abs() > 1e-4;

    for mut orbit in &mut orbit_cams {
        if mouse_buttons.just_pressed(MouseButton::Left) {
            orbit.start_orbit(None);
        } else if mouse_buttons.just_pressed(MouseButton::Right) {
            orbit.start_pan(None);
        } else if scrolling && !left_held && !right_held {
            orbit.start_zoom(None);
        }

        if scrolling {
            orbit.send_zoom_input(mouse_scroll.delta.y);
        }

        if (left_held || right_held) && mouse_motion.delta != Vec2::ZERO {
            orbit.send_screenspace_input(mouse_motion.delta);
        }

        if (mouse_buttons.just_released(MouseButton::Left) && !right_held)
            || (mouse_buttons.just_released(MouseButton::Right) && !left_held)
            || (!left_held && !right_held && !scrolling)
        {
            orbit.end_move();
        }
    }
}