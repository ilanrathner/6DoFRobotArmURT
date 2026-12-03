use bevy::{
  camera_controller::pan_orbit_camera::prelude::*,
  prelude::*,
  math::DVec3,
};
use crate::pan_orbit_input::CustomInputPlugin;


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
    .add_plugins((
        DefaultPanOrbitCameraPlugins,
        MeshPickingPlugin,
        CustomInputPlugin,
    ))
    .add_systems(
        Startup, (
            spawn_camera,
        )
    );
    
}

fn spawn_camera(mut commands: Commands){
    commands.spawn((
        MainCamera,
        Transform::from_xyz(-10., 0., 8.).looking_at(Vec3::ZERO, Vec3::Z),
        PanOrbitCamera {
            orbit_constraint: OrbitConstraint::Fixed {
                up: DVec3::Z,
                can_pass_tdc: true,
            },
            ..Default::default()
        },
    ));
}

