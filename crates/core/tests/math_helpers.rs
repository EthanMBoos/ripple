//! Math helpers available to student plugins in downstream Rust crates.
use ripple_core::{EulerAngles, Quaternion, Vec3};

#[test]
fn construct_attitude_and_rotate_a_body_vector() {
    let attitude = Quaternion::from_euler(EulerAngles {
        yaw_world_from_body_rad: std::f64::consts::FRAC_PI_2,
        ..EulerAngles::default()
    });
    let world = attitude.rotate_body_to_world(Vec3::new(1.0, 0.0, 0.0));
    assert!((world - Vec3::new(0.0, 1.0, 0.0)).norm() < 1e-12);
}
