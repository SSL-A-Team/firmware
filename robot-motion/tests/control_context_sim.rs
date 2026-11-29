//! Closed-loop host simulation of the control context against an ideal
//! kinematic plant (wheels follow their velocity setpoints).

use ateam_controls::body_control::command::{BodyCommand, ManeuverCommand, PositionCommand};
use ateam_controls::body_control::params::ControllerParams;
use ateam_controls::body_control::{SensorInput, WheelMode, WheelOutput};
use ateam_controls::robot_model::RobotModel;
use ateam_controls::state_estimation::VisionSample;
use ateam_controls::{z_rotation_mat, ControlsError, Vector3f, Vector4f};
use ateam_robot_motion::ControlContext;

const DT: f32 = 1e-3;
const VISION_PERIOD_TICKS: u64 = 16;
const VISION_LAG_TICKS: usize = 60;
const T0_US: u64 = 1_000_000;
const HOST_EPOCH_US: u64 = 1_700_000_000_000_000;

struct Sim {
    controller: Box<ControlContext>,
    model: RobotModel,
    pos: Vector3f,
    vel_local: Vector3f,
    accel_local: Vector3f,
    history: Vec<Vector3f>,
    tick: u64,
    vision_enabled: bool,
}

impl Sim {
    fn new() -> Self {
        Self {
            controller: Box::new(ControlContext::new(DT)),
            model: RobotModel::default(),
            pos: Vector3f::new(0.1, -0.05, 0.3),
            vel_local: Vector3f::zeros(),
            accel_local: Vector3f::zeros(),
            history: Vec::new(),
            tick: 0,
            vision_enabled: true,
        }
    }

    fn step(&mut self, cmd: &BodyCommand) -> WheelOutput {
        let k = self.tick;
        let vision = (self.vision_enabled
            && k % VISION_PERIOD_TICKS == 0
            && self.history.len() > VISION_LAG_TICKS)
            .then(|| VisionSample {
                meas: self.history[self.history.len() - 1 - VISION_LAG_TICKS],
                t_capture_host_us: HOST_EPOCH_US + (k - VISION_LAG_TICKS as u64) * 1000,
            });
        let sensors = SensorInput {
            t_us: T0_US + k * 1000,
            vision,
            wheel_vel: self.model.transform_vel2wheel_local() * self.vel_local,
            wheel_current_applied: Vector4f::zeros(),
            imu_gyro_w: self.vel_local.z,
            imu_accel_x: self.accel_local.x,
            imu_accel_y: self.accel_local.y,
        };
        let out = self.controller.tick(cmd, &sensors);
        let vel_local = match out.mode {
            WheelMode::Drive => self.model.wheel_to_local_vel(&out.vel),
            WheelMode::Brake | WheelMode::Off => Vector3f::zeros(),
        };
        self.accel_local = (vel_local - self.vel_local) / DT;
        self.vel_local = vel_local;
        self.pos += z_rotation_mat(self.pos.z) * self.vel_local * DT;
        self.history.push(self.pos);
        self.tick += 1;
        out
    }

    fn run(&mut self, cmd: &BodyCommand, ticks: u64) -> WheelOutput {
        let mut out = WheelOutput::default();
        for _ in 0..ticks {
            out = self.step(cmd);
            assert_eq!(out.error, None);
        }
        out
    }
}

fn position(x: f32, y: f32, theta: f32) -> BodyCommand {
    BodyCommand {
        maneuver: ManeuverCommand::GlobalPosition(PositionCommand { x, y, theta, ..Default::default() }),
        ..Default::default()
    }
}

#[test]
fn position_move_settles_on_target() {
    let mut sim = Sim::new();
    let out = sim.run(&BodyCommand::default(), 600);
    assert_eq!(out.mode, WheelMode::Off);
    assert!(sim.controller.vision_active(), "vision should seed while stationary");

    sim.run(&position(0.4, 0.2, 1.2), 3000);
    let err = sim.pos - Vector3f::new(0.4, 0.2, 1.2);
    assert!(err.xy().norm() < 0.01, "position error {err:?}");
    assert!(err.z.abs() < 0.02, "heading error {err:?}");
    let est = sim.controller.state_estimate();
    let est_err: Vector3f = est.fixed_rows::<3>(0) - sim.pos;
    assert!(est_err.norm() < 0.01, "estimate {est:?} vs {:?}", sim.pos);
}

#[test]
fn halt_and_vision_loss_brake() {
    let mut sim = Sim::new();
    sim.run(&BodyCommand::default(), 600);
    let mut cmd = position(0.4, 0.0, 0.3);
    assert_eq!(sim.run(&cmd, 200).mode, WheelMode::Drive);

    cmd.halt = true;
    let out = sim.run(&cmd, 10);
    assert_eq!(out.mode, WheelMode::Brake);
    assert!(!sim.controller.telemetry().maneuver_active);

    // Position control needs vision: without it the maneuver is held and braked.
    cmd.halt = false;
    sim.vision_enabled = false;
    let out = sim.run(&cmd, 1000);
    assert!(!sim.controller.vision_active());
    assert_eq!(out.mode, WheelMode::Brake);
}

#[test]
fn invalid_params_are_rejected_unchanged() {
    let mut controller = Box::new(ControlContext::new(DT));
    let mut params = ControllerParams::default();
    params.pos_fb_linear.k = f32::NAN;
    assert_eq!(controller.set_params(params), Err(ControlsError::InvalidInput));
    params.pos_fb_linear.k = 5.0;
    params.wheel_slip_comp = -1.0;
    assert_eq!(controller.set_params(params), Err(ControlsError::InvalidInput));
    assert_eq!(controller.params(), ControllerParams::default());

    assert_eq!(controller.set_ekf_measurement_std([f32::NAN, 0.01]), Err(ControlsError::InvalidInput));
    assert_eq!(controller.set_ekf_process_std([0.001, -1.0, 0.005]), Err(ControlsError::InvalidInput));
    let std = controller.ekf_measurement_std();
    assert!((std[0] - 0.01).abs() < 1e-6 && (std[1] - 0.01).abs() < 1e-6);
}

