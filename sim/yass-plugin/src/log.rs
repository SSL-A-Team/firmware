//! Per-robot logs: a 1 kHz CSV of the controller and the simulated robot, and
//! controller stage captures in the control board's `hf-capture-stages` format
//! (same signals and quantization as `control_task.rs`), one file per
//! continuous tracking segment, for `controls/analysis/hf_stage_check.py`.

use crate::core::{BodyState, RobotCore, TickOutput};
use ateam_robot_motion::drive::DriveMode;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

/// Signals per sample of the control board's stage capture set.
const STAGE_SIGNALS: usize = 59;
/// Tracking segments shorter than this (ticks) are not written as captures.
const MIN_CAPTURE_TICKS: usize = 50;

fn q(v: f32, scale: f32) -> i16 {
    (v * scale).clamp(i16::MIN as f32, i16::MAX as f32) as i16
}

pub struct RobotLog {
    dir: PathBuf,
    prefix: String,
    csv: BufWriter<File>,
    capture: Vec<[i16; STAGE_SIGNALS]>,
    captures_written: usize,
}

const CSV_HEADER: &str = "t_us,tick,drive,body_control_mode,\
x,y,th,vx_local,vy_local,vw,\
est_x,est_y,est_th,est_vx,est_vy,est_vw,\
ref_x,ref_y,ref_th,ref_vx,ref_vy,ref_vw,ref_ax,ref_ay,ref_aw,\
vu_x,vu_y,vu_w,au_x,au_y,au_w,\
wset0,wset1,wset2,wset3,iff0,iff1,iff2,iff3,\
wmeas0,wmeas1,wmeas2,wmeas3,iapp0,iapp1,iapp2,iapp3,\
vision_active,vision_update,torque_limited,\
sim_ax_local,sim_ay_local,sim_aw,plant_ax_local,plant_ay_local,plant_aw";

impl RobotLog {
    pub fn new(dir: &Path, id: u8, blue: bool) -> std::io::Result<Self> {
        std::fs::create_dir_all(dir)?;
        let prefix = format!("{}{id}", if blue { "blue" } else { "yellow" });
        let mut csv = BufWriter::new(File::create(dir.join(format!("{prefix}.csv")))?);
        writeln!(csv, "{CSV_HEADER}")?;
        Ok(Self { dir: dir.to_path_buf(), prefix, csv, capture: Vec::new(), captures_written: 0 })
    }

    pub fn record(&mut self, t_us: u64, body: &BodyState, core: &RobotCore, out: &TickOutput) {
        let (tick, cmd, controller, motors) =
            (core.tick(), core.last_command(), core.controller(), core.motors());
        let debug = controller.get_control_debug_telem();
        let controller = &controller.controller;
        let ctx = &controller.control_context;
        let est = ctx.state_estimate;
        let tr = ctx.tracking_debug;
        let od = controller.output_debug;
        let (vu, au) = (controller.body_vel_out, controller.body_accel_out);

        let mut row: Vec<String> = vec![
            t_us.to_string(),
            tick.to_string(),
            (out.drive as u8).to_string(),
            cmd.body_control_mode.to_string(),
        ];
        let mut push = |vals: &[f32]| row.extend(vals.iter().map(|v| format!("{v:.6}")));
        push(body.pose.as_slice());
        push(body.vel_local.as_slice());
        push(est.as_slice());
        push(tr.ref_state.as_slice());
        push(tr.ref_accel.as_slice());
        push(vu.as_slice());
        push(au.as_slice());
        push(out.wheel_vel_cmd.as_slice());
        push(out.wheel_ff_ma.as_slice());
        push(out.wheel_vel_meas.as_slice());
        push(out.wheel_current.as_slice());
        row.push((ctx.vision_active() as u8).to_string());
        row.push(debug.vision_update().to_string());
        row.push((motors.iter().any(|m| m.torque_limited()) as u8).to_string());
        // Acceleration the simulator reports for the body (this tick's input) and the
        // acceleration the plant asks the simulator to apply (this tick's output).
        row.extend(body.accel_local.iter().chain(out.accel_local.iter()).map(|v| format!("{v:.6}")));
        let _ = writeln!(self.csv, "{}", row.join(","));

        if out.drive != DriveMode::Track {
            self.flush_capture();
            return;
        }
        let r = tr.ref_state;
        let ra = tr.ref_accel;
        let (ws, wm, wk, it, iff) =
            (out.wheel_vel_cmd, out.wheel_vel_meas, od.wheel_vel_kinematic, od.wheel_current_target, out.wheel_ff_ma);
        let (fa, ff, vt) = (od.ff_accel, od.ff_friction, od.vel_track);
        let ew = libm::remainderf(r[2] - est[2], core::f32::consts::TAU);
        self.capture.push([
            tick as i16,
            q(r[0], 1e3), q(r[1], 1e3), q(r[2], 1e3),
            q(r[0] - est[0], 1e5), q(r[1] - est[1], 1e5), q(ew, 1e5),
            q(r[3], 1e3), q(r[4], 1e3), q(r[5], 1e3),
            q(ra.x, 1e3), q(ra.y, 1e3), q(ra.z, 1e2),
            q(est[5], 1e3),
            q(tr.scale_xy, 1e4), q(tr.scale_w, 1e4),
            q(tr.p_xy_local.x, 1e3), q(tr.p_xy_local.y, 1e3), q(tr.p_w, 1e3), q(tr.rate_fb_w, 1e3),
            q(vt.x, 1e3), q(vt.y, 1e3), q(vt.z, 1e3),
            q(vu.x, 1e3), q(vu.y, 1e3), q(vu.z, 1e3),
            q(au.x, 1e3), q(au.y, 1e3), q(au.z, 1e2),
            q(fa.x, 1e3), q(fa.y, 1e3), q(fa.z, 1e2),
            q(ff.x, 1e3), q(ff.y, 1e3), q(ff.z, 1e2),
            q(wk.x, 100.0), q(wk.y, 100.0), q(wk.z, 100.0), q(wk.w, 100.0),
            q(ws.x, 100.0), q(ws.y, 100.0), q(ws.z, 100.0), q(ws.w, 100.0),
            q(it.x, 1e3), q(it.y, 1e3), q(it.z, 1e3), q(it.w, 1e3),
            iff.x as i16, iff.y as i16, iff.z as i16, iff.w as i16,
            q(wm.x, 100.0), q(wm.y, 100.0), q(wm.z, 100.0), q(wm.w, 100.0),
            motors[0].current_setpoint_ma(),
            motors[1].current_setpoint_ma(),
            motors[2].current_setpoint_ma(),
            motors[3].current_setpoint_ma(),
        ]);
    }

    /// Write the current tracking segment as an HFCAP stage capture.
    fn flush_capture(&mut self) {
        if self.capture.len() >= MIN_CAPTURE_TICKS {
            let path = self
                .dir
                .join(format!("{}_hfcap_stages_{:03}.log", self.prefix, self.captures_written));
            if let Err(e) = write_capture(&path, &self.capture) {
                eprintln!("ateam_firmware: cannot write {path:?}: {e}");
            }
            self.captures_written += 1;
        }
        self.capture.clear();
    }
}

fn write_capture(path: &Path, samples: &[[i16; STAGE_SIGNALS]]) -> std::io::Result<()> {
    let mut f = BufWriter::new(File::create(path)?);
    writeln!(f, "INFO HFCAP_SET stages")?;
    for (i, s) in samples.iter().enumerate() {
        let vals: Vec<String> = s.iter().map(|v| v.to_string()).collect();
        writeln!(f, "INFO HFCAP {i} [{}]", vals.join(", "))?;
    }
    f.flush()
}

impl Drop for RobotLog {
    fn drop(&mut self) {
        self.flush_capture();
        let _ = self.csv.flush();
    }
}
