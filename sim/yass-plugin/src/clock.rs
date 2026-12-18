//! Simulation clock: the robot clock runs on simulated time (the sum of the
//! yass frame periods), so the controller's timing stays consistent when yass
//! runs slower than real time. Vision capture timestamps reach the robot on the
//! host's wall clock (yass's vision plugin stamps them with the system time and
//! the radio bridge forwards them); they are mapped to simulated time through
//! the (wall, sim) time of each recent frame.

use std::collections::VecDeque;
use std::time::{SystemTime, UNIX_EPOCH};

/// Frames of history kept for the mapping (s at 1 ms frames).
const HISTORY: usize = 4000;

pub struct SimClock {
    sim_us: u64,
    /// Host clock origin: sim time `t` maps to host time `t + host_origin_us`
    /// (the wall clock at start, so host timestamps look like the real
    /// bridge's Unix times and stay ahead of the robot clock).
    host_origin_us: u64,
    /// (wall Unix us, sim us) per frame, oldest first.
    history: VecDeque<(u64, u64)>,
}

fn wall_unix_us() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_micros() as u64)
}

impl Default for SimClock {
    fn default() -> Self {
        Self::new()
    }
}

impl SimClock {
    pub fn new() -> Self {
        Self { sim_us: 0, host_origin_us: wall_unix_us(), history: VecDeque::with_capacity(HISTORY) }
    }

    /// Advance by one frame of `delta_t_us` and record the frame's wall time.
    pub fn advance(&mut self, delta_t_us: u64) {
        self.advance_at(delta_t_us, wall_unix_us());
    }

    fn advance_at(&mut self, delta_t_us: u64, wall_us: u64) {
        self.sim_us += delta_t_us;
        if self.history.len() == HISTORY {
            self.history.pop_front();
        }
        self.history.push_back((wall_us, self.sim_us));
    }

    /// Robot clock (us): simulated time.
    pub fn now_us(&self) -> u64 {
        self.sim_us
    }

    /// Host clock timestamp (us) of the simulated time `sim_us`.
    pub fn sim_to_host_us(&self, sim_us: u64) -> u64 {
        sim_us + self.host_origin_us
    }

    /// Map a wall-clock Unix timestamp (us) to the host clock on simulated time:
    /// interpolated between the frames around it, extrapolated at real-time rate
    /// outside the history.
    pub fn wall_to_host_us(&self, wall_us: u64) -> u64 {
        let h = &self.history;
        let sim = match (h.front(), h.back()) {
            (Some(&(w0, s0)), Some(&(w1, s1))) => {
                if wall_us <= w0 {
                    s0.saturating_sub(w0 - wall_us)
                } else if wall_us >= w1 {
                    s1 + (wall_us - w1)
                } else {
                    let i = h.partition_point(|&(w, _)| w <= wall_us);
                    let (wa, sa) = h[i - 1];
                    let (wb, sb) = h[i];
                    if wb == wa {
                        sa
                    } else {
                        sa + ((wall_us - wa) as u128 * (sb - sa) as u128 / (wb - wa) as u128) as u64
                    }
                }
            }
            _ => wall_us.saturating_sub(self.host_origin_us),
        };
        self.sim_to_host_us(sim)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_wall_time_on_a_slow_simulation() {
        let mut c = SimClock { sim_us: 0, host_origin_us: 1_000_000_000, history: VecDeque::new() };
        // 1 ms of simulated time per 1.1 ms of wall time
        for k in 1..=100u64 {
            c.advance_at(1000, 5_000_000 + k * 1100);
        }
        // the wall time of frame 50 maps to its sim time
        assert_eq!(c.wall_to_host_us(5_000_000 + 50 * 1100), 1_000_000_000 + 50_000);
        // halfway between frames 50 and 51
        assert_eq!(c.wall_to_host_us(5_000_000 + 50 * 1100 + 550), 1_000_000_000 + 50_500);
        // after the last frame, real-time rate
        assert_eq!(c.wall_to_host_us(5_000_000 + 100 * 1100 + 300), 1_000_000_000 + 100_300);
        assert_eq!(c.now_us(), 100_000);
    }
}
