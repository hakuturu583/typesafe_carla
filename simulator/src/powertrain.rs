//! The longitudinal dynamics of a CARLA UE5 vehicle (Chaos vehicle
//! physics), reduced to what moves a body along its heading: engine torque
//! curve, automatic gearbox, engine braking, wheel brakes, the tyres' grip
//! limit, the body's linear damping and aerodynamic drag.
//!
//! The equations are Chaos's (`FSimpleEngineSim`, `FSimpleTransmissionSim`,
//! `UChaosWheeledVehicleSimulation::ApplyInput` and
//! `ProcessMechanicalSimulation`, `FSimpleWheelSim::Simulate`,
//! `FSimpleAerodynamicsSim`); the parameters are each blueprint's
//! `VehiclePhysicsControl` on CARLA 1.0 (`data/carla-1.0-blueprints.json`).
//! Fitted to CARLA 1.0's step responses (throttle, coasting, braking) of
//! `vehicle.mini.cooper`, `vehicle.kia.niro`, `vehicle.kawasaki.ninja` and
//! `vehicle.gazelle.omafiets`: within 1-3 km/h RMS.

use serde_json::Value as Json;
use std::collections::HashMap;
use std::sync::OnceLock;

const GRAVITY: f32 = 9.81;
const AIR_DENSITY: f32 = 1.225;
/// The tyres' surface friction: grip = load x this x the wheel's friction
/// multiplier (fitted: the braking deceleration two-wheelers saturate at).
const SURFACE_FRICTION: f32 = 0.45;
/// The body's linear damping (1/s), UE's default for a rigid body.
const LINEAR_DAMPING: f32 = 0.01;
/// A vehicle at rest pulls away only once its drive force exceeds this
/// much acceleration (m/s^2): CARLA's cars do not creep off at throttle 0.2.
const BREAKAWAY: f32 = 0.3;
/// Chaos's engine speed follows the wheels' at this rate (1/s).
const ENGINE_FOLLOW: f32 = 4.0;

/// `data/carla-1.0-blueprints.json` (`tools/carla_blueprints.py`): CARLA
/// 1.0's vehicles (physics control, box) and pedestrians (box).
pub fn carla_blueprints() -> &'static Json {
    static DATA: OnceLock<Json> = OnceLock::new();
    DATA.get_or_init(|| {
        serde_json::from_str(include_str!("../data/carla-1.0-blueprints.json"))
            .expect("data/carla-1.0-blueprints.json")
    })
}

/// A blueprint's powertrain and brakes, from its CARLA physics control.
#[derive(Clone, Debug)]
pub struct Powertrain {
    pub mass: f32,
    max_torque: f32,
    max_rpm: f32,
    idle_rpm: f32,
    /// The torque curve, normalised to its peak: (rpm, fraction).
    curve: Vec<(f32, f32)>,
    gears: Vec<f32>,
    reverse: f32,
    final_ratio: f32,
    efficiency: f32,
    change_up_rpm: f32,
    change_down_rpm: f32,
    gear_change_time: f32,
    engine_brake: f32,
    /// 0.5 x drag coefficient x frontal area (m^2).
    drag: f32,
    pub wheel_radius: f32,
    engine_wheels: f32,
    brake_torque: f32,
    handbrake_torque: f32,
    grip: f32,
    /// Front wheels' maximum steering angle (degrees).
    pub max_steer_deg: f32,
    /// Front-to-rear axle distance (m).
    pub wheelbase: f32,
    /// From the actor's origin back to the rear axle (m).
    pub rear_axle: f32,
    /// Steering authority by speed: (km/h, fraction of the maximum angle).
    pub steering_curve: Vec<(f32, f32)>,
}

/// What changes as a vehicle drives: gear and engine speed.
#[derive(Clone, Debug, Default)]
pub struct DriveState {
    /// Current gear: 0 neutral (and while changing), -1 reverse.
    pub gear: i32,
    target_gear: i32,
    shift_left: f32,
    pub rpm: f32,
}

fn f(v: &Json, k: &str) -> Option<f32> {
    v.get(k)?.as_f64().map(|x| x as f32)
}

fn pairs(v: &Json, k: &str) -> Vec<(f32, f32)> {
    v.get(k)
        .and_then(Json::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|p| Some((f(p, "x")?, f(p, "y")?)))
                .collect()
        })
        .unwrap_or_default()
}

fn floats(v: &Json, k: &str) -> Vec<f32> {
    v.get(k)
        .and_then(Json::as_array)
        .map(|a| {
            a.iter()
                .filter_map(|x| x.as_f64().map(|x| x as f32))
                .collect()
        })
        .unwrap_or_default()
}

impl Powertrain {
    /// The engine's top speed (rpm).
    pub fn max_rpm(&self) -> f32 {
        self.max_rpm
    }

    /// From one vehicle's entry of `data/carla-1.0-blueprints.json`.
    pub fn from_json(v: &Json) -> Option<Powertrain> {
        let wheels = v.get("wheels")?.as_array()?;
        if wheels.is_empty() {
            return None;
        }
        let curve = pairs(v, "torque_curve");
        let peak = curve.iter().map(|p| p.1).fold(0.0f32, f32::max);
        if peak <= 0.0 {
            return None;
        }
        // Chaos's differential: 1 all-wheel, 2 front-wheel, 3 rear-wheel drive.
        let diff = v
            .get("differential_type")
            .and_then(Json::as_i64)
            .unwrap_or(1);
        let axle = |w: &Json| w.get("axle_type").and_then(Json::as_i64).unwrap_or(0);
        let driven = |w: &Json| match diff {
            2 => axle(w) == 1,
            3 => axle(w) == 2,
            _ => true,
        };
        let sum = |k: &str, pred: &dyn Fn(&Json) -> bool| -> f32 {
            wheels
                .iter()
                .filter(|w| pred(w))
                .filter_map(|w| f(w, k))
                .sum()
        };
        let is_true =
            |k: &'static str| move |w: &Json| w.get(k).and_then(Json::as_bool).unwrap_or(false);
        let front_x: Vec<f32> = wheels
            .iter()
            .filter(|w| axle(w) == 1)
            .filter_map(|w| w.get("offset_x").and_then(Json::as_f64).map(|x| x as f32))
            .collect();
        let rear_x: Vec<f32> = wheels
            .iter()
            .filter(|w| axle(w) == 2)
            .filter_map(|w| w.get("offset_x").and_then(Json::as_f64).map(|x| x as f32))
            .collect();
        let mean = |x: &[f32]| x.iter().sum::<f32>() / x.len().max(1) as f32;
        Some(Powertrain {
            mass: f(v, "mass")?,
            max_torque: f(v, "max_torque")?,
            max_rpm: f(v, "max_rpm")?,
            idle_rpm: f(v, "idle_rpm").unwrap_or(750.0),
            curve: curve.iter().map(|(x, y)| (*x, y / peak)).collect(),
            gears: floats(v, "forward_gear_ratios"),
            reverse: floats(v, "reverse_gear_ratios")
                .first()
                .copied()
                .unwrap_or(3.0),
            final_ratio: f(v, "final_ratio").unwrap_or(1.0),
            efficiency: f(v, "transmission_efficiency").unwrap_or(0.9),
            change_up_rpm: f(v, "change_up_rpm").unwrap_or(4500.0),
            change_down_rpm: f(v, "change_down_rpm").unwrap_or(2000.0),
            gear_change_time: f(v, "gear_change_time").unwrap_or(0.1),
            engine_brake: f(v, "brake_effect").unwrap_or(0.05),
            // chassis_width x chassis_height are in cm.
            drag: 0.5
                * f(v, "drag_coefficient").unwrap_or(0.3)
                * f(v, "chassis_width").unwrap_or(180.0)
                * f(v, "chassis_height").unwrap_or(150.0)
                * 1e-4,
            wheel_radius: f(&wheels[0], "wheel_radius").unwrap_or(35.0) / 100.0,
            engine_wheels: wheels.iter().filter(|w| driven(w)).count() as f32,
            brake_torque: sum("max_brake_torque", &is_true("affected_by_brake")),
            handbrake_torque: sum("max_hand_brake_torque", &is_true("affected_by_handbrake")),
            grip: wheels
                .iter()
                .filter_map(|w| f(w, "friction_force_multiplier"))
                .fold(f32::INFINITY, f32::min),
            max_steer_deg: wheels
                .iter()
                .filter_map(|w| f(w, "max_steer_angle"))
                .fold(0.0f32, f32::max),
            wheelbase: if front_x.is_empty() || rear_x.is_empty() {
                0.0
            } else {
                (mean(&front_x) - mean(&rear_x)).abs()
            },
            rear_axle: if rear_x.is_empty() {
                0.0
            } else {
                -mean(&rear_x)
            },
            steering_curve: pairs(v, "steering_curve"),
        })
    }

    /// The blueprint's powertrain on CARLA 1.0, if it has one there.
    pub fn of(blueprint: &str) -> Option<&'static Powertrain> {
        static TABLE: OnceLock<HashMap<String, Powertrain>> = OnceLock::new();
        TABLE
            .get_or_init(|| {
                carla_blueprints()["vehicles"]
                    .as_object()
                    .map(|m| {
                        m.iter()
                            .filter_map(|(k, v)| Some((k.clone(), Powertrain::from_json(v)?)))
                            .collect()
                    })
                    .unwrap_or_default()
            })
            .get(blueprint)
    }

    /// Engine torque at `rpm` with the throttle wide open (N m).
    fn torque(&self, rpm: f32) -> f32 {
        let rpm = rpm.clamp(self.idle_rpm, self.max_rpm);
        if (rpm - self.max_rpm).abs() < 1.0 {
            return 0.0;
        }
        let c = &self.curve;
        let y = if rpm <= c[0].0 {
            c[0].1
        } else if rpm >= c[c.len() - 1].0 {
            c[c.len() - 1].1
        } else {
            c.windows(2)
                .find(|w| rpm <= w[1].0)
                .map(|w| w[0].1 + (w[1].1 - w[0].1) * (rpm - w[0].0) / (w[1].0 - w[0].0))
                .unwrap_or(c[0].1)
        };
        y * self.max_torque
    }

    fn ratio(&self, gear: i32) -> f32 {
        match gear {
            g if g > 0 => self.gears[(g as usize - 1).min(self.gears.len() - 1)] * self.final_ratio,
            g if g < 0 => -self.reverse * self.final_ratio,
            _ => 0.0,
        }
    }

    fn wheel_rpm(&self, speed: f32) -> f32 {
        speed.abs() / self.wheel_radius * 60.0 / std::f32::consts::TAU
    }

    /// The steering authority at `kmh`, as CARLA's steering curve gives it.
    pub fn steer_authority(&self, kmh: f32) -> f32 {
        let c = &self.steering_curve;
        if c.is_empty() {
            return 1.0;
        }
        if kmh <= c[0].0 {
            return c[0].1;
        }
        for w in c.windows(2) {
            if kmh <= w[1].0 && w[1].0 > w[0].0 {
                return w[0].1 + (w[1].1 - w[0].1) * (kmh - w[0].0) / (w[1].0 - w[0].0);
            }
        }
        c[c.len() - 1].1
    }

    /// A drive state for a vehicle moving at `speed` (m/s): the gear the
    /// automatic gearbox would be in, the engine at the wheels' speed.
    pub fn state_at(&self, speed: f32) -> DriveState {
        let mut s = DriveState {
            gear: if speed > 0.0 { 1 } else { 0 },
            ..DriveState::default()
        };
        if speed > 0.0 && self.change_up_rpm < self.max_rpm {
            while (s.gear as usize) < self.gears.len()
                && self.wheel_rpm(speed) * self.ratio(s.gear) >= self.change_up_rpm
            {
                s.gear += 1;
            }
        }
        s.target_gear = s.gear;
        s.rpm = (self.wheel_rpm(speed) * self.ratio(s.gear).abs()).max(self.idle_rpm);
        s
    }

    /// The longitudinal acceleration (m/s^2, along the heading) of a vehicle
    /// of `mass` (kg; the blueprint's unless a physics control changed it)
    /// moving at `speed` (m/s, negative backwards), and the drive state one
    /// step `dt` on. `g_slope` is gravity along the heading (m/s^2,
    /// positive uphill).
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &self,
        s: &mut DriveState,
        mass: f32,
        speed: f32,
        throttle: f32,
        brake: f32,
        hand_brake: f32,
        reverse: bool,
        g_slope: f32,
        dt: f32,
    ) -> f32 {
        let throttle = throttle.clamp(0.0, 1.0);
        let brake = brake.clamp(0.0, 1.0);
        // The automatic gearbox: into first (or reverse) when driven off.
        let want = if reverse { -1 } else { 1 };
        if throttle > 0.0 && (s.target_gear == 0 || s.target_gear.signum() != want) {
            s.gear = want;
            s.target_gear = want;
        }
        if s.gear != 0 {
            let target = self.wheel_rpm(speed) * self.ratio(s.gear).abs();
            s.rpm += (target - s.rpm) * (ENGINE_FOLLOW * dt).min(1.0);
        }
        s.rpm = s.rpm.max(self.idle_rpm);
        if s.gear == s.target_gear && s.gear > 0 {
            let up = s.rpm >= self.change_up_rpm
                && self.change_up_rpm < self.max_rpm
                && (s.gear as usize) < self.gears.len();
            let down = s.rpm <= self.change_down_rpm && s.gear > 1;
            if up || down {
                s.target_gear = s.gear + if up { 1 } else { -1 };
                s.gear = 0;
                s.shift_left = self.gear_change_time;
            }
        } else if s.gear != s.target_gear {
            s.shift_left -= dt;
            if s.shift_left <= 0.0 {
                s.gear = s.target_gear;
            }
        }
        let ratio = self.ratio(s.gear);
        let mut drive =
            throttle * throttle * self.torque(s.rpm) * ratio * self.efficiency / self.wheel_radius;
        if self.wheel_rpm(speed) * ratio.abs() > self.max_rpm {
            drive = 0.0;
        }
        let moving = speed.abs() > 1e-3;
        let engine_brake = if throttle < 1e-6 && moving {
            self.engine_wheels * s.rpm * self.engine_brake / self.wheel_radius
        } else {
            0.0
        };
        let mut retard = (self.brake_torque * brake
            + self.handbrake_torque * hand_brake.clamp(0.0, 1.0))
            / self.wheel_radius
            + engine_brake;
        retard = retard.min(mass * GRAVITY * SURFACE_FRICTION * self.grip);
        let resist = LINEAR_DAMPING * mass * speed.abs() + self.drag * AIR_DENSITY * speed * speed;
        if !moving {
            // At rest: held unless the drive pulls it away.
            if drive.abs() < mass * (BREAKAWAY + g_slope.abs()) {
                return 0.0;
            }
            return drive / mass - g_slope;
        }
        drive / mass - speed.signum() * (retard + resist) / mass - g_slope
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(bp: &str, v0: f32, throttle: f32, brake: f32, seconds: f32) -> f32 {
        let p = Powertrain::of(bp).unwrap();
        let mut s = p.state_at(v0);
        let mut v = v0;
        for _ in 0..(seconds / 0.05) as usize {
            let a = p.step(&mut s, p.mass, v, throttle, brake, 0.0, false, 0.0, 0.05);
            v = (v + a * 0.05).max(0.0);
        }
        v
    }

    // CARLA 1.0's step responses (probe on EuroNcapTrack, dt 0.05).
    #[test]
    fn matches_carla_step_responses() {
        // Throttle 0.5 from rest for 15 s: 60.9 km/h.
        assert!((run("vehicle.mini.cooper", 0.0, 0.5, 0.0, 15.0) * 3.6 - 60.9).abs() < 2.0);
        // Throttle 0.2 from rest: does not move.
        assert_eq!(run("vehicle.mini.cooper", 0.0, 0.2, 0.0, 5.0), 0.0);
        // Throttle 0.2 from 50 km/h for 8 s: 48.0 km/h.
        assert!((run("vehicle.mini.cooper", 13.89, 0.2, 0.0, 8.0) * 3.6 - 48.0).abs() < 2.0);
        // A bicycle tops out in first gear: 68.3 km/h.
        assert!((run("vehicle.gazelle.omafiets", 0.0, 1.0, 0.0, 15.0) * 3.6 - 68.3).abs() < 2.0);
        // Full braking from 60 km/h stops a kia.niro in 1.9 s.
        let p = Powertrain::of("vehicle.kia.niro").unwrap();
        let (mut s, mut v, mut t) = (p.state_at(16.67), 16.67f32, 0.0);
        while v > 0.0 && t < 5.0 {
            let a = p.step(&mut s, p.mass, v, 0.0, 1.0, 0.0, false, 0.0, 0.05);
            v = (v + a * 0.05).max(0.0);
            t += 0.05;
        }
        assert!((t - 1.9f32).abs() < 0.3, "stopped after {t} s");
    }
}
