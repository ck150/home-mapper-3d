use std::io::{Read, Write};
use std::net::TcpStream;

use crate::json::parse_json;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightState {
    OnGround = 0,
    Takeoff = 1,
    Airborne = 2,
    FailsafeHover = 3,
    FailsafeLand = 4,
    Landed = 5,
}

impl FlightState {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => FlightState::OnGround,
            1 => FlightState::Takeoff,
            2 => FlightState::Airborne,
            3 => FlightState::FailsafeHover,
            4 => FlightState::FailsafeLand,
            5 => FlightState::Landed,
            _ => FlightState::OnGround,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            FlightState::OnGround => "ON_GROUND",
            FlightState::Takeoff => "TAKEOFF",
            FlightState::Airborne => "AIRBORNE",
            FlightState::FailsafeHover => "FAILSAFE_HOVER",
            FlightState::FailsafeLand => "FAILSAFE_LAND",
            FlightState::Landed => "LANDED",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModeCmd {
    Hold = 0,
    Takeoff = 1,
    Velocity = 2,
    Land = 3,
}

impl ModeCmd {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => ModeCmd::Hold,
            1 => ModeCmd::Takeoff,
            2 => ModeCmd::Velocity,
            3 => ModeCmd::Land,
            _ => ModeCmd::Hold,
        }
    }
}

#[derive(Debug, Clone)]
pub struct IrScanPacket {
    pub sensor_id: String,
    pub ranges_m: Vec<f64>,
    pub status: Vec<i32>,
}

#[derive(Debug, Clone)]
pub struct SensorPacket {
    pub seq: u64,
    pub timestamp_s: f64,
    pub flight_state: FlightState,
    pub ir_scans: Vec<IrScanPacket>,
    pub accel_body_mps2: [f64; 3],
    pub gyro_body_rps: [f64; 3],
    pub attitude_rpy_rad: [f64; 3],
    pub est_vel_body_mps: [f64; 3],
    pub safety_shield_triggered: bool,
}

#[derive(Debug, Clone)]
pub struct VideoFramePacket {
    pub seq: u64,
    pub timestamp_s: f64,
    pub camera_id: String,
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
}

#[derive(Debug, Clone, Copy)]
pub struct ControlSetpoint {
    pub heartbeat_seq: u64,
    pub ack_sensor_seq: u64,
    pub mode_cmd: ModeCmd,
    pub vx_body_mps: f64,
    pub vy_body_mps: f64,
    pub vz_world_mps: f64,
    pub yaw_rate_rps: f64,
    pub capture_rgb: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct WifiFaultConfig {
    pub drop_prob: f64,
    pub latency_ticks: usize,
    pub blackout_start_s: f64,
    pub blackout_duration_s: f64,
}

impl Default for WifiFaultConfig {
    fn default() -> Self {
        Self {
            drop_prob: 0.0,
            latency_ticks: 0,
            blackout_start_s: -1.0,
            blackout_duration_s: 0.0,
        }
    }
}

pub fn serialize_sensor_packet_json(pkt: &SensorPacket) -> String {
    let mut scans = Vec::with_capacity(pkt.ir_scans.len());
    for s in &pkt.ir_scans {
        let rs: Vec<String> = s.ranges_m.iter().map(|v| format!("{:.6}", v)).collect();
        let st: Vec<String> = s.status.iter().map(|v| v.to_string()).collect();
        scans.push(format!(
            "{{\"sensor_id\": \"{}\", \"ranges_m\": [{}], \"status\": [{}]}}",
            s.sensor_id,
            rs.join(", "),
            st.join(", ")
        ));
    }
    format!(
        "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"flight_state\": {}, \"safety_shield_triggered\": {}, \"accel_body_mps2\": [{:.6}, {:.6}, {:.6}], \"gyro_body_rps\": [{:.6}, {:.6}, {:.6}], \"attitude_rpy_rad\": [{:.6}, {:.6}, {:.6}], \"est_vel_body_mps\": [{:.6}, {:.6}, {:.6}], \"ir_scans\": [{}]}}",
        pkt.seq,
        pkt.timestamp_s,
        pkt.flight_state as i32,
        if pkt.safety_shield_triggered { "true" } else { "false" },
        pkt.accel_body_mps2[0], pkt.accel_body_mps2[1], pkt.accel_body_mps2[2],
        pkt.gyro_body_rps[0], pkt.gyro_body_rps[1], pkt.gyro_body_rps[2],
        pkt.attitude_rpy_rad[0], pkt.attitude_rpy_rad[1], pkt.attitude_rpy_rad[2],
        pkt.est_vel_body_mps[0], pkt.est_vel_body_mps[1], pkt.est_vel_body_mps[2],
        scans.join(", ")
    )
}

pub fn parse_sensor_packet_json(text: &str) -> Result<SensorPacket, String> {
    let j = parse_json(text)?;
    let read3 = |key: &str| -> Result<[f64; 3], String> {
        let a = j.get(key)?.as_array();
        Ok([a[0].as_number(), a[1].as_number(), a[2].as_number()])
    };
    let mut ir_scans = Vec::new();
    for sj in j.get("ir_scans")?.as_array() {
        let ranges_m = sj.get("ranges_m")?.as_array().iter().map(|v| v.as_number()).collect();
        let status = sj.get("status")?.as_array().iter().map(|v| v.as_int()).collect();
        ir_scans.push(IrScanPacket {
            sensor_id: sj.get("sensor_id")?.as_str().to_string(),
            ranges_m,
            status,
        });
    }
    Ok(SensorPacket {
        seq: j.get("seq")?.as_number() as u64,
        timestamp_s: j.get("timestamp_s")?.as_number(),
        flight_state: FlightState::from_i32(j.get("flight_state")?.as_int()),
        ir_scans,
        accel_body_mps2: read3("accel_body_mps2")?,
        gyro_body_rps: read3("gyro_body_rps")?,
        attitude_rpy_rad: read3("attitude_rpy_rad")?,
        est_vel_body_mps: read3("est_vel_body_mps")?,
        safety_shield_triggered: j.get("safety_shield_triggered")?.as_bool(),
    })
}

pub fn serialize_control_setpoint_json(cmd: &ControlSetpoint) -> String {
    format!(
        "{{\"heartbeat_seq\": {}, \"ack_sensor_seq\": {}, \"mode_cmd\": {}, \"vx_body_mps\": {:.6}, \"vy_body_mps\": {:.6}, \"vz_world_mps\": {:.6}, \"yaw_rate_rps\": {:.6}, \"capture_rgb\": {}}}",
        cmd.heartbeat_seq,
        cmd.ack_sensor_seq,
        cmd.mode_cmd as i32,
        cmd.vx_body_mps,
        cmd.vy_body_mps,
        cmd.vz_world_mps,
        cmd.yaw_rate_rps,
        if cmd.capture_rgb { "true" } else { "false" }
    )
}

pub fn parse_control_setpoint_json(text: &str) -> Result<ControlSetpoint, String> {
    let j = parse_json(text)?;
    Ok(ControlSetpoint {
        heartbeat_seq: j.get("heartbeat_seq")?.as_number() as u64,
        ack_sensor_seq: j.get("ack_sensor_seq")?.as_number() as u64,
        mode_cmd: ModeCmd::from_i32(j.get("mode_cmd")?.as_int()),
        vx_body_mps: j.get("vx_body_mps")?.as_number(),
        vy_body_mps: j.get("vy_body_mps")?.as_number(),
        vz_world_mps: j.get("vz_world_mps")?.as_number(),
        yaw_rate_rps: j.get("yaw_rate_rps")?.as_number(),
        capture_rgb: j.get("capture_rgb")?.as_bool(),
    })
}

pub fn tcp_send_frame(stream: &mut TcpStream, tag: u8, payload: &[u8]) -> Result<(), String> {
    let mut header = [0u8; 5];
    header[0] = tag;
    header[1..5].copy_from_slice(&(payload.len() as u32).to_le_bytes());
    stream.write_all(&header).map_err(|e| e.to_string())?;
    if !payload.is_empty() {
        stream.write_all(payload).map_err(|e| e.to_string())?;
    }
    Ok(())
}

pub fn tcp_recv_frame(stream: &mut TcpStream) -> Result<(u8, Vec<u8>), String> {
    let mut header = [0u8; 5];
    stream.read_exact(&mut header).map_err(|e| e.to_string())?;
    let tag = header[0];
    let len = u32::from_le_bytes([header[1], header[2], header[3], header[4]]) as usize;
    let mut payload = vec![0u8; len];
    if len > 0 {
        stream.read_exact(&mut payload).map_err(|e| e.to_string())?;
    }
    Ok((tag, payload))
}
