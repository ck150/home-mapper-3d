use std::env;
use std::net::TcpStream;
use std::process;
use std::thread;
use std::time::Duration;

use hm3d_rust::drone_link::{
    parse_sensor_packet_json, serialize_control_setpoint_json, tcp_recv_frame, tcp_send_frame,
    VideoFramePacket,
};
use hm3d_rust::pilot::{parse_pilot_calibration_json, AutonomousPilot};

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut connect_addr = String::new();
    let mut out_dir = String::new();

    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--connect" if i + 1 < args.len() => {
                i += 1;
                connect_addr = args[i].clone();
            }
            "--out" if i + 1 < args.len() => {
                i += 1;
                out_dir = args[i].clone();
            }
            "--help" | "-h" => {
                println!("Usage: hm3d_pilot --connect <host:port> --out <pilot_capture_dir>");
                process::exit(0);
            }
            other => {
                eprintln!("Unknown argument: {}", other);
                process::exit(1);
            }
        }
        i += 1;
    }

    if connect_addr.is_empty() || out_dir.is_empty() {
        eprintln!("Usage: hm3d_pilot --connect <host:port> --out <pilot_capture_dir>");
        process::exit(1);
    }

    let mut stream_opt = None;
    for _ in 0..30 {
        if let Ok(s) = TcpStream::connect(&connect_addr) {
            stream_opt = Some(s);
            break;
        }
        thread::sleep(Duration::from_millis(50));
    }
    let mut stream = match stream_opt {
        Some(s) => s,
        None => {
            eprintln!("Error: could not connect to {}", connect_addr);
            process::exit(5);
        }
    };

    let (tag, payload) = match tcp_recv_frame(&mut stream) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("Error receiving calibration: {}", e);
            process::exit(5);
        }
    };
    if tag != b'C' {
        eprintln!("Error: expected calibration frame 'C'");
        process::exit(5);
    }
    let cal_json = String::from_utf8_lossy(&payload).to_string();
    let cal = match parse_pilot_calibration_json(&cal_json, 0.25) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Error parsing calibration: {}", e);
            process::exit(5);
        }
    };

    let mut pilot = AutonomousPilot::new(cal.clone());
    pilot.enable_bundle_recording(&out_dir);

    let mut expect_video_next = false;
    while let Ok((ftag, fpay)) = tcp_recv_frame(&mut stream) {
        if ftag == b'E' {
            break;
        }
        if ftag == b'S' {
            let s_json = String::from_utf8_lossy(&fpay);
            let sensor = match parse_sensor_packet_json(&s_json) {
                Ok(s) => s,
                Err(_) => break,
            };
            let mut video = None;
            if expect_video_next {
                if let Ok((vtag, vpay)) = tcp_recv_frame(&mut stream) {
                    if vtag == b'V' && vpay.len() >= 16 {
                        let w = u32::from_le_bytes([vpay[0], vpay[1], vpay[2], vpay[3]]) as usize;
                        let h = u32::from_le_bytes([vpay[4], vpay[5], vpay[6], vpay[7]]) as usize;
                        let sq = u64::from_le_bytes([
                            vpay[8], vpay[9], vpay[10], vpay[11], vpay[12], vpay[13], vpay[14],
                            vpay[15],
                        ]);
                        video = Some(VideoFramePacket {
                            seq: sq,
                            timestamp_s: sensor.timestamp_s,
                            camera_id: cal.camera.id.clone(),
                            width: w,
                            height: h,
                            rgb: vpay[16..].to_vec(),
                        });
                    }
                }
            }

            let cmd = pilot.on_telemetry(&sensor, video.as_ref());
            expect_video_next = cmd.capture_rgb;

            if pilot.is_mission_complete() {
                let _ = tcp_send_frame(&mut stream, b'E', &[]);
                break;
            }
            let k_json = serialize_control_setpoint_json(&cmd);
            if tcp_send_frame(&mut stream, b'K', k_json.as_bytes()).is_err() {
                break;
            }
        }
    }

    let _ = pilot.finalize_recording();
}
