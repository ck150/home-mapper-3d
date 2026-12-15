use std::env;
use std::process;

use hm3d_rust::drone_link::WifiFaultConfig;
use hm3d_rust::io::{run_simulation_scaffold, SimRunConfig};

fn print_usage() {
    eprintln!(
        "Usage: hm3d_sim --spec <house_spec.json> --preset <sensor_preset.json> \
         --out <capture_dir> [--seed <uint64>] [--renderer <name>] [--dry-run] \
         [--autonomous] [--wifi-drop <0..1>] [--wifi-latency-ticks <N>] \
         [--wifi-blackout <start_s:dur_s>] [--serve-port <port>]"
    );
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut cfg = SimRunConfig {
        spec_path: String::new(),
        preset_path: String::new(),
        out_dir: String::new(),
        renderer_name: "cpu_bvh_raytracer".to_string(),
        seed: 42,
        dry_run: false,
        autonomous: false,
        continuous_rgb: false,
        serve_port: 0,
        wifi: WifiFaultConfig::default(),
    };

    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--spec" if i + 1 < args.len() => {
                i += 1;
                cfg.spec_path = args[i].clone();
            }
            "--preset" if i + 1 < args.len() => {
                i += 1;
                cfg.preset_path = args[i].clone();
            }
            "--out" if i + 1 < args.len() => {
                i += 1;
                cfg.out_dir = args[i].clone();
            }
            "--seed" if i + 1 < args.len() => {
                i += 1;
                cfg.seed = args[i].parse().unwrap_or(42);
            }
            "--renderer" if i + 1 < args.len() => {
                i += 1;
                cfg.renderer_name = args[i].clone();
            }
            "--dry-run" => cfg.dry_run = true,
            "--autonomous" => cfg.autonomous = true,
            "--continuous-rgb" => cfg.continuous_rgb = true,
            "--wifi-drop" if i + 1 < args.len() => {
                i += 1;
                cfg.wifi.drop_prob = args[i].parse().unwrap_or(0.0);
            }
            "--wifi-latency-ticks" if i + 1 < args.len() => {
                i += 1;
                cfg.wifi.latency_ticks = args[i].parse().unwrap_or(0);
            }
            "--wifi-blackout" if i + 1 < args.len() => {
                i += 1;
                if let Some((a, b)) = args[i].split_once(':') {
                    cfg.wifi.blackout_start_s = a.parse().unwrap_or(-1.0);
                    cfg.wifi.blackout_duration_s = b.parse().unwrap_or(0.0);
                }
            }
            "--serve-port" if i + 1 < args.len() => {
                i += 1;
                cfg.serve_port = args[i].parse().unwrap_or(0);
            }
            "--help" | "-h" => {
                print_usage();
                process::exit(0);
            }
            other => {
                eprintln!("Unknown or incomplete argument: {}", other);
                print_usage();
                process::exit(1);
            }
        }
        i += 1;
    }

    if cfg.spec_path.is_empty()
        || cfg.preset_path.is_empty()
        || (!cfg.dry_run && cfg.serve_port == 0 && cfg.out_dir.is_empty())
    {
        print_usage();
        process::exit(1);
    }

    process::exit(run_simulation_scaffold(&cfg));
}
