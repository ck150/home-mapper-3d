use std::env;
use std::process;

use hm3d_rust::io::{run_simulation_scaffold, SimRunConfig};

fn print_usage() {
    eprintln!(
        "Usage: hm3d_sim --spec <house_spec.json> --preset <sensor_preset.json> \
         --out <capture_dir> [--seed <uint64>] [--renderer <name>] [--dry-run]"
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
                match args[i].parse::<u64>() {
                    Ok(s) => cfg.seed = s,
                    Err(_) => {
                        eprintln!("Invalid --seed value: {}", args[i]);
                        process::exit(1);
                    }
                }
            }
            "--renderer" if i + 1 < args.len() => {
                i += 1;
                cfg.renderer_name = args[i].clone();
            }
            "--dry-run" => {
                cfg.dry_run = true;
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

    if cfg.spec_path.is_empty() || cfg.preset_path.is_empty() || (!cfg.dry_run && cfg.out_dir.is_empty()) {
        print_usage();
        process::exit(1);
    }

    process::exit(run_simulation_scaffold(&cfg));
}
