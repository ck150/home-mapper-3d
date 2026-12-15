use std::env;
use std::fs;
use std::path::Path;
use std::process;

fn print_usage() {
    eprintln!("Usage: hm3d_reconstruct --input <capture_dir/sensor_stream> --out <model_dir>");
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut input_dir = String::new();
    let mut out_dir = String::new();

    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--input" if i + 1 < args.len() => {
                i += 1;
                input_dir = args[i].clone();
            }
            "--out" if i + 1 < args.len() => {
                i += 1;
                out_dir = args[i].clone();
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

    if input_dir.is_empty() || out_dir.is_empty() {
        print_usage();
        process::exit(1);
    }

    let cal_path = Path::new(&input_dir).join("calibration.json");
    if !cal_path.exists() {
        eprintln!(
            "Error: calibration.json not found in sensor_stream: {}",
            cal_path.display()
        );
        process::exit(2);
    }

    if let Err(e) = fs::create_dir_all(&out_dir) {
        eprintln!("Error creating output dir: {}", e);
        process::exit(3);
    }

    let status = "{\n  \"schema_version\": \"0.1.0\",\n  \"engine\": \"rust\",\n  \"status\": \"scaffold_placeholder\",\n  \"note\": \"Milestone 2 classical 3D reconstruction not yet implemented.\"\n}\n";
    if let Err(e) = fs::write(Path::new(&out_dir).join("reconstruction_status.json"), status) {
        eprintln!("Error writing status: {}", e);
        process::exit(3);
    }
}
