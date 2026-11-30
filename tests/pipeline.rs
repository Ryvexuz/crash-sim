//! Stage 12: model the nose, run the car, render the steps, and export the video.

use crash_sim::pipeline::run;
use crash_sim::replay::{decode_mp4, Camera};
use crash_sim::vec3::Vec3;
use crash_sim::Config;
use std::process::Command;

fn camera() -> Camera {
    Camera::new(
        Vec3::new(0.0, 1.2, 8.0),
        Vec3::new(0.5, 1.2, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        64,
        64,
        50.0,
    )
    .unwrap()
}

fn cfg() -> Config {
    Config {
        duration: 0.01,
        dt: 0.001,
        substeps: 10,
        gravity: 0.0,
        tilt: false,
        drop_height: 0.0,
        ..Config::default()
    }
}

#[test]
fn accent_pipeline_models_crashes_and_exports() {
    let report = run(
        "scenarios/validation_wall.bsn",
        cfg(),
        5,
        &camera(),
        10,
        0.05,
    )
    .expect("pipeline");
    assert!(report.mesh_text.starts_with("bsm 1\n"));
    assert!(
        (report.nose_m - 2.153).abs() < 1.0e-3,
        "nose {}",
        report.nose_m
    );
    assert_eq!(report.frames.len(), 6);
    assert_eq!(&report.mp4[4..8], b"ftyp");
    let (y0, y1) = report.min_y_m;
    let (x0, x1) = report.max_x_m;
    assert!((y0 - 0.550).abs() < 1.0e-3, "min_y start {y0}");
    assert!((y1 - 0.550).abs() < 1.0e-3, "min_y end {y1}");
    assert!((x0 - 2.118611).abs() < 1.0e-4, "max_x start {x0}");
    assert!(
        (x1 - x0) > 0.02 && (x1 - x0) < 0.05,
        "the car did not move like a short wall impact: max_x {x0} -> {x1}"
    );
    assert!(report.sim_ms >= 0.0 && report.render_ms >= 0.0 && report.encode_ms > 0.0);

    let path = std::env::temp_dir().join(format!("crash-sim-pipeline-{}.mp4", std::process::id()));
    std::fs::write(&path, &report.mp4).unwrap();
    let probe = Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_name,width,height,nb_frames",
            "-of",
            "default=nw=1:nk=1",
            path.to_str().unwrap(),
        ])
        .output()
        .expect("ffprobe");
    let _ = std::fs::remove_file(&path);
    assert!(
        probe.status.success(),
        "{}",
        String::from_utf8_lossy(&probe.stderr)
    );
    let info = String::from_utf8(probe.stdout).unwrap();
    let mut lines = info.lines();
    assert_eq!(lines.next(), Some("h264"));
    assert_eq!(lines.next(), Some("64"));
    assert_eq!(lines.next(), Some("64"));
    assert_eq!(lines.next(), Some("6"));

    let decoded = decode_mp4(&report.mp4, 64, 64).unwrap();
    assert_eq!(decoded.len(), 6);
    let brightest = decoded[0].iter().copied().max().unwrap_or(0);
    assert!(
        brightest > 32,
        "decoded frame is blank, brightest {brightest}"
    );
}
