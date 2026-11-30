//! Stage 7, the second game: a demolition derby on the same car solver, with no track.

use std::process::Command;

fn derby(duration: &str) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_derby"))
        .args([
            "--arena",
            "scenarios/derby/arena.bsn",
            "--body",
            "scenarios/car_basic.bsn",
            "--ai",
            "3",
            "--input",
            "scenarios/derby/player.input",
            "--duration",
            duration,
            "--ai-params",
            "scenarios/derby/ai.params",
        ])
        .output()
        .expect("run derby")
}

#[test]
fn three_ai_cars_and_the_player_share_an_arena() {
    let out = derby("3");
    let text = String::from_utf8(out.stdout).unwrap();
    let err = String::from_utf8(out.stderr).unwrap();
    assert!(
        out.status.success(),
        "exit {:?}\n{text}\n{err}",
        out.status.code()
    );
    assert!(text.starts_with("derby cars=4\n"), "{text}");
    let last = text.lines().last().unwrap_or("");
    assert!(last.starts_with("derby: ok contacts="), "{text}");
    let contacts: usize = last
        .split("contacts=")
        .nth(1)
        .unwrap()
        .split_whitespace()
        .next()
        .unwrap()
        .parse()
        .unwrap();
    eprintln!("{last}");
    assert!(contacts > 0, "the cars never touched\n{text}");

    let again = derby("3");
    assert_eq!(
        again.stdout,
        text.as_bytes(),
        "the same round was not deterministic"
    );
}

#[test]
fn a_bad_flag_is_refused() {
    let out = Command::new(env!("CARGO_BIN_EXE_derby"))
        .arg("--nope")
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    assert!(out.stdout.is_empty());
}
