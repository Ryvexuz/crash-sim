//! Stage 7 derby: damage from the solver, elimination, and a winner the player's script can change.

use std::process::Command;

fn derby(input: &str, duration: &str) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_derby"))
        .args([
            "--arena",
            "scenarios/derby/arena.bsn",
            "--body",
            "scenarios/car_basic.bsn",
            "--ai",
            "3",
            "--input",
            input,
            "--duration",
            duration,
            "--ai-params",
            "scenarios/derby/ai.params",
        ])
        .output()
        .expect("run derby")
}

const ROUND: &str = "\
derby cars=4
car 0 crumple_m=0.152770 yielded=51 broken=0 score=0.157870 out=yes
car 1 crumple_m=0.008680 yielded=11 broken=0 score=0.009780 out=no
car 2 crumple_m=0.117949 yielded=53 broken=0 score=0.123249 out=yes
car 3 crumple_m=0.008679 yielded=11 broken=0 score=0.009779 out=no
derby: ok winner=3 score=0.009779 contacts=9006 impulse_kgmps=11180.144 player_x=7.9927 player_speed=9.0082
";

#[test]
fn the_round_eliminates_two_cars_and_names_a_winner() {
    let out = derby("scenarios/derby/player.input", "3");
    let text = String::from_utf8(out.stdout).unwrap();
    let err = String::from_utf8(out.stderr).unwrap();
    assert!(
        out.status.success(),
        "exit {:?}\n{text}\n{err}",
        out.status.code()
    );
    assert_eq!(text, ROUND, "the locked round changed");
    let again = derby("scenarios/derby/player.input", "3");
    assert_eq!(
        again.stdout,
        text.as_bytes(),
        "the same round was not deterministic"
    );
}

#[test]
fn the_player_script_changes_where_car_0_ends() {
    let out = derby("scenarios/derby/coast.input", "1");
    let text = String::from_utf8(out.stdout).unwrap();
    let err = String::from_utf8(out.stderr).unwrap();
    assert!(
        out.status.success(),
        "exit {:?}\n{text}\n{err}",
        out.status.code()
    );
    let line = text.lines().last().unwrap_or("");
    let x = line
        .split("player_x=")
        .nth(1)
        .and_then(|s| s.split_whitespace().next())
        .and_then(|s| s.parse::<f64>().ok())
        .expect(line);
    assert!(
        x < 0.0,
        "braking from x=-10 should not drive across the arena, player_x={x}"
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
