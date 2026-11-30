//! A pass is scored as lead minus 0.0001 m per contact report. The side-by-side
//! pass leads by about 10 m and brushes (38 contacts on Linux), so it scores
//! about +10. The rubbing pass leads by 1.18 m and records 54527 contacts, so
//! it scores about -4 and the AI keeps the win. Eight percent on that contact
//! count is the same allowance as the pass race, taken from the 2.42 percent
//! Linux/Windows gap on the shorter brake collision.

use std::io::{BufRead, Write};
use std::process::{Command, Stdio};

fn slip(input: &str, duration: &str) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_slip"))
        .args([
            "--body",
            "scenarios/car_basic.bsn",
            "--track",
            "scenarios/tracks/oval.track",
            "--ai",
            "1",
            "--grid-gap",
            "8",
            "--duration",
            duration,
            "--input",
            input,
            "--ai-params",
            "scenarios/slip/ai.params",
        ])
        .output()
        .expect("run slip")
}

fn field<'a>(line: &'a str, key: &str) -> &'a str {
    line.split_whitespace()
        .find_map(|part| {
            part.strip_prefix(key)
                .and_then(|rest| rest.strip_prefix('='))
        })
        .unwrap_or_else(|| panic!("missing {key} in {line}"))
}

fn num(line: &str, key: &str) -> f64 {
    field(line, key)
        .parse()
        .unwrap_or_else(|_| panic!("bad {key} in {line}"))
}

fn near(text: &str, name: &str, got: f64, expect: f64, tol: f64) {
    assert!(
        (got - expect).abs() <= tol,
        "{name}={got} is more than {tol} away from {expect}\n{text}"
    );
}

fn summary_line(text: &str) -> String {
    text.lines()
        .find(|l| l.starts_with("slip: ok "))
        .unwrap_or_else(|| panic!("no slip: ok line\n{text}"))
        .to_string()
}

fn car_line<'a>(text: &'a str, i: usize) -> &'a str {
    text.lines()
        .find(|l| l.starts_with(&format!("car {i} ")))
        .unwrap_or_else(|| panic!("no car {i}\n{text}"))
}

#[test]
fn a_side_by_side_pass_scores_higher_than_a_rub() {
    let clean = slip("scenarios/slip/aside.input", "6");
    let clean_text = String::from_utf8(clean.stdout).unwrap();
    let clean_err = String::from_utf8(clean.stderr).unwrap();
    assert!(
        clean.status.success(),
        "the clean pass aborted with exit {:?}\n{clean_text}\n{clean_err}",
        clean.status.code()
    );
    let rub = slip("scenarios/slip/rub.input", "10");
    let rub_text = String::from_utf8(rub.stdout).unwrap();
    let rub_err = String::from_utf8(rub.stderr).unwrap();
    assert!(
        rub.status.success(),
        "the rub aborted with exit {:?}\n{rub_text}\n{rub_err}",
        rub.status.code()
    );

    let clean_sum = summary_line(&clean_text);
    assert_eq!(
        field(&clean_sum, "winner"),
        "0",
        "the clean pass did not win\n{clean_text}"
    );
    assert_eq!(
        field(car_line(&clean_text, 0), "on"),
        "yes",
        "the clean pass left the track\n{clean_text}"
    );
    assert_eq!(
        field(car_line(&clean_text, 1), "on"),
        "yes",
        "the AI left the track\n{clean_text}"
    );
    near(
        &clean_text,
        "player progress_m",
        num(car_line(&clean_text, 0), "progress_m"),
        56.280315,
        0.35,
    );
    near(
        &clean_text,
        "ai progress_m",
        num(car_line(&clean_text, 1), "progress_m"),
        46.003705,
        0.25,
    );
    let clean_lead = num(&clean_sum, "lead");
    let clean_contacts: f64 = field(&clean_sum, "contacts").parse().expect("contacts");
    assert!(
        clean_lead > 5.0,
        "lead={clean_lead} is not a clear pass\n{clean_text}"
    );
    assert!(
        clean_contacts < 2000.0,
        "contacts={clean_contacts} is a rub, not a brush\n{clean_text}"
    );
    let clean_score = num(&clean_sum, "score");
    assert!(
        clean_score > 5.0,
        "score={clean_score} did not keep the lead\n{clean_text}"
    );

    let rub_sum = summary_line(&rub_text);
    assert_eq!(
        field(&rub_sum, "winner"),
        "1",
        "the rub was allowed to win\n{rub_text}"
    );
    let rub_lead = num(&rub_sum, "lead");
    assert!(
        rub_lead > 0.4,
        "the rub was not physically ahead\n{rub_text}"
    );
    let rub_contacts: f64 = field(&rub_sum, "contacts").parse().expect("contacts");
    let expect = 54527.0;
    assert!(
        (rub_contacts - expect).abs() <= expect * 0.08,
        "contacts={rub_contacts} is outside the rubbing pass ({expect} ± 8%)\n{rub_text}"
    );
    let rub_score = num(&rub_sum, "score");
    assert!(
        rub_score < 0.0,
        "score={rub_score} did not spend the lead\n{rub_text}"
    );
    assert!(
        clean_score > rub_score + 5.0,
        "clean score {clean_score} is not clearly above rub score {rub_score}"
    );
}

#[test]
fn live_throttle_has_not_passed_after_two_seconds() {
    let mut child = Command::new(env!("CARGO_BIN_EXE_slip"))
        .args([
            "--body",
            "scenarios/car_basic.bsn",
            "--track",
            "scenarios/tracks/oval.track",
            "--ai",
            "1",
            "--grid-gap",
            "8",
            "--live",
            "--duration",
            "2",
            "--ai-params",
            "scenarios/slip/ai.params",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn slip");
    let mut stdin = child.stdin.take().unwrap();
    let stdout = std::io::BufReader::new(child.stdout.take().unwrap());
    let mut saw_obs = false;
    let mut lines = Vec::new();
    for line in stdout.lines() {
        let line = line.expect("stdout");
        if let Some(rest) = line.strip_prefix("obs ") {
            assert!(rest.starts_with("t="), "{line}");
            saw_obs = true;
            writeln!(stdin, "1 0 0").expect("control");
        } else {
            lines.push(line);
        }
    }
    let status = child.wait().expect("wait");
    let err = std::io::read_to_string(child.stderr.take().unwrap()).unwrap_or_default();
    let text = lines.join("\n");
    assert!(status.success(), "exit {status:?}\n{text}\n{err}");
    assert!(saw_obs, "no obs line\n{text}");
    let summary = summary_line(&text);
    assert_eq!(
        field(&summary, "winner"),
        "1",
        "two seconds was enough to score a pass\n{text}"
    );
    assert_eq!(field(&summary, "contacts"), "0", "the cars touched\n{text}");
    assert!(
        num(&summary, "score") < 0.0,
        "a gap behind scored as a pass\n{text}"
    );
    near(
        &text,
        "player progress_m",
        num(car_line(&text, 0), "progress_m"),
        -19.194223,
        0.05,
    );
    near(
        &text,
        "ai progress_m",
        num(car_line(&text, 1), "progress_m"),
        -11.194223,
        0.05,
    );
}

#[test]
fn a_bad_flag_is_refused() {
    let out = Command::new(env!("CARGO_BIN_EXE_slip"))
        .arg("--nope")
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    assert!(out.stdout.is_empty());
}
