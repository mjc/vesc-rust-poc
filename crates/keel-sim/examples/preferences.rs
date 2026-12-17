//! Blinded within-rider preference study tools for controller comparisons.
//!
//! # Protocol
//!
//! This tool prepares a scoring sheet and analyzes observations; it does not qualify
//! hardware or prescribe a safe test speed. Use only candidates qualified through
//! the separate hardware process. Before riding, declare the comparison, route and
//! context definitions, matching tolerances, repetitions, smallest change of interest,
//! and stop criteria. Match each pair for route, direction, travel direction, tire,
//! pressure, stance, load, speed window, surface and environmental conditions. Mark
//! unmatched pairs and omit them from preference estimates while retaining their
//! record. Stop on any predeclared criterion, discomfort, loss of control, or rider
//! request. Record physical failures and stop events separately from subjective scores.
//!
//! Record prior riding experience and familiarity with each setup separately by
//! rider ID before familiarization. Keep each rider’s choices visible even when
//! two riders disagree about the same setup.
//! Familiarize the rider with each qualified setup before scoring. Conceal the setup
//! mapping behind labels X and Y; counterbalance pair order X/Y and Y/X across riders
//! and contexts. Include identical X/X pairs as attention and repeatability controls,
//! plus a later repeat after the rider has learned the route. Collect ratings and the
//! forced choice before revealing telemetry or the label mapping. Permit ties and
//! uncertainty; never pressure a rider to choose. The schedule randomizes five pairs in each
//! order within every context.
//!
//! Score each side separately: push to initiate, push to sustain, desired push
//! (more/same/less), edge-change effort, line corrections, unwanted movement,
//! confidence, predictability, physical fatigue and concentration. Use 1–7 scales
//! where 1 is low and 7 high, and describe the scale anchors to riders consistently.
//! Analyze each rider by context before any group summary. A 7-in-10 preference is
//! only a preference signal, never evidence of recovery, safety or physical success.
//! Preserve reversals between contexts, disagreement between riders, tied choices,
//! order effects and uncertainty. Repeated, concordant choices report the smallest
//! observed X/Y rating step and its count as a descriptive resolution bound, never a
//! population-level just-noticeable difference from this small study.
//!
//! # Commands
//!
//! `preferences protocol [RIDER_COUNT] [SEED]` prints a seeded, counterbalanced
//! assignment. Record the seed to reproduce the order.
//! `preferences sheet` prints the paired CSV header and scale instructions.
//! `preferences dry-run` analyzes synthetic observations covering ties, reversed
//! preferences, order effects, an effort reversal by context, and repeats.
//! `preferences analyze FILE.csv` validates and analyzes actual or synthetic rows.
//! See `--help` for the CSV contract. Subjective outcomes remain pending until real
//! observations are collected.

#[cfg(test)]
#[path = "preferences/tests.rs"]
mod tests;

use std::{collections::BTreeMap, env, fs, process::ExitCode};

const CONTEXTS: [&str; 6] = [
    "cruise",
    "climb",
    "braking",
    "carving",
    "line_holding",
    "uneven_surface",
];
const HEADER: &str = "rider,context,pair,repeat,order,arm,setup,choice,matched,match_note,initiate,sustain,want_entry,want_hold,edge_change,line_corrections,unwanted_movement,confidence,predictability,fatigue,concentration,physical_failure,stop_event";
const HELP: &str = "preferences sheet
preferences protocol [RIDER_COUNT] [SEED]
preferences dry-run
preferences analyze FILE.csv

Use one row per blinded arm. Each pair needs X and Y with the same order (XY or YX),
choice (X, Y, TIE, UNSURE) and matched flag (true or false). Keep X and Y mapped
to the same setups throughout each comparison. Use identical setups for controls.
Use repeat 1 for the ten primary pairs and reuse the pair ID with repeat 2 for
the later repeat. Record the seed. Keep the setup key separate from the rider.

Rate each item from 1 (low) to 7 (high). Record desired effort separately for
entry and hold as MORE, SAME or LESS. Leave missing ratings blank. Use one line
per observation and quote fields containing commas. Record stops and failures
even for excluded pairs. Collect ratings before showing telemetry.";
#[derive(Clone, Debug)]
struct Observation {
    rider: String,
    context: String,
    pair: String,
    repeat: u32,
    order: String,
    arm: String,
    setup: String,
    choice: String,
    matched: bool,
    match_note: String,
    ratings: [Option<u8>; 9],
    want: [String; 2],
    physical_failure: String,
    stop_event: String,
}

#[derive(Debug)]
struct Comparison {
    key: (String, String, String, u32),
    order: String,
    choice: String,
    matched: bool,
    aa: bool,
    a: Observation,
    b: Observation,
}

fn csv_fields(line: &str) -> Result<Vec<String>, String> {
    let mut fields = Vec::new();
    let mut field = String::new();
    let mut chars = line.chars().peekable();
    let mut quoted = false;
    while let Some(ch) = chars.next() {
        match ch {
            '"' if quoted && chars.peek() == Some(&'"') => {
                field.push('"');
                chars.next();
            }
            '"' => quoted = !quoted,
            ',' if !quoted => fields.push(std::mem::take(&mut field)),
            _ => field.push(ch),
        }
    }
    if quoted {
        return Err("unterminated quoted CSV field".into());
    }
    fields.push(field);
    Ok(fields)
}

fn parse_rows(input: &str) -> Result<Vec<Observation>, String> {
    let mut lines = input.lines().filter(|line| !line.trim().is_empty());
    let header = lines.next().ok_or("missing CSV header")?;
    let expected = HEADER;
    if header.trim() != expected {
        return Err(format!("unexpected CSV header; expected: {expected}"));
    }
    let mut rows = Vec::new();
    for (index, line) in lines.enumerate() {
        let fields = csv_fields(line).map_err(|e| format!("line {}: {e}", index + 2))?;
        if fields.len() != 23 {
            return Err(format!(
                "line {}: expected 23 columns, got {}",
                index + 2,
                fields.len()
            ));
        }
        let col = |n: usize| fields[n].trim().to_string();
        let repeat = col(3)
            .parse::<u32>()
            .map_err(|_| format!("line {}: repeat must be a positive integer", index + 2))?;
        if repeat == 0 {
            return Err(format!("line {}: repeat must be positive", index + 2));
        }
        let order = col(4);
        let arm = col(5);
        let setup = col(6);
        let choice = col(7).to_ascii_uppercase();
        if !["XY", "YX"].contains(&order.as_str()) {
            return Err(format!("line {}: order must be XY or YX", index + 2));
        }
        if !["X", "Y"].contains(&arm.as_str()) {
            return Err(format!("line {}: arm must be X or Y", index + 2));
        }
        if !["X", "Y", "TIE", "UNSURE"].contains(&choice.as_str()) {
            return Err(format!("line {}: invalid choice", index + 2));
        }
        let context = col(1);
        if !CONTEXTS.contains(&context.as_str()) {
            return Err(format!("line {}: unknown context {context}", index + 2));
        }
        let matched = match col(8).to_ascii_lowercase().as_str() {
            "true" => true,
            "false" => false,
            _ => return Err(format!("line {}: matched must be true or false", index + 2)),
        };
        let mut ratings = [None; 9];
        for (slot, column) in ratings.iter_mut().zip([10, 11, 14, 15, 16, 17, 18, 19, 20]) {
            *slot = match col(column).as_str() {
                "" => None,
                value => {
                    let score = value.parse::<u8>().map_err(|_| {
                        format!("line {}: ratings must be integers from 1 to 7", index + 2)
                    })?;
                    if !(1..=7).contains(&score) {
                        return Err(format!(
                            "line {}: rating {score} is outside 1..=7",
                            index + 2
                        ));
                    }
                    Some(score)
                }
            };
        }
        if col(0).is_empty() || col(2).is_empty() || setup.is_empty() {
            return Err(format!("line {}: missing rider, pair or setup", index + 2));
        }
        let want = [12, 13].map(|i| col(i).to_ascii_uppercase());
        for want in &want {
            if !["", "MORE", "SAME", "LESS"].contains(&want.as_str()) {
                return Err(format!(
                    "line {}: want must be MORE, SAME, LESS, or blank",
                    index + 2
                ));
            }
        }
        rows.push(Observation {
            rider: col(0),
            context,
            pair: col(2),
            repeat,
            order,
            arm,
            setup,
            choice,
            matched,
            match_note: col(9),
            ratings,
            want,
            physical_failure: col(21),
            stop_event: col(22),
        });
    }
    if rows.is_empty() {
        return Err("CSV has no observations".into());
    }
    Ok(rows)
}

fn comparisons(rows: Vec<Observation>) -> Result<Vec<Comparison>, String> {
    let mut groups: BTreeMap<(String, String, String, u32), Vec<Observation>> = BTreeMap::new();
    for row in rows {
        groups
            .entry((
                row.rider.clone(),
                row.context.clone(),
                row.pair.clone(),
                row.repeat,
            ))
            .or_default()
            .push(row);
    }
    let mut out = Vec::new();
    for (key, group) in groups {
        if group.len() != 2 {
            return Err(format!("pair {key:?} must have exactly two arm rows"));
        }
        let x = group
            .iter()
            .find(|r| r.arm == "X")
            .ok_or_else(|| format!("pair {key:?} is missing X"))?
            .clone();
        let y = group
            .iter()
            .find(|r| r.arm == "Y")
            .ok_or_else(|| format!("pair {key:?} is missing Y"))?
            .clone();
        if x.order != y.order || x.choice != y.choice || x.matched != y.matched {
            return Err(format!(
                "pair {key:?} has inconsistent order, choice, or match flag"
            ));
        }
        let (a, b) = (x, y);
        let aa = a.setup == b.setup;
        out.push(Comparison {
            key,
            order: a.order.clone(),
            choice: a.choice.clone(),
            matched: a.matched,
            aa,
            a,
            b,
        });
    }
    // A swapped setup mapping would invert a preference on a repeated pair.
    let mut assignments = BTreeMap::new();
    for c in out.iter().filter(|c| !c.aa) {
        let key = (&c.key.0, &c.key.1);
        let mapping = (&c.a.setup, &c.b.setup);
        if let Some(first) = assignments.insert(key, mapping)
            && first != mapping
        {
            return Err(format!(
                "different X/Y setups for rider {} in {}",
                c.key.0, c.key.1
            ));
        }
    }
    Ok(out)
}

fn eligible(c: &Comparison) -> bool {
    c.matched
        && !c.aa
        && [&c.a, &c.b]
            .iter()
            .all(|r| r.physical_failure.is_empty() && r.stop_event.is_empty())
}

fn screen(pairs: &[&Comparison]) -> &'static str {
    let primary: Vec<_> = pairs.iter().filter(|c| c.key.3 == 1).collect();
    if primary.len() != 10 {
        return "need_10_pairs";
    }
    if primary.iter().filter(|c| c.order == "XY").count() != 5 {
        return "unbalanced";
    }
    ["X", "Y"]
        .into_iter()
        .find(|label| primary.iter().filter(|c| c.choice == *label).count() >= 7)
        .unwrap_or("none")
}

fn repeats(eligible: &[&Comparison]) -> [String; 3] {
    let mut repeat_total = 0;
    let mut repeat_same = 0;
    for i in 0..eligible.len() {
        for j in i + 1..eligible.len() {
            if eligible[i].key.2 == eligible[j].key.2 {
                repeat_total += 1;
                repeat_same += usize::from(eligible[i].choice == eligible[j].choice);
            }
        }
    }
    let repeat_step = |idx: usize| -> String {
        let mut steps = Vec::new();
        for i in 0..eligible.len() {
            for j in i + 1..eligible.len() {
                let first = eligible[i];
                let second = eligible[j];
                if first.key.2 != second.key.2
                    || (first.choice != "X" && first.choice != "Y")
                    || first.choice != second.choice
                {
                    continue;
                }
                let delta = |c: &Comparison| {
                    Some(i16::from(c.b.ratings[idx]?) - i16::from(c.a.ratings[idx]?))
                };
                if let (Some(a), Some(b)) = (delta(first), delta(second))
                    && a * b > 0
                {
                    steps.push(a.unsigned_abs().min(b.unsigned_abs()));
                }
            }
        }
        match steps.iter().min() {
            Some(step) => format!("{step} (n={})", steps.len()),
            None => "n/a (n=0)".into(),
        }
    };
    [
        format!("{repeat_same}/{repeat_total}"),
        repeat_step(0),
        repeat_step(1),
    ]
}

fn describe(comparisons: &[Comparison]) {
    println!(
        "Subjective preference analysis (preference signal only; physical qualification is separate)"
    );
    println!(
        "rider,context,eligible_pairs,X_choices,Y_choices,ties,unsure,repeat_agreement,min_repeat_XY_initiate_step,min_repeat_XY_sustain_step,X_entry_more_same_less,Y_entry_more_same_less,X_hold_more_same_less,Y_hold_more_same_less,mean_delta_Y_minus_X_initiate,mean_delta_Y_minus_X_sustain,mean_delta_edge_change,mean_delta_line_corrections,mean_delta_unwanted_movement,mean_delta_confidence,mean_delta_predictability,mean_delta_fatigue,mean_delta_concentration,order_XY_X_vs_Y,order_YX_X_vs_Y,AA_controls,preference_signal_7_of_10"
    );
    let mut keys = BTreeMap::<(String, String), Vec<&Comparison>>::new();
    for c in comparisons {
        keys.entry((c.key.0.clone(), c.key.1.clone()))
            .or_default()
            .push(c);
    }
    for ((rider, context), list) in keys {
        describe_context(&rider, &context, &list);
    }
    println!(
        "Order counts show choices by presentation sequence; interpret imbalance as possible order effect, not a correction. Repeats report exact-choice agreement and the smallest raw X/Y rating step among concordant repeats with complete ratings; this is descriptive only. Missing or unmatched pairs are excluded from preference tallies."
    );
    println!("Physical events (kept separate from ratings):");
    for c in comparisons {
        for row in [&c.a, &c.b] {
            if !row.physical_failure.is_empty() || !row.stop_event.is_empty() {
                println!(
                    "rider={},context={},pair={},repeat={},arm={},failure={},stop={}",
                    row.rider,
                    row.context,
                    row.pair,
                    row.repeat,
                    row.arm,
                    row.physical_failure,
                    row.stop_event
                );
            }
        }
    }
    println!(
        "No real preference result is inferred from synthetic rows. Report reversals by inspecting each rider across contexts; preserve rider disagreement rather than averaging it away."
    );
}

fn describe_context(rider: &str, context: &str, list: &[&Comparison]) {
    let eligible: Vec<_> = list.iter().copied().filter(|c| eligible(c)).collect();
    let counts = |filter: &str| eligible.iter().filter(|c| c.choice == filter).count();
    let want_counts = |arm: fn(&Comparison) -> &Observation, phase: usize| {
        ["MORE", "SAME", "LESS"]
            .map(|want| {
                eligible
                    .iter()
                    .filter(|c| arm(c).want[phase] == want)
                    .count()
                    .to_string()
            })
            .join("/")
    };

    let [agreement, initiate_step, sustain_step] = repeats(&eligible);
    let mean_delta = |idx: usize| -> String {
        let values: Vec<f64> = eligible
            .iter()
            .filter_map(|c| Some(f64::from(c.b.ratings[idx]?) - f64::from(c.a.ratings[idx]?)))
            .collect();
        if values.is_empty() {
            "n/a".into()
        } else {
            format!(
                "{:.2} (n={} range {:.0}..{:.0})",
                values.iter().sum::<f64>()
                    / f64::from(u32::try_from(values.len()).expect("rating sample count")),
                values.len(),
                values.iter().copied().fold(f64::INFINITY, f64::min),
                values.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            )
        }
    };
    let order_choices = |order: &str| {
        ["X", "Y"]
            .map(|arm| {
                eligible
                    .iter()
                    .filter(|c| c.order == order && c.choice == arm)
                    .count()
                    .to_string()
            })
            .join("/")
    };
    let aa = list.iter().filter(|c| c.aa).count();
    let signal = screen(&eligible);
    let deltas: Vec<_> = (0..9).map(mean_delta).collect();
    let fields = [
        eligible.len().to_string(),
        counts("X").to_string(),
        counts("Y").to_string(),
        counts("TIE").to_string(),
        counts("UNSURE").to_string(),
        agreement,
        initiate_step,
        sustain_step,
        want_counts(|c| &c.a, 0),
        want_counts(|c| &c.b, 0),
        want_counts(|c| &c.a, 1),
        want_counts(|c| &c.b, 1),
        deltas[0].clone(),
        deltas[1].clone(),
        deltas[2].clone(),
        deltas[3].clone(),
        deltas[4].clone(),
        deltas[5].clone(),
        deltas[6].clone(),
        deltas[7].clone(),
        deltas[8].clone(),
        order_choices("XY"),
        order_choices("YX"),
        aa.to_string(),
        signal.to_string(),
    ];
    println!("{rider},{context},{}", fields.join(","));
    for c in list.iter().filter(|c| !c.matched) {
        println!(
            "dropped_unmatched,{},{},{},{}",
            rider, context, c.key.2, c.a.match_note
        );
    }
}

fn protocol(riders: u32, seed: u32) {
    println!("rider,context,trial,comparison,order,seed");
    for rider in 1..=riders {
        for (context_index, context) in CONTEXTS.iter().enumerate() {
            let mut state = seed
                ^ rider.wrapping_mul(0x9e37_79b9)
                ^ u32::try_from(context_index)
                    .expect("six contexts")
                    .wrapping_mul(0x85eb_ca6b);
            if state == 0 {
                state = 0xa341_316c;
            }
            let mut orders = vec!["XY"; 5];
            orders.extend(["YX"; 5]);
            for i in (1..orders.len()).rev() {
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                orders.swap(i, state as usize % (i + 1));
            }
            let control_order = if state & 1 == 0 { "XY" } else { "YX" };
            // Ten candidate comparisons permit a 7-of-10 preference signal;
            // follow them with an A/A control and a later learning repeat.
            let later = if orders[0] == "XY" { "YX" } else { "XY" };
            for (trial, order) in orders.into_iter().chain([control_order, later]).enumerate() {
                let comparison = match trial {
                    10 => "AA_REPEAT",
                    11 => "LATE_REPEAT",
                    _ => "AB",
                };
                println!(
                    "R{rider:02},{context},{},{comparison},{order},{seed}",
                    trial + 1
                );
            }
        }
    }
}

fn sheet() {
    println!("{HEADER}");
    eprintln!(
        "Rate each item from 1 to 7. For entry and hold, record MORE, SAME or LESS. See --help for pairing rules."
    );
}

fn synthetic_csv() -> String {
    let header = HEADER;
    let mut csv = format!("{header}\n");
    let trials = [
        ("R1", "cruise", "c1", 1, "XY", "X", true, 3, 3, "LESS"),
        ("R1", "climb", "c2", 1, "YX", "Y", true, 6, 6, "MORE"),
        ("R2", "carving", "c3", 1, "XY", "TIE", true, 4, 4, "SAME"),
        ("R2", "carving", "c3", 2, "YX", "Y", true, 4, 5, "SAME"),
        ("R3", "braking", "c4", 1, "XY", "Y", true, 4, 5, "MORE"),
        ("R3", "braking", "c10", 1, "XY", "Y", true, 4, 5, "MORE"),
        ("R3", "braking", "c5", 1, "YX", "X", true, 5, 4, "LESS"),
        (
            "R4",
            "line_holding",
            "c6",
            1,
            "XY",
            "X",
            false,
            3,
            4,
            "SAME",
        ),
        (
            "R4",
            "uneven_surface",
            "c7",
            1,
            "YX",
            "TIE",
            true,
            4,
            4,
            "SAME",
        ),
        ("R7", "cruise", "c11", 1, "XY", "Y", true, 3, 4, "MORE"),
        ("R6", "cruise", "c9", 1, "YX", "UNSURE", true, 4, 4, "SAME"),
        ("R5", "cruise", "c8", 1, "XY", "X", true, 3, 4, "LESS"),
        ("R5", "cruise", "c8", 2, "YX", "X", true, 3, 4, "LESS"),
    ];
    for (rider, context, pair, repeat, order, choice, matched, a_init, b_init, want) in trials {
        for arm in ["X", "Y"] {
            let (setup, init, sustain) = if arm == "X" {
                (
                    if pair == "c7" {
                        "same-setup"
                    } else {
                        "setup-x"
                    },
                    a_init,
                    a_init,
                )
            } else {
                (
                    if pair == "c7" {
                        "same-setup"
                    } else {
                        "setup-y"
                    },
                    b_init,
                    b_init,
                )
            };
            let vals = [
                rider,
                context,
                pair,
                &repeat.to_string(),
                order,
                arm,
                setup,
                choice,
                if matched { "true" } else { "false" },
                if matched { "" } else { "surface changed" },
                &init.to_string(),
                &sustain.to_string(),
                want,
                if pair == "c8" { "SAME" } else { want },
                "3",
                "2",
                "2",
                "5",
                "5",
                "3",
                "4",
                if pair == "c4" {
                    "wheel slip observed"
                } else {
                    ""
                },
                if pair == "c4" {
                    "stopped per protocol"
                } else {
                    ""
                },
            ];
            csv.push_str(&vals.join(","));
            csv.push('\n');
        }
    }
    csv
}

fn dry_run() -> Result<(), String> {
    let csv = synthetic_csv();
    println!("Synthetic demonstration only; no ride or preference evidence.\n");
    let rows = parse_rows(&csv)?;
    describe(&comparisons(rows)?);
    Ok(())
}

fn run() -> Result<(), String> {
    let args: Vec<_> = env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None | Some("--help" | "-h" | "help") => {
            println!("{HELP}\n\n{HEADER}");
            Ok(())
        }
        Some("sheet") => {
            sheet();
            Ok(())
        }
        Some("protocol") => {
            if args.len() > 3 {
                return Err("protocol accepts a rider count and seed".into());
            }
            let count = args
                .get(1)
                .map(|s| {
                    s.parse::<u32>()
                        .map_err(|_| "rider count must be a positive integer".to_string())
                })
                .transpose()?
                .unwrap_or(6);
            let seed = args
                .get(2)
                .map(|s| {
                    s.parse::<u32>()
                        .map_err(|_| "seed must be an unsigned 32-bit integer".to_string())
                })
                .transpose()?
                .unwrap_or(1);
            if count == 0 {
                return Err("rider count must be positive".into());
            }
            protocol(count, seed);
            Ok(())
        }
        Some("dry-run") => dry_run(),
        Some("analyze") => {
            let path = args.get(1).ok_or("analyze requires a CSV path")?;
            if args.len() != 2 {
                return Err("analyze accepts exactly one CSV path".into());
            }
            let input = fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
            describe(&comparisons(parse_rows(&input)?)?);
            Ok(())
        }
        Some(command) => Err(format!("unknown command {command:?}\n\n{HELP}")),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}
