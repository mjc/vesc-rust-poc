#![deny(warnings, clippy::pedantic)]

//! Offline Phase 2 CSV episode scorer for `fob-contact-log` captures.

use std::fmt::Write as _;
use std::fs;
use std::num::NonZeroU64;
use std::path::PathBuf;

use float_out_boy_protocol::trail_contact::ContactRegime;
use serde::Serialize;

use crate::FobError;

const EXPECTED_CSV_HEADER: &str = "host_elapsed_ms,device_time_us,interval_sample_count,reset_generation,regime_latest,valid_latest,flags_latest,flags_latched,normal_load_g_latest,obstacle_memory_latest,traction_coupling_min,runaway_spin_max,obstacle_contact_max,admittance_excess_max_mps2,slip_med_max_mps2,kinematics_aid_trust_latest,apparent_mass_ratio_latest,unloaded_spin_episodes,airborne_episodes,obstacle_episodes_total,obstacle_episodes_ge_80ms,obstacle_max_episode_ms,unloaded_spin_max_episode_ms";
const EXPECTED_COLUMN_COUNT: usize = 23;
const CONTROL_RATE_HZ: f64 = 500.0;
const CRUISE_MIN_ACTIVE_S: f64 = 600.0;
const CRUISE_MAX_OBSTACLE_BRIEF_PER_10M: f64 = 1.0;
const TEN_MINUTES_S: f64 = 600.0;
const DEFAULT_RECALL_MIN_REPS: NonZeroU64 = NonZeroU64::MIN.saturating_add(4);

/// Episode class targeted by `--recall <spin|air|obstacle>`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RecallClass {
    /// Unloaded runaway wheelspin episodes (`unloaded_spin_episodes`).
    Spin,
    /// Confirmed airborne episodes (`airborne_episodes`).
    Air,
    /// Obstacle contact episodes (`obstacle_episodes_total`).
    Obstacle,
}

impl RecallClass {
    fn as_str(self) -> &'static str {
        match self {
            Self::Spin => "spin",
            Self::Air => "air",
            Self::Obstacle => "obstacle",
        }
    }
}

/// Output format selected for `vescpkg-fob contact-score`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ScoreOutputFormat {
    /// Emit a human-readable summary report.
    #[default]
    Human,
    /// Emit machine-readable JSON [`ContactScoreReport`] to stdout.
    Json,
}

/// Configuration for `--cruise-gate`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CruiseGateConfig {
    /// Waive the `600.0 s` minimum active duration requirement.
    pub allow_short: bool,
}

/// Configuration for `--recall <spin|air|obstacle>`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RecallGateConfig {
    /// Episode class targeted by the recall gate.
    pub class: RecallClass,
    /// Minimum episode count required to pass (default `5`).
    pub min_reps: NonZeroU64,
}

/// Validated CLI options for `vescpkg-fob contact-score`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScoreOptions {
    input_paths: Vec<PathBuf>,
    cruise_gate: Option<CruiseGateConfig>,
    recall: Option<RecallGateConfig>,
    output: ScoreOutputFormat,
}

impl ScoreOptions {
    /// Construct validated scoring options from a non-empty list of input CSV paths.
    ///
    /// # Errors
    ///
    /// Returns [`FobError::InvalidInput`] when `input_paths` is empty.
    pub fn try_new(
        input_paths: Vec<PathBuf>,
        cruise_gate: Option<CruiseGateConfig>,
        recall: Option<RecallGateConfig>,
        output: ScoreOutputFormat,
    ) -> Result<Self, FobError> {
        if input_paths.is_empty() {
            return Err(FobError::invalid_input(
                "at least one CSV input path is required",
            ));
        }
        Ok(Self {
            input_paths,
            cruise_gate,
            recall,
            output,
        })
    }

    /// Input CSV file paths captured by `fob-contact-log`.
    #[must_use]
    pub fn input_paths(&self) -> &[PathBuf] {
        &self.input_paths
    }

    /// Cruise false-positive gate configuration, when enabled.
    #[must_use]
    pub const fn cruise_gate(&self) -> Option<CruiseGateConfig> {
        self.cruise_gate
    }

    /// Recall gate configuration, when enabled.
    #[must_use]
    pub const fn recall(&self) -> Option<RecallGateConfig> {
        self.recall
    }

    /// Selected output format.
    #[must_use]
    pub const fn output(&self) -> ScoreOutputFormat {
        self.output
    }
}

/// Aggregated metrics for one contiguous `reset_generation` segment inside a CSV file.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ContactScoreSegment {
    /// Zero-based index of the input CSV file.
    pub file_index: usize,
    /// Zero-based index of this `reset_generation` segment within the file.
    pub segment_index: usize,
    /// Firmware `reset_generation` value for all rows in this segment.
    pub reset_generation: u16,
    /// Number of command `48` CSV poll rows in this segment.
    pub polls: u64,
    /// Sum of `interval_sample_count` control ticks in this segment.
    pub control_ticks: u64,
    /// Active observer seconds (`control_ticks as f64 / 500.0`).
    pub active_s: f64,
    /// Sum of `unloaded_spin_episodes` in this segment.
    pub unloaded_spin_episodes: u64,
    /// Sum of `airborne_episodes` in this segment.
    pub airborne_episodes: u64,
    /// Sum of `obstacle_episodes_total` in this segment.
    pub obstacle_episodes_total: u64,
    /// Sum of `obstacle_episodes_ge_80ms` in this segment.
    pub obstacle_episodes_ge_80ms: u64,
    /// Maximum `obstacle_max_episode_ms` observed in this segment.
    pub obstacle_max_episode_ms: u16,
    /// Maximum `unloaded_spin_max_episode_ms` observed in this segment.
    pub unloaded_spin_max_episode_ms: u16,
    /// Bitwise OR of `flags_latched` across all rows in this segment.
    pub flags_latched: u16,
    /// Maximum finite `runaway_spin_max` observed in this segment.
    pub runaway_spin_max: Option<f64>,
    /// Maximum finite `obstacle_contact_max` observed in this segment.
    pub obstacle_contact_max: Option<f64>,
    /// Minimum finite `traction_coupling_min` observed in this segment.
    pub traction_coupling_min: Option<f64>,
    /// Maximum finite `admittance_excess_max_mps2` observed in this segment.
    pub admittance_excess_max_mps2: Option<f64>,
}

/// Gate evaluation summary included when `--cruise-gate` or `--recall` is requested.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct ContactScoreGateResult {
    /// `true` when all requested gates passed.
    pub passed: bool,
    /// Human-readable gate failure reasons (empty when `passed` is `true`).
    pub failures: Vec<String>,
}

/// Complete aggregate and per-segment report emitted by `vescpkg-fob contact-score`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ContactScoreReport {
    /// Input CSV file paths in CLI order.
    pub files: Vec<String>,
    /// Total command `48` poll rows across all input files.
    pub polls: u64,
    /// Total control ticks (`interval_sample_count` sum) across all input files.
    pub control_ticks: u64,
    /// Total active observer seconds (`control_ticks as f64 / 500.0`).
    pub active_s: f64,
    /// Total unloaded spin episodes across all files.
    pub unloaded_spin_episodes: u64,
    /// Total airborne episodes across all files.
    pub airborne_episodes: u64,
    /// Total obstacle episodes across all files.
    pub obstacle_episodes_total: u64,
    /// Total obstacle episodes lasting `>= 80 ms` across all files.
    pub obstacle_episodes_ge_80ms: u64,
    /// Brief (`< 80 ms`) obstacle episodes (`obstacle_episodes_total.saturating_sub(obstacle_episodes_ge_80ms)`).
    pub obstacle_brief_episodes: u64,
    /// Normalized brief obstacle episode rate per 10 minutes (`600.0 s`) of active observer time.
    pub obstacle_brief_per_10m: f64,
    /// Maximum `obstacle_max_episode_ms` across all files.
    pub obstacle_max_episode_ms: u16,
    /// Maximum `unloaded_spin_max_episode_ms` across all files.
    pub unloaded_spin_max_episode_ms: u16,
    /// Bitwise OR of `flags_latched` across all files.
    pub flags_latched: u16,
    /// Maximum finite `runaway_spin_max` across all files.
    pub runaway_spin_max: Option<f64>,
    /// Maximum finite `obstacle_contact_max` across all files.
    pub obstacle_contact_max: Option<f64>,
    /// Minimum finite `traction_coupling_min` across all files.
    pub traction_coupling_min: Option<f64>,
    /// Maximum finite `admittance_excess_max_mps2` across all files.
    pub admittance_excess_max_mps2: Option<f64>,
    /// Contiguous `reset_generation` segments across all input files.
    pub segments: Vec<ContactScoreSegment>,
    /// Optional gate evaluation when `--cruise-gate` or `--recall` was requested.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gate: Option<ContactScoreGateResult>,
}

#[derive(Debug, Clone, Copy)]
struct ParsedRow {
    interval_sample_count: u16,
    reset_generation: u16,
    flags_latched: u16,
    traction_coupling_min: f64,
    runaway_spin_max: f64,
    obstacle_contact_max: f64,
    admittance_excess_max_mps2: f64,
    unloaded_spin_episodes: u16,
    airborne_episodes: u16,
    obstacle_episodes_total: u16,
    obstacle_episodes_ge_80ms: u16,
    obstacle_max_episode_ms: u16,
    unloaded_spin_max_episode_ms: u16,
}

#[derive(Debug, Clone)]
struct SegmentAccumulator {
    file_index: usize,
    segment_index: usize,
    reset_generation: u16,
    polls: u64,
    control_ticks: u64,
    unloaded_spin_episodes: u64,
    airborne_episodes: u64,
    obstacle_episodes_total: u64,
    obstacle_episodes_ge_80ms: u64,
    obstacle_max_episode_ms: u16,
    unloaded_spin_max_episode_ms: u16,
    flags_latched: u16,
    runaway_spin_max: Option<f64>,
    obstacle_contact_max: Option<f64>,
    traction_coupling_min: Option<f64>,
    admittance_excess_max_mps2: Option<f64>,
}

impl SegmentAccumulator {
    fn new(file_index: usize, segment_index: usize, reset_generation: u16) -> Self {
        Self {
            file_index,
            segment_index,
            reset_generation,
            polls: 0,
            control_ticks: 0,
            unloaded_spin_episodes: 0,
            airborne_episodes: 0,
            obstacle_episodes_total: 0,
            obstacle_episodes_ge_80ms: 0,
            obstacle_max_episode_ms: 0,
            unloaded_spin_max_episode_ms: 0,
            flags_latched: 0,
            runaway_spin_max: None,
            obstacle_contact_max: None,
            traction_coupling_min: None,
            admittance_excess_max_mps2: None,
        }
    }

    fn push_row(&mut self, row: ParsedRow) {
        self.polls = self.polls.saturating_add(1);
        self.control_ticks = self
            .control_ticks
            .saturating_add(u64::from(row.interval_sample_count));
        self.unloaded_spin_episodes = self
            .unloaded_spin_episodes
            .saturating_add(u64::from(row.unloaded_spin_episodes));
        self.airborne_episodes = self
            .airborne_episodes
            .saturating_add(u64::from(row.airborne_episodes));
        self.obstacle_episodes_total = self
            .obstacle_episodes_total
            .saturating_add(u64::from(row.obstacle_episodes_total));
        self.obstacle_episodes_ge_80ms = self
            .obstacle_episodes_ge_80ms
            .saturating_add(u64::from(row.obstacle_episodes_ge_80ms));
        self.obstacle_max_episode_ms = self
            .obstacle_max_episode_ms
            .max(row.obstacle_max_episode_ms);
        self.unloaded_spin_max_episode_ms = self
            .unloaded_spin_max_episode_ms
            .max(row.unloaded_spin_max_episode_ms);
        self.flags_latched |= row.flags_latched;
        update_max_finite(&mut self.runaway_spin_max, row.runaway_spin_max);
        update_max_finite(&mut self.obstacle_contact_max, row.obstacle_contact_max);
        update_min_finite(&mut self.traction_coupling_min, row.traction_coupling_min);
        update_max_finite(
            &mut self.admittance_excess_max_mps2,
            row.admittance_excess_max_mps2,
        );
    }

    fn finish(self) -> ContactScoreSegment {
        ContactScoreSegment {
            file_index: self.file_index,
            segment_index: self.segment_index,
            reset_generation: self.reset_generation,
            polls: self.polls,
            control_ticks: self.control_ticks,
            active_s: u64_to_f64(self.control_ticks) / CONTROL_RATE_HZ,
            unloaded_spin_episodes: self.unloaded_spin_episodes,
            airborne_episodes: self.airborne_episodes,
            obstacle_episodes_total: self.obstacle_episodes_total,
            obstacle_episodes_ge_80ms: self.obstacle_episodes_ge_80ms,
            obstacle_max_episode_ms: self.obstacle_max_episode_ms,
            unloaded_spin_max_episode_ms: self.unloaded_spin_max_episode_ms,
            flags_latched: self.flags_latched,
            runaway_spin_max: self.runaway_spin_max,
            obstacle_contact_max: self.obstacle_contact_max,
            traction_coupling_min: self.traction_coupling_min,
            admittance_excess_max_mps2: self.admittance_excess_max_mps2,
        }
    }
}

/// Entrypoint for `vescpkg-fob contact-score`.
///
/// # Errors
///
/// Returns an error when CLI flags, input CSV files, or requested cruise/recall gates fail.
pub fn run_fob_contact_score(args: &[String]) -> Result<(), FobError> {
    let opts = parse_args(args)?;
    let mut sources = Vec::with_capacity(opts.input_paths().len());
    for path in opts.input_paths() {
        let text = fs::read_to_string(path)
            .map_err(|err| FobError::io(format!("failed to read `{}`", path.display()), err))?;
        sources.push((path.to_string_lossy().into_owned(), text));
    }
    let report = score_csv_sources(&sources, &opts)?;
    match opts.output() {
        ScoreOutputFormat::Json => {
            let json = serde_json::to_string_pretty(&report)
                .map_err(|err| FobError::json("failed to encode score JSON", err))?;
            println!("{json}");
        }
        ScoreOutputFormat::Human => {
            print!("{}", format_human_report(&report));
        }
    }
    if let Some(gate) = &report.gate
        && !gate.passed
    {
        return Err(FobError::GateFailed(gate.failures.clone()));
    }
    Ok(())
}

fn parse_min_reps(raw: &str) -> Result<NonZeroU64, FobError> {
    let count = raw
        .parse::<u64>()
        .map_err(|err| FobError::parse_int(format!("invalid --min-reps `{raw}`"), err))?;
    NonZeroU64::new(count)
        .ok_or_else(|| FobError::invalid_input("--min-reps must be greater than zero"))
}

/// Parse CLI arguments for `fob-contact-score`.
///
/// # Errors
///
/// Returns an error on missing paths, invalid flag values, or unknown flags.
pub fn parse_args(args: &[String]) -> Result<ScoreOptions, FobError> {
    let mut input_paths = Vec::new();
    let mut cruise_gate = false;
    let mut allow_short = false;
    let mut recall: Option<RecallClass> = None;
    let mut min_reps: Option<NonZeroU64> = None;
    let mut output = ScoreOutputFormat::Human;

    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if arg == "--cruise-gate" {
            cruise_gate = true;
        } else if arg == "--allow-short" {
            allow_short = true;
        } else if arg == "--json" {
            output = ScoreOutputFormat::Json;
        } else if arg == "--recall" {
            i += 1;
            let val = args
                .get(i)
                .ok_or_else(|| FobError::invalid_input("--recall requires <spin|air|obstacle>"))?;
            recall = Some(parse_recall_class(val)?);
        } else if let Some(val) = arg.strip_prefix("--recall=") {
            recall = Some(parse_recall_class(val)?);
        } else if arg == "--min-reps" {
            i += 1;
            let val = args
                .get(i)
                .ok_or_else(|| FobError::invalid_input("--min-reps requires an integer"))?;
            min_reps = Some(parse_min_reps(val)?);
        } else if let Some(val) = arg.strip_prefix("--min-reps=") {
            min_reps = Some(parse_min_reps(val)?);
        } else if arg.starts_with('-') {
            return Err(FobError::invalid_input(format!("unknown flag `{arg}`")));
        } else {
            input_paths.push(PathBuf::from(arg));
        }
        i += 1;
    }

    if input_paths.is_empty() {
        return Err(FobError::invalid_input(
            "usage: vescpkg-fob contact-score <CSV>... [--cruise-gate] [--allow-short] [--recall <spin|air|obstacle>] [--min-reps <N>] [--json]",
        ));
    }
    if allow_short && !cruise_gate {
        return Err(FobError::invalid_input(
            "--allow-short requires --cruise-gate",
        ));
    }
    if min_reps.is_some() && recall.is_none() {
        return Err(FobError::invalid_input("--min-reps requires --recall"));
    }

    ScoreOptions::try_new(
        input_paths,
        cruise_gate.then_some(CruiseGateConfig { allow_short }),
        recall.map(|class| RecallGateConfig {
            class,
            min_reps: min_reps.unwrap_or(DEFAULT_RECALL_MIN_REPS),
        }),
        output,
    )
}

fn parse_recall_class(raw: &str) -> Result<RecallClass, FobError> {
    match raw {
        "spin" => Ok(RecallClass::Spin),
        "air" => Ok(RecallClass::Air),
        "obstacle" => Ok(RecallClass::Obstacle),
        other => Err(FobError::invalid_input(format!(
            "invalid --recall class `{other}` (expected spin, air, or obstacle)"
        ))),
    }
}

/// Score one or more `(label, csv_text)` inputs into segments, totals, and gate evaluation.
///
/// # Errors
///
/// Returns an error if any input CSV lacks a valid header, has malformed columns, or contains no rows.
pub fn score_csv_sources(
    sources: &[(String, String)],
    opts: &ScoreOptions,
) -> Result<ContactScoreReport, FobError> {
    if sources.is_empty() {
        return Err(FobError::invalid_input(
            "at least one CSV source is required",
        ));
    }

    let mut files = Vec::with_capacity(sources.len());
    let mut segments = Vec::new();
    for (file_index, (label, text)) in sources.iter().enumerate() {
        files.push(label.clone());
        parse_file_segments(file_index, label, text, &mut segments)?;
    }

    let mut polls = 0_u64;
    let mut control_ticks = 0_u64;
    let mut unloaded_spin_episodes = 0_u64;
    let mut airborne_episodes = 0_u64;
    let mut obstacle_episodes_total = 0_u64;
    let mut obstacle_episodes_ge_80ms = 0_u64;
    let mut obstacle_max_episode_ms = 0_u16;
    let mut unloaded_spin_max_episode_ms = 0_u16;
    let mut flags_latched = 0_u16;
    let mut runaway_spin_max = None;
    let mut obstacle_contact_max = None;
    let mut traction_coupling_min = None;
    let mut admittance_excess_max_mps2 = None;

    for seg in &segments {
        polls = polls.saturating_add(seg.polls);
        control_ticks = control_ticks.saturating_add(seg.control_ticks);
        unloaded_spin_episodes = unloaded_spin_episodes.saturating_add(seg.unloaded_spin_episodes);
        airborne_episodes = airborne_episodes.saturating_add(seg.airborne_episodes);
        obstacle_episodes_total =
            obstacle_episodes_total.saturating_add(seg.obstacle_episodes_total);
        obstacle_episodes_ge_80ms =
            obstacle_episodes_ge_80ms.saturating_add(seg.obstacle_episodes_ge_80ms);
        obstacle_max_episode_ms = obstacle_max_episode_ms.max(seg.obstacle_max_episode_ms);
        unloaded_spin_max_episode_ms =
            unloaded_spin_max_episode_ms.max(seg.unloaded_spin_max_episode_ms);
        flags_latched |= seg.flags_latched;
        if let Some(val) = seg.runaway_spin_max {
            update_max_finite(&mut runaway_spin_max, val);
        }
        if let Some(val) = seg.obstacle_contact_max {
            update_max_finite(&mut obstacle_contact_max, val);
        }
        if let Some(val) = seg.traction_coupling_min {
            update_min_finite(&mut traction_coupling_min, val);
        }
        if let Some(val) = seg.admittance_excess_max_mps2 {
            update_max_finite(&mut admittance_excess_max_mps2, val);
        }
    }

    let active_s = u64_to_f64(control_ticks) / CONTROL_RATE_HZ;
    let obstacle_brief_episodes = obstacle_episodes_total.saturating_sub(obstacle_episodes_ge_80ms);
    let obstacle_brief_per_10m = if active_s > 0.0 {
        u64_to_f64(obstacle_brief_episodes) * TEN_MINUTES_S / active_s
    } else if obstacle_brief_episodes == 0 {
        0.0
    } else {
        f64::INFINITY
    };

    let mut report = ContactScoreReport {
        files,
        polls,
        control_ticks,
        active_s,
        unloaded_spin_episodes,
        airborne_episodes,
        obstacle_episodes_total,
        obstacle_episodes_ge_80ms,
        obstacle_brief_episodes,
        obstacle_brief_per_10m,
        obstacle_max_episode_ms,
        unloaded_spin_max_episode_ms,
        flags_latched,
        runaway_spin_max,
        obstacle_contact_max,
        traction_coupling_min,
        admittance_excess_max_mps2,
        segments,
        gate: None,
    };
    report.gate = evaluate_gates(&report, opts);
    Ok(report)
}

fn evaluate_gates(
    report: &ContactScoreReport,
    opts: &ScoreOptions,
) -> Option<ContactScoreGateResult> {
    if opts.cruise_gate.is_none() && opts.recall.is_none() {
        return None;
    }
    let mut failures = Vec::new();
    if let Some(cruise) = opts.cruise_gate {
        if !cruise.allow_short && report.active_s < CRUISE_MIN_ACTIVE_S {
            failures.push(format!(
                "cruise gate: active_s {:.2}s < required {CRUISE_MIN_ACTIVE_S:.1}s",
                report.active_s
            ));
        } else if cruise.allow_short && report.active_s <= 0.0 {
            failures.push(format!(
                "cruise gate: active_s {:.2}s must be > 0.0s",
                report.active_s
            ));
        }
        if report.unloaded_spin_episodes != 0 {
            failures.push(format!(
                "cruise gate: unloaded_spin_episodes={} != 0",
                report.unloaded_spin_episodes
            ));
        }
        if report.airborne_episodes != 0 {
            failures.push(format!(
                "cruise gate: airborne_episodes={} != 0",
                report.airborne_episodes
            ));
        }
        if report.obstacle_episodes_ge_80ms != 0 {
            failures.push(format!(
                "cruise gate: obstacle_episodes_ge_80ms={} != 0",
                report.obstacle_episodes_ge_80ms
            ));
        }
        if !report.obstacle_brief_per_10m.is_finite()
            || report.obstacle_brief_per_10m > CRUISE_MAX_OBSTACLE_BRIEF_PER_10M
        {
            failures.push(format!(
                "cruise gate: obstacle_brief_per_10m={:.3} > {CRUISE_MAX_OBSTACLE_BRIEF_PER_10M:.1}",
                report.obstacle_brief_per_10m
            ));
        }
    }

    if let Some(recall) = opts.recall {
        let observed = match recall.class {
            RecallClass::Spin => report.unloaded_spin_episodes,
            RecallClass::Air => report.airborne_episodes,
            RecallClass::Obstacle => report.obstacle_episodes_total,
        };
        if observed < recall.min_reps.get() {
            failures.push(format!(
                "recall gate ({}): {} episodes < required {}",
                recall.class.as_str(),
                observed,
                recall.min_reps
            ));
        }
    }

    Some(ContactScoreGateResult {
        passed: failures.is_empty(),
        failures,
    })
}

fn parse_file_segments(
    file_index: usize,
    label: &str,
    text: &str,
    out: &mut Vec<ContactScoreSegment>,
) -> Result<(), FobError> {
    let mut saw_header = false;
    let mut row_count = 0_usize;
    let mut segment_index = 0_usize;
    let mut current: Option<SegmentAccumulator> = None;

    for (zero_line, raw_line) in text.lines().enumerate() {
        let line_no = zero_line + 1;
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if !saw_header {
            if line != EXPECTED_CSV_HEADER {
                return Err(FobError::invalid_input(format!(
                    "{label}:{line_no}: invalid CSV header (expected `{EXPECTED_CSV_HEADER}`, got `{line}`)"
                )));
            }
            saw_header = true;
            continue;
        }
        if line == EXPECTED_CSV_HEADER {
            continue;
        }

        let row = parse_csv_row(label, line_no, line)?;
        row_count += 1;

        match current.as_mut() {
            Some(acc) if acc.reset_generation == row.reset_generation => {
                acc.push_row(row);
            }
            Some(_) => {
                if let Some(finished) = current.take() {
                    out.push(finished.finish());
                }
                segment_index += 1;
                let mut next =
                    SegmentAccumulator::new(file_index, segment_index, row.reset_generation);
                next.push_row(row);
                current = Some(next);
            }
            None => {
                let mut first =
                    SegmentAccumulator::new(file_index, segment_index, row.reset_generation);
                first.push_row(row);
                current = Some(first);
            }
        }
    }

    if !saw_header {
        return Err(FobError::invalid_input(format!(
            "{label}: missing CSV header"
        )));
    }
    if row_count == 0 {
        return Err(FobError::invalid_input(format!(
            "{label}: CSV contains no sample rows"
        )));
    }
    if let Some(finished) = current {
        out.push(finished.finish());
    }
    Ok(())
}

fn parse_csv_row(label: &str, line_no: usize, line: &str) -> Result<ParsedRow, FobError> {
    let cols: Vec<&str> = line.split(',').collect();
    if cols.len() != EXPECTED_COLUMN_COUNT {
        return Err(FobError::invalid_input(format!(
            "{label}:{line_no}: expected {EXPECTED_COLUMN_COUNT} columns, got {}",
            cols.len()
        )));
    }

    let _host_elapsed_ms = parse_u64(cols[0], label, line_no, "host_elapsed_ms")?;
    let _device_time_us = parse_u64(cols[1], label, line_no, "device_time_us")?;
    let interval_sample_count = parse_u16(cols[2], label, line_no, "interval_sample_count")?;
    let reset_generation = parse_u16(cols[3], label, line_no, "reset_generation")?;
    let regime_id = parse_u8(cols[4], label, line_no, "regime_latest")?;
    if ContactRegime::from_wire_id(regime_id).is_none() {
        return Err(FobError::invalid_input(format!(
            "{label}:{line_no}: invalid regime_latest `{regime_id}`"
        )));
    }
    let valid_raw = cols[5].trim();
    if valid_raw != "0" && valid_raw != "1" {
        return Err(FobError::invalid_input(format!(
            "{label}:{line_no}: invalid valid_latest `{valid_raw}` (expected 0 or 1)"
        )));
    }
    let _flags_latest = parse_u16_hex_or_dec(cols[6], label, line_no, "flags_latest")?;
    let flags_latched = parse_u16_hex_or_dec(cols[7], label, line_no, "flags_latched")?;
    let _normal_load_g_latest = parse_f64_or_nan(cols[8], label, line_no, "normal_load_g_latest")?;
    let _obstacle_memory_latest =
        parse_f64_or_nan(cols[9], label, line_no, "obstacle_memory_latest")?;
    let traction_coupling_min =
        parse_f64_or_nan(cols[10], label, line_no, "traction_coupling_min")?;
    let runaway_spin_max = parse_f64_or_nan(cols[11], label, line_no, "runaway_spin_max")?;
    let obstacle_contact_max = parse_f64_or_nan(cols[12], label, line_no, "obstacle_contact_max")?;
    let admittance_excess_max_mps2 =
        parse_f64_or_nan(cols[13], label, line_no, "admittance_excess_max_mps2")?;
    let _slip_med_max_mps2 = parse_f64_or_nan(cols[14], label, line_no, "slip_med_max_mps2")?;
    let _kinematics_aid_trust_latest =
        parse_f64_or_nan(cols[15], label, line_no, "kinematics_aid_trust_latest")?;
    let _apparent_mass_ratio_latest =
        parse_f64_or_nan(cols[16], label, line_no, "apparent_mass_ratio_latest")?;
    let unloaded_spin_episodes = parse_u16(cols[17], label, line_no, "unloaded_spin_episodes")?;
    let airborne_episodes = parse_u16(cols[18], label, line_no, "airborne_episodes")?;
    let obstacle_episodes_total = parse_u16(cols[19], label, line_no, "obstacle_episodes_total")?;
    let obstacle_episodes_ge_80ms =
        parse_u16(cols[20], label, line_no, "obstacle_episodes_ge_80ms")?;
    let obstacle_max_episode_ms = parse_u16(cols[21], label, line_no, "obstacle_max_episode_ms")?;
    let unloaded_spin_max_episode_ms =
        parse_u16(cols[22], label, line_no, "unloaded_spin_max_episode_ms")?;

    Ok(ParsedRow {
        interval_sample_count,
        reset_generation,
        flags_latched,
        traction_coupling_min,
        runaway_spin_max,
        obstacle_contact_max,
        admittance_excess_max_mps2,
        unloaded_spin_episodes,
        airborne_episodes,
        obstacle_episodes_total,
        obstacle_episodes_ge_80ms,
        obstacle_max_episode_ms,
        unloaded_spin_max_episode_ms,
    })
}

fn parse_u64(raw: &str, label: &str, line_no: usize, col: &str) -> Result<u64, FobError> {
    raw.trim().parse::<u64>().map_err(|err| {
        FobError::parse_int(format!("{label}:{line_no}: invalid {col} `{raw}`"), err)
    })
}

fn parse_u16(raw: &str, label: &str, line_no: usize, col: &str) -> Result<u16, FobError> {
    raw.trim().parse::<u16>().map_err(|err| {
        FobError::parse_int(format!("{label}:{line_no}: invalid {col} `{raw}`"), err)
    })
}

fn parse_u8(raw: &str, label: &str, line_no: usize, col: &str) -> Result<u8, FobError> {
    raw.trim().parse::<u8>().map_err(|err| {
        FobError::parse_int(format!("{label}:{line_no}: invalid {col} `{raw}`"), err)
    })
}

fn parse_u16_hex_or_dec(
    raw: &str,
    label: &str,
    line_no: usize,
    col: &str,
) -> Result<u16, FobError> {
    let trimmed = raw.trim();
    if let Some(hex) = trimmed
        .strip_prefix("0x")
        .or_else(|| trimmed.strip_prefix("0X"))
    {
        u16::from_str_radix(hex, 16).map_err(|err| {
            FobError::parse_int(format!("{label}:{line_no}: invalid hex {col} `{raw}`"), err)
        })
    } else {
        trimmed.parse::<u16>().map_err(|err| {
            FobError::parse_int(format!("{label}:{line_no}: invalid {col} `{raw}`"), err)
        })
    }
}

fn parse_f64_or_nan(raw: &str, label: &str, line_no: usize, col: &str) -> Result<f64, FobError> {
    let trimmed = raw.trim();
    let val = trimmed.parse::<f64>().map_err(|err| {
        FobError::parse_float(
            format!("{label}:{line_no}: invalid float {col} `{raw}`"),
            err,
        )
    })?;
    if val.is_infinite() {
        return Err(FobError::invalid_input(format!(
            "{label}:{line_no}: non-finite infinity in {col} `{raw}`"
        )));
    }
    Ok(val)
}

fn update_max_finite(slot: &mut Option<f64>, value: f64) {
    if value.is_finite() {
        *slot = Some(slot.map_or(value, |cur| cur.max(value)));
    }
}

fn update_min_finite(slot: &mut Option<f64>, value: f64) {
    if value.is_finite() {
        *slot = Some(slot.map_or(value, |cur| cur.min(value)));
    }
}

#[allow(clippy::cast_precision_loss)]
fn u64_to_f64(value: u64) -> f64 {
    // Control tick counts and episode totals stay far below 2^53 (~570k years at 500 Hz).
    value as f64
}

fn format_opt_f64(val: Option<f64>) -> String {
    val.map_or_else(|| "NaN".to_owned(), |v| format!("{v:.3}"))
}

fn format_human_report(report: &ContactScoreReport) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "fob-contact-score: files={} segments={} polls={} control_ticks={} active_s={:.2} spin_ep={} (max_ms={}) air_ep={} obs_ep={} (ge_80ms={} brief={} brief_per_10m={:.3} max_ms={}) flags_latched=0x{:04x} traction_min={} spin_max={} obs_max={} admit_max={}",
        report.files.len(),
        report.segments.len(),
        report.polls,
        report.control_ticks,
        report.active_s,
        report.unloaded_spin_episodes,
        report.unloaded_spin_max_episode_ms,
        report.airborne_episodes,
        report.obstacle_episodes_total,
        report.obstacle_episodes_ge_80ms,
        report.obstacle_brief_episodes,
        report.obstacle_brief_per_10m,
        report.obstacle_max_episode_ms,
        report.flags_latched,
        format_opt_f64(report.traction_coupling_min),
        format_opt_f64(report.runaway_spin_max),
        format_opt_f64(report.obstacle_contact_max),
        format_opt_f64(report.admittance_excess_max_mps2),
    );
    for seg in &report.segments {
        let _ = writeln!(
            out,
            "  file[{}].seg[{}] gen={} polls={} ticks={} active_s={:.2} spin={} (max_ms={}) air={} obs={} (ge_80ms={} max_ms={}) flags=0x{:04x} traction_min={} spin_max={} obs_max={} admit_max={}",
            seg.file_index,
            seg.segment_index,
            seg.reset_generation,
            seg.polls,
            seg.control_ticks,
            seg.active_s,
            seg.unloaded_spin_episodes,
            seg.unloaded_spin_max_episode_ms,
            seg.airborne_episodes,
            seg.obstacle_episodes_total,
            seg.obstacle_episodes_ge_80ms,
            seg.obstacle_max_episode_ms,
            seg.flags_latched,
            format_opt_f64(seg.traction_coupling_min),
            format_opt_f64(seg.runaway_spin_max),
            format_opt_f64(seg.obstacle_contact_max),
            format_opt_f64(seg.admittance_excess_max_mps2),
        );
    }
    if let Some(gate) = &report.gate {
        if gate.passed {
            let _ = writeln!(out, "gate: PASS");
        } else {
            let _ = writeln!(out, "gate: FAIL ({})", gate.failures.join("; "));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::{
        CruiseGateConfig, EXPECTED_CSV_HEADER, RecallClass, RecallGateConfig, ScoreOptions,
        ScoreOutputFormat, parse_args, run_fob_contact_score, score_csv_sources,
    };
    use std::error::Error as _;
    use std::fs;
    use std::num::NonZeroU64;
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[allow(clippy::too_many_arguments)]
    fn make_row(
        host_ms: u64,
        dev_us: u64,
        ticks: u16,
        reset_gen: u16,
        flags_latched: u16,
        traction_min: &str,
        spin_max: &str,
        obs_max: &str,
        admit_max: &str,
        apparent_mass: &str,
        spin_ep: u16,
        air_ep: u16,
        obs_total: u16,
        obs_ge_80: u16,
        obs_max_ms: u16,
        spin_max_ms: u16,
    ) -> String {
        format!(
            "{host_ms},{dev_us},{ticks},{reset_gen},0,1,0x0000,0x{flags_latched:04x},1.000000,0.000000,{traction_min},{spin_max},{obs_max},{admit_max},0.100000,0.900000,{apparent_mass},{spin_ep},{air_ep},{obs_total},{obs_ge_80},{obs_max_ms},{spin_max_ms}"
        )
    }

    fn make_csv(rows: &[String]) -> String {
        let mut out = String::from(
            "# command=48 firmware=7.0 mode=TrailFeel config_crc32=0xdeadbeef wheel_radius_m=0.133 mass_kg=75 torque_constant_nm_per_a=0.5\n",
        );
        out.push_str(EXPECTED_CSV_HEADER);
        out.push('\n');
        for row in rows {
            out.push_str(row);
            out.push('\n');
        }
        out
    }

    fn default_opts() -> ScoreOptions {
        ScoreOptions::try_new(
            vec![PathBuf::from("a.csv")],
            None,
            None,
            ScoreOutputFormat::Human,
        )
        .expect("valid default opts")
    }

    #[test]
    #[allow(clippy::float_cmp)]
    fn segments_split_on_reset_generation_and_handle_nan_channels() {
        let csv_a = make_csv(&[
            make_row(
                100, 100_000, 50, 1, 0x0004, "0.95", "0.10", "0.20", "1.50", "NaN", 0, 0, 1, 0, 32,
                0,
            ),
            make_row(
                200, 200_000, 100, 1, 0x0010, "NaN", "NaN", "0.45", "NaN", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                300, 300_000, 150, 2, 0x0008, "0.60", "0.85", "0.05", "3.25", "1.05", 1, 0, 0, 0,
                0, 44,
            ),
        ]);
        let csv_b = make_csv(&[make_row(
            100, 400_000, 200, 5, 0x0001, "0.75", "0.30", "0.10", "2.00", "NaN", 0, 2, 1, 1, 96, 0,
        )]);

        let opts = ScoreOptions::try_new(
            vec![PathBuf::from("a.csv"), PathBuf::from("b.csv")],
            None,
            None,
            ScoreOutputFormat::Human,
        )
        .expect("valid opts");
        let report = score_csv_sources(
            &[("a.csv".to_owned(), csv_a), ("b.csv".to_owned(), csv_b)],
            &opts,
        )
        .expect("score multi-file multi-segment");

        assert_eq!(report.files, vec!["a.csv", "b.csv"]);
        assert_eq!(report.polls, 4);
        assert_eq!(report.control_ticks, 500);
        assert_eq!(report.active_s, 1.0);
        assert_eq!(report.unloaded_spin_episodes, 1);
        assert_eq!(report.airborne_episodes, 2);
        assert_eq!(report.obstacle_episodes_total, 2);
        assert_eq!(report.obstacle_episodes_ge_80ms, 1);
        assert_eq!(report.obstacle_brief_episodes, 1);
        assert_eq!(report.obstacle_brief_per_10m, 600.0);
        assert_eq!(report.obstacle_max_episode_ms, 96);
        assert_eq!(report.unloaded_spin_max_episode_ms, 44);
        assert_eq!(report.flags_latched, 0x001d);
        assert_eq!(report.traction_coupling_min, Some(0.60));
        assert_eq!(report.runaway_spin_max, Some(0.85));
        assert_eq!(report.obstacle_contact_max, Some(0.45));
        assert_eq!(report.admittance_excess_max_mps2, Some(3.25));

        assert_eq!(report.segments.len(), 3);
        assert_eq!(report.segments[0].file_index, 0);
        assert_eq!(report.segments[0].segment_index, 0);
        assert_eq!(report.segments[0].reset_generation, 1);
        assert_eq!(report.segments[0].polls, 2);
        assert_eq!(report.segments[0].control_ticks, 150);
        assert_eq!(report.segments[0].flags_latched, 0x0014);
        assert_eq!(report.segments[0].traction_coupling_min, Some(0.95));
        assert_eq!(report.segments[0].obstacle_contact_max, Some(0.45));

        assert_eq!(report.segments[1].file_index, 0);
        assert_eq!(report.segments[1].segment_index, 1);
        assert_eq!(report.segments[1].reset_generation, 2);
        assert_eq!(report.segments[1].control_ticks, 150);
        assert_eq!(report.segments[1].unloaded_spin_max_episode_ms, 44);

        assert_eq!(report.segments[2].file_index, 1);
        assert_eq!(report.segments[2].segment_index, 0);
        assert_eq!(report.segments[2].reset_generation, 5);
        assert_eq!(report.segments[2].airborne_episodes, 2);
        assert_eq!(report.segments[2].obstacle_episodes_ge_80ms, 1);
    }

    #[test]
    fn cruise_gate_enforces_duration_brief_rate_and_zero_false_positives() {
        // 600.0 s = 300_000 control ticks across 6 rows of 50_000 ticks, 1 brief obstacle => 1.0/10m (PASS)
        let pass_csv = make_csv(&[
            make_row(
                100, 100_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 1, 0, 30,
                0,
            ),
            make_row(
                200, 200_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                300, 300_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                400, 400_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                500, 500_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                600, 600_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
        ]);
        let mut opts = default_opts();
        opts.cruise_gate = Some(CruiseGateConfig { allow_short: false });
        let pass = score_csv_sources(&[("cruise.csv".to_owned(), pass_csv.clone())], &opts)
            .expect("score");
        assert!(pass.gate.as_ref().expect("gate").passed);

        // Short capture fails without --allow-short, passes with --allow-short when clean.
        let short_clean_csv = make_csv(&[make_row(
            100, 100_000, 5000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
        )]);
        let short_fail =
            score_csv_sources(&[("short.csv".to_owned(), short_clean_csv.clone())], &opts)
                .expect("score");
        assert!(!short_fail.gate.as_ref().expect("gate").passed);
        opts.cruise_gate = Some(CruiseGateConfig { allow_short: true });
        let short_pass =
            score_csv_sources(&[("short.csv".to_owned(), short_clean_csv)], &opts).expect("score");
        assert!(short_pass.gate.as_ref().expect("gate").passed);

        // Brief obstacle rate > 1.0/10m fails (2 brief episodes in 600.0 s => 2.0/10m).
        opts.cruise_gate = Some(CruiseGateConfig { allow_short: false });
        let high_rate_csv = make_csv(&[
            make_row(
                100, 100_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 2, 0, 30,
                0,
            ),
            make_row(
                200, 200_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                300, 300_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                400, 400_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                500, 500_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
            make_row(
                600, 600_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 0, 0, 0, 0, 0,
            ),
        ]);
        let rate_fail =
            score_csv_sources(&[("rate.csv".to_owned(), high_rate_csv)], &opts).expect("score");
        assert!(!rate_fail.gate.as_ref().expect("gate").passed);

        // ge_80ms > 0 fails even with --allow-short.
        opts.cruise_gate = Some(CruiseGateConfig { allow_short: true });
        let ge80_csv = make_csv(&[make_row(
            100, 100_000, 50_000, 1, 0, "0.90", "0.10", "0.80", "0.50", "NaN", 0, 0, 1, 1, 90, 0,
        )]);
        let ge80_fail =
            score_csv_sources(&[("ge80.csv".to_owned(), ge80_csv)], &opts).expect("score");
        assert!(!ge80_fail.gate.as_ref().expect("gate").passed);

        // spin > 0 fails.
        let spin_csv = make_csv(&[make_row(
            100, 100_000, 50_000, 1, 0, "0.90", "0.90", "0.10", "0.50", "NaN", 1, 0, 0, 0, 0, 40,
        )]);
        let spin_fail =
            score_csv_sources(&[("spin.csv".to_owned(), spin_csv)], &opts).expect("score");
        assert!(!spin_fail.gate.as_ref().expect("gate").passed);

        // air > 0 fails.
        let air_csv = make_csv(&[make_row(
            100, 100_000, 50_000, 1, 0, "0.90", "0.10", "0.10", "0.50", "NaN", 0, 1, 0, 0, 0, 0,
        )]);
        let air_fail = score_csv_sources(&[("air.csv".to_owned(), air_csv)], &opts).expect("score");
        assert!(!air_fail.gate.as_ref().expect("gate").passed);
    }

    #[test]
    fn recall_gate_checks_spin_air_and_obstacle_with_min_reps() {
        let csv = make_csv(&[make_row(
            100, 100_000, 500, 1, 0, "0.80", "0.90", "0.70", "2.00", "NaN", 5, 3, 2, 1, 90, 60,
        )]);

        let mut opts = default_opts();
        opts.recall = Some(RecallGateConfig {
            class: RecallClass::Spin,
            min_reps: NonZeroU64::new(5).expect("non-zero"),
        });
        let spin_default =
            score_csv_sources(&[("r.csv".to_owned(), csv.clone())], &opts).expect("score");
        assert!(spin_default.gate.as_ref().expect("gate").passed);

        opts.recall = Some(RecallGateConfig {
            class: RecallClass::Air,
            min_reps: NonZeroU64::new(5).expect("non-zero"),
        });
        let air_default =
            score_csv_sources(&[("r.csv".to_owned(), csv.clone())], &opts).expect("score");
        assert!(!air_default.gate.as_ref().expect("gate").passed);
        opts.recall = Some(RecallGateConfig {
            class: RecallClass::Air,
            min_reps: NonZeroU64::new(3).expect("non-zero"),
        });
        let air_three =
            score_csv_sources(&[("r.csv".to_owned(), csv.clone())], &opts).expect("score");
        assert!(air_three.gate.as_ref().expect("gate").passed);

        opts.recall = Some(RecallGateConfig {
            class: RecallClass::Obstacle,
            min_reps: NonZeroU64::new(2).expect("non-zero"),
        });
        let obs_two =
            score_csv_sources(&[("r.csv".to_owned(), csv.clone())], &opts).expect("score");
        assert!(obs_two.gate.as_ref().expect("gate").passed);
        opts.recall = Some(RecallGateConfig {
            class: RecallClass::Obstacle,
            min_reps: NonZeroU64::new(3).expect("non-zero"),
        });
        let obs_three = score_csv_sources(&[("r.csv".to_owned(), csv)], &opts).expect("score");
        assert!(!obs_three.gate.as_ref().expect("gate").passed);
    }

    #[test]
    fn cli_parses_flags_and_json_serializes_cleanly() {
        let parsed = parse_args(&[
            "one.csv".to_owned(),
            "two.csv".to_owned(),
            "--cruise-gate".to_owned(),
            "--allow-short".to_owned(),
            "--recall".to_owned(),
            "obstacle".to_owned(),
            "--min-reps".to_owned(),
            "7".to_owned(),
            "--json".to_owned(),
        ])
        .expect("parse args");
        assert_eq!(
            parsed.input_paths(),
            &[PathBuf::from("one.csv"), PathBuf::from("two.csv")]
        );
        assert_eq!(
            parsed.cruise_gate(),
            Some(CruiseGateConfig { allow_short: true })
        );
        assert_eq!(
            parsed.recall(),
            Some(RecallGateConfig {
                class: RecallClass::Obstacle,
                min_reps: NonZeroU64::new(7).expect("non-zero"),
            })
        );
        assert_eq!(parsed.output(), ScoreOutputFormat::Json);

        assert!(parse_args(&[]).is_err());
        assert!(parse_args(&["a.csv".to_owned(), "--unknown".to_owned()]).is_err());
        assert!(
            parse_args(&[
                "a.csv".to_owned(),
                "--recall".to_owned(),
                "bogus".to_owned()
            ])
            .is_err()
        );
        assert!(parse_args(&["a.csv".to_owned(), "--allow-short".to_owned()]).is_err());
        assert!(
            parse_args(&["a.csv".to_owned(), "--min-reps".to_owned(), "3".to_owned()]).is_err()
        );
        assert!(
            parse_args(&[
                "a.csv".to_owned(),
                "--recall".to_owned(),
                "spin".to_owned(),
                "--min-reps".to_owned(),
                "0".to_owned()
            ])
            .is_err()
        );

        let csv = make_csv(&[make_row(
            100, 100_000, 500, 1, 0x0002, "NaN", "NaN", "NaN", "NaN", "NaN", 0, 0, 0, 0, 0, 0,
        )]);
        let report = score_csv_sources(&[("a.csv".to_owned(), csv)], &default_opts())
            .expect("score for json");
        let json = serde_json::to_string_pretty(&report).expect("serialize JSON");
        let value: serde_json::Value = serde_json::from_str(&json).expect("valid JSON");
        assert_eq!(value["polls"], 1);
        assert_eq!(value["control_ticks"], 500);
        assert_eq!(value["active_s"], 1.0);
        assert!(value["traction_coupling_min"].is_null());
        assert!(value["segments"].is_array());
    }

    #[test]
    fn rejects_malformed_csv_and_runs_from_disk() {
        let opts = default_opts();
        assert!(score_csv_sources(&[("empty.csv".to_owned(), String::new())], &opts).is_err());
        assert!(score_csv_sources(&[("hdr_only.csv".to_owned(), make_csv(&[]))], &opts).is_err());
        assert!(
            score_csv_sources(
                &[("bad_hdr.csv".to_owned(), "wrong,header\n1,2\n".to_owned())],
                &opts,
            )
            .is_err()
        );
        assert!(
            score_csv_sources(
                &[(
                    "bad_cols.csv".to_owned(),
                    format!("{EXPECTED_CSV_HEADER}\n1,2,3\n"),
                )],
                &opts,
            )
            .is_err()
        );
        let bad_float_err = score_csv_sources(
            &[(
                "bad_float.csv".to_owned(),
                make_csv(&[make_row(
                    100,
                    100_000,
                    500,
                    1,
                    0,
                    "not_a_float",
                    "0.0",
                    "0.0",
                    "0.0",
                    "NaN",
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                )]),
            )],
            &opts,
        )
        .expect_err("bad float should fail");
        assert!(
            bad_float_err
                .source()
                .is_some_and(<dyn std::error::Error>::is::<std::num::ParseFloatError>)
        );

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos());
        let path = std::env::temp_dir().join(format!(
            "fob-contact-score-test-{}-{nanos}.csv",
            std::process::id()
        ));
        let csv = make_csv(&[make_row(
            100, 100_000, 500, 1, 0, "0.9", "0.1", "0.1", "0.5", "NaN", 0, 0, 0, 0, 0, 0,
        )]);
        fs::write(&path, csv).expect("write temp csv");
        let path_str = path.to_string_lossy().into_owned();
        let ok = run_fob_contact_score(&[
            path_str.clone(),
            "--cruise-gate".to_owned(),
            "--allow-short".to_owned(),
            "--json".to_owned(),
        ]);
        let err = run_fob_contact_score(&[path_str, "--cruise-gate".to_owned()]);
        let _ = fs::remove_file(&path);
        assert!(ok.is_ok());
        assert!(err.is_err());
    }
}
