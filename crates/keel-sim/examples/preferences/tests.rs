use super::*;
use std::fmt::Write as _;

#[test]
fn synthetic_run_covers_controls_and_keeps_stop_events() {
    let header = HEADER;
    let mut csv = format!("{header}\n");
    for arm in ["X", "Y"] {
        writeln!(csv,
            "R1,cruise,aa,1,XY,{arm},same-profile,TIE,true,,4,4,MORE,SAME,3,2,2,5,5,3,4,slip,stopped"
        ).unwrap();
    }
    let pairs = comparisons(parse_rows(&csv).unwrap()).unwrap();
    assert_eq!(pairs.len(), 1);
    assert!(pairs[0].aa);
    assert_eq!(pairs[0].choice, "TIE");
    assert_eq!(pairs[0].a.stop_event, "stopped");
}

#[test]
fn parser_rejects_invalid_scale_and_incomplete_pair() {
    let header = HEADER;
    let row = "R1,cruise,p1,1,XY,X,profile-x,X,true,,8,4,MORE,SAME,3,2,2,5,5,3,4,,";
    let error = parse_rows(&format!("{header}\n{row}\n")).unwrap_err();
    assert!(error.contains("outside 1..=7"));
    let row = "R1,cruise,p1,1,XY,X,profile-x,X,true,,4,4,MORE,SAME,3,2,2,5,5,3,4,,";
    let error = comparisons(parse_rows(&format!("{header}\n{row}\n")).unwrap()).unwrap_err();
    assert!(error.contains("exactly two arm rows"));
}

#[test]
fn csv_parser_accepts_quoted_commas() {
    let fields = csv_fields("one,\"surface, loose\",three").unwrap();
    assert_eq!(fields, ["one", "surface, loose", "three"]);
}

#[test]
fn presentation_order_does_not_invert_arm_scores_or_count_repeats_twice() {
    let mut body = format!("{HEADER}\n");
    for i in 0..11 {
        let order = if i % 2 == 0 { "XY" } else { "YX" };
        let choice = if i < 7 { "X" } else { "Y" };
        let repeat = if i == 10 { 2 } else { 1 };
        for (arm, score) in [("X", 3), ("Y", 5)] {
            writeln!(body,"R1,climb,p{},{repeat},{order},{arm},setup-{arm},{choice},true,,{score},4,MORE,LESS,3,2,2,5,5,3,4,,",i%10).unwrap();
        }
    }
    let pairs = comparisons(parse_rows(&body).unwrap()).unwrap();
    assert!(
        pairs
            .iter()
            .all(|c| c.a.ratings[0] == Some(3) && c.b.ratings[0] == Some(5))
    );
    assert_eq!(pairs[0].a.want, ["MORE", "LESS"]);
    assert_eq!(screen(&pairs.iter().collect::<Vec<_>>()), "X");
    let mut changed = body.replacen("setup-X", "different", 1);
    assert!(comparisons(parse_rows(&changed).unwrap()).is_err());
    changed = body.replacen("3,4,,", "3,4,,stopped", 1);
    let pairs = comparisons(parse_rows(&changed).unwrap()).unwrap();
    assert_eq!(
        screen(&pairs.iter().filter(|c| eligible(c)).collect::<Vec<_>>()),
        "need_10_pairs"
    );
}

#[test]
fn synthetic_order_effect_survives_excluding_the_stopped_pair() {
    let pairs = comparisons(parse_rows(&synthetic_csv()).unwrap()).unwrap();
    let braking: Vec<_> = pairs
        .iter()
        .filter(|c| c.key.0 == "R3" && c.key.1 == "braking" && eligible(c))
        .map(|c| (c.order.as_str(), c.choice.as_str()))
        .collect();
    assert!(braking.contains(&("XY", "Y")));
    assert!(braking.contains(&("YX", "X")));
    assert_eq!(braking.len(), 2);
}
