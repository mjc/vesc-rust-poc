//! Host-only differential checks against the C modules driven by parity/trace.c.

pub(crate) struct Phase {
    pub hz: f32,
    pub ticks: usize,
    pub rpm: f32,
    pub amps: f32,
    pub acceleration: f32,
    pub pitch: f32,
    pub rate: f32,
    pub slip: bool,
    pub pid: [f32; 4],
    pub modifiers: [f32; 6],
}

impl Phase {
    pub fn check<const N: usize>(&self, names: [&str; N], actual: [f32; N], expected: [f32; N]) {
        for ((name, actual), expected) in names.into_iter().zip(actual).zip(expected) {
            // Allow for f32 operation order over hundreds of filter updates.
            assert!(
                (actual - expected).abs() < 0.000_05,
                "{name} at {} Hz, {} erpm after {} ticks: got {actual}, C gave {expected}",
                self.hz,
                self.rpm,
                self.ticks
            );
        }
    }
}

pub(crate) fn phases() -> impl Iterator<Item = Phase> {
    let mut lines = include_str!("../parity/trace.csv").lines();
    assert_eq!(
        lines.next(),
        Some(
            "Hz,ticks,erpm,amps,erpm/s,pitch,deg/s,slip,P,I,rateP,booster,diff,atr,boost,brake,torque,turn"
        )
    );
    assert_eq!(lines.clone().count(), 39);
    lines.map(|line| {
        let mut fields = line.split(',');
        let hz = fields.next().unwrap().parse().unwrap();
        let ticks = fields.next().unwrap().parse().unwrap();
        let mut number = || fields.next().unwrap().parse::<f32>().unwrap();
        let phase = Phase {
            hz,
            ticks,
            rpm: number(),
            amps: number(),
            acceleration: number(),
            pitch: number(),
            rate: number(),
            slip: number() != 0.0,
            pid: std::array::from_fn(|_| number()),
            modifiers: std::array::from_fn(|_| number()),
        };
        assert!(fields.next().is_none());
        phase
    })
}
