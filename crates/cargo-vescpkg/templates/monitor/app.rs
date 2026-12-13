use vescpkg_rs::{AppDataReply, AppInputs};

/// Tracks the latest motor speed sample.
pub struct Monitor {
    status: MotorStatus,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum MotorStatus {
    Unknown,
    Stopped,
    Moving,
}

impl vescpkg_rs::VescApp for Monitor {
    const UPDATE_INTERVAL_MS: u16 = 100;

    fn start() -> Self {
        Self {
            status: MotorStatus::Unknown,
        }
    }

    fn update(&mut self, inputs: AppInputs) {
        self.status = match inputs.erpm {
            Some(erpm) if erpm.abs() > 1.0 => MotorStatus::Moving,
            Some(_) => MotorStatus::Stopped,
            None => MotorStatus::Unknown,
        };
    }

    fn on_message(&mut self, message: &[u8], reply: &mut AppDataReply<'_>) {
        if message == b"status" {
            let _ = match self.status {
                MotorStatus::Unknown => reply.write(b"unknown"),
                MotorStatus::Stopped => reply.write(b"stopped"),
                MotorStatus::Moving => reply.write(b"moving"),
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Monitor;
    use vescpkg_rs::{AppInputs, AppSimulator};

    #[test]
    fn reports_latest_sample_including_negative_and_missing_erpm() {
        let mut app = AppSimulator::<Monitor>::new();
        assert_eq!(app.message(b"status"), Some(&b"unknown"[..]));
        app.step(AppInputs {
            erpm: Some(-900.0),
            ..Default::default()
        });
        assert_eq!(app.message(b"status"), Some(&b"moving"[..]));
        app.step(AppInputs {
            erpm: Some(0.0),
            ..Default::default()
        });
        assert_eq!(app.message(b"status"), Some(&b"stopped"[..]));
        app.step(AppInputs::default());
        assert_eq!(app.message(b"status"), Some(&b"unknown"[..]));
    }
}
