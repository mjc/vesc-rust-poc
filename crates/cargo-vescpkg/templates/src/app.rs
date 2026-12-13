#[vescpkg_rs::package(library)]
pub mod package {
    #[raw_request]
    pub fn handle_message(message: &[u8]) -> Option<&[u8]> {
        if message.is_empty() {
            None
        } else if message == b"ping" {
            Some(b"pong")
        } else {
            Some(message)
        }
    }

    #[cfg(test)]
    mod tests {
        use super::handle_message;

        #[test]
        fn ping_returns_pong() {
            assert_eq!(handle_message(b"ping"), Some(&b"pong"[..]));
        }

        #[test]
        fn other_nonempty_messages_are_echoed() {
            assert_eq!(handle_message(b"hello"), Some(&b"hello"[..]));
        }

        #[test]
        fn empty_messages_have_no_reply() {
            assert_eq!(handle_message(b""), None);
        }
    }
}

pub use package::*;
