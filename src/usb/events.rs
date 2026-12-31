//! Pure interrupt event ordering decisions.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Event {
    Transfer,
    Acknowledge,
    Setup,
}

// Reset consumes a simultaneous transfer; suspend and overflow remain independent.
pub(super) fn handle_transfer(transfer: bool, reset: bool) -> bool {
    transfer && !reset
}

// The token field can retain an earlier transaction when SETUP is reported.
pub(super) fn transfer_events(setup: bool, idle: bool) -> [Option<Event>; 4] {
    [
        Some(Event::Transfer),
        if setup && !idle { Some(Event::Acknowledge) } else { None },
        if setup { Some(Event::Setup) } else { None },
        Some(Event::Acknowledge),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interrupt_event_ordering_handles_reset_and_setup() {
        assert!(handle_transfer(true, false));
        assert!(!handle_transfer(true, true));
        assert!(!handle_transfer(false, false));

        assert_eq!(
            transfer_events(false, false),
            [Some(Event::Transfer), None, None, Some(Event::Acknowledge)]
        );
        assert_eq!(
            transfer_events(true, true),
            [
                Some(Event::Transfer),
                None,
                Some(Event::Setup),
                Some(Event::Acknowledge)
            ]
        );
        assert_eq!(
            transfer_events(true, false),
            [
                Some(Event::Transfer),
                Some(Event::Acknowledge),
                Some(Event::Setup),
                Some(Event::Acknowledge)
            ]
        );
    }
}
