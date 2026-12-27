//! Why a command that moves the mount is refused now. The controller asks before it sends one,
//! and the pages ask the same rules to grey out their buttons.

use super::{ConnectionView, Controller, LogKind, OrientationView, Snapshot};

/// The commands the interlocks tell apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    /// A held rate jog. It replaces an unconfirmed stop and a track.
    Jog,
    /// A step or a go-to, which stops a running track first, or a sync, which changes the path
    /// of one.
    Move,
    /// Something that runs on its own: a sweep, following a target, or Orient.
    Start,
}

/// What refuses a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    NotConnected,
    Reconnecting,
    /// If the telescope rejected the command, the jog's rate would go on with nothing held to
    /// stop it.
    JogHeld,
    /// The command would replace the stop, and if the telescope rejected it nothing would stop
    /// a jog.
    StopUnconfirmed,
    /// Orient's own spin must not be replaced.
    Orienting,
    TrackRunning,
    /// Centring moves the track itself.
    Centring,
}

impl Refusal {
    /// For a greyed button's hover.
    pub fn text(self) -> &'static str {
        match self {
            Refusal::NotConnected => "not connected",
            Refusal::Reconnecting => "reconnecting — try again when the link is back",
            Refusal::JogHeld => "release the jog first",
            Refusal::StopUnconfirmed => "stop not confirmed yet",
            Refusal::Orienting => "Orient is running — Stop it first",
            Refusal::TrackRunning => "a track is running — Stop it first",
            Refusal::Centring => "centring is running — Cancel it first",
        }
    }
}

/// The state the refusals depend on.
#[derive(Clone, Copy, Debug)]
pub struct Interlocks {
    /// `None` while the link is up.
    pub link: Option<Refusal>,
    pub jog_held: bool,
    pub stop_unconfirmed: bool,
    pub orienting: bool,
    pub track_running: bool,
    pub centring: bool,
}

impl Interlocks {
    /// Why `command` is refused, if it is; the first reason that applies.
    pub fn refusal(&self, command: Motion) -> Option<Refusal> {
        let jog = command == Motion::Jog;
        self.link
            .or((self.jog_held && !jog).then_some(Refusal::JogHeld))
            .or((self.stop_unconfirmed && !jog).then_some(Refusal::StopUnconfirmed))
            .or(self.orienting.then_some(Refusal::Orienting))
            .or(self.centring.then_some(Refusal::Centring))
            .or((self.track_running && command == Motion::Start).then_some(Refusal::TrackRunning))
    }
}

fn link_refusal(connection: &ConnectionView) -> Option<Refusal> {
    match connection {
        ConnectionView::Connected { .. } => None,
        ConnectionView::Reconnecting { .. } => Some(Refusal::Reconnecting),
        _ => Some(Refusal::NotConnected),
    }
}

impl Snapshot {
    pub fn interlocks(&self) -> Interlocks {
        Interlocks {
            link: link_refusal(&self.connection),
            jog_held: !self.jog.held.is_empty(),
            stop_unconfirmed: self.stop_unconfirmed.is_some(),
            orienting: matches!(self.pointing.orientation, OrientationView::Orienting(_)),
            track_running: self.track.is_some(),
            centring: self.centring(),
        }
    }
}

impl Controller {
    pub(super) fn interlocks(&self) -> Interlocks {
        Interlocks {
            link: link_refusal(&self.link.view),
            jog_held: !self.jog.view.held.is_empty(),
            stop_unconfirmed: self.stop.unconfirmed.is_some(),
            orienting: self.pointing_orienting(),
            track_running: self.own_track(),
            centring: self.centring(),
        }
    }

    /// Whether `command`, called `what` in the log, may be sent now; says why not in the log.
    /// Stop is never asked about: it waits for the link.
    pub(super) fn allowed(&mut self, command: Motion, what: &str) -> bool {
        let refusal = self.interlocks().refusal(command);
        if let Some(refusal) = refusal {
            self.log(LogKind::Warning, format!("{what}: {}", refusal.text()));
        }
        refusal.is_none()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CLEAR: Interlocks = Interlocks {
        link: None,
        jog_held: false,
        stop_unconfirmed: false,
        orienting: false,
        track_running: false,
        centring: false,
    };

    #[test]
    fn each_command_is_refused_for_its_own_reasons() {
        let refusals = |interlocks: Interlocks| {
            [Motion::Jog, Motion::Move, Motion::Start].map(|command| interlocks.refusal(command))
        };
        assert_eq!(refusals(CLEAR), [None; 3]);
        for link in [Refusal::NotConnected, Refusal::Reconnecting] {
            let link = Some(link);
            assert_eq!(refusals(Interlocks { link, ..CLEAR }), [link; 3]);
        }
        let jog_held = Interlocks {
            jog_held: true,
            ..CLEAR
        };
        let held = Some(Refusal::JogHeld);
        assert_eq!(refusals(jog_held), [None, held, held]);
        let stop_unconfirmed = Interlocks {
            stop_unconfirmed: true,
            ..CLEAR
        };
        let stop = Some(Refusal::StopUnconfirmed);
        assert_eq!(refusals(stop_unconfirmed), [None, stop, stop]);
        let orienting = Interlocks {
            orienting: true,
            ..CLEAR
        };
        assert_eq!(refusals(orienting), [Some(Refusal::Orienting); 3]);
        let centring = Interlocks {
            centring: true,
            track_running: true,
            ..CLEAR
        };
        assert_eq!(refusals(centring), [Some(Refusal::Centring); 3]);
        let track_running = Interlocks {
            track_running: true,
            ..CLEAR
        };
        let track = Some(Refusal::TrackRunning);
        assert_eq!(refusals(track_running), [None, None, track]);
    }
}
