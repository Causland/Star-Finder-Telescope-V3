//! Live view: reassembles the JPEG frames the telescope sends in UDP chunks.

use crate::session::SessionState;
use crate::telemetry_task::{DATAGRAM_BYTES, accepts};
use starfinder_proto::{LiveViewChunk, Message};
use std::net::IpAddr;
use std::sync::Arc;
use std::time::Duration;
use tokio::net::UdpSocket;
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::Instant;

/// One complete live-view frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LiveViewFrame {
    pub frame_id: u32,
    pub jpeg: Arc<[u8]>,
}

/// Live-view frames received since the session connected.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LiveViewStats {
    /// Frames completed.
    pub shown: u64,
    /// Frames given up with a chunk missing. A frame none of whose chunks arrived is not
    /// counted.
    pub dropped: u64,
}

/// Incomplete frames held at once: the newest and the one before it, whose last chunks may
/// arrive after the newer frame's first.
const MAX_PENDING: usize = 2;

/// Most chunks a frame may claim (1.4 MB): a corrupt count must not reserve memory.
const MAX_CHUNKS: u32 = 1024;

/// A frame this far behind the last one shown is not a late datagram: the telescope
/// rebooted and counts from 0 again.
const RESTART_BEHIND: i32 = 16;

/// No reordered datagram is this late, so after such a silence any frame ID is new. Longer
/// than the slowest live-view period, 1 s.
const RESTART_SILENCE: Duration = Duration::from_secs(2);

/// A frame with chunks still missing.
#[derive(Debug)]
struct Pending {
    frame_id: u32,
    chunks: Vec<Option<Vec<u8>>>,
    missing: usize,
}

/// Puts frames back together from their chunks, whatever order they arrive in. A frame is
/// given out whole or not at all, and never after a newer one.
#[derive(Debug, Default)]
pub struct Reassembler {
    /// Oldest first; at most `MAX_PENDING`.
    pending: Vec<Pending>,
    last_shown: Option<u32>,
    stats: LiveViewStats,
}

/// How many frames `a` is ahead of `b`; IDs wrap.
fn ahead(a: u32, b: u32) -> i32 {
    a.wrapping_sub(b) as i32
}

impl Reassembler {
    pub fn stats(&self) -> LiveViewStats {
        self.stats
    }

    /// Takes any frame ID as new again: the telescope may have rebooted.
    pub fn restart(&mut self) {
        self.stats.dropped += self.pending.len() as u64;
        self.pending.clear();
        self.last_shown = None;
    }

    /// Adds a chunk; returns the frame it completes, if it does. Malformed, duplicate and
    /// late chunks are ignored.
    pub fn push(&mut self, chunk: LiveViewChunk) -> Option<LiveViewFrame> {
        let id = chunk.frame_id;
        if chunk.chunk_index >= chunk.chunk_count || chunk.chunk_count > MAX_CHUNKS {
            return None;
        }
        let newest = self.pending.last().map(|p| p.frame_id).or(self.last_shown);
        if newest.is_some_and(|newest| ahead(newest, id) >= RESTART_BEHIND) {
            self.restart();
        }
        if self.last_shown.is_some_and(|last| ahead(id, last) <= 0) {
            return None;
        }

        let at = match self.pending.iter().position(|p| p.frame_id == id) {
            Some(at) => at,
            None => self.begin(id, chunk.chunk_count as usize)?,
        };
        let frame = &mut self.pending[at];
        if frame.chunks.len() != chunk.chunk_count as usize {
            return None;
        }
        let slot = &mut frame.chunks[chunk.chunk_index as usize];
        if slot.is_some() {
            return None;
        }
        *slot = Some(chunk.data);
        frame.missing -= 1;
        if frame.missing > 0 {
            return None;
        }

        // Whatever is older than the frame shown can no longer be shown.
        self.stats.dropped += at as u64;
        self.stats.shown += 1;
        self.last_shown = Some(id);
        let frame = self.pending.drain(..=at).next_back()?;
        let jpeg: Vec<u8> = frame.chunks.into_iter().flatten().flatten().collect();
        Some(LiveViewFrame {
            frame_id: id,
            jpeg: jpeg.into(),
        })
    }

    /// Makes room for frame `id` and returns its place; none if it is older than every
    /// frame held and there is no room.
    fn begin(&mut self, id: u32, chunk_count: usize) -> Option<usize> {
        let mut at = self.pending.partition_point(|p| ahead(id, p.frame_id) > 0);
        if self.pending.len() == MAX_PENDING {
            if at == 0 {
                return None;
            }
            self.pending.remove(0);
            self.stats.dropped += 1;
            at -= 1;
        }
        let frame = Pending {
            frame_id: id,
            chunks: vec![None; chunk_count],
            missing: chunk_count,
        };
        self.pending.insert(at, frame);
        Some(at)
    }
}

/// Receives live view until aborted. A datagram that does not decode is counted; the task
/// never ends the session.
pub(crate) fn spawn(
    socket: UdpSocket,
    telescope_ip: IpAddr,
    state: watch::Sender<SessionState>,
    frames: watch::Sender<Option<LiveViewFrame>>,
) -> JoinHandle<()> {
    tokio::spawn(async move {
        let mut buffer = vec![0u8; DATAGRAM_BYTES];
        let mut reassembler = Reassembler::default();
        let mut last_chunk = Instant::now();
        loop {
            let (length, source) = match socket.recv_from(&mut buffer).await {
                Ok(received) => received,
                Err(_) => {
                    // Often transient (e.g. an ICMP error report); do not spin on it.
                    tokio::time::sleep(Duration::from_millis(10)).await;
                    continue;
                }
            };
            if !accepts(source, telescope_ip) {
                continue;
            }
            let Ok(chunk) = LiveViewChunk::decode(&buffer[..length]) else {
                state.send_modify(|state| state.live_view_decode_errors += 1);
                continue;
            };
            let before = reassembler.stats();
            if last_chunk.elapsed() >= RESTART_SILENCE {
                reassembler.restart();
            }
            last_chunk = Instant::now();
            let frame = reassembler.push(chunk);
            let stats = reassembler.stats();
            if stats != before {
                state.send_modify(|state| state.live_view = stats);
            }
            if frame.is_some() {
                frames.send_replace(frame);
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::session::{LiveViewBind, Session};
    use crate::test_support::{connect_fake, connected, test_config, wait_state};
    use std::net::SocketAddr;
    use tokio::time::timeout;

    fn chunk(frame_id: u32, chunk_index: u32, chunk_count: u32) -> LiveViewChunk {
        LiveViewChunk {
            frame_id,
            chunk_index,
            chunk_count,
            data: vec![frame_id as u8, chunk_index as u8],
        }
    }

    #[test]
    fn reassembly_completes_in_order() {
        let mut frames = Reassembler::default();
        assert_eq!(frames.push(chunk(7, 0, 3)), None);
        assert_eq!(frames.push(chunk(7, 1, 3)), None);
        let frame = frames.push(chunk(7, 2, 3)).unwrap();
        assert_eq!(frame.frame_id, 7);
        assert_eq!(&frame.jpeg[..], [7, 0, 7, 1, 7, 2]);
        assert_eq!(
            frames.stats(),
            LiveViewStats {
                shown: 1,
                dropped: 0
            }
        );
    }

    #[test]
    fn reassembly_drops_incomplete_and_handles_reorder() {
        let mut frames = Reassembler::default();
        // Frame 1 loses chunk 1; frame 2 arrives out of order around it.
        assert_eq!(frames.push(chunk(1, 0, 2)), None);
        assert_eq!(frames.push(chunk(2, 1, 2)), None);
        let frame = frames.push(chunk(2, 0, 2)).unwrap();
        assert_eq!(&frame.jpeg[..], [2, 0, 2, 1]);
        assert_eq!(frames.stats().dropped, 1);
        // Its late chunk does not bring frame 1 back.
        assert_eq!(frames.push(chunk(1, 1, 2)), None);
        assert_eq!(frames.stats().dropped, 1);
        // An older frame completed after a newer one began is still shown, then the newer.
        assert_eq!(frames.push(chunk(3, 0, 2)), None);
        assert_eq!(frames.push(chunk(4, 0, 2)), None);
        assert_eq!(frames.push(chunk(3, 1, 2)).unwrap().frame_id, 3);
        assert_eq!(frames.push(chunk(4, 1, 2)).unwrap().frame_id, 4);
        assert_eq!(frames.stats().dropped, 1);
    }

    #[test]
    fn reassembly_keeps_only_two_incomplete_frames() {
        let mut frames = Reassembler::default();
        for id in 1..=3 {
            assert_eq!(frames.push(chunk(id, 0, 2)), None);
        }
        assert_eq!(frames.stats().dropped, 1, "frame 1 made room for frame 3");
        assert_eq!(frames.push(chunk(1, 1, 2)), None);
        assert_eq!(frames.stats().dropped, 1, "and is not counted twice");
        assert_eq!(frames.push(chunk(2, 1, 2)).unwrap().frame_id, 2);
    }

    #[test]
    fn reassembly_ignores_stale_frames() {
        let mut frames = Reassembler::default();
        assert!(frames.push(chunk(5, 0, 1)).is_some());
        assert_eq!(frames.push(chunk(4, 0, 1)), None);
        assert_eq!(frames.push(chunk(5, 0, 1)), None, "a duplicate");
        assert_eq!(frames.stats().shown, 1);
    }

    #[test]
    fn reassembly_ignores_malformed_and_duplicate_chunks() {
        let mut frames = Reassembler::default();
        assert_eq!(frames.push(chunk(1, 0, 0)), None);
        assert_eq!(frames.push(chunk(1, 2, 2)), None);
        assert_eq!(frames.push(chunk(1, 0, u32::MAX)), None);
        assert_eq!(frames.push(chunk(1, 0, 2)), None);
        assert_eq!(frames.push(chunk(1, 0, 2)), None, "a duplicate");
        assert_eq!(frames.push(chunk(1, 1, 3)), None, "another chunk count");
        assert!(frames.push(chunk(1, 1, 2)).is_some());
    }

    #[test]
    fn a_rebooted_telescopes_frames_are_shown() {
        let mut frames = Reassembler::default();
        assert!(frames.push(chunk(500, 0, 1)).is_some());
        assert_eq!(frames.push(chunk(0, 0, 1)).unwrap().frame_id, 0);
        assert!(frames.push(chunk(1, 0, 1)).is_some());
        // Soon after connecting the IDs are close; the silence of the reboot tells.
        frames.restart();
        assert!(frames.push(chunk(0, 0, 1)).is_some());
    }

    async fn send(to: SocketAddr, source: &str, bytes: &[u8]) {
        let socket = UdpSocket::bind((source, 0)).await.unwrap();
        socket.send_to(bytes, to).await.unwrap();
    }

    fn live_view_port(session: &Session) -> SocketAddr {
        ([127, 0, 0, 1], session.live_view_addr().port()).into()
    }

    #[tokio::test]
    async fn frames_reach_the_session() {
        let (session, _fake) = connected().await;
        let mut frames = session.live_view_frames();
        let to = live_view_port(&session);
        send(to, "127.0.0.2", &chunk(1, 0, 1).encode_to_vec()).await;
        send(to, "127.0.0.1", &[0xFF; 8]).await;
        send(to, "127.0.0.1", &chunk(2, 0, 1).encode_to_vec()).await;
        let frame = timeout(Duration::from_secs(2), frames.wait_for(Option::is_some))
            .await
            .expect("no frame")
            .unwrap()
            .clone();
        assert_eq!(frame.unwrap().frame_id, 2, "a stranger's frame was taken");
        let state = wait_state(&session, Duration::from_secs(1), |s| s.live_view.shown == 1).await;
        assert_eq!(state.live_view_decode_errors, 1);
    }

    #[tokio::test]
    async fn a_busy_live_view_port_does_not_stop_the_session() {
        let holder = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let busy = holder.local_addr().unwrap();
        let (session, _fake, _) = connect_fake(
            |telescope| crate::session::SessionConfig {
                live_view: LiveViewBind::Addr(busy),
                ..test_config(telescope)
            },
            1,
        )
        .await;
        let session = session.unwrap();
        let error = session.state().borrow().live_view_bind_error.clone();
        assert!(error.unwrap().contains("live-view"));
    }
}
