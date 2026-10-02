//! Pushes OSD canvas snapshots, recording commands, and the operator's choice
//! of display source from `flo` to a `camshow` instance over a localhost TCP
//! connection.
//!
//! The link is best-effort: camshow may be down, restart, or never run at
//! all. This task connects, retries on failure, and forwards whatever data
//! is currently buffered. flo's main loop is unaffected by camshow being
//! unavailable.

use std::net::SocketAddr;

use camshow_protocol::{
    CamshowToFlo, FloCamshowCodec, FloToCamshow, PROTOCOL_VERSION, RecordingStart,
};
use color_eyre::eyre::Result;
use flo_core::{CommandSource, DisplaySource, FloCommand, FloEvent, RtpTarget};
use futures::{SinkExt, StreamExt};
use osd_utils::OsdCache;
use tokio::{net::TcpStream, sync::mpsc, sync::watch};
use tokio_util::codec::{FramedRead, FramedWrite};
use tracing::{debug, info, warn};

/// Recording commands flo's coordinator sends to the camshow client.
#[derive(Debug, Clone)]
pub(crate) enum Command {
    Start(Box<RecordingStart>),
    Stop,
}

const RECONNECT_DELAY: std::time::Duration = std::time::Duration::from_secs(1);

#[expect(
    clippy::too_many_arguments,
    reason = "one channel endpoint per argument; bundling them would only move the list"
)]
pub(crate) async fn run(
    addr: String,
    mut canvas_rx: watch::Receiver<OsdCache>,
    mut command_rx: mpsc::UnboundedReceiver<Command>,
    mut display_source_rx: watch::Receiver<DisplaySource>,
    mut rtp_targets_rx: watch::Receiver<Vec<RtpTarget>>,
    mut precapture_secs_rx: watch::Receiver<f64>,
    preview_addr_tx: watch::Sender<Option<SocketAddr>>,
    flo_events_tx: tokio::sync::broadcast::Sender<FloEvent>,
) -> Result<()> {
    info!("camshow link target: {addr}");
    loop {
        match TcpStream::connect(&addr).await {
            Ok(stream) => {
                info!("connected to camshow at {addr}");
                if let Err(e) = serve_connection(
                    stream,
                    &mut canvas_rx,
                    &mut command_rx,
                    &mut display_source_rx,
                    &mut rtp_targets_rx,
                    &mut precapture_secs_rx,
                    &preview_addr_tx,
                    &flo_events_tx,
                )
                .await
                {
                    warn!("camshow link to {addr} failed: {e}");
                } else {
                    info!("camshow link to {addr} closed");
                }
            }
            Err(e) => {
                debug!("camshow connect to {addr} failed: {e}");
            }
        }
        tokio::time::sleep(RECONNECT_DELAY).await;
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "one channel endpoint per argument; bundling them would only move the list"
)]
async fn serve_connection(
    stream: TcpStream,
    canvas_rx: &mut watch::Receiver<OsdCache>,
    command_rx: &mut mpsc::UnboundedReceiver<Command>,
    display_source_rx: &mut watch::Receiver<DisplaySource>,
    rtp_targets_rx: &mut watch::Receiver<Vec<RtpTarget>>,
    precapture_secs_rx: &mut watch::Receiver<f64>,
    preview_addr_tx: &watch::Sender<Option<SocketAddr>>,
    flo_events_tx: &tokio::sync::broadcast::Sender<FloEvent>,
) -> Result<()> {
    let camshow_ip = stream.peer_addr()?.ip();
    stream.set_nodelay(true).ok();
    let (read_half, write_half) = stream.into_split();
    let mut requests = FramedRead::new(read_half, FloCamshowCodec::default());
    let mut sink = FramedWrite::new(write_half, FloCamshowCodec::default());
    sink.send(FloToCamshow::Hello {
        protocol_version: PROTOCOL_VERSION,
    })
    .await?;

    // Mark current canvas value as seen so we don't immediately push a
    // potentially-stale snapshot from before this connection started.
    canvas_rx.mark_unchanged();

    // The display source, by contrast, is resent unconditionally on every
    // connection: this is a *state*, not an event, and camshow resets itself to
    // the webcam whenever the link drops. Without this a camshow restart would
    // leave the operator looking at the webcam with the RC switch still asking
    // for the IR view.
    let source = *display_source_rx.borrow_and_update();
    sink.send(FloToCamshow::SetDisplaySource { source }).await?;

    // Also a state, and for the same reason: camshow's pre-capture buffer
    // starts empty and disabled on every run, so a camshow restart would
    // silently give the operator a recording with no pre-capture at all.
    let secs = *precapture_secs_rx.borrow_and_update();
    sink.send(FloToCamshow::SetPreCaptureSeconds { secs })
        .await?;

    loop {
        tokio::select! {
            // Recording commands take priority over OSD updates: the
            // semantics matter and they're rare.
            biased;
            cmd = command_rx.recv() => {
                let Some(cmd) = cmd else {
                    debug!("recording command channel closed; ending camshow link");
                    return Ok(());
                };
                let msg = match cmd {
                    Command::Start(start) => FloToCamshow::StartRecording(start),
                    Command::Stop => FloToCamshow::StopRecording,
                };
                sink.send(msg).await?;
            }
            res = display_source_rx.changed() => {
                res?;
                let source = *display_source_rx.borrow_and_update();
                sink.send(FloToCamshow::SetDisplaySource { source }).await?;
            }
            res = rtp_targets_rx.changed() => {
                res?;
                let targets = rtp_targets_rx.borrow_and_update().clone();
                sink.send(FloToCamshow::SetRtpTargets { targets }).await?;
            }
            res = precapture_secs_rx.changed() => {
                res?;
                let secs = *precapture_secs_rx.borrow_and_update();
                sink.send(FloToCamshow::SetPreCaptureSeconds { secs }).await?;
            }
            res = canvas_rx.changed() => {
                res?;
                let canvas = canvas_rx.borrow_and_update().clone();
                sink.send(FloToCamshow::Osd(canvas)).await?;
            }
            request = requests.next() => {
                let Some(request) = request else {
                    return Ok(());
                };
                match request? {
                    CamshowToFlo::SetDisplaySource { source } => {
                        let _ = flo_events_tx.send(FloEvent::Command(
                            FloCommand::SetDisplaySource(source),
                            CommandSource::Bui,
                        ));
                    }
                    CamshowToFlo::RtpTargets { targets } => {
                        let _ = flo_events_tx.send(FloEvent::Command(
                            FloCommand::SetRtpTargets(targets),
                            CommandSource::Camshow,
                        ));
                    }
                    CamshowToFlo::PreviewPort { port } => {
                        preview_addr_tx.send(Some(SocketAddr::new(camshow_ip, port)))?;
                    }
                }
            }
        }
    }
}
