use std::io::{Seek, Write};

use color_eyre::eyre::Result;
use flo_core::{
    FloControllerConfig, GimbalEncoderData, GimbalEncoderOffsets, GimbalProvenance, MomentCentroid,
    Px4Params, SaveToDiskMsg, StampedBMsg, StampedJson, StampedMomentCentroid,
};
use serde::{Deserialize, Serialize};

use crate::json_lines_writer::JsonLinesWriter;

/// A stand-in for what a real run records: FLO plus a composing binary, as an
/// extension-bearing deployment would report.
#[cfg(test)]
fn test_versions() -> Vec<flo_core::ComponentVersion> {
    vec![
        flo_core::ComponentVersion {
            name: "flo".to_owned(),
            version: "0.1.0".to_owned(),
            git_revision: "abc123".to_owned(),
            dirty: Some(false),
        },
        flo_core::ComponentVersion {
            name: "flo-extension-app".to_owned(),
            version: "4.2.0".to_owned(),
            git_revision: "def456".to_owned(),
            dirty: Some(true),
        },
    ]
}

/// The recording has to say what produced it. FLO is usually one component of a
/// binary built elsewhere, so without this a `.floz` cannot be traced back to
/// the program that wrote it.
#[test]
fn test_component_versions_are_saved() -> Result<()> {
    use chrono::TimeZone;
    use std::io::Read as _;

    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    let creation_time = chrono::FixedOffset::east_opt(0)
        .expect("valid fixed offset")
        .with_ymd_and_hms(2026, 5, 28, 12, 0, 0)
        .single()
        .expect("valid datetime");
    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        creation_time.into(),
        output_dir.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);
    handle.join().expect("writer thread panicked")?;

    let floz_path = output_dir.with_extension("floz");
    let fd = std::fs::File::open(&floz_path)?;
    let mut archive = zip::ZipArchive::new(std::io::BufReader::new(fd))?;
    let mut saved = String::new();
    archive
        .by_name(flo_core::VERSIONS_FNAME)?
        .read_to_string(&mut saved)?;

    let parsed: Vec<flo_core::ComponentVersion> = serde_yaml::from_str(&saved)?;
    assert_eq!(parsed, test_versions(), "round trip must be lossless");
    // The composing binary is the whole point: a record naming only FLO would
    // not identify the program that ran.
    assert!(parsed.iter().any(|c| c.name == "flo-extension-app"));
    assert_eq!(
        parsed[1].dirty,
        Some(true),
        "a build from a modified tree must stay distinguishable"
    );

    Ok(())
}

/// Test that StampedMomentCentroid contains all fields in MomentCentroid.
#[test]
fn test_stamped_is_superset() -> Result<()> {
    // This deserializes `MomentCentroid`, adds a field, and then serializes to
    // `StampedMomentCentroid`. Due to the `deny_unknown_fields` attribute on
    // `StampedMomentCentroid`, this ensures that new fields added to
    // `MomentCentroid` during development remain part of
    // `StampedMomentCentroid`. We could theoretically write a macro to
    // auto-generated `StampedMomentCentroid` from `MomentCentroid` but writing
    // macros gets ugly.

    let mc = MomentCentroid::default();
    let received_timestamp = chrono::Local::now();
    let received_timestamp_value = serde_json::to_value(received_timestamp)?;

    let mut json_value = serde_json::to_value(mc)?;
    let obj = json_value.as_object_mut().unwrap();
    if obj
        .insert("received_timestamp".to_string(), received_timestamp_value)
        .is_some()
    {
        color_eyre::eyre::bail!("'received_timestamp' field already in MomentCentroid");
    }
    let _smc: StampedMomentCentroid = serde_json::from_value(json_value)?;
    Ok(())
}

#[test]
fn test_writer_task_creates_floz_on_toggle_off() -> Result<()> {
    use chrono::TimeZone;

    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    let creation_time = chrono::FixedOffset::east_opt(0)
        .expect("valid fixed offset")
        .with_ymd_and_hms(2026, 5, 28, 12, 0, 0)
        .single()
        .expect("valid datetime");

    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        creation_time.into(),
        output_dir.clone(),
        false,
    ))))?;

    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);

    handle.join().expect("writer thread panicked")?;

    let floz_path = output_dir.with_extension("floz");
    assert!(
        floz_path.exists(),
        "expected floz file at {}",
        floz_path.as_std_path().display()
    );
    assert!(
        !output_dir.exists(),
        "expected output dir removed: {}",
        output_dir.as_std_path().display()
    );

    floz_parser::floz_parse_path(&floz_path)?;

    Ok(())
}

#[test]
fn test_raw_config_source_is_saved_verbatim() -> Result<()> {
    use chrono::TimeZone;
    use std::io::Read as _;

    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let raw_config_source = "geometry: MovingCamera\nflo-strand-cam:\n  camera_name: cam1\n";

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(
            rx,
            &config,
            Some(raw_config_source),
            &test_versions(),
            buffered_secs_tx,
        )
    });

    let creation_time = chrono::FixedOffset::east_opt(0)
        .expect("valid fixed offset")
        .with_ymd_and_hms(2026, 5, 28, 12, 0, 0)
        .single()
        .expect("valid datetime");

    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        creation_time.into(),
        output_dir.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);

    handle.join().expect("writer thread panicked")?;

    let floz_path = output_dir.with_extension("floz");
    let fd = std::fs::File::open(&floz_path)?;
    let mut archive = zip::ZipArchive::new(std::io::BufReader::new(fd))?;
    let mut saved = String::new();
    archive
        .by_name(FLO_CONFIG_SOURCE_FNAME)?
        .read_to_string(&mut saved)?;

    assert_eq!(saved, raw_config_source);

    Ok(())
}

#[test]
fn test_precapture_buffer_is_written_to_recording() -> Result<()> {
    // Data sent *before* recording starts, while a pre-capture window is set,
    // must end up in the recording (the "time travel" capture).
    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    // Enable a generous pre-capture window, then send a centroid while NOT
    // recording. It should be buffered in RAM.
    tx.send(SaveToDiskMsg::SetPreCaptureSeconds(60.0))?;
    let buffered_centroid = MomentCentroid {
        framenumber: 42,
        ..Default::default()
    };
    tx.send(SaveToDiskMsg::CentroidData((
        chrono::Local::now(),
        buffered_centroid,
    )))?;

    // Now start a pre-capture recording. The buffered centroid must be
    // flushed into it.
    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        output_dir.clone(),
        true,
    ))))?;

    // A live centroid after recording started.
    let live_centroid = MomentCentroid {
        framenumber: 43,
        ..Default::default()
    };
    tx.send(SaveToDiskMsg::CentroidData((
        chrono::Local::now(),
        live_centroid,
    )))?;

    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);

    handle.join().expect("writer thread panicked")?;

    let floz_path = output_dir.with_extension("floz");
    let archive = floz_parser::floz_parse_path(&floz_path)?;
    let framenumbers: Vec<u32> = archive.centroids.iter().map(|c| c.framenumber).collect();
    assert_eq!(
        framenumbers,
        vec![42, 43],
        "pre-captured centroid (42) must precede the live one (43)"
    );

    Ok(())
}

#[test]
fn test_normal_recording_excludes_precapture_buffer() -> Result<()> {
    // A normal recording (include_precapture = false) must NOT pull in data
    // buffered before it started.
    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    tx.send(SaveToDiskMsg::SetPreCaptureSeconds(60.0))?;
    let buffered_centroid = MomentCentroid {
        framenumber: 42,
        ..Default::default()
    };
    tx.send(SaveToDiskMsg::CentroidData((
        chrono::Local::now(),
        buffered_centroid,
    )))?;

    // Normal recording: include_precapture = false.
    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        output_dir.clone(),
        false,
    ))))?;

    let live_centroid = MomentCentroid {
        framenumber: 43,
        ..Default::default()
    };
    tx.send(SaveToDiskMsg::CentroidData((
        chrono::Local::now(),
        live_centroid,
    )))?;

    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);

    handle.join().expect("writer thread panicked")?;

    let floz_path = output_dir.with_extension("floz");
    let archive = floz_parser::floz_parse_path(&floz_path)?;
    let framenumbers: Vec<u32> = archive.centroids.iter().map(|c| c.framenumber).collect();
    assert_eq!(
        framenumbers,
        vec![43],
        "normal recording must contain only the live centroid (43)"
    );

    Ok(())
}

/// The correction stream is only usable for post-processing if it is byte-exact:
/// a GNSS tool reads the file as RTCM3, so any framing, escaping or reordering
/// this writer added would make it unreadable.
#[test]
fn test_ntrip_rtcm_is_recorded_verbatim_and_in_order() -> Result<()> {
    use std::io::Read as _;

    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    // Two frames buffered before the recording starts and two after it, so the
    // pre-capture path and the live path have to concatenate into one stream.
    // The payloads include a NUL and a 0xd3 (RTCM3's own preamble) because a
    // text-shaped sink would mangle exactly those.
    let frames: Vec<Vec<u8>> = vec![
        vec![0xd3, 0x00, 0x13, 0x3e, 0xd0],
        vec![0xd3, 0x00, 0x00, 0xff, 0x0a, 0x00],
        vec![0xd3, 0x00, 0x08, 0x41],
        vec![0xd3, 0x00, 0x7a, 0x00, 0x00, 0xd3],
    ];

    tx.send(SaveToDiskMsg::SetPreCaptureSeconds(60.0))?;
    for frame in &frames[..2] {
        tx.send(SaveToDiskMsg::NtripRtcm(frame.clone()))?;
    }
    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        output_dir.clone(),
        true,
    ))))?;
    for frame in &frames[2..] {
        tx.send(SaveToDiskMsg::NtripRtcm(frame.clone()))?;
    }
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);
    handle.join().expect("writer thread panicked")?;

    let floz_path = output_dir.with_extension("floz");
    let fd = std::fs::File::open(&floz_path)?;
    let mut archive = zip::ZipArchive::new(std::io::BufReader::new(fd))?;
    let mut saved = Vec::new();
    archive
        .by_name(flo_core::NTRIP_RTCM_FNAME)?
        .read_to_end(&mut saved)?;

    let expected: Vec<u8> = frames.concat();
    assert_eq!(
        saved, expected,
        "the recorded stream must be the concatenated frames, byte for byte"
    );

    Ok(())
}

/// Without a recording in progress and no pre-capture window, corrections are
/// relayed but not kept: there is no file to put them in.
#[test]
fn test_ntrip_rtcm_is_absent_when_nothing_arrived() -> Result<()> {
    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        output_dir.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);
    handle.join().expect("writer thread panicked")?;

    let floz_path = output_dir.with_extension("floz");
    let fd = std::fs::File::open(&floz_path)?;
    let mut archive = zip::ZipArchive::new(std::io::BufReader::new(fd))?;
    assert!(
        archive.by_name(flo_core::NTRIP_RTCM_FNAME).is_err(),
        "an empty correction file would suggest a caster was configured"
    );

    Ok(())
}

#[cfg(test)]
fn test_px4_params() -> Px4Params {
    use chrono::TimeZone as _;
    use flo_core::Px4ParamValue;

    // Fixed rather than `now()` so two calls compare equal: these tests assert a
    // lossless round trip through the archive.
    let retrieved_at = chrono::FixedOffset::east_opt(0)
        .expect("valid fixed offset")
        .with_ymd_and_hms(2026, 8, 12, 9, 30, 0)
        .single()
        .expect("valid datetime");

    Px4Params {
        retrieved_at: retrieved_at.into(),
        reported_count: 2,
        complete: true,
        params: [
            ("SDLOG_PROFILE".to_owned(), Px4ParamValue::Int(17)),
            ("MPC_XY_P".to_owned(), Px4ParamValue::Real(0.95)),
        ]
        .into_iter()
        .collect(),
        missing_indices: Vec::new(),
    }
}

/// Read a recording back and return one of its YAML members, if it has it.
#[cfg(test)]
fn read_yaml_member<T: serde::de::DeserializeOwned>(
    floz_path: &camino::Utf8Path,
    member: &str,
) -> Result<Option<T>> {
    use std::io::Read as _;

    let fd = std::fs::File::open(floz_path)?;
    let mut archive = zip::ZipArchive::new(std::io::BufReader::new(fd))?;
    let mut saved = String::new();
    match archive.by_name(member) {
        core::result::Result::Ok(mut entry) => {
            entry.read_to_string(&mut saved)?;
        }
        Err(_) => return Ok(None),
    }
    Ok(Some(serde_yaml::from_str(&saved)?))
}

#[cfg(test)]
fn read_px4_params(floz_path: &camino::Utf8Path) -> Result<Option<Px4Params>> {
    read_yaml_member(floz_path, flo_core::PX4_PARAMS_FNAME)
}

#[cfg(test)]
fn test_imops_settings(threshold: u8) -> flo_core::ImOpsSettings {
    flo_core::ImOpsSettings::new(vec![flo_core::CameraImOps {
        camera_name: "main".into(),
        role: flo_core::StrandCamRole::Main,
        params: flo_core::ImOpsParams {
            enabled: true,
            threshold,
            center_x: 640,
            center_y: 512,
        },
    }])
}

/// A recording says what the detector was set to when it began, even when the
/// operator changes it part way through -- the change is a command and is
/// logged as one -- and the next recording starts from the changed settings.
#[test]
fn test_imops_settings_are_those_at_recording_start() -> Result<()> {
    let base_dir = tempfile::tempdir()?;
    let first = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("first.flo"))
        .expect("tempdir path must be valid utf-8");
    let second = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("second.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    tx.send(SaveToDiskMsg::ImOpsSettings(test_imops_settings(200)))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        first.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::ImOpsSettings(test_imops_settings(150)))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        second.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);
    handle.join().expect("writer thread panicked")?;

    let read = |path: &camino::Utf8Path| {
        read_yaml_member::<flo_core::ImOpsSettings>(
            &path.with_extension("floz"),
            flo_core::IMOPS_FNAME,
        )
    };
    assert_eq!(read(&first)?, Some(test_imops_settings(200)));
    assert_eq!(read(&second)?, Some(test_imops_settings(150)));
    Ok(())
}

/// Reading the flight controller's parameters takes long enough that a recording
/// may well have started first, so a snapshot has to reach the recording that is
/// already running -- not only the ones started after it.
#[test]
fn test_px4_params_reach_a_recording_already_in_progress() -> Result<()> {
    let base_dir = tempfile::tempdir()?;
    let output_dir = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("session.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        output_dir.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::Px4Params(Box::new(test_px4_params())))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);
    handle.join().expect("writer thread panicked")?;

    let saved =
        read_px4_params(&output_dir.with_extension("floz"))?.expect("recording must carry them");
    assert_eq!(saved, test_px4_params());

    Ok(())
}

/// And it has to be kept for the rest of the session: it describes the flight
/// controller, not the moment it was read.
#[test]
fn test_px4_params_reach_a_later_recording() -> Result<()> {
    let base_dir = tempfile::tempdir()?;
    let first = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("first.flo"))
        .expect("tempdir path must be valid utf-8");
    let second = camino::Utf8PathBuf::from_path_buf(base_dir.path().join("second.flo"))
        .expect("tempdir path must be valid utf-8");

    let (tx, rx) = tokio::sync::mpsc::unbounded_channel();
    let config = FloControllerConfig::default();
    let (buffered_secs_tx, _buffered_secs_rx) = tokio::sync::watch::channel(0.0);
    let handle = std::thread::spawn(move || {
        writer_task_main(rx, &config, None, &test_versions(), buffered_secs_tx)
    });

    // A recording that ends before the parameters ever arrive cannot have them,
    // and must not be given an empty file suggesting otherwise.
    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        first.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;

    tx.send(SaveToDiskMsg::Px4Params(Box::new(test_px4_params())))?;

    tx.send(SaveToDiskMsg::ToggleSavingFloz(Some((
        chrono::Local::now(),
        second.clone(),
        false,
    ))))?;
    tx.send(SaveToDiskMsg::ToggleSavingFloz(None))?;
    tx.send(SaveToDiskMsg::Quit)?;
    drop(tx);
    handle.join().expect("writer thread panicked")?;

    assert!(
        read_px4_params(&first.with_extension("floz"))?.is_none(),
        "a recording made before the parameters arrived must not claim to have them"
    );
    let saved =
        read_px4_params(&second.with_extension("floz"))?.expect("recording must carry them");
    assert_eq!(saved, test_px4_params());
    // An int32 and a float must still be distinguishable after the round trip:
    // MAVLink carries both in the same field and only the type says which.
    assert_eq!(
        saved.params["SDLOG_PROFILE"],
        flo_core::Px4ParamValue::Int(17)
    );
    assert_eq!(
        saved.params["MPC_XY_P"],
        flo_core::Px4ParamValue::Real(0.95)
    );

    Ok(())
}

fn with_received_timestamp(
    mc: MomentCentroid,
    received_timestamp: chrono::DateTime<chrono::Local>,
) -> StampedMomentCentroid {
    StampedMomentCentroid {
        received_timestamp,
        schema_version: mc.schema_version,
        framenumber: mc.framenumber,
        timestamp_source: mc.timestamp_source.clone(),
        timestamp: mc.timestamp,
        mu00: mc.mu00,
        mu01: mc.mu01,
        mu10: mc.mu10,
        center_x: mc.center_x,
        center_y: mc.center_y,
        cam_name: mc.cam_name,
    }
}

/// Attempt to shutdown writer.
///
/// This will not necessarily always work as drop is not guaranteed to be called.
pub(crate) struct WriteCloser {
    flo_write_tx: tokio::sync::mpsc::UnboundedSender<SaveToDiskMsg>,
}

impl WriteCloser {
    pub(crate) fn new(flo_write_tx: tokio::sync::mpsc::UnboundedSender<SaveToDiskMsg>) -> Self {
        Self { flo_write_tx }
    }
}

impl Drop for WriteCloser {
    fn drop(&mut self) {
        tracing::trace!("quitting writer because WriteCloser dropped");
        match self.flo_write_tx.send(SaveToDiskMsg::Quit) {
            Ok(_) => {}
            Err(e) => {
                tracing::info!("WriteCloser could not send quit message: {:?}", e);
            }
        }
    }
}

/// What the session has learned about the hardware it is recording from.
///
/// Each of these is read once, when FLO reaches the device in question, and each
/// belongs in every recording of the session rather than in whichever one
/// happened to be running at the time. The writer therefore keeps them: a
/// recording already in progress gets one as soon as it lands, and every
/// recording started afterwards gets it at creation.
///
/// Reading them is not instant -- the flight controller's parameter set takes
/// the better part of a minute over a telemetry link -- so "the recording that
/// happened to be running" is a real case, not a theoretical one.
#[derive(Default)]
struct SessionProvenance {
    /// FLO's detector settings as of now. Unlike the others this changes during
    /// the session, so it is written only when a recording is created.
    imops: Option<flo_core::ImOpsSettings>,
    /// Gimbal encoder offsets, which arrive repeatedly; the latest wins.
    encoder_offsets: Option<GimbalEncoderOffsets>,
    /// The gimbal controller's identity and stored configuration.
    gimbal: Option<Box<GimbalProvenance>>,
    /// Every parameter the flight controller holds.
    px4_params: Option<Box<Px4Params>>,
}

/// Listen to a Receiver for messages and save the data to disk.
///
/// This function only exits upon error or when the Sender counterpart to the
/// Receiver has closed. It blocks and does not use an async context and thus
/// should be spawned with `tokio::task::spawn_blocking`. There would be little
/// benefit to making this fully async because writing to files with tokio
/// anyway uses `tokio::task::spawn_blocking`.
#[tracing::instrument(skip_all)]
pub(crate) fn writer_task_main(
    mut flo_write_rx: tokio::sync::mpsc::UnboundedReceiver<SaveToDiskMsg>,
    config: &FloControllerConfig,
    raw_config_source: Option<&str>,
    component_versions: &[flo_core::ComponentVersion],
    buffered_secs_tx: tokio::sync::watch::Sender<f64>,
) -> Result<()> {
    use SaveToDiskMsg::*;
    use std::time::{Duration, Instant};

    let mut writing_state: Option<WritingState> = None;
    const FLUSH_INTERVAL: u64 = 1;
    let flush_interval = Duration::from_secs(FLUSH_INTERVAL);

    let mut last_flushed = Instant::now();

    tracing::debug!("Starting floz writer task. {}:{}", file!(), line!());

    let mut session_provenance = SessionProvenance::default();

    // Pre-capture ("post-trigger") RAM buffer. Holds recent data messages
    // while not recording so that starting a recording also writes the
    // preceding window to disk.
    let mut precapture = PreCaptureBuffer::new();

    // Ideally we would have a timeout here, but this is not available.

    while let Some(msg) = flo_write_rx.blocking_recv() {
        tracing::trace!("processing message {msg:?}");
        match msg {
            Quit => {
                break;
            }
            SetPreCaptureSeconds(secs) => {
                precapture.set_window_secs(secs);
                let _ = buffered_secs_tx.send(precapture.buffered_secs());
            }
            ImOpsSettings(settings) => {
                session_provenance.imops = Some(settings);
            }
            ToggleSavingFloz(values) => {
                if let Some((creation_time, output_dirname, include_precapture)) = values {
                    tracing::info!("Saving FLO data to {output_dirname}");
                    if writing_state.is_none() {
                        let mut ws = WritingState::new(
                            creation_time,
                            output_dirname,
                            &session_provenance,
                            config,
                            raw_config_source,
                            component_versions,
                        )?;
                        // For a pre-capture ("post-trigger") recording, flush
                        // the buffered window into the new recording first so
                        // it begins in the past. A normal recording leaves the
                        // buffer untouched and starts from now.
                        if include_precapture {
                            let buffered = precapture.drain();
                            if !buffered.is_empty() {
                                tracing::info!(
                                    "Writing {} pre-captured messages to recording",
                                    buffered.len()
                                );
                            }
                            for (_stamp, buffered_msg) in buffered {
                                ws.save_data_msg(buffered_msg)?;
                            }
                            let _ = buffered_secs_tx.send(precapture.buffered_secs());
                        }
                        writing_state = Some(ws);
                    }
                } else {
                    tracing::info!("Done saving FLO data");
                    // This will drop the writers and thus close them.
                    writing_state = None;
                }
            }
            GimbalEncoderOffsets(offsets) => {
                if let Some(ref mut ws) = writing_state.as_mut() {
                    ws.save_encoder_offsets(&offsets)?;
                }
                session_provenance.encoder_offsets = Some(offsets);
            }
            GimbalProvenance(provenance) => {
                if let Some(ref mut ws) = writing_state.as_mut() {
                    ws.save_gimbal_provenance(&provenance)?;
                }
                session_provenance.gimbal = Some(provenance);
            }
            Px4Params(params) => {
                if let Some(ref mut ws) = writing_state.as_mut() {
                    ws.save_px4_params(&params)?;
                }
                session_provenance.px4_params = Some(params);
            }
            // All remaining variants carry per-event data. While recording,
            // write them straight to disk; otherwise feed the pre-capture
            // buffer (which itself ignores them when the window is zero).
            data_msg => {
                if let Some(ref mut ws) = writing_state.as_mut() {
                    ws.save_data_msg(data_msg)?;
                } else if precapture.push(data_msg) {
                    let _ = buffered_secs_tx.send(precapture.buffered_secs());
                }
            }
        }
        tracing::trace!("processing message done");

        // after processing message, check if we should flush data.
        if last_flushed.elapsed() > flush_interval {
            // flush all writers
            if let Some(ref mut ws) = writing_state {
                ws.flush_all()?;
            }

            last_flushed = Instant::now();
        }
    }
    tracing::info!("Done with floz writer task.");
    Ok(())
}

/// RAM ring buffer of recent data messages for pre-capture recording.
///
/// Messages are retained with the wall-clock time they were dequeued. The
/// buffer keeps at most `window_secs` worth of data, trimming the oldest
/// messages as new ones arrive. A zero window disables buffering entirely.
struct PreCaptureBuffer {
    window_secs: f64,
    inner: std::collections::VecDeque<(chrono::DateTime<chrono::Local>, SaveToDiskMsg)>,
}

impl PreCaptureBuffer {
    fn new() -> Self {
        Self {
            window_secs: 0.0,
            inner: std::collections::VecDeque::new(),
        }
    }

    /// Update the buffer window. Zero (or negative) disables buffering and
    /// discards anything currently held.
    fn set_window_secs(&mut self, secs: f64) {
        if secs > 0.0 {
            self.window_secs = secs;
            self.trim(chrono::Local::now());
        } else {
            self.window_secs = 0.0;
            self.inner.clear();
        }
    }

    /// Buffer a data message. Returns `true` if it was retained (i.e. the
    /// buffer is enabled), so callers can avoid recomputing the buffered span
    /// when nothing changed.
    fn push(&mut self, msg: SaveToDiskMsg) -> bool {
        if self.window_secs <= 0.0 {
            return false;
        }
        let now = chrono::Local::now();
        self.inner.push_back((now, msg));
        self.trim(now);
        true
    }

    /// Drop messages older than the window relative to `now`.
    fn trim(&mut self, now: chrono::DateTime<chrono::Local>) {
        while let Some((stamp, _)) = self.inner.front() {
            if secs_between(*stamp, now) > self.window_secs {
                self.inner.pop_front();
            } else {
                break;
            }
        }
    }

    /// Number of seconds of data currently buffered (span between the oldest
    /// and newest retained message).
    fn buffered_secs(&self) -> f64 {
        match (self.inner.front(), self.inner.back()) {
            (Some((first, _)), Some((last, _))) => secs_between(*first, *last),
            _ => 0.0,
        }
    }

    /// Take all buffered messages, leaving the buffer empty.
    fn drain(
        &mut self,
    ) -> std::collections::VecDeque<(chrono::DateTime<chrono::Local>, SaveToDiskMsg)> {
        std::mem::take(&mut self.inner)
    }
}

fn secs_between(
    earlier: chrono::DateTime<chrono::Local>,
    later: chrono::DateTime<chrono::Local>,
) -> f64 {
    (later - earlier).num_milliseconds() as f64 / 1000.0
}

const README_MD_FNAME: &str = "README.md";
const FLO_CONFIG_SOURCE_FNAME: &str = "flo-config-source.yaml";

#[derive(Debug, PartialEq, Eq, Clone, Serialize, Deserialize)]
struct FloMetadata {
    git_revision: String,
    creation_time: chrono::DateTime<chrono::FixedOffset>,
    timezone: String,
}

struct WritingState {
    output_dirname: camino::Utf8PathBuf,
    /// The readme file in the output directory.
    ///
    /// We keep this file open to establish locking on the open directory.
    ///
    /// In theory, we might prefer an open reference to the directory itself,
    /// but this does not seem possible. So we have a potential slight race
    /// condition when we have our directory but not yet the file handle on
    /// readme.
    readme_fd: Option<std::fs::File>,
    centroid_wtr: csv::Writer<Box<dyn Write + Send>>,
    tracking_state_wtr: csv::Writer<Box<dyn Write + Send>>,
    motor_position_wtr: csv::Writer<Box<dyn Write + Send>>,
    encoder_offsets_wtr: Option<csv::Writer<Box<dyn Write + Send>>>,
    encoder_data_wtr: Option<csv::Writer<Box<dyn Write + Send>>>,
    mavlink_data_wtr: Option<JsonLinesWriter<Box<dyn Write + Send>>>,
    broadway_data_wtr: Option<JsonLinesWriter<Box<dyn Write + Send>>>,
    /// Raw RTCM3, not a serializer: see [`flo_core::NTRIP_RTCM_FNAME`].
    ntrip_rtcm_wtr: Option<Box<dyn Write + Send>>,
    /// One JSONL file per registered extension, opened lazily on the first
    /// record. Keyed by extension name (e.g. "extension" → `extension.jsonl`).
    extension_wtrs:
        std::collections::BTreeMap<&'static str, JsonLinesWriter<Box<dyn Write + Send>>>,
}

fn _test_writing_state_is_send() {
    // Compile-time test to ensure WritingState implements Send trait.
    fn implements<T: Send>() {}
    implements::<WritingState>();
}

fn readme_contents() -> String {
    // This text is stored uncompressed and as the first entry in the `.floz`
    // archive, so its leading bytes also serve to identify the file format.
    format!(
        r#"# FLO data file (`.floz`)

This is a data file saved by `{name}` (version {version}), part of the FLO
(Fast Lock-On) project for high-resolution videography of moving subjects using
a camera system that automatically tracks the subject.

Project home page: <https://github.com/strawlab/flo>

FLO is described in:

> Vo-Doan TT, Titov VV, Harrap MJM, Lochner S, Straw AD. High Resolution
> Outdoor Videography of Insects Using Fast Lock-On Tracking. Science Robotics
> 9(95), eadm7689 (2024). DOI: 10.1126/scirobotics.adm7689

## File format

A `.floz` file is a standard ZIP archive. You can open it with any ZIP tool, or
analyze it with the tools at <https://github.com/strawlab/flo-data-analysis>.
The archive typically contains:

- `README.md` — this file (stored uncompressed and first).
- `flo-metadata.yaml` — recording metadata (FLO git revision, creation time,
  timezone).
- `flo-config.yaml` — the FLO controller configuration in effect for this
  recording (geometry, Kalman filter and PID gains, calibration functions).
- `flo-config-source.yaml` — the verbatim configuration file supplied by the
  operator (via `--config`), if any. This may include sections not reflected
  in `flo-config.yaml`, such as a composition binary's own settings (e.g.
  `flo-strand-cam:`).
- `tracking_state.csv` — per-update tracking estimates and motor commands
  (estimated and observed pan/tilt/distance, motor commands, predictions).
- `centroid.csv` — subject image coordinates received from the camera.
- `imops.yaml` — FLO's detector settings (on or off, threshold and image
  center, per tracking camera) in effect when the recording began
  (`schema_version: 1`). The operator can change these from the BUI while FLO
  runs; each change made during the recording is in `broadway.jsonl` as a
  `SetImOpsParams` command carrying all four settings, stamped with when it
  happened. In a post-trigger recording the buffered stretch before the trigger
  predates this snapshot, so a `SetImOpsParams` in that stretch was made before
  it, not after.
- `motor_positions.csv` — measured motor/gimbal positions over time.
- `encoder_data.csv` — raw gimbal IMU and encoder readings.
- `encoder_offsets.csv` — gimbal encoder offsets used during the recording.
- `gimbal-provenance.yaml` — gimbal controller identity (microcontroller id,
  firmware version, active profile) and its stored encoder configuration, read
  at connection time, with a fingerprint of the configuration. Comparing the
  fingerprint across recordings detects a re-calibration that left no other
  trace.
- `versions.yaml` — the software that produced this recording: FLO, the binary
  that composed it, and any extensions that report a version, each with the git
  revision it was built from and whether that working tree was clean. FLO is
  frequently one component of a binary built in another repository, so this is
  what identifies the program that actually ran.
- `broadway.jsonl` — line-delimited JSON log of FLO events and commands.
- `ntrip.rtcm3` — the RTCM3 correction stream FLO received from its NTRIP caster
  and relayed to the flight controller, byte for byte in arrival order. These are
  the *base station's* observations, which a post-processed kinematic (PPK)
  solution needs alongside the rover observations in the flight controller's own
  `.ulg`. GNSS post-processing tools read it directly, e.g. `convbin -r rtcm3
  ntrip.rtcm3`. Present only when FLO was configured with an NTRIP source; if
  corrections reached the flight controller by another route, they are not here.
- `px4-params.yaml` — every parameter the flight controller held, read once when
  FLO connected to it and stored in each recording of that session. This is what
  the aircraft was tuned to, how its sensors were calibrated and what it was
  logging, none of which the rest of a `.floz` records. Values are typed as the
  flight controller reported them, so an integer parameter reads `17` and a float
  reads `0.95`. `complete: false` means the flight controller stopped part way
  through enumerating them, and `missing_indices` says which are absent.
  Parameters that differ from their firmware default — what `param show -c`
  prints on the flight controller — are not marked as such: PX4 knows its
  defaults but never transmits them, so that comparison has to be made offline
  against the firmware's parameter metadata.

Not every file is present in every recording; the exact set depends on the
hardware and configuration used.
"#,
        name = env!("CARGO_PKG_NAME"),
        version = env!("CARGO_PKG_VERSION"),
    )
}

impl WritingState {
    fn new(
        creation_time_local: chrono::DateTime<chrono::Local>,
        output_dirname: camino::Utf8PathBuf,
        session_provenance: &SessionProvenance,
        config: &FloControllerConfig,
        raw_config_source: Option<&str>,
        component_versions: &[flo_core::ComponentVersion],
    ) -> Result<Self> {
        let creation_time = creation_time_local.with_timezone(creation_time_local.offset());
        let git_revision = env!("GIT_HASH").to_string();

        // create output dir
        std::fs::create_dir_all(&output_dirname)?;

        // Until we obtain the readme file handle, we have a small race
        // condition where another process could also open this directory.

        let readme_fd = {
            let readme_path = output_dirname.join(README_MD_FNAME);

            let mut fd = std::fs::File::create_new(readme_path)?;

            // Start and end it with some newlines so the text is more
            // readable.
            fd.write_all(readme_contents().as_bytes())?;
            Some(fd)
        };

        {
            let flo_metadata_path = output_dirname.join("flo-metadata.yaml");

            let metadata = FloMetadata {
                git_revision,
                creation_time,
                timezone: iana_time_zone::get_timezone()?,
            };
            let metadata_buf = serde_yaml::to_string(&metadata)?;

            let mut fd = std::fs::File::create(flo_metadata_path)?;
            fd.write_all(metadata_buf.as_bytes())?;
        }

        {
            let flo_config_path = output_dirname.join("flo-config.yaml");

            let config_buf = serde_yaml::to_string(config)?;

            let mut fd = std::fs::File::create(flo_config_path)?;
            fd.write_all(config_buf.as_bytes())?;
        }

        if let Some(raw_config_source) = raw_config_source {
            // Preserve the operator-supplied configuration file verbatim,
            // including any sections (e.g. `flo-strand-cam:`) that are not
            // part of `FloControllerConfig` and are therefore absent from
            // `flo-config.yaml` above.
            let flo_config_source_path = output_dirname.join(FLO_CONFIG_SOURCE_FNAME);

            let mut fd = std::fs::File::create(flo_config_source_path)?;
            fd.write_all(raw_config_source.as_bytes())?;
        }

        {
            // What produced this recording. FLO is often one component of a
            // binary built elsewhere, with extensions built elsewhere again, so
            // this is the only place a later reader can learn which software
            // actually flew -- the binary itself will be long gone.
            let versions_path = output_dirname.join(flo_core::VERSIONS_FNAME);
            let buf = serde_yaml::to_string(component_versions)?;
            let mut fd = std::fs::File::create(versions_path)?;
            fd.write_all(buf.as_bytes())?;
        }

        let centroid_wtr = {
            let mut csv_path = output_dirname.clone();
            csv_path.push(flo_core::CENTROID_FNAME);
            let wtr = Box::new(bufwriter(csv_path)?);
            csv::Writer::from_writer(wtr as Box<dyn Write + Send>)
        };

        let tracking_state_wtr = {
            let mut csv_path = output_dirname.clone();
            csv_path.push(flo_core::TRACKING_STATE_FNAME);
            let wtr = Box::new(bufwriter(csv_path)?);
            csv::Writer::from_writer(wtr as Box<dyn Write + Send>)
        };

        let motor_position_wtr = {
            let mut csv_path = output_dirname.clone();
            csv_path.push(flo_core::MOTOR_POSITIONS_FNAME);
            let wtr = Box::new(bufwriter(csv_path)?);
            csv::Writer::from_writer(wtr as Box<dyn Write + Send>)
        };

        let mut result = WritingState {
            output_dirname,
            readme_fd,
            centroid_wtr,
            tracking_state_wtr,
            motor_position_wtr,
            encoder_offsets_wtr: None,
            encoder_data_wtr: None,
            mavlink_data_wtr: None,
            broadway_data_wtr: None,
            ntrip_rtcm_wtr: None,
            extension_wtrs: std::collections::BTreeMap::new(),
        };

        if let Some(encoder_offsets) = &session_provenance.encoder_offsets {
            result.save_encoder_offsets(encoder_offsets)?;
        }

        if let Some(imops) = &session_provenance.imops {
            result.save_imops_settings(imops)?;
        }

        if let Some(gimbal_provenance) = &session_provenance.gimbal {
            result.save_gimbal_provenance(gimbal_provenance)?;
        }

        if let Some(px4_params) = &session_provenance.px4_params {
            result.save_px4_params(px4_params)?;
        }

        Ok(result)
    }

    /// Write a single per-event data message to the appropriate file.
    ///
    /// Used both for live messages while recording and for replaying the
    /// pre-capture buffer. Control messages (`Quit`, `ToggleSavingFloz`,
    /// `SetPreCaptureSeconds`, `GimbalEncoderOffsets`, `GimbalProvenance`,
    /// `Px4Params`, `ImOpsSettings`) are handled by the caller and never reach
    /// here.
    fn save_data_msg(&mut self, msg: SaveToDiskMsg) -> Result<()> {
        use SaveToDiskMsg::*;
        match msg {
            CentroidData((stamp, centroid_data)) => {
                let centroid_data = with_received_timestamp(centroid_data, stamp);
                self.save_centroid(centroid_data)?;
            }
            StampedTrackingState(stamped_tracking_state) => {
                self.save_stamped_tracking_state(*stamped_tracking_state)?;
            }
            MotorPosition(motor_position) => {
                self.save_motor_position(*motor_position)?;
            }
            GimbalEncoderData(encoder_data) => {
                self.save_encoder_data(&encoder_data)?;
            }
            MavlinkData(v) => {
                self.save_mavlink_data(&v)?;
            }
            NtripRtcm(frame) => {
                self.save_ntrip_rtcm(&frame)?;
            }
            BroadwaySaveToDiskMsg(msg) => {
                self.save_broadway_msg(msg)?;
            }
            ExtensionRecord {
                file_name,
                stamp,
                record,
            } => {
                self.save_extension_record(file_name, stamp, record)?;
            }
            other => {
                tracing::warn!("unexpected control message in save_data_msg: {other:?}");
            }
        }
        Ok(())
    }

    fn save_centroid(&mut self, centroid_data: StampedMomentCentroid) -> Result<()> {
        self.centroid_wtr.serialize(centroid_data)?;
        Ok(())
    }

    /// Write the gimbal controller's identity and stored configuration.
    ///
    /// Written once per recording rather than appended: it is a property of the
    /// connection, not a time series.
    fn save_gimbal_provenance(&mut self, provenance: &GimbalProvenance) -> Result<()> {
        let path = self.output_dirname.join(flo_core::GIMBAL_PROVENANCE_FNAME);
        let buf = serde_yaml::to_string(provenance)?;
        let mut fd = std::fs::File::create(path)?;
        fd.write_all(buf.as_bytes())?;
        Ok(())
    }

    /// Write the flight controller's parameters.
    ///
    /// Written once per recording rather than appended, and overwritten if a
    /// snapshot lands after the recording started: it is a property of the
    /// connection, not a time series.
    fn save_px4_params(&mut self, params: &Px4Params) -> Result<()> {
        let path = self.output_dirname.join(flo_core::PX4_PARAMS_FNAME);
        let buf = serde_yaml::to_string(params)?;
        let mut fd = std::fs::File::create(path)?;
        fd.write_all(buf.as_bytes())?;
        Ok(())
    }

    /// Written once, when the recording is created. Later changes are commands
    /// and so reach `broadway.jsonl` instead; see [`flo_core::ImOpsSettings`].
    fn save_imops_settings(&mut self, settings: &flo_core::ImOpsSettings) -> Result<()> {
        let path = self.output_dirname.join(flo_core::IMOPS_FNAME);
        std::fs::write(path, serde_yaml::to_string(settings)?)?;
        Ok(())
    }

    fn save_encoder_offsets(&mut self, encoder_offsets: &GimbalEncoderOffsets) -> Result<()> {
        if self.encoder_offsets_wtr.is_none() {
            let mut csv_path = self.output_dirname.clone();
            csv_path.push(flo_core::ENCODER_OFFSETS_FNAME);
            let wtr = Box::new(bufwriter(csv_path)?);
            self.encoder_offsets_wtr = Some(csv::Writer::from_writer(wtr as Box<dyn Write + Send>));
        }
        let encoder_offsets_wtr = self.encoder_offsets_wtr.as_mut().unwrap();
        encoder_offsets_wtr.serialize(encoder_offsets)?;
        Ok(())
    }

    fn save_encoder_data(&mut self, encoder_data: &GimbalEncoderData) -> Result<()> {
        if self.encoder_data_wtr.is_none() {
            let mut csv_path = self.output_dirname.clone();
            csv_path.push(flo_core::ENCODER_DATA_FNAME);
            let wtr = Box::new(bufwriter(csv_path)?);
            self.encoder_data_wtr = Some(csv::Writer::from_writer(wtr as Box<dyn Write + Send>));
        }
        let encoder_data_wtr = self.encoder_data_wtr.as_mut().unwrap();
        encoder_data_wtr.serialize(encoder_data)?;
        Ok(())
    }

    fn save_mavlink_data(&mut self, mavlink_data: &StampedJson) -> Result<()> {
        if self.mavlink_data_wtr.is_none() {
            let mut jsonl_path = self.output_dirname.clone();
            jsonl_path.push("mavlink.jsonl");
            let wtr = Box::new(bufwriter(jsonl_path)?);
            self.mavlink_data_wtr = Some(JsonLinesWriter::from_writer(wtr));
        }
        let mavlink_data_wtr = self.mavlink_data_wtr.as_mut().unwrap();
        mavlink_data_wtr.serialize(mavlink_data)?;
        Ok(())
    }

    /// Append one RTCM3 frame to the correction stream, byte for byte.
    ///
    /// Unlike every other sink here this writes no structure of its own: the file
    /// is the RTCM3 stream, so a post-processing tool can be pointed straight at
    /// it. A frame dropped from the pre-capture buffer therefore truncates the
    /// start of the file, which costs nothing — RTCM3 readers resynchronize on
    /// the next frame preamble.
    fn save_ntrip_rtcm(&mut self, frame: &[u8]) -> Result<()> {
        if self.ntrip_rtcm_wtr.is_none() {
            let mut path = self.output_dirname.clone();
            path.push(flo_core::NTRIP_RTCM_FNAME);
            self.ntrip_rtcm_wtr = Some(Box::new(bufwriter(path)?));
        }
        let ntrip_rtcm_wtr = self.ntrip_rtcm_wtr.as_mut().unwrap();
        ntrip_rtcm_wtr.write_all(frame)?;
        Ok(())
    }

    fn save_broadway_msg(&mut self, msg: StampedBMsg) -> Result<()> {
        if self.broadway_data_wtr.is_none() {
            let mut jsonl_path = self.output_dirname.clone();
            jsonl_path.push("broadway.jsonl");
            let wtr = Box::new(bufwriter(jsonl_path)?);
            self.broadway_data_wtr = Some(JsonLinesWriter::from_writer(wtr));
        }
        let broadway_data_wtr = self.broadway_data_wtr.as_mut().unwrap();
        broadway_data_wtr.serialize(&msg)?;
        Ok(())
    }

    fn save_extension_record(
        &mut self,
        file_name: &'static str,
        stamp: chrono::DateTime<chrono::Local>,
        record: serde_json::Value,
    ) -> Result<()> {
        let wtr = match self.extension_wtrs.entry(file_name) {
            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::btree_map::Entry::Vacant(e) => {
                let mut jsonl_path = self.output_dirname.clone();
                jsonl_path.push(format!("{file_name}.jsonl"));
                let buf: Box<dyn Write + Send> = Box::new(bufwriter(jsonl_path)?);
                e.insert(JsonLinesWriter::from_writer(buf))
            }
        };
        // Wrap the record so each line carries the local timestamp alongside
        // the extension's payload. Equivalent to StampedJson but the
        // extension-side type is opaque to this crate.
        let stamped = serde_json::json!({ "stamp": stamp, "record": record });
        wtr.serialize(&stamped)?;
        Ok(())
    }

    fn save_stamped_tracking_state(
        &mut self,
        stamped_tracking_state: flo_core::StampedTrackingState,
    ) -> Result<()> {
        self.tracking_state_wtr
            .serialize(flo_core::SaveTrackingState::from(stamped_tracking_state))?;
        Ok(())
    }

    fn save_motor_position(&mut self, motor_position: flo_core::MotorPositionResult) -> Result<()> {
        self.motor_position_wtr.serialize(motor_position)?;
        Ok(())
    }

    fn flush_all(&mut self) -> Result<()> {
        self.centroid_wtr.flush()?;
        self.tracking_state_wtr.flush()?;
        self.motor_position_wtr.flush()?;
        self.encoder_offsets_wtr
            .as_mut()
            .map(|x| x.flush())
            .transpose()?;
        self.encoder_data_wtr
            .as_mut()
            .map(|x| x.flush())
            .transpose()?;
        self.mavlink_data_wtr
            .as_mut()
            .map(|x| x.flush())
            .transpose()?;
        self.broadway_data_wtr
            .as_mut()
            .map(|x| x.flush())
            .transpose()?;
        self.ntrip_rtcm_wtr
            .as_mut()
            .map(|x| x.flush())
            .transpose()?;
        for wtr in self.extension_wtrs.values_mut() {
            wtr.flush()?;
        }
        Ok(())
    }
}

fn bufwriter<P: AsRef<std::path::Path>>(path: P) -> std::io::Result<impl Write + Seek + Send> {
    Ok(std::io::BufWriter::new(std::fs::File::create(path)?))
}

fn dummy_csv() -> csv::Writer<Box<dyn Write + Send>> {
    let fd = Box::new(Vec::with_capacity(0));
    csv::Writer::from_writer(fd)
}

impl Drop for WritingState {
    #[tracing::instrument(skip_all)]
    fn drop(&mut self) {
        // Drop all files, which flushes and closes them. Unfortunately errors
        // will get swallowed, but lots of boilerplate would be required to
        // bubble them up. And still we cannot guarantee that   drop is called.
        {
            self.centroid_wtr = dummy_csv();
            self.tracking_state_wtr = dummy_csv();
            self.motor_position_wtr = dummy_csv();
            self.encoder_offsets_wtr = None;
            self.encoder_data_wtr = None;
            self.mavlink_data_wtr = None;
            self.broadway_data_wtr = None;
            self.ntrip_rtcm_wtr = None;
            self.extension_wtrs.clear();
        }

        // Move out original output name so that a subsequent call to `drop()`
        // doesn't accidentally overwrite our real data.
        let output_dirname = std::mem::take(&mut self.output_dirname);
        // Compress the saved directory into a .floz file.
        {
            // TODO: read all the (forward) kalman estimates and smooth them to
            // an additional file. If we do it here, it is done after the
            // realtime tracking and thus does not interfere with recording
            // data. On the other hand, if we smooth at the end of each
            // trajectory, those smoothing costs are amortized throughout the
            // experiment.

            let replace_extension = match output_dirname.extension() {
                Some(ext) => ext == "flo",
                None => false,
            };

            // compute the name of the zip file.
            let output_zipfile: camino::Utf8PathBuf = if replace_extension {
                output_dirname.with_extension("floz")
            } else {
                let mut tmp = output_dirname.clone().into_os_string();
                tmp.push(".floz");
                camino::Utf8PathBuf::from_os_string(tmp).unwrap()
            };

            tracing::info!("creating zip file {output_zipfile}");
            // zip the output_dirname directory
            {
                let file = bufwriter(output_zipfile).unwrap();

                let walkdir = walkdir::WalkDir::new(&output_dirname);

                // Store README.md first and without compression so that its
                // contents remain visible near the beginning of the archive.
                // Deflate the remaining files to keep normal recordings small.
                let mut readme_entry: Option<walkdir::DirEntry> = None;

                let mut files = Vec::new();
                for entry in walkdir.into_iter().filter_map(|e| e.ok()) {
                    if entry.file_name() == README_MD_FNAME {
                        readme_entry = Some(entry);
                    } else {
                        files.push(entry);
                    }
                }
                let mut zip_wtr = floz_writer::FlozWriter::new(file, Some(6)).unwrap();

                if let Some(entry) = readme_entry {
                    crate::zip_dir::zip_dir(
                        &mut std::iter::once(entry),
                        &output_dirname,
                        &mut zip_wtr,
                    )
                    .expect("zip README.md");
                }

                crate::zip_dir::zip_dir(&mut files.into_iter(), &output_dirname, &mut zip_wtr)
                    .expect("zip remaining recording files");
                zip_wtr.finish().unwrap();
            }

            // Release the file so we no longer have exclusive access to the
            // directory. (Until we remove the directory, we have a small race
            // condition where another process could open the directory without
            // obtaining the readme file handle.)
            self.readme_fd = None;

            // Once the original directory is written successfully to a zip
            // file, we remove it.
            tracing::info!("done creating zip file, removing {output_dirname}");
            std::fs::remove_dir_all(&output_dirname).unwrap();
        }
    }
}
