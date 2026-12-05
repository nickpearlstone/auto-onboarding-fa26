//! The message loop for perception is done. The map still comes from `Perception::update`.
//! Ignore me! This is already wired up to Zenoh for you... but there's going to be a chance to actually wire up Zenoh yourself later on!
use crate::runtime::node::Context;
use crate::shared::protocol::pb::PathUpdate;
use crate::shared::protocol::pb::StateUpdate;
use crate::{
    controls::Controller,
    shared::protocol::{self, pb},
    shared::transport,
    Result,
};
use prost::Message;
use std::time::{Duration, Instant};
use zenoh::{handlers::RingChannel, Wait};

/// Still waiting for the state and path subscriptions, and the command publisher.
/// Copy the shape of `perception::node::run`.
pub fn run(mut ctx: Context) -> Result<()> {
    let states = ctx
        .transport
        .session
        .declare_subscriber(ctx.transport.key("state"))
        .with(RingChannel::new(1))
        .wait()?;

    let paths = ctx
        .transport
        .session
        .declare_subscriber(ctx.transport.key("path"))
        .with(RingChannel::new(1))
        .wait()?;
    let commands = ctx
        .transport
        .session
        .declare_publisher(ctx.transport.key("command"))
        .encoding(zenoh::bytes::Encoding::APPLICATION_PROTOBUF)
        .congestion_control(zenoh::qos::CongestionControl::Drop)
        .wait()?;

    ctx.status(true, "subscribed; waiting for path and state updates", 0)?;

    let mut controller = Controller::new(protocol::convert(
        ctx.info
            .vehicle
            .as_ref()
            .ok_or_else(|| crate::error("Missing vehicle"))?,
    )?);

    let mut latest_path: Option<PathUpdate> = None;
    let mut latest_state: Option<StateUpdate> = None;
    let mut last_timestamp: Option<u64> = None;
    let mut sequence = 1;

    let mut last_sent = Instant::now();
    // before the loop
    while ctx.poll()? {
        while let Some(path_update) = transport::receive::<PathUpdate>(&paths, Duration::ZERO)? {
            latest_path = Some(path_update);
        }

        while let Some(state_update) = transport::receive::<StateUpdate>(&states, Duration::ZERO)? {
            latest_state = Some(state_update);
        }
        if last_sent.elapsed() >= Duration::from_millis(20) {
            if let Some(state_update) = latest_state.take() {
                let Ok((h, _)) = protocol::state(&state_update, &ctx.transport.run) else {
                    continue;
                };
                let dt_s = match last_timestamp {
                    Some(prev) => (h.time_ns as f64 - prev as f64) / 1_000_000_000.0,
                    None => 0.0,
                };
                last_timestamp = Some(h.time_ns);
                let Ok(cu) = controlled_update(
                    &ctx,
                    &state_update,
                    latest_path.as_ref(),
                    &mut controller,
                    sequence,
                    dt_s,
                ) else {
                    continue;
                };
                commands.put(cu.encode_to_vec()).wait()?;
                let ready = cu.source.is_some();
                ctx.status(
                    ready,
                    if ready {
                        "controls ready"
                    } else {
                        "controls unavailable"
                    },
                    h.time_ns,
                )?;
                sequence += 1;
                last_sent = Instant::now();
            }
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    Ok(())
}

/// Build a command from the latest state and path.
/// Missing, unready, or expired paths, and a bad `dt_s`, become a stop.
/// Publishing again does not refresh an old path's deadline. The simulator clamps the command later.
pub fn controlled_update(
    ctx: &Context,
    state: &pb::StateUpdate,
    path: Option<&pb::PathUpdate>,
    controller: &mut crate::controls::Controller,
    sequence: u64,
    dt_s: f64,
) -> Result<pb::CommandUpdate> {
    let (h, state) = protocol::state(state, &ctx.transport.run)?;
    let mut out = pb::CommandUpdate {
        header: Some(protocol::header(
            &ctx.transport.run,
            sequence,
            h.time_ns,
            "base_link",
        )),
        state_sequence: h.sequence,
        control_lease_id: ctx.info.control_lease_id.clone(),
        command: Some(protocol::convert(
            &crate::shared::types::DriveCommand::STOP,
        )?),
        ..Default::default()
    };
    let Some(path) = path else {
        return Ok(out);
    };
    if path.availability != pb::Availability::Ready as i32 {
        return Ok(out);
    }
    let path_h = protocol::check_header(&path.header, &ctx.transport.run, "map")?;
    let source = protocol::check_header(&path.source, &ctx.transport.run, "map")?;
    if !dt_s.is_finite()
        || dt_s <= 0.
        || h.time_ns
            .checked_sub(source.time_ns)
            .is_none_or(|age| age >= protocol::FRESH_NS)
    {
        return Ok(out);
    }
    let points: Vec<crate::shared::types::Point2> = protocol::convert(
        &path
            .path
            .as_ref()
            .ok_or_else(|| crate::error("Missing ready path"))?
            .points,
    )?;
    if points.is_empty() || points.len() > 100_000 || points.iter().any(|p| !p.is_finite()) {
        return Err(crate::error("Invalid path points"));
    }
    let command = controller.command(&state, &points, dt_s);
    // The number we publish is the one the controller asked for. Clamping happens later.
    controller.vehicle.require_finite(command)?;
    out.command = Some(protocol::convert(&command)?);
    out.source = Some(source.clone());
    out.path_sequence = path_h.sequence;
    out.valid_until_ns = source.time_ns + protocol::FRESH_NS;
    Ok(out)
}
