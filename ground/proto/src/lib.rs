//! Rust types for the telescope protocol (package `starfinder`), generated from `proto/`.

#[allow(clippy::all)]
mod generated {
    include!(concat!(env!("OUT_DIR"), "/starfinder.rs"));
}

pub use generated::*;
pub use prost::Message;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_round_trips_length_delimited() {
        let request = Request {
            command: Some(request::Command::Hello(Hello {
                protocol_version: ProtocolVersion::Current as u32,
            })),
        };
        let bytes = request.encode_length_delimited_to_vec();
        assert_eq!(
            Request::decode_length_delimited(bytes.as_slice()).unwrap(),
            request
        );
        assert_eq!(ProtocolVersion::Current as u32, 1);
    }

    #[test]
    fn telemetry_has_mode_and_axes() {
        let t = Telemetry {
            mode: Mode::Hold as i32,
            az: Some(AxisState {
                angle_deg: 1.5,
                ..Default::default()
            }),
            ..Default::default()
        };
        assert_eq!(
            Telemetry::decode(t.encode_to_vec().as_slice())
                .unwrap()
                .mode(),
            Mode::Hold
        );
    }
}
