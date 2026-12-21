//! Length-delimited protobuf framing for the TCP command channel: a varint length, then
//! the message bytes.

use starfinder_proto::{Message, Request, Response};
use tokio::io::{AsyncRead, AsyncReadExt};

/// Largest message body accepted from the telescope; far above any real response.
pub const MAX_FRAME_BYTES: usize = 64 * 1024;

/// A protobuf varint is at most 10 bytes long.
const MAX_VARINT_BYTES: usize = 10;

#[derive(Debug, thiserror::Error)]
pub enum FrameError {
    #[error("i/o error: {0}")]
    Io(#[from] std::io::Error),
    #[error("connection closed")]
    Eof,
    #[error("frame of {0} bytes exceeds the limit")]
    TooLarge(usize),
    #[error("malformed frame: {0}")]
    Decode(#[from] prost::DecodeError),
}

/// Encodes a request as one frame: varint length, then the message.
pub fn encode_request(request: &Request) -> Vec<u8> {
    request.encode_length_delimited_to_vec()
}

/// Reads one response frame. A clean end of stream before the frame starts is
/// `FrameError::Eof`; an end of stream inside a frame is an `Io` `UnexpectedEof`.
pub async fn read_response<R: AsyncRead + Unpin>(reader: &mut R) -> Result<Response, FrameError> {
    let length = read_length(reader).await?;
    if length > MAX_FRAME_BYTES {
        return Err(FrameError::TooLarge(length));
    }
    let mut body = vec![0; length];
    reader.read_exact(&mut body).await?;
    Ok(Response::decode(body.as_slice())?)
}

async fn read_length<R: AsyncRead + Unpin>(reader: &mut R) -> Result<usize, FrameError> {
    let mut bytes = [0u8; MAX_VARINT_BYTES];
    let mut count = 0;
    while count < MAX_VARINT_BYTES {
        if reader.read(&mut bytes[count..=count]).await? == 0 {
            return Err(if count == 0 {
                FrameError::Eof
            } else {
                std::io::Error::from(std::io::ErrorKind::UnexpectedEof).into()
            });
        }
        count += 1;
        if bytes[count - 1] & 0x80 == 0 {
            break;
        }
    }
    // Ten bytes that all continue (or overflow 64 bits) make decode_varint fail.
    let value = prost::encoding::decode_varint(&mut &bytes[..count])?;
    Ok(usize::try_from(value).unwrap_or(usize::MAX))
}

#[cfg(test)]
mod tests {
    use super::*;
    use starfinder_proto::{Accepted, response};

    fn accepted(time: u64) -> Response {
        Response {
            telescope_time_us: time,
            result: Some(response::Result::Accepted(Accepted {})),
        }
    }

    #[tokio::test]
    async fn round_trip() {
        let bytes = accepted(42).encode_length_delimited_to_vec();
        let mut reader = bytes.as_slice();
        assert_eq!(read_response(&mut reader).await.unwrap(), accepted(42));
    }

    #[tokio::test]
    async fn two_frames_in_one_buffer_read_in_order() {
        let mut bytes = accepted(42).encode_length_delimited_to_vec();
        bytes.extend(accepted(43).encode_length_delimited_to_vec());
        let mut reader = bytes.as_slice();
        assert_eq!(
            read_response(&mut reader).await.unwrap().telescope_time_us,
            42
        );
        assert_eq!(
            read_response(&mut reader).await.unwrap().telescope_time_us,
            43
        );
    }

    #[tokio::test]
    async fn clean_eof_before_a_frame_is_eof() {
        let mut reader: &[u8] = &[];
        assert!(matches!(
            read_response(&mut reader).await,
            Err(FrameError::Eof)
        ));
    }

    #[tokio::test]
    async fn eof_inside_a_frame_is_io() {
        let mut reader: &[u8] = &[10, 1, 2, 3];
        match read_response(&mut reader).await {
            Err(FrameError::Io(e)) => assert_eq!(e.kind(), std::io::ErrorKind::UnexpectedEof),
            other => panic!("expected Io(UnexpectedEof), got {other:?}"),
        }
    }

    #[tokio::test]
    async fn oversized_length_is_rejected_before_reading() {
        let mut bytes = Vec::new();
        prost::encoding::encode_varint((MAX_FRAME_BYTES + 1) as u64, &mut bytes);
        let mut reader = bytes.as_slice();
        assert!(matches!(
            read_response(&mut reader).await,
            Err(FrameError::TooLarge(65537))
        ));
    }

    #[tokio::test]
    async fn overlong_length_varint_is_decode_error() {
        let mut reader: &[u8] = &[0xff; 11];
        assert!(matches!(
            read_response(&mut reader).await,
            Err(FrameError::Decode(_))
        ));
    }

    #[test]
    fn encode_request_is_length_delimited() {
        let request = starfinder_proto::Request {
            command: Some(starfinder_proto::request::Command::Ping(
                starfinder_proto::Ping {},
            )),
        };
        let bytes = encode_request(&request);
        assert_eq!(
            starfinder_proto::Request::decode_length_delimited(bytes.as_slice()).unwrap(),
            request
        );
    }
}
