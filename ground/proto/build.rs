//! Compiles the telescope protocol in `../../proto` to Rust with protox (no system protoc).

fn main() -> Result<(), Box<dyn std::error::Error>> {
    println!("cargo:rerun-if-changed=../../proto");
    let fds = protox::compile(
        [
            "command.proto",
            "telemetry.proto",
            "config.proto",
            "camera.proto",
            "log.proto",
        ],
        ["../../proto"],
    )?;
    prost_build::Config::new().compile_fds(fds)?;
    Ok(())
}
