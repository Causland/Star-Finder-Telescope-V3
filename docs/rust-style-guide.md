# Rust style guide

Conventions for the ground station (`ground/`), beyond what rustfmt and clippy enforce. CI runs
`cargo fmt --check`, `cargo clippy --all-targets -- -D warnings` and `cargo test`.

## Layers

- `ground-core` holds everything that talks to the telescope and has no UI dependency.
- In `ground-ui`, the controller task owns the `Session`. Pages render a `Snapshot` and send
  `Intent`s; they never touch the session.
- The rules that refuse a move are in `controller/interlock.rs`. The controller asks them before
  acting and the pages before greying a button, so both give the same reason.
- Group state that changes together into a type of its own, with the methods that keep it
  consistent, instead of adding loose fields to the controller.

## Errors

- Fallible operations of `ground-core` return an enum that derives `thiserror::Error`. Its
  `Display` text is what the user reads, in the log and on the page: write it once, there. A
  plain `String` is enough only for a message that is shown and never acted on, such as why the
  text of a config field does not parse.
- When the telescope refuses a request, keep both its reason and its detail text in the error.
- `unwrap` and `expect` are for programmer errors only, never for what comes from the network, a
  file or the user.
- Lock a mutex with `lock().unwrap()`: a poisoned lock means another task already panicked. The
  one exception is `PendingStop::lock`, which takes the value from a poisoned lock, because Stop
  must still work then.

## Dependencies and lints

- Versions are in the workspace `Cargo.toml`. List the tokio features the code uses, not `full`.
- Lints are set once, in `[workspace.lints]`. Prefer fixing a finding to allowing it, and
  keep an `allow` as narrow as possible.

## User interface

- Times the app writes go through `times.rs`, always in UTC. The exception is the names of photo
  files, which use the laptop's local time.
- Shared colours and buttons are in `app/widgets.rs`. A button that cannot be used now is greyed
  and its hover says why.
- Share large data with the snapshot through an `Arc`; don't copy it on every publish.

## Tests

- Unit tests sit beside the code. What depends on the telescope is tested against
  `telescope-sim`, in the `*_sim.rs` tests, not against a mock.
- Wait for a condition with a time limit, not for a fixed time.
- Test helpers other crates need are in `ground_core::test_support`, behind the `test-support`
  feature.
