//! The ground station window.

use ground_ui::app::GroundApp;
use ground_ui::controller::{ControllerConfig, ControllerHandle};

fn main() -> eframe::Result {
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .expect("tokio runtime");
    let handle = ControllerHandle::spawn(runtime.handle(), ControllerConfig::default());
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_inner_size([1400.0, 900.0])
            .with_min_inner_size([900.0, 600.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Star Finder",
        options,
        Box::new(move |cc| Ok(Box::new(GroundApp::new(cc, handle)))),
    )
}
