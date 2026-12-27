//! The look of the window: colours, fonts and the bordered cards the pages are built from.
//!
//! Dark only. One accent (amber) marks what is selected or commanded; red is kept for danger;
//! every area is boxed by a line bright enough to be seen at a glance.

use eframe::egui::{self, Color32, CornerRadius, FontData, FontFamily, FontId, Stroke, TextStyle};
use egui::epaint::text::{FontTweak, VariationCoords};
use std::sync::Arc;

/// The window behind the cards.
pub(super) const BACKGROUND: Color32 = Color32::from_rgb(5, 8, 13);
/// Cards and the header.
pub(super) const PANEL: Color32 = Color32::from_rgb(12, 20, 31);
/// Plots, text fields and anything else sunk into a card.
const WELL: Color32 = Color32::from_rgb(3, 5, 9);
/// Buttons.
const RAISED: Color32 = Color32::from_rgb(27, 44, 64);
/// Every other row of a table.
const STRIPE: Color32 = Color32::from_rgb(19, 31, 46);
/// The lines that divide the screen.
pub(super) const LINE: Color32 = Color32::from_rgb(84, 109, 137);

/// Values and headings.
pub(super) const TEXT: Color32 = Color32::from_rgb(243, 238, 226);
/// Names of values, hints, and values that are no longer live.
pub(super) const MUTED: Color32 = Color32::from_rgb(147, 166, 187);
/// What is selected, held or commanded.
pub(super) const ACCENT: Color32 = Color32::from_rgb(245, 178, 66);
/// A second series or kind beside the accent.
pub(super) const BLUE: Color32 = Color32::from_rgb(98, 176, 255);
/// Working as it should.
pub(super) const GOOD: Color32 = Color32::from_rgb(94, 220, 154);
/// Needs a look.
pub(super) const WARN: Color32 = Color32::from_rgb(255, 146, 72);
/// Faults, errors and rejections.
pub(super) const ERROR: Color32 = Color32::from_rgb(255, 104, 94);
/// The Stop button and nothing else.
pub(super) const STOP: Color32 = Color32::from_rgb(208, 28, 28);

const RADIUS: CornerRadius = CornerRadius::same(6);
/// Between cards.
pub(super) const GAP: f32 = 10.0;
/// What a card adds to the height of its content: margins, title, rule and spacing.
pub(super) const CARD_HEIGHT: f32 = 54.0;

/// Installs the fonts and the style; the desktop's light or dark setting is not followed.
pub(super) fn install(ctx: &egui::Context) {
    ctx.set_fonts(fonts());
    ctx.set_theme(egui::Theme::Dark);
    ctx.all_styles_mut(|style| {
        style.visuals = visuals();
        style.text_styles = [
            (TextStyle::Small, 11.0, FontFamily::Proportional),
            (TextStyle::Body, 14.0, FontFamily::Proportional),
            (TextStyle::Button, 14.0, FontFamily::Proportional),
            (TextStyle::Monospace, 13.0, FontFamily::Monospace),
            (TextStyle::Heading, 14.0, display()),
        ]
        .map(|(name, size, family)| (name, FontId::new(size, family)))
        .into();
        style.spacing.item_spacing = egui::vec2(8.0, 5.0);
        style.spacing.button_padding = egui::vec2(9.0, 2.0);
        style.spacing.interact_size.y = 23.0;
        style.drag_value_text_style = TextStyle::Monospace;
    });
}

fn display() -> FontFamily {
    FontFamily::Name("display".into())
}

fn fonts() -> egui::FontDefinitions {
    let mut fonts = egui::FontDefinitions::default();
    let mut add = |name: &str, bytes: &'static [u8], weight: f32| {
        let data = FontData::from_static(bytes).tweak(FontTweak {
            coords: VariationCoords::new([(b"wght", weight)]),
            ..FontTweak::default()
        });
        fonts.font_data.insert(name.into(), Arc::new(data));
    };
    add(
        "orbitron",
        include_bytes!("../../assets/fonts/Orbitron.ttf"),
        600.0,
    );
    add(
        "space-grotesk",
        include_bytes!("../../assets/fonts/SpaceGrotesk.ttf"),
        450.0,
    );
    add(
        "jetbrains-mono",
        include_bytes!("../../assets/fonts/JetBrainsMono.ttf"),
        500.0,
    );
    // egui's own fonts stay behind these, for the characters these lack.
    let proportional = fonts.families.entry(FontFamily::Proportional).or_default();
    proportional.insert(0, "space-grotesk".into());
    proportional.push("jetbrains-mono".into());
    let mut headings = proportional.clone();
    headings.insert(0, "orbitron".into());
    fonts.families.insert(display(), headings);
    let monospace = fonts.families.entry(FontFamily::Monospace).or_default();
    monospace.insert(0, "jetbrains-mono".into());
    fonts
}

fn visuals() -> egui::Visuals {
    let mut v = egui::Visuals::dark();
    v.panel_fill = BACKGROUND;
    v.window_fill = PANEL;
    v.window_stroke = Stroke::new(1.0, LINE);
    v.extreme_bg_color = WELL;
    v.faint_bg_color = STRIPE;
    v.weak_text_color = Some(MUTED);
    v.hyperlink_color = BLUE;
    v.warn_fg_color = WARN;
    v.error_fg_color = ERROR;
    // Amber behind dark text.
    v.selection.bg_fill = ACCENT;
    v.selection.stroke = Stroke::new(1.0, BACKGROUND);
    v.text_cursor.stroke = Stroke::new(2.0, ACCENT);
    v.collapsing_header_frame = true;
    v.window_corner_radius = RADIUS;
    v.menu_corner_radius = RADIUS;

    let w = &mut v.widgets;
    w.noninteractive.bg_stroke = Stroke::new(1.0, LINE);
    w.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
    for (state, fill, line, text) in [
        (&mut w.inactive, RAISED, LINE, TEXT),
        (&mut w.hovered, RAISED, ACCENT, Color32::WHITE),
        (&mut w.active, STRIPE, ACCENT, Color32::WHITE),
        (&mut w.open, RAISED, ACCENT, TEXT),
    ] {
        state.bg_fill = fill;
        state.weak_bg_fill = fill;
        state.bg_stroke = Stroke::new(1.0, line);
        state.fg_stroke = Stroke::new(1.5, text);
        state.corner_radius = CornerRadius::same(5);
        state.expansion = 0.0;
    }
    v
}

/// A bordered box as wide as the space given, titled, with a rule under the title.
pub(super) fn card<R>(
    ui: &mut egui::Ui,
    title: &str,
    content: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    card_with(ui, title, |_| {}, content)
}

/// A [`card`] with something at the right end of its title line.
pub(super) fn card_with<R>(
    ui: &mut egui::Ui,
    title: &str,
    right: impl FnOnce(&mut egui::Ui),
    content: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    let inner = frame()
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.heading(title);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), right);
            });
            rule(ui);
            content(ui)
        })
        .inner;
    ui.add_space(GAP - ui.spacing().item_spacing.y);
    inner
}

/// The box of a card, without a title.
pub(super) fn frame() -> egui::Frame {
    egui::Frame::new()
        .fill(PANEL)
        .stroke(Stroke::new(1.0, LINE))
        .corner_radius(RADIUS)
        .inner_margin(egui::Margin::symmetric(12, 8))
}

/// A line across a card, from border to border.
fn rule(ui: &mut egui::Ui) {
    let width = ui.available_width();
    let (rect, _) = ui.allocate_exact_size(egui::vec2(width, 7.0), egui::Sense::hover());
    let x = rect.x_range().expand(12.0);
    ui.painter()
        .hline(x, rect.top() + 1.5, Stroke::new(1.0, LINE));
}

/// A state in a box of its own colour.
pub(super) fn pill(ui: &mut egui::Ui, text: impl Into<String>, color: Color32) -> egui::Response {
    egui::Frame::new()
        .fill(color.gamma_multiply(0.14))
        .stroke(Stroke::new(1.0, color))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(egui::Margin::symmetric(9, 2))
        .show(ui, |ui| ui.colored_label(color, text.into()))
        .inner
}

/// A hint for the right end of a card's title line.
pub(super) fn hint(text: &str) -> impl FnOnce(&mut egui::Ui) {
    move |ui| {
        ui.label(name(text));
    }
}

/// The name of a value, quieter than the value.
pub(super) fn name(text: impl Into<String>) -> egui::RichText {
    egui::RichText::new(text).color(MUTED)
}

/// A page's tab: amber text over an amber bar when it is the one shown.
pub(super) fn tab(ui: &mut egui::Ui, selected: bool, title: &str) -> egui::Response {
    let response = ui
        .scope(|ui| {
            let visuals = ui.visuals_mut();
            visuals.selection.bg_fill = Color32::TRANSPARENT;
            visuals.selection.stroke.color = ACCENT;
            visuals.widgets.hovered.weak_bg_fill = STRIPE;
            visuals.widgets.hovered.bg_stroke = Stroke::NONE;
            visuals.widgets.active.bg_stroke = Stroke::NONE;
            ui.spacing_mut().button_padding = egui::vec2(12.0, 6.0);
            ui.selectable_label(selected, title)
        })
        .inner;
    if selected {
        let rect = response.rect;
        ui.painter()
            .hline(rect.x_range(), rect.bottom(), Stroke::new(3.0, ACCENT));
    }
    response
}

/// The name of the app beside its mark: a ringed star.
pub(super) fn brand(ui: &mut egui::Ui) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(28.0, 28.0), egui::Sense::hover());
    let (painter, centre) = (ui.painter(), rect.center());
    painter.circle_stroke(centre, 11.0, Stroke::new(1.5, LINE));
    painter.circle_filled(centre + egui::vec2(7.8, -7.8), 3.0, ACCENT);
    for (long, short) in [
        (egui::vec2(0.0, 7.0), egui::vec2(1.7, 0.0)),
        (egui::vec2(7.0, 0.0), egui::vec2(0.0, 1.7)),
    ] {
        painter.add(egui::Shape::convex_polygon(
            vec![centre - long, centre + short, centre + long, centre - short],
            TEXT,
            Stroke::NONE,
        ));
    }
    ui.label(egui::RichText::new("STAR FINDER").heading().size(17.0));
}

/// A few faint stars, always the same ones.
pub(super) fn stars(painter: &egui::Painter, rect: egui::Rect) {
    let mut seed = 7_u32;
    let mut next = || {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (seed >> 16) as f32 / 65_535.0
    };
    for _ in 0..90 {
        let at = rect.lerp_inside(egui::vec2(next(), next()));
        let (size, light) = (next(), next());
        painter.circle_filled(at, 0.5 + 0.6 * size, TEXT.gamma_multiply(0.1 + 0.3 * light));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The contrast ratio of WCAG 2: 1 for equal colours, 21 for black on white.
    fn contrast(a: Color32, b: Color32) -> f32 {
        let light = |c: Color32| {
            let c = egui::Rgba::from(c);
            0.2126 * c.r() + 0.7152 * c.g() + 0.0722 * c.b() + 0.05
        };
        let (a, b) = (light(a), light(b));
        a.max(b) / a.min(b)
    }

    #[test]
    fn text_is_readable_and_lines_are_distinct() {
        for text in [TEXT, MUTED, ACCENT, BLUE, GOOD, WARN, ERROR] {
            for ground in [BACKGROUND, PANEL, STRIPE, WELL] {
                assert!(contrast(text, ground) >= 4.5, "{text:?} on {ground:?}");
            }
        }
        assert!(contrast(Color32::WHITE, STOP) >= 4.5);
        assert!(contrast(BACKGROUND, ACCENT) >= 4.5);
        for ground in [BACKGROUND, PANEL] {
            assert!(contrast(LINE, ground) >= 3.0, "the lines on {ground:?}");
        }
    }
}
