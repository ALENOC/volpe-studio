//! Volpe Studio look: fonts, palette and the few custom widgets the shell uses.

use std::sync::Arc;

use eframe::egui::{self, Color32, CornerRadius, FontFamily, FontId, Rect, Response, Sense, Stroke, StrokeKind, Ui, Vec2, vec2};

use crate::icons::{self, Icon};

/// Interface colors for one theme.
#[derive(Clone, Copy)]
pub struct Theme {
    /// Bars and side panels.
    pub panel: Color32,
    /// Fields, wells and pressed controls.
    pub well: Color32,
    /// Hovered or selected neutral controls.
    pub raised: Color32,
    /// 3D viewport background.
    pub canvas: Color32,
    /// Separators.
    pub line: Color32,
    pub text: Color32,
    pub weak: Color32,
    pub accent: Color32,
    /// Text drawn over `accent`.
    pub on_accent: Color32,
    pub ok: Color32,
    pub warn: Color32,
    pub bad: Color32,
}

const DARK: Theme = Theme {
    panel: Color32::from_rgb(38, 35, 34),
    well: Color32::from_rgb(27, 25, 24),
    raised: Color32::from_rgb(62, 56, 53),
    canvas: Color32::from_rgb(70, 65, 62),
    line: Color32::from_rgb(56, 51, 49),
    text: Color32::from_rgb(236, 229, 222),
    weak: Color32::from_rgb(166, 154, 144),
    accent: Color32::from_rgb(240, 151, 77),
    on_accent: Color32::from_rgb(38, 24, 12),
    ok: Color32::from_rgb(110, 196, 128),
    warn: Color32::from_rgb(236, 178, 66),
    bad: Color32::from_rgb(230, 98, 84),
};

const LIGHT: Theme = Theme {
    panel: Color32::from_rgb(247, 243, 239),
    well: Color32::from_rgb(232, 226, 220),
    raised: Color32::from_rgb(218, 209, 201),
    canvas: Color32::from_rgb(205, 199, 194),
    line: Color32::from_rgb(217, 210, 204),
    text: Color32::from_rgb(48, 41, 36),
    weak: Color32::from_rgb(116, 104, 95),
    accent: Color32::from_rgb(214, 112, 36),
    on_accent: Color32::WHITE,
    ok: Color32::from_rgb(38, 135, 66),
    warn: Color32::from_rgb(166, 108, 8),
    bad: Color32::from_rgb(190, 52, 40),
};

impl Theme {
    pub fn new(dark: bool) -> Theme {
        if dark { DARK } else { LIGHT }
    }

    pub fn of(ui: &Ui) -> Theme {
        Theme::new(ui.visuals().dark_mode)
    }
}

pub fn strong(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("strong".into()))
}

/// Default display colors of imported objects, in rotation.
pub fn layer_color(index: u64) -> [u8; 3] {
    const COLORS: [[u8; 3]; 8] = [
        [214, 146, 98], [122, 170, 128], [196, 118, 124], [150, 146, 196],
        [208, 184, 104], [112, 168, 172], [186, 134, 172], [164, 160, 150],
    ];
    COLORS[(index % COLORS.len() as u64) as usize]
}

/// Installs the interface fonts. Chinese glyphs come from a system font and are
/// loaded only when that language needs them.
pub fn install_fonts(ctx: &egui::Context, language: &str) {
    let chinese = language == "zh";
    let id = egui::Id::unique("volpe-chinese-font");
    if ctx.data_mut(|d| d.get_temp::<bool>(id)) == Some(chinese) {
        return;
    }
    ctx.data_mut(|d| d.insert_temp(id, chinese));

    let mut fonts = egui::FontDefinitions::default();
    let faces: [(&str, &'static [u8]); 2] = [
        ("source-sans", include_bytes!("../assets/fonts/SourceSans3-Regular.ttf")),
        ("source-sans-strong", include_bytes!("../assets/fonts/SourceSans3-Semibold.ttf")),
    ];
    for (name, bytes) in faces {
        fonts.font_data.insert(name.into(), Arc::new(egui::FontData::from_static(bytes)));
    }
    if let Some((path, face)) = chinese.then(crate::lang::chinese_font).flatten() {
        if let Ok(bytes) = std::fs::read(path) {
            let mut data = egui::FontData::from_owned(bytes);
            data.index = face;
            fonts.font_data.insert("chinese".into(), Arc::new(data));
            for family in [FontFamily::Proportional, FontFamily::Monospace] {
                fonts.families.get_mut(&family).unwrap().push("chinese".into());
            }
        }
    }
    let fallback = fonts.families[&FontFamily::Proportional].clone();
    fonts.families.get_mut(&FontFamily::Proportional).unwrap().insert(0, "source-sans".into());
    let mut bold = vec!["source-sans-strong".to_owned()];
    bold.extend(fallback);
    fonts.families.insert(FontFamily::Name("strong".into()), bold);
    ctx.set_fonts(fonts);
}

/// Applies the palette and spacing to every egui widget.
pub fn apply(ctx: &egui::Context, dark: bool) {
    let t = Theme::new(dark);
    ctx.set_theme(if dark { egui::Theme::Dark } else { egui::Theme::Light });
    let mut v = if dark { egui::Visuals::dark() } else { egui::Visuals::light() };
    v.panel_fill = t.panel;
    v.window_fill = t.panel;
    v.window_stroke = Stroke::new(1.0, t.line);
    v.window_corner_radius = CornerRadius::same(10);
    v.menu_corner_radius = CornerRadius::same(8);
    v.extreme_bg_color = t.well;
    v.faint_bg_color = t.well;
    v.override_text_color = Some(t.text);
    v.weak_text_color = Some(t.weak);
    v.selection.bg_fill = t.accent.gamma_multiply(0.38);
    v.selection.stroke = Stroke::new(1.0, t.text);
    v.hyperlink_color = t.accent;
    let radius = CornerRadius::same(6);
    for (w, fill) in [
        (&mut v.widgets.noninteractive, t.panel), (&mut v.widgets.inactive, t.well),
        (&mut v.widgets.hovered, t.raised), (&mut v.widgets.active, t.raised), (&mut v.widgets.open, t.raised),
    ] {
        w.bg_fill = fill;
        w.weak_bg_fill = fill;
        w.corner_radius = radius;
        w.bg_stroke = Stroke::NONE;
        w.fg_stroke = Stroke::new(1.0, t.text);
        w.expansion = 0.0;
    }
    v.widgets.inactive.bg_stroke = Stroke::new(1.0, t.raised);
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, t.line);
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, t.accent.gamma_multiply(0.6));
    ctx.set_visuals(v);
    ctx.all_styles_mut(|style| {
        style.spacing.item_spacing = vec2(8.0, 7.0);
        style.spacing.button_padding = vec2(10.0, 5.0);
        style.spacing.interact_size.y = 26.0;
        style.spacing.menu_margin = egui::Margin::same(8);
        for (kind, size) in [
            (egui::TextStyle::Body, 15.0), (egui::TextStyle::Button, 15.0),
            (egui::TextStyle::Small, 13.0), (egui::TextStyle::Heading, 20.0),
        ] {
            style.text_styles.insert(kind, FontId::proportional(size));
        }
    });
}

/// Section title.
pub fn title(ui: &mut Ui, text: &str) {
    ui.label(egui::RichText::new(text).font(strong(16.0)));
}

/// Secondary explanatory text.
pub fn note(ui: &mut Ui, text: impl Into<String>) {
    let c = Theme::of(ui).weak;
    ui.label(egui::RichText::new(text.into()).color(c).size(13.0));
}

/// Square icon button. `on` marks a latched state with the accent color.
pub fn icon_button(ui: &mut Ui, icon: Icon, side: f32, on: bool, enabled: bool, tip: &str) -> Response {
    let t = Theme::of(ui);
    let sense = if enabled { Sense::click() } else { Sense::hover() };
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(side), sense);
    let color = if !enabled {
        t.weak.gamma_multiply(0.4)
    } else if on {
        t.accent
    } else if resp.hovered() {
        t.text
    } else {
        t.weak
    };
    if on || enabled && resp.hovered() {
        ui.painter().rect_filled(rect, 7.0, if on { t.accent.gamma_multiply(0.16) } else { t.raised });
    }
    icons::paint(ui.painter(), icon, Rect::from_center_size(rect.center(), Vec2::splat(side * 0.54)), color);
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, enabled, tip));
    resp.on_hover_text(tip)
}

/// Filled main action.
pub fn primary(ui: &mut Ui, text: &str, size: Vec2, enabled: bool) -> Response {
    action(ui, text, size, enabled, true)
}

/// Outlined secondary action.
pub fn secondary(ui: &mut Ui, text: &str, size: Vec2, enabled: bool) -> Response {
    action(ui, text, size, enabled, false)
}

fn action(ui: &mut Ui, text: &str, size: Vec2, enabled: bool, filled: bool) -> Response {
    let t = Theme::of(ui);
    let (rect, resp) = ui.allocate_exact_size(size, if enabled { Sense::click() } else { Sense::hover() });
    let hover = enabled && resp.hovered();
    let (fill, stroke, color) = match (enabled, filled) {
        (false, _) => (t.raised, Color32::TRANSPARENT, t.weak),
        (true, true) => (if hover { t.accent.lerp_to_gamma(t.text, 0.18) } else { t.accent }, Color32::TRANSPARENT, t.on_accent),
        (true, false) => (if hover { t.raised } else { t.panel }, t.accent, t.accent),
    };
    ui.painter().rect(rect, 9.0, fill, Stroke::new(1.5, stroke), StrokeKind::Inside);
    ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, text, strong(16.0), color);
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, enabled, text));
    resp
}

/// Row of mutually exclusive choices filling the available width.
pub fn segmented<T: PartialEq + Copy>(ui: &mut Ui, value: &mut T, options: &[(T, &str)]) -> bool {
    let t = Theme::of(ui);
    let enabled = ui.is_enabled();
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 30.0), Sense::hover());
    ui.painter().rect_filled(rect, 7.0, t.well);
    let w = rect.width() / options.len() as f32;
    let mut changed = false;
    for (i, (option, label)) in options.iter().enumerate() {
        let cell = Rect::from_min_size(rect.min + vec2(i as f32 * w, 0.0), vec2(w, rect.height())).shrink(3.0);
        let resp = ui.interact(cell, ui.scope_id().with(("segment", rect.min.x as i32, rect.min.y as i32, i)), Sense::click());
        let on = *value == *option;
        if on {
            ui.painter().rect_filled(cell, 5.0, t.raised);
            ui.painter().rect_filled(Rect::from_center_size(cell.center_bottom() - vec2(0.0, 2.0), vec2(18.0, 2.0)), 1.0, t.accent);
        }
        let color = if on && enabled { t.text } else if resp.hovered() { t.text } else { t.weak };
        ui.painter().text(cell.center(), egui::Align2::CENTER_CENTER, *label, FontId::proportional(14.0), color);
        resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::RadioButton, enabled, on, *label));
        if resp.clicked() && !on && enabled {
            *value = *option;
            changed = true;
        }
    }
    changed
}

/// Labeled integer slider with step buttons.
pub fn stepper(ui: &mut Ui, label: &str, value: &mut u8, range: std::ops::RangeInclusive<u8>) -> bool {
    let before = *value;
    ui.horizontal(|ui| {
        ui.label(label);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(egui::RichText::new(value.to_string()).font(strong(15.0)));
        });
    });
    ui.horizontal(|ui| {
        if ui.add_enabled(*value > *range.start(), egui::Button::new("-")).clicked() {
            *value -= 1;
        }
        ui.spacing_mut().slider_width = (ui.available_width() - 44.0).max(60.0);
        ui.add(egui::Slider::new(value, range.clone()).show_value(false));
        if ui.add_enabled(*value < *range.end(), egui::Button::new("+")).clicked() {
            *value += 1;
        }
    });
    *value != before
}
