//! egui widget: the display, scaled to the available width.

use crate::model::Nju6623;
use crate::render::{render, FRAME_H, FRAME_W};
use eframe::egui;

#[derive(Default)]
pub struct LcdView {
    tex: Option<egui::TextureHandle>,
    shown: Option<(Nju6623, u32)>,
}

impl LcdView {
    /// Draw `lcd` across the available width, re-rendering only when the
    /// display or the size changed.
    pub fn show(&mut self, ui: &mut egui::Ui, lcd: &Nju6623) {
        let w = ui.available_width().max(200.0);
        let h = w * FRAME_H / FRAME_W;
        let ppp = ui.ctx().pixels_per_point();
        let pw = (w * ppp) as u32;
        let same = self.shown.as_ref().is_some_and(|(l, w)| *w == pw && l.same_screen(lcd));
        let key = (lcd.clone(), pw);
        if !same || self.tex.is_none() {
            let pm = render(lcd, pw, (h * ppp) as u32);
            let img = egui::ColorImage::from_rgba_premultiplied([pm.width() as usize, pm.height() as usize], pm.data());
            match self.tex.as_mut() {
                Some(t) => t.set(img, egui::TextureOptions::LINEAR),
                None => self.tex = Some(ui.ctx().load_texture("rx8lcd", img, egui::TextureOptions::LINEAR)),
            }
            self.shown = Some(key);
        }
        let tex = self.tex.as_ref().unwrap();
        ui.add(egui::Image::new((tex.id(), egui::vec2(w, h))));
    }
}
