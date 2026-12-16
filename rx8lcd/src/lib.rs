//! RX-8 information display: the NJU6623 model, a renderer that draws the
//! display as the radio lights it, and an egui widget that shows it.
//! Used by the `rx8lcd` viewer (real radio, via the relay Nano's sniffer)
//! and by `radiosim-gui` (simulated radio).

pub mod cli;
pub mod model;
pub mod render;
pub mod view;

pub use model::Nju6623;
pub use render::render;

/// Save the display as a PNG at `scale` times the 1120 x 128 frame.
pub fn save_png(lcd: &Nju6623, path: &std::path::Path, scale: f32) -> Result<(), String> {
    let pm = render(lcd, (render::FRAME_W * scale) as u32, (render::FRAME_H * scale) as u32);
    let tmp = path.with_extension("tmp.png");
    pm.save_png(&tmp).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, path).map_err(|e| e.to_string())
}

/// Save an RGBA image (e.g. an egui screenshot) as a PNG.
pub fn save_rgba_png(w: u32, h: u32, rgba: Vec<u8>, path: &std::path::Path) -> Result<(), String> {
    let size = tiny_skia::IntSize::from_wh(w, h).ok_or("empty image")?;
    let pm = tiny_skia::Pixmap::from_vec(rgba, size).ok_or("bad image size")?;
    pm.save_png(path).map_err(|e| e.to_string())
}
