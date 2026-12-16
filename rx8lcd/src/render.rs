//! Draws the information display (175 mm x 20 mm) in a 1120 x 128 unit frame.
//! Positions of the clock, dividers, text, MD IN and AF are measured from a
//! photo of the real display, the climate zone from a close-up; the rest of
//! the icons are placed by eye from the all-segments start-up photo.

use crate::model::{glyph_rows, Nju6623, Segs};
use ab_glyph::{Font, FontRef, OutlineCurve, ScaleFont};
use std::sync::OnceLock;
use tiny_skia::{
    Color, FillRule, LineCap, LineJoin, Paint, Path, PathBuilder, Pixmap, Rect, Stroke, Transform,
};

pub const FRAME_W: f32 = 1120.0;
pub const FRAME_H: f32 = 128.0;

#[derive(Clone, Copy)]
struct Rgb(u8, u8, u8);
const LIT: Rgb = Rgb(255, 55, 45); // lit segment
const DIM: Rgb = Rgb(66, 9, 11); // unlit segment: barely visible
const BG: Rgb = Rgb(52, 4, 6);

fn col(on: bool) -> Rgb {
    if on {
        LIT
    } else {
        DIM
    }
}

fn font() -> &'static FontRef<'static> {
    static F: OnceLock<FontRef<'static>> = OnceLock::new();
    F.get_or_init(|| FontRef::try_from_slice(epaint_default_fonts::UBUNTU_LIGHT).expect("font"))
}

struct Canvas<'a> {
    pm: &'a mut Pixmap,
    t: Transform,
}

impl Canvas<'_> {
    fn paint(c: Rgb) -> Paint<'static> {
        let mut p = Paint::default();
        p.set_color_rgba8(c.0, c.1, c.2, 255);
        p.anti_alias = true;
        p
    }

    fn rect(&mut self, x: f32, y: f32, w: f32, h: f32, c: Rgb) {
        if let Some(r) = Rect::from_xywh(x, y, w, h) {
            self.pm.fill_rect(r, &Self::paint(c), self.t, None);
        }
    }

    fn fill(&mut self, p: &Path, c: Rgb) {
        self.pm.fill_path(p, &Self::paint(c), FillRule::Winding, self.t, None);
    }

    fn fill_t(&mut self, p: &Path, c: Rgb, t: Transform) {
        self.pm.fill_path(p, &Self::paint(c), FillRule::Winding, self.t.pre_concat(t), None);
    }

    fn stroke(&mut self, p: &Path, c: Rgb, w: f32, cap: LineCap) {
        let s = Stroke { width: w, line_cap: cap, line_join: LineJoin::Round, ..Default::default() };
        self.pm.stroke_path(p, &Self::paint(c), &s, self.t, None);
    }

    fn line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, c: Rgb, w: f32, cap: LineCap) {
        let mut pb = PathBuilder::new();
        pb.move_to(x0, y0);
        pb.line_to(x1, y1);
        if let Some(p) = pb.finish() {
            self.stroke(&p, c, w, cap);
        }
    }

    fn poly(&mut self, pts: &[(f32, f32)], c: Rgb) {
        let mut pb = PathBuilder::new();
        pb.move_to(pts[0].0, pts[0].1);
        for &(x, y) in &pts[1..] {
            pb.line_to(x, y);
        }
        pb.close();
        if let Some(p) = pb.finish() {
            self.fill(&p, c);
        }
    }

    fn circle(&mut self, x: f32, y: f32, r: f32, c: Rgb) {
        if let Some(p) = PathBuilder::from_circle(x, y, r) {
            self.fill(&p, c);
        }
    }

    /// Text width at a size in points (Qt-style: 1 pt = 4/3 units).
    fn text_width(s: &str, pt: f32) -> f32 {
        let f = font().as_scaled(pt * 1.44);
        s.chars().map(|ch| f.h_advance(f.glyph_id(ch))).sum::<f32>() + 0.8
    }

    /// Bold-ish text with its baseline at y.
    fn text(&mut self, x: f32, y: f32, s: &str, pt: f32, c: Rgb) {
        let px = pt * 1.44;
        let f = font();
        let sf = f.as_scaled(px);
        let k = sf.h_scale_factor();
        let mut pb = PathBuilder::new();
        let mut pen = x;
        for ch in s.chars() {
            let id = sf.glyph_id(ch);
            if let Some(ol) = f.outline(id) {
                let mut last: Option<(f32, f32)> = None;
                let pt = |p: ab_glyph::Point| (pen + p.x * k, y - p.y * k);
                for curve in &ol.curves {
                    let (p0, rest): ((f32, f32), Vec<(f32, f32)>) = match *curve {
                        OutlineCurve::Line(a, b) => (pt(a), vec![pt(b)]),
                        OutlineCurve::Quad(a, b, c) => (pt(a), vec![pt(b), pt(c)]),
                        OutlineCurve::Cubic(a, b, c, d) => (pt(a), vec![pt(b), pt(c), pt(d)]),
                    };
                    if last.map_or(true, |l| (l.0 - p0.0).abs() > 0.01 || (l.1 - p0.1).abs() > 0.01) {
                        if last.is_some() {
                            pb.close();
                        }
                        pb.move_to(p0.0, p0.1);
                    }
                    match rest.len() {
                        1 => pb.line_to(rest[0].0, rest[0].1),
                        2 => pb.quad_to(rest[0].0, rest[0].1, rest[1].0, rest[1].1),
                        _ => pb.cubic_to(rest[0].0, rest[0].1, rest[1].0, rest[1].1, rest[2].0, rest[2].1),
                    }
                    last = rest.last().copied();
                }
                if last.is_some() {
                    pb.close();
                }
            }
            pen += sf.h_advance(id);
        }
        if let Some(p) = pb.finish() {
            self.fill(&p, c);
            self.stroke(&p, c, 1.5, LineCap::Butt); // faux bold
        }
    }

    fn arrow(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, c: Rgb, w: f32, head: f32) {
        let a = (y1 - y0).atan2(x1 - x0);
        let (bx, by) = (x1 - head * a.cos(), y1 - head * a.sin());
        self.line(x0, y0, bx, by, c, w, LineCap::Butt);
        let (nx, ny) = (-a.sin() * head * 0.6, a.cos() * head * 0.6);
        self.poly(&[(x1, y1), (bx + nx, by + ny), (bx - nx, by - ny)], c);
    }
}

fn seg_digit(cv: &mut Canvas, x: f32, y: f32, w: f32, h: f32, lit: Segs) {
    let t = (w * 0.16).max(2.0);
    let segs = [
        (b'a', x + t, y, w - 2.0 * t, t),
        (b'd', x + t, y + h - t, w - 2.0 * t, t),
        (b'g', x + t, y + h / 2.0 - t / 2.0, w - 2.0 * t, t),
        (b'f', x, y + t, t, h / 2.0 - 1.5 * t),
        (b'b', x + w - t, y + t, t, h / 2.0 - 1.5 * t),
        (b'e', x, y + h / 2.0 + t / 2.0, t, h / 2.0 - 1.5 * t),
        (b'c', x + w - t, y + h / 2.0 + t / 2.0, t, h / 2.0 - 1.5 * t),
    ];
    for (s, rx, ry, rw, rh) in segs {
        cv.rect(rx, ry, rw, rh, col(lit.has(s)));
    }
}

fn char_cell(cv: &mut Canvas, x: f32, y: f32, cw: f32, ch: f32, code: u8, lcd: &Nju6623) {
    let rows = if code < 0x20 { lcd.cgram[(code & 0x1F) as usize] } else { glyph_rows(code) };
    let (dw, dh) = (cw / 5.0, ch / 7.0);
    for (r, row) in rows.iter().enumerate() {
        for c in 0..5 {
            let on = row & (0x10 >> c) != 0;
            cv.rect(x + c as f32 * dw + 0.6, y + r as f32 * dh + 0.6, dw - 1.2, dh - 1.2, col(on));
        }
    }
}

/// Render the display into a new pixmap of the given size.
pub fn render(lcd: &Nju6623, w: u32, h: u32) -> Pixmap {
    let mut pm = Pixmap::new(w.max(1), h.max(1)).expect("pixmap");
    pm.fill(Color::from_rgba8(BG.0, BG.1, BG.2, 255));
    let s = (w as f32 / FRAME_W).min(h as f32 / FRAME_H);
    let t = Transform::from_translate((w as f32 - FRAME_W * s) / 2.0, (h as f32 - FRAME_H * s) / 2.0).pre_scale(s, s);
    let mut cv = Canvas { pm: &mut pm, t };
    let blank = Nju6623::default();
    // display off (command 08, or the radio stopped sending): nothing lit
    let lcd = if lcd.on { lcd } else { &blank };
    draw(&mut cv, lcd);
    pm
}

fn draw(cv: &mut Canvas, lcd: &Nju6623) {
    let i = |n: &str| lcd.icon(n);
    let (xl, xr) = (172.0, 665.0); // dividers
    let (cw, pitch, x0, y0, ch) = (31.0, 38.8, 193.0, 57.0, 62.0); // text cells

    // clock, low on the left (hours from CGRAM, minutes from icon segments)
    let (dy, dw, dh) = (69.0, 28.0, 50.0);
    seg_digit(cv, 22.0, dy, dw, dh, lcd.digit("H1"));
    seg_digit(cv, 52.0, dy, dw, dh, lcd.digit("H2"));
    for cy in [dy + 14.0, dy + 32.0] {
        cv.rect(83.0, cy, 5.0, 5.0, col(i("clock colon")));
    }
    seg_digit(cv, 91.0, dy, dw, dh, lcd.minute_digit("Mm"));
    seg_digit(cv, 124.0, dy, dw, dh, lcd.minute_digit("mM"));
    cv.rect(120.0, dy + dh - 4.0, 4.0, 4.0, col(i("min point")));

    // dividers
    cv.rect(xl, 28.0, 3.0, 88.0, col(i("L divider")));
    cv.rect(xr, 28.0, 3.0, 88.0, col(i("R divider")));

    // source icons above the text, spread across its width
    let names = ["CD IN", "MD IN", "ST", "DOLBY", "AF", "PTY", "RPT", "RDM", "TA", "TP", "AUTO-M"];
    let shown = |n: &str| if n == "DOLBY" { "\u{25a1}\u{25a1}" } else { n }.to_string();
    let widths: Vec<f32> = names.iter().map(|n| Canvas::text_width(&shown(n), 11.0)).collect();
    let step = (xr - 10.0 - 184.0 - widths.iter().sum::<f32>()) / (names.len() - 1) as f32;
    let mut x = 184.0;
    for (n, wd) in names.iter().zip(&widths) {
        if *n == "DOLBY" {
            // double-D logo: two small boxes
            let c = col(i(n));
            for k in 0..2 {
                let bx = x + 1.0 + k as f32 * 11.0;
                let mut pb = PathBuilder::new();
                pb.push_rect(Rect::from_xywh(bx, 27.0, 9.0, 11.0).unwrap());
                cv.stroke(&pb.finish().unwrap(), c, 1.6, LineCap::Butt);
            }
        } else {
            cv.text(x, 38.0, n, 11.0, col(i(n)));
        }
        x += wd + step;
    }

    // the 12 characters, colon (after the 3rd), points and prime marks
    for k in 0..12 {
        char_cell(cv, x0 + k as f32 * pitch, y0, cw, ch, lcd.ddram[k], lcd);
    }
    for (k, name) in [(10.0, "point 10-11"), (11.0, "point 11-12")] {
        cv.rect(x0 + k * pitch - 5.0, y0 + ch - 4.0, 3.0, 3.0, col(i(name)));
    }
    for cy in [y0 + 18.0, y0 + 40.0] {
        cv.rect(x0 + 3.0 * pitch - 5.0, cy, 3.0, 3.0, col(i("text colon")));
    }
    // prime marks for track times (3'45"): one between characters 10 and 11,
    // two after character 12, all on the same icon bit
    for x in [x0 + 10.0 * pitch - 4.0, x0 + 12.0 * pitch - 4.0, x0 + 12.0 * pitch + 1.0] {
        cv.line(x + 1.5, y0 - 3.0, x - 0.5, y0 + 5.0, col(i("primes")), 2.4, LineCap::Butt);
    }

    draw_climate(cv, lcd);
}

fn qbez(p0: (f32, f32), c: (f32, f32), p1: (f32, f32), t: f32) -> (f32, f32) {
    let u = 1.0 - t;
    (u * u * p0.0 + 2.0 * u * t * c.0 + t * t * p1.0, u * u * p0.1 + 2.0 * u * t * c.1 + t * t * p1.1)
}

fn draw_climate(cv: &mut Canvas, lcd: &Nju6623) {
    let i = |n: &str| lcd.icon(n);
    // car (air con logo): fresh air enters at the top left, recirculation is
    // a U-turn arrow inside the car
    let mut pb = PathBuilder::new();
    pb.move_to(696.0, 44.0);
    pb.line_to(696.0, 37.0);
    pb.quad_to(697.0, 33.0, 706.0, 32.0);
    pb.line_to(716.0, 25.0);
    pb.quad_to(726.0, 21.0, 738.0, 24.0);
    pb.line_to(746.0, 31.0);
    pb.quad_to(755.0, 32.0, 756.0, 37.0);
    pb.line_to(756.0, 44.0);
    pb.close();
    cv.stroke(&pb.finish().unwrap(), col(i("car")), 2.0, LineCap::Butt);
    cv.line(700.0, 22.0, 714.0, 33.0, col(i("fresh")), 1.8, LineCap::Butt);
    cv.arrow(714.0, 33.0, 728.0, 33.0, col(i("fresh")), 1.8, 5.0);
    let k = 0.5523;
    let mut pb = PathBuilder::new();
    pb.move_to(742.0, 30.0);
    pb.line_to(733.0, 30.0);
    pb.cubic_to(733.0 - 4.0 * k, 30.0, 729.0, 34.5 - 4.5 * k, 729.0, 34.5);
    pb.cubic_to(729.0, 34.5 + 4.5 * k, 733.0 - 4.0 * k, 39.0, 733.0, 39.0);
    cv.stroke(&pb.finish().unwrap(), col(i("recirc")), 1.8, LineCap::Butt);
    cv.arrow(733.0, 39.0, 750.0, 39.0, col(i("recirc")), 1.8, 5.0);

    // A/C and ECO in an outlined box, AUTO in a solid (inverse) block
    cv.text(769.0, 42.0, "A/C", 13.0, col(i("A/C")));
    cv.text(813.0, 42.0, "ECO", 13.0, col(i("ECO")));
    let mut pb = PathBuilder::new();
    pb.push_rect(Rect::from_xywh(763.0, 22.0, 94.0, 26.0).unwrap());
    cv.stroke(&pb.finish().unwrap(), col(i("A/C") || i("ECO")), 1.6, LineCap::Butt);
    cv.rect(860.0, 22.0, 64.0, 26.0, col(i("AUTO")));
    let tw = Canvas::text_width("AUTO", 13.0);
    cv.text(860.0 + (64.0 - tw) / 2.0, 41.5, "AUTO", 13.0, BG);

    // fan: four teardrop blades
    let mut pb = PathBuilder::new();
    pb.move_to(0.0, 0.0);
    pb.cubic_to(0.0, -8.0, 13.0, -12.0, 15.5, -4.0);
    pb.cubic_to(17.5, 3.0, 8.0, 6.0, 0.0, 0.0);
    pb.close();
    let petal = pb.finish().unwrap();
    for k in 0..4 {
        let t = Transform::from_translate(696.0, 97.0).pre_concat(Transform::from_rotate(20.0 + 90.0 * k as f32));
        cv.fill_t(&petal, col(i("fan base")), t);
    }

    // fan speed: a band bending upwards, 7 segments with curved dividers
    let bottom = |t: f32| qbez((716.0, 99.0), (765.0, 89.0), (810.0, 93.0), t);
    let top = |t: f32| qbez((713.0, 83.0), (748.0, 70.0), (793.0, 57.0), t);
    let divider = |t: f32| {
        let (b, u) = (bottom(t), top(t));
        (b, ((b.0 + u.0) / 2.0 + 2.0 + 4.0 * t, (b.1 + u.1) / 2.0 - 1.0), u)
    };
    let gap = 0.011;
    for k in 0..7 {
        let t0 = k as f32 / 7.0 + if k > 0 { gap } else { 0.0 };
        let t1 = (k + 1) as f32 / 7.0 - if k < 6 { gap } else { 0.0 };
        let (b0, m0, u0) = divider(t0);
        let (b1, m1, _) = divider(t1);
        let mut pb = PathBuilder::new();
        pb.move_to(b0.0, b0.1);
        pb.quad_to(m0.0, m0.1, u0.0, u0.1);
        for s in 1..=4 {
            let p = top(t0 + (t1 - t0) * s as f32 / 4.0);
            pb.line_to(p.0, p.1);
        }
        if k == 6 {
            pb.quad_to(813.0, 68.0, b1.0, b1.1);
        } else {
            pb.quad_to(m1.0, m1.1, b1.0, b1.1);
        }
        for s in 1..=4 {
            let p = bottom(t1 - (t1 - t0) * s as f32 / 4.0);
            pb.line_to(p.0, p.1);
        }
        pb.close();
        cv.fill(&pb.finish().unwrap(), col(i(&format!("fan{}", k + 1))));
    }

    // front demister: windscreen with three wavy lines
    let c = col(i("front demist"));
    let mut pb = PathBuilder::new();
    pb.move_to(813.0, 66.0);
    pb.quad_to(834.0, 56.0, 855.0, 66.0);
    pb.line_to(845.0, 86.0);
    pb.line_to(823.0, 86.0);
    pb.close();
    cv.stroke(&pb.finish().unwrap(), c, 1.8, LineCap::Butt);
    for k in 0..3 {
        let x = 827.0 + k as f32 * 7.0;
        let mut pb = PathBuilder::new();
        pb.move_to(x, 84.0);
        pb.cubic_to(x + 3.0, 79.0, x - 3.0, 73.0, x, 68.0);
        cv.stroke(&pb.finish().unwrap(), c, 1.8, LineCap::Butt);
    }

    // feet outlet: fat arrow down; face outlet: fat arrow right
    cv.poly(&[(823.0, 90.0), (834.0, 90.0), (834.0, 108.0), (841.0, 108.0), (828.5, 123.0), (816.0, 108.0), (823.0, 108.0)], col(i("feet")));
    cv.poly(&[(861.0, 70.0), (879.0, 70.0), (879.0, 64.0), (893.0, 75.0), (879.0, 86.0), (879.0, 80.0), (861.0, 80.0)], col(i("face")));

    // seated figure
    let c = col(i("seated man"));
    let mut pb = PathBuilder::new();
    pb.move_to(848.0, 122.0);
    pb.line_to(866.0, 106.0);
    pb.line_to(897.0, 111.0);
    pb.line_to(912.0, 86.0);
    cv.stroke(&pb.finish().unwrap(), c, 8.5, LineCap::Round);
    cv.circle(910.0, 72.0, 8.5, c);

    // temperature, with AMB, degF and degC above it
    cv.text(936.0, 44.0, "AMB", 13.0, col(i("AMB")));
    cv.text(990.0, 44.0, "\u{b0}F", 13.0, col(i("degF")));
    cv.text(1022.0, 44.0, "\u{b0}C", 13.0, col(i("degC")));
    // thermometer: stem and bulb
    let c = col(i("thermo"));
    cv.line(1063.0, 26.0, 1063.0, 38.0, c, 3.5, LineCap::Round);
    cv.circle(1063.0, 41.0, 4.0, c);
    let tx = 930.0;
    seg_digit(cv, tx, 56.0, 36.0, 64.0, lcd.digit("T1"));
    seg_digit(cv, tx + 44.0, 56.0, 36.0, 64.0, lcd.digit("T2"));
    cv.rect(tx + 83.0, 115.0, 5.0, 5.0, col(i("temp point")));
    seg_digit(cv, tx + 92.0, 56.0, 36.0, 64.0, lcd.digit("T3"));
}
