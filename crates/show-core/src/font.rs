//! A tiny 5×7 block font used to render text/number formations as point clouds.
//!
//! Only the glyphs the July 4th show needs are defined (`4 U S A`, plus space).
//! [`text_cells`] lays a string out left-to-right and returns the lit cells in
//! `(col, row)` coordinates with **row 0 at the top** — the formation layer
//! flips row order when mapping into world space.

pub const GLYPH_ROWS: i32 = 7;
pub const GLYPH_COLS: i32 = 5;
/// Horizontal advance per glyph: 5 columns + 1 blank column of tracking.
const ADVANCE: i32 = GLYPH_COLS + 1;

fn glyph(c: char) -> [&'static str; 7] {
    match c.to_ascii_uppercase() {
        '0' => [".###.", "#...#", "#..##", "#.#.#", "##..#", "#...#", ".###."],
        '1' => ["..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."],
        '2' => [".###.", "#...#", "....#", "...#.", "..#..", ".#...", "#####"],
        '3' => ["#####", "....#", "...#.", "..##.", "....#", "#...#", ".###."],
        '5' => ["#####", "#....", "####.", "....#", "....#", "#...#", ".###."],
        '6' => [".###.", "#....", "#....", "####.", "#...#", "#...#", ".###."],
        '7' => ["#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."],
        '8' => [".###.", "#...#", "#...#", ".###.", "#...#", "#...#", ".###."],
        '9' => [".###.", "#...#", "#...#", ".####", "....#", "....#", ".###."],
        '4' => [
            "...#.",
            "..##.",
            ".#.#.",
            "#..#.",
            "#####",
            "...#.",
            "...#.",
        ],
        'U' => [
            "#...#",
            "#...#",
            "#...#",
            "#...#",
            "#...#",
            "#...#",
            ".###.",
        ],
        'S' => [
            ".####",
            "#....",
            "#....",
            ".###.",
            "....#",
            "....#",
            "####.",
        ],
        'A' => [
            ".###.",
            "#...#",
            "#...#",
            "#####",
            "#...#",
            "#...#",
            "#...#",
        ],
        // Unknown glyphs (including spaces) render blank but still advance.
        _ => ["....."; 7],
    }
}

/// Lay `text` out and return `(lit_cells, width, height)` in cell units.
/// `lit_cells` are `(col, row)` with row 0 at the top.
pub fn text_cells(text: &str) -> (Vec<(i32, i32)>, i32, i32) {
    let mut cells = Vec::new();
    let mut x0 = 0;
    for c in text.chars() {
        let g = glyph(c);
        for (row, line) in g.iter().enumerate() {
            for (col, ch) in line.chars().enumerate() {
                if ch == '#' {
                    cells.push((x0 + col as i32, row as i32));
                }
            }
        }
        x0 += ADVANCE;
    }
    // Width is the last glyph's right edge (drop the trailing tracking column).
    let width = (x0 - 1).max(GLYPH_COLS);
    (cells, width, GLYPH_ROWS)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_glyphs_have_cells() {
        for c in ['4', 'U', 'S', 'A'] {
            let (cells, w, h) = text_cells(&c.to_string());
            assert!(!cells.is_empty(), "glyph {c} should have lit cells");
            assert_eq!((w, h), (GLYPH_COLS, GLYPH_ROWS));
            assert!(cells.iter().all(|&(col, row)| col < w && row < h));
        }
    }

    #[test]
    fn multi_char_advances_width() {
        let (cells, w, h) = text_cells("USA");
        assert_eq!(h, 7);
        assert_eq!(w, 3 * (GLYPH_COLS + 1) - 1); // 3 glyphs, minus trailing tracking
        assert!(cells.iter().any(|&(col, _)| col > GLYPH_COLS)); // spills past first glyph
    }
}
