use super::*;

#[test]
fn places_emits_row_for_collinear_holes_and_list_for_pairs() {
    let mut sheet = Sheet::default();
    // Horizontal 4-hole row -> `row(...)`.
    assert_eq!(
        places(
            &mut sheet,
            &[[30., 5.], [0., 5.], [20., 5.], [10., 5.]],
            "holes"
        ),
        "row(from: [0, 5], to: [30, 5], count: 4)"
    );
    // Diagonal 3-hole row -> `row(...)`.
    assert_eq!(
        places(&mut sheet, &[[20., 15.], [0., 5.], [10., 10.]], "holes"),
        "row(from: [0, 5], to: [20, 15], count: 3)"
    );
    // Long row with cumulative drift > JOIN at middle hole must NOT collapse into `row(...)`.
    let drifting: Vec<P2> = (0..11)
        .map(|k| {
            // First 5 gaps are 10.0006, last 5 gaps are 9.9994 -> middle drifts by 0.003 > JOIN.
            let x = if k <= 5 {
                k as f64 * 10.0006
            } else {
                5. * 10.0006 + (k - 5) as f64 * 9.9994
            };
            [x, 0.]
        })
        .collect();
    let drifted = places(&mut sheet, &drifting, "holes");
    assert!(
        !drifted.starts_with("row("),
        "cumulative drift should reject row(): {drifted}"
    );
    // 2-hole pair -> plain list (no dummy `step: 1` grid).
    assert_eq!(
        places(&mut sheet, &[[0., 0.], [20., 0.]], "holes"),
        "[[0, 0], [20, 0]]"
    );
    assert!(sheet.params.is_empty());
    // 2x2 grid -> `grid(...)`.
    let g = places(
        &mut sheet,
        &[[0., 0.], [10., 0.], [0., 20.], [10., 20.]],
        "bolts",
    );
    assert_eq!(
        g,
        "grid(center: [5, 10], count: [2, 2], step: [bolts_across_step, bolts_up_step])"
    );
}
