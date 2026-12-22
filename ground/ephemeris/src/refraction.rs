//! Atmospheric refraction.

/// Refraction in degrees for a true (airless) elevation, Saemundsson's formula
/// for 1010 hPa and 10 °C: `R[arcmin] = 1.02 / tan(h + 10.3/(h + 5.11))`
/// (Meeus eq. 16.4). Returns 0 below −1° (target is below the horizon, where
/// the formula is meaningless); this leaves a step of about 0.6° at −1°.
pub fn refraction_deg(true_el_deg: f64) -> f64 {
    if true_el_deg < -1.0 {
        return 0.0;
    }
    let h = true_el_deg;
    let arg = (h + 10.3 / (h + 5.11)).to_radians();
    1.02 / arg.tan() / 60.0
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn refraction_values() {
        assert!((refraction_deg(10.0) * 60.0 - 5.4).abs() < 0.2);
        assert!((refraction_deg(45.0) * 60.0 - 1.0).abs() < 0.1);
        assert_eq!(refraction_deg(-2.0), 0.0);
    }
    #[test]
    fn refraction_is_about_half_a_degree_at_the_horizon() {
        let r = refraction_deg(0.0) * 60.0;
        assert!((r - 28.7).abs() < 3.0, "{r}");
    }
}
