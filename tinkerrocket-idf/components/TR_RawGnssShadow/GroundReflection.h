// The ground's reflection under a chute: what it adds to an L1-band Doppler
// (RawGnssShadow.h, "The ground's reflection in a descent").
//
// A signal reflected off level ground reaches an antenna h above it over a
// path 2 h sin(el) longer than the direct one, and that path shortens as the
// rocket comes down: the reflection's range rate is the direct signal's less
// 2 v_down sin(el). Hanging nose down under a chute, an antenna that looks up
// the nose takes the reflection in its main lobe and the direct signal
// through its back. Once the extra path is within the code's chip the
// receiver's carrier loop follows a mix of the two, and the Doppler it hands
// over is pulled part of the way to the reflection's: to one side, changing
// slowly, by a different amount on each satellite.
//
// The allowance, 1-sigma, m/s, for one satellite's L1-band Doppler:
//
//     k * 2 v_down sin(el) * cos^2(el) * (1 - h / height)
//
//   - 2 v_down sin(el) is the reflection's offset from the direct signal;
//   - cos^2(el) is how much of it the Doppler takes, by elevation: the part
//     of a ground reflection that keeps its right-hand polarization falls
//     from all of it at the horizon to none at the zenith, and so did the
//     pull measured (RawGnssShadow.h: three elevation classes, one flight);
//   - 1 - h / height lets it grow from nothing at `height` above the pad to
//     all of it on the ground;
//   - k is the share at the horizon on the ground.
// Nothing while climbing (v_down <= 0), at or above `height`, or with k or
// `height` 0. Below the pad's height it is the ground's.
#pragma once

namespace gnss_raw
{
namespace ground_refl
{

// What every satellite of an epoch shares, m/s: k * 2 v_down * (1 - h /
// height), or 0 where the allowance does not apply. h_m: the height above
// the pad.
inline double scale(double k, double height_m, double h_m, double v_down_mps)
{
    if (!(k > 0.0) || !(height_m > 0.0) || !(v_down_mps > 0.0) || !(h_m < height_m))
        return 0.0;
    const double ramp = h_m > 0.0 ? 1.0 - h_m / height_m : 1.0;
    return k * 2.0 * v_down_mps * ramp;
}

// The satellite's part: sin(el) cos^2(el), from the sine of its elevation.
// 0 at the horizon and the zenith, 0.385 at its largest (35.3 deg).
template <typename T>
inline T shape(T sin_el)
{
    if (!(sin_el > T(0)))
        return T(0);
    if (sin_el > T(1))
        sin_el = T(1);
    return sin_el * (T(1) - sin_el * sin_el);
}

// One Doppler's allowance, m/s.
inline double sigma(double k, double height_m, double h_m, double v_down_mps, double sin_el)
{
    return scale(k, height_m, h_m, v_down_mps) * shape(sin_el);
}

}  // namespace ground_refl
}  // namespace gnss_raw
