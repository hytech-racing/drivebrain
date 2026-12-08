#pragma once

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace core {

class ButterworthLowPass2 {
public:
  ButterworthLowPass2(double sample_rate_hz, double cutoff_hz) {
    if (!(sample_rate_hz > 0.0) || !(cutoff_hz > 0.0) ||
        cutoff_hz >= 0.5 * sample_rate_hz) {
      throw std::invalid_argument(
          "ButterworthLowPass2: need 0 < cutoff_hz < sample_rate_hz / 2");
    }

    const double w0 = 2.0 * std::numbers::pi * cutoff_hz / sample_rate_hz;
    const double cos_w0 = std::cos(w0);
    // 1 - cos(w0) = 2 sin^2(w0/2) is the stable form: the direct subtraction
    // loses precision when the cutoff is far below the sample rate.
    const double half_sin = std::sin(0.5 * w0);
    const double one_minus_cos = 2.0 * half_sin * half_sin;
    const double alpha = std::sin(w0) / std::numbers::sqrt2;
    const double a0 = 1.0 + alpha;

    _b0 = (0.5 * one_minus_cos) / a0;
    _b1 = one_minus_cos / a0;
    _b2 = _b0;
    _a1 = (-2.0 * cos_w0) / a0;
    _a2 = (1.0 - alpha) / a0;
  }

  float step(float x) {
    const double in = static_cast<double>(x);
    if (!_primed) {
      prime(in);
      _primed = true;
      return x;
    }
    const double out = _b0 * in + _z1;
    _z1 = _b1 * in - _a1 * out + _z2;
    _z2 = _b2 * in - _a2 * out;
    return static_cast<float>(out);
  }

  void reset() {
    _z1 = 0.0;
    _z2 = 0.0;
    _primed = false;
  }

private:
  // A constant input x has steady-state output y = x, so
  //   z1 = b1*x - a1*y + z2 = (1 - b0) * x,  z2 = b2*x - a2*y = (b2 - a2) * x.
  void prime(double x) {
    _z1 = (1.0 - _b0) * x;
    _z2 = (_b2 - _a2) * x;
  }

  double _b0, _b1, _b2, _a1, _a2;
  double _z1 = 0.0;
  double _z2 = 0.0;
  bool _primed = false;
};

} // namespace core
