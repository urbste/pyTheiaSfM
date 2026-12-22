// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_MATH_JET_H_
#define THEIA_MATH_JET_H_

#include <Eigen/Core>

#include <cmath>
#include <iostream>
#include <limits>
#include <type_traits>

namespace theia {

// Dual number Jet<T, N> for forward-mode automatic differentiation.
// Drop-in standalone replacement for ceres::Jet<T, N> with full Eigen and
// Sophus interoperability.
template <typename T, int N>
struct Jet {
  enum { DIMENSION = N };
  using Scalar = T;

  T a;
  Eigen::Matrix<T, N, 1> v;

  Jet() : a(T(0)) { v.setZero(); }
  explicit Jet(const T& value) : a(value) { v.setZero(); }
  Jet(const T& value, int k) : a(value) {
    v.setZero();
    v[k] = T(1);
  }
  Jet(const T& value, const Eigen::Matrix<T, N, 1>& grad) : a(value), v(grad) {}

  Jet& operator=(const T& value) {
    a = value;
    v.setZero();
    return *this;
  }

  Jet operator+() const { return *this; }
  Jet operator-() const { return Jet(-a, -v); }

  Jet& operator+=(const Jet& y) {
    a += y.a;
    v += y.v;
    return *this;
  }
  Jet& operator-=(const Jet& y) {
    a -= y.a;
    v -= y.v;
    return *this;
  }
  Jet& operator*=(const Jet& y) {
    v = a * y.v + y.a * v;
    a *= y.a;
    return *this;
  }
  Jet& operator/=(const Jet& y) {
    const T inv = T(1) / y.a;
    const T a_by_b = a * inv;
    v = (v - a_by_b * y.v) * inv;
    a = a_by_b;
    return *this;
  }

  Jet& operator+=(const T& s) {
    a += s;
    return *this;
  }
  Jet& operator-=(const T& s) {
    a -= s;
    return *this;
  }
  Jet& operator*=(const T& s) {
    a *= s;
    v *= s;
    return *this;
  }
  Jet& operator/=(const T& s) {
    const T inv = T(1) / s;
    a *= inv;
    v *= inv;
    return *this;
  }
};

template <typename T, int N>
inline Jet<T, N> operator+(const Jet<T, N>& x, const Jet<T, N>& y) {
  return Jet<T, N>(x.a + y.a, x.v + y.v);
}
template <typename T, int N>
inline Jet<T, N> operator+(const Jet<T, N>& x, const T& s) {
  return Jet<T, N>(x.a + s, x.v);
}
template <typename T, int N>
inline Jet<T, N> operator+(const T& s, const Jet<T, N>& y) {
  return Jet<T, N>(s + y.a, y.v);
}

template <typename T, int N>
inline Jet<T, N> operator-(const Jet<T, N>& x, const Jet<T, N>& y) {
  return Jet<T, N>(x.a - y.a, x.v - y.v);
}
template <typename T, int N>
inline Jet<T, N> operator-(const Jet<T, N>& x, const T& s) {
  return Jet<T, N>(x.a - s, x.v);
}
template <typename T, int N>
inline Jet<T, N> operator-(const T& s, const Jet<T, N>& y) {
  return Jet<T, N>(s - y.a, -y.v);
}

template <typename T, int N>
inline Jet<T, N> operator*(const Jet<T, N>& x, const Jet<T, N>& y) {
  return Jet<T, N>(x.a * y.a, x.a * y.v + y.a * x.v);
}
template <typename T, int N>
inline Jet<T, N> operator*(const Jet<T, N>& x, const T& s) {
  return Jet<T, N>(x.a * s, x.v * s);
}
template <typename T, int N>
inline Jet<T, N> operator*(const T& s, const Jet<T, N>& y) {
  return Jet<T, N>(s * y.a, s * y.v);
}

template <typename T, int N>
inline Jet<T, N> operator/(const Jet<T, N>& x, const Jet<T, N>& y) {
  const T inv = T(1) / y.a;
  const T a_by_b = x.a * inv;
  return Jet<T, N>(a_by_b, (x.v - a_by_b * y.v) * inv);
}
template <typename T, int N>
inline Jet<T, N> operator/(const Jet<T, N>& x, const T& s) {
  const T inv = T(1) / s;
  return Jet<T, N>(x.a * inv, x.v * inv);
}
template <typename T, int N>
inline Jet<T, N> operator/(const T& s, const Jet<T, N>& y) {
  const T inv = T(1) / y.a;
  const T s_by_b = s * inv;
  return Jet<T, N>(s_by_b, (-s_by_b * inv) * y.v);
}

// Comparisons on primal value.
#define THEIA_JET_CMP(op)                                                      \
  template <typename T, int N>                                                 \
  inline bool operator op(const Jet<T, N>& x, const Jet<T, N>& y) {            \
    return x.a op y.a;                                                         \
  }                                                                            \
  template <typename T, int N>                                                 \
  inline bool operator op(const Jet<T, N>& x, const T& s) {                    \
    return x.a op s;                                                           \
  }                                                                            \
  template <typename T, int N>                                                 \
  inline bool operator op(const T& s, const Jet<T, N>& y) {                    \
    return s op y.a;                                                           \
  }
THEIA_JET_CMP(<)
THEIA_JET_CMP(<=)
THEIA_JET_CMP(>)
THEIA_JET_CMP(>=)
THEIA_JET_CMP(==)
THEIA_JET_CMP(!=)
#undef THEIA_JET_CMP

template <typename T, int N>
inline std::ostream& operator<<(std::ostream& s, const Jet<T, N>& z) {
  s << "[" << z.a << "; " << z.v.transpose() << "]";
  return s;
}

// Math helpers for both plain arithmetic types and Jet<T, N>.
inline double abs(double x) { return std::abs(x); }
inline float abs(float x) { return std::abs(x); }
inline double sqrt(double x) { return std::sqrt(x); }
inline float sqrt(float x) { return std::sqrt(x); }
inline double sin(double x) { return std::sin(x); }
inline float sin(float x) { return std::sin(x); }
inline double cos(double x) { return std::cos(x); }
inline float cos(float x) { return std::cos(x); }
inline double tan(double x) { return std::tan(x); }
inline float tan(float x) { return std::tan(x); }
inline double asin(double x) { return std::asin(x); }
inline float asin(float x) { return std::asin(x); }
inline double acos(double x) { return std::acos(x); }
inline float acos(float x) { return std::acos(x); }
inline double atan(double x) { return std::atan(x); }
inline float atan(float x) { return std::atan(x); }
inline double atan2(double y, double x) { return std::atan2(y, x); }
inline float atan2(float y, float x) { return std::atan2(y, x); }
inline double exp(double x) { return std::exp(x); }
inline float exp(float x) { return std::exp(x); }
inline double log(double x) { return std::log(x); }
inline float log(float x) { return std::log(x); }
inline double pow(double x, double y) { return std::pow(x, y); }
inline float pow(float x, float y) { return std::pow(x, y); }
inline double floor(double x) { return std::floor(x); }
inline float floor(float x) { return std::floor(x); }
inline double ceil(double x) { return std::ceil(x); }
inline float ceil(float x) { return std::ceil(x); }
inline double hypot(double x, double y) { return std::hypot(x, y); }
inline float hypot(float x, float y) { return std::hypot(x, y); }
inline bool isfinite(double x) { return std::isfinite(x); }
inline bool isfinite(float x) { return std::isfinite(x); }
inline bool isnan(double x) { return std::isnan(x); }
inline bool isnan(float x) { return std::isnan(x); }
inline bool isinf(double x) { return std::isinf(x); }
inline bool isinf(float x) { return std::isinf(x); }

template <typename T, int N>
inline Jet<T, N> abs(const Jet<T, N>& f) {
  return f.a < T(0) ? -f : f;
}

template <typename T, int N>
inline Jet<T, N> sqrt(const Jet<T, N>& f) {
  const T tmp = std::sqrt(f.a);
  const T two_a_inverse = tmp == T(0) ? T(0) : T(1) / (T(2) * tmp);
  return Jet<T, N>(tmp, f.v * two_a_inverse);
}

template <typename T, int N>
inline Jet<T, N> cos(const Jet<T, N>& f) {
  return Jet<T, N>(std::cos(f.a), -std::sin(f.a) * f.v);
}

template <typename T, int N>
inline Jet<T, N> sin(const Jet<T, N>& f) {
  return Jet<T, N>(std::sin(f.a), std::cos(f.a) * f.v);
}

template <typename T, int N>
inline Jet<T, N> tan(const Jet<T, N>& f) {
  const T t = std::tan(f.a);
  return Jet<T, N>(t, (T(1) + t * t) * f.v);
}

template <typename T, int N>
inline Jet<T, N> asin(const Jet<T, N>& f) {
  return Jet<T, N>(std::asin(f.a),
                   (T(1) / std::sqrt(T(1) - f.a * f.a)) * f.v);
}

template <typename T, int N>
inline Jet<T, N> acos(const Jet<T, N>& f) {
  return Jet<T, N>(std::acos(f.a),
                   (-T(1) / std::sqrt(T(1) - f.a * f.a)) * f.v);
}

template <typename T, int N>
inline Jet<T, N> atan(const Jet<T, N>& f) {
  return Jet<T, N>(std::atan(f.a), (T(1) / (T(1) + f.a * f.a)) * f.v);
}

template <typename T, int N>
inline Jet<T, N> atan2(const Jet<T, N>& g, const Jet<T, N>& f) {
  const T tmp = T(1) / (f.a * f.a + g.a * g.a);
  return Jet<T, N>(std::atan2(g.a, f.a), tmp * (-g.a * f.v + f.a * g.v));
}

template <typename T, int N>
inline Jet<T, N> exp(const Jet<T, N>& f) {
  const T tmp = std::exp(f.a);
  return Jet<T, N>(tmp, tmp * f.v);
}

template <typename T, int N>
inline Jet<T, N> log(const Jet<T, N>& f) {
  return Jet<T, N>(std::log(f.a), (T(1) / f.a) * f.v);
}

template <typename T, int N>
inline Jet<T, N> pow(const Jet<T, N>& f, const T& g) {
  const T tmp = std::pow(f.a, g - T(1));
  return Jet<T, N>(tmp * f.a, (g * tmp) * f.v);
}

template <typename T, int N>
inline Jet<T, N> pow(const Jet<T, N>& f, const Jet<T, N>& g) {
  if (f.a == T(0) && g.a > T(0)) {
    return Jet<T, N>(T(0));
  }
  const T tmp = std::pow(f.a, g.a);
  return Jet<T, N>(
      tmp, tmp * ((g.a / f.a) * f.v + std::log(f.a) * g.v));
}

template <typename T, int N>
inline Jet<T, N> hypot(const Jet<T, N>& x, const Jet<T, N>& y) {
  const T h = std::hypot(x.a, y.a);
  if (h == T(0)) return Jet<T, N>(T(0));
  return Jet<T, N>(h, (x.a / h) * x.v + (y.a / h) * y.v);
}

template <typename T, int N>
inline Jet<T, N> floor(const Jet<T, N>& f) {
  return Jet<T, N>(std::floor(f.a));
}

template <typename T, int N>
inline Jet<T, N> ceil(const Jet<T, N>& f) {
  return Jet<T, N>(std::ceil(f.a));
}

template <typename T, int N>
inline bool isfinite(const Jet<T, N>& f) {
  return std::isfinite(f.a) && f.v.allFinite();
}

template <typename T, int N>
inline bool isnan(const Jet<T, N>& f) {
  return std::isnan(f.a) || f.v.hasNaN();
}

template <typename T, int N>
inline bool isinf(const Jet<T, N>& f) {
  return std::isinf(f.a) || (!f.v.allFinite() && !f.v.hasNaN());
}

}  // namespace theia

namespace std {

template <typename T, int N>
struct numeric_limits<theia::Jet<T, N>> : numeric_limits<T> {
  static constexpr bool is_specialized = true;
  static theia::Jet<T, N> min() noexcept {
    return theia::Jet<T, N>(numeric_limits<T>::min());
  }
  static theia::Jet<T, N> lowest() noexcept {
    return theia::Jet<T, N>(numeric_limits<T>::lowest());
  }
  static theia::Jet<T, N> max() noexcept {
    return theia::Jet<T, N>(numeric_limits<T>::max());
  }
  static theia::Jet<T, N> epsilon() noexcept {
    return theia::Jet<T, N>(numeric_limits<T>::epsilon());
  }
  static theia::Jet<T, N> infinity() noexcept {
    return theia::Jet<T, N>(numeric_limits<T>::infinity());
  }
  static theia::Jet<T, N> quiet_NaN() noexcept {
    return theia::Jet<T, N>(numeric_limits<T>::quiet_NaN());
  }
};

}  // namespace std

namespace Eigen {

template <typename T, int N>
struct NumTraits<theia::Jet<T, N>> : GenericNumTraits<T> {
  using Real = theia::Jet<T, N>;
  using NonInteger = theia::Jet<T, N>;
  using Nested = theia::Jet<T, N>;
  using Literal = T;
  enum {
    IsComplex = 0,
    IsInteger = 0,
    IsSigned = 1,
    RequireInitialization = 1,
    ReadCost = 1,
    AddCost = 1,
    MulCost = 1,
  };
  static inline Real epsilon() {
    return Real(NumTraits<T>::epsilon());
  }
  static inline Real dummy_precision() {
    return Real(NumTraits<T>::dummy_precision());
  }
};

template <typename T, int N, typename BinaryOp>
struct ScalarBinaryOpTraits<theia::Jet<T, N>, T, BinaryOp> {
  using ReturnType = theia::Jet<T, N>;
};

template <typename T, int N, typename BinaryOp>
struct ScalarBinaryOpTraits<T, theia::Jet<T, N>, BinaryOp> {
  using ReturnType = theia::Jet<T, N>;
};

}  // namespace Eigen

#endif  // THEIA_MATH_JET_H_
