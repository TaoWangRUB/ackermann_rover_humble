#include "course_map/course_map_filter.hpp"

#include <cmath>

namespace course_map
{

namespace
{

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

void mul(const double A[9], const double B[9], double C[9])
{
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    }
  }
}

void transpose(const double A[9], double T[9])
{
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      T[3 * j + i] = A[3 * i + j];
    }
  }
}

bool inverse3m(const double m[9], double out[9])
{
  const double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], k = m[8];
  const double A = e * k - f * h, B = -(d * k - f * g), C = d * h - e * g;
  const double det = a * A + b * B + c * C;
  if (!std::isfinite(det) || std::abs(det) < 1e-300) {
    return false;
  }
  const double inv = 1.0 / det;
  out[0] = A * inv;
  out[1] = -(b * k - c * h) * inv;
  out[2] = (b * f - c * e) * inv;
  out[3] = B * inv;
  out[4] = (a * k - c * g) * inv;
  out[5] = -(a * f - c * d) * inv;
  out[6] = C * inv;
  out[7] = -(a * h - b * g) * inv;
  out[8] = (a * e - b * d) * inv;
  return true;
}

double log_det(const double m[9])
{
  const double det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
    m[2] * (m[3] * m[7] - m[4] * m[6]);
  return det > 0.0 ? std::log(det) : -1e300;
}

}  // namespace

Transform2 compose(const Transform2 & a, const Transform2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.yaw + b.yaw)};
}

Transform2 inverse(const Transform2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {-(c * a.x + s * a.y), -(-s * a.x + c * a.y), wrap(-a.yaw)};
}

void CourseMapFilter::init(const Transform2 & fit, const Mat3 & R, double t)
{
  x_ = fit;
  x_.yaw = wrap(x_.yaw);
  P_ = R;
  t_ = t;
  initialised_ = true;
}

void CourseMapFilter::predict(double t)
{
  if (!initialised_) {
    return;
  }
  const double dt = t - t_;
  if (dt > 0.0) {
    P_[0] += options_.q_xy * dt;
    P_[4] += options_.q_xy * dt;
    P_[8] += options_.q_yaw * dt;
    t_ = t;
  }
}

void CourseMapFilter::predict_motion(const Transform2 & q, double distance_m)
{
  if (!initialised_ || !(distance_m > 0.0)) {
    return;
  }
  // The rover in the course frame through T.
  const double c = std::cos(x_.yaw), s = std::sin(x_.yaw);
  const double rx = c * q.x - s * q.y, ry = s * q.x + c * q.y;   // rover - T origin
  const double h = x_.yaw + q.yaw;                                // rover heading
  const double ch = std::cos(h), sh = std::sin(h);
  const double qa = options_.q_along_per_m * distance_m;
  const double qc = options_.q_across_per_m * distance_m;
  const double qy = options_.q_yaw_per_m * distance_m;
  // Position error of the odometry at the rover, along / across its heading:
  // T moves by the same amount in the course frame.
  const double Pxx = ch * ch * qa + sh * sh * qc;
  const double Pyy = sh * sh * qa + ch * ch * qc;
  const double Pxy = ch * sh * (qa - qc);
  // Heading error d at the rover: T turns about the rover by -d,
  // G = (-ry, rx, -1) (keeps the rover's course position).
  const double G[3] = {-ry, rx, -1.0};
  double Q[9] = {Pxx, Pxy, 0, Pxy, Pyy, 0, 0, 0, 0};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      Q[3 * i + j] += qy * G[i] * G[j];
    }
  }
  for (int i = 0; i < 9; ++i) {
    P_[static_cast<std::size_t>(i)] += Q[i];
  }
}

void CourseMapFilter::update(const double innov[3], const double H[9], const Mat3 & R)
{
  // S = H P H^T + R, K = P H^T S^-1, x += K y, P = (I - K H) P (I - K H)^T + K R K^T
  double Ht[9], PHt[9], S[9], Si[9], K[9];
  transpose(H, Ht);
  mul(P_.data(), Ht, PHt);
  mul(H, PHt, S);
  for (int i = 0; i < 9; ++i) {
    S[i] += R[static_cast<std::size_t>(i)];
  }
  if (!inverse3m(S, Si)) {
    return;
  }
  mul(PHt, Si, K);
  x_.x += K[0] * innov[0] + K[1] * innov[1] + K[2] * innov[2];
  x_.y += K[3] * innov[0] + K[4] * innov[1] + K[5] * innov[2];
  x_.yaw = wrap(x_.yaw + K[6] * innov[0] + K[7] * innov[1] + K[8] * innov[2]);
  double KH[9], IKH[9], IKHt[9], A[9], B[9], Kt[9], KR[9], C[9];
  mul(K, H, KH);
  for (int i = 0; i < 9; ++i) {
    IKH[i] = (i % 4 == 0 ? 1.0 : 0.0) - KH[i];
  }
  transpose(IKH, IKHt);
  mul(IKH, P_.data(), A);
  mul(A, IKHt, B);
  transpose(K, Kt);
  mul(K, R.data(), KR);
  mul(KR, Kt, C);
  for (int i = 0; i < 9; ++i) {
    P_[static_cast<std::size_t>(i)] = B[i] + C[i];
  }
  // keep it symmetric
  P_[1] = P_[3] = 0.5 * (P_[1] + P_[3]);
  P_[2] = P_[6] = 0.5 * (P_[2] + P_[6]);
  P_[5] = P_[7] = 0.5 * (P_[5] + P_[7]);
}

double CourseMapFilter::update_fit(const Transform2 & z, const Mat3 & R, double t)
{
  if (!initialised_) {
    init(z, R, t);
    return 0.0;
  }
  predict(t);
  // Covariance intersection: P' = (w P^-1 + (1 - w) R^-1)^-1 with w in [0, 1]
  // chosen for the smallest det P' (-log det is convex in w: golden section).
  double Pi[9], Ri[9];
  if (!inverse3m(P_.data(), Pi) || !inverse3m(R.data(), Ri)) {
    return 1.0;
  }
  auto info = [&](double w, double out[9]) {
      for (int i = 0; i < 9; ++i) {
        out[i] = w * Pi[i] + (1.0 - w) * Ri[i];
      }
    };
  auto cost = [&](double w) {
      double I[9];
      info(w, I);
      return -log_det(I);
    };
  const double g = 0.5 * (std::sqrt(5.0) - 1.0);
  double a = 0.0, b = 1.0;
  double c = b - g * (b - a), d = a + g * (b - a);
  double fc = cost(c), fd = cost(d);
  for (int k = 0; k < 40; ++k) {
    if (fc < fd) {
      b = d;
      d = c;
      fd = fc;
      c = b - g * (b - a);
      fc = cost(c);
    } else {
      a = c;
      c = d;
      fc = fd;
      d = a + g * (b - a);
      fd = cost(d);
    }
  }
  double w = 0.5 * (a + b);
  // The ends are often the optimum (R inside P: w = 0; P inside R: w = 1).
  if (cost(0.0) <= cost(w)) {
    w = 0.0;
  }
  if (cost(1.0) <= cost(w)) {
    w = 1.0;
  }
  if (w >= 1.0) {
    return 1.0;
  }
  double I[9], Pn[9];
  info(w, I);
  if (!inverse3m(I, Pn)) {
    return 1.0;
  }
  // x' = P' (w P^-1 x + (1 - w) R^-1 z) = x + P' (1 - w) R^-1 (z - x)
  const double y[3] = {z.x - x_.x, z.y - x_.y, wrap(z.yaw - x_.yaw)};
  double Ry[3];
  for (int i = 0; i < 3; ++i) {
    Ry[i] = (1.0 - w) * (Ri[3 * i] * y[0] + Ri[3 * i + 1] * y[1] + Ri[3 * i + 2] * y[2]);
  }
  x_.x += Pn[0] * Ry[0] + Pn[1] * Ry[1] + Pn[2] * Ry[2];
  x_.y += Pn[3] * Ry[0] + Pn[4] * Ry[1] + Pn[5] * Ry[2];
  x_.yaw = wrap(x_.yaw + Pn[6] * Ry[0] + Pn[7] * Ry[1] + Pn[8] * Ry[2]);
  for (int i = 0; i < 9; ++i) {
    P_[static_cast<std::size_t>(i)] = Pn[i];
  }
  P_[1] = P_[3] = 0.5 * (P_[1] + P_[3]);
  P_[2] = P_[6] = 0.5 * (P_[2] + P_[6]);
  P_[5] = P_[7] = 0.5 * (P_[5] + P_[7]);
  return w;
}

LaneUpdate CourseMapFilter::update_lane(
  const Transform2 & z, const Mat3 & Rz, const Transform2 & q, double t)
{
  LaneUpdate out;
  if (!initialised_) {
    return out;
  }
  predict(t);
  // h(T): base_link in the course frame through T.
  const double c = std::cos(x_.yaw), s = std::sin(x_.yaw);
  const double px = x_.x + c * q.x - s * q.y;
  const double py = x_.y + s * q.x + c * q.y;
  const double pyaw = wrap(x_.yaw + q.yaw);
  out.innovation[0] = z.x - px;
  out.innovation[1] = z.y - py;
  out.innovation[2] = wrap(z.yaw - pyaw);
  // dh/dT: the yaw of T swings base_link about the ref origin.
  const double H[9] = {1, 0, -(py - x_.y), 0, 1, (px - x_.x), 0, 0, 1};
  double Ht[9], PHt[9], S[9], Si[9];
  transpose(H, Ht);
  mul(P_.data(), Ht, PHt);
  mul(H, PHt, S);
  for (int i = 0; i < 9; ++i) {
    S[i] += Rz[static_cast<std::size_t>(i)];
  }
  if (!inverse3m(S, Si)) {
    return out;
  }
  const double * y = out.innovation;
  double m2 = 0.0;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      m2 += y[i] * Si[3 * i + j] * y[j];
    }
  }
  out.mahalanobis2 = m2;
  if (!(m2 <= options_.gate_chi2)) {
    return out;
  }
  update(out.innovation, H, Rz);
  out.accepted = true;
  return out;
}

}  // namespace course_map
