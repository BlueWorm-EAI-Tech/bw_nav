// SPDX-License-Identifier: Apache-2.0
#include "minco_trajectory.hpp"

#include "esdf_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

#include <Eigen/Cholesky>

namespace bw_minco_navigation
{
namespace
{
using Point = Eigen::Vector2d;
using Block = Eigen::Matrix2d;
using Points = std::vector<Point>;

template<std::size_t N>
using Controls = std::array<Point, N>;

constexpr std::size_t max_guide_points = 12000;
constexpr std::size_t max_segments = 96;
constexpr double max_route_length = 36.0;
// Reject frames so large that restoring global coordinates could lose the
// micrometer-scale waypoint resolution or the geometric verification margin.
constexpr double max_map_coordinate = 1e9;
constexpr double max_duration = 600.0;
constexpr double duplicate_distance = 1e-6;
constexpr double simplify_distance = 0.015;
constexpr double corridor_radius = 0.16;
constexpr double limit_margin = 1.001;

bool positive(double x)
{
  return std::isfinite(x) && x > 0.0;
}

double cross(const Point & a, const Point & b)
{
  return a.x() * b.y() - a.y() * b.x();
}

double segmentDistance(const Point & p, const Point & a, const Point & b)
{
  const Point chord = b - a;
  const double u = std::clamp((p - a).dot(chord) / chord.squaredNorm(), 0.0, 1.0);
  return (p - a - u * chord).norm();
}

Points simplify(const Points & guide)
{
  if (guide.size() < 2 || guide.size() > max_guide_points) {
    throw std::invalid_argument("MINCO guide has invalid size");
  }
  for (const auto & p : guide) {
    if (!p.allFinite() || p.cwiseAbs().maxCoeff() > max_map_coordinate) {
      throw std::invalid_argument("MINCO guide has invalid coordinates");
    }
  }
  Points clean{Point::Zero()};
  clean.reserve(guide.size());
  double length = 0.0;
  bool pending_endpoint = false;
  for (std::size_t i = 1; i < guide.size(); ++i) {
    const Point p = guide[i] - guide.front();
    const double edge = (guide[i] - guide[i - 1]).norm();
    length += edge;
    if (!p.allFinite() || !std::isfinite(length) || length > max_route_length) {
      throw std::invalid_argument("MINCO guide is non-finite or exceeds the route budget");
    }
    pending_endpoint = (p - clean.back()).norm() <= duplicate_distance;
    if (!pending_endpoint) {
      clean.push_back(p);
    }
  }
  if (clean.size() < 2) {
    throw std::invalid_argument("MINCO guide has no distinct waypoints");
  }
  if (pending_endpoint) {
    const Point end = guide.back() - guide.front();
    if ((end - clean[clean.size() - 2]).norm() > duplicate_distance) {
      clean.back() = end;
    } else {
      throw std::invalid_argument("MINCO guide ends with a degenerate reversal");
    }
  }

  // Bounded Ramer-Douglas-Peucker with an additional order test. In each accepted span,
  // every original edge lies within the chord capsule; continuity of projection also
  // ensures the chord is close to the original route, not a bypass of a switchback.
  Points result{clean.front()};
  std::vector<std::pair<std::size_t, std::size_t>> pending{{0, clean.size() - 1}};
  while (!pending.empty()) {
    const auto [first, last] = pending.back();
    pending.pop_back();
    std::size_t split = first;
    if (last > first + 1) {
      const auto & a = clean[first];
      const auto & b = clean[last];
      const Point chord = b - a;
      const double length = chord.norm();
      if (length <= duplicate_distance) {
        split = first + (last - first) / 2;
      } else {
        double farthest = simplify_distance;
        for (std::size_t i = first + 1; i < last; ++i) {
          const double d = segmentDistance(clean[i], a, b);
          if (d > farthest) {
            farthest = d;
            split = i;
          }
        }
        // Avoid sweeping back along an almost collinear route. Retain the
        // farthest split if one was found above, otherwise split at the reversal.
        if (split == first) {
          for (std::size_t i = first; i < last; ++i) {
            if ((clean[i + 1] - clean[i]).dot(chord) < -duplicate_distance * length) {
              split = std::clamp(i, first + 1, last - 1);
              break;
            }
          }
        }
      }
    }
    if (split == first) {
      result.push_back(clean[last]);
    } else {
      pending.emplace_back(split, last);
      pending.emplace_back(first, split);
    }
    if (pending.size() + result.size() > max_segments + 1) {
      throw std::invalid_argument("MINCO guide exceeds the waypoint budget");
    }
  }
  return result;
}

struct Knots
{
  Points points;
  Points adjustment;
  std::vector<std::size_t> edge;
};

Knots makeKnots(const Points & path, bool shoulders, bool refine)
{
  Points adjust(path.size(), Point::Zero());
  std::vector<double> shoulder(path.size(), 0.0);
  for (std::size_t i = 1; i + 1 < path.size(); ++i) {
    const Point left = path[i] - path[i - 1];
    const Point right = path[i + 1] - path[i];
    const double a = left.norm();
    const double b = right.norm();
    const Point in = left / a;
    const Point out = right / b;
    adjust[i] = std::min({0.10, 0.28 * a, 0.28 * b}) * (out - in);
    if (shoulders && in.dot(out) < 0.94) {
      shoulder[i] = 1.0;
    }
  }
  Knots result{{path.front()}, {Point::Zero()}, {}};
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const Point delta = path[i + 1] - path[i];
    const double length = delta.norm();
    if (length < duplicate_distance) {
      throw std::runtime_error("MINCO simplification produced a degenerate span");
    }
    auto add = [&](const Point & p, const Point & a) {
        result.points.push_back(p);
        result.adjustment.push_back(a);
        result.edge.push_back(i);
      };
    // Keep interior freedom even on a straight guide, where corner rounding has no
    // direction. Retain a small number of additional anchors within the existing cap.
    if (refine && !shoulder[i] && !shoulder[i + 1] && length >= 0.14) {
      const auto spans = std::max(2, static_cast<int>(std::ceil(length / 0.65)));
      if (result.edge.size() + path.size() - i - 1 + spans - 1 <= max_segments) {
        for (int j = 1; j < spans; ++j) {
          add(path[i] + (static_cast<double>(j) / spans) * delta, Point::Zero());
        }
      }
    }
    if (shoulder[i] && length >= 0.21) {
      add(path[i] + delta * std::min(0.26, 0.19 / length), Point::Zero());
    }
    if (shoulder[i + 1] && length >= 0.21) {
      add(path[i + 1] - delta * std::min(0.26, 0.19 / length), Point::Zero());
    }
    add(path[i + 1], adjust[i + 1]);
  }
  return result;
}

struct Piece
{
  Controls<6> p;
  Controls<5> v;
  Controls<4> a;
  Controls<3> j;
  Controls<5> tangent;
  int tangent_size;
};

template<std::size_t N>
Controls<N - 1> derivative(const Controls<N> & b)
{
  Controls<N - 1> d;
  for (std::size_t i = 0; i < N - 1; ++i) {
    d[i] = static_cast<double>(N - 1) * (b[i + 1] - b[i]);
  }
  return d;
}

// The exact unit-time quadratic form for integral |p'''|² in the local
// Hermite data (p0, T*v0, T²*a0, p1, T*v1, T²*a1).
const auto jerkForm = (Eigen::Matrix<double, 6, 6>() <<
  720, 360, 60, -720, 360, -60,
  360, 192, 36, -360, 168, -24,
  60, 36, 9, -60, 24, -3,
  -720, -360, -60, 720, -360, 60,
  360, 168, 24, -360, 192, -36,
  -60, -24, -3, 60, -36, 9).finished();

// Shared interior V/A are the solution to A*va = rhs(P,T). A is symmetric;
// use the same equilibrated block solve for both the forward and adjoint passes.
struct KnotSystem
{
  explicit KnotSystem(const std::vector<double> & dt)
  : diagonal(dt.size() - 1, Block::Zero()), lower(diagonal.size(), Block::Zero())
  {
    for (std::size_t i = 0; i < dt.size(); ++i) {
      const double t = dt[i];
      const double q = 1.0 / (t * t * t * t * t);
      const Block scale = Point(t, t * t).asDiagonal();
      if (i > 0) {
        diagonal[i - 1] += q * scale * jerkForm.block<2, 2>(1, 1) * scale;
      }
      if (i < diagonal.size()) {
        diagonal[i] += q * scale * jerkForm.block<2, 2>(4, 4) * scale;
      }
      if (i > 0 && i < diagonal.size()) {
        lower[i] = q * scale * jerkForm.block<2, 2>(4, 1) * scale;
      }
    }
  }

  bool solve(std::vector<Block> rhs, std::vector<Block> & va) const
  {
    auto diag = diagonal;
    auto cross_blocks = lower;
    const std::size_t m = diag.size();
    std::vector<Point> jacobi;
    jacobi.reserve(m);
    for (std::size_t i = 0; i < m; ++i) {
      jacobi.push_back(diag[i].diagonal().array().sqrt().inverse());
      diag[i] = (jacobi[i].asDiagonal() * diag[i] * jacobi[i].asDiagonal()).eval();
      rhs[i] = (jacobi[i].asDiagonal() * rhs[i]).eval();
      if (i > 0) {
        cross_blocks[i] = (jacobi[i].asDiagonal() * cross_blocks[i] *
          jacobi[i - 1].asDiagonal()).eval();
      }
    }
    std::vector<Block> coupling(m, Block::Zero());
    for (std::size_t i = 0; i < m; ++i) {
      if (i > 0) {
        diag[i].noalias() -= cross_blocks[i] * coupling[i - 1];
        rhs[i].noalias() -= cross_blocks[i] * rhs[i - 1];
      }
      const Eigen::LLT<Block> factor(diag[i]);
      if (factor.info() != Eigen::Success) {
        return false;
      }
      rhs[i] = factor.solve(rhs[i]).eval();
      if (i + 1 < m) {
        coupling[i] = factor.solve(cross_blocks[i + 1].transpose());
      }
    }
    va.assign(m + 2, Block::Zero());
    for (std::size_t i = m; i-- > 0;) {
      if (i + 1 < m) {
        rhs[i].noalias() -= coupling[i] * rhs[i + 1];
      }
      va[i + 1] = jacobi[i].asDiagonal() * rhs[i];
      if (!va[i + 1].allFinite()) {
        return false;
      }
    }
    return true;
  }

  std::vector<Block> diagonal, lower;
};

// Columns of d(rhs)/d(P[i+1]-P[i]), from stationarity of integrated jerk.
Block rhsByChord(double t)
{
  const double q = 1.0 / (t * t * t * t * t);
  const Block scale = Point(t, t * t).asDiagonal();
  Block blocks;
  blocks.col(0) = -q * scale * jerkForm.block<2, 1>(1, 3);
  blocks.col(1) = -q * scale * jerkForm.block<2, 1>(4, 3);
  return blocks;
}

bool solve(const Points & p, const std::vector<double> & dt, std::vector<Piece> & pieces)
{
  const std::size_t n = dt.size();
  std::vector<Block> rhs(n - 1, Block::Zero());
  for (std::size_t i = 0; i < n; ++i) {
    const auto blocks = rhsByChord(dt[i]);
    const Point d = p[i + 1] - p[i];
    if (i > 0) {
      rhs[i - 1].noalias() += blocks.col(0) * d.transpose();
    }
    if (i + 1 < n) {
      rhs[i].noalias() += blocks.col(1) * d.transpose();
    }
  }
  std::vector<Block> va;
  if (!KnotSystem(dt).solve(std::move(rhs), va)) {
    return false;
  }
  pieces.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    auto & b = pieces[i];
    const double t = dt[i];
    const Point d = p[i + 1] - p[i];
    // Bézier controls relative to the first knot; v/a/j here are w.r.t. unit time.
    b.v[0] = t * va[i].row(0).transpose();
    b.v[1] = b.v[0] + 0.25 * t * t * va[i].row(1).transpose();
    b.v[4] = t * va[i + 1].row(0).transpose();
    b.v[3] = b.v[4] - 0.25 * t * t * va[i + 1].row(1).transpose();
    b.v[2] = 5.0 * d - b.v[0] - b.v[1] - b.v[3] - b.v[4];
    b.p = {Point::Zero(), b.v[0] / 5.0, (b.v[0] + b.v[1]) / 5.0,
      d - (b.v[4] + b.v[3]) / 5.0, d - b.v[4] / 5.0, d};
    b.a = derivative(b.v);
    b.j = derivative(b.a);
    b.tangent = b.v;
    b.tangent_size = 5;
    // Remove exactly the known scalar factors u² and/or (1-u)² from velocity.
    // Unlike flooring |v| in the denominator this bounds the true endpoint yaw rate.
    if (i == 0) {
      for (int f = 0; f < 2; ++f) {
        const int degree = --b.tangent_size;
        for (int k = 0; k < degree; ++k) {
          b.tangent[k] = b.tangent[k + 1] * (static_cast<double>(degree) / (k + 1));
        }
      }
    }
    if (i + 1 == n) {
      for (int f = 0; f < 2; ++f) {
        const int degree = --b.tangent_size;
        for (int k = 0; k < degree; ++k) {
          b.tangent[k] *= static_cast<double>(degree) / (degree - k);
        }
      }
    }
  }
  return true;
}

template<std::size_t N>
Point evaluate(Controls<N> b, double u, int size = N)
{
  for (int n = size; n > 1; --n) {
    for (int k = 0; k < n - 1; ++k) {
      b[k] = (1.0 - u) * b[k] + u * b[k + 1];
    }
  }
  return b[0];
}

template<std::size_t N>
std::pair<Controls<N>, Controls<N>> bisect(Controls<N> b, int size = N)
{
  // Initialize unused controls too, for the lower-degree endpoint tangent polynomials.
  auto left = b;
  auto right = b;
  for (int n = size, i = 0; n > 1; --n, ++i) {
    for (int k = 0; k < n - 1; ++k) {
      b[k] = 0.5 * (b[k] + b[k + 1]);
    }
    left[i + 1] = b[0];
    right[n - 2] = b[n - 2];
  }
  return {left, right};
}

// The Bézier velocity control points bound speed on the whole segment.
template<std::size_t N, std::size_t V>
bool esdfSegmentClear(const Controls<N> & position, const Controls<V> & velocity,
  const Point & start, const EsdfGrid & field, double dt, double velocity_scale,
  double from, double to, double min_clearance)
{
  double vmax = 0.0;
  for (const auto & v : velocity) {
    vmax = std::max(vmax, v.norm() * velocity_scale);
  }
  const double count = std::ceil((to - from) * dt * std::max(20.0, vmax / field.resolution()));
  if (!std::isfinite(count) || count < 0.0 || count > 50000.0) {
    return false;
  }
  const int intervals = std::max(1, static_cast<int>(count));
  for (int i = 0; i <= intervals; ++i) {
    const double u = from + (to - from) * i / intervals;
    const auto q = field.query(start + evaluate(position, u));
    if (!q) {
      // 滚动 ESDF 只覆盖当前有效域; 域外路段不截断引导, 仍由局部代价图
      // 足迹与运动弧守卫在每周期控制中检查.
      continue;
    }
    if (!(q->distance > min_clearance)) {
      return false;
    }
  }
  return true;
}

// Smoothed L1 hinge: zero on the safe side, quartic over the transition,
// linear beyond it. The pair holds cost and d(cost)/d(violation).
std::pair<double, double> marginHinge(double x)
{
  constexpr double mu = 0.05;
  if (x <= 0.0) {
    return {0.0, 0.0};
  }
  if (x >= mu) {
    return {x - 0.5 * mu, 1.0};
  }
  const double r = x / mu;
  return {x * r * r * (1.0 - 0.5 * r), r * r * (3.0 - 2.0 * r)};
}

bool esdfObjective(const EsdfGrid & field, const EsdfPenalty & penalty, const Points & p,
  const std::vector<double> & dt, const Point & origin, const std::vector<Piece> & pieces,
  double & cost, Points * gradient)
{
  const auto n = dt.size();
  cost = 0.0;
  std::vector<Block> adj_rhs;
  if (gradient) {
    gradient->assign(n + 1, Point::Zero());
    adj_rhs.assign(n - 1, Block::Zero());
  }
  for (std::size_t i = 0; i < n; ++i) {
    const auto & piece = pieces[i];
    const double t = dt[i];
    // Fixed normalized-time quadrature makes the objective differentiable within each
    // grid stencil. Distance clearance is validated independently below.
    constexpr int nodes = 32;
    for (int j = 0; j <= nodes; ++j) {
      const double u = static_cast<double>(j) / nodes;
      const auto q = field.query(origin + p[i] + evaluate(piece.p, u));
      if (!q) {
        // 当前滚动 ESDF 域外没有距离/梯度; 跳过该采样点, 不用域外数据伪造惩罚.
        continue;
      }
      const auto [hinge, slope] = marginHinge(penalty.margin - q->distance);
      const double w = penalty.weight * t * (j == 0 || j == nodes ? 0.5 : 1.0) / nodes;
      cost += w * hinge;
      if (!gradient || slope == 0.0) {
        continue;
      }
      const double a = 1.0 - u, a2 = a * a, u2 = u * u;
      const double b1 = 5.0 * u * a2 * a2, b2 = 10.0 * u2 * a2 * a;
      const double b3 = 10.0 * u2 * u * a2, b4 = 5.0 * u2 * u2 * a;
      const double r = b3 + b4 + u2 * u2 * u;
      const Point gp = -w * slope * q->gradient;
      // dL/d(Bézier controls) = Bernstein weights * gp. Compose the linear
      // Hermite-to-Bézier conversion, using the actual shared knot V/A.
      (*gradient)[i] += (1.0 - r) * gp;
      (*gradient)[i + 1] += r * gp;
      if (i > 0) {
        adj_rhs[i - 1].row(0) += (t * (b1 + 2.0 * b2) / 5.0) * gp.transpose();
        adj_rhs[i - 1].row(1) += (t * t * b2 / 20.0) * gp.transpose();
      }
      if (i + 1 < n) {
        adj_rhs[i].row(0) -= (t * (b4 + 2.0 * b3) / 5.0) * gp.transpose();
        adj_rhs[i].row(1) += (t * t * b3 / 20.0) * gp.transpose();
      }
    }
  }
  if (gradient) {
    std::vector<Block> adj;
    if (!KnotSystem(dt).solve(std::move(adj_rhs), adj)) {
      return false;
    }
    for (std::size_t i = 0; i < n; ++i) {
      const Block blocks = rhsByChord(dt[i]);
      const Point g = adj[i].transpose() * blocks.col(0) + adj[i + 1].transpose() * blocks.col(1);
      (*gradient)[i] -= g;
      (*gradient)[i + 1] += g;
    }
  }
  return std::isfinite(cost);
}

bool insideCorridor(const Controls<6> & b, const Point & a, const Point & end, int depth)
{
  // The capsule is convex. Subdivision proves the entire curve stays inside it,
  // including between controller samples; exhausting the test budget rejects the fit.
  auto inside = [&](const Point & p) {
      return segmentDistance(p, a, end) <= corridor_radius;
    };
  if (std::all_of(b.begin(), b.end(), inside)) {
    return true;
  }
  if (depth == 0 || !inside(b.front()) || !inside(b.back())) {
    return false;
  }
  const auto [left, right] = bisect(b);
  return insideCorridor(left, a, end, depth - 1) && insideCorridor(right, a, end, depth - 1);
}

template<std::size_t N>
double normBound(const Controls<N> & b, int depth)
{
  if (depth == 0) {
    double upper = 0.0;
    for (const auto & p : b) {
      upper = std::max(upper, p.norm());
    }
    return upper;
  }
  const auto [left, right] = bisect(b);
  return std::max(normBound(left, depth - 1), normBound(right, depth - 1));
}

// Multiply Bernstein polynomials for cross(q,q') and dot(q,q) in the same
// degree (elevate q' first). The common binomial divisor in each coefficient
// cancels in their ratio. With positive denominator coefficients, the true
// ratio is a convex combination of coefficient ratios, and q is never zero.
double yawBound(const Controls<5> & q, int size, double width, double target, int depth)
{
  if (size == 1) {
    return q.front().squaredNorm() > 0.0 ? 0.0 : std::numeric_limits<double>::infinity();
  }
  constexpr int binomial[5][5] = {{1}, {1, 1}, {1, 2, 1}, {1, 3, 3, 1}, {1, 4, 6, 4, 1}};
  const int degree = size - 1;
  auto d = q;
  for (int i = 0; i < size; ++i) {
    d[i].setZero();
    if (i > 0) {
      d[i] += i * (q[i] - q[i - 1]);
    }
    if (i < degree) {
      d[i] += (degree - i) * (q[i + 1] - q[i]);
    }
    d[i] /= width;
  }
  std::array<double, 9> numerator{};
  std::array<double, 9> denominator{};
  for (int i = 0; i < size; ++i) {
    for (int j = 0; j < size; ++j) {
      const double weight = binomial[degree][i] * binomial[degree][j];
      numerator[i + j] += weight * cross(q[i], d[j]);
      denominator[i + j] += weight * q[i].dot(q[j]);
    }
  }
  double upper = 0.0;
  for (int k = 0; k <= 2 * degree; ++k) {
    if (!(denominator[k] > 1e-22)) {
      upper = std::numeric_limits<double>::infinity();
      break;
    }
    upper = std::max(upper, std::abs(numerator[k]) / denominator[k]);
  }
  if (depth == 0 || upper <= target || (width <= 0.0625 && std::isfinite(upper))) {
    return upper;
  }
  const auto [left, right] = bisect(q, size);
  const double l = yawBound(left, size, width * 0.5, target, depth - 1);
  if (!std::isfinite(l)) {
    return l;
  }
  return std::min(upper, std::max(l, yawBound(right, size, width * 0.5, target, depth - 1)));
}

struct Candidate
{
  double cost = std::numeric_limits<double>::infinity();
  Points points;
  std::vector<double> time;
  std::vector<Piece> pieces;
};

Candidate seed(
  const Knots & knots, double rounding, double timing, double cruise)
{
  Candidate c;
  const std::size_t n = knots.edge.size();
  if (n > max_segments) {
    return {};
  }
  c.points = knots.points;
  for (std::size_t i = 1; i < n; ++i) {
    c.points[i] += rounding * knots.adjustment[i];
  }
  c.time.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    const double d = (c.points[i + 1] - c.points[i]).norm();
    if (!(d > duplicate_distance)) {
      return {};
    }
    // Positive reduced time family: vary the allocation between proportional and
    // square-root distance; dilation below then enforces the continuous limits.
    c.time[i] = std::max(0.04, std::pow(d / 0.35, timing) * 0.35 / cruise);
    if (i == 0 || i + 1 == n) {
      c.time[i] *= 1.45;
    }
    if (!std::isfinite(c.time[i]) || c.time[i] > max_duration) {
      return {};
    }
  }
  if (!solve(c.points, c.time, c.pieces)) {
    return {};
  }
  return c;
}

bool certify(Candidate & c, const Points & path, const Knots & knots, double max_speed,
  double max_accel, double max_yaw_rate)
{
  const auto n = c.pieces.size();
  if (n == 0 || n != knots.edge.size()) {
    return false;
  }
  double tracking_cost = 0.0;
  for (std::size_t i = 1; i < n; ++i) {
    tracking_cost += (c.points[i] - knots.points[i]).squaredNorm();
  }
  double dilation = 1.0;
  double cost_time = 0.0;
  double jerk = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const auto & b = c.pieces[i];
    const auto edge = knots.edge[i];
    if (!insideCorridor(b.p, path[edge] - c.points[i], path[edge + 1] - c.points[i], 6)) {
      return false;
    }
    const double t = c.time[i];
    const double speed_ratio = normBound(b.v, 3) / t / max_speed;
    const double accel_ratio = normBound(b.a, 3) / (t * t) / max_accel;
    const double yaw_ratio = yawBound(
      b.tangent, b.tangent_size, 1.0, t * max_yaw_rate / limit_margin, 9) / t / max_yaw_rate;
    if (!std::isfinite(speed_ratio) || !std::isfinite(accel_ratio) || !std::isfinite(yaw_ratio)) {
      return false;
    }
    dilation = std::max({dilation, limit_margin * speed_ratio, std::sqrt(limit_margin * accel_ratio),
        limit_margin * yaw_ratio});
    cost_time += t;
    if (cost_time * dilation > max_duration) {
      return false;
    }
    // Three-point Gauss-Legendre integrates squared quadratic jerk exactly.
    constexpr double gauss_offset = 0.38729833462074168852;
    jerk += ((5.0 / 18.0) * (evaluate(b.j, 0.5 - gauss_offset).squaredNorm() +
      evaluate(b.j, 0.5 + gauss_offset).squaredNorm()) +
      (4.0 / 9.0) * evaluate(b.j, 0.5).squaredNorm()) / (t * t * t * t * t);
  }
  c.cost = cost_time * dilation + 0.035 * jerk / std::pow(dilation, 5) + 9.0 * tracking_cost;
  for (auto & t : c.time) {
    t *= dilation;
  }
  return std::isfinite(c.cost);
}

bool fieldClear(const Candidate & c, const Point & origin, const EsdfGrid & field,
  double min_clearance)
{
  for (std::size_t i = 0; i < c.pieces.size(); ++i) {
    const auto & p = c.pieces[i];
    const double dt = c.time[i];
    if (!esdfSegmentClear(p.p, p.v, origin + c.points[i], field, dt, 1.0 / dt,
      0.0, 1.0, min_clearance))
    {
      return false;
    }
  }
  return true;
}

// Refine knot coordinates at fixed seed segment times. Timing allocation and the
// final dynamic-limit dilation remain the original outer controls. At fixed T,
// duration is constant, and the jerk gradient follows the envelope theorem: V/A
// solve stationarity exactly, so their chain term vanishes for integrated jerk.
bool refinementCost(const Candidate & c, const Knots & knots, const Point & origin,
  const EsdfGrid & field, const EsdfPenalty & penalty, double & cost, Points & g)
{
  if (!esdfObjective(field, penalty, c.points, c.time, origin, c.pieces, cost, &g)) {
    return false;
  }
  for (std::size_t i = 0; i < c.pieces.size(); ++i) {
    const auto & p = c.pieces[i];
    const double scale = 0.035 / std::pow(c.time[i], 5);
    Eigen::Matrix<double, 6, 2> data;
    data.row(0).setZero();
    data.row(1) = p.v.front().transpose();
    data.row(2) = p.a.front().transpose();
    data.row(3) = p.p.back().transpose();
    data.row(4) = p.v.back().transpose();
    data.row(5) = p.a.back().transpose();
    const auto q = (jerkForm * data).eval();
    cost += scale * data.cwiseProduct(q).sum();
    const Point chord_gradient = 2.0 * scale * q.row(3).transpose();
    g[i] -= chord_gradient;
    g[i + 1] += chord_gradient;
  }
  for (std::size_t i = 1; i + 1 < c.points.size(); ++i) {
    const Point delta = c.points[i] - knots.points[i];
    cost += 9.0 * delta.squaredNorm();
    g[i] += 18.0 * delta;
  }
  return std::isfinite(cost);
}

void retain(Candidate c, const Point & origin, const EsdfGrid & field,
  const EsdfPenalty & penalty, Candidate & best)
{
  double esdf_cost;
  if (esdfObjective(field, penalty, c.points, c.time, origin, c.pieces, esdf_cost, nullptr) &&
    c.cost + esdf_cost < best.cost && fieldClear(c, origin, field, penalty.min_clearance))
  {
    c.cost += esdf_cost;
    best = std::move(c);
  }
}

void refine(Candidate c, const Points & path, const Knots & knots, const Point & origin,
  const EsdfGrid & field, const EsdfPenalty & penalty, double vmax, double amax, double wmax,
  Candidate & best)
{
  if (c.points.size() < 3) {
    return;
  }
  double cost;
  Points gradient;
  if (!refinementCost(c, knots, origin, field, penalty, cost, gradient)) {
    return;
  }
  // A bounded projected-coordinate descent with backtracking; fixed endpoints,
  // 0.12 m move limits and the original per-edge capsule/dynamic certification.
  constexpr double max_offset = 0.12;
  for (int iter = 0; iter < 12; ++iter) {
    double magnitude = 0.0;
    for (std::size_t i = 1; i + 1 < gradient.size(); ++i) {
      magnitude = std::max(magnitude, gradient[i].norm());
    }
    if (!(magnitude > 1e-8) || !std::isfinite(magnitude)) {
      break;
    }
    bool advanced = false;
    double step = std::min(0.025 / magnitude, 0.02);
    for (int bt = 0; bt < 8; ++bt, step *= 0.5) {
      Candidate trial;
      trial.time = c.time;
      trial.points = c.points;
      double decrease = 0.0;
      bool distinct = true;
      for (std::size_t i = 1; i + 1 < trial.points.size(); ++i) {
        const Point offset = trial.points[i] - knots.points[i] - step * gradient[i];
        const double n = offset.norm();
        trial.points[i] = knots.points[i] + (n > max_offset ? max_offset / n : 1.0) * offset;
        decrease += gradient[i].dot(trial.points[i] - c.points[i]);
        distinct &= (trial.points[i] - trial.points[i - 1]).norm() > duplicate_distance;
      }
      if (!distinct || !(decrease < -1e-12) ||
        (trial.points.back() - trial.points[trial.points.size() - 2]).norm() <= duplicate_distance ||
        !solve(trial.points, trial.time, trial.pieces))
      {
        continue;
      }
      double next_cost;
      Points next_gradient;
      if (!refinementCost(trial, knots, origin, field, penalty, next_cost, next_gradient) ||
        next_cost > cost + 1e-4 * decrease)
      {
        continue;
      }
      auto certified = trial;
      if (!certify(certified, path, knots, vmax, amax, wmax)) {
        continue;
      }
      retain(std::move(certified), origin, field, penalty, best);
      c = std::move(trial);
      cost = next_cost;
      gradient = std::move(next_gradient);
      advanced = true;
      break;
    }
    if (!advanced) {
      break;
    }
  }
}
}  // namespace

bool detail::esdfKnotCost(const EsdfGrid & field, const EsdfPenalty & penalty,
  const Points & knots, const std::vector<double> & time, const Point & origin, double & cost,
  Points & gradient)
{
  std::vector<Piece> pieces;
  return !time.empty() && knots.size() == time.size() + 1 && solve(knots, time, pieces) &&
         esdfObjective(field, penalty, knots, time, origin, pieces, cost, &gradient);
}

MincoTrajectory::MincoTrajectory(std::vector<Segment> segments)
: segments_(std::move(segments))
{
}

MincoTrajectory MincoTrajectory::fit(
  const std::vector<Eigen::Vector2d> & guide, double cruise_speed,
  double max_speed, double max_accel, double max_yaw_rate,
  const EsdfGrid * field, const EsdfPenalty & penalty)
{
  if (!positive(cruise_speed) || !positive(max_speed) || !positive(max_accel) ||
    !positive(max_yaw_rate))
  {
    throw std::invalid_argument("MINCO limits must be finite and positive");
  }
  const Points path = simplify(guide);
  const double cruise = std::min(cruise_speed, max_speed);
  Candidate best;
  if (field && (!positive(penalty.margin) || penalty.margin > 1.0 ||
    !positive(penalty.weight) || penalty.weight > 1000.0 ||
    !std::isfinite(penalty.min_clearance) || penalty.min_clearance < 0.0 ||
    penalty.min_clearance >= 1.0))
  {
    throw std::invalid_argument("MINCO ESDF penalty is outside the supported range");
  }
  // Same fixed outer seed family; ESDF enables bounded gradient optimization of
  // the strongest seed for each topology instead of just ranking discrete fits.
  for (const bool shoulders : {true, false}) {
    const auto knots = makeKnots(path, shoulders, field != nullptr);
    Candidate refine_seed;
    double seed_cost = std::numeric_limits<double>::infinity();
    for (const double rounding : {0.0, 0.45, 0.85}) {
      for (const double timing : {1.0, 0.68, 0.5}) {
        auto c = seed(knots, rounding, timing, cruise);
        if (!certify(c, path, knots, max_speed, max_accel, max_yaw_rate)) {
          continue;
        }
        if (!field) {
          if (c.cost < best.cost) {
            best = std::move(c);
          }
          continue;
        }
        double esdf_cost;
        if (esdfObjective(*field, penalty, c.points, c.time, guide.front(), c.pieces,
          esdf_cost, nullptr) && c.cost + esdf_cost < seed_cost)
        {
          seed_cost = c.cost + esdf_cost;
          refine_seed = c;
        }
        retain(std::move(c), guide.front(), *field, penalty, best);
      }
      if (path.size() == 2) {
        break;
      }
    }
    if (field && !refine_seed.pieces.empty()) {
      refine(std::move(refine_seed), path, knots, guide.front(), *field, penalty,
        max_speed, max_accel, max_yaw_rate, best);
    }
    if (path.size() == 2) {
      break;
    }
  }
  if (!std::isfinite(best.cost)) {
    throw std::runtime_error("MINCO could not certify a forward trajectory within the fit budget");
  }
  std::vector<Segment> segments;
  segments.reserve(best.time.size());
  double begin = 0.0;
  for (std::size_t i = 0; i < best.time.size(); ++i) {
    const auto & b = best.pieces[i];
    const double end = begin + best.time[i];
    const double t = end - begin;
    Segment segment{begin, end, guide.front() + best.points[i], guide.front() + best.points[i + 1],
      b.p, b.v, b.a, b.j, b.tangent, b.tangent_size};
    // Guarantee bit-exact endpoints even when subtracting and restoring the map origin.
    if (i == 0) {
      segment.start = guide.front();
    }
    if (i + 1 == best.time.size()) {
      segment.finish = guide.back();
    }
    for (auto & v : segment.velocity) {
      v /= t;
    }
    for (auto & a : segment.acceleration) {
      a /= t * t;
    }
    for (auto & j : segment.jerk) {
      j /= t * t * t;
    }
    segments.push_back(segment);
    begin = end;
  }
  return MincoTrajectory(std::move(segments));
}

bool MincoTrajectory::esdfClear(
  const EsdfGrid & field, double from, double to, double min_clearance) const
{
  if (segments_.empty() || !std::isfinite(from) || !std::isfinite(to) || from > to) {
    return false;
  }
  const double a = std::clamp(from, 0.0, duration()), b = std::clamp(to, 0.0, duration());
  for (const auto & s : segments_) {
    if (s.end < a || s.begin > b) {
      continue;
    }
    const double t = s.end - s.begin;
    const double u = std::clamp((a - s.begin) / t, 0.0, 1.0);
    const double v = std::clamp((b - s.begin) / t, 0.0, 1.0);
    if (!esdfSegmentClear(s.position, s.velocity, s.start, field, t, 1.0, u, v, min_clearance)) {
      return false;
    }
  }
  return true;
}

double MincoTrajectory::duration() const
{
  return segments_.empty() ? 0.0 : segments_.back().end;
}

const MincoTrajectory::Segment & MincoTrajectory::segment(double t) const
{
  if (segments_.empty()) {
    throw std::logic_error("Cannot sample a moved-from MINCO trajectory");
  }
  const auto it = std::upper_bound(segments_.begin(), segments_.end(), t,
      [](double time, const Segment & s) {return time < s.end;});
  return it == segments_.end() ? segments_.back() : *it;
}

TrajectorySample MincoTrajectory::sample(double t) const
{
  if (std::isnan(t)) {
    throw std::invalid_argument("MINCO sample time is NaN");
  }
  const auto & s = segment(t);
  const double u = std::clamp((t - s.begin) / (s.end - s.begin), 0.0, 1.0);
  const Point p = u == 0.0 ? s.start : u == 1.0 ? s.finish :
    Point(s.start + evaluate(s.position, u));
  return {p, evaluate(s.velocity, u), evaluate(s.acceleration, u), evaluate(s.jerk, u)};
}

double MincoTrajectory::heading(double t, double fallback) const
{
  if (std::isnan(t) || segments_.empty()) {
    return fallback;
  }
  const auto & s = segment(t);
  const double u = std::clamp((t - s.begin) / (s.end - s.begin), 0.0, 1.0);
  const Point tangent = evaluate(s.tangent, u, s.tangent_size);
  return tangent.squaredNorm() > 0.0 ? std::atan2(tangent.y(), tangent.x()) : fallback;
}

}  // namespace bw_minco_navigation
