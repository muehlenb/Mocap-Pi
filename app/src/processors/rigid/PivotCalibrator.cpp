#include "src/processors/rigid/PivotCalibrator.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <numeric>
#include <utility>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

namespace {

/**
 * Half a turn in radians, as a double (M_PI of Vec4.h can be a float).
 */
constexpr double HALF_TURN = 3.14159265358979323846;

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector3 = std::array<double, 3>;

double lengthOf(const Vector3 &v) { return std::hypot(v[0], v[1], v[2]); }

double dot(const Vector3 &a, const Vector3 &b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

Vector3 cross(const Vector3 &a, const Vector3 &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}

/**
 * R v of a stored pose, summed as mul in pivot_calibrate.mts.
 */
Vector3 rotate(const PivotCalibrator::Pose &pose, const Vector3 &v) {
  Vector3 result;
  for (int row = 0; row < 3; ++row)
    result[size_t(row)] = double(pose.rotation[size_t(3 * row)]) * v[0] +
                          double(pose.rotation[size_t(3 * row + 1)]) * v[1] +
                          double(pose.rotation[size_t(3 * row + 2)]) * v[2];
  return result;
}

/**
 * How far a pose puts the tip from the pivot point, |R tip + t - pivot|,
 * as missOf in pivot_calibrate.mts.
 */
double missOf(const PivotCalibrator::Pose &pose, const Vector3 &tip,
              const Vector3 &pivot) {
  const Vector3 turned = rotate(pose, tip);
  return std::hypot(turned[0] + double(pose.position[0]) - pivot[0],
                    turned[1] + double(pose.position[1]) - pivot[1],
                    turned[2] + double(pose.position[2]) - pivot[2]);
}

/**
 * pct of pivot_calibrate.mts: of the values sorted from small to large,
 * the one at index floor(p / 100 * count), at most the last. Works on a
 * copy.
 */
double percentile(std::vector<double> values, double p) {
  const size_t index =
      std::min(values.size() - 1,
               size_t(std::floor((p / 100.) * double(values.size()))));
  std::nth_element(values.begin(), values.begin() + std::ptrdiff_t(index),
                   values.end());
  return values[index];
}

/**
 * solve of pivot_calibrate.mts: the least squares for x = (tip in the
 * body, pivot point in the world) from R tip - pivot = -t over the poses
 * `use`, with the normal equations eliminated by Gauss-Jordan with
 * partial pivoting, the operations in the script's order.
 */
std::array<double, 6>
scriptSolve(const std::vector<PivotCalibrator::Pose> &poses,
            const std::vector<int> &use) {
  double M[6][7] = {};
  for (int index : use) {
    const PivotCalibrator::Pose &p = poses[size_t(index)];
    for (int i = 0; i < 3; ++i) {
      const double a[6] = {double(p.rotation[size_t(3 * i)]),
                           double(p.rotation[size_t(3 * i + 1)]),
                           double(p.rotation[size_t(3 * i + 2)]),
                           i == 0 ? -1. : 0.,
                           i == 1 ? -1. : 0.,
                           i == 2 ? -1. : 0.};
      for (int j = 0; j < 6; ++j) {
        for (int k = 0; k < 6; ++k)
          M[j][k] += a[j] * a[k];
        M[j][6] += a[j] * -double(p.position[size_t(i)]);
      }
    }
  }

  for (int c = 0; c < 6; ++c) {
    int best = c;
    for (int r = c + 1; r < 6; ++r) {
      if (std::abs(M[r][c]) > std::abs(M[best][c]))
        best = r;
    }
    std::swap(M[c], M[best]);

    for (int r = 0; r < 6; ++r) {
      if (r == c)
        continue;
      const double f = M[r][c] / M[c][c];
      for (int k = c; k < 7; ++k)
        M[r][k] -= f * M[c][k];
    }
  }

  std::array<double, 6> x;
  for (int i = 0; i < 6; ++i)
    x[size_t(i)] = M[i][6] / M[i][i];
  return x;
}

bool allFinite(const std::array<double, 6> &x) {
  return std::all_of(x.begin(), x.end(),
                     [](double value) { return std::isfinite(value); });
}

/**
 * Rounds to 6 decimals as Number(v.toFixed(6)) does in the script, never
 * to -0.
 */
double sixDecimals(double value) {
  const double rounded = std::round(value * 1e6) / 1e6;
  return rounded == 0. ? 0. : rounded;
}

/**
 * A number as JSON.stringify writes Number(value.toFixed(decimals)):
 * those decimals, without trailing zeros, and 0 instead of -0.
 */
std::string jsonNumber(double value, int decimals) {
  char text[64];
  std::snprintf(text, sizeof(text), "%.*f", decimals, value);
  std::string number = text;
  if (number.find('.') != std::string::npos) {
    while (number.back() == '0')
      number.pop_back();
    if (number.back() == '.')
      number.pop_back();
  }
  return number == "-0" ? "0" : number;
}

/**
 * 3 numbers as JSON.stringify writes an array of them with an indent of
 * 4, inside an object.
 */
std::string jsonVector(const Vector3 &v, int decimals) {
  return "[\n        " + jsonNumber(v[0], decimals) + ",\n        " +
         jsonNumber(v[1], decimals) + ",\n        " +
         jsonNumber(v[2], decimals) + "\n    ]";
}

/**
 * A text as a JSON string: quotes and backslashes escaped, a byte that
 * is not UTF-8 replaced (as bodiesToJson writes names).
 */
std::string jsonText(const std::string &text) {
  return nlohmann::json(text).dump(-1, ' ', false,
                                   nlohmann::json::error_handler_t::replace);
}

/**
 * Appends printf-formatted text.
 */
void appendFormatted(std::string &text, const char *format, ...) {
  char buffer[512];
  va_list arguments;
  va_start(arguments, format);
  std::vsnprintf(buffer, sizeof(buffer), format, arguments);
  va_end(arguments);
  text += buffer;
}

} // namespace

void PivotCalibrator::start(const std::vector<RigidBodyMarker> &markers) {
  clear();

  poses.reserve(size_t(PIVOT_MAX_POSES));

  for (const RigidBodyMarker &marker : markers) {
    balls.push_back(marker.position);
    centre[0] += double(marker.position.x);
    centre[1] += double(marker.position.y);
    centre[2] += double(marker.position.z);
  }
  if (!balls.empty()) {
    for (double &value : centre)
      value /= double(balls.size());
  }
}

void PivotCalibrator::clear() { *this = PivotCalibrator(); }

bool PivotCalibrator::hasStartBalls(const RigidBody &body) const {
  if (body.markers.size() != balls.size())
    return false;

  for (size_t i = 0; i < balls.size(); ++i) {
    const Vec4f &now = body.markers[i].position;
    if (now.x != balls[i].x || now.y != balls[i].y || now.z != balls[i].z)
      return false;
  }
  return true;
}

PivotCalibrator::Added PivotCalibrator::tick(double timestamp,
                                             const Mat4f *pose) {
  nowTimestamp = timestamp;

  Added added = Added::NotFound;
  if (pose != nullptr)
    added = store(timestamp, *pose);

  if (added == Added::Stored)
    solveLive();

  updateCoverage(added == Added::Stored ? &poses.back() : nullptr);
  return added;
}

PivotCalibrator::Added PivotCalibrator::store(double timestamp,
                                              const Mat4f &pose) {

  if (int(poses.size()) >= PIVOT_MAX_POSES)
    return Added::Full;

  Pose stored;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column)
      stored.rotation[size_t(3 * row + column)] = pose.data[column * 4 + row];
    stored.position[size_t(row)] = pose.data[12 + row];
  }

  if (poses.empty()) {
    firstTimestamp = timestamp;
    for (int k = 0; k < 3; ++k)
      firstPosition[size_t(k)] = double(stored.position[size_t(k)]);
  }
  lastTimestamp = timestamp;

  const bool lookForSlips =
      live && determined &&
      timestamp - firstTimestamp >= PIVOT_SLIP_GRACE_SECONDS;
  stored.inSums = !(lookForSlips && missOf(stored, tip, pivot) >
                                        std::max(PIVOT_SLIP_MIN_DISTANCE,
                                                 PIVOT_SLIP_RMS_FACTOR * rms));
  poses.push_back(stored);

  if (!stored.inSums) {
    ++slipCount;
    lastSlipTimestamp = timestamp;
    return Added::Slip;
  }

  addToSums(stored);
  return Added::Stored;
}

void PivotCalibrator::addToSums(const Pose &pose) {
  double rotation[3][3];
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column)
      rotation[row][column] = double(pose.rotation[size_t(3 * row + column)]);
  }

  const double t[3] = {double(pose.position[0]) - firstPosition[0],
                       double(pose.position[1]) - firstPosition[1],
                       double(pose.position[2]) - firstPosition[2]};

  for (int i = 0; i < 3; ++i) {
    const double a[6] = {rotation[i][0],    rotation[i][1],
                         rotation[i][2],    i == 0 ? -1. : 0.,
                         i == 1 ? -1. : 0., i == 2 ? -1. : 0.};
    for (int j = 0; j < 6; ++j) {
      for (int k = 0; k < 6; ++k)
        sumM[j][k] += a[j] * a[k];
      sumV[j] += a[j] * -t[i];
    }
  }
  sumS += t[0] * t[0] + t[1] * t[1] + t[2] * t[2];
  ++sumCount;

  bool distinct = distinctCount == 0;
  if (!distinct) {
    double trace = 0.;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column)
        trace += lastDistinct[row][column] * rotation[row][column];
    }
    distinct = (trace - 1.) / 2. <=
               std::cos(PIVOT_DISTINCT_DEGREES * HALF_TURN / 180.);
  }

  if (distinct) {
    ++distinctCount;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column)
        lastDistinct[row][column] = rotation[row][column];
    }
  }
}

void PivotCalibrator::solveLive() {
  live = distinctCount >= PIVOT_MIN_DISTINCT_POSES;
  determined = false;
  if (!live)
    return;

  Matrix6d M;
  Vector6d v;
  for (int j = 0; j < 6; ++j) {
    for (int k = 0; k < 6; ++k)
      M(j, k) = sumM[j][k];
    v(j) = sumV[j];
  }

  const Eigen::SelfAdjointEigenSolver<Matrix6d> solver(M);
  if (solver.info() != Eigen::Success)
    return;

  const Vector6d values = solver.eigenvalues();
  if (!(values(0) > PIVOT_MIN_EIGENVALUE_RATIO * values(5)))
    return;

  const Matrix6d vectors = solver.eigenvectors();
  const Matrix6d inverse =
      vectors * values.cwiseInverse().asDiagonal() * vectors.transpose();
  const Vector6d x = inverse * v;

  const double n = double(sumCount);
  const double ssr = std::max(0., sumS - x.dot(v));
  const double sigmaSquared = ssr / (3. * n - 6.);

  const Eigen::Matrix3d tipCovariance =
      inverse.topLeftCorner<3, 3>() *
      (sigmaSquared * n / double(distinctCount));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> tipSolver;
  tipSolver.computeDirect(tipCovariance, Eigen::EigenvaluesOnly);

  rms = std::sqrt(ssr / n);
  radius =
      PIVOT_RADIUS_FACTOR * std::sqrt(std::max(0., tipSolver.eigenvalues()(2)));
  for (int k = 0; k < 3; ++k) {
    tip[size_t(k)] = x(k);
    pivot[size_t(k)] = x(3 + k) + firstPosition[size_t(k)];
  }

  determined = x.allFinite() && std::isfinite(rms) && std::isfinite(radius);
}

bool PivotCalibrator::makeFrame(Frame &frame) {
  frame = Frame();

  const Vector3 toCentre = {centre[0] - tip[0], centre[1] - tip[1],
                            centre[2] - tip[2]};
  const double toCentreLength = lengthOf(toCentre);
  if (!(toCentreLength > 0.))
    return false;
  for (int k = 0; k < 3; ++k)
    frame.handle[size_t(k)] = toCentre[size_t(k)] / toCentreLength;

  Vector3 sum = {0., 0., 0.};
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column)
      sum[size_t(row)] -= sumM[3 + row][column] * frame.handle[size_t(column)];
  }
  const double sumLength = lengthOf(sum);
  if (!(sumLength > 0.))
    return false;
  for (int k = 0; k < 3; ++k)
    frame.mean[size_t(k)] = sum[size_t(k)] / sumLength;

  if (referenceAxis < 0) {
    referenceAxis = 0;
    for (int k = 1; k < 3; ++k) {
      if (std::abs(frame.mean[size_t(k)]) <
          std::abs(frame.mean[size_t(referenceAxis)]))
        referenceAxis = k;
    }
  }

  Vector3 first = {0., 0., 0.};
  first[size_t(referenceAxis)] = 1.;
  const double along = frame.mean[size_t(referenceAxis)];
  for (int k = 0; k < 3; ++k)
    first[size_t(k)] -= along * frame.mean[size_t(k)];
  const double firstLength = lengthOf(first);
  if (!(firstLength > 0.))
    return false;
  for (int k = 0; k < 3; ++k)
    frame.first[size_t(k)] = first[size_t(k)] / firstLength;

  frame.second = cross(frame.mean, frame.first);
  frame.valid = true;
  return true;
}

void PivotCalibrator::foldPose(const Pose &pose, const Frame &frame,
                               std::array<double, PIVOT_SECTOR_COUNT> &leans) {

  const Vector3 direction = rotate(pose, frame.handle);
  const double along = dot(direction, frame.mean);
  const double towardFirst = dot(direction, frame.first);
  const double towardSecond = dot(direction, frame.second);

  const double lean = std::atan2(std::hypot(towardFirst, towardSecond), along) *
                      180. / HALF_TURN;
  const double sectorWidth = 2. * HALF_TURN / double(PIVOT_SECTOR_COUNT);
  int sector = int(std::floor(
                   std::atan2(towardSecond, towardFirst) / sectorWidth + 0.5)) %
               PIVOT_SECTOR_COUNT;
  if (sector < 0)
    sector += PIVOT_SECTOR_COUNT;

  leans[size_t(sector)] = std::max(leans[size_t(sector)], lean);
}

void PivotCalibrator::updateCoverage(const Pose *newPose) {

  if (!(live && determined))
    return;

  if (newPose != nullptr) {
    if (shownFrame.valid)
      foldPose(*newPose, shownFrame, shownLean);
    if (sweepRunning)
      foldPose(*newPose, sweepFrame, sweepLean);
  }

  if (!sweepRunning) {
    if (!makeFrame(sweepFrame))
      return;
    sweepLean.fill(0.);
    sweepNext = 0;
    sweepEnd = int(poses.size());
    sweepRunning = true;
  }

  for (int visited = 0;
       visited < PIVOT_COVERAGE_POSES_PER_TICK && sweepNext < sweepEnd;
       ++visited, ++sweepNext) {
    const Pose &pose = poses[size_t(sweepNext)];
    if (pose.inSums)
      foldPose(pose, sweepFrame, sweepLean);
  }

  if (sweepNext >= sweepEnd) {
    shownFrame = sweepFrame;
    shownLean = sweepLean;
    sweepRunning = false;
  }
}

void PivotCalibrator::nameSector(const Frame &frame, int sector,
                                 char (&name)[PIVOT_SECTOR_NAME_SIZE]) {

  const double turn =
      double(sector) * 2. * HALF_TURN / double(PIVOT_SECTOR_COUNT);
  Vector3 middle;
  for (int k = 0; k < 3; ++k)
    middle[size_t(k)] = std::cos(turn) * frame.first[size_t(k)] +
                        std::sin(turn) * frame.second[size_t(k)];

  int strongest = 0;
  for (int axis = 1; axis < 3; ++axis) {
    if (std::abs(middle[size_t(axis)]) > std::abs(middle[size_t(strongest)]))
      strongest = axis;
  }
  const double weakest = std::sin(HALF_TURN / double(PIVOT_SECTOR_COUNT));
  const char letters[3] = {'x', 'y', 'z'};

  int length = 0;
  name[0] = '\0';
  for (int axis = 0; axis < 3; ++axis) {
    if (axis != strongest && std::abs(middle[size_t(axis)]) < weakest)
      continue;
    length +=
        std::snprintf(name + length, sizeof(name) - size_t(length), "%s%c%c",
                      length > 0 ? " " : "",
                      middle[size_t(axis)] < 0. ? '-' : '+', letters[axis]);
  }
}

void PivotCalibrator::fill(PivotCalibrationData &data) const {
  data.storedPoses = int(poses.size());
  data.storedSeconds =
      poses.empty() ? 0.f : float(lastTimestamp - firstTimestamp);
  data.sumPoses = sumCount;
  data.distinctPoses = distinctCount;
  data.slipCount = slipCount;

  data.live = live;
  data.determined = live && determined;
  data.pivotRms = data.determined ? float(rms) : 0.f;
  data.tipRadius95 = data.determined ? float(radius) : 0.f;
  data.tipInBody =
      data.determined
          ? SnapshotPosition{float(tip[0]), float(tip[1]), float(tip[2])}
          : SnapshotPosition();
  data.pivotPoint =
      data.determined
          ? SnapshotPosition{float(pivot[0]), float(pivot[1]), float(pivot[2])}
          : SnapshotPosition();

  data.coverageSet = data.determined && shownFrame.valid;
  data.weakestSector = -1;
  for (int k = 0; k < PIVOT_SECTOR_COUNT; ++k) {
    data.sectorLean[size_t(k)] =
        data.coverageSet ? float(shownLean[size_t(k)]) : 0.f;
    data.sectorName[k][0] = '\0';
    if (!data.coverageSet)
      continue;

    nameSector(shownFrame, k, data.sectorName[k]);
    if (data.weakestSector < 0 ||
        data.sectorLean[size_t(k)] <
            data.sectorLean[size_t(data.weakestSector)])
      data.weakestSector = k;
  }

  const bool recentSlip =
      nowTimestamp - lastSlipTimestamp < PIVOT_SLIP_RED_SECONDS;
  if (!live) {
    data.light = PivotLight::None;
    std::snprintf(data.hint, sizeof(data.hint),
                  "Collecting: swivel and tilt the handle around the tip (%d "
                  "of %d different poses).",
                  distinctCount, PIVOT_MIN_DISTINCT_POSES);
  } else if (recentSlip) {
    data.light = PivotLight::Red;
    std::snprintf(data.hint, sizeof(data.hint),
                  "The tip slipped: hold it down in the dimple. If it moved "
                  "for good, Start again.");
  } else if (!determined) {
    data.light = PivotLight::Red;
    std::snprintf(data.hint, sizeof(data.hint),
                  "Tilt the handle in different directions: so far it only "
                  "turned about one axis.");
  } else {
    const float weakestLean =
        data.coverageSet ? data.sectorLean[size_t(data.weakestSector)] : 0.f;
    const bool leanedEnough =
        data.coverageSet && weakestLean >= PIVOT_GREEN_LEAN_DEGREES;
    const bool smallRadius = radius <= PIVOT_GREEN_RADIUS;
    data.light = leanedEnough && smallRadius
                     ? PivotLight::Green
                     : (leanedEnough || smallRadius ? PivotLight::Yellow
                                                    : PivotLight::Red);

    if (!data.coverageSet)
      std::snprintf(data.hint, sizeof(data.hint),
                    "Swivel and tilt the handle around the tip.");
    else if (!leanedEnough)
      std::snprintf(
          data.hint, sizeof(data.hint),
          "Tilt further toward %s: %.1f deg there so far, green at %.0f.",
          data.sectorName[data.weakestSector], double(weakestLean),
          PIVOT_GREEN_LEAN_DEGREES);
    else if (!smallRadius)
      std::snprintf(
          data.hint, sizeof(data.hint),
          "Keep swivelling: the 95 %% radius is %.3f mm, green at %.2f mm.",
          radius * 1000., PIVOT_GREEN_RADIUS * 1000.);
    else
      std::snprintf(data.hint, sizeof(data.hint),
                    "Good: Apply, or keep swivelling to make sure.");
  }
}

PivotCalibrator::FinalFit PivotCalibrator::finalSolve() const {
  FinalFit fit;
  const int count = int(poses.size());
  fit.foundPoses = count;

  if (count < PIVOT_FINAL_MIN_POSES) {
    char text[160];
    std::snprintf(
        text, sizeof(text),
        "the final solve needs at least %d found poses, there are %d so far",
        PIVOT_FINAL_MIN_POSES, count);
    fit.problem = text;
    return fit;
  }

  const std::string undetermined = "the stored poses do not determine the tip: "
                                   "tilt the handle in different directions";

  std::vector<int> used(static_cast<size_t>(count));
  std::iota(used.begin(), used.end(), 0);
  std::array<double, 6> x = scriptSolve(poses, used);
  if (!allFinite(x)) {
    fit.problem = undetermined;
    return fit;
  }

  std::vector<double> miss(static_cast<size_t>(count));
  double limit = std::numeric_limits<double>::infinity();
  for (int round = 0; round < PIVOT_FINAL_ROUNDS; ++round) {
    const Vector3 tipNow = {x[0], x[1], x[2]};
    const Vector3 pivotNow = {x[3], x[4], x[5]};
    for (int i = 0; i < count; ++i)
      miss[size_t(i)] = missOf(poses[size_t(i)], tipNow, pivotNow);
    limit = std::max(PIVOT_FINAL_MEDIAN_FACTOR * percentile(miss, 50.),
                     PIVOT_FINAL_MIN_LIMIT);

    std::vector<int> next;
    for (int i = 0; i < count; ++i) {
      if (miss[size_t(i)] <= limit)
        next.push_back(i);
    }
    if (next.size() == used.size() || int(next.size()) < PIVOT_FINAL_MIN_POSES)
      break;

    used = std::move(next);
    x = scriptSolve(poses, used);
    if (!allFinite(x)) {
      fit.problem = undetermined;
      return fit;
    }
  }

  fit.usedPoses = int(used.size());
  fit.limit = limit;
  fit.tip = {x[0], x[1], x[2]};
  fit.pivot = {x[3], x[4], x[5]};

  std::vector<double> usedMiss;
  usedMiss.reserve(used.size());
  for (int index : used)
    usedMiss.push_back(missOf(poses[size_t(index)], fit.tip, fit.pivot));
  double sumOfSquares = 0.;
  for (double value : usedMiss)
    sumOfSquares += value * value;
  fit.rms = std::sqrt(sumOfSquares / double(usedMiss.size()));
  fit.miss95 = percentile(usedMiss, 95.);

  const double tipLength = lengthOf(fit.tip);
  const Vector3 u =
      tipLength > PIVOT_FINAL_MIN_TIP_LENGTH
          ? Vector3{-fit.tip[0] / tipLength, -fit.tip[1] / tipLength,
                    -fit.tip[2] / tipLength}
          : Vector3{0., 0., 1.};
  std::vector<Vector3> directions;
  directions.reserve(used.size());
  for (int index : used)
    directions.push_back(rotate(poses[size_t(index)], u));

  Vector3 meanDirection;
  for (int k = 0; k < 3; ++k) {
    double sum = 0.;
    for (const Vector3 &direction : directions)
      sum += direction[size_t(k)];
    meanDirection[size_t(k)] = sum / double(directions.size());
  }
  const double meanLength = lengthOf(meanDirection);

  std::vector<double> lean;
  lean.reserve(directions.size());
  for (const Vector3 &direction : directions)
    lean.push_back(
        std::acos(std::min(1., dot(direction, meanDirection) / meanLength)) *
        180. / HALF_TURN);
  fit.leanMax = percentile(lean, 100.);
  fit.lean95 = percentile(lean, 95.);

  char text[200];
  if (fit.rms > PIVOT_FINAL_WARN_RMS_HIGH) {
    std::snprintf(text, sizeof(text),
                  "WARNING: pivot RMS above %g mm: this does not look like a "
                  "pivot recording (the tip was not held in one place).",
                  PIVOT_FINAL_WARN_RMS_HIGH * 1000.);
    fit.warnings.push_back(text);
  } else if (fit.rms > PIVOT_FINAL_WARN_RMS) {
    std::snprintf(text, sizeof(text),
                  "WARNING: pivot RMS above %g mm: the tip probably moved in "
                  "the dimple; record again, holding the tip down gently.",
                  PIVOT_FINAL_WARN_RMS * 1000.);
    fit.warnings.push_back(text);
  }
  if (fit.lean95 < PIVOT_FINAL_WARN_LEAN_DEGREES) {
    std::snprintf(
        text, sizeof(text),
        "WARNING: the handle leaned less than %g deg: tilt it further (15-25 "
        "deg) in every direction, or the tip is poorly determined.",
        PIVOT_FINAL_WARN_LEAN_DEGREES);
    fit.warnings.push_back(text);
  }
  return fit;
}

std::vector<std::array<double, 3>>
PivotCalibrator::ballsFromTip(const std::vector<RigidBodyMarker> &markers,
                              const FinalFit &fit) {

  std::vector<std::array<double, 3>> result;
  for (const RigidBodyMarker &marker : markers) {
    const Vector3 ball = {sixDecimals(marker.position.x),
                          sixDecimals(marker.position.y),
                          sixDecimals(marker.position.z)};
    result.push_back({sixDecimals(ball[0] - fit.tip[0]),
                      sixDecimals(ball[1] - fit.tip[1]),
                      sixDecimals(ball[2] - fit.tip[2])});
  }
  return result;
}

std::string PivotCalibrator::toolTipJson(
    const FinalFit &fit, const std::vector<std::array<double, 3>> &balls,
    const std::string &note, const std::string &source) {
  std::string text = "{\n    \"units\": \"metres\",\n    \"markers\": [";
  for (size_t i = 0; i < balls.size(); ++i) {
    text += i == 0 ? "\n        [\n" : ",\n        [\n";
    for (size_t k = 0; k < 3; ++k)
      text +=
          "            " + jsonNumber(balls[i][k], 6) + (k < 2 ? ",\n" : "\n");
    text += "        ]";
  }
  text += balls.empty() ? "]" : "\n    ]";
  text += ",\n    \"note\": " + jsonText(note);
  text += ",\n    \"tip_in_body_m\": " + jsonVector(fit.tip, 7);
  text += ",\n    \"pivot_m\": " + jsonVector(fit.pivot, 7);
  text += ",\n    \"pivotRms_mm\": " + jsonNumber(fit.rms * 1000., 4);
  text += ",\n    \"poses\": " + std::to_string(fit.usedPoses);
  text += ",\n    \"source\": " + jsonText(source);
  text += "\n}";
  return text;
}

std::string
PivotCalibrator::report(const FinalFit &fit, const std::string &label,
                        const std::vector<std::array<double, 3>> &balls,
                        const std::string &writtenPath) {
  std::string text;
  appendFormatted(text,
                  "Host: %d found poses of \"%s\" stored while pivoting\n",
                  fit.foundPoses, label.c_str());
  appendFormatted(
      text, "Used %d poses (%d dropped: more than %.3f mm off the pivot)\n",
      fit.usedPoses, fit.foundPoses - fit.usedPoses, fit.limit * 1000.);
  appendFormatted(text,
                  "Handle leaned up to %.1f deg from its average direction (95 "
                  "%% of poses within %.1f deg)\n",
                  fit.leanMax, fit.lean95);
  appendFormatted(text,
                  "Pivot RMS %.3f mm (95 %% within %.3f mm): how far each pose "
                  "puts the tip from the common pivot point\n",
                  fit.rms * 1000., fit.miss95 * 1000.);
  appendFormatted(text,
                  "Tip in the body frame: (%.3f, %.3f, %.3f) mm, %.3f mm from "
                  "the body origin\n",
                  fit.tip[0] * 1000., fit.tip[1] * 1000., fit.tip[2] * 1000.,
                  lengthOf(fit.tip) * 1000.);
  appendFormatted(text, "Pivot point in the world: (%.6f, %.6f, %.6f) m\n",
                  fit.pivot[0], fit.pivot[1], fit.pivot[2]);
  for (const std::string &warning : fit.warnings)
    text += warning + "\n";
  appendFormatted(text,
                  "Balls relative to the tip, now the balls of \"%s\" (metres, "
                  "same order as before):\n",
                  label.c_str());
  for (size_t i = 0; i < balls.size(); ++i)
    appendFormatted(text, "    %d: %.6f  %.6f  %.6f\n", int(i) + 1, balls[i][0],
                    balls[i][1], balls[i][2]);
  text += "Wrote " + writtenPath + "\n";
  return text;
}
