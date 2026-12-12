#include "src/processors/rigid/BodyMeasurer.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numeric>
#include <optional>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#pragma STDC FP_CONTRACT OFF

void BodyMeasurer::start(double recordSeconds, double ticksPerSecond) {
  clear();
  chosenSeconds = recordSeconds;

  const size_t tickCapacity =
      size_t(std::ceil(recordSeconds * std::max(ticksPerSecond, 1.) * 1.25)) +
      16;
  recording.ticks.reserve(tickCapacity);
  recording.points.reserve(tickCapacity * POINTS_PER_TICK);
}

BodyMeasurer::Recorded
BodyMeasurer::record(double timestamp, const std::vector<RawMarker> &markers) {

  if (!recording.ticks.empty() &&
      !(timestamp < recording.ticks.front().time + chosenSeconds))
    return Recorded::TimeUp;

  if (recording.ticks.size() >= recording.ticks.capacity() ||
      markers.size() > recording.points.capacity() - recording.points.size())
    return Recorded::Full;

  BodyRecording::Tick tick;
  tick.time = timestamp;
  tick.firstPoint = recording.points.size();
  tick.pointCount = markers.size();
  recording.ticks.push_back(tick);

  for (const RawMarker &marker : markers)
    recording.points.push_back(
        {marker.position.x, marker.position.y, marker.position.z});

  return Recorded::Yes;
}

BodyRecording BodyMeasurer::take() {
  BodyRecording taken = std::move(recording);
  recording = BodyRecording();
  return taken;
}

void BodyMeasurer::clear() { recording = BodyRecording(); }

size_t BodyMeasurer::tickCount() const { return recording.ticks.size(); }

double BodyMeasurer::recordedSeconds() const {
  return recording.ticks.empty()
             ? 0.
             : recording.ticks.back().time - recording.ticks.front().time;
}

namespace {

/**
 * The constants of measure_body.mts, by its names: a marker joins a sphere
 * within 2 mm (in metres), and the ± of a distance comes from 8 blocks of
 * the window.
 */
constexpr double SPHERE_RADIUS = 0.002;
constexpr int BLOCKS = 8;

using Vec3 = std::array<double, 3>;

const double NaN = std::numeric_limits<double>::quiet_NaN();
const double Infinity = std::numeric_limits<double>::infinity();

/**
 * A tick, a sphere and a point of a sphere, as the script has them.
 */
struct Tick {
  double time = 0.;
  std::vector<Vec3> points;
};

struct SpherePoint {
  int tick = 0;
  Vec3 p;
};

struct Sphere {
  Vec3 sum;
  std::vector<SpherePoint> points;
  int lastTick = -1;
};

/**
 * Math.hypot as Node computes it (V8's MathHypot), so that a distance has
 * the same bits as in the script: each value divided by the largest, the
 * squares added up with Kahan summation (which carries the rounding error
 * of each addition into the next one), the square root times the largest.
 * std::hypot can round differently in the last bit.
 */
double mathHypot(double a, double b, double c) {
  const double absValues[3] = {std::abs(a), std::abs(b), std::abs(c)};
  bool oneArgIsNaN = false;
  double max = 0.;
  for (double absValue : absValues) {
    if (std::isnan(absValue))
      oneArgIsNaN = true;
    else if (absValue > max)
      max = absValue;
  }

  if (max == Infinity)
    return Infinity;
  if (oneArgIsNaN)
    return NaN;
  if (max == 0.)
    return 0.;

  double sum = 0.;
  double compensation = 0.;
  for (double absValue : absValues) {
    const double n = absValue / max;
    const double summand = n * n - compensation;
    const double preliminary = sum + summand;
    compensation = (preliminary - sum) - summand;
    sum = preliminary;
  }
  return std::sqrt(sum) * max;
}

/**
 * The script's sub, norm, dist, meanOf and median. (Its `x ** 2` is x * x
 * in Node, so the steps below write it so.)
 */
Vec3 sub(const Vec3 &a, const Vec3 &b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

double norm(const Vec3 &a) { return mathHypot(a[0], a[1], a[2]); }

double dist(const Vec3 &a, const Vec3 &b) { return norm(sub(a, b)); }

Vec3 meanOf(const std::vector<Vec3> &ps) {
  Vec3 s = {0., 0., 0.};
  for (const Vec3 &p : ps) {
    s[0] += p[0];
    s[1] += p[1];
    s[2] += p[2];
  }
  const double length = double(ps.size());
  return {s[0] / length, s[1] / length, s[2] / length};
}

double median(std::vector<double> v) {

  if (v.empty())
    return NaN;

  std::sort(v.begin(), v.end());
  const size_t m = v.size() / 2;
  return v.size() % 2 == 1 ? v[m] : (v[m - 1] + v[m]) / 2;
}

/**
 * A number as JavaScript writes it in a template string or in JSON
 * (Number.prototype.toString): the fewest digits that read back as the
 * same double, without an exponent from 1e-6 up to 1e21.
 */
std::string jsNumber(double value) {
  if (std::isnan(value))
    return "NaN";
  if (std::isinf(value))
    return value > 0. ? "Infinity" : "-Infinity";
  if (value == 0.)
    return "0";

  char buffer[64];
  const std::to_chars_result shortest = std::to_chars(
      buffer, buffer + sizeof(buffer), value, std::chars_format::scientific);
  const std::string text(buffer, shortest.ptr);
  const size_t exponentAt = text.find('e');
  const bool negative = text[0] == '-';

  std::string digits;
  for (size_t i = negative ? 1 : 0; i < exponentAt; ++i) {
    if (text[i] != '.')
      digits += text[i];
  }

  const int k = int(digits.size());
  const int n = std::atoi(text.c_str() + exponentAt + 1) + 1;

  std::string result = negative ? "-" : "";
  if (k <= n && n <= 21) {
    result += digits + std::string(size_t(n - k), '0');
  } else if (0 < n && n <= 21) {
    result += digits.substr(0, size_t(n)) + "." + digits.substr(size_t(n));
  } else if (-6 < n && n <= 0) {
    result += "0." + std::string(size_t(-n), '0') + digits;
  } else {
    result += digits.substr(0, 1);
    if (k > 1)
      result += "." + digits.substr(1);
    result += (n - 1 < 0 ? "e-" : "e+") + std::to_string(std::abs(n - 1));
  }
  return result;
}

/**
 * A number in JSON as JSON.stringify writes it (null for NaN and the
 * infinities).
 */
std::string jsonNumber(double value) {
  return std::isfinite(value) ? jsNumber(value) : "null";
}

/**
 * value.toFixed(digits) as JavaScript writes it. That is printf's "%.*f",
 * except for a value exactly halfway between two results: toFixed takes
 * the one farther from zero, printf the even one (52.5 gives "53" and "52").
 * Like toFixed, -0 gives "0.000" and NaN "NaN".
 */
std::string jsToFixed(double value, int digits) {
  if (std::isnan(value))
    return "NaN";
  if (!(std::abs(value) < 1e21))
    return jsNumber(value);
  if (value == 0.)
    value = 0.;

  const double scaled = std::ldexp(std::abs(value), digits + 1);
  const bool halfway =
      scaled == std::floor(scaled) && std::fmod(scaled, 2.) == 1.;

  char buffer[400];
  std::snprintf(buffer, sizeof(buffer), "%.*f", halfway ? digits + 1 : digits,
                value);
  std::string text = buffer;
  if (!halfway)
    return text;

  text.pop_back();
  if (text.back() == '.')
    text.pop_back();

  for (size_t i = text.size(); i-- > 0;) {
    if (text[i] == '.')
      continue;
    if (text[i] == '-')
      break;
    if (text[i] != '9') {
      ++text[i];
      return text;
    }
    text[i] = '0';
  }
  text.insert(text[0] == '-' ? 1 : 0, "1");
  return text;
}

/**
 * Number(value.toFixed(digits)): the double that the written number reads
 * back as.
 */
double jsRounded(double value, int digits) {
  return std::strtod(jsToFixed(value, digits).c_str(), nullptr);
}

/**
 * text.padStart(width): spaces in front up to `width` characters.
 */
std::string padStart(const std::string &text, size_t width) {
  return text.size() >= width ? text
                              : std::string(width - text.size(), ' ') + text;
}

/**
 * The recording as the MarkerLogger writes cam_markers.csv, with the same
 * calls: the header line, then per tick its time with 6 decimals, its
 * number of points, and x, y and z of each point in metres with 7
 * decimals (each piece of a row cut at 63 characters, as there).
 */
std::string pointsCsvText(const BodyRecording &recording,
                          const std::string &header) {
  std::string text = header;
  char value[64];
  for (const BodyRecording::Tick &tick : recording.ticks) {
    std::snprintf(value, sizeof(value), "%.6f,%zu", tick.time, tick.pointCount);
    text += value;
    for (size_t i = 0; i < tick.pointCount; ++i) {
      const std::array<float, 3> &point = recording.points[tick.firstPoint + i];
      std::snprintf(value, sizeof(value), ",%.7f,%.7f,%.7f", point[0], point[1],
                    point[2]);
      text += value;
    }
    text += "\n";
  }
  return text;
}

/**
 * Writes `text` to the CSV in text mode, as the MarkerLogger writes
 * cam_markers.csv (on Windows each line then ends in \r\n, which the
 * script reads as a plain line end). Returns "" or why it failed.
 */
std::string writePointsCsv(const std::string &fileName,
                           const std::string &text) {
  std::ofstream output(fileName, std::ios::out | std::ios::trunc);
  if (!output.is_open())
    return "it cannot be opened; is it open in another program?";

  output << text;
  output.close();
  if (!output)
    return "it could not be written in full";
  return "";
}

/**
 * The spaces that trim() takes off, as far as these files can hold them.
 */
const char *const SPACES = " \t\n\v\f\r";

/**
 * Number(field) as the script reads a field of the CSV: spaces around it
 * do not count, an empty field is 0, and a field that is neither a
 * decimal number nor Infinity is NaN. (Number() also reads hexadecimal
 * and the like, which these files never hold; strtod would also read
 * "nan" and "inf", which Number() does not.)
 */
double jsNumberOf(const std::string &field) {
  const size_t first = field.find_first_not_of(SPACES);
  if (first == std::string::npos)
    return 0.;
  const std::string text =
      field.substr(first, field.find_last_not_of(SPACES) - first + 1);

  const size_t start = text[0] == '+' || text[0] == '-' ? 1 : 0;
  if (text.compare(start, std::string::npos, "Infinity") == 0)
    return text[0] == '-' ? -Infinity : Infinity;

  const auto isDigit = [](char c) { return c >= '0' && c <= '9'; };
  size_t i = start;
  size_t digits = 0;
  for (; i < text.size() && isDigit(text[i]); ++i)
    ++digits;
  if (i < text.size() && text[i] == '.') {
    for (++i; i < text.size() && isDigit(text[i]); ++i)
      ++digits;
  }
  if (digits == 0)
    return NaN;

  if (i < text.size() && (text[i] == 'e' || text[i] == 'E')) {
    ++i;
    if (i < text.size() && (text[i] == '+' || text[i] == '-'))
      ++i;
    size_t exponentDigits = 0;
    for (; i < text.size() && isDigit(text[i]); ++i)
      ++exponentDigits;
    if (exponentDigits == 0)
      return NaN;
  }
  if (i != text.size())
    return NaN;

  return std::strtod(text.c_str(), nullptr);
}

/**
 * A JSON array of numbers as JSON.stringify(..., null, 4) writes it when
 * it starts at this indent: each number on a line of its own.
 */
std::string jsonNumbers(const std::vector<double> &values,
                        const std::string &indent) {
  if (values.empty())
    return "[]";

  std::string text = "[";
  for (size_t i = 0; i < values.size(); ++i) {
    text += i == 0 ? "\n" : ",\n";
    text += indent + "    " + jsonNumber(values[i]);
  }
  return text + "\n" + indent + "]";
}

} // namespace

BodyMeasurement BodyMeasurer::measure(BodyMeasurementJob job) {
  const auto startTime = std::chrono::steady_clock::now();
  BodyMeasurement result = measureSteps(std::move(job));
  result.durationMs = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - startTime)
                          .count();
  return result;
}

BodyMeasurement BodyMeasurer::measureSteps(BodyMeasurementJob job) {
  BodyMeasurement result;
  result.measurement = job.measurement;
  result.tickCount = job.recording.ticks.size();

  const std::string csvText = pointsCsvText(job.recording, job.csvHeader);
  job.recording = BodyRecording();
  result.csvProblem = writePointsCsv(job.csvName, csvText);

  const double SECONDS = job.windowSeconds;
  const int COUNT = job.count;
  const std::string &csvPath = job.csvName;

  std::vector<Tick> ticks;
  int malformed = 0;
  for (size_t lineStart = 0; lineStart <= csvText.size();) {
    size_t lineEnd = csvText.find('\n', lineStart);
    if (lineEnd == std::string::npos)
      lineEnd = csvText.size();
    std::string line = csvText.substr(lineStart, lineEnd - lineStart);
    lineStart = lineEnd + 1;

    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    if (line.find_first_not_of(SPACES) == std::string::npos ||
        line.starts_with("Time,"))
      continue;

    std::vector<double> f;
    for (size_t fieldStart = 0;;) {
      const size_t fieldEnd = line.find(',', fieldStart);
      f.push_back(jsNumberOf(line.substr(
          fieldStart, fieldEnd == std::string::npos ? std::string::npos
                                                    : fieldEnd - fieldStart)));
      if (fieldEnd == std::string::npos)
        break;
      fieldStart = fieldEnd + 1;
    }

    const double count = f.size() > 1 ? f[1] : NaN;
    if (double(f.size()) != 2 + 3 * count ||
        !std::all_of(f.begin(), f.end(),
                     [](double v) { return std::isfinite(v); })) {
      ++malformed;
      continue;
    }

    Tick tick;
    tick.time = f[0];
    for (size_t i = 0; double(i) < count; ++i)
      tick.points.push_back({f[2 + 3 * i], f[3 + 3 * i], f[4 + 3 * i]});
    ticks.push_back(std::move(tick));
  }

  if (ticks.size() < 2) {
    result.text = "ERROR: " + csvPath + " has " + std::to_string(ticks.size()) +
                  " usable rows.\n";
    return result;
  }

  std::vector<double> movement(ticks.size(), NaN);
  for (size_t i = 1; i < ticks.size(); ++i) {
    if (ticks[i].points.empty() || ticks[i - 1].points.empty())
      continue;

    std::vector<double> nearest;
    nearest.reserve(ticks[i].points.size());
    for (const Vec3 &p : ticks[i].points) {

      double min = Infinity;
      for (const Vec3 &q : ticks[i - 1].points) {
        const double d = dist(p, q);
        if (d < min)
          min = d;
      }
      nearest.push_back(min);
    }
    movement[i] = median(std::move(nearest));
  }

  int bestStart = -1;
  int bestEnd = -1;
  double bestScore = Infinity;
  {
    size_t e = 0;
    double sum = 0.;
    int finite = 0;
    for (size_t s = 0; s < ticks.size(); ++s) {
      while (e < ticks.size() && ticks[e].time < ticks[s].time + SECONDS) {
        if (std::isfinite(movement[e])) {
          sum += movement[e];
          ++finite;
        }
        ++e;
      }
      const double span = e < ticks.size() ? ticks[e].time - ticks[s].time
                                           : ticks[e - 1].time - ticks[s].time;
      const size_t n = e - s;
      if (span >= 0.95 * SECONDS && finite >= 0.9 * double(n) &&
          sum / finite < bestScore) {
        bestStart = int(s);
        bestEnd = int(e);
        bestScore = sum / finite;
      }
      if (std::isfinite(movement[s])) {
        sum -= movement[s];
        --finite;
      }
    }
  }
  if (bestStart < 0) {
    result.text = "ERROR: no " + jsNumber(SECONDS) +
                  " s stretch with markers in most ticks; record longer or "
                  "lower --seconds.\n";
    return result;
  }
  const int windowTicks = bestEnd - bestStart;
  const Tick *window = ticks.data() + bestStart;

  std::vector<Sphere> spheres;
  for (int t = 0; t < windowTicks; ++t) {
    const Tick &tick = window[t];

    struct Pair {
      double d;
      size_t p;
      size_t s;
    };
    std::vector<Pair> pairs;
    for (size_t pi = 0; pi < tick.points.size(); ++pi) {
      for (size_t si = 0; si < spheres.size(); ++si) {
        const Sphere &sp = spheres[si];
        const double n = double(sp.points.size());
        const double d = dist(tick.points[pi],
                              {sp.sum[0] / n, sp.sum[1] / n, sp.sum[2] / n});
        if (d < SPHERE_RADIUS)
          pairs.push_back({d, pi, si});
      }
    }

    std::stable_sort(pairs.begin(), pairs.end(),
                     [](const Pair &a, const Pair &b) { return a.d < b.d; });

    std::vector<bool> pointUsed(tick.points.size(), false);
    for (const Pair &pair : pairs) {
      if (pointUsed[pair.p] || spheres[pair.s].lastTick == t)
        continue;

      pointUsed[pair.p] = true;
      Sphere &sp = spheres[pair.s];
      const Vec3 &p = tick.points[pair.p];
      sp.points.push_back({t, p});
      sp.sum = {sp.sum[0] + p[0], sp.sum[1] + p[1], sp.sum[2] + p[2]};
      sp.lastTick = t;
    }

    for (size_t pi = 0; pi < tick.points.size(); ++pi) {
      if (!pointUsed[pi])
        spheres.push_back({tick.points[pi], {{t, tick.points[pi]}}, t});
    }
  }

  std::vector<size_t> bySeen(spheres.size());
  std::iota(bySeen.begin(), bySeen.end(), size_t(0));
  std::stable_sort(bySeen.begin(), bySeen.end(),
                   [&spheres](size_t a, size_t b) {
                     return spheres[a].points.size() > spheres[b].points.size();
                   });

  std::vector<size_t> kept;
  if (COUNT > 0) {
    kept.assign(bySeen.begin(),
                bySeen.begin() + std::min(bySeen.size(), size_t(COUNT)));
  } else {
    for (size_t index : bySeen) {
      if (double(spheres[index].points.size()) >= 0.5 * windowTicks)
        kept.push_back(index);
    }
  }
  if (kept.size() < 3) {
    result.text = "ERROR: only " + std::to_string(kept.size()) +
                  " spheres seen in at least 50 % of ticks; is the body in "
                  "view and still?\n";
    return result;
  }

  std::vector<Vec3> centres;
  for (size_t index : kept) {
    std::vector<Vec3> ps;
    for (const SpherePoint &x : spheres[index].points)
      ps.push_back(x.p);
    centres.push_back(meanOf(ps));
  }
  const Vec3 centroid = meanOf(centres);

  std::vector<Vec3> layout;
  for (const Vec3 &c : centres)
    layout.push_back(sub(c, centroid));

  std::vector<double> wander;
  for (size_t i = 0; i < kept.size(); ++i) {
    const std::vector<SpherePoint> &points = spheres[kept[i]].points;
    double s = 0.;
    for (const SpherePoint &x : points) {
      const double d = dist(x.p, centres[i]);
      s = s + d * d;
    }
    wander.push_back(std::sqrt(s / double(points.size())));
  }

  const auto blockOf = [windowTicks](int t) {
    return std::min(BLOCKS - 1,
                    int(std::floor((double(t) * BLOCKS) / windowTicks)));
  };
  std::vector<std::array<std::optional<Vec3>, BLOCKS>> blockCentres;
  for (size_t index : kept) {
    std::array<std::vector<Vec3>, BLOCKS> groups;
    for (const SpherePoint &x : spheres[index].points)
      groups[blockOf(x.tick)].push_back(x.p);

    std::array<std::optional<Vec3>, BLOCKS> centresOfBlocks;
    for (int b = 0; b < BLOCKS; ++b) {
      if (!groups[b].empty())
        centresOfBlocks[b] = meanOf(groups[b]);
    }
    blockCentres.push_back(centresOfBlocks);
  }

  std::string text;
  text += csvPath + ": " + std::to_string(ticks.size()) + " ticks (" +
          std::to_string(malformed) + " malformed lines skipped)\n";

  std::vector<double> windowMovement;
  for (int i = bestStart; i < bestEnd; ++i) {
    if (std::isfinite(movement[i]))
      windowMovement.push_back(movement[i]);
  }
  text += "Stillest " + jsNumber(SECONDS) +
          " s: " + jsToFixed(window[0].time, 3) + " s to " +
          jsToFixed(window[windowTicks - 1].time, 3) + " s (" +
          std::to_string(windowTicks) + " ticks), " + "median movement " +
          jsToFixed(median(windowMovement) * 1000, 3) + " mm per tick\n";
  text += std::to_string(kept.size()) + " spheres kept (" +
          (COUNT > 0 ? "the " + std::to_string(COUNT) + " seen most"
                     : std::string("seen in at least 50 % of ticks")) +
          "; " + std::to_string(spheres.size() - kept.size()) +
          " others dropped)\n";
  text += "  #     x (m)       y (m)       z (m)     seen     wander\n";

  const auto seenPercentOf = [&](size_t i) {
    return (100. * double(spheres[kept[i]].points.size())) / windowTicks;
  };
  for (size_t i = 0; i < layout.size(); ++i) {
    text += "  " + padStart(std::to_string(i + 1), 2) + "  ";
    for (int k = 0; k < 3; ++k)
      text += (k == 0 ? "" : "  ") + padStart(jsToFixed(layout[i][k], 6), 10);
    text += "  " + padStart(jsToFixed(seenPercentOf(i), 0), 3) + " %  " +
            jsToFixed(wander[i] * 1000, 3) + " mm\n";
  }

  struct PairDistance {
    size_t i;
    size_t j;
    double d;
    double pm;
  };
  std::vector<PairDistance> pairs;
  for (size_t i = 0; i < kept.size(); ++i) {
    for (size_t j = i + 1; j < kept.size(); ++j) {
      std::vector<double> blocks;
      for (int b = 0; b < BLOCKS; ++b) {
        if (blockCentres[i][b] && blockCentres[j][b]) {
          const double d = dist(*blockCentres[i][b], *blockCentres[j][b]);
          if (std::isfinite(d))
            blocks.push_back(d);
        }
      }

      double total = 0.;
      for (double v : blocks)
        total = total + v;
      const double mean = blocks.empty() ? NaN : total / double(blocks.size());

      double sd = NaN;
      if (blocks.size() > 1) {
        double squares = 0.;
        for (double v : blocks)
          squares = squares + (v - mean) * (v - mean);
        sd = std::sqrt(squares / double(blocks.size() - 1));
      }
      const double pm =
          blocks.empty() ? NaN : sd / std::sqrt(double(blocks.size()));
      pairs.push_back({i, j, dist(centres[i], centres[j]), pm});
    }
  }

  text += "Distances (mm, \xC2\xB1 from " + std::to_string(BLOCKS) +
          " blocks, a lower bound):\n";
  for (size_t k = 0; k < pairs.size(); k += 5) {
    text += "  ";
    for (size_t m = k; m < std::min(k + 5, pairs.size()); ++m) {
      const PairDistance &p = pairs[m];
      text += (m == k ? "" : "   ") + std::to_string(p.i + 1) + "-" +
              std::to_string(p.j + 1) + " " + jsToFixed(p.d * 1000, 3) +
              " \xC2\xB1 " + jsToFixed(p.pm * 1000, 3);
    }
    text += "\n";
  }

  PairDistance closest = pairs[0];
  for (const PairDistance &p : pairs) {
    if (p.d < closest.d)
      closest = p;
  }

  std::vector<PairDistance> sortedD = pairs;
  std::stable_sort(
      sortedD.begin(), sortedD.end(),
      [](const PairDistance &a, const PairDistance &b) { return a.d < b.d; });
  double gapD = Infinity;
  PairDistance gapA = sortedD[0];
  PairDistance gapB = sortedD[0];
  for (size_t k = 1; k < sortedD.size(); ++k) {
    if (sortedD[k].d - sortedD[k - 1].d < gapD) {
      gapD = sortedD[k].d - sortedD[k - 1].d;
      gapA = sortedD[k - 1];
      gapB = sortedD[k];
    }
  }
  text += "Closest spheres: " + jsToFixed(closest.d * 1000, 2) + " mm apart (" +
          std::to_string(closest.i + 1) + "-" + std::to_string(closest.j + 1) +
          "). " + "Closest two distances differ by " +
          jsToFixed(gapD * 1000, 2) + " mm (" + std::to_string(gapA.i + 1) +
          "-" + std::to_string(gapA.j + 1) + " vs " +
          std::to_string(gapB.i + 1) + "-" + std::to_string(gapB.j + 1) +
          ").\n";

  std::string json = "{\n    \"units\": \"metres\",\n    \"markers\": [";
  for (size_t i = 0; i < layout.size(); ++i) {
    const Vec3 marker = {jsRounded(layout[i][0], 6), jsRounded(layout[i][1], 6),
                         jsRounded(layout[i][2], 6)};
    result.layout.push_back(marker);
    json += (i == 0 ? "\n" : ",\n") + std::string("        ") +
            jsonNumbers({marker[0], marker[1], marker[2]}, "        ");
  }
  json += layout.empty() ? "],\n" : "\n    ],\n";
  json += "    \"note\": \"Ball centres from cam_markers.csv, centred on their "
          "average. Type them into the UI in this order.\",\n";
  std::error_code error;
  const std::filesystem::path csvAbsolute =
      std::filesystem::absolute(job.csvName, error);
  const std::u8string source =
      (error ? std::filesystem::path(job.csvName) : csvAbsolute).u8string();
  json += "    \"source\": " +
          nlohmann::json(std::string(source.begin(), source.end()))
              .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) +
          ",\n";
  json += "    \"window\": " +
          jsonNumbers({window[0].time, window[windowTicks - 1].time}, "    ") +
          ",\n";

  std::vector<double> seenPercent;
  std::vector<double> wanderMm;
  for (size_t i = 0; i < kept.size(); ++i) {
    seenPercent.push_back(jsRounded(seenPercentOf(i), 1));
    wanderMm.push_back(jsRounded(wander[i] * 1000, 4));
  }
  json += "    \"seenPercent\": " + jsonNumbers(seenPercent, "    ") + ",\n";
  json += "    \"wander_mm\": " + jsonNumbers(wanderMm, "    ") + "\n}";

  result.text = text;
  result.usable = true;
  result.json = json;
  return result;
}
