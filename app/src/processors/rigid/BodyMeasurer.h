#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "src/model/primitive/RawMarker.h"

/**
 * Measures where the balls sit on a body that lies still (step H3): the
 * host's port of scripts/measure_body.mts, which stays the reference. A
 * measurement writes the points it used to measured_body_points.csv; the
 * script, run on that file with the same options, prints the same lines
 * and writes the same measured_body.json.
 *
 * It has two parts, for two threads:
 * - BodyMeasurer records. The processing thread copies each tick's time and
 *   triangulated points into memory allocated when the measurement starts:
 *   no allocation, no file access and no console output per tick.
 * - BodyMeasurer::measure computes, once, after the recording. It can take
 *   longer than a tick, so it runs on a worker thread of its own (see
 *   ProcessorCollection::processMeasureBody) and touches nothing but its
 *   job: no model, no channel, no member of the ProcessorCollection.
 */

/**
 * The recording of a body measurement: per tick its time (tick.timestamp,
 * in seconds) and its triangulated points (tick.markers, in metres), in the
 * order of the ticks.
 */
struct BodyRecording {
    struct Tick {
        double time = 0.;

        /**
         * The tick's points: points[firstPoint] to
         * points[firstPoint + pointCount - 1].
         */
        size_t firstPoint = 0;
        size_t pointCount = 0;
    };

    std::vector<Tick> ticks;

    /**
     * x, y and z of each point, as RawMarker::position holds them.
     */
    std::vector<std::array<float, 3>> points;
};

/**
 * One computation: a recording and the options of measure_body.mts.
 */
struct BodyMeasurementJob {
    BodyRecording recording;

    /**
     * Length of the stillest window in seconds (the script's --seconds).
     */
    double windowSeconds = 2.;

    /**
     * Keep the `count` spheres seen most (the script's --count N); 0: keep
     * the spheres seen in at least 50 % of the window's ticks.
     */
    int count = 0;

    /**
     * The CSV the recording is written to, in the working directory, by
     * the name the first printed line gives it (as if the script had been
     * started there on it), and its header line, MarkerLogger::FILE_HEADER.
     * "source" in measured_body.json is its absolute path, as the script's
     * path.resolve gives it.
     */
    std::string csvName;
    std::string csvHeader;

    /**
     * Number of the measurement, handed back in the result.
     */
    int measurement = 0;
};

/**
 * The result of a computation.
 */
struct BodyMeasurement {
    int measurement = 0;

    /**
     * Ticks of the recording, all of them written to the CSV.
     */
    size_t tickCount = 0;

    /**
     * "" or why the CSV could not be written. The steps run either way,
     * on the recording in memory.
     */
    std::string csvProblem;

    /**
     * What measure_body.mts prints for these points, line by line, without
     * its last line ("Wrote ..."): the host writes measured_body.json only
     * when asked to. Where the script stops with an ERROR line, that line
     * is all.
     */
    std::string text;

    /**
     * Did the steps get to the end (no ERROR)? Then json is
     * measured_body.json as the script writes it, and layout its "markers":
     * the centres of the kept spheres centred on their average, in metres
     * with 6 decimals, in the order printed.
     */
    bool usable = false;
    std::string json;
    std::vector<std::array<double, 3>> layout;

    /**
     * How long measure took, CSV included, in milliseconds.
     */
    double durationMs = 0.;
};

class BodyMeasurer {
public:
    /**
     * Memory allocated at the start for the points, on average per tick.
     * More points than that end the recording early (Recorded::Full).
     */
    static constexpr size_t POINTS_PER_TICK = 64;

    /**
     * What record did with a tick.
     */
    enum class Recorded {
        /**
         * Recorded; the recording goes on.
         */
        Yes,

        /**
         * Not recorded: the tick lies the chosen seconds or more after the
         * first tick recorded. The recording is complete.
         */
        TimeUp,

        /**
         * Not recorded: it does not fit the memory allocated at the start
         * (the processing rate went up, or there were very many points).
         * The recording ends here.
         */
        Full
    };

    /**
     * Processing thread: starts a recording of `recordSeconds` and
     * allocates its memory, for `recordSeconds` at `ticksPerSecond` with a
     * quarter to spare, and POINTS_PER_TICK points per tick. The previous
     * recording, if any, is let go.
     */
    void start(double recordSeconds, double ticksPerSecond);

    /**
     * Processing thread, once per tick while recording: copies the tick's
     * time and the positions of its triangulated points, if it is in time
     * and fits. Allocates nothing.
     */
    Recorded record(double timestamp, const std::vector<RawMarker>& markers);

    /**
     * The recording, moved out; the recorder is empty afterwards.
     */
    BodyRecording take();

    /**
     * Lets the recording and its memory go.
     */
    void clear();

    /**
     * Ticks recorded so far, and the time from the first of them to the
     * last in seconds.
     */
    size_t tickCount() const;
    double recordedSeconds() const;

    /**
     * Any thread: writes job.recording to the CSV as the MarkerLogger
     * writes cam_markers.csv, reads that text back as the script reads the
     * file, then runs the steps of measure_body.mts on it, in the same order
     * and with the same constants. Uses nothing but `job`.
     */
    static BodyMeasurement measure(BodyMeasurementJob job);

private:
    BodyRecording recording;

    /**
     * The seconds to record, as start was given them.
     */
    double chosenSeconds = 0.;

    /**
     * measure without the timing.
     */
    static BodyMeasurement measureSteps(BodyMeasurementJob job);
};
