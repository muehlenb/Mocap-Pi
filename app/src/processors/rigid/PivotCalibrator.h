#pragma once

#include <array>
#include <limits>
#include <string>
#include <vector>

#include "src/model/Channel.h"
#include "src/model/primitive/RigidBody.h"

/**
 * The pivot calibration of the host: the live port of
 * scripts/pivot_calibrate.mts (see StartPivot in Channel.h).
 *
 * Someone puts the tool's tip into a dimple (a small cone-shaped hole
 * that holds it in place) and swivels the handle around it. The tip is a
 * fixed point of the body, p in the body's coordinates, and it stays on
 * one point of the world, the pivot point q. Every found pose of the
 * body (rotation R and position t, body to world) gives 3 equations
 * R p + t = q for the 6 unknowns x = (p, q).
 *
 * Live, with the same work in every tick, it keeps the running sums of
 * the normal equations (the 6 equations whose solution is the
 * least-squares fit), with t taken relative to the first pose so that
 * the sums keep their precision:
 *   M += [R  -I]^T [R  -I]   (6x6)
 *   v += [R  -I]^T (-t)      (6)
 *   s += |t|^2
 * and solves M x = v. Then
 *   SSR = s - x^T v          (the sum of the squared misses)
 *   pivot RMS = sqrt(SSR / N)
 *   sigma^2 = SSR / (3N - 6)
 *   Cov = sigma^2 * M^-1 * N / N_eff
 * Cov, the covariance of x, says how far x may be off in each direction.
 * N counts the poses in the sums, N_eff only those that really differ
 * (see PIVOT_DISTINCT_DEGREES). The 95 % radius of the tip is
 * PIVOT_RADIUS_FACTOR times the square root of the largest eigenvalue of
 * the tip block of Cov (its top-left 3x3). It sees the noise and the
 * slipping of the poses, not errors of the camera calibration, so it is
 * a lower bound of the tip's error.
 *
 * Coverage, how far the handle leaned in each direction: the handle's
 * direction of a pose is R u, u pointing from the current tip to the
 * balls' centre (body coordinates). Its lean is its angle from the
 * average of these directions, its sector the direction it leans to, one
 * of PIVOT_SECTOR_COUNT around that average; each sector keeps its
 * largest lean. As the tip and the average change with every pose, the
 * coverage is computed again through all poses in the sums, at most
 * PIVOT_COVERAGE_POSES_PER_TICK of them per tick (a sweep); a new pose
 * counts in the coverage shown at once.
 *
 * Every found pose is also stored, in memory allocated at the start, for
 * the final solve of ApplyPivot (finalSolve), which is the script's.
 *
 * Used by the processing thread only (ProcessorCollection).
 */
class PivotCalibrator {
public:
    /**
     * A found pose of the body as the detector found it (RigidBody::pose):
     * R row by row (rotation[3 * row + column]) and t, in metres.
     * inSums: it went into the live sums (it is not a slip).
     */
    struct Pose {
        std::array<float, 9> rotation = {};
        std::array<float, 3> position = {};
        bool inSums = false;
    };

    /**
     * What tick() did with the pose of a tick.
     */
    enum class Added {
        /**
         * There was none: the body was not found.
         */
        NotFound,

        /**
         * Stored and added to the sums.
         */
        Stored,

        /**
         * Stored, but a slip: left out of the sums.
         */
        Slip,

        /**
         * Not stored: the memory allocated at the start is full.
         */
        Full
    };

    /**
     * The result of the final solve: the numbers pivot_calibrate.mts
     * prints, in metres and degrees. problem is "" or why there is no
     * result; the other fields are set only if it is "".
     */
    struct FinalFit {
        std::string problem;

        /**
         * Poses stored, and those used after the outlier rule dropped the
         * ones more than `limit` off the pivot point.
         */
        int foundPoses = 0;
        int usedPoses = 0;
        double limit = 0.;

        /**
         * The tip in the body's coordinates, the pivot point in the world.
         */
        std::array<double, 3> tip = {};
        std::array<double, 3> pivot = {};

        /**
         * How far the used poses put the tip from the pivot point: RMS,
         * and the 95th percentile.
         */
        double rms = 0.;
        double miss95 = 0.;

        /**
         * How far the handle leaned from its average direction (the
         * script's direction: from the tip to the body's origin): at most,
         * and for 95 % of the used poses.
         */
        double leanMax = 0.;
        double lean95 = 0.;

        /**
         * The script's WARNING lines for these numbers.
         */
        std::vector<std::string> warnings;
    };

    /**
     * Starts a run for a body with these balls (its definition): clears
     * everything and allocates the memory for PIVOT_MAX_POSES poses.
     * Throws std::bad_alloc if there is none; the calibrator is then
     * cleared.
     */
    void start(const std::vector<RigidBodyMarker>& markers);

    /**
     * Ends a run and frees its memory.
     */
    void clear();

    /**
     * Does the body still have the balls it had at the start? If not, the
     * stored poses mean something else now.
     */
    bool hasStartBalls(const RigidBody& body) const;

    /**
     * Every tick of a run: the body's pose (body to world) if the
     * detector found it in the tick, else nullptr. Stores it, adds it to
     * the sums unless it is a slip, solves the sums again and goes on
     * with the coverage. The same work in every tick, and no allocation.
     */
    Added tick(double timestamp, const Mat4f* pose);

    /**
     * Copies the counts, the live numbers, the coverage, the light and
     * the hint into `data`; its other fields stay.
     */
    void fill(PivotCalibrationData& data) const;

    /**
     * The final solve of pivot_calibrate.mts on all stored poses, its
     * outlier rule included. Only for ApplyPivot: its work grows with the
     * stored poses.
     */
    FinalFit finalSolve() const;

    /**
     * The balls relative to the tip, as the script computes them for
     * tool_tip.json: each ball minus the tip, with 6 decimals.
     */
    static std::vector<std::array<double, 3>> ballsFromTip(const std::vector<RigidBodyMarker>& markers, const FinalFit& fit);

    /**
     * tool_tip.json as pivot_calibrate.mts writes it (JSON.stringify with
     * an indent of 4, numbers rounded as there).
     */
    static std::string toolTipJson(const FinalFit& fit, const std::vector<std::array<double, 3>>& balls, const std::string& note, const std::string& source);

    /**
     * The lines pivot_calibrate.mts prints for this fit. The first one,
     * and the one before the balls, name the body instead of the files.
     */
    static std::string report(const FinalFit& fit, const std::string& label, const std::vector<std::array<double, 3>>& balls, const std::string& writtenPath);

private:
    /**
     * The directions of the coverage, fixed for one sweep, each of length
     * 1: u in the body (from the tip to the balls' centre), the average
     * handle direction in the world, and the middles of sector 0 and of
     * the sector a quarter turn on, in the world.
     */
    struct Frame {
        bool valid = false;
        std::array<double, 3> handle = {};
        std::array<double, 3> mean = {};
        std::array<double, 3> first = {};
        std::array<double, 3> second = {};
    };

    Added store(double timestamp, const Mat4f& pose);
    void addToSums(const Pose& pose);
    void solveLive();
    bool makeFrame(Frame& frame);
    void updateCoverage(const Pose* newPose);
    static void foldPose(const Pose& pose, const Frame& frame, std::array<double, PIVOT_SECTOR_COUNT>& leans);
    static void nameSector(const Frame& frame, int sector, char (&name)[PIVOT_SECTOR_NAME_SIZE]);

    /**
     * The balls of the body at the start, and their centre, in the body's
     * coordinates.
     */
    std::vector<Vec4f> balls;
    std::array<double, 3> centre = {};

    /**
     * The stored poses, at most PIVOT_MAX_POSES (the capacity reserved at
     * the start).
     */
    std::vector<Pose> poses;

    /**
     * Times (tick.timestamp, in seconds) of the first and the last stored
     * pose, of the newest tick, and of the newest slip (none: minus
     * infinity); and the number of slips.
     */
    double firstTimestamp = 0.;
    double lastTimestamp = 0.;
    double nowTimestamp = 0.;
    double lastSlipTimestamp = -std::numeric_limits<double>::infinity();
    int slipCount = 0;

    /**
     * The live sums: t is taken relative to firstPosition, the position of
     * the first stored pose. sumCount is N, distinctCount N_eff, and
     * lastDistinct the rotation of the last pose N_eff counted.
     */
    std::array<double, 3> firstPosition = {};
    double sumM[6][6] = {};
    double sumV[6] = {};
    double sumS = 0.;
    int sumCount = 0;
    int distinctCount = 0;
    double lastDistinct[3][3] = {};

    /**
     * The live numbers of the last solve: live once N_eff has reached
     * PIVOT_MIN_DISTINCT_POSES; determined if M could be inverted. The tip
     * is in the body's coordinates, the pivot point in the world (not
     * relative to firstPosition), rms and radius in metres.
     */
    bool live = false;
    bool determined = false;
    std::array<double, 3> tip = {};
    std::array<double, 3> pivot = {};
    double rms = 0.;
    double radius = 0.;

    /**
     * The coverage: shown, from the last finished sweep plus the poses
     * added since; and the sweep going on, through the stored poses
     * sweepNext to sweepEnd. referenceAxis is the world axis (0: x, 1: y,
     * 2: z) that sector 0 points to, chosen once per run (-1: not yet).
     */
    Frame shownFrame;
    std::array<double, PIVOT_SECTOR_COUNT> shownLean = {};
    Frame sweepFrame;
    std::array<double, PIVOT_SECTOR_COUNT> sweepLean = {};
    bool sweepRunning = false;
    int sweepNext = 0;
    int sweepEnd = 0;
    int referenceAxis = -1;
};
