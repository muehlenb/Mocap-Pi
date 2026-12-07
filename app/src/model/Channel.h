#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <variant>
#include <vector>

/**
 * The channel between the UI thread and the processing thread. It is
 * the only place where these two threads exchange data:
 *
 * - Commands go from the UI to processing. The UI posts them at any
 *   time; the processing thread takes all of them at the start of its
 *   next tick and applies them in the order they were posted.
 * - A snapshot goes from processing to the UI. At the end of every
 *   tick the processing thread publishes a struct of plain values; the
 *   UI takes the latest one once per frame and only reads it.
 *
 * To add a command: add a struct below, add it to Command and add a
 * ProcessorCollection::applyCommand for it. To add a value for the UI:
 * add a field to Snapshot and fill it in
 * ProcessorCollection::publishSnapshot.
 */

/**
 * Command: counts up the ping counter in the snapshot (to check that
 * commands arrive).
 */
struct Ping {};

/**
 * Command: resets the counters in the snapshot that add up over the
 * run: the ping counter and every statistic of the Stats pane (see
 * StatsData). The tick number keeps counting, so every tick keeps its
 * own number.
 */
struct ResetStats {};

/**
 * Command: switches a camera on or off for triangulation. cameraId is
 * the camera's unique id as the frames carry it (CameraFrame::uniqueCamID,
 * the key in DataModel::cameras). The processing thread sets the camera's
 * Camera::ignore from it, and the triangulator leaves out the blobs of an
 * ignored camera from that tick on. The calibration is not touched, so a
 * camera switched back on gives the same tracking as before.
 */
struct SetCameraEnabled {
    int cameraId = -1;
    bool enabled = true;
};

/**
 * Limits of a rigid body as the commands below carry it and a snapshot
 * shows it: BODY_MIN_BALLS to BODY_MAX_BALLS balls, at most
 * BODY_MAX_COUNT bodies, and a name of at most BODY_NAME_SIZE - 1 bytes
 * (UTF-8, as ImGui uses it). The processing thread refuses a command
 * outside them, so the pane can show, edit and remove every body.
 */
constexpr int BODY_MIN_BALLS = 3;
constexpr int BODY_MAX_BALLS = 8;
constexpr int BODY_MAX_COUNT = 16;
constexpr int BODY_NAME_SIZE = 32;

/**
 * `name` cut to at most `maxBytes` bytes, never inside a UTF-8
 * character, so that it fits the body name of a command or a snapshot.
 */
inline std::string cutBodyName(const std::string& name, size_t maxBytes = BODY_NAME_SIZE - 1){
    if(name.size() <= maxBytes)
        return name;

    // Back to the first byte of the character the cut would split (its
    // other bytes look like 10xxxxxx):
    size_t end = maxBytes;
    while(end > 0 && (static_cast<unsigned char>(name[end]) & 0xC0) == 0x80)
        --end;
    return name.substr(0, end);
}

/**
 * A ball of a body's definition: its centre in the body's own
 * coordinates, in metres. The origin of these coordinates is the point
 * the host tracks as the body's tip.
 */
struct BodyBall {
    float x = 0.f;
    float y = 0.f;
    float z = 0.f;
};

/**
 * Declared in full in DataModel.h, which includes this file first. A
 * RigidBodyDefinitionMode{} is its first value, ToolTipOrigin.
 */
enum class RigidBodyDefinitionMode;

/**
 * Command: adds a rigid body with these balls at the end of
 * DataModel::rigidBodies, with tracking on. The processing thread gives
 * it a new id (RigidBody::id), rounds the balls to 6 decimals and makes
 * the name unique (" 2", " 3", ... after a name in use), then saves
 * bodies.json. It refuses the command, with a message in
 * BodyListData::status, if there are BODY_MAX_COUNT bodies already or
 * the balls are not BODY_MIN_BALLS to BODY_MAX_BALLS positions within
 * BODY_MAX_COORDINATE (RigidBody.h) of the origin.
 */
struct AddBody {
    char name[BODY_NAME_SIZE] = {};
    int ballCount = 0;
    std::array<BodyBall, BODY_MAX_BALLS> balls;
};

/**
 * Command: replaces the balls of the body with this id (RigidBody::id);
 * its name, id and tracking stay. It first stops a redefinition of that
 * body (see RedefineBody), which would overwrite the new balls, then
 * saves bodies.json. An unknown id changes nothing; balls are refused
 * as for AddBody.
 */
struct ReplaceBodyBalls {
    int bodyId = -1;
    int ballCount = 0;
    std::array<BodyBall, BODY_MAX_BALLS> balls;
};

/**
 * Command: removes the body with this id, stopping a redefinition of
 * it, then saves bodies.json. An unknown id changes nothing.
 */
struct RemoveBody {
    int bodyId = -1;
};

/**
 * Command: renames the body with this id, made unique as for AddBody,
 * then saves bodies.json. An unknown id or an empty name changes
 * nothing.
 */
struct RenameBody {
    int bodyId = -1;
    char name[BODY_NAME_SIZE] = {};
};

/**
 * Command: switches tracking of the body with this id on or off
 * (RigidBody::isTracked). Not saved: bodies.json has no field for it,
 * and a body loaded from it starts with tracking on. An unknown id
 * changes nothing.
 */
struct SetBodyTracked {
    int bodyId = -1;
    bool tracked = true;
};

/**
 * Command: makes the RigidBodyDefiner work on the body with this id
 * (-1: on none) in this mode (DataModel::redefineRigidBody and
 * redefineRigidBodyMode). A run that changed its body is saved to
 * bodies.json once, when it ends: when the definer moves to another
 * body or to none, or its body is replaced or removed. An unknown id
 * changes nothing.
 */
struct RedefineBody {
    int bodyId = -1;
    RigidBodyDefinitionMode mode{};
};

/**
 * Limits of the calibration files as LoadCalibration names them and a
 * snapshot lists them (see CalibrationFileListData): a name of at most
 * CALIBRATION_FILE_NAME_SIZE - 1 bytes (UTF-8, as ImGui uses it), at
 * most CALIBRATION_FILE_MAX_COUNT files in the list, and files of at most
 * CALIBRATION_FILE_MAX_BYTES. A camera array is a few KB; a larger .json
 * file is something else and is not read.
 */
constexpr int CALIBRATION_FILE_NAME_SIZE = 96;
constexpr int CALIBRATION_FILE_MAX_COUNT = 32;
constexpr std::uintmax_t CALIBRATION_FILE_MAX_BYTES = 256 * 1024;

/**
 * Length of the status lines of CalibrationFileListData and
 * RecordingData, with their closing zero.
 */
constexpr int FILE_STATUS_SIZE = 256;

/**
 * Command: lists the calibration files for the Calibration pane (see
 * CalibrationFileListData). The processing thread reads the .json files
 * of the host's working directory while it applies this command; no
 * tick reads them otherwise.
 */
struct ListCalibrationFiles {};

/**
 * Command: makes the camera array in this .json file of the host's
 * working directory the calibration of the cameras, from the tick that
 * applies the command on, as if the host had started with that file as
 * calibration.json: the cameras in it get their calibration from it,
 * every other camera has none. The processing thread reads the file once
 * and checks that it is the camera array calibration.json holds (see
 * readCameraArray in ProcessorCollection.cpp). It refuses a file that
 * fails the check, and the command while a calibration runs (collecting
 * observations or optimizing); then nothing changes. Either way
 * CalibrationFileListData::status says what happened. calibration.json
 * is not written, so a restart still starts with it.
 */
struct LoadCalibration {
    char fileName[CALIBRATION_FILE_NAME_SIZE] = {};
};

/**
 * Command: starts a new recording of the CSV files the host writes
 * (cam_markers.csv, cam_rigidBodies.csv, cam_groundTruthErrors.csv, see
 * their loggers). The processing thread closes them, renames each one
 * that is there to <name>_<yyyy-mm-dd_hh-mm-ss>.csv (local time, one
 * stamp for all three, "_2", "_3", ... added if a name is taken) and
 * opens fresh ones with their header lines; the rows of the tick that
 * applies the command already go into the fresh files. If a file cannot
 * be renamed (open in another program, say), the command is refused: the
 * files renamed so far get their names back and the recording goes on
 * in them. RecordingData::status says what happened.
 */
struct NewRecording {};

/**
 * Limits of a body measurement (see StartMeasureBody): it records
 * MEASURE_BODY_MIN_SECONDS to MEASURE_BODY_MAX_SECONDS, and its stillest
 * window is MEASURE_BODY_WINDOW_SECONDS long, measure_body.mts's default
 * --seconds, so that the script needs no --seconds on the same points. A
 * recording shorter than the window has no full window.
 */
constexpr float MEASURE_BODY_MIN_SECONDS = 2.f;
constexpr float MEASURE_BODY_MAX_SECONDS = 60.f;
constexpr double MEASURE_BODY_WINDOW_SECONDS = 2.0;

/**
 * The files of a body measurement, in the host's working directory: the
 * points it used, as the script reads cam_markers.csv, and its result as
 * the script writes it (only on SaveMeasuredBody).
 */
constexpr const char* MEASURED_BODY_POINTS_FILE_NAME = "measured_body_points.csv";
constexpr const char* MEASURED_BODY_FILE_NAME = "measured_body.json";

/**
 * Command: starts a body measurement, the host's port of
 * scripts/measure_body.mts (see BodyMeasurer.h). From the tick that
 * applies it on, the processing thread copies each tick's time and
 * triangulated points into memory allocated now, for `seconds` from the
 * first tick recorded. When the time is up, a worker thread writes the
 * points to measured_body_points.csv and runs the script's steps on them,
 * with `count` as the script's --count N: keep the N spheres seen most (0:
 * keep the spheres seen in at least 50 % of the window's ticks). A
 * measurement that is recording starts over. Refused, with a message in
 * MeasureBodyData::status, for `seconds` outside MEASURE_BODY_MIN_SECONDS
 * to MEASURE_BODY_MAX_SECONDS, a `count` below 0, and while the last
 * computation still runs.
 */
struct StartMeasureBody {
    float seconds = 5.f;
    int count = 0;
};

/**
 * Command: stops a body measurement that is recording or computing. A
 * recording is let go. A computation cannot be stopped half-way, so its
 * result is thrown away when it comes (it may have written
 * measured_body_points.csv by then). Otherwise it changes nothing.
 */
struct CancelMeasureBody {};

/**
 * Command: writes the result of the body measurement with this number
 * (MeasureBodyData::measurement) to measured_body.json in the working
 * directory, in measure_body.mts's format, replacing the file. Refused if
 * that measurement is no longer the one shown or found no body.
 */
struct SaveMeasuredBody {
    int measurement = 0;
};

/**
 * The constants of the pivot calibration (see StartPivot and
 * PivotCalibrator.h), all in this one place. Lengths are in metres,
 * times in seconds, angles in degrees.
 *
 * These are tuned in step H4's Done when and on the real tool:
 */

/**
 * N_eff, the number of poses that really differ, counts a pose only if
 * its rotation differs by at least this from the last pose it counted:
 * 1 degree. Neighbouring poses at 120 Hz are nearly the same pose;
 * counting them all would make the uncertainty shrink too fast.
 */
constexpr double PIVOT_DISTINCT_DEGREES = 1.0;

/**
 * The live numbers are shown once N_eff reaches this; before that the
 * pane shows "collecting".
 */
constexpr int PIVOT_MIN_DISTINCT_POSES = 10;

/**
 * The 95 % radius of the tip is this times the square root of the
 * largest eigenvalue of the tip block of the covariance: the 95 %
 * ellipsoid of a normal distribution in 3 dimensions reaches 2.8
 * standard deviations along its longest axis (2.8 is about the square
 * root of 7.81, the 95 % point of a chi-squared distribution with 3
 * degrees of freedom).
 */
constexpr double PIVOT_RADIUS_FACTOR = 2.8;

/**
 * The light is green when every sector of the coverage has leaned at
 * least this far from the average direction of the handle: 15 degrees...
 */
constexpr double PIVOT_GREEN_LEAN_DEGREES = 15.0;

/**
 * ...and the 95 % radius of the tip is at most this: 0.15 mm, in metres.
 */
constexpr double PIVOT_GREEN_RADIUS = 0.00015;

/**
 * A slip is a new pose that puts the tip farther from the pivot point
 * than the larger of this, 1 mm in metres...
 */
constexpr double PIVOT_SLIP_MIN_DISTANCE = 0.001;

/**
 * ...and this many times the pivot RMS. It is left out of the live sums.
 */
constexpr double PIVOT_SLIP_RMS_FACTOR = 5.0;

/**
 * Slips are looked for only from this long after the first pose on: 2 s
 * (before that, the pivot point is not known well enough)...
 */
constexpr double PIVOT_SLIP_GRACE_SECONDS = 2.0;

/**
 * ...and a slip keeps the light red for this long: 2 s.
 */
constexpr double PIVOT_SLIP_RED_SECONDS = 2.0;

/**
 * The poses stored for the final solve, in memory allocated at
 * StartPivot: about 100 s at 120 ticks per second. When it is full, the
 * run stops.
 */
constexpr int PIVOT_MAX_POSES = 12000;

/**
 * Not named in the step, but needed for it:
 */

/**
 * The coverage ring has this many sectors: the directions around the
 * average direction of the handle, 45 degrees each.
 */
constexpr int PIVOT_SECTOR_COUNT = 8;

/**
 * The coverage is computed again through the stored poses for the newest
 * tip, at most this many poses per tick, so that a tick's work does not
 * grow with the run: 12,000 poses take 50 ticks (0.4 s).
 */
constexpr int PIVOT_COVERAGE_POSES_PER_TICK = 240;

/**
 * The tip counts as undetermined while the smallest eigenvalue of M is
 * not above this share of its largest, so that M cannot be inverted: when
 * the handle only turned about one axis. A guard against rounding, far
 * below what a tilt of 1 degree gives (about 1e-4).
 */
constexpr double PIVOT_MIN_EIGENVALUE_RATIO = 1e-9;

/**
 * The final solve of ApplyPivot is pivot_calibrate.mts's; these must
 * stay equal to the script's numbers:
 */

/**
 * It needs at least this many found poses (1 s).
 */
constexpr int PIVOT_FINAL_MIN_POSES = 120;

/**
 * It drops the poses that miss the pivot point by more than the larger
 * of this many times the median miss...
 */
constexpr double PIVOT_FINAL_MEDIAN_FACTOR = 4.0;

/**
 * ...and this, 0.25 mm in metres, then fits again...
 */
constexpr double PIVOT_FINAL_MIN_LIMIT = 0.00025;

/**
 * ...at most this many times.
 */
constexpr int PIVOT_FINAL_ROUNDS = 5;

/**
 * It warns when the pivot RMS is above this, 1 mm (no pivot recording)...
 */
constexpr double PIVOT_FINAL_WARN_RMS_HIGH = 0.001;

/**
 * ...or above this, 0.3 mm (the tip moved in the dimple)...
 */
constexpr double PIVOT_FINAL_WARN_RMS = 0.0003;

/**
 * ...and when 95 % of the poses leaned less than this: 10 degrees.
 */
constexpr double PIVOT_FINAL_WARN_LEAN_DEGREES = 10.0;

/**
 * It measures the lean on the direction from the tip to the body's
 * origin, or on the body's z axis if the tip is closer than this to the
 * origin: 1 mm.
 */
constexpr double PIVOT_FINAL_MIN_TIP_LENGTH = 0.001;

/**
 * The file ApplyPivot writes in the working directory, where the script
 * writes it next to the CSV.
 */
constexpr const char* TOOL_TIP_FILE_NAME = "tool_tip.json";

/**
 * Lengths of the texts of PivotCalibrationData, with their closing zero.
 */
constexpr int PIVOT_SECTOR_NAME_SIZE = 12;
constexpr int PIVOT_HINT_SIZE = 160;
constexpr int PIVOT_RESULT_TEXT_SIZE = 2048;

/**
 * Command: starts a pivot calibration of the body with this id
 * (RigidBody::id), the host's live port of scripts/pivot_calibrate.mts
 * (see PivotCalibrator.h): someone has put the tool's tip into a dimple
 * and swivels the handle around it. From the tick that applies the
 * command on, every tick in which the detector finds the body stores its
 * pose, in memory for PIVOT_MAX_POSES poses allocated now, and updates
 * the live numbers of PivotCalibrationData. A run that is going on
 * starts over. Refused, with a message in PivotCalibrationData::status,
 * for an unknown body, a body without BODY_MIN_BALLS to BODY_MAX_BALLS
 * balls (ApplyPivot could not replace them), and the body the
 * RigidBodyDefiner works on.
 */
struct StartPivot {
    int bodyId = -1;
};

/**
 * Command: stops storing poses. The stored poses and their live numbers
 * stay, so ApplyPivot can still use them; StartPivot starts over.
 * Otherwise it changes nothing.
 */
struct StopPivot {};

/**
 * Command: the final solve of pivot_calibrate.mts, its outlier rule
 * included, on the stored poses of a run that is recording or stopped.
 * Writes tool_tip.json in the working directory in the script's format,
 * then replaces the balls of the body by the balls relative to the tip,
 * through the handler of ReplaceBodyBalls: the host then tracks the tip.
 * That ends the run. Refused, with nothing changed, for fewer than
 * PIVOT_FINAL_MIN_POSES stored poses, poses that do not determine the
 * tip, or a tool_tip.json that cannot be written (the run stays); and if
 * the body was removed or got other balls since StartPivot (the run
 * ends).
 */
struct ApplyPivot {};

/**
 * Every change the UI can make to the processing state. A command is
 * one of these small structs of plain values (never a lambda), so this
 * is the complete list. ProcessorCollection::applyCommands dispatches
 * with std::visit, so a command without a matching applyCommand does
 * not compile.
 */
using Command = std::variant<Ping, ResetStats, SetCameraEnabled, AddBody, ReplaceBodyBalls, RemoveBody, RenameBody, SetBodyTracked, RedefineBody, ListCalibrationFiles, LoadCalibration, NewRecording, StartMeasureBody, CancelMeasureBody, SaveMeasuredBody, StartPivot, StopPivot, ApplyPivot>;

/**
 * Upper bounds of the view layers in a snapshot. They keep every snapshot
 * the same size: what goes beyond a bound is left out and only counted.
 */
constexpr int SNAPSHOT_MAX_RAYS = 256;
constexpr int SNAPSHOT_MAX_POINTS = 256;
constexpr int SNAPSHOT_MAX_BODIES = 16;
constexpr int SNAPSHOT_MAX_BALLS_PER_BODY = 8;
constexpr int SNAPSHOT_MAX_GROUND_TRUTH = 256;

/**
 * Upper bound of the cameras in a snapshot. Cameras beyond it are left
 * out and only counted, as with the view layers.
 */
constexpr int SNAPSHOT_MAX_CAMERAS = 16;

/**
 * Entries of the tip trail: 2 s at the default 120 ticks per second.
 */
constexpr int SNAPSHOT_TIP_TRAIL_LENGTH = 240;

/**
 * A position in world coordinates (the room's coordinate system), in
 * metres.
 */
struct SnapshotPosition {
    float x = 0.f;
    float y = 0.f;
    float z = 0.f;
};

/**
 * The ray of one blob: from its camera's centre 1.5 m along the
 * direction that CameraCalibration::getRay gives for the blob.
 */
struct SnapshotRay {
    SnapshotPosition start;
    SnapshotPosition end;
};

/**
 * A point that the triangulation found.
 */
struct SnapshotPoint {
    SnapshotPosition position;

    /**
     * Did a rigid body found in the tick use this point for its pose? A
     * point in no body is a candidate ghost: rays of two different balls
     * that cross by chance.
     */
    bool inBody = false;

    /**
     * Is the marker highlighted (see Marker::isSelected)?
     */
    bool isSelected = false;
};

/**
 * A rigid body of DataModel::rigidBodies.
 */
struct SnapshotBody {
    /**
     * Label of the body (cut to 31 characters).
     */
    char label[32] = {};

    /**
     * Was the body found in the tick? Pose, tip and balls are set only
     * if it was.
     */
    bool bodyFound = false;

    /**
     * Pose (body to world) as the 16 values of Mat4f::data.
     */
    float pose[16] = {};

    /**
     * The tip: the origin of the body. For a body defined in the Tool Tip
     * Origin mode, that is the pivot point.
     */
    SnapshotPosition tip;

    /**
     * The balls of the body's definition, placed by the pose.
     */
    int ballCount = 0;
    std::array<SnapshotPosition, SNAPSHOT_MAX_BALLS_PER_BODY> balls;
};

/**
 * One entry of the tip trail.
 */
struct SnapshotTrailEntry {
    SnapshotPosition tip;

    /**
     * Was the body found in that tick? If not, the trail has a gap there.
     */
    bool bodyFound = false;
};

/**
 * What the view layers draw (see ViewPaneUI.h). Each list holds its
 * first entries up to its bound: ...Count is how many it holds, ...Total
 * how many the tick had.
 */
struct ViewLayerData {
    /**
     * One ray per blob of the valid camera frames, built as
     * RawMarkerTriangulator::getAllRays builds them.
     * Like triangulation, it leaves out the cameras switched off.
     */
    int rayCount = 0;
    int rayTotal = 0;
    std::array<SnapshotRay, SNAPSHOT_MAX_RAYS> rays;

    /**
     * The triangulated points, in the order of tick.markers.
     */
    int pointCount = 0;
    int pointTotal = 0;
    std::array<SnapshotPoint, SNAPSHOT_MAX_POINTS> points;

    /**
     * The rigid bodies, in the order of DataModel::rigidBodies.
     */
    int bodyCount = 0;
    int bodyTotal = 0;
    std::array<SnapshotBody, SNAPSHOT_MAX_BODIES> bodies;

    /**
     * The tip of one body over the last 2 s, oldest first: the first body
     * in DataModel::rigidBodies with tracking on. tipTrailBody is its
     * index there (-1: no such body).
     */
    int tipTrailBody = -1;
    int tipTrailCount = 0;
    std::array<SnapshotTrailEntry, SNAPSHOT_TIP_TRAIL_LENGTH> tipTrail;

    /**
     * The true positions of the balls, when the data has them (synthetic
     * data); groundTruthTotal is 0 when it has none.
     */
    int groundTruthCount = 0;
    int groundTruthTotal = 0;
    std::array<SnapshotPosition, SNAPSHOT_MAX_GROUND_TRUTH> groundTruth;

    /**
     * Time the processing thread took to collect these layers in the
     * tick, in milliseconds (part of tickDurationMs).
     */
    float collectDurationMs = 0.f;
};

/**
 * One camera of DataModel::cameras: whether triangulation uses it and
 * what it has sent. The frames counted are the ones that arrived in the
 * camera's buffer, not the tick's interpolated frames.
 */
struct SnapshotCamera {
    /**
     * Unique id of the camera, as in SetCameraEnabled.
     */
    int cameraId = -1;

    /**
     * Does triangulation use the camera? False while Camera::ignore is
     * set.
     */
    bool enabled = true;

    /**
     * Frames that came in during the last second. A frame counts from
     * the tick in which the processing thread first finds it in the
     * buffer, at most one tick after it arrived.
     */
    int framesPerSecond = 0;

    /**
     * Has the camera sent a frame yet? blobCount and lastFrameAgeMs are
     * set only if it has.
     */
    bool hasFrame = false;

    /**
     * Blobs in its newest frame (after the masks).
     */
    int blobCount = 0;

    /**
     * Age of its newest frame in milliseconds: host time at the end of the
     * tick minus the time the frame was recorded (both on the host clock,
     * see CameraFrame::timestamp).
     */
    float lastFrameAgeMs = 0.f;
};

/**
 * The constants of the statistics of the Stats pane (see StatsData),
 * all in this one place. Lengths are in metres, times in seconds.
 */

/**
 * The "Last 2 s" column covers the ticks of the last 2 s...
 */
constexpr double STATS_WINDOW_SECONDS = 2.0;

/**
 * ...that a ring of this many ticks holds: 2 s at the default 120 ticks
 * per second. Above 120 ticks per second the ring, and so the column,
 * covers less than 2 s.
 */
constexpr int STATS_RING_LENGTH = 240;

/**
 * Jitter is the RMS distance of the tip from its own mean over this
 * time (RMS, root mean square: the square root of the mean of the
 * squared distances)...
 */
constexpr double STATS_JITTER_SECONDS = 0.5;

/**
 * ...counted only while that mean moves slower than this: 1 mm per
 * second, in metres per second...
 */
constexpr double STATS_STILL_SPEED = 0.001;

/**
 * ...and only when the body was found in at least this many ticks of
 * the last 0.5 s and of the 0.5 s before (a single position has no
 * spread to measure).
 */
constexpr int STATS_JITTER_MIN_FOUND_TICKS = 2;

/**
 * With ground truth, a point farther than this from every true ball is
 * a true ghost, and a true ball with no point this close is a true
 * miss: 2 mm, in metres.
 */
constexpr float STATS_TRUTH_DISTANCE = 0.002f;

/**
 * The histogram behind the percentiles since Reset spans 0 to this:
 * 5 mm, in metres...
 */
constexpr float STATS_HISTOGRAM_RANGE = 0.005f;

/**
 * ...in this many bins of equal width (0.01 mm each), followed by one
 * overflow bin that takes every larger value.
 */
constexpr int STATS_HISTOGRAM_BINS = 500;

/**
 * The percentile the pane shows: P99, as in the goal of a tip error of
 * 0.5 mm or less in 99 of 100 ticks.
 */
constexpr int STATS_PERCENTILE = 99;

/**
 * What the tip did in a tick, as far as the jitter is concerned.
 */
enum class StatsTipState {
    /**
     * No body with tracking on.
     */
    NoBody,

    /**
     * The body was not found in the tick.
     */
    Lost,

    /**
     * Found, but in fewer than STATS_JITTER_MIN_FOUND_TICKS ticks of the
     * last 0.5 s or of the 0.5 s before (so always in the first 0.5 s
     * after Reset).
     */
    TooFew,

    /**
     * Found, but the mean of its tip moved at STATS_STILL_SPEED or
     * faster: no jitter is counted.
     */
    Moving,

    /**
     * Found and still: the tick has a jitter value. It counts in the
     * columns once the tick is 0.5 s old, and only if no tick since then
     * was Moving: the start of a motion shows as Moving only after a
     * while (about 0.3 s at 5 mm/s, 0.5 s at 2 mm/s), and its first
     * ticks would raise the jitter.
     */
    Still
};

/**
 * The jitter or the tip error over the ticks of one column of the Stats
 * pane, in metres. count is how many ticks gave a value; the other
 * fields are set only if it is not 0.
 */
struct StatsSummary {
    uint64_t count = 0;
    float mean = 0.f;

    /**
     * Root mean square: the square root of the mean of the squared
     * values.
     */
    float rms = 0.f;

    /**
     * The STATS_PERCENTILE-th percentile by nearest rank, as the
     * GroundTruthEvaluator computes its P99: the smallest value that at
     * least STATS_PERCENTILE percent of the values do not exceed. Over
     * the last 2 s it is exact. Since Reset it comes from the histogram:
     * the upper edge of the bin it lies in, at most one bin (0.01 mm)
     * above the exact value and never above max; if it lies in the
     * overflow bin, percentileAboveRange is set instead.
     */
    float percentile = 0.f;
    bool percentileAboveRange = false;

    float max = 0.f;
};

/**
 * One column of the Stats pane: the finished numbers over the ticks of
 * the last 2 s, or over all ticks since Reset. The pane looks at the
 * counts to see which rows have data, and says why a row has none
 * instead of showing 0.
 */
struct StatsColumn {
    /**
     * Ticks counted, and the time from the first to the last of them.
     */
    uint64_t ticks = 0;
    double seconds = 0.;

    /**
     * Ghost candidates (points that no found body used), per tick.
     */
    double ghostCandidatesPerTick = 0.;

    /**
     * Balls of the found bodies, counted once per tick, and the share of
     * them that were dropouts: balls the detector matched to no point
     * (RigidBody::inlierCount is how many it matched).
     */
    uint64_t foundBodyBalls = 0;
    double dropoutShare = 0.;

    /**
     * Ticks with ground truth, and per such tick the true ghosts (points
     * farther than STATS_TRUTH_DISTANCE from every true ball) and the
     * true misses (true balls with no point that close).
     */
    uint64_t truthTicks = 0;
    double trueGhostsPerTick = 0.;
    double trueMissesPerTick = 0.;

    /**
     * Ticks with a body to follow (StatsData::tipBody), how many and
     * which share of them found it, and how many were Moving.
     */
    uint64_t tipBodyTicks = 0;
    uint64_t tipFoundTicks = 0;
    double tipFoundShare = 0.;
    uint64_t tipMovingTicks = 0;

    /**
     * The jitter of the Still ticks that count (see StatsTipState::Still),
     * and the tip error of the ticks that have one.
     */
    StatsSummary jitter;
    StatsSummary tipError;
};

/**
 * The statistics of the Stats pane (see StatsPaneUI.h). Only finished
 * numbers: the ring of the last 2 s and the sums since Reset behind them
 * stay in the processing thread (ProcessorCollection::collectStats).
 */
struct StatsData {
    /**
     * The body whose tip the jitter and the tip error follow: the one the
     * tip trail follows (ViewLayerData::tipTrailBody, -1: none), and its
     * label (cut to 31 characters). When it changes, all statistics start
     * over, as after Reset.
     */
    int tipBody = -1;
    char tipBodyLabel[32] = {};

    /**
     * The tip in the newest tick, and its jitter in metres if it was
     * Still.
     */
    StatsTipState tipNow = StatsTipState::NoBody;
    float jitterNow = 0.f;

    /**
     * The columns: the last 2 s (STATS_WINDOW_SECONDS), and since Reset.
     */
    StatsColumn window;
    StatsColumn sinceReset;

    /**
     * Time the processing thread took to collect these statistics in the
     * tick, in milliseconds (part of tickDurationMs).
     */
    float collectDurationMs = 0.f;
};

/**
 * Length of the status line of BodyListData, with its closing zero.
 */
constexpr int BODY_STATUS_SIZE = 256;

/**
 * One body of DataModel::rigidBodies as the rigid-body pane shows it.
 */
struct SnapshotBodyDefinition {
    /**
     * RigidBody::id, by which the commands name the body.
     */
    int bodyId = -1;

    /**
     * Label of the body (cut to 31 bytes).
     */
    char label[BODY_NAME_SIZE] = {};

    bool isTracked = false;

    /**
     * The balls of its definition in the body's own coordinates: the
     * first ballCount of its ballTotal balls. A body with more than
     * BODY_MAX_BALLS balls (made before bodies.json) is shown, but the
     * pane cannot edit it.
     */
    int ballCount = 0;
    int ballTotal = 0;
    std::array<BodyBall, BODY_MAX_BALLS> balls;

    /**
     * RigidBody::groundTruthTipError and groundTruthTipErrorP99, in mm
     * (-1: unknown).
     */
    float groundTruthTipError = -1.f;
    float groundTruthTipErrorP99 = -1.f;
};

/**
 * What the rigid-body pane shows (see RigidBodyPaneUI.h): the bodies in
 * the order of DataModel::rigidBodies, its first entries up to
 * SNAPSHOT_MAX_BODIES. bodyCount is how many the list holds, bodyTotal
 * how many bodies there were.
 */
struct BodyListData {
    int bodyCount = 0;
    int bodyTotal = 0;
    std::array<SnapshotBodyDefinition, SNAPSHOT_MAX_BODIES> bodies;

    /**
     * The body the RigidBodyDefiner works on (-1: none), and its mode.
     */
    int redefineBodyId = -1;
    RigidBodyDefinitionMode redefineMode{};

    /**
     * What last happened to the bodies and to bodies.json: loaded, a
     * command applied or refused, saved or not. statusIsProblem marks a
     * line that needs attention (refused, not loaded, not saved).
     */
    char status[BODY_STATUS_SIZE] = {};
    bool statusIsProblem = false;
};

/**
 * Every body a command can make fits a snapshot, its view layers
 * included.
 */
static_assert(BODY_MAX_COUNT <= SNAPSHOT_MAX_BODIES, "BODY_MAX_COUNT must fit SNAPSHOT_MAX_BODIES");
static_assert(BODY_MAX_BALLS <= SNAPSHOT_MAX_BALLS_PER_BODY, "BODY_MAX_BALLS must fit SNAPSHOT_MAX_BALLS_PER_BODY");

/**
 * A calibration file in the list of the Calibration pane.
 */
struct SnapshotCalibrationFile {
    /**
     * Its name in the working directory (UTF-8), as LoadCalibration takes
     * it.
     */
    char fileName[CALIBRATION_FILE_NAME_SIZE] = {};

    /**
     * When it was last written, local time "yyyy-mm-dd hh:mm:ss".
     */
    char time[20] = {};

    /**
     * Number of entries of its camera array.
     */
    int cameraCount = 0;
};

/**
 * What the Calibration pane shows to load a calibration (see
 * CalibrationPaneUI.h): the files the last ListCalibrationFiles found,
 * the newest first, its first entries up to CALIBRATION_FILE_MAX_COUNT
 * (fileCount is how many the list holds, fileTotal how many were found),
 * and a status line.
 *
 * Found are the .json files of the working directory, of at most
 * CALIBRATION_FILE_MAX_BYTES, whose top level is an array of objects
 * that each have a "unique_cam_id": the shape of calibration.json.
 * LoadCalibration then checks every field, so a listed file can still be
 * refused, with the reason. A file whose name does not fit
 * CALIBRATION_FILE_NAME_SIZE is found but not listed.
 */
struct CalibrationFileListData {
    /**
     * Has a ListCalibrationFiles been applied yet?
     */
    bool listed = false;

    int fileCount = 0;
    int fileTotal = 0;
    std::array<SnapshotCalibrationFile, CALIBRATION_FILE_MAX_COUNT> files;

    /**
     * What the last LoadCalibration did, or that the working directory
     * could not be read. statusIsProblem marks a line that needs
     * attention (refused, or cameras left without calibration).
     */
    char status[FILE_STATUS_SIZE] = {};
    bool statusIsProblem = false;
};

/**
 * How the last New recording went (see NewRecording). statusIsProblem
 * marks a line that needs attention (refused, or a fresh file could not
 * be opened).
 */
struct RecordingData {
    char status[FILE_STATUS_SIZE] = {};
    bool statusIsProblem = false;
};

/**
 * Length of the printed lines of a body measurement in a snapshot, with
 * their closing zero. Lines beyond it are left out, and a last line says
 * so.
 */
constexpr int MEASURE_BODY_TEXT_SIZE = 8192;

/**
 * Where the body measurement stands.
 */
enum class MeasureBodyState {
    /**
     * None runs: none was started yet, or the last one was cancelled.
     */
    Idle,

    /**
     * Copying each tick's time and triangulated points.
     */
    Recording,

    /**
     * The worker thread runs the steps of measure_body.mts.
     */
    Computing,

    /**
     * Finished: the result is shown.
     */
    Done
};

/**
 * What the rigid-body pane shows of the body measurement (see
 * StartMeasureBody).
 */
struct MeasureBodyData {
    MeasureBodyState state = MeasureBodyState::Idle;

    /**
     * Number of the measurement, counted from 1 (0: none yet), by which
     * SaveMeasuredBody names it.
     */
    int measurement = 0;

    /**
     * Its options: the seconds to record, and the --count N (0: none).
     */
    float seconds = 0.f;
    int count = 0;

    /**
     * Ticks recorded so far, and the time from the first of them to the
     * last, in seconds.
     */
    int recordedTicks = 0;
    float recordedSeconds = 0.f;

    /**
     * When Done: the lines measure_body.mts prints for the recorded points,
     * without its last one ("Wrote ...": the host writes measured_body.json
     * only on SaveMeasuredBody). Where the script stops with an ERROR line,
     * that line is all, and hasBody is false.
     */
    char text[MEASURE_BODY_TEXT_SIZE] = {};
    bool hasBody = false;

    /**
     * With hasBody: the "markers" of the script's measured_body.json, the
     * centres of the kept spheres centred on their average, in metres with
     * 6 decimals: the first ballCount of the sphereCount spheres kept. A
     * body needs BODY_MIN_BALLS to BODY_MAX_BALLS of them.
     */
    int sphereCount = 0;
    int ballCount = 0;
    std::array<BodyBall, BODY_MAX_BALLS> balls;

    /**
     * What last happened: started, recorded, computed (and how long that
     * took), cancelled, saved or not. statusIsProblem marks a line that
     * needs attention.
     */
    char status[FILE_STATUS_SIZE] = {};
    bool statusIsProblem = false;
};

/**
 * Where the pivot calibration stands.
 */
enum class PivotCalibrationState {
    /**
     * None runs: none was started yet, or the last one was applied or
     * has ended.
     */
    Idle,

    /**
     * Storing the pose of every tick in which the body is found.
     */
    Recording,

    /**
     * Stopped (StopPivot, or the memory for the poses is full): the
     * stored poses stay for ApplyPivot.
     */
    Stopped
};

/**
 * The traffic light of the pivot calibration.
 */
enum class PivotLight {
    /**
     * No live numbers yet: "collecting".
     */
    None,

    /**
     * A slip in the last PIVOT_SLIP_RED_SECONDS, or neither condition of
     * Green holds (also while the tip is undetermined).
     */
    Red,

    /**
     * One of the two conditions of Green holds.
     */
    Yellow,

    /**
     * Every sector leaned at least PIVOT_GREEN_LEAN_DEGREES, and the 95 %
     * radius is at most PIVOT_GREEN_RADIUS.
     */
    Green
};

/**
 * What the rigid-body pane shows of the pivot calibration (see
 * StartPivot). Lengths in metres, angles in degrees.
 */
struct PivotCalibrationData {
    PivotCalibrationState state = PivotCalibrationState::Idle;

    /**
     * The body of the run by id and label (cut to 31 bytes), and whether
     * the detector found it in the newest tick.
     */
    int bodyId = -1;
    char bodyLabel[BODY_NAME_SIZE] = {};
    bool bodyFound = false;

    /**
     * Found poses stored for the final solve (slips included), and the
     * time from the first of them to the last.
     */
    int storedPoses = 0;
    float storedSeconds = 0.f;

    /**
     * N, the poses in the live sums (slips left out); N_eff, those of
     * them that really differ (see PIVOT_DISTINCT_DEGREES); and the slips.
     */
    int sumPoses = 0;
    int distinctPoses = 0;
    int slipCount = 0;

    /**
     * live: N_eff has reached PIVOT_MIN_DISTINCT_POSES (before that, the
     * pane shows "collecting"). determined: the sums give the tip, which
     * they do not while the handle only turned about one axis. The four
     * numbers below are set only if both are.
     */
    bool live = false;
    bool determined = false;

    /**
     * The pivot RMS (root mean square of how far the poses put the tip
     * from the pivot point); the 95 % radius of the tip, a lower bound of
     * its error (it sees noise and slipping, not calibration errors); the
     * tip in the body's coordinates; and the pivot point in the world.
     */
    float pivotRms = 0.f;
    float tipRadius95 = 0.f;
    SnapshotPosition tipInBody;
    SnapshotPosition pivotPoint;

    /**
     * The coverage, set only if coverageSet: per sector of the directions
     * around the average direction of the handle (from the tip to the
     * balls' centre, in the world), the largest lean of a pose in it and
     * its name, the world axes its middle points along (such as "+x -z");
     * and the sector with the least lean.
     */
    bool coverageSet = false;
    std::array<float, PIVOT_SECTOR_COUNT> sectorLean = {};
    char sectorName[PIVOT_SECTOR_COUNT][PIVOT_SECTOR_NAME_SIZE] = {};
    int weakestSector = -1;

    /**
     * The traffic light, and the hint that goes with it.
     */
    PivotLight light = PivotLight::None;
    char hint[PIVOT_HINT_SIZE] = {};

    /**
     * After ApplyPivot: the lines pivot_calibrate.mts prints, as the host
     * computed them. Cleared by StartPivot.
     */
    char result[PIVOT_RESULT_TEXT_SIZE] = {};

    /**
     * What last happened: started, stopped, ended, applied or refused.
     * statusIsProblem marks a line that needs attention.
     */
    char status[FILE_STATUS_SIZE] = {};
    bool statusIsProblem = false;
};

/**
 * Plain values that the processing thread publishes at the end of a
 * tick for the UI. Only copies, no pointers or references into
 * processing state. A published snapshot never changes again.
 */
struct Snapshot {
    /**
     * Number of the tick, counted from 1 (0: no tick processed yet).
     */
    uint64_t tickNumber = 0;

    /**
     * Time the processing thread worked on the tick in milliseconds,
     * from applying the commands until just before this snapshot was
     * filled (the wait before the tick is not included).
     */
    float tickDurationMs = 0.f;

    /**
     * Number of 3D points the triangulation found in the tick.
     */
    int triangulatedPointCount = 0;

    /**
     * Number of Ping commands applied since the start or the last
     * ResetStats.
     */
    int appliedPingCount = 0;

    /**
     * Number of commands applied since the start. A command that
     * Channel::postCommand numbered n has taken effect in every snapshot
     * with appliedCommandCount >= n.
     */
    uint64_t appliedCommandCount = 0;

    /**
     * What the view layers draw, collected by
     * ProcessorCollection::collectViewLayers right after the rigid body
     * detector.
     */
    ViewLayerData layers;

    /**
     * The cameras in the order of DataModel::cameras (by unique id),
     * filled by ProcessorCollection::publishSnapshot: its first entries up
     * to SNAPSHOT_MAX_CAMERAS. cameraCount is how many the list holds,
     * cameraTotal how many cameras there were.
     */
    int cameraCount = 0;
    int cameraTotal = 0;
    std::array<SnapshotCamera, SNAPSHOT_MAX_CAMERAS> cameras;

    /**
     * The statistics of the Stats pane, collected by
     * ProcessorCollection::collectStats right after the
     * GroundTruthEvaluator.
     */
    StatsData stats;

    /**
     * What the rigid-body pane shows, filled by
     * ProcessorCollection::publishSnapshot at the end of the tick.
     */
    BodyListData bodyList;

    /**
     * What the Calibration pane shows to load a calibration, and of New
     * recording. Only the commands ListCalibrationFiles, LoadCalibration
     * and NewRecording change them; publishSnapshot copies them.
     */
    CalibrationFileListData calibrationFiles;
    RecordingData recording;

    /**
     * The body measurement of the rigid-body pane: its commands and
     * ProcessorCollection::processMeasureBody change it, publishSnapshot
     * copies it.
     */
    MeasureBodyData measureBody;

    /**
     * The pivot calibration of the rigid-body pane: its commands and
     * ProcessorCollection::processPivot change it, publishSnapshot copies
     * it.
     */
    PivotCalibrationData pivot;
};

class Channel {
    /**
     * Guards pendingCommands.
     */
    std::mutex commandMutex;

    /**
     * Commands the UI posted since the processing thread last took
     * them, oldest first.
     */
    std::vector<Command> pendingCommands;

    /**
     * Number of commands posted since the start (guarded by
     * commandMutex too).
     */
    uint64_t postedCommandCount = 0;

    /**
     * Guards latestSnapshot (the pointer; the snapshot it points to
     * never changes).
     */
    std::mutex snapshotMutex;

    /**
     * The latest published snapshot. Never null: it starts as an empty
     * snapshot with tickNumber 0.
     */
    std::shared_ptr<const Snapshot> latestSnapshot = std::make_shared<Snapshot>();

public:
    /**
     * UI thread: queues a command. The processing thread applies it at
     * the start of its next tick.
     *
     * Returns the command's number, counted from 1: it has taken effect
     * in every snapshot whose appliedCommandCount is at least that.
     */
    uint64_t postCommand(Command command){
        std::lock_guard<std::mutex> lock(commandMutex);
        pendingCommands.push_back(std::move(command));
        return ++postedCommandCount;
    }

    /**
     * Processing thread, at the start of a tick: hands all pending
     * commands over in `commands` (oldest first) and leaves the queue
     * empty. The mutex is held only for the swap; the caller applies
     * the commands after it is released.
     *
     * The caller keeps `commands` from tick to tick: the two vectors
     * then trade places every tick and keep their memory, so this does
     * not allocate once both have grown to the largest burst.
     */
    void takeCommands(std::vector<Command>& commands){
        commands.clear();
        std::lock_guard<std::mutex> lock(commandMutex);
        commands.swap(pendingCommands);
    }

    /**
     * Processing thread, at the end of a tick: makes `snapshot` the
     * latest one. The previous one ends up in `snapshot` and is let go
     * after the mutex is released; it is freed once the UI does not
     * hold it either.
     */
    void publishSnapshot(std::shared_ptr<const Snapshot> snapshot){
        std::lock_guard<std::mutex> lock(snapshotMutex);
        latestSnapshot.swap(snapshot);
    }

    /**
     * UI thread, once per frame: returns the latest snapshot. Keep the
     * pointer for the frame and read only through it: the snapshot
     * stays valid and unchanged even when newer ones are published.
     * Never null.
     */
    std::shared_ptr<const Snapshot> getLatestSnapshot(){
        std::lock_guard<std::mutex> lock(snapshotMutex);
        return latestSnapshot;
    }
};
