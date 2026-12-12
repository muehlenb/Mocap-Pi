#pragma once

#include <future>
#include <limits>
#include <thread>
#include "src/util/Semaphore.h"

#include "src/model/DataModel.h"

#include "src/processors/calibration/CameraCalibrator.h"
#include "src/processors/input/CameraDataProvider.h"
#include "src/processors/input/TickProvider.h"
#include "src/processors/marker/RawMarkerTriangulator.h"
#include "src/processors/marker/MarkerPersistor.h"
#include "src/processors/rigid/RigidBodyDefiner.h"
#include "src/processors/rigid/RigidBodyDetector.h"
#include "src/processors/rigid/GroundTruthEvaluator.h"
#include "src/processors/rigid/BodyMeasurer.h"
#include "src/processors/rigid/PivotCalibrator.h"
#include "src/processors/marker/MarkerLogger.h"
#include "src/processors/skeleton/SkeletalFitter.h"

#include "src/processors/output/JSONStreamer.h"

using namespace std::chrono;

struct ProcessorCollection {
    DataModel& model;

    /**
     * Calibrates the cameras (intrinsically & extrinsically)
     */
    std::shared_ptr<TickProvider> tickProvider;

    /**
     * Calibrates the cameras (intrinsically & extrinsically)
     */
    std::shared_ptr<CameraCalibrator> cameraCalibrator;

    /**
     * Provides 2D marker pakets from cameras.
     */
    std::shared_ptr<CameraDataProvider> cameraDataProvider;

    /**
     * Generates 3D markers from 2D markers of multiple images.
     */
    std::shared_ptr<RawMarkerTriangulator> markerTriangulator;

    /**
     * Assign and tracks ids of Marker3D
     */
    std::shared_ptr<MarkerPersistor> markerPersistor;

    /**
     *
     */
    std::shared_ptr<RigidBodyDefiner> rigidBodyDefiner;

    /**
     * Detects a rigid body from a cloud of markers using a simple brute force approach
     */
    std::shared_ptr<RigidBodyDetector> rigidBodyDetector;
    std::shared_ptr<GroundTruthEvaluator> groundTruthEvaluator;
    std::shared_ptr<MarkerLogger> markerLogger;

    /**
     * Fits skeletons into the found markers.
     */
    std::shared_ptr<SkeletalFitter> skeletalFitter;

    std::shared_ptr<JSONStreamer> jsonStreamer;

    /**
     * The processing rate (ticks per second) at which the pipeline should run.
     */
    float requestedProcessingRate = 120.;

    /**
     * The delay with which the frames should be processed.
     */
    float processingDelay = 0.1;

    /**
     * The actual maintained measured processing rate.
     */
    float measuredProcessingRate = 0.;

    /**
     * Should the network reinitialized the next frame?
     */
    bool reinitNetworkNextFrame = false;

    std::thread processingThread;
    bool isProcessingThreadRunning;

    Semaphore nextMarker2DPaketsAvailable;
    Semaphore markersCopiedSemaphore;

    /**
     * @brief ProcessorCollection
     * @param model
     */
    ProcessorCollection(DataModel& model);
    ~ProcessorCollection();

    std::map<std::string, high_resolution_clock::time_point> startTimeMeasureMap;
    std::map<std::string, float> timeMeasureMap;

    inline void startTimeMeasure(std::string str);

    inline void endTimeMeasure(std::string str);
    std::map<std::string, float> getTimeMeasuresInMilliSec();

private:
    void reinitNetwork(DataModel& model);

    /**
     * Number of the current tick, counted from 1.
     *
     * Note: This and the following members are used by the processing
     * thread only. The UI sees their values through the snapshot in
     * model.channel (see Channel.h).
     */
    uint64_t tickNumber = 0;

    /**
     * Number of Ping commands applied since the start or the last
     * ResetStats.
     */
    int appliedPingCount = 0;

    /**
     * Commands taken from model.channel at the start of a tick. Kept
     * from tick to tick so its memory is reused.
     */
    std::vector<Command> commandsToApply;

    /**
     * Takes the commands the UI posted from model.channel and applies
     * them in the order they were posted. Called at the start of every
     * tick.
     */
    void applyCommands();

    /**
     * One function per command in Command (see Channel.h).
     */
    void applyCommand(const Ping& command);
    void applyCommand(const ResetStats& command);
    void applyCommand(const SetCameraEnabled& command);
    void applyCommand(const AddBody& command);
    void applyCommand(const ReplaceBodyBalls& command);
    void applyCommand(const RemoveBody& command);
    void applyCommand(const RenameBody& command);
    void applyCommand(const SetBodyTracked& command);
    void applyCommand(const RedefineBody& command);
    void applyCommand(const ListCalibrationFiles& command);
    void applyCommand(const LoadCalibration& command);
    void applyCommand(const NewRecording& command);
    void applyCommand(const StartMeasureBody& command);
    void applyCommand(const CancelMeasureBody& command);
    void applyCommand(const SaveMeasuredBody& command);
    void applyCommand(const StartPivot& command);
    void applyCommand(const StopPivot& command);
    void applyCommand(const ApplyPivot& command);

    /**
     * Number of commands applied since the start (see
     * Snapshot::appliedCommandCount).
     */
    uint64_t appliedCommandCount = 0;

    /**
     * What the Calibration pane shows to load a calibration (see
     * CalibrationFileListData), and how the last New recording went.
     * Only ListCalibrationFiles, LoadCalibration and NewRecording change
     * them, and only these commands read the .json files or rename and
     * open the CSV files. publishSnapshot copies them into every
     * snapshot.
     */
    CalibrationFileListData calibrationFileList;
    RecordingData recording;

    /**
     * The body measurement (see StartMeasureBody in Channel.h): the
     * recorder; the computation while it runs on its worker thread, as a
     * future (the handle through which its result comes back to this
     * thread; valid until processMeasureBody has taken that result); what
     * the pane shows of it; the number of the last measurement; and the
     * measured_body.json of the result shown ("" if it found no body).
     * Only the processing thread uses them: the worker gets the recording
     * handed over (moved, not shared) and nothing else.
     */
    BodyMeasurer bodyMeasurer;
    std::future<BodyMeasurement> bodyMeasurementJob;
    MeasureBodyData measureBody;
    int lastMeasurement = 0;
    std::string measuredBodyJson;

    /**
     * Called every tick right after the MarkerLogger: takes the result of
     * a computation that has finished; while recording, copies the tick's
     * time and triangulated points (what the MarkerLogger has just written
     * to cam_markers.csv), and when the time is up, starts the computation
     * on a worker thread.
     */
    void processMeasureBody(const TickData& tick);

    /**
     * The pivot calibration (see StartPivot in Channel.h): the live sums
     * and the stored poses of the run, and what the pane shows of it.
     * Only the processing thread uses them.
     */
    PivotCalibrator pivotCalibrator;
    PivotCalibrationData pivotData;

    /**
     * Called every tick right after collectStats: while a run records,
     * hands the calibrator the pose the detector found in this tick for
     * the run's body, and copies the live numbers into pivotData. Ends
     * the run when its body is removed, gets other balls or is redefined.
     */
    void processPivot(const TickData& tick);

    /**
     * The id the next body gets (see RigidBody::id).
     */
    int nextBodyId = 1;

    /**
     * Did a command of this tick change the bodies? applyCommands then
     * saves bodies.json once, after all of them.
     */
    bool bodiesChanged = false;

    /**
     * Ids of the bodies whose balls a command replaced in this tick: the
     * tip ring and the statistics start over if they follow one of them.
     */
    std::vector<int> replacedBodyIds;

    /**
     * The status line of the rigid-body pane (BodyListData::status), and
     * the sentences this tick has for it, problems apart: they replace
     * the line when the snapshot is filled, problems first, as the line
     * is cut at BODY_STATUS_SIZE.
     */
    std::string bodyStatus;
    bool bodyStatusIsProblem = false;
    std::string newBodyProblems;
    std::string newBodyStatus;

    /**
     * bodies.json existed at start but was not loaded: the first save
     * keeps it as bodies.json.broken instead of overwriting it.
     */
    bool bodiesFileBroken = false;

    /**
     * RigidBodyDefiner::committedDefinitions at the last save, and the
     * id of the body the definer worked on in the last tick (-1: none).
     * A run that committed a definition since that save is saved when it
     * ends (see saveFinishedRedefinition).
     */
    size_t savedDefinerDefinitions = 0;
    int redefineRunBodyId = -1;

    /**
     * Reads bodies.json at start, before the first tick: its bodies
     * replace those of DataModel (or of the Settings). Then every body
     * gets an id, a label no body before it has, and coordinates of 6
     * decimals.
     */
    void loadBodies();

    /**
     * Writes all bodies to bodies.json: to bodies.json.tmp first, then
     * renamed over bodies.json, so a crash while writing never leaves
     * half a file. Says how it went in the status line.
     */
    void saveBodies();

    /**
     * Gives a new id to every body without one, or with the id of a body
     * before it. Called at the start of every tick.
     */
    void assignBodyIds();

    /**
     * Called every tick after the RigidBodyDefiner: saves bodies.json
     * once when a run that changed its body has ended.
     */
    void saveFinishedRedefinition();

    /**
     * The body with this id and its index in model.rigidBodies (nullptr,
     * -1: none), and the id of the body the definer works on (-1: none).
     */
    RigidBody* findBody(int bodyId);
    int findBodyIndex(int bodyId) const;
    int redefineBodyId() const;

    /**
     * Points model.redefineRigidBody at the body with this id (nullptr if
     * there is none): after a body was added or removed, the old address
     * may hold another body or none.
     */
    void repointRedefinition(int bodyId);

    /**
     * Makes the RigidBodyDetector and the GroundTruthEvaluator forget
     * what they kept for the bodies from this index on. They keep it by
     * address, and after RemoveBody or AddBody another body can sit at
     * that address.
     */
    void forgetBodyStates(int fromIndex);

    /**
     * `wanted`, cut to fit and made unique among the labels of the other
     * bodies (all but `own`) with " 2", " 3", ...: pivot_calibrate.mts
     * picks a body's rows of cam_rigidBodies.csv by its label.
     */
    std::string uniqueBodyLabel(const std::string& wanted, const RigidBody* own) const;

    /**
     * Adds a sentence to the status line of this tick.
     */
    void addBodyStatus(const std::string& sentence, bool isProblem);

    /**
     * Fills what the rigid-body pane shows. Called by publishSnapshot.
     */
    void collectBodyList(BodyListData& bodyList);

    /**
     * Fills a new snapshot with the values of this tick and publishes
     * it on model.channel. Called at the end of every tick.
     */
    void publishSnapshot(steady_clock::time_point tickStartTime, int triangulatedPointCount);

    /**
     * What the view layers draw in this tick (see Channel.h): filled by
     * collectViewLayers, copied into the snapshot by publishSnapshot.
     */
    ViewLayerData viewLayers;

    /**
     * One entry of the tip ring: the trail entry and the tick's
     * timestamp (in seconds) for the 2-s window.
     */
    struct TipRingEntry {
        SnapshotTrailEntry trailEntry;
        double timestamp = 0.;
    };

    /**
     * The tips of the trail body, one entry per tick, kept from tick to
     * tick as a ring: the next entry goes to tipRingNext and overwrites
     * the oldest once all SNAPSHOT_TIP_TRAIL_LENGTH entries are used.
     */
    std::array<TipRingEntry, SNAPSHOT_TIP_TRAIL_LENGTH> tipRing;
    int tipRingNext = 0;
    int tipRingSize = 0;

    /**
     * Index in model.rigidBodies of the body the ring follows (-1: none).
     * When it changes, the ring starts over.
     */
    int tipRingBody = -1;

    /**
     * Id of that body (RigidBody::id, -1: none). The ring also starts
     * over when this id changes at the same index (after RemoveBody), and
     * when the balls of its body were replaced in this tick.
     * tipRingRestarted says whether it started over in this tick, so
     * that the statistics start over with it.
     */
    int tipRingBodyId = -1;
    bool tipRingRestarted = false;

    /**
     * Entries of a camera's frame ring: 1 s at up to 128 frames per
     * second (the Cam FPS slider goes up to 100).
     */
    static constexpr int CAMERA_FRAME_RING_LENGTH = 128;

    /**
     * The counters of one camera, kept from tick to tick for its frames
     * per second in the snapshot.
     */
    struct CameraCounter {
        /**
         * Unique id of the camera counted here (-1: none yet). When
         * another camera takes this place in model.cameras, the counter
         * starts over.
         */
        int cameraId = -1;

        /**
         * Recording time of the newest frame counted (host clock, see
         * CameraFrame::timestamp). A frame in the buffer that is newer
         * has not been counted yet.
         */
        double newestCountedTimestamp = 0.;

        /**
         * Host time at which each frame was counted, one entry per frame,
         * as a ring: the next entry goes to frameRingNext and overwrites
         * the oldest once all CAMERA_FRAME_RING_LENGTH entries are used.
         */
        std::array<double, CAMERA_FRAME_RING_LENGTH> frameRing = {};
        int frameRingNext = 0;
        int frameRingSize = 0;
    };

    /**
     * One counter per camera of model.cameras, at the camera's place in
     * it (ordered by unique id), for the first SNAPSHOT_MAX_CAMERAS
     * cameras. Used by publishSnapshot.
     */
    std::array<CameraCounter, SNAPSHOT_MAX_CAMERAS> cameraCounters;

    /**
     * Fills viewLayers from this tick. Called right after the rigid body
     * detector, so the points and their inBody flags come from the same
     * moment.
     */
    void collectViewLayers(const TickData& tick);

    /**
     * One tick in the ring of the statistics (see collectStats): what the
     * tick gave for each row of the Stats pane.
     */
    struct StatsRingEntry {
        /**
         * tick.timestamp, in seconds.
         */
        double timestamp = 0.;

        int ghostCandidates = 0;
        int foundBodyBalls = 0;
        int dropouts = 0;

        bool hasTruth = false;
        int trueGhosts = 0;
        int trueMisses = 0;

        /**
         * The body of the tip: was there one, was it found, and if so its
         * tip.
         */
        bool hasTipBody = false;
        bool tipFound = false;
        SnapshotPosition tip;

        /**
         * What the tip did, and its jitter in metres if it was Still. The
         * jitter is settled once the tick is 0.5 s old: it counts if no
         * tick since then was Moving (see StatsTipState::Still).
         */
        StatsTipState tipState = StatsTipState::NoBody;
        float jitter = 0.f;
        bool jitterSettled = false;
        bool jitterCounted = false;

        /**
         * The tip error in metres, set only if hasTipError.
         */
        bool hasTipError = false;
        float tipError = 0.f;
    };

    /**
     * The ticks behind the last 2 s of the statistics, kept as a ring:
     * the next entry goes to statsRingNext and overwrites the oldest once
     * all STATS_RING_LENGTH entries are used. The used entries are always
     * statsRing[0] to statsRing[statsRingSize - 1].
     */
    std::array<StatsRingEntry, STATS_RING_LENGTH> statsRing;
    int statsRingNext = 0;
    int statsRingSize = 0;

    /**
     * Counts that add up over ticks: over the last 2 s, or since Reset.
     */
    struct StatsCounts {
        uint64_t ticks = 0;
        uint64_t ghostCandidates = 0;
        uint64_t foundBodyBalls = 0;
        uint64_t dropouts = 0;
        uint64_t truthTicks = 0;
        uint64_t trueGhosts = 0;
        uint64_t trueMisses = 0;
        uint64_t tipBodyTicks = 0;
        uint64_t tipFoundTicks = 0;
        uint64_t tipMovingTicks = 0;
    };

    /**
     * Running sums of a value in metres (jitter or tip error) since Reset,
     * and its histogram for the percentile: STATS_HISTOGRAM_BINS bins
     * from 0 to STATS_HISTOGRAM_RANGE, then the overflow bin.
     */
    struct StatsAccumulator {
        uint64_t count = 0;
        double sum = 0.;
        double sumOfSquares = 0.;
        float max = 0.f;
        std::array<uint64_t, STATS_HISTOGRAM_BINS + 1> histogram = {};
    };

    /**
     * Everything since Reset, in memory of fixed size.
     */
    struct StatsSinceReset {
        StatsCounts counts;
        double firstTimestamp = 0.;
        double lastTimestamp = 0.;

        /**
         * Timestamp of the newest Moving tick (none yet: minus infinity).
         */
        double lastMovingTimestamp = -std::numeric_limits<double>::infinity();

        StatsAccumulator jitter;
        StatsAccumulator tipError;
    };
    StatsSinceReset statsSinceReset;

    /**
     * Index in model.rigidBodies of the body the statistics follow (-1:
     * none). When it changes, all statistics start over.
     */
    int statsTipBody = -1;

    /**
     * The finished statistics of this tick: filled by collectStats,
     * copied into the snapshot by publishSnapshot.
     */
    StatsData stats;

    /**
     * Fills stats from this tick (see StatsData in Channel.h). Called
     * right after the GroundTruthEvaluator, so the tip error is this
     * tick's; the points and their inBody flags are still those of the
     * rigid body detector.
     */
    void collectStats(const TickData& tick);

    /**
     * Clears every statistic: the ring and everything since Reset.
     */
    void resetStats();

    /**
     * Adds one tick of the ring to `counts`.
     */
    static void addToStatsCounts(StatsCounts& counts, const StatsRingEntry& entry);

    /**
     * Adds a value in metres to the running sums and the histogram.
     */
    static void addToStatsAccumulator(StatsAccumulator& accumulator, float value);

    /**
     * The summary of running sums, with the percentile from the histogram.
     */
    static StatsSummary summarizeStats(const StatsAccumulator& accumulator);

    /**
     * Fills the rows of a column that rest on counts.
     */
    static void fillStatsColumn(const StatsCounts& counts, StatsColumn& column);
};
