#pragma once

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

    /**
     * Fills a new snapshot with the values of this tick and publishes
     * it on model.channel. Called at the end of every tick.
     */
    void publishSnapshot(steady_clock::time_point tickStartTime, int triangulatedPointCount);
};
