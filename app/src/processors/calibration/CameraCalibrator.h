#pragma once

#include <algorithm>
#include <atomic>
#include <ctime>
#include <filesystem>
#include <initializer_list>
#include <string>
#include <system_error>
#include <vector>

#include "src/processors/calibration/CalibrationSticks.h"

#include "src/model/camera/CameraCalibration.h"
#include "src/model/DataModel.h"

#include "src/processors/Processor.h"

#include "src/util/Semaphore.h"

/**
 * `time` as local time in this strftime format: "%Y-%m-%d_%H-%M-%S" for a
 * file name (2026-12-05_19-05-12), "%Y-%m-%d %H:%M:%S" to show it.
 */
inline std::string localTimeText(std::time_t time, const char* format){
    std::tm local = {};
#ifdef _WIN32
    localtime_s(&local, &time);
#else
    localtime_r(&time, &local);
#endif
    char text[64];
    return std::string(text, std::strftime(text, sizeof(text), format, &local));
}

/**
 * `fileName` with "_<stamp>" before its extension: for "calibration.json"
 * and the stamp "2026-12-05_19-05-12", calibration_2026-12-05_19-05-12.json.
 */
inline std::filesystem::path stampedFileName(const std::filesystem::path& fileName, const std::string& stamp){
    return fileName.stem().string() + "_" + stamp + fileName.extension().string();
}

/**
 * The stamp (the date and time in a file name) for files written or
 * renamed at `time`: the local time to the second, with "_2", "_3", ...
 * added while a stamped file of one of `fileNames` exists already. So no
 * file is overwritten, and the files cut together (the CSV files of New
 * recording) share one stamp. Used here for the copy that Finalize
 * writes, and by ProcessorCollection for New recording.
 */
inline std::string freeFileStamp(std::initializer_list<const char*> fileNames, std::time_t time){
    const std::string second = localTimeText(time, "%Y-%m-%d_%H-%M-%S");
    for(int number = 1; ; ++number){
        const std::string stamp = number == 1 ? second : second + "_" + std::to_string(number);

        bool taken = false;
        for(const char* fileName : fileNames){
            std::error_code error;
            taken = taken || std::filesystem::exists(stampedFileName(fileName, stamp), error);
        }
        if(!taken)
            return stamp;
    }
}

/**
 * Calibrates all cameras extrinsically and intrinsically via Bundle Adjustment.
 */
class CameraCalibrator : public Processor {

    // When this semaphone is released, calibration optimization is performed:
    Semaphore triggerCalculatingSemaphore;

    // the UI thread and (for LoadCalibration) the processing thread read
    // it:
    std::atomic<bool> isOptimizing{false};
    std::thread calculatingThread;
    bool shouldStopThread = false;

    // uniqueCamID -> Observations of correspondences (Point3D Index, Marker2D):
    std::map<int, std::vector<std::pair<int, ImageMarker>>> observations;

    std::set<int> filteredObservations;

    // Ground Truth Observations:
    std::vector<std::pair<int, Vec4f>> groundTruthObservations;

    // Current number of points3Ds:
    int currentPointId = 0;

    // Should collect observations when processing?
    std::atomic<bool> isCollectingObservations{false};

    // How often should observations be made?
    int collectEveryNFrame = 2;

    // Every time the process method is called this is increased by 1:
    unsigned int processingCount = 0;

    // Save cameras while calibrating (to restore when calibration is aborted):
    std::vector<CameraCalibration> savedCamerasWhileCalib;

    /**
     * Add points for all cameras at one timestamp.
     */
    void addObservation(std::vector<CameraFrame>& frames, std::vector<Vec4f> gtPositions = std::vector<Vec4f>());

    /**
     * Start calibration.
     */
    void calibrate();

    Vec4f guess3DPoint(ImageMarker raw2D);

    void filterMeasurement();

    void resetCalibrations();
    void createInitialGuess();
    ceres::Solver::Summary refineExtrinsicGuess();
    ceres::Solver::Summary refineExtrinsicIntrinsics();

    void groundTruthRegistration();

    void align3DPointsToGuess();

    void calculateStatistics();

    /**
     * Writes `calibrations` to this file of the working directory and
     * returns whether that worked.
     */
    bool saveCalibration(const std::filesystem::path& file = "calibration.json");

    void loadCalibration();

public:
    // Cameras with parameters:
    std::vector<CameraCalibration> calibrations;

    // Optimized 3D points:
    std::vector<Vec4d> points3D;

    bool registerWithGroundTruth = false;

    CameraCalibrator(DataModel& model)
        : Processor(model){
        loadCalibration();

        calculatingThread = std::thread([this](){
            while(!shouldStopThread){
                triggerCalculatingSemaphore.acquire();
                if(shouldStopThread)
                    break;

                isOptimizing = true;
                calibrate();
                isOptimizing = false;
            }
        });
    }

    ~CameraCalibrator(){
        shouldStopThread = true;
        triggerCalculatingSemaphore.release();
        calculatingThread.join();
    }

    void triggerCalibration(){
        isOptimizing = true;
        isCollectingObservations = false;
        triggerCalculatingSemaphore.release();
    }

    void clearObservations(){
        observations = std::map<int, std::vector<std::pair<int, ImageMarker>>>();
        calibrations.clear();
        points3D = std::vector<Vec4d>();
        currentPointId = 0;
    }

    std::map<int, std::vector<std::pair<int, ImageMarker>>>& getObservations(){
         return observations;
    }

    void startObservationCollection(){
        savedCamerasWhileCalib.clear();
        for(auto& camera : model.cameras){
            CameraCalibration saved = camera.second.calibration;
            saved.unique_cam_id = camera.first;
            savedCamerasWhileCalib.push_back(saved);
        }
        clearObservations();
        isCollectingObservations = true;
    }

    bool isOptimizingCalibration(){
        return isOptimizing;
    }

    bool getIsCollectingObservations(){
        return isCollectingObservations;
    }

    void abortObservationCollection(){
        calibrations = savedCamerasWhileCalib;
        isCollectingObservations = false;
    }

    /**
     * Processing thread, for LoadCalibration, never while a calibration
     * runs: makes `loaded` the calibration of the cameras, as if the host
     * had started with it as calibration.json. A camera in it that has
     * not sent anything yet gets its place in model.cameras, as in
     * loadCalibration; every other camera of model.cameras goes back to
     * no calibration (CameraCalibration()), as after such a start.
     * process() then copies `calibrations` into the model every tick, as
     * before. Returns the ids of the cameras that had a calibration (a
     * focal length) and are not in `loaded`.
     */
    std::vector<int> replaceCalibrations(const std::vector<CameraCalibration>& loaded){
        std::vector<int> dropped;

        model.semaphore.acquire();
        for(const CameraCalibration& calibration : loaded)
            model.cameras.try_emplace(calibration.unique_cam_id);

        for(auto& entry : model.cameras){
            const int cameraId = entry.first;
            Camera& camera = entry.second;

            auto match = std::find_if(loaded.begin(), loaded.end(), [cameraId](const CameraCalibration& calibration){
                return calibration.unique_cam_id == cameraId;
            });
            if(match != loaded.end()){
                camera.calibration = *match;
            } else {
                if(camera.calibration.focal_length[0] != 0.)
                    dropped.push_back(cameraId);
                camera.calibration = CameraCalibration();
            }
        }
        model.semaphore.release();

        calibrations = loaded;
        return dropped;
    }

    virtual void process(TickData& tick) override {
        // If observations should be collected:
        if(isCollectingObservations){
            if(processingCount % collectEveryNFrame == 0)
                addObservation(tick.frames, tick.markersGTPos);
        }

        // Update the current calibration in the model:
        for(CameraCalibration& calibration : calibrations){
            if(model.cameras.count(calibration.unique_cam_id) > 0){
                model.cameras[calibration.unique_cam_id].calibration = calibration;
            }
        }

        ++processingCount;
    };
};
