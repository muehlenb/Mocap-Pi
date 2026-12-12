#include "src/processors/ProcessorCollection.h"

#include "src/util/network/CameraNetworkUtils.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <system_error>
#include <vector>

#include <nlohmann/json.hpp>

ProcessorCollection::ProcessorCollection(DataModel& model)
    : model(model)
    , markersCopiedSemaphore(1){
    tickProvider = std::make_shared<TickProvider>(model);
    cameraCalibrator = std::make_shared<CameraCalibrator>(model);
    cameraDataProvider = std::make_shared<CameraDataProvider>(model);
    markerTriangulator = std::make_shared<RawMarkerTriangulator>(model);
    markerPersistor = std::make_shared<MarkerPersistor>(model);
    rigidBodyDefiner = std::make_shared<RigidBodyDefiner>(model);
    rigidBodyDetector = std::make_shared<RigidBodyDetector>(model);
    groundTruthEvaluator = std::make_shared<GroundTruthEvaluator>(model);
    markerLogger = std::make_shared<MarkerLogger>(model);
    skeletalFitter = std::make_shared<SkeletalFitter>(model);

    jsonStreamer = std::make_shared<JSONStreamer>(model);

    // Processes the next marker pakets when available in a separate thread
    // (so that the udp receiving thread doesn't have to wait):
    processingThread = std::thread([this, &model](){
        isProcessingThreadRunning = true;

        // The bodies of the last run
        loadBodies();

        auto lastProcessingStartTime = high_resolution_clock::now();
        auto measuredProcessingStartTime = steady_clock::now();

        while(isProcessingThreadRunning){
            // Wait until it's time to process new frame:
            {
                duration<double> deltaTime;
                do {
                    deltaTime = high_resolution_clock::now() - lastProcessingStartTime;
                }
                while(deltaTime.count() < (1 / requestedProcessingRate));
                lastProcessingStartTime = high_resolution_clock::now();
            }

            // Measure real processing rate:
            {
                auto now = steady_clock::now();
                measuredProcessingRate = (1.0/duration<double>(now - measuredProcessingStartTime).count());// * 0.05 + measuredProcessingRate * 0.95;
                measuredProcessingStartTime = now;
            }

            // Start of the tick:
            auto tickStartTime = steady_clock::now();
            tickNumber++;
            applyCommands();

            // Create a new model and update it at the end so the view doesn't read
            // models that are only particially updated:
            TickData tick = tickProvider->generateTick(cameraDataProvider->getHostTimestamp() - processingDelay);

            // Processes the marker provider:
            startTimeMeasure("Marker provider");
            cameraDataProvider->process(tick);
            endTimeMeasure("Marker provider");

            // Processes the camera calibrator
            startTimeMeasure("Camera Calibration");
            cameraCalibrator->process(tick);
            endTimeMeasure("Camera Calibration");

            // Process the input:
            startTimeMeasure("Marker Triangulation");
            markerTriangulator->process(tick);
            endTimeMeasure("Marker Triangulation");

            // Number of triangulated points for the snapshot:
            int triangulatedPointCount = int(tick.markers.size());

            // Assign labels:
            startTimeMeasure("Marker Labeling");
            markerPersistor->process(tick);
            endTimeMeasure("Marker Labeling");

            // Rigid Body Definer:
            startTimeMeasure("Rigid Body Definer");
            rigidBodyDefiner->process(tick);
            endTimeMeasure("Rigid Body Definer");

            // A redefinition run that changed its body is saved once, when
            // it ends:
            saveFinishedRedefinition();

            // Rigid Body Detector:
            startTimeMeasure("Rigid Body Detector");
            rigidBodyDetector->process(tick);
            endTimeMeasure("Rigid Body Detector");

            // View layers for the snapshot, right after the detector, so the
            // points and their inBody flags come from the same moment:
            collectViewLayers(tick);

            groundTruthEvaluator->process(tick);

            // Statistics for the Stats pane, right after the evaluator, so
            // that the tip error is this tick's:
            collectStats(tick);

            // The pivot calibration: while it records, takes the pose the
            // detector found in this tick for its body:
            processPivot(tick);

            markerLogger->process(tick);

            // The body measurement: while it records, copies the tick's time
            // and triangulated points, the values the MarkerLogger has just
            // written to cam_markers.csv; takes the result of its
            // computation when done:
            processMeasureBody(tick);

            startTimeMeasure("Skeletal Fitter");
            skeletalFitter->process(tick);
            endTimeMeasure("Skeletal Fitter");

            startTimeMeasure("JSON Streamer");
            jsonStreamer->process(tick);
            endTimeMeasure("JSON Streamer");

            // Update the current model:
            model.lastTick = tick;

            // End of the tick: publish a snapshot of plain values for the UI
            publishSnapshot(tickStartTime, triangulatedPointCount);

            // Sleep (less cpu time when waiting active):
           // std::this_thread::sleep_for(milliseconds(1));

            if(reinitNetworkNextFrame){
                reinitNetwork(model);
                reinitNetworkNextFrame = false;
            }
        }
    });
}

ProcessorCollection::~ProcessorCollection(){
    isProcessingThreadRunning = false;
    nextMarker2DPaketsAvailable.release();
    markersCopiedSemaphore.release();
    if(processingThread.joinable())
        processingThread.join();
}

void ProcessorCollection::startTimeMeasure(std::string str){
    auto time = high_resolution_clock::now();
    startTimeMeasureMap[str] = time;
}

void ProcessorCollection::endTimeMeasure(std::string str){
    auto time = high_resolution_clock::now();

    float duration = duration_cast<microseconds>(time - startTimeMeasureMap[str]).count() / 1000.f;
    //if(timeMeasureMap.count(str) == 0){
        timeMeasureMap[str] = duration;
    //} else {
        timeMeasureMap[str] = duration * 0.05f + timeMeasureMap[str] * 0.95f;
    //}
}

std::map<std::string, float> ProcessorCollection::getTimeMeasuresInMilliSec(){
    return timeMeasureMap;
}

void ProcessorCollection::reinitNetwork(DataModel& model){
    cameraDataProvider->updateBroadcastAddrNextSend = true;

    // Scan again for camera devices:
    CameraNetworkUtils::scanRemoteCams();
};

void ProcessorCollection::applyCommands(){
    model.channel.takeCommands(commandsToApply);

    // Every body has an id before a command names it (the bodies of
    // DataModel and of the Settings come without one):
    assignBodyIds();

    bodiesChanged = false;
    replacedBodyIds.clear();

    for(const Command& command : commandsToApply){
        std::visit([this](const auto& typedCommand){ this->applyCommand(typedCommand); }, command);
        ++appliedCommandCount;
    }

    // One save for all the changes of this tick:
    if(bodiesChanged)
        saveBodies();
}

void ProcessorCollection::applyCommand(const Ping&){
    appliedPingCount++;
}

void ProcessorCollection::applyCommand(const ResetStats&){
    appliedPingCount = 0;

    // Every statistic of the Stats pane starts over:
    resetStats();
}

void ProcessorCollection::applyCommand(const SetCameraEnabled& command){
    // Only Camera::ignore changes; the calibration stays as it is. Under
    // model.semaphore, because the receive thread can add a camera to
    // model.cameras at any time. An unknown id changes nothing:
    model.semaphore.acquire();
    auto camera = model.cameras.find(command.cameraId);
    if(camera != model.cameras.end())
        camera->second.ignore = !command.enabled;
    model.semaphore.release();
}

/**
 * The text of a body name in a command (it may fill its buffer without a
 * closing zero).
 */
static std::string bodyNameOf(const char (&name)[BODY_NAME_SIZE]){
    return std::string(name, std::find(name, name + BODY_NAME_SIZE, '\0'));
}

/**
 * The markers of a body made from the balls of a command, rounded to 6
 * decimals. Returns "" or why the balls are refused.
 */
static std::string markersFromBalls(const std::array<BodyBall, BODY_MAX_BALLS>& balls, int ballCount, std::vector<RigidBodyMarker>& markers){
    if(ballCount < BODY_MIN_BALLS || ballCount > BODY_MAX_BALLS)
        return "it has " + std::to_string(ballCount) + " balls, a body has " + std::to_string(BODY_MIN_BALLS) + " to " + std::to_string(BODY_MAX_BALLS);

    markers.clear();
    for(int i = 0; i < ballCount; ++i){
        const BodyBall& ball = balls[i];
        for(float value : {ball.x, ball.y, ball.z}){
            if(!std::isfinite(value) || std::abs(value) > BODY_MAX_COORDINATE){
                char text[96];
                std::snprintf(text, sizeof(text), "ball %d is not within %g m of the body's origin", i, BODY_MAX_COORDINATE);
                return text;
            }
        }

        RigidBodyMarker marker(Vec4f(roundTo6Decimals(ball.x), roundTo6Decimals(ball.y), roundTo6Decimals(ball.z), 1.f));
        marker.id = i;
        markers.push_back(marker);
    }
    return "";
}

/**
 * bodies.json for these bodies: {"bodies": [{"name": ..., "markers":
 * [[x, y, z], ...]}, ...]}, every coordinate with 6 decimals ("%.6f"
 * writes a dot as long as nothing calls setlocale).
 */
static std::string bodiesToJson(const std::vector<RigidBody>& bodies){
    std::string text = "{\n    \"bodies\": [";

    for(size_t b = 0; b < bodies.size(); ++b){
        const RigidBody& body = bodies[b];

        // The name as a JSON string: quotes and backslashes escaped, a
        // byte that is not UTF-8 replaced:
        text += b == 0 ? "\n" : ",\n";
        text += "        {\n            \"name\": ";
        text += nlohmann::json(body.label).dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        text += ",\n            \"markers\": [";

        for(size_t m = 0; m < body.markers.size(); ++m){
            const Vec4f& position = body.markers[m].position;
            char line[128];
            std::snprintf(line, sizeof(line), "%s\n                [%.6f, %.6f, %.6f]", m == 0 ? "" : ",",
                          double(roundTo6Decimals(position.x)), double(roundTo6Decimals(position.y)), double(roundTo6Decimals(position.z)));
            text += line;
        }
        text += body.markers.empty() ? "]\n        }" : "\n            ]\n        }";
    }

    text += bodies.empty() ? "]\n}\n" : "\n    ]\n}\n";
    return text;
}

/**
 * Reads the bodies of bodies.json (as bodiesToJson writes it). Returns ""
 * or what is wrong with it; then `bodies` is incomplete and not used.
 */
static std::string readBodiesJson(const nlohmann::json& json, std::vector<RigidBody>& bodies){
    const auto list = json.find("bodies");
    if(list == json.end() || !list->is_array())
        return "it has no \"bodies\" array at the top level";

    for(size_t b = 0; b < list->size(); ++b){
        const nlohmann::json& entry = (*list)[b];
        const std::string where = "bodies[" + std::to_string(b) + "]";

        const auto name = entry.find("name");
        if(name == entry.end() || !name->is_string())
            return where + " has no \"name\" text";

        const auto markers = entry.find("markers");
        if(markers == entry.end())
            return where + " has no \"markers\"";

        std::vector<Vec4f> balls;
        std::string problem;
        if(!readBodyMarkers(*markers, balls, problem))
            return where + "." + problem;

        RigidBody body(balls);
        for(size_t i = 0; i < body.markers.size(); ++i)
            body.markers[i].id = int(i);
        body.label = name->get<std::string>();

        // Tracking on, unless the body has too few balls to be found:
        body.isTracked = int(balls.size()) >= BODY_MIN_BALLS;
        bodies.push_back(std::move(body));
    }
    return "";
}

/**
 * Renames `from` to `to`, replacing `to`. Where the standard library
 * will not rename onto an existing file, `to` is removed first. Returns
 * "" or why it failed.
 */
static std::string moveOver(const std::filesystem::path& from, const std::filesystem::path& to){
    std::error_code error;
    std::filesystem::rename(from, to, error);
    if(error == std::errc::file_exists){
        std::error_code ignored;
        std::filesystem::remove(to, ignored);
        error.clear();
        std::filesystem::rename(from, to, error);
    }
    return error ? error.message() : "";
}

void ProcessorCollection::applyCommand(const AddBody& command){
    const std::string name = bodyNameOf(command.name);

    if(int(model.rigidBodies.size()) >= BODY_MAX_COUNT){
        addBodyStatus("\"" + name + "\" not added: there are " + std::to_string(BODY_MAX_COUNT) + " bodies already; remove one first.", true);
        return;
    }

    std::vector<RigidBodyMarker> markers;
    const std::string problem = markersFromBalls(command.balls, command.ballCount, markers);
    if(!problem.empty()){
        addBodyStatus("\"" + name + "\" not added: " + problem + ".", true);
        return;
    }

    // Find the currently selected rigid body by pointer.
    // Store its id so vector reallocations can be handled safely.
    const int redefineId = redefineBodyId();
    const RigidBody* oldPlace = model.rigidBodies.data();

    RigidBody body(std::move(markers));
    body.id = nextBodyId++;
    body.label = uniqueBodyLabel(name, nullptr);
    body.isTracked = true;
    model.rigidBodies.push_back(std::move(body));

    // If push_back moved the bodies, every one of them can sit where
    // another body was; else only the new one can:
    forgetBodyStates(model.rigidBodies.data() == oldPlace ? int(model.rigidBodies.size()) - 1 : 0);

    // Restore pointer after possible vector reallocation.
    repointRedefinition(redefineId);

    const RigidBody& added = model.rigidBodies.back();
    addBodyStatus("Added \"" + added.label + "\" (" + std::to_string(added.markers.size()) + " balls).", false);
    bodiesChanged = true;
}

void ProcessorCollection::applyCommand(const ReplaceBodyBalls& command){
    RigidBody* body = findBody(command.bodyId);
    if(body == nullptr){
        addBodyStatus("Balls not replaced: that body was removed.", true);
        return;
    }

    std::vector<RigidBodyMarker> markers;
    const std::string problem = markersFromBalls(command.balls, command.ballCount, markers);
    if(!problem.empty()){
        addBodyStatus("Balls of \"" + body->label + "\" not replaced: " + problem + ".", true);
        return;
    }

    // A redefinition of this body would overwrite the new balls:
    if(model.redefineRigidBody == body)
        model.redefineRigidBody = nullptr;

    body->markers = std::move(markers);

    // Recalculate marker distances and centroid
    body->init();

    // What the detector and the evaluator kept belongs to the old balls:
    rigidBodyDetector->invalidateRigidBody(body);
    groundTruthEvaluator->forgetBody(body);
    replacedBodyIds.push_back(body->id);

    addBodyStatus("Replaced the balls of \"" + body->label + "\" (" + std::to_string(body->markers.size()) + " balls).", false);
    bodiesChanged = true;
}

void ProcessorCollection::applyCommand(const RemoveBody& command){
    const int index = findBodyIndex(command.bodyId);
    if(index < 0)
        return;

    const std::string label = model.rigidBodies[index].label;
    const int redefineId = redefineBodyId();

    // The bodies from this index on change place:
    forgetBodyStates(index);
    model.rigidBodies.erase(model.rigidBodies.begin() + index);

    // A redefinition of the removed body stops:
    repointRedefinition(redefineId == command.bodyId ? -1 : redefineId);

    addBodyStatus("Removed \"" + label + "\".", false);
    bodiesChanged = true;
}

void ProcessorCollection::applyCommand(const RenameBody& command){
    RigidBody* body = findBody(command.bodyId);
    const std::string wanted = bodyNameOf(command.name);
    if(body == nullptr || wanted.empty())
        return;

    const std::string label = uniqueBodyLabel(wanted, body);
    if(label == body->label)
        return;

    addBodyStatus("Renamed \"" + body->label + "\" to \"" + label + "\".", false);
    body->label = label;
    bodiesChanged = true;
}

void ProcessorCollection::applyCommand(const SetBodyTracked& command){
    // Not saved: bodies.json has no field for it.
    RigidBody* body = findBody(command.bodyId);
    if(body != nullptr)
        body->isTracked = command.tracked;
}

void ProcessorCollection::applyCommand(const RedefineBody& command){
    RigidBody* body = findBody(command.bodyId);
    if(command.bodyId >= 0 && body == nullptr)
        return;

    model.redefineRigidBody = body;
    model.redefineRigidBodyMode = command.mode;
}

/**
 * A path as UTF-8 text (as the snapshot and ImGui keep text), and UTF-8
 * text as a path. Both go through u8string, so that a name like
 * "größe.json" also works on Windows, whose narrow file names are not
 * UTF-8.
 */
static std::string utf8Text(const std::filesystem::path& path){
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

static std::filesystem::path pathOfUtf8(const std::string& text){
    return std::filesystem::path(std::u8string(text.begin(), text.end()));
}

/**
 * The text of a file name in a command (it may fill its buffer without a
 * closing zero).
 */
static std::string fileNameOf(const char (&name)[CALIBRATION_FILE_NAME_SIZE]){
    return std::string(name, std::find(name, name + CALIBRATION_FILE_NAME_SIZE, '\0'));
}

/**
 * A file's write time as a time_t. File times run on a clock of their
 * own; this goes through the difference of the two clocks now, which is
 * exact to well within the second that is shown.
 */
static std::time_t fileTimeOf(std::filesystem::file_time_type writeTime){
    const auto fromNow = writeTime - std::filesystem::file_time_type::clock::now();
    return std::chrono::system_clock::to_time_t(std::chrono::system_clock::now() + std::chrono::duration_cast<std::chrono::system_clock::duration>(fromNow));
}

/**
 * Sets a status line of a snapshot struct, cut to its buffer but never
 * inside a UTF-8 character.
 */
static void setFileStatus(char (&status)[FILE_STATUS_SIZE], bool& statusIsProblem, const std::string& sentence, bool isProblem){
    std::snprintf(status, FILE_STATUS_SIZE, "%s", cutBodyName(sentence, FILE_STATUS_SIZE - 1).c_str());
    statusIsProblem = isProblem;
}

/**
 * Is `value` an array of exactly `size` finite numbers?
 */
static bool isNumberArray(const nlohmann::json& value, size_t size){
    if(!value.is_array() || value.size() != size)
        return false;

    for(const nlohmann::json& number : value){
        if(!number.is_number() || !std::isfinite(number.get<double>()))
            return false;
    }
    return true;
}

/**
 * Does the top level of `json` have the shape of calibration.json: an
 * array of objects that each have a "unique_cam_id"? This picks the files
 * for the list; readCameraArray checks a file in full when it is loaded.
 */
static bool looksLikeCameraArray(const nlohmann::json& json){
    if(!json.is_array() || json.empty())
        return false;

    for(const nlohmann::json& camera : json){
        if(!camera.is_object() || !camera.contains("unique_cam_id"))
            return false;
    }
    return true;
}

/**
 * The cameras of the camera array that calibration.json holds, as
 * CameraCalibration's to_json writes it. Every camera is an object with
 * - "unique_cam_id": an integer from 0, each id only once;
 * - "rotation" (angle-axis) and "translation": 3 numbers each;
 * - "focal_length": 2 numbers above 0 (getRay divides by them);
 * - "principal_point": 2 numbers;
 * - "calib_reprojection_error" and "calib_distance_error": a number, or
 *   null for unknown (NaN, which to_json writes as null);
 * - "calib_observation_num": an integer;
 * - and may have "k" (3 numbers) and "p" (2 numbers), 0 when missing.
 * Numbers must be finite. These are all the fields from_json reads, so
 * from_json, which then fills the cameras, cannot fail half-way on a
 * camera that passed. Returns "" or what is wrong; then `calibrations`
 * is incomplete and not used.
 */
static std::string readCameraArray(const nlohmann::json& json, std::vector<CameraCalibration>& calibrations){
    if(!json.is_array())
        return "its top level is not an array";
    if(json.empty())
        return "its array holds no camera";

    // The arrays of numbers of a camera, their lengths, and whether
    // from_json reads them only when they are there:
    struct NumberArray {
        const char* key;
        size_t size;
        bool optional;
    };
    static const NumberArray numberArrays[] = {
        {"rotation", 3, false}, {"translation", 3, false}, {"focal_length", 2, false},
        {"principal_point", 2, false}, {"k", 3, true}, {"p", 2, true}
    };
    static const char* const statistics[] = {"calib_reprojection_error", "calib_distance_error"};

    calibrations.clear();
    for(size_t c = 0; c < json.size(); ++c){
        const nlohmann::json& camera = json[c];
        const std::string where = "cameras[" + std::to_string(c) + "]";
        if(!camera.is_object())
            return where + " is not an object";

        const auto id = camera.find("unique_cam_id");
        if(id == camera.end() || !id->is_number_integer() || id->get<std::int64_t>() < 0 || id->get<std::int64_t>() > std::numeric_limits<int>::max())
            return where + " has no \"unique_cam_id\" integer from 0";

        const int cameraId = int(id->get<std::int64_t>());
        for(const CameraCalibration& earlier : calibrations){
            if(earlier.unique_cam_id == cameraId)
                return where + " has the \"unique_cam_id\" " + std::to_string(cameraId) + " of an earlier camera";
        }

        for(const NumberArray& numberArray : numberArrays){
            const auto value = camera.find(numberArray.key);
            if(value == camera.end() ? !numberArray.optional : !isNumberArray(*value, numberArray.size))
                return where + " has no \"" + numberArray.key + "\" of " + std::to_string(numberArray.size) + " finite numbers";
        }

        const nlohmann::json& focalLength = camera.at("focal_length");
        if(focalLength[0].get<double>() <= 0. || focalLength[1].get<double>() <= 0.)
            return where + " has a \"focal_length\" that is not above 0";

        for(const char* key : statistics){
            const auto value = camera.find(key);
            if(value == camera.end() || !(value->is_number() || value->is_null()))
                return where + " has no \"" + key + "\" number (or null)";
        }

        const auto observationCount = camera.find("calib_observation_num");
        if(observationCount == camera.end() || !observationCount->is_number_integer())
            return where + " has no \"calib_observation_num\" integer";

        // Unknown statistics back to NaN, as the host keeps them, then the
        // fields as from_json reads them:
        nlohmann::json checked = camera;
        for(const char* key : statistics){
            if(checked[key].is_null())
                checked[key] = std::numeric_limits<double>::quiet_NaN();
        }
        calibrations.push_back(checked.get<CameraCalibration>());
    }
    return "";
}

/**
 * Reads the camera array of a .json file of the working directory, named
 * in UTF-8 as in a command, into `calibrations`. Returns "" or what is
 * wrong; then `calibrations` is incomplete and not used.
 */
static std::string readCalibrationFile(const std::string& name, std::vector<CameraCalibration>& calibrations){
    // Only a .json file right in the working directory, where the list
    // of the pane comes from:
    const std::filesystem::path path = pathOfUtf8(name);
    if(name.empty() || path != path.filename() || path.extension() != ".json")
        return "it is not the name of a .json file in the working directory";

    std::error_code error;
    const std::uintmax_t size = std::filesystem::file_size(path, error);
    if(error)
        return "it cannot be read: " + error.message();
    if(size > CALIBRATION_FILE_MAX_BYTES)
        return "it is larger than " + std::to_string(CALIBRATION_FILE_MAX_BYTES / 1024) + " KiB, too large for a camera array";

    std::ifstream input(path, std::ios::binary);
    if(!input.is_open())
        return "it cannot be opened";

    try {
        return readCameraArray(nlohmann::json::parse(input), calibrations);
    } catch(const nlohmann::json::parse_error& parseError){
        return jsonParseProblem(parseError);
    } catch(const nlohmann::json::exception& jsonError){
        return jsonError.what();
    }
}

void ProcessorCollection::applyCommand(const ListCalibrationFiles&){
    struct FoundFile {
        std::string fileName;
        std::filesystem::file_time_type writeTime;
        int cameraCount = 0;
    };
    std::vector<FoundFile> found;

    // Every .json file of the working directory, read once, unless it is
    // too large to be a camera array:
    std::error_code error;
    for(std::filesystem::directory_iterator entry(".", error), end; !error && entry != end; entry.increment(error)){
        std::error_code entryError;
        if(!entry->is_regular_file(entryError) || entry->path().extension() != ".json")
            continue;

        const std::uintmax_t size = entry->file_size(entryError);
        if(entryError || size > CALIBRATION_FILE_MAX_BYTES)
            continue;

        const std::filesystem::file_time_type writeTime = entry->last_write_time(entryError);
        if(entryError)
            continue;

        // A file that is not valid JSON gives a discarded value, which is
        // no array:
        std::ifstream input(entry->path(), std::ios::binary);
        const nlohmann::json json = nlohmann::json::parse(input, nullptr, false);
        if(looksLikeCameraArray(json))
            found.push_back(FoundFile{utf8Text(entry->path().filename()), writeTime, int(json.size())});
    }

    // The newest first (files of the same time by name):
    std::sort(found.begin(), found.end(), [](const FoundFile& a, const FoundFile& b){
        return a.writeTime != b.writeTime ? a.writeTime > b.writeTime : a.fileName < b.fileName;
    });

    // Into the list of the snapshot, as far as it goes:
    CalibrationFileListData& list = calibrationFileList;
    list.listed = true;
    list.fileTotal = int(found.size());
    list.fileCount = 0;
    for(const FoundFile& file : found){
        if(list.fileCount >= CALIBRATION_FILE_MAX_COUNT)
            break;
        if(file.fileName.size() >= size_t(CALIBRATION_FILE_NAME_SIZE))
            continue;

        SnapshotCalibrationFile& entry = list.files[list.fileCount++];
        std::snprintf(entry.fileName, sizeof(entry.fileName), "%s", file.fileName.c_str());
        std::snprintf(entry.time, sizeof(entry.time), "%s", localTimeText(fileTimeOf(file.writeTime), "%Y-%m-%d %H:%M:%S").c_str());
        entry.cameraCount = file.cameraCount;
    }

    if(error)
        setFileStatus(list.status, list.statusIsProblem, "The working directory could not be read in full (" + error.message() + "), so the list may lack files.", true);
}

void ProcessorCollection::applyCommand(const LoadCalibration& command){
    const std::string name = fileNameOf(command.fileName);
    CalibrationFileListData& list = calibrationFileList;

    // Not while a calibration runs: it would overwrite the loaded cameras,
    // or work on them while they change. Collecting is read first:
    // Finalize sets optimizing before it clears collecting, so one of the
    // two is seen. (The pane offers Load only when neither is set.)
    if(cameraCalibrator->getIsCollectingObservations() || cameraCalibrator->isOptimizingCalibration()){
        setFileStatus(list.status, list.statusIsProblem, "\"" + name + "\" not loaded: a calibration is running; finish or abort it first.", true);
        return;
    }

    std::vector<CameraCalibration> loaded;
    const std::string problem = readCalibrationFile(name, loaded);
    if(!problem.empty()){
        setFileStatus(list.status, list.statusIsProblem, "\"" + name + "\" NOT loaded (" + problem + "); the calibration did not change.", true);
        return;
    }

    // From this tick on: CameraCalibrator::process, later in this tick,
    // copies them into the model again, and the triangulation after it
    // uses them:
    const std::vector<int> dropped = cameraCalibrator->replaceCalibrations(loaded);

    std::string sentence = "Loaded \"" + name + "\" at " + localTimeText(std::time(nullptr), "%H:%M:%S") + ": " + std::to_string(loaded.size()) + (loaded.size() == 1 ? " camera." : " cameras.");
    if(!dropped.empty()){
        sentence += " Not in it, so now without calibration:";
        for(size_t i = 0; i < dropped.size(); ++i)
            sentence += (i == 0 ? " camera " : ", ") + std::to_string(dropped[i]);
        sentence += ".";
    }
    setFileStatus(list.status, list.statusIsProblem, sentence, !dropped.empty());
}

void ProcessorCollection::applyCommand(const NewRecording&){
    // The CSV files of the loggers, all cut under one stamp:
    const char* fileNames[3] = {MarkerLogger::FILE_NAME, RigidBodyDetector::FILE_NAME, GroundTruthEvaluator::FILE_NAME};
    const std::string stamp = freeFileStamp({fileNames[0], fileNames[1], fileNames[2]}, std::time(nullptr));

    // Closed first: that writes out their buffered rows, and on Windows an
    // open file cannot be renamed:
    const bool wasOpen[3] = {markerLogger->closeFile(), rigidBodyDetector->closeFile(), groundTruthEvaluator->closeFile()};

    // Every one that is there gets the stamp, also one of an earlier run
    // that this run has not written yet (the fresh file would empty it).
    // At the first that fails, the ones renamed so far get their names
    // back below:
    bool renamed[3] = {false, false, false};
    std::string problem;
    for(int i = 0; i < 3 && problem.empty(); ++i){
        std::error_code error;
        const bool isThere = std::filesystem::exists(fileNames[i], error);
        if(!error && isThere)
            std::filesystem::rename(fileNames[i], stampedFileName(fileNames[i], stamp), error);

        if(error)
            problem = std::string(fileNames[i]) + " could not be renamed (" + error.message() + ")";
        else
            renamed[i] = isThere;
    }

    if(!problem.empty()){
        for(int i = 0; i < 3; ++i){
            std::error_code error;
            if(renamed[i])
                std::filesystem::rename(stampedFileName(fileNames[i], stamp), fileNames[i], error);
            if(error)
                problem += "; " + std::string(fileNames[i]) + " keeps its rows so far as " + stampedFileName(fileNames[i], stamp).string();
        }

        // The loggers go on with the files they had:
        if(wasOpen[0])
            markerLogger->openFile(false);
        if(wasOpen[1])
            rigidBodyDetector->openFile(false);
        if(wasOpen[2])
            groundTruthEvaluator->openFile(false);

        setFileStatus(recording.status, recording.statusIsProblem, "New recording refused: " + problem + ". Is a file open in another program? The recording goes on in the same files.", true);
        return;
    }

    // Fresh files with their header lines, for the rows from this tick on:
    const bool opened[3] = {markerLogger->openFile(true), rigidBodyDetector->openFile(true), groundTruthEvaluator->openFile(true)};

    std::string kept;
    std::string notOpened;
    for(int i = 0; i < 3; ++i){
        if(renamed[i])
            kept += (kept.empty() ? "" : ", ") + stampedFileName(fileNames[i], stamp).string();
        if(!opened[i])
            notOpened += (notOpened.empty() ? "" : ", ") + std::string(fileNames[i]);
    }

    std::string sentence = "New recording: " + (kept.empty() ? std::string("there were no CSV files to keep") : "kept " + kept);
    sentence += notOpened.empty() ? std::string("; fresh files started.") : "; " + notOpened + " could NOT be opened, so no rows go there until the next New recording.";
    setFileStatus(recording.status, recording.statusIsProblem, sentence, !notOpened.empty());
}

void ProcessorCollection::applyCommand(const StartMeasureBody& command){
    MeasureBodyData& data = measureBody;

    // One computation at a time: a cancelled one may still run (its future
    // stays valid until processMeasureBody has taken its result):
    if(bodyMeasurementJob.valid()){
        setFileStatus(data.status, data.statusIsProblem, "Measuring NOT started: the last measurement is still being computed; try again in a moment.", true);
        return;
    }

    if(!(command.seconds >= MEASURE_BODY_MIN_SECONDS && command.seconds <= MEASURE_BODY_MAX_SECONDS) || command.count < 0){
        char sentence[160];
        std::snprintf(sentence, sizeof(sentence), "Measuring NOT started: it records %g to %g s, and N is 0 or more.", double(MEASURE_BODY_MIN_SECONDS), double(MEASURE_BODY_MAX_SECONDS));
        setFileStatus(data.status, data.statusIsProblem, sentence, true);
        return;
    }

    // The memory for the whole recording, now, so that no tick allocates.
    // A recording that runs starts over:
    try {
        bodyMeasurer.start(command.seconds, requestedProcessingRate);
    } catch(const std::exception& exception){
        bodyMeasurer.clear();
        setFileStatus(data.status, data.statusIsProblem, std::string("Measuring NOT started: no memory for the recording (") + exception.what() + ").", true);
        return;
    }

    // The result shown so far goes:
    data = MeasureBodyData();
    data.state = MeasureBodyState::Recording;
    data.measurement = ++lastMeasurement;
    data.seconds = command.seconds;
    data.count = command.count;
    measuredBodyJson.clear();

    char sentence[160];
    std::snprintf(sentence, sizeof(sentence), "Measuring for %.1f s: hold the body still.", double(command.seconds));
    setFileStatus(data.status, data.statusIsProblem, sentence, false);
}

void ProcessorCollection::applyCommand(const CancelMeasureBody&){
    MeasureBodyData& data = measureBody;

    if(data.state == MeasureBodyState::Recording){
        bodyMeasurer.clear();
        data.state = MeasureBodyState::Idle;
        setFileStatus(data.status, data.statusIsProblem, "Measuring cancelled: nothing was computed or written.", false);
    } else if(data.state == MeasureBodyState::Computing){
        // The worker cannot be stopped half-way; processMeasureBody throws
        // its result away when it comes:
        data.state = MeasureBodyState::Idle;
        setFileStatus(data.status, data.statusIsProblem, "Measuring cancelled: the computation finishes in the background and its result is thrown away (measured_body_points.csv may be written).", false);
    }
}

void ProcessorCollection::applyCommand(const SaveMeasuredBody& command){
    MeasureBodyData& data = measureBody;

    if(command.measurement != data.measurement || data.state != MeasureBodyState::Done || !data.hasBody || measuredBodyJson.empty()){
        setFileStatus(data.status, data.statusIsProblem, std::string(MEASURED_BODY_FILE_NAME) + " NOT saved: that measurement is no longer shown, or it found no body.", true);
        return;
    }

    // As saveBodies does: into a temporary file first, then renamed over
    // the old one, so that no half file is ever left (Load body may read
    // it at any time):
    const std::filesystem::path file = MEASURED_BODY_FILE_NAME;
    const std::filesystem::path temporary = std::string(MEASURED_BODY_FILE_NAME) + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        output << measuredBodyJson;
        output.close();
        if(!output){
            setFileStatus(data.status, data.statusIsProblem, std::string(MEASURED_BODY_FILE_NAME) + " NOT saved: " + utf8Text(temporary) + " could not be written.", true);
            return;
        }
    }

    const std::string problem = moveOver(temporary, file);
    if(!problem.empty()){
        setFileStatus(data.status, data.statusIsProblem, std::string(MEASURED_BODY_FILE_NAME) + " NOT saved (" + problem + "); is it open in another program?", true);
        return;
    }

    // In the words of the script's last line:
    std::error_code error;
    const std::filesystem::path written = std::filesystem::absolute(file, error);
    setFileStatus(data.status, data.statusIsProblem, "Wrote " + utf8Text(error ? file : written), false);
}

void ProcessorCollection::processMeasureBody(const TickData& tick){
    MeasureBodyData& data = measureBody;

    // A computation that has finished: its result is shown, unless it was
    // cancelled (then the state has left Computing). Only one runs at a
    // time (see StartMeasureBody), so in Computing it is this
    // measurement's. Asking whether it is ready does not wait:
    if(bodyMeasurementJob.valid() && bodyMeasurementJob.wait_for(std::chrono::seconds(0)) == std::future_status::ready){
        BodyMeasurement result;
        std::string failure;
        try {
            result = bodyMeasurementJob.get();
        } catch(const std::exception& exception){
            failure = exception.what();
        }

        if(data.state == MeasureBodyState::Computing){
            data.state = MeasureBodyState::Done;
            if(!failure.empty()){
                setFileStatus(data.status, data.statusIsProblem, "The measurement failed: " + failure, true);
            } else {
                // The printed lines, cut at the end of a line where they
                // do not fit the snapshot:
                std::string text = result.text;
                if(text.size() > size_t(MEASURE_BODY_TEXT_SIZE - 1)){
                    const std::string cut = "(the remaining lines do not fit here)\n";
                    const size_t room = size_t(MEASURE_BODY_TEXT_SIZE - 1) - cut.size();
                    const size_t end = text.rfind('\n', room - 1);
                    text = text.substr(0, end == std::string::npos ? 0 : end + 1) + cut;
                }
                std::snprintf(data.text, sizeof(data.text), "%s", text.c_str());

                data.hasBody = result.usable;
                data.sphereCount = int(result.layout.size());
                data.ballCount = std::min(data.sphereCount, BODY_MAX_BALLS);
                for(int i = 0; i < data.ballCount; ++i)
                    data.balls[i] = BodyBall{float(result.layout[i][0]), float(result.layout[i][1]), float(result.layout[i][2])};
                measuredBodyJson = result.usable ? result.json : std::string();

                char computed[96];
                std::snprintf(computed, sizeof(computed), "Computed from %d ticks in %.0f ms. ", int(result.tickCount), result.durationMs);
                const std::string csv = MEASURED_BODY_POINTS_FILE_NAME;
                setFileStatus(data.status, data.statusIsProblem, computed + (result.csvProblem.empty()
                    ? "Wrote " + csv + ": the script run on it prints the same lines."
                    : csv + " NOT written (" + result.csvProblem + "), so the script cannot check this measurement."), !result.csvProblem.empty());
            }
        }
    }

    if(data.state != MeasureBodyState::Recording)
        return;

    const BodyMeasurer::Recorded recorded = bodyMeasurer.record(tick.timestamp, tick.markers);
    data.recordedTicks = int(bodyMeasurer.tickCount());
    data.recordedSeconds = float(bodyMeasurer.recordedSeconds());
    if(recorded == BodyMeasurer::Recorded::Yes)
        return;

    // The time is up, or the memory allocated at the start is full. The
    // steps run once, on a worker thread of their own, as they can take
    // longer than a tick (see BodyMeasurer.h); the recording is handed
    // over to it (moved, not shared):
    BodyMeasurementJob job;
    job.recording = bodyMeasurer.take();
    job.windowSeconds = MEASURE_BODY_WINDOW_SECONDS;
    job.count = data.count;
    job.measurement = data.measurement;
    job.csvName = MEASURED_BODY_POINTS_FILE_NAME;
    job.csvHeader = MarkerLogger::FILE_HEADER;

    char sentence[FILE_STATUS_SIZE];
    std::snprintf(sentence, sizeof(sentence), "Recorded %d ticks in %.2f s%s; computing...", data.recordedTicks, double(data.recordedSeconds),
                  recorded == BodyMeasurer::Recorded::Full ? ", then the memory allocated for the recording was full" : "");
    try {
        bodyMeasurementJob = std::async(std::launch::async, &BodyMeasurer::measure, std::move(job));
        data.state = MeasureBodyState::Computing;
        setFileStatus(data.status, data.statusIsProblem, sentence, false);
    } catch(const std::exception& exception){
        data.state = MeasureBodyState::Idle;
        setFileStatus(data.status, data.statusIsProblem, std::string("The measurement could not be computed: ") + exception.what(), true);
    }
}

void ProcessorCollection::applyCommand(const StartPivot& command){
    PivotCalibrationData& data = pivotData;

    RigidBody* body = findBody(command.bodyId);
    if(body == nullptr){
        setFileStatus(data.status, data.statusIsProblem, "Pivot calibration NOT started: that body was removed.", true);
        return;
    }

    // Apply gives the body its balls relative to the tip, as
    // ReplaceBodyBalls carries them:
    const int ballCount = int(body->markers.size());
    if(ballCount < BODY_MIN_BALLS || ballCount > BODY_MAX_BALLS){
        setFileStatus(data.status, data.statusIsProblem, "Pivot calibration NOT started: \"" + body->label + "\" has " + std::to_string(ballCount) + " balls, but Apply can give a body only " + std::to_string(BODY_MIN_BALLS) + " to " + std::to_string(BODY_MAX_BALLS) + ".", true);
        return;
    }

    // The RigidBodyDefiner changes the balls of the body it works on:
    if(model.redefineRigidBody == body){
        setFileStatus(data.status, data.statusIsProblem, "Pivot calibration NOT started: the Rigid Body Redefinition works on \"" + body->label + "\"; set it to None first.", true);
        return;
    }

    // The memory for the whole run, now, so that no tick allocates. A run
    // that is going on starts over:
    try {
        pivotCalibrator.start(body->markers);
    } catch(const std::exception& exception){
        pivotCalibrator.clear();
        data.state = PivotCalibrationState::Idle;
        setFileStatus(data.status, data.statusIsProblem, std::string("Pivot calibration NOT started: no memory for the poses (") + exception.what() + ").", true);
        return;
    }

    // What was shown of the last run goes:
    data = PivotCalibrationData();
    data.state = PivotCalibrationState::Recording;
    data.bodyId = body->id;
    std::snprintf(data.bodyLabel, sizeof(data.bodyLabel), "%s", body->label.c_str());
    pivotCalibrator.fill(data);

    setFileStatus(data.status, data.statusIsProblem, "Pivoting \"" + body->label + "\" since " + localTimeText(std::time(nullptr), "%H:%M:%S") + ": hold the tip down in the dimple and swivel the handle around it.", false);
}

void ProcessorCollection::applyCommand(const StopPivot&){
    PivotCalibrationData& data = pivotData;
    if(data.state != PivotCalibrationState::Recording)
        return;

    data.state = PivotCalibrationState::Stopped;

    char sentence[FILE_STATUS_SIZE];
    std::snprintf(sentence, sizeof(sentence), "Stopped after %d found poses (%.1f s): Apply uses them; Start begins again.", data.storedPoses, double(data.storedSeconds));
    setFileStatus(data.status, data.statusIsProblem, sentence, false);
}

void ProcessorCollection::applyCommand(const ApplyPivot&){
    PivotCalibrationData& data = pivotData;

    if(data.state == PivotCalibrationState::Idle){
        setFileStatus(data.status, data.statusIsProblem, "Nothing applied: no pivot calibration is recording or stopped; start one first.", true);
        return;
    }

    // The stored poses belong to the body with the balls it had at the
    // start; with other balls, or none, they no longer fit it:
    RigidBody* body = findBody(data.bodyId);
    if(body == nullptr || !pivotCalibrator.hasStartBalls(*body)){
        pivotCalibrator.clear();
        data.state = PivotCalibrationState::Idle;
        setFileStatus(data.status, data.statusIsProblem, "Nothing applied: \"" + std::string(data.bodyLabel) + "\" was removed or got other balls since the start, so the stored poses no longer fit it. Start again.", true);
        return;
    }

    // The script's solve does not notice when the poses cannot give the
    // tip (the handle only turned about one axis) and then returns a
    // meaningless one; the live numbers do notice:
    if(!data.live || !data.determined){
        setFileStatus(data.status, data.statusIsProblem, "Nothing applied: the poses do not give the tip yet; swivel and tilt the handle in different directions until the live numbers show.", true);
        return;
    }

    // The final solve of pivot_calibrate.mts, once, on this thread: its
    // work grows with the stored poses, so this one tick takes longer (the
    // status line says by how much):
    const steady_clock::time_point solveStart = steady_clock::now();
    const PivotCalibrator::FinalFit fit = pivotCalibrator.finalSolve();
    const double solveMs = duration<double, std::milli>(steady_clock::now() - solveStart).count();
    if(!fit.problem.empty()){
        setFileStatus(data.status, data.statusIsProblem, "Nothing applied: " + fit.problem + ".", true);
        return;
    }

    // The balls relative to the tip, as in the script's tool_tip.json, in
    // a ReplaceBodyBalls of step H1, checked first as its handler checks
    // them:
    const std::vector<std::array<double, 3>> balls = PivotCalibrator::ballsFromTip(body->markers, fit);
    ReplaceBodyBalls replace;
    replace.bodyId = body->id;
    replace.ballCount = int(balls.size());
    for(int i = 0; i < replace.ballCount && i < BODY_MAX_BALLS; ++i)
        replace.balls[size_t(i)] = BodyBall{roundTo6Decimals(balls[size_t(i)][0]), roundTo6Decimals(balls[size_t(i)][1]), roundTo6Decimals(balls[size_t(i)][2])};

    std::vector<RigidBodyMarker> checked;
    const std::string ballProblem = markersFromBalls(replace.balls, replace.ballCount, checked);
    if(!ballProblem.empty()){
        setFileStatus(data.status, data.statusIsProblem, "Nothing applied: the balls relative to the tip are refused (" + ballProblem + ").", true);
        return;
    }

    // tool_tip.json first, as SaveMeasuredBody writes its file: into a
    // temporary file, then renamed over the old one. If that fails, nothing
    // changes and the run stays, so Apply can be tried again:
    const std::string label = body->label;
    const std::string note = "Balls relative to the tip (the origin), same order as the balls \"" + label + "\" had before. The host gave them to that body when it wrote this file, so it tracks the tip.";
    const std::string source = "MocapFramework host: live pivot calibration of \"" + label + "\", applied " + localTimeText(std::time(nullptr), "%Y-%m-%d %H:%M:%S");

    const std::filesystem::path file = TOOL_TIP_FILE_NAME;
    const std::filesystem::path temporary = std::string(TOOL_TIP_FILE_NAME) + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        output << PivotCalibrator::toolTipJson(fit, balls, note, source);
        output.close();
        if(!output){
            setFileStatus(data.status, data.statusIsProblem, "Nothing applied: " + utf8Text(temporary) + " could not be written.", true);
            return;
        }
    }

    const std::string moveProblem = moveOver(temporary, file);
    if(!moveProblem.empty()){
        setFileStatus(data.status, data.statusIsProblem, std::string("Nothing applied: ") + TOOL_TIP_FILE_NAME + " could not be written (" + moveProblem + "); is it open in another program?", true);
        return;
    }

    // What the script prints, as the host computed it:
    std::error_code error;
    const std::filesystem::path written = std::filesystem::absolute(file, error);
    const std::string report = PivotCalibrator::report(fit, label, balls, utf8Text(error ? file : written));
    std::snprintf(data.result, sizeof(data.result), "%s", cutBodyName(report, PIVOT_RESULT_TEXT_SIZE - 1).c_str());

    // The balls, through the handler of ReplaceBodyBalls (step H1), in
    // this tick: it stops a redefinition of the body, makes the detector
    // and the evaluator forget the old balls, restarts the tip trail and
    // the statistics, and bodies.json is saved after this tick's commands:
    applyCommand(replace);

    // The run is done:
    pivotCalibrator.clear();
    data.state = PivotCalibrationState::Idle;

    char numbers[160];
    std::snprintf(numbers, sizeof(numbers), "pivot RMS %.3f mm over %d poses, final solve %.1f ms", fit.rms * 1000., fit.usedPoses, solveMs);
    setFileStatus(data.status, data.statusIsProblem, "Applied at " + localTimeText(std::time(nullptr), "%H:%M:%S") + ": the tip of \"" + label + "\" is now its origin (" + numbers + "); " + TOOL_TIP_FILE_NAME + " written." + (fit.warnings.empty() ? "" : " Mind the WARNING above."), !fit.warnings.empty());
}

void ProcessorCollection::processPivot(const TickData& tick){
    PivotCalibrationData& data = pivotData;
    if(data.state != PivotCalibrationState::Recording)
        return;

    // The poses belong to the body with the balls it had at the start. The
    // run ends when the body is removed, gets other balls, or is redefined
    // (the RigidBodyDefiner changes its balls): the poses before and after
    // would not fit together:
    RigidBody* body = findBody(data.bodyId);
    if(body == nullptr || !pivotCalibrator.hasStartBalls(*body) || model.redefineRigidBody == body){
        pivotCalibrator.clear();
        data.state = PivotCalibrationState::Idle;
        setFileStatus(data.status, data.statusIsProblem, "Pivot calibration ended: \"" + std::string(data.bodyLabel) + "\" was removed, got other balls or is being redefined, so the poses so far no longer fit it. Start again.", true);
        return;
    }
    std::snprintf(data.bodyLabel, sizeof(data.bodyLabel), "%s", body->label.c_str());

    // The detector sets bodyFound and the pose only for the bodies it
    // processed in this tick (see collectStats):
    const bool processed = std::find(tick.allActiveRigidBodies.begin(), tick.allActiveRigidBodies.end(), body) != tick.allActiveRigidBodies.end();
    data.bodyFound = processed && body->bodyFound;

    const PivotCalibrator::Added added = pivotCalibrator.tick(tick.timestamp, data.bodyFound ? &body->pose : nullptr);
    pivotCalibrator.fill(data);

    // The memory allocated at the start is full: the run stops, and its
    // poses stay for Apply:
    if(added == PivotCalibrator::Added::Full){
        data.state = PivotCalibrationState::Stopped;

        char sentence[FILE_STATUS_SIZE];
        std::snprintf(sentence, sizeof(sentence), "Stopped: the memory for %d poses is full. Apply, or Start again.", PIVOT_MAX_POSES);
        setFileStatus(data.status, data.statusIsProblem, sentence, false);
    }
}

RigidBody* ProcessorCollection::findBody(int bodyId){
    const int index = findBodyIndex(bodyId);
    return index < 0 ? nullptr : &model.rigidBodies[index];
}

int ProcessorCollection::findBodyIndex(int bodyId) const {
    if(bodyId < 0)
        return -1;

    for(int b = 0; b < int(model.rigidBodies.size()); ++b){
        if(model.rigidBodies[b].id == bodyId)
            return b;
    }
    return -1;
}

int ProcessorCollection::redefineBodyId() const {
    for(const RigidBody& body : model.rigidBodies){
        if(&body == model.redefineRigidBody)
            return body.id;
    }
    return -1;
}

void ProcessorCollection::repointRedefinition(int bodyId){
    model.redefineRigidBody = findBody(bodyId);
}

void ProcessorCollection::forgetBodyStates(int fromIndex){
    for(int b = std::max(0, fromIndex); b < int(model.rigidBodies.size()); ++b){
        rigidBodyDetector->invalidateRigidBody(&model.rigidBodies[b]);
        groundTruthEvaluator->forgetBody(&model.rigidBodies[b]);
    }
}

std::string ProcessorCollection::uniqueBodyLabel(const std::string& wanted, const RigidBody* own) const {
    const std::string base = cutBodyName(wanted.empty() ? std::string("RigidBody") : wanted);

    for(int number = 1; ; ++number){
        std::string label = base;
        if(number > 1){
            const std::string suffix = " " + std::to_string(number);
            label = cutBodyName(base, BODY_NAME_SIZE - 1 - suffix.size()) + suffix;
        }

        bool taken = false;
        for(const RigidBody& body : model.rigidBodies)
            taken = taken || (&body != own && body.label == label);

        if(!taken)
            return label;
    }
}

void ProcessorCollection::addBodyStatus(const std::string& sentence, bool isProblem){
    std::string& sentences = isProblem ? newBodyProblems : newBodyStatus;
    if(!sentences.empty())
        sentences += ' ';
    sentences += sentence;
}

void ProcessorCollection::assignBodyIds(){
    for(size_t b = 0; b < model.rigidBodies.size(); ++b){
        RigidBody& body = model.rigidBodies[b];

        bool needsId = body.id < 0;
        for(size_t other = 0; other < b && !needsId; ++other)
            needsId = model.rigidBodies[other].id == body.id;

        if(needsId)
            body.id = nextBodyId++;
    }
}

void ProcessorCollection::loadBodies(){
    const std::filesystem::path file = "bodies.json";
    std::error_code error;

    if(!std::filesystem::exists(file, error)){
        addBodyStatus("No bodies.json yet: the bodies the host started with are used, and the first change saves them.", false);
    } else {
        std::vector<RigidBody> bodies;
        std::string problem;

        std::ifstream input(file, std::ios::binary);
        if(!input.is_open()){
            problem = "it cannot be opened";
        } else {
            try {
                problem = readBodiesJson(nlohmann::json::parse(input), bodies);
            } catch(const nlohmann::json::parse_error& parseError){
                problem = jsonParseProblem(parseError);
            } catch(const nlohmann::json::exception& jsonError){
                problem = jsonError.what();
            }
        }

        if(problem.empty()){
            model.rigidBodies = std::move(bodies);
            model.redefineRigidBody = nullptr;
            addBodyStatus("Loaded " + std::to_string(model.rigidBodies.size()) + " bodies from bodies.json.", false);
        } else {
            bodiesFileBroken = true;
            addBodyStatus("bodies.json NOT loaded (" + problem + "): the bodies the host started with are used; the first change saves them and keeps the broken file as bodies.json.broken.", true);
        }
    }

    // Every body, from bodies.json or not: a new id, a label no body
    // before it has, and coordinates of 6 decimals as bodies.json keeps
    // them:
    for(size_t b = 0; b < model.rigidBodies.size(); ++b){
        RigidBody& body = model.rigidBodies[b];
        body.id = nextBodyId++;

        const std::string label = cutBodyName(body.label);
        bool clash = label.empty();
        for(size_t other = 0; other < b && !clash; ++other)
            clash = model.rigidBodies[other].label == label;
        body.label = clash ? uniqueBodyLabel(label, &body) : label;

        for(RigidBodyMarker& marker : body.markers)
            marker.position = Vec4f(roundTo6Decimals(marker.position.x), roundTo6Decimals(marker.position.y), roundTo6Decimals(marker.position.z), 1.f);
        if(!body.markers.empty())
            body.init();
    }
}

void ProcessorCollection::saveBodies(){
    // This save holds what the definer changed so far, too:
    savedDefinerDefinitions = rigidBodyDefiner->committedDefinitions;

    const std::filesystem::path file = "bodies.json";
    const std::filesystem::path temporary = "bodies.json.tmp";

    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        output << bodiesToJson(model.rigidBodies);
        output.close();
        if(!output){
            addBodyStatus("bodies.json NOT saved: bodies.json.tmp could not be written; the next change tries again.", true);
            return;
        }
    }

    // The bodies.json that did not load at start is kept, not overwritten:
    std::error_code error;
    if(bodiesFileBroken && std::filesystem::exists(file, error)){
        const std::string problem = moveOver(file, "bodies.json.broken");
        if(!problem.empty()){
            addBodyStatus("bodies.json NOT saved: the broken bodies.json could not be kept as bodies.json.broken (" + problem + "); the next change tries again.", true);
            return;
        }
        addBodyStatus("The broken bodies.json is kept as bodies.json.broken.", false);
    }
    bodiesFileBroken = false;

    const std::string problem = moveOver(temporary, file);
    if(!problem.empty()){
        addBodyStatus("bodies.json NOT saved (" + problem + "); the next change tries again.", true);
        return;
    }

    addBodyStatus("bodies.json saved (" + std::to_string(model.rigidBodies.size()) + " bodies).", false);
}

void ProcessorCollection::saveFinishedRedefinition(){
    const int runBodyId = redefineBodyId();

    if(runBodyId != redefineRunBodyId && rigidBodyDefiner->committedDefinitions != savedDefinerDefinitions){
        addBodyStatus("Redefinition ended.", false);
        saveBodies();
    }
    redefineRunBodyId = runBodyId;
}

void ProcessorCollection::collectBodyList(BodyListData& bodyList){
    bodyList.bodyTotal = int(model.rigidBodies.size());
    bodyList.bodyCount = std::min(bodyList.bodyTotal, SNAPSHOT_MAX_BODIES);

    for(int b = 0; b < bodyList.bodyCount; ++b){
        const RigidBody& body = model.rigidBodies[b];
        SnapshotBodyDefinition& entry = bodyList.bodies[b];

        entry.bodyId = body.id;
        std::snprintf(entry.label, sizeof(entry.label), "%s", body.label.c_str());
        entry.isTracked = body.isTracked;

        entry.ballTotal = int(body.markers.size());
        entry.ballCount = std::min(entry.ballTotal, BODY_MAX_BALLS);
        for(int i = 0; i < entry.ballCount; ++i){
            const Vec4f& position = body.markers[i].position;
            entry.balls[i] = BodyBall{position.x, position.y, position.z};
        }

        entry.groundTruthTipError = body.groundTruthTipError;
        entry.groundTruthTipErrorP99 = body.groundTruthTipErrorP99;
    }

    bodyList.redefineBodyId = redefineBodyId();
    bodyList.redefineMode = model.redefineRigidBodyMode;

    // The sentences of this tick replace the status line, problems
    // first:
    if(!newBodyProblems.empty() || !newBodyStatus.empty()){
        bodyStatusIsProblem = !newBodyProblems.empty();
        bodyStatus = newBodyProblems + (newBodyProblems.empty() || newBodyStatus.empty() ? "" : " ") + newBodyStatus;
        newBodyProblems.clear();
        newBodyStatus.clear();
    }
    std::snprintf(bodyList.status, sizeof(bodyList.status), "%s", bodyStatus.c_str());
    bodyList.statusIsProblem = bodyStatusIsProblem;
}

void ProcessorCollection::publishSnapshot(steady_clock::time_point tickStartTime, int triangulatedPointCount){
    // The cameras come first, so tickDurationMs includes counting their
    // frames (see cameraCounters). The buffers are read the way
    // CameraDataProvider::process reads them: model.semaphore while going
    // through model.cameras (the receive thread can add a camera), and
    // each buffer's semaphore while reading it (the receive thread inserts
    // into it):
    std::array<SnapshotCamera, SNAPSHOT_MAX_CAMERAS> snapshotCameras;
    double hostTimestamp = cameraDataProvider->getHostTimestamp();

    model.semaphore.acquire();

    int cameraTotal = int(model.cameras.size());
    int cameraCount = std::min(cameraTotal, SNAPSHOT_MAX_CAMERAS);

    int c = 0;
    for(auto& entry : model.cameras){
        if(c >= cameraCount)
            break;

        Camera& camera = entry.second;
        CameraCounter& counter = cameraCounters[c];
        SnapshotCamera& snapshotCamera = snapshotCameras[c];
        ++c;

        camera.buffer.semaphore.acquire();
        const std::list<CameraFrame>& frames = camera.buffer.frames;

        // Another camera at this place: the counter starts over, without
        // the frames already in the buffer:
        if(counter.cameraId != entry.first){
            counter = CameraCounter();
            counter.cameraId = entry.first;
            counter.newestCountedTimestamp = frames.empty() ? -std::numeric_limits<double>::infinity() : frames.back().timestamp;
        }

        // Count the frames newer than the newest one counted, walking back
        // from the newest (the buffer is ordered by timestamp). A frame that
        // arrives older than one already counted is not counted:
        for(auto frame = frames.rbegin(); frame != frames.rend() && frame->timestamp > counter.newestCountedTimestamp; ++frame){
            counter.frameRing[counter.frameRingNext] = hostTimestamp;
            counter.frameRingNext = (counter.frameRingNext + 1) % CAMERA_FRAME_RING_LENGTH;
            counter.frameRingSize = std::min(counter.frameRingSize + 1, CAMERA_FRAME_RING_LENGTH);
        }

        snapshotCamera.cameraId = entry.first;
        snapshotCamera.enabled = !camera.ignore;
        snapshotCamera.hasFrame = !frames.empty();
        if(snapshotCamera.hasFrame){
            const CameraFrame& newest = frames.back();
            counter.newestCountedTimestamp = std::max(counter.newestCountedTimestamp, newest.timestamp);
            snapshotCamera.blobCount = int(newest.markers.size());
            snapshotCamera.lastFrameAgeMs = float((hostTimestamp - newest.timestamp) * 1000.);
        }

        camera.buffer.semaphore.release();

        // Frames per second: the ring entries of the last second, newest
        // first (they were added in time order):
        for(int i = 0; i < counter.frameRingSize; ++i){
            double countedAt = counter.frameRing[(counter.frameRingNext - 1 - i + CAMERA_FRAME_RING_LENGTH) % CAMERA_FRAME_RING_LENGTH];
            if(hostTimestamp - countedAt >= 1.)
                break;

            ++snapshotCamera.framesPerSecond;
        }
    }

    model.semaphore.release();

    float tickDurationMs = duration<float, std::milli>(steady_clock::now() - tickStartTime).count();

    std::shared_ptr<Snapshot> snapshot = std::make_shared<Snapshot>();
    snapshot->tickNumber = tickNumber;
    snapshot->tickDurationMs = tickDurationMs;
    snapshot->triangulatedPointCount = triangulatedPointCount;
    snapshot->appliedPingCount = appliedPingCount;
    snapshot->appliedCommandCount = appliedCommandCount;

    // The view layers collected in this tick. With them the block is
    // about 21 KB, still the same size in every tick:
    snapshot->layers = viewLayers;

    // The cameras counted above:
    snapshot->cameraCount = cameraCount;
    snapshot->cameraTotal = cameraTotal;
    snapshot->cameras = snapshotCameras;

    // The statistics collected in this tick:
    snapshot->stats = stats;

    // The bodies for the rigid-body pane, as this tick leaves them:
    collectBodyList(snapshot->bodyList);

    // The calibration files and New recording, as the commands left them
    // (a copy of plain values, about 4 KB, the same in every tick; no file
    // is touched here):
    snapshot->calibrationFiles = calibrationFileList;
    snapshot->recording = recording;

    // The body measurement, as its commands and processMeasureBody left
    // it (about 8.5 KB of plain values, the same in every tick; no file is
    // touched here either):
    snapshot->measureBody = measureBody;

    // The pivot calibration, as its commands and processPivot left it
    // (about 2.6 KB of plain values, the same in every tick):
    snapshot->pivot = pivotData;

    model.channel.publishSnapshot(std::move(snapshot));
}

/**
 * Copies a position (metres, world coordinates) into the plain values
 * of a snapshot.
 */
static SnapshotPosition toSnapshotPosition(const Vec4f& position){
    SnapshotPosition result;
    result.x = position.x;
    result.y = position.y;
    result.z = position.z;
    return result;
}

void ProcessorCollection::collectViewLayers(const TickData& tick){
    auto startTime = steady_clock::now();

    // Rays: one per blob of the valid frames, built with the same calls as
    // RawMarkerTriangulator::getAllRays (camera centre, getRay of the
    // camera model turned into world coordinates), 1.5 m long:
    viewLayers.rayCount = 0;
    viewLayers.rayTotal = 0;
    for(const CameraFrame& frame : tick.frames){
        if(!frame.valid)
            continue;

        auto camera = model.cameras.find(frame.uniqueCamID);

        // Like triangulation, a camera switched off gives no rays, so the
        // layer shows the rays triangulation used:
        if(camera == model.cameras.end() || camera->second.ignore)
            continue;

        CameraCalibration& calibration = camera->second.calibration;

        Mat4f matrix = calibration.getModelMatrix();
        Mat4d matrixD = matrix.toMat4d();
        Vec4d pos = matrix.getPosition().toVec4d();

        for(const ImageMarker& marker : frame.markers){
            ++viewLayers.rayTotal;
            if(viewLayers.rayCount >= SNAPSHOT_MAX_RAYS)
                continue;

            Vec4d ray = matrixD * calibration.getRay(marker.x, marker.y).toVec4d();

            SnapshotRay& snapshotRay = viewLayers.rays[viewLayers.rayCount++];
            snapshotRay.start = toSnapshotPosition(pos.toVec4f());
            snapshotRay.end = toSnapshotPosition((pos + ray * 1.5).toVec4f());
        }
    }

    // Points: model.markers, which MarkerPersistor copies from tick.markers
    // in the same order, with the detector's flags of this tick:
    const std::vector<bool>& markerInBody = rigidBodyDetector->markerInBody;
    viewLayers.pointTotal = int(model.markers.size());
    viewLayers.pointCount = std::min(viewLayers.pointTotal, SNAPSHOT_MAX_POINTS);
    for(int i = 0; i < viewLayers.pointCount; ++i){
        const Marker& marker = model.markers[i];
        SnapshotPoint& point = viewLayers.points[i];
        point.position = toSnapshotPosition(marker.position);
        point.inBody = i < int(markerInBody.size()) && markerInBody[i];
        point.isSelected = marker.isSelected;
    }

    // Bodies: pose, the balls of the definition placed by the pose, and
    // the tip (the origin of the body):
    viewLayers.bodyTotal = int(model.rigidBodies.size());
    viewLayers.bodyCount = std::min(viewLayers.bodyTotal, SNAPSHOT_MAX_BODIES);
    for(int b = 0; b < viewLayers.bodyCount; ++b){
        RigidBody& body = model.rigidBodies[b];
        SnapshotBody& snapshotBody = viewLayers.bodies[b];

        std::snprintf(snapshotBody.label, sizeof(snapshotBody.label), "%s", body.label.c_str());
        snapshotBody.bodyFound = body.bodyFound;
        snapshotBody.ballCount = 0;

        if(!body.bodyFound)
            continue;

        for(int i = 0; i < 16; ++i)
            snapshotBody.pose[i] = body.pose.data[i];

        snapshotBody.tip = toSnapshotPosition(body.pose.getPosition());

        snapshotBody.ballCount = std::min(int(body.markers.size()), SNAPSHOT_MAX_BALLS_PER_BODY);
        for(int i = 0; i < snapshotBody.ballCount; ++i){
            const Vec4f& ball = body.markers[i].position;
            snapshotBody.balls[i] = toSnapshotPosition(body.pose * Vec4f(ball.x, ball.y, ball.z, 1.f));
        }
    }

    // Tip trail: follows the first body with tracking on. One ring entry
    // per tick (a gap when the body was not found); the snapshot gets the
    // entries of the last 2 s, oldest first:
    int trailBody = -1;
    for(int b = 0; b < int(model.rigidBodies.size()); ++b){
        if(model.rigidBodies[b].isTracked){
            trailBody = b;
            break;
        }
    }

    // Also by id (after RemoveBody another body can have that index) and
    // when the balls of the body were replaced in this tick (its tip may
    // be elsewhere now):
    const int trailBodyId = trailBody >= 0 ? model.rigidBodies[trailBody].id : -1;
    const bool trailBallsReplaced = trailBodyId >= 0 && std::find(replacedBodyIds.begin(), replacedBodyIds.end(), trailBodyId) != replacedBodyIds.end();

    tipRingRestarted = trailBody != tipRingBody || trailBodyId != tipRingBodyId || trailBallsReplaced;
    if(tipRingRestarted){
        tipRingBody = trailBody;
        tipRingBodyId = trailBodyId;
        tipRingNext = 0;
        tipRingSize = 0;
    }

    if(trailBody >= 0){
        RigidBody& body = model.rigidBodies[trailBody];
        TipRingEntry& ringEntry = tipRing[tipRingNext];
        ringEntry.timestamp = tick.timestamp;
        ringEntry.trailEntry.bodyFound = body.bodyFound;
        if(body.bodyFound)
            ringEntry.trailEntry.tip = toSnapshotPosition(body.pose.getPosition());

        tipRingNext = (tipRingNext + 1) % SNAPSHOT_TIP_TRAIL_LENGTH;
        tipRingSize = std::min(tipRingSize + 1, SNAPSHOT_TIP_TRAIL_LENGTH);
    }

    viewLayers.tipTrailBody = trailBody;
    viewLayers.tipTrailCount = 0;
    for(int i = 0; i < tipRingSize; ++i){
        const TipRingEntry& ringEntry = tipRing[(tipRingNext - tipRingSize + i + SNAPSHOT_TIP_TRAIL_LENGTH) % SNAPSHOT_TIP_TRAIL_LENGTH];
        double age = tick.timestamp - ringEntry.timestamp;
        if(age < 0. || age > 2.)
            continue;

        viewLayers.tipTrail[viewLayers.tipTrailCount++] = ringEntry.trailEntry;
    }

    // Ground truth: the true ball positions, when the data has them:
    viewLayers.groundTruthTotal = int(tick.markersGTPos.size());
    viewLayers.groundTruthCount = std::min(viewLayers.groundTruthTotal, SNAPSHOT_MAX_GROUND_TRUTH);
    for(int i = 0; i < viewLayers.groundTruthCount; ++i)
        viewLayers.groundTruth[i] = toSnapshotPosition(tick.markersGTPos[i]);

    viewLayers.collectDurationMs = duration<float, std::milli>(steady_clock::now() - startTime).count();
}

/**
 * Squared distance between two positions, from x, y and z only.
 */
static float statsSquaredDistance(const Vec4f& a, const Vec4f& b){
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    const float dz = a.z - b.z;
    return dx * dx + dy * dy + dz * dz;
}

/**
 * Rank of the STATS_PERCENTILE-th percentile among `count` values sorted
 * from small to large, counted from 1: nearest rank, rounded up, as in
 * the GroundTruthEvaluator.
 */
static uint64_t statsPercentileRank(uint64_t count){
    return (count * STATS_PERCENTILE + 100 - 1) / 100;
}

/**
 * Bin of a value in metres in a histogram of the statistics: one of the
 * STATS_HISTOGRAM_BINS bins from 0 to STATS_HISTOGRAM_RANGE, or the
 * overflow bin after them.
 */
static int statsHistogramBin(float value){
    // Not below the range (this also catches NaN): the overflow bin:
    if(!(value < STATS_HISTOGRAM_RANGE))
        return STATS_HISTOGRAM_BINS;

    return std::clamp(int(value / STATS_HISTOGRAM_RANGE * STATS_HISTOGRAM_BINS), 0, STATS_HISTOGRAM_BINS - 1);
}

/**
 * The summary of the first `count` values (metres), with the exact
 * percentile. Reorders them.
 */
static StatsSummary statsSummarizeValues(std::array<float, STATS_RING_LENGTH>& values, int count){
    StatsSummary summary;
    summary.count = uint64_t(count);
    if(count == 0)
        return summary;

    double sum = 0.;
    double sumOfSquares = 0.;
    float max = values[0];
    for(int i = 0; i < count; ++i){
        sum += values[i];
        sumOfSquares += double(values[i]) * values[i];
        max = std::max(max, values[i]);
    }

    summary.mean = float(sum / count);
    summary.rms = float(std::sqrt(sumOfSquares / count));
    summary.max = max;

    const int rank = int(statsPercentileRank(uint64_t(count)));
    std::nth_element(values.begin(), values.begin() + (rank - 1), values.begin() + count);
    summary.percentile = values[rank - 1];
    return summary;
}

void ProcessorCollection::resetStats(){
    statsRingNext = 0;
    statsRingSize = 0;
    statsSinceReset = StatsSinceReset();
}

void ProcessorCollection::addToStatsCounts(StatsCounts& counts, const StatsRingEntry& entry){
    ++counts.ticks;
    counts.ghostCandidates += entry.ghostCandidates;
    counts.foundBodyBalls += entry.foundBodyBalls;
    counts.dropouts += entry.dropouts;

    if(entry.hasTruth){
        ++counts.truthTicks;
        counts.trueGhosts += entry.trueGhosts;
        counts.trueMisses += entry.trueMisses;
    }

    if(entry.hasTipBody)
        ++counts.tipBodyTicks;
    if(entry.tipFound)
        ++counts.tipFoundTicks;
    if(entry.tipState == StatsTipState::Moving)
        ++counts.tipMovingTicks;
}

void ProcessorCollection::addToStatsAccumulator(StatsAccumulator& accumulator, float value){
    accumulator.max = accumulator.count == 0 ? value : std::max(accumulator.max, value);
    ++accumulator.count;
    accumulator.sum += value;
    accumulator.sumOfSquares += double(value) * value;
    ++accumulator.histogram[statsHistogramBin(value)];
}

StatsSummary ProcessorCollection::summarizeStats(const StatsAccumulator& accumulator){
    StatsSummary summary;
    summary.count = accumulator.count;
    if(accumulator.count == 0)
        return summary;

    summary.mean = float(accumulator.sum / accumulator.count);
    summary.rms = float(std::sqrt(accumulator.sumOfSquares / accumulator.count));
    summary.max = accumulator.max;

    // The percentile lies in the first bin in which the count from below
    // reaches its rank; the upper edge of that bin is at most one bin
    // above it:
    const uint64_t rank = statsPercentileRank(accumulator.count);
    uint64_t counted = 0;
    for(int bin = 0; bin <= STATS_HISTOGRAM_BINS; ++bin){
        counted += accumulator.histogram[bin];
        if(counted < rank)
            continue;

        if(bin == STATS_HISTOGRAM_BINS){
            summary.percentileAboveRange = true;
        } else {
            const float upperEdge = float(bin + 1) * (STATS_HISTOGRAM_RANGE / STATS_HISTOGRAM_BINS);
            summary.percentile = std::min(upperEdge, accumulator.max);
        }
        break;
    }
    return summary;
}

void ProcessorCollection::fillStatsColumn(const StatsCounts& counts, StatsColumn& column){
    column.ticks = counts.ticks;
    column.ghostCandidatesPerTick = counts.ticks > 0 ? double(counts.ghostCandidates) / counts.ticks : 0.;

    column.foundBodyBalls = counts.foundBodyBalls;
    column.dropoutShare = counts.foundBodyBalls > 0 ? double(counts.dropouts) / counts.foundBodyBalls : 0.;

    column.truthTicks = counts.truthTicks;
    column.trueGhostsPerTick = counts.truthTicks > 0 ? double(counts.trueGhosts) / counts.truthTicks : 0.;
    column.trueMissesPerTick = counts.truthTicks > 0 ? double(counts.trueMisses) / counts.truthTicks : 0.;

    column.tipBodyTicks = counts.tipBodyTicks;
    column.tipFoundTicks = counts.tipFoundTicks;
    column.tipFoundShare = counts.tipBodyTicks > 0 ? double(counts.tipFoundTicks) / counts.tipBodyTicks : 0.;
    column.tipMovingTicks = counts.tipMovingTicks;
}

void ProcessorCollection::collectStats(const TickData& tick){
    auto startTime = steady_clock::now();

    // The statistics follow the body the tip trail follows (set by
    // collectViewLayers in this tick). When it changes, they all start
    // over, so that no row mixes two bodies:
    // The tip ring starting over in this tick (another body at the same
    // index, or new balls) counts as a change too.
    if(viewLayers.tipTrailBody != statsTipBody || tipRingRestarted){
        resetStats();
        statsTipBody = viewLayers.tipTrailBody;
    }

    // This tick's entry, at the next place of the ring (once the ring is
    // full, it overwrites the oldest entry):
    StatsRingEntry& entry = statsRing[statsRingNext];
    entry = StatsRingEntry();
    entry.timestamp = tick.timestamp;
    statsRingNext = (statsRingNext + 1) % STATS_RING_LENGTH;
    statsRingSize = std::min(statsRingSize + 1, STATS_RING_LENGTH);

    // Ghost candidates: points in no body, by the detector's flags of this
    // tick, as the view layers count them:
    const std::vector<bool>& markerInBody = rigidBodyDetector->markerInBody;
    for(int i = 0; i < int(model.markers.size()); ++i){
        if(!(i < int(markerInBody.size()) && markerInBody[i]))
            ++entry.ghostCandidates;
    }

    // Dropouts: balls of a found body that the detector matched to no
    // point (inlierCount is how many balls it matched):
    for(RigidBody* body : tick.allActiveRigidBodies){
        if(!body->bodyFound)
            continue;

        const int balls = int(body->markers.size());
        entry.foundBodyBalls += balls;
        entry.dropouts += std::max(0, balls - body->inlierCount);
    }

    // True ghosts and true misses, when the data has ground truth:
    const std::vector<Vec4f>& truth = tick.markersGTPos;
    entry.hasTruth = !truth.empty();
    if(entry.hasTruth){
        const float limit = STATS_TRUTH_DISTANCE * STATS_TRUTH_DISTANCE;

        for(const Marker& marker : model.markers){
            bool nearBall = false;
            for(const Vec4f& ball : truth){
                if(statsSquaredDistance(marker.position, ball) <= limit){
                    nearBall = true;
                    break;
                }
            }
            if(!nearBall)
                ++entry.trueGhosts;
        }

        for(const Vec4f& ball : truth){
            bool hasPoint = false;
            for(const Marker& marker : model.markers){
                if(statsSquaredDistance(marker.position, ball) <= limit){
                    hasPoint = true;
                    break;
                }
            }
            if(!hasPoint)
                ++entry.trueMisses;
        }
    }

    // The body of the tip. It counts only if it was processed in this
    // tick: the detector and the GroundTruthEvaluator set bodyFound and
    // groundTruthTipError only for the bodies in tick.allActiveRigidBodies:
    entry.hasTipBody = statsTipBody >= 0 && statsTipBody < int(model.rigidBodies.size());
    if(entry.hasTipBody){
        RigidBody& body = model.rigidBodies[statsTipBody];
        const bool processed = std::find(tick.allActiveRigidBodies.begin(), tick.allActiveRigidBodies.end(), &body) != tick.allActiveRigidBodies.end();

        entry.tipFound = processed && body.bodyFound;
        if(entry.tipFound)
            entry.tip = toSnapshotPosition(body.pose.getPosition());

        // The tip error of this tick, which the GroundTruthEvaluator keeps
        // on the body in mm (-1: unknown); here in metres:
        entry.hasTipError = processed && body.groundTruthTipError >= 0.f;
        if(entry.hasTipError)
            entry.tipError = body.groundTruthTipError * 0.001f;
    }

    // Jitter. How fast the mean of the tip moves: from its mean over the
    // 0.5 s before to its mean over the last 0.5 s, divided by the time
    // between the mean timestamps of the two (index 0: the 0.5 s before,
    // 1: the last 0.5 s). Only ticks in which the body was found count:
    if(!entry.hasTipBody){
        entry.tipState = StatsTipState::NoBody;
    } else if(!entry.tipFound){
        entry.tipState = StatsTipState::Lost;
    } else {
        int foundTicks[2] = {0, 0};
        double ageSum[2] = {0., 0.};
        double tipSum[2][3] = {{0., 0., 0.}, {0., 0., 0.}};
        for(int i = 0; i < statsRingSize; ++i){
            const StatsRingEntry& ringEntry = statsRing[i];
            const double age = tick.timestamp - ringEntry.timestamp;
            if(!ringEntry.tipFound || age < 0. || age >= 2. * STATS_JITTER_SECONDS)
                continue;

            const int half = age < STATS_JITTER_SECONDS ? 1 : 0;
            ++foundTicks[half];
            ageSum[half] += age;
            tipSum[half][0] += ringEntry.tip.x;
            tipSum[half][1] += ringEntry.tip.y;
            tipSum[half][2] += ringEntry.tip.z;
        }

        if(foundTicks[0] < STATS_JITTER_MIN_FOUND_TICKS || foundTicks[1] < STATS_JITTER_MIN_FOUND_TICKS){
            entry.tipState = StatsTipState::TooFew;
        } else {
            double mean[2][3];
            for(int half = 0; half < 2; ++half){
                for(int axis = 0; axis < 3; ++axis)
                    mean[half][axis] = tipSum[half][axis] / foundTicks[half];
            }

            const double dx = mean[1][0] - mean[0][0];
            const double dy = mean[1][1] - mean[0][1];
            const double dz = mean[1][2] - mean[0][2];
            const double moved = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double elapsed = ageSum[0] / foundTicks[0] - ageSum[1] / foundTicks[1];

            if(moved >= STATS_STILL_SPEED * elapsed){
                entry.tipState = StatsTipState::Moving;
            } else {
                // Still: the RMS distance of the tip from its mean over the
                // last 0.5 s:
                double squaredSum = 0.;
                for(int i = 0; i < statsRingSize; ++i){
                    const StatsRingEntry& ringEntry = statsRing[i];
                    const double age = tick.timestamp - ringEntry.timestamp;
                    if(!ringEntry.tipFound || age < 0. || age >= STATS_JITTER_SECONDS)
                        continue;

                    const double ex = ringEntry.tip.x - mean[1][0];
                    const double ey = ringEntry.tip.y - mean[1][1];
                    const double ez = ringEntry.tip.z - mean[1][2];
                    squaredSum += ex * ex + ey * ey + ez * ez;
                }

                entry.jitter = float(std::sqrt(squaredSum / foundTicks[1]));
                entry.tipState = StatsTipState::Still;
            }
        }
    }

    if(entry.tipState == StatsTipState::Moving)
        statsSinceReset.lastMovingTimestamp = tick.timestamp;

    // Since Reset: the tick joins the running sums (its jitter only once
    // it is settled, below):
    if(statsSinceReset.counts.ticks == 0)
        statsSinceReset.firstTimestamp = tick.timestamp;
    statsSinceReset.lastTimestamp = tick.timestamp;
    addToStatsCounts(statsSinceReset.counts, entry);
    if(entry.hasTipError)
        addToStatsAccumulator(statsSinceReset.tipError, entry.tipError);

    // Through the ring: a Still tick's jitter is settled once the tick is
    // 0.5 s old, and counts only if no tick since then was Moving (a start
    // of a motion shows as Moving only after a while, see
    // StatsTipState::Still). Then the last 2 s: the entries no older than
    // STATS_WINDOW_SECONDS, as for the tip trail:
    StatsCounts windowCounts;
    double windowSeconds = 0.;
    std::array<float, STATS_RING_LENGTH> jitters;
    std::array<float, STATS_RING_LENGTH> tipErrors;
    int jitterCount = 0;
    int tipErrorCount = 0;
    for(int i = 0; i < statsRingSize; ++i){
        StatsRingEntry& ringEntry = statsRing[i];
        const double age = tick.timestamp - ringEntry.timestamp;

        if(ringEntry.tipState == StatsTipState::Still && !ringEntry.jitterSettled && age >= STATS_JITTER_SECONDS){
            ringEntry.jitterSettled = true;
            ringEntry.jitterCounted = ringEntry.timestamp > statsSinceReset.lastMovingTimestamp;
            if(ringEntry.jitterCounted)
                addToStatsAccumulator(statsSinceReset.jitter, ringEntry.jitter);
        }

        if(age < 0. || age > STATS_WINDOW_SECONDS)
            continue;

        addToStatsCounts(windowCounts, ringEntry);
        windowSeconds = std::max(windowSeconds, age);
        if(ringEntry.jitterCounted)
            jitters[jitterCount++] = ringEntry.jitter;
        if(ringEntry.hasTipError)
            tipErrors[tipErrorCount++] = ringEntry.tipError;
    }

    // The finished numbers for the snapshot:
    stats.tipBody = entry.hasTipBody ? statsTipBody : -1;
    stats.tipBodyLabel[0] = '\0';
    if(entry.hasTipBody)
        std::snprintf(stats.tipBodyLabel, sizeof(stats.tipBodyLabel), "%s", model.rigidBodies[statsTipBody].label.c_str());
    stats.tipNow = entry.tipState;
    stats.jitterNow = entry.jitter;

    fillStatsColumn(windowCounts, stats.window);
    stats.window.seconds = windowSeconds;
    stats.window.jitter = statsSummarizeValues(jitters, jitterCount);
    stats.window.tipError = statsSummarizeValues(tipErrors, tipErrorCount);

    fillStatsColumn(statsSinceReset.counts, stats.sinceReset);
    stats.sinceReset.seconds = statsSinceReset.lastTimestamp - statsSinceReset.firstTimestamp;
    stats.sinceReset.jitter = summarizeStats(statsSinceReset.jitter);
    stats.sinceReset.tipError = summarizeStats(statsSinceReset.tipError);

    stats.collectDurationMs = duration<float, std::milli>(steady_clock::now() - startTime).count();
}
