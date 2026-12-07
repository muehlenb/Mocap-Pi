#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
#include "src/util/math/RBPredictor.h"
#include "src/util/math/Mat4.h"
#include "src/util/math/Vec4.h"
#include "RawMarker.h"

/**
 * A definition of a marker within a rigid body.
 */
struct RigidBodyMarker {
    int id;
    Vec4f position;

    std::vector<float> dist;

    RigidBodyMarker(Vec4f position) :
        position(position){}
};

/**
 * Represents a rigid body with its 6D pose
 * 
 */
struct RigidBody {
    /**
	 * Name of the rigid body.
	 */
	std::string label;

    /**
     * Pose of rigid body
     */
    Mat4f pose;

    /**
     * switch on/off tracking of rigid body
     */
    bool isTracked;

    /**
     * Unique id of the body in DataModel::rigidBodies, given by the
     * processing thread (ProcessorCollection::assignBodyIds) and never
     * reused while the host runs. Commands name a body by it (see
     * AddBody in Channel.h). -1: none given yet.
     */
    int id = -1;

    /**
     * Average Point (arithmetic mid) of all markers.
     *
     * Important when Rigid Body has only 3 markers
     * (for SVD based Transformation Estimation).
     */
    Vec4f averagePoint;

    /**
     * Was the body found in the current frame?
     */
    bool bodyFound = false;

    /**
     * How many frames passed since the body was last visible?
     */
    int notSeenSince = 999;

    /**
     * markers used in the last accepted fit (0 while not found).
     */
    int inlierCount = 0;

    /**
     * Tip error against ground truth in mm this tick
     * and the P99 of the last 1200 found ticks. -1 when unknown.
     */
    float groundTruthTipError = -1.f;
    float groundTruthTipErrorP99 = -1.f;

    /**
     * The rigid body markers
     */
    std::vector<RigidBodyMarker> markers;

    /**
     * Creates an uninitialized rigid body without markers.
     */
    RigidBody(){};

    /**
     * Creates an initialized rigid body with the given marker positions.
     */
    RigidBody(std::vector<Vec4f> markerPositions){
        for(Vec4f& position : markerPositions){
            markers.push_back(RigidBodyMarker(position));
        }
        init();
    }

    /**
     * Creates an initialized rigid body with the given markers.
     */
    RigidBody(std::vector<RigidBodyMarker> markers)
        : markers(std::move(markers))
    {
        init();
    }

    /**
     * Calculate distances between the attached rigid body markers
     * to be able to track it efficiently.
     */
    void init(){
        // Calculate average point:
        averagePoint = Vec4f();
        for(RigidBodyMarker& marker : markers){
            averagePoint = averagePoint + marker.position;
        }
        averagePoint = averagePoint / markers.size();
        averagePoint.w = 1;

        // Clear distances:
        for(RigidBodyMarker& marker : markers){
            marker.dist.clear();
        }

        // Reinit distances:
        for(int i=0; i<markers.size(); ++i) {
            std::vector<float> dist;
            for(int j=0; j<markers.size(); ++j) {
                if(i==j)
                    continue;
                dist.push_back(markers[i].position.distanceTo(markers[j].position));
            }
            markers[i].dist = dist;
        }
    }

    /**
     * Returns the number of available markers
     */
    unsigned int getMarkerNum(){
        return markers.size();
    }
};

/**
 * How far a ball of a body file may lie from the body's origin along
 * each axis, in metres. More is a typing error or a file in millimetres.
 */
constexpr double BODY_MAX_COORDINATE = 2.0;

/**
 * Rounds a ball coordinate in metres to 6 decimals (1 micrometre), as
 * bodies.json, the scripts' body files and the editor keep them. A float
 * holds such a value closely enough that "%.6f" writes it back unchanged
 * while it is below 16 m, so a body keeps its numbers through a save and
 * a load.
 */
inline float roundTo6Decimals(double metres){
    const double rounded = std::round(metres * 1e6) / 1e6;

    // Never -0, which "%.6f" would write as -0.000000:
    return float(rounded == 0.0 ? 0.0 : rounded);
}

/**
 * Reads the balls of a body from the "markers" array of a body file:
 * measured_body.json, tool_tip.json, a recording's tool.json or an entry
 * of bodies.json, all [[x, y, z], ...] in metres. Every coordinate is
 * rounded to 6 decimals. Returns false, and in `problem` why, if
 * `markers` is not such an array. Any number of balls passes here; the
 * callers check how many.
 */
inline bool readBodyMarkers(const nlohmann::json& markers, std::vector<Vec4f>& balls, std::string& problem){
    balls.clear();

    if(!markers.is_array()){
        problem = "markers is not an array";
        return false;
    }

    for(size_t i = 0; i < markers.size(); ++i){
        const nlohmann::json& ball = markers[i];
        const std::string where = "markers[" + std::to_string(i) + "]";

        if(!ball.is_array() || ball.size() != 3){
            problem = where + " is not [x, y, z]: a ball needs exactly 3 numbers";
            return false;
        }

        double xyz[3];
        for(size_t k = 0; k < 3; ++k){
            if(!ball[k].is_number()){
                problem = where + " holds something that is not a number";
                return false;
            }

            xyz[k] = ball[k].get<double>();
            if(!std::isfinite(xyz[k]) || std::abs(xyz[k]) > BODY_MAX_COORDINATE){
                char text[160];
                std::snprintf(text, sizeof(text), " has the coordinate %g, but balls are in metres within %g m of the origin (is the file in millimetres?)", xyz[k], BODY_MAX_COORDINATE);
                problem = where + text;
                return false;
            }
        }

        balls.push_back(Vec4f(roundTo6Decimals(xyz[0]), roundTo6Decimals(xyz[1]), roundTo6Decimals(xyz[2]), 1.f));
    }
    return true;
}

/**
 * The message of a nlohmann::json parse error without its
 * "[json.exception...]" prefix, such as "parse error at line 3,
 * column 5: ...".
 */
inline std::string jsonParseProblem(const nlohmann::json::parse_error& error){
    const std::string text = error.what();
    const size_t start = text.find("] ");
    return start == std::string::npos ? text : text.substr(start + 2);
}
