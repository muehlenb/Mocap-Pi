#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <numbers>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "src/processors/Processor.h"

/**
 * Compares every tracked rigid body with the ground truth of the current tick
 * (camera ID 999)
 * writes one row per body.
 * and tick to cam_groundTruthErrors.csv in the working directory. 
 * only bodies with exactly as many markers as the ground truth are evaluated.
 * the tip is the body origin.
 **/
class GroundTruthEvaluator : public Processor {
public:
    GroundTruthEvaluator(DataModel& model)
        : Processor(model) {}

    /**
     * Forgets the tip errors kept for the body at this address and sets
     * its tip error and P99 to unknown. The history is kept by address,
     * so ProcessorCollection calls this when the body's balls are
     * replaced and when another body takes its place in
     * model.rigidBodies (RemoveBody, AddBody); its P99 would otherwise
     * go on with the old balls' or the other body's errors.
     */
    void forgetBody(RigidBody* rb) {
        history.erase(rb);
        rb->groundTruthTipError = -1.f;
        rb->groundTruthTipErrorP99 = -1.f;
    }

    /**
     * The CSV file in the working directory, and its header line.
     */
    static constexpr const char* FILE_NAME = "cam_groundTruthErrors.csv";
    static constexpr const char* FILE_HEADER = "Time,Found,TipError_mm,CentroidError_mm,RotationError_deg,Inliers,WrongIdentity,RigidBody\n";

    /**
     * For New recording (ProcessorCollection), which renames the file in
     * between: closes it, which writes out the rows still buffered, and
     * returns whether it was open.
     */
    bool closeFile() {
        const bool wasOpen = file.is_open();
        file.close();
        return wasOpen;
    }

    /**
     * For New recording: opens the file fresh (emptied, with its header
     * line) or appending (to go on with the same recording), and returns
     * whether it is open. From then on process() never opens the file
     * itself, so it is opened only while a command runs.
     */
    bool openFile(bool fresh) {
        openAtFirstRow = false;
        file.open(FILE_NAME, fresh ? std::ios::out | std::ios::trunc : std::ios::out | std::ios::app);
        if(fresh)
            file << FILE_HEADER;
        return file.is_open();
    }

    void process(TickData& tick) override {
        const size_t count = tick.markersGTPos.size();

        for(auto it = history.begin(); it != history.end();){
            const bool active = std::find(tick.allActiveRigidBodies.begin(), tick.allActiveRigidBodies.end(), it->first) != tick.allActiveRigidBodies.end();
            it = active ? std::next(it) : history.erase(it);
        }
        for(RigidBody* rb : tick.allActiveRigidBodies){
            rb->groundTruthTipError = -1.f;
            if(count < 3 || rb->markers.size() != count){
                rb->groundTruthTipErrorP99 = -1.f;
                history.erase(rb);
            }
        }

        if(count < 3)
            return;

        for(RigidBody* rb : tick.allActiveRigidBodies){
            if(rb->markers.size() != count)
                continue;

            Eigen::Matrix3Xd body(3, count), truth(3, count);
            for(size_t i = 0; i < count; ++i){
                const Vec4f& m = rb->markers[i].position;
                const Vec4f& g = tick.markersGTPos[i];
                body.col(i) = Eigen::Vector3d(m.x, m.y, m.z);
                truth.col(i) = Eigen::Vector3d(g.x, g.y, g.z);
            }
            const Eigen::Matrix4d truePose = Eigen::umeyama(body, truth, false);

            // The first file of a run is opened at its first row, as
            // before; after a New recording only openFile() opens it:
            if(!file.is_open() && openAtFirstRow){
                file.open(FILE_NAME);
                file << FILE_HEADER;
            }

            char row[160];
            if(!rb->bodyFound){
                std::snprintf(row, sizeof(row), "%.6f,0,,,,0,0,", tick.timestamp);
                file << row << rb->label << "\n";
                continue;
            }

            const Eigen::Matrix4d estimatedPose = Mat4f::toEigen(rb->pose).cast<double>();
            const Eigen::Matrix3d estimatedRotation = estimatedPose.block<3, 3>(0, 0);
            const Eigen::Matrix3d trueRotation = truePose.block<3, 3>(0, 0);
            const Eigen::Vector3d translationDelta = estimatedPose.block<3, 1>(0, 3) - truePose.block<3, 1>(0, 3);
            const Eigen::Vector3d centroid = body.rowwise().mean();

            const double tipError = translationDelta.norm();
            const double centroidError = ((estimatedRotation - trueRotation) * centroid + translationDelta).norm();

            const Eigen::Matrix3d delta = estimatedRotation.transpose() * trueRotation;
            const double sine = 0.5 * Eigen::Vector3d(delta(2, 1) - delta(1, 2), delta(0, 2) - delta(2, 0), delta(1, 0) - delta(0, 1)).norm();
            const double rotationError = std::atan2(sine, (delta.trace() - 1.0) / 2.0) * 180.0 / std::numbers::pi;

            bool wrongIdentity = false;
            for(size_t i = 0; i < count && !wrongIdentity; ++i){
                const Eigen::Vector3d estimated = estimatedRotation * body.col(i) + estimatedPose.block<3, 1>(0, 3);
                Eigen::Index nearest = 0;
                (truth.colwise() - estimated).colwise().squaredNorm().minCoeff(&nearest);
                wrongIdentity = size_t(nearest) != i;
            }

            std::deque<float>& recent = history[rb];
            recent.push_back(float(tipError * 1000.0));
            if(recent.size() > 1200)
                recent.pop_front();
            std::vector<float> sorted(recent.begin(), recent.end());
            const size_t rank = (sorted.size() * 99 + 99) / 100;
            std::nth_element(sorted.begin(), sorted.begin() + (rank - 1), sorted.end());
            rb->groundTruthTipError = float(tipError * 1000.0);
            rb->groundTruthTipErrorP99 = sorted[rank - 1];

            std::snprintf(row, sizeof(row), "%.6f,1,%.4f,%.4f,%.4f,%d,%d,", tick.timestamp,
                          tipError * 1000.0, centroidError * 1000.0, rotationError, rb->inlierCount, wrongIdentity ? 1 : 0);
            file << row << rb->label << "\n";
        }
    }

private:
    std::ofstream file;
    std::unordered_map<RigidBody*, std::deque<float>> history;

    /**
     * Does process() open the file at its first row (the first recording
     * of a run)? openFile() turns this off.
     */
    bool openAtFirstRow = true;
};
