#pragma once

#include <cstdio>

#include <imgui_internal.h>
#include <imgui.h>

#include "src/model/Channel.h"

/**
 * A camera whose newest frame is older than this many milliseconds shows
 * as stale.
 */
constexpr float CAMERA_STALE_AFTER_MS = 500.f;

/**
 * Switches of the layers of the 3D view, and Hold view. They live in the
 * UI only: processing never reads them, so they need no command (see
 * Channel.h). The 3D view reads them in the same frame, so a switch
 * takes effect at once.
 */
struct ViewLayerSettings {
    bool showRays = true;
    bool showPointsInBody = true;
    bool showPointsInNoBody = true;
    bool showBodies = true;
    bool showTips = true;
    bool showTipTrail = true;
    bool showGroundTruth = true;

    /**
     * Keep drawing the snapshot that was the newest when this was
     * switched on, while processing and playback go on.
     */
    bool holdView = false;
};

struct ViewPaneUI {

    /**
     * Draws the checkboxes of the view layers and Hold view, each with
     * what the shown snapshot holds for it. `shown` is the snapshot the
     * 3D view draws, `latest` the newest one; they differ only while
     * Hold view is on.
     *
     * Then one row per camera, from `latest` even while Hold view is on,
     * because its checkbox switches the camera in live processing: it
     * posts SetCameraEnabled on `channel`.
     */
    static void render(ViewLayerSettings& settings, const Snapshot& shown, const Snapshot& latest, Channel& channel) {
        const ViewLayerData& layers = shown.layers;

        ImGui::Checkbox("Hold view", &settings.holdView);
        if (settings.holdView) {
            ImGui::SameLine();
            ImGui::TextDisabled("tick %llu (now %llu)",
                static_cast<unsigned long long>(shown.tickNumber),
                static_cast<unsigned long long>(latest.tickNumber));
        }

        ImGui::Checkbox("Rays (cyan)", &settings.showRays);
        renderCount(layers.rayCount, layers.rayTotal);

        int pointsInBody = 0;
        for (int i = 0; i < layers.pointCount; ++i) {
            if (layers.points[i].inBody)
                ++pointsInBody;
        }

        ImGui::Checkbox("Points in a body (grey)", &settings.showPointsInBody);
        ImGui::SameLine();
        ImGui::TextDisabled("%d", pointsInBody);

        ImGui::Checkbox("Points in no body (magenta)", &settings.showPointsInNoBody);
        ImGui::SameLine();
        ImGui::TextDisabled("%d", layers.pointCount - pointsInBody);

        if (layers.pointCount < layers.pointTotal)
            ImGui::TextDisabled("Points: %d of %d shown", layers.pointCount, layers.pointTotal);

        int bodiesFound = 0;
        for (int i = 0; i < layers.bodyCount; ++i) {
            if (layers.bodies[i].bodyFound)
                ++bodiesFound;
        }

        ImGui::Checkbox("Rigid bodies (axes, balls)", &settings.showBodies);
        ImGui::SameLine();
        ImGui::TextDisabled("%d found", bodiesFound);

        ImGui::Checkbox("Tips (yellow)", &settings.showTips);

        ImGui::Checkbox("Tip trail, 2 s (yellow)", &settings.showTipTrail);
        ImGui::Indent();
        if (layers.tipTrailBody < 0) {
            ImGui::TextDisabled("No body with tracking on");
        } else if (layers.tipTrailBody < layers.bodyCount) {
            const SnapshotBody& body = layers.bodies[layers.tipTrailBody];
            ImGui::TextDisabled("Follows %s%s", body.label, body.bodyFound ? "" : " (not found)");
        } else {
            ImGui::TextDisabled("Follows body %d", layers.tipTrailBody + 1);
        }
        ImGui::Unindent();

        ImGui::Checkbox("Ground truth (white, hollow)", &settings.showGroundTruth);
        if (layers.groundTruthTotal > 0) {
            renderCount(layers.groundTruthCount, layers.groundTruthTotal);
        } else {
            ImGui::SameLine();
            ImGui::TextDisabled("none");
        }

        ImGui::TextDisabled("Layers: %.3f ms per tick", layers.collectDurationMs);

        renderCameras(latest, channel);
    }

private:
    /**
     * One row per camera: its checkbox, which posts SetCameraEnabled,
     * then the frames that came in during the last second, the blobs in
     * its newest frame and that frame's age. A camera without a frame, or
     * whose newest frame is older than CAMERA_STALE_AFTER_MS, shows as
     * stale.
     */
    static void renderCameras(const Snapshot& latest, Channel& channel) {
        const ImVec4 staleColor(1.f, 0.6f, 0.f, 1.f);

        ImGui::Separator();
        ImGui::Text("Cameras");

        if (latest.cameraTotal == 0) {
            ImGui::TextDisabled("No camera yet");
            return;
        }

        for (int i = 0; i < latest.cameraCount; ++i) {
            const SnapshotCamera& camera = latest.cameras[i];

            ImGui::PushID(camera.cameraId);

            char label[16];
            std::snprintf(label, sizeof(label), "%d", camera.cameraId);
            bool enabled = camera.enabled;
            if (ImGui::Checkbox(label, &enabled))
                channel.postCommand(SetCameraEnabled{camera.cameraId, enabled});
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Use camera %d in triangulation (its calibration stays)", camera.cameraId);

            ImGui::SameLine();
            if (!camera.hasFrame) {
                ImGui::TextColored(staleColor, "stale, no frame yet");
            } else {
                if (camera.lastFrameAgeMs > CAMERA_STALE_AFTER_MS) {
                    ImGui::TextColored(staleColor, "stale");
                    ImGui::SameLine();
                }
                ImGui::TextDisabled("%d fps, %d blobs, %.0f ms",
                    camera.framesPerSecond, camera.blobCount, camera.lastFrameAgeMs);
            }

            ImGui::PopID();
        }

        if (latest.cameraCount < latest.cameraTotal)
            ImGui::TextDisabled("Cameras: %d of %d shown", latest.cameraCount, latest.cameraTotal);
    }

    /**
     * Shows a count after the last item, as "count of total" when the
     * snapshot's bound left some out.
     */
    static void renderCount(int count, int total) {
        ImGui::SameLine();
        if (count < total)
            ImGui::TextDisabled("%d of %d", count, total);
        else
            ImGui::TextDisabled("%d", count);
    }
};
