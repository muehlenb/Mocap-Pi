#pragma once

#define IMGUI_HEADCOL_ABORT ImVec4(0.5f, 0.2f, 0.2f, 1.f)
#define IMGUI_HEADCOL_ABORT_HOVER ImVec4(0.65f, 0.3f, 0.3f, 1.f)

#define IMGUI_HEADCOL_CALIB_UNUSABLE ImVec4(0.7f, 0.0f, 0.0f, 1.f)
#define IMGUI_HEADCOL_CALIB_VERY_BAD ImVec4(0.7f, 0.2f, 0.0f, 1.f)
#define IMGUI_HEADCOL_CALIB_BAD ImVec4(0.7f, 0.4f, 0.0f, 1.f)
#define IMGUI_HEADCOL_CALIB_SUFFICIENT ImVec4(0.7f, 0.7f, 0.0f, 1.f)
#define IMGUI_HEADCOL_CALIB_GOOD ImVec4(0.4f, 0.7f, 0.0f, 1.f)
#define IMGUI_HEADCOL_CALIB_VERY_GOOD ImVec4(0.0f, 0.7f, 0.0f, 1.f)

#define IMGUI_TEXTCOL_PROBLEM ImVec4(1.f, 0.45f, 0.3f, 1.f)

#include <algorithm>
#include <cstdio>
#include <cstring>

#include <imgui_internal.h>
#include <imgui.h>

#include "src/processors/ProcessorCollection.h"

struct CalibrationPaneUI {

    static ImVec4 mapObservationNumToColor(int num){
        if(num < 80)
            return IMGUI_HEADCOL_CALIB_UNUSABLE;
        else if(num < 150)
            return IMGUI_HEADCOL_CALIB_VERY_BAD;
        else if(num < 300)
            return IMGUI_HEADCOL_CALIB_BAD;
        else if(num < 500)
            return IMGUI_HEADCOL_CALIB_SUFFICIENT;
        else if(num < 8000)
            return IMGUI_HEADCOL_CALIB_GOOD;
        else
            return IMGUI_HEADCOL_CALIB_VERY_GOOD;

    }

    /**
     * A status line of the snapshot, wrapped, in a warning colour when it
     * needs attention.
     */
    static void renderStatus(const char* status, bool isProblem){
        if(status[0] == '\0')
            return;

        if(isProblem)
            ImGui::PushStyleColor(ImGuiCol_Text, IMGUI_TEXTCOL_PROBLEM);
        ImGui::TextWrapped("%s", status);
        if(isProblem)
            ImGui::PopStyleColor();
    }

    /**
     * Load calibration: the camera arrays of the working directory, from
     * the snapshot (newest first), with Load selected and Refresh list.
     * Only the processing thread reads the files, by these commands; this
     * posts them and reads the snapshot.
     */
    static void renderCalibrationFiles(const CalibrationFileListData& list, Channel& channel){
        static char selectedFile[CALIBRATION_FILE_NAME_SIZE] = {};

        static bool listRequested = false;
        if(!listRequested){
            channel.postCommand(ListCalibrationFiles{});
            listRequested = true;
        }

        ImGui::Text("Load calibration:");

        // Forget a picked file that the list no longer has
        bool selectedListed = false;
        for(int i = 0; i < list.fileCount; ++i)
            selectedListed = selectedListed || std::strcmp(selectedFile, list.files[i].fileName) == 0;
        if(!selectedListed)
            selectedFile[0] = '\0';

        if(!list.listed){
            ImGui::TextDisabled("Listing the files...");
        } else if(list.fileTotal == 0){
            ImGui::TextWrapped("No .json file with a camera array in the working directory.");
        } else {
            // Up to 4 files high, then it scrolls:
            const int lines = std::min(list.fileCount, 4) * 2 + (list.fileTotal > list.fileCount ? 2 : 0);
            const float height = float(lines) * ImGui::GetTextLineHeightWithSpacing() + 2.f * ImGui::GetStyle().WindowPadding.y;
            ImGui::BeginChild("CalibrationFiles", ImVec2(0.f, height), true);
            for(int i = 0; i < list.fileCount; ++i){
                const SnapshotCalibrationFile& file = list.files[i];
                char label[CALIBRATION_FILE_NAME_SIZE + 64];
                std::snprintf(label, sizeof(label), "%s\n    %s, %d camera%s", file.fileName, file.time, file.cameraCount, file.cameraCount == 1 ? "" : "s");

                ImGui::PushID(i);
                if(ImGui::Selectable(label, std::strcmp(selectedFile, file.fileName) == 0))
                    std::snprintf(selectedFile, sizeof(selectedFile), "%s", file.fileName);
                if(ImGui::IsItemHovered())
                    ImGui::SetTooltip("%s", file.fileName);
                ImGui::PopID();
            }
            if(list.fileTotal > list.fileCount)
                ImGui::TextDisabled("%d more not listed: only the %d newest,\nwith names up to %d bytes.", list.fileTotal - list.fileCount, CALIBRATION_FILE_MAX_COUNT, CALIBRATION_FILE_NAME_SIZE - 1);
            ImGui::EndChild();
        }

        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 2.0f));
        float halfWidth = ImGui::GetContentRegionAvail().x / 2;
        ImGui::BeginDisabled(selectedFile[0] == '\0');
        if(ImGui::Button("Load selected", ImVec2(halfWidth, 24))){
            LoadCalibration command;
            std::snprintf(command.fileName, sizeof(command.fileName), "%s", selectedFile);
            channel.postCommand(command);
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if(ImGui::Button("Refresh list", ImVec2(halfWidth, 24)))
            channel.postCommand(ListCalibrationFiles{});
        ImGui::PopStyleVar(1);

        renderStatus(list.status, list.statusIsProblem);
    }

    /**
     * New recording: the button and how the last one went (see
     * NewRecording in Channel.h).
     */
    static void renderRecording(const RecordingData& recording, Channel& channel){
        if(ImGui::Button("New recording", ImVec2(ImGui::GetContentRegionAvail().x, 24)))
            channel.postCommand(NewRecording{});
        if(ImGui::IsItemHovered())
            ImGui::SetTooltip("Keeps the CSV files so far as cam_..._<date_time>.csv\nand starts fresh ones from the next tick on.");

        renderStatus(recording.status, recording.statusIsProblem);
    }

    static void render(DataModel& model, ProcessorCollection& processors){
        static bool wasOptimizing = false;
        const bool isOptimizing = processors.cameraCalibrator->isOptimizingCalibration();
        if(wasOptimizing && !isOptimizing)
            model.channel.postCommand(ListCalibrationFiles{});
        wasOptimizing = isOptimizing;

        if(ImGui::CollapsingHeader("Calibration", ImGuiTreeNodeFlags_DefaultOpen)){
            ImGui::Text("Cameras: %i ", int(processors.cameraCalibrator->calibrations.size()));

            std::shared_ptr<const Snapshot> snapshot = model.channel.getLatestSnapshot();
            if(ImGui::Button("Ping##Channel")){
                model.channel.postCommand(Ping{});
            }
            ImGui::SameLine();
            ImGui::Text("Tick %llu | %.2f ms | points: %i | pings: %i",
                        static_cast<unsigned long long>(snapshot->tickNumber), snapshot->tickDurationMs,
                        snapshot->triangulatedPointCount, snapshot->appliedPingCount);
            ImGui::Separator();

            if(processors.cameraCalibrator->isOptimizingCalibration()){
                ImGui::Text("Optimizing...");
                ImGui::TextWrapped("TODO: Progress view and control.");

            } else if(processors.cameraCalibrator->getIsCollectingObservations()){
                ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(0,255,0,255));
                ImGui::TextWrapped("Please move the calibration stick. Observations are recorded now!");
                ImGui::PopStyleColor();
                ImGui::Separator();
                std::map<int, std::vector<std::pair<int, ImageMarker>>>& observationCounts = processors.cameraCalibrator->getObservations();
                ImGui::Text("Observations:");
                for(auto& observationEntry : observationCounts){
                    int observationCount = int(observationEntry.second.size());

                    ImGui::Text("    Cam %i: ", observationEntry.first);
                    ImGui::SameLine();
                    ImGui::PushStyleColor(ImGuiCol_Text, mapObservationNumToColor(observationCount));
                    ImGui::Text("%i", observationCount);
                    ImGui::PopStyleColor();
                }

                ImGui::Separator();
                ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
                ImGui::Combo("##1", &CalibrationSticks::selectedCalibStick, CalibrationSticks::calibrationStickNames, CalibrationSticks::calibrationStickNum);

                ImGui::Separator();
                ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 2.0f));
                int regionAvailX = ImGui::GetContentRegionAvail().x / 2;
                if(ImGui::Button("Finalize!", ImVec2(regionAvailX, 24))){
                    processors.cameraCalibrator->triggerCalibration();
                }
                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Button, IMGUI_HEADCOL_ABORT);
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, IMGUI_HEADCOL_ABORT_HOVER);
                if(ImGui::Button("Abort", ImVec2(regionAvailX, 24))){
                    processors.cameraCalibrator->abortObservationCollection();
                }
                ImGui::PopStyleColor(2);
                ImGui::PopStyleVar(1);
            } else {
                if(model.cameras.size() > 0){
                    if (ImGui::BeginTable("Calibration Precision", 3))
                    {
                        ImGui::Text("Calibration Error");
                        ImGui::Separator();
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);
                        ImGui::Text("Camera");
                        ImGui::TableSetColumnIndex(1);
                        ImGui::Text("2D Proj. (px)");
                        ImGui::TableSetColumnIndex(2);
                        ImGui::Text("3D (mm/m)");

                        for (auto& cameraEntry : model.cameras)
                        {
                            Camera& camera = cameraEntry.second;
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0);
                            ImGui::Text("%i (n=%i)", cameraEntry.first, camera.calibration.calib_observation_num);
                            ImGui::TableSetColumnIndex(1);
                            ImGui::Text("%.3f", camera.calibration.calib_reprojection_error);
                            ImGui::TableSetColumnIndex(2);
                            ImGui::Text("%.3f", camera.calibration.calib_distance_error * 1000);

                        }
                        ImGui::EndTable();
                    }
                }
                ImGui::Separator();
                if(ImGui::Button("Start new calibration", ImVec2(ImGui::GetContentRegionAvail().x, 24))){
                    processors.cameraCalibrator->startObservationCollection();
                }
                ImGui::Separator();
                renderCalibrationFiles(snapshot->calibrationFiles, model.channel);
            }

            ImGui::Separator();
            renderRecording(snapshot->recording, model.channel);

            ImGui::Separator();
            ImGui::Text("");
            ImGui::Separator();
        }
    }
};
