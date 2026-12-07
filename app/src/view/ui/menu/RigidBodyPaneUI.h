
#pragma once

#include <imgui_internal.h>
#include <imgui.h>

#include "src/processors/ProcessorCollection.h"
#include "src/view/ViewData.h"

#include <string>
#include <cstdio>
#include <cstring>
#include <cfloat>
#include <cmath>
#include <algorithm>
#include <exception>
#include <filesystem>
#include <fstream>
#include <map>
#include <system_error>
#include <vector>

#include <nlohmann/json.hpp>

/**
 * The rigid-body pane. It reads the bodies only from the snapshot and
 * changes them only through commands (see Channel.h). The .json files
 * of Load body it reads itself, but never bodies.json, which belongs to
 * the processing thread.
 */
struct RigidBodyPaneUI {

    /**
     * Ball edits not applied yet, of a body (key: its id) or of the new
     * body (key NEW_BODY; ids start at 1). sentAs is the number that
     * Channel::postCommand gave the command applying them (0: not sent
     * yet); the draft stays on screen until a snapshot has it.
     */
    struct Draft {
        std::vector<Vec4f> balls;
        uint64_t sentAs = 0;
    };

    static constexpr int NEW_BODY = 0;

    /**
     * A .json file of the working directory for Load body: one whose top
     * level has "markers", or one that does not parse (it may be a body
     * file with a typo).
     */
    struct BodyFile {
        std::filesystem::path path;
        std::string fileName;
        std::string bodyName;
        bool isBodyFile = false;
        bool usable = false;
        std::vector<Vec4f> balls;
        std::string problem;
    };

    static ImVec4 problemColour() {
        return ImVec4(1.f, 0.6f, 0.3f, 1.f);
    }

    static void wrappedText(const std::string& text, bool isProblem) {
        ImGui::PushStyleColor(ImGuiCol_Text, isProblem ? problemColour() : ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        ImGui::TextWrapped("%s", text.c_str());
        ImGui::PopStyleColor();
    }

    static std::string toUtf8(const std::filesystem::path& path) {
        const std::u8string text = path.u8string();
        return std::string(reinterpret_cast<const char*>(text.data()), text.size());
    }

    static std::string lowerAscii(std::string text) {
        for (char& c : text) {
            if (c >= 'A' && c <= 'Z')
                c = char(c - 'A' + 'a');
        }
        return text;
    }

    static void setBalls(const std::vector<Vec4f>& balls, int& ballCount, std::array<BodyBall, BODY_MAX_BALLS>& target) {
        ballCount = std::min(static_cast<int>(balls.size()), BODY_MAX_BALLS);
        for (int i = 0; i < ballCount; ++i)
            target[i] = BodyBall{balls[i].x, balls[i].y, balls[i].z};
    }

    /**
     * Reads one .json file for Load body. Balls are rounded to 6
     * decimals, as the processing thread keeps them.
     */
    static BodyFile readBodyFile(const std::filesystem::path& path) {
        BodyFile file;
        file.path = path;
        file.fileName = toUtf8(path.filename());
        file.bodyName = cutBodyName(toUtf8(path.stem()));

        std::ifstream input(path, std::ios::binary);
        if (!input.is_open()) {
            file.isBodyFile = true;
            file.problem = "cannot be opened";
            return file;
        }

        nlohmann::json json;
        try {
            json = nlohmann::json::parse(input);
        } catch (const nlohmann::json::parse_error& error) {
            file.isBodyFile = true;
            file.problem = "does not parse: " + jsonParseProblem(error);
            return file;
        }

        const auto markers = json.find("markers");
        if (markers == json.end())
            return file;

        file.isBodyFile = true;
        if (!readBodyMarkers(*markers, file.balls, file.problem))
            return file;

        const int count = static_cast<int>(file.balls.size());
        if (count < BODY_MIN_BALLS || count > BODY_MAX_BALLS) {
            file.problem = "has " + std::to_string(count) + " balls, a body has " + std::to_string(BODY_MIN_BALLS) + " to " + std::to_string(BODY_MAX_BALLS);
            file.balls.clear();
            return file;
        }

        file.usable = true;
        return file;
    }

    /**
     * The body files of the working directory, sorted by name.
     */
    static void listBodyFiles(std::vector<BodyFile>& files, std::string& problem) {
        files.clear();
        problem.clear();

        try {
            std::error_code error;
            const std::filesystem::path folder = std::filesystem::current_path(error);

            std::filesystem::directory_iterator entry;
            if (!error)
                entry = std::filesystem::directory_iterator(folder, error);

            for (; !error && entry != std::filesystem::directory_iterator(); entry.increment(error)) {
                std::error_code typeError;
                if (!entry->is_regular_file(typeError))
                    continue;

                const std::filesystem::path& path = entry->path();
                if (lowerAscii(toUtf8(path.extension())) != ".json")
                    continue;

                if (lowerAscii(toUtf8(path.filename())) == "bodies.json")
                    continue;

                BodyFile file = readBodyFile(path);
                if (file.isBodyFile)
                    files.push_back(std::move(file));
            }

            if (error)
                problem = "The working directory could not be read: " + error.message();
        } catch (const std::exception& exception) {
            problem = std::string("The working directory could not be read: ") + exception.what();
        }

        std::sort(files.begin(), files.end(), [](const BodyFile& a, const BodyFile& b) { return a.fileName < b.fileName; });
    }

    /**
     * One ball as a row: its index, then its three coordinates with all 6
     * decimals, right-aligned in columns. The caller pushes the small
     * font: the pane is too narrow for three such numbers in the default
     * one. overSelectable: the row is drawn on top of a Selectable that
     * starts at rowX.
     */
    static void ballRow(int index, const Vec4f& ball, bool overSelectable, float rowX) {
        if (overSelectable)
            ImGui::SameLine(rowX);
        ImGui::TextDisabled("%d", index);

        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float numberWidth = ImGui::CalcTextSize("-0.000000").x;
        const float position[3] = {ball.x, ball.y, ball.z};
        float columnX = rowX + ImGui::CalcTextSize("0").x + gap;
        for (int k = 0; k < 3; ++k) {
            char number[32];
            std::snprintf(number, sizeof(number), "%.6f", position[k]);
            ImGui::SameLine(columnX + numberWidth - ImGui::CalcTextSize(number).x);
            ImGui::TextUnformatted(number);
            columnX += numberWidth + gap;
        }
    }

    /**
     * The balls of a draft or a body: one row each with all 6 decimals.
     * Clicking a row opens its ball for typing, one field per axis; what
     * is typed is kept to 6 decimals. `owner` is the body's id (or
     * NEW_BODY). Returns true if the balls changed.
     */
    static bool editBalls(std::vector<Vec4f>& balls, int owner) {
        static int editingOwner = -1;
        static int editingBall = -1;

        bool markersChanged = false;
        int markerToDelete = -1;

        for (int j = 0; j < static_cast<int>(balls.size()); ++j) {
            ImGui::PushID(j);

            ImGui::PushFont(ViewData::getInstance().fontSmall);
            const float rowX = ImGui::GetCursorPosX();
            const bool wasOpen = editingOwner == owner && editingBall == j;
            if (ImGui::Selectable("##ball", wasOpen, ImGuiSelectableFlags_AllowItemOverlap)) {
                editingOwner = wasOpen ? -1 : owner;
                editingBall = wasOpen ? -1 : j;
            }
            ballRow(j, balls[j], true, rowX);
            ImGui::PopFont();

            const float position[3] = {balls[j].x, balls[j].y, balls[j].z};

            if (editingOwner == owner && editingBall == j) {
                ImGui::Indent();
                const char* axes[3] = {"x", "y", "z"};
                for (int k = 0; k < 3; ++k) {
                    ImGui::PushID(k);
                    float value = position[k];
                    ImGui::AlignTextToFramePadding();
                    ImGui::TextDisabled("%s", axes[k]);
                    ImGui::SameLine();
                    ImGui::SetNextItemWidth(-1);
                    if (ImGui::InputFloat("##axis", &value, 0.0f, 0.0f, "%.6f")) {
                        float rounded[3] = {balls[j].x, balls[j].y, balls[j].z};
                        rounded[k] = roundTo6Decimals(value);
                        balls[j] = Vec4f(rounded[0], rounded[1], rounded[2], 1.0f);
                        markersChanged = true;
                    }
                    ImGui::PopID();
                }

                if (ImGui::SmallButton("Remove this marker"))
                    markerToDelete = j;
                ImGui::Unindent();
            }

            ImGui::PopID();
        }

        if (markerToDelete >= 0) {
            balls.erase(balls.begin() + markerToDelete);
            editingBall = -1;
            markersChanged = true;
        }

        ImGui::Spacing();

        if (static_cast<int>(balls.size()) < BODY_MAX_BALLS && ImGui::SmallButton("+ Add Marker")) {
            balls.emplace_back(0.0f, 0.0f, 0.0f, 1.0f);
            editingOwner = owner;
            editingBall = static_cast<int>(balls.size()) - 1;
            markersChanged = true;
        }

        return markersChanged;
    }

    /**
     * Load body: the body files of the working directory. Picking one
     * reads it again and shows its balls; applying adds a body named
     * after the file, or replaces the balls of the body picked as target.
     * A file that is refused changes nothing.
     */
    static void renderLoadBody(const BodyListData& list, Channel& channel, std::map<int, Draft>& drafts) {
        static std::vector<BodyFile> files;
        static std::string listProblem;
        static int pickedFile = -1;
        static int targetBody = -1;
        static int lastShownFrame = -10;

        if (!ImGui::TreeNode("Load body"))
            return;

        const int frame = ImGui::GetFrameCount();
        const bool justOpened = frame - lastShownFrame > 1;
        lastShownFrame = frame;

        const bool refresh = ImGui::SmallButton("Refresh");
        if (justOpened || refresh) {
            const std::string picked = pickedFile >= 0 && pickedFile < static_cast<int>(files.size()) ? files[pickedFile].fileName : std::string();
            listBodyFiles(files, listProblem);

            pickedFile = -1;
            for (int i = 0; i < static_cast<int>(files.size()); ++i) {
                if (files[i].fileName == picked)
                    pickedFile = i;
            }
        }

        ImGui::SameLine();
        ImGui::TextDisabled("%d files with \"markers\"", static_cast<int>(files.size()));

        if (!listProblem.empty())
            wrappedText(listProblem, true);

        for (int i = 0; i < static_cast<int>(files.size()); ++i) {
            ImGui::PushID(i);
            const std::string label = files[i].fileName + (files[i].usable ? "" : "  (refused)");
            if (ImGui::Selectable(label.c_str(), pickedFile == i)) {
                pickedFile = i;
                files[i] = readBodyFile(files[i].path);
                if (!files[i].isBodyFile)
                    files[i].problem = "has no \"markers\" at its top level any more";
            }
            ImGui::PopID();
        }

        if (pickedFile >= 0 && pickedFile < static_cast<int>(files.size())) {
            const BodyFile& file = files[pickedFile];
            ImGui::Separator();

            if (!file.usable) {
                wrappedText(file.fileName + " " + file.problem + ". Refused: nothing changes.", true);
            } else {
                ImGui::PushFont(ViewData::getInstance().fontSmall);
                for (int j = 0; j < static_cast<int>(file.balls.size()); ++j)
                    ballRow(j, file.balls[j], false, ImGui::GetCursorPosX());
                ImGui::PopFont();

                const char* targetLabel = nullptr;
                for (int b = 0; b < list.bodyCount; ++b) {
                    if (list.bodies[b].bodyId == targetBody)
                        targetLabel = list.bodies[b].label;
                }
                if (targetLabel == nullptr)
                    targetBody = -1;

                ImGui::SetNextItemWidth(-1);
                if (ImGui::BeginCombo("##loadTarget", targetBody < 0 ? "New body" : targetLabel)) {
                    if (ImGui::Selectable("New body", targetBody < 0)) {
                        targetBody = -1;
                        targetLabel = nullptr;
                    }

                    for (int b = 0; b < list.bodyCount; ++b) {
                        ImGui::PushID(b);
                        if (ImGui::Selectable(list.bodies[b].label, targetBody == list.bodies[b].bodyId)) {
                            targetBody = list.bodies[b].bodyId;
                            targetLabel = list.bodies[b].label;
                        }
                        ImGui::PopID();
                    }
                    ImGui::EndCombo();
                }

                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("New body: Apply adds a body named after the file.\nA body: Apply replaces its balls; its name and tracking stay.");

                const bool full = targetBody < 0 && list.bodyTotal >= BODY_MAX_COUNT;
                const std::string applyLabel = targetBody < 0
                    ? "Add as new body \"" + file.bodyName + "\""
                    : "Replace the balls of \"" + std::string(targetLabel) + "\"";

                ImGui::BeginDisabled(full);
                if (ImGui::Button(applyLabel.c_str(), ImVec2(-1, 0))) {
                    if (targetBody < 0) {
                        AddBody command;
                        std::snprintf(command.name, sizeof(command.name), "%s", file.bodyName.c_str());
                        setBalls(file.balls, command.ballCount, command.balls);
                        channel.postCommand(command);
                    } else {
                        ReplaceBodyBalls command;
                        command.bodyId = targetBody;
                        setBalls(file.balls, command.ballCount, command.balls);
                        channel.postCommand(command);

                        drafts.erase(targetBody);
                    }
                }
                ImGui::EndDisabled();

                if (full)
                    wrappedText("There are " + std::to_string(BODY_MAX_COUNT) + " bodies already: remove one first.", true);
            }
        }

        ImGui::TreePop();
    }

    /**
     * Measure body: records the triangulated points for a few seconds
     * while a body lies still, then measures where its balls sit, as
     * scripts/measure_body.mts does (see StartMeasureBody in Channel.h).
     * Shows the result as the script prints it; Use as body adds it as a
     * new body, Save writes measured_body.json. All through commands: the
     * pane itself reads and writes no file here.
     */
    static void renderMeasureBody(const Snapshot& snapshot, Channel& channel) {
        static float recordSeconds = 5.f;
        static bool keepSeenMost = false;
        static int keepCount = 4;

        if (!ImGui::TreeNode("Measure body"))
            return;

        const MeasureBodyData& measure = snapshot.measureBody;

        if (measure.state == MeasureBodyState::Recording || measure.state == MeasureBodyState::Computing) {
            char progress[64];
            float done = 1.f;
            if (measure.state == MeasureBodyState::Recording) {
                std::snprintf(progress, sizeof(progress), "%.1f of %.1f s (%d ticks)", measure.recordedSeconds, measure.seconds, measure.recordedTicks);
                done = measure.seconds > 0.f ? measure.recordedSeconds / measure.seconds : 0.f;
            } else {
                std::snprintf(progress, sizeof(progress), "computing...");
            }
            ImGui::ProgressBar(done, ImVec2(-1, 0), progress);

            if (ImGui::Button("Cancel", ImVec2(-1, 0)))
                channel.postCommand(CancelMeasureBody{});
        } else {
            ImGui::SetNextItemWidth(-1);
            ImGui::SliderFloat("##recordSeconds", &recordSeconds, MEASURE_BODY_MIN_SECONDS, MEASURE_BODY_MAX_SECONDS, "record %.1f s", ImGuiSliderFlags_AlwaysClamp);

            if (ImGui::RadioButton("seen in >= 50 % of ticks", !keepSeenMost))
                keepSeenMost = false;
            if (ImGui::RadioButton("the N seen most, N:", keepSeenMost))
                keepSeenMost = true;
            ImGui::SameLine();
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputInt("##keepCount", &keepCount))
                keepCount = std::clamp(keepCount, 1, 64);

            if (ImGui::Button("Start measuring", ImVec2(-1, 0))) {
                StartMeasureBody command;
                command.seconds = recordSeconds;
                command.count = keepSeenMost ? keepCount : 0;
                channel.postCommand(command);
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Lay the body still in view first.\nThe stillest %g s of the recording are measured.", MEASURE_BODY_WINDOW_SECONDS);
        }

        if (measure.state == MeasureBodyState::Done && measure.text[0] != '\0') {
            ImGui::PushFont(ViewData::getInstance().fontSSH);
            const float lineHeight = ImGui::GetTextLineHeightWithSpacing();
            ImGui::PopFont();

            const int lineCount = static_cast<int>(std::count(measure.text, measure.text + std::strlen(measure.text), '\n'));
            const ImGuiStyle& style = ImGui::GetStyle();
            const float height = static_cast<float>(std::clamp(lineCount, 1, 16)) * lineHeight + 2.f * style.WindowPadding.y + style.ScrollbarSize;

            ImGui::BeginChild("##measureText", ImVec2(-1, height), true, ImGuiWindowFlags_HorizontalScrollbar);
            ImGui::PushFont(ViewData::getInstance().fontSSH);
            ImGui::TextUnformatted(measure.text);
            ImGui::PopFont();
            ImGui::EndChild();

            if (ImGui::SmallButton("Copy text"))
                ImGui::SetClipboardText(measure.text);

            const std::string count = measure.count > 0 ? " --count " + std::to_string(measure.count) : std::string();
            wrappedText("The same as measure_body.mts" + count + " " + MEASURED_BODY_POINTS_FILE_NAME + ", run in the working directory.", false);

            if (measure.hasBody) {
                const BodyListData& list = snapshot.bodyList;
                const bool fits = measure.sphereCount >= BODY_MIN_BALLS && measure.sphereCount <= BODY_MAX_BALLS;
                const bool full = list.bodyTotal >= BODY_MAX_COUNT;

                ImGui::BeginDisabled(!fits || full);
                if (ImGui::Button("Use as body \"measured_body\"", ImVec2(-1, 0))) {
                    AddBody command;
                    std::snprintf(command.name, sizeof(command.name), "%s", "measured_body");
                    command.ballCount = measure.ballCount;
                    for (int i = 0; i < measure.ballCount; ++i)
                        command.balls[i] = measure.balls[i];
                    channel.postCommand(command);
                }
                ImGui::EndDisabled();

                if (!fits)
                    wrappedText(std::to_string(measure.sphereCount) + " spheres kept, but a body has " + std::to_string(BODY_MIN_BALLS) + " to " + std::to_string(BODY_MAX_BALLS) + ": measure again keeping the N seen most.", true);
                else if (full)
                    wrappedText("There are " + std::to_string(BODY_MAX_COUNT) + " bodies already: remove one first.", true);

                if (ImGui::Button("Save measured_body.json", ImVec2(-1, 0))) {
                    SaveMeasuredBody command;
                    command.measurement = measure.measurement;
                    channel.postCommand(command);
                }
            }
        }

        if (measure.status[0] != '\0')
            wrappedText(measure.status, measure.statusIsProblem);

        ImGui::TreePop();
    }

    /**
     * The traffic light of the pivot calibration: three lamps, the one of
     * `light` lit (none while collecting).
     */
    static void drawPivotLight(PivotLight light) {
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const float lineHeight = ImGui::GetTextLineHeight();
        const float radius = 0.4f * lineHeight;
        const float step = 2.f * radius + 3.f;
        const ImVec2 corner = ImGui::GetCursorScreenPos();

        const PivotLight lamps[3] = {PivotLight::Red, PivotLight::Yellow, PivotLight::Green};
        const ImU32 lit[3] = {IM_COL32(235, 70, 55, 255), IM_COL32(240, 200, 50, 255), IM_COL32(70, 210, 90, 255)};
        const ImU32 dark[3] = {IM_COL32(80, 45, 42, 255), IM_COL32(80, 72, 42, 255), IM_COL32(42, 76, 48, 255)};
        for (int i = 0; i < 3; ++i) {
            const ImVec2 middle(corner.x + radius + static_cast<float>(i) * step, corner.y + 0.5f * lineHeight);
            draw->AddCircleFilled(middle, radius, light == lamps[i] ? lit[i] : dark[i]);
        }
        ImGui::Dummy(ImVec2(3.f * step, lineHeight));
    }

    /**
     * The coverage ring of the pivot calibration, seen from above the
     * handle looking down at the tip: one segment per sector, filled from
     * the inside by its largest lean. The outer edge stands for twice
     * PIVOT_GREEN_LEAN_DEGREES, so the circle in the middle of the ring
     * marks green. The sector's name stands outside; hovering lists the
     * leans.
     */
    static void drawPivotRing(const PivotCalibrationData& pivot) {
        ImDrawList* draw = ImGui::GetWindowDrawList();
        ImFont* font = ViewData::getInstance().fontSmall;
        const float fontSize = font->FontSize;

        const float inner = 10.f;
        const float outer = 44.f;
        const float labelGap = 4.f;
        const float width = ImGui::GetContentRegionAvail().x;
        const float height = 2.f * (outer + labelGap + fontSize) + 2.f;
        const ImVec2 corner = ImGui::GetCursorScreenPos();
        const ImVec2 centre(corner.x + 0.5f * width, corner.y + 0.5f * height);

        const float sectorWidth = 2.f * IM_PI / static_cast<float>(PIVOT_SECTOR_COUNT);
        const float gap = 0.05f;
        const float fullLean = static_cast<float>(2. * PIVOT_GREEN_LEAN_DEGREES);
        const ImU32 green = IM_COL32(70, 210, 90, 255);
        const ImU32 orange = IM_COL32(255, 150, 60, 255);
        const ImU32 yellow = IM_COL32(240, 200, 50, 255);

        for (int k = 0; k < PIVOT_SECTOR_COUNT; ++k) {
            const float middle = -static_cast<float>(k) * sectorWidth;
            const float from = middle - 0.5f * sectorWidth + gap;
            const float to = middle + 0.5f * sectorWidth - gap;

            draw->PathArcTo(centre, 0.5f * (inner + outer), from, to, 12);
            draw->PathStroke(IM_COL32(70, 70, 70, 255), 0, outer - inner);

            if (!pivot.coverageSet)
                continue;

            const float lean = pivot.sectorLean[k];
            const bool weakest = k == pivot.weakestSector;
            const float reach = inner + (outer - inner) * std::clamp(lean / fullLean, 0.f, 1.f);
            if (reach > inner + 0.5f) {
                draw->PathArcTo(centre, 0.5f * (inner + reach), from, to, 12);
                draw->PathStroke(lean >= PIVOT_GREEN_LEAN_DEGREES ? green : (weakest ? orange : yellow), 0, reach - inner);
            }

            const char* name = pivot.sectorName[k];
            const ImVec2 size = font->CalcTextSizeA(fontSize, FLT_MAX, 0.f, name);
            const float c = std::cos(middle);
            const float s = std::sin(middle);
            const float distance = outer + labelGap + 0.5f * (std::abs(c) * size.x + std::abs(s) * size.y);
            const ImVec2 at(centre.x + c * distance - 0.5f * size.x, centre.y + s * distance - 0.5f * size.y);
            draw->AddText(font, fontSize, at, weakest ? orange : IM_COL32(200, 200, 200, 255), name);
        }

        draw->AddCircle(centre, 0.5f * (inner + outer), IM_COL32(220, 220, 220, 150), 64, 1.f);

        ImGui::Dummy(ImVec2(width, height));
        if (pivot.coverageSet && ImGui::IsItemHovered()) {
            std::string text = "Largest lean from the average direction:";
            for (int k = 0; k < PIVOT_SECTOR_COUNT; ++k) {
                char line[64];
                std::snprintf(line, sizeof(line), "\n  %-9s %5.1f deg", pivot.sectorName[k], double(pivot.sectorLean[k]));
                text += line;
            }
            text += "\nSeen from above the handle, looking down at the tip; the names are\nthe world axes. The circle marks the green lean, the outer edge twice that.";
            ImGui::SetTooltip("%s", text.c_str());
        }
    }

    /**
     * The live part of a pivot calibration: the light and what it means,
     * the hint, the coverage ring and the numbers.
     */
    static void renderPivotRun(const PivotCalibrationData& pivot) {
        drawPivotLight(pivot.light);
        ImGui::SameLine();
        switch (pivot.light) {
            case PivotLight::Red:
                ImGui::TextColored(ImVec4(1.f, 0.45f, 0.35f, 1.f), "careful: the confidence is low");
                break;
            case PivotLight::Yellow:
                ImGui::TextColored(ImVec4(1.f, 0.85f, 0.3f, 1.f), "not yet: the confidence is medium");
                break;
            case PivotLight::Green:
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.4f, 1.f), "good: the confidence is high");
                break;
            case PivotLight::None:
                ImGui::TextDisabled("collecting");
                break;
        }

        if (pivot.state == PivotCalibrationState::Stopped)
            ImGui::TextDisabled("Stopped: Apply uses the poses stored so far.");
        else if (!pivot.bodyFound)
            wrappedText(std::string("\"") + pivot.bodyLabel + "\" is not found now: is it tracked and in view?", true);

        ImGui::TextWrapped("%s", pivot.hint);

        drawPivotRing(pivot);

        ImGui::Text("%d poses in %.1f s, %d different", pivot.storedPoses, double(pivot.storedSeconds), pivot.distinctPoses);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Found poses stored for Apply. Different (N_eff): poses whose rotation\ndiffers by at least %g deg from the last one counted; only they make\nthe uncertainty shrink. %d poses are in the live sums.", PIVOT_DISTINCT_DEGREES, pivot.sumPoses);
        if (pivot.slipCount > 0)
            ImGui::TextColored(problemColour(), "%d slips, left out of the live numbers", pivot.slipCount);

        if (!pivot.live) {
            ImGui::TextDisabled("collecting: %d of %d different poses", pivot.distinctPoses, PIVOT_MIN_DISTINCT_POSES);
        } else if (!pivot.determined) {
            wrappedText("Tip undetermined: the handle only turned about one axis.", true);
        } else {
            ImGui::Text("Pivot RMS %.3f mm", double(pivot.pivotRms) * 1000.);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("How far the poses put the tip from the common pivot point\n(root mean square).");
            ImGui::Text("95 %% radius %.3f mm, green at %.2f", double(pivot.tipRadius95) * 1000., PIVOT_GREEN_RADIUS * 1000.);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("With 95 %% probability the tip lies within this distance of its\nestimate, as far as the noise and the slipping of the poses go.\nErrors of the camera calibration are not in it, so the true error\ncan be larger: this is a lower bound.");
        }
    }

    /**
     * Pivot calibration: finds the tip of a tool while someone swivels its
     * handle with the tip in a dimple, as scripts/pivot_calibrate.mts does
     * afterwards (see StartPivot in Channel.h), and shows live how far the
     * result can be trusted. Apply writes tool_tip.json and gives the body
     * its balls relative to the tip. All through commands: the pane itself
     * reads and writes no file here.
     */
    static void renderPivot(const Snapshot& snapshot, Channel& channel, std::map<int, Draft>& drafts) {
        static int pickedBody = -1;

        if (!ImGui::TreeNode("Pivot calibration"))
            return;

        const PivotCalibrationData& pivot = snapshot.pivot;
        const BodyListData& list = snapshot.bodyList;
        const bool recording = pivot.state == PivotCalibrationState::Recording;
        const bool hasRun = pivot.state != PivotCalibrationState::Idle;

        if (recording) {
            ImGui::Text("Pivoting \"%s\"", pivot.bodyLabel);
        } else {
            const char* pickedLabel = nullptr;
            for (int b = 0; b < list.bodyCount; ++b) {
                if (list.bodies[b].bodyId == pickedBody)
                    pickedLabel = list.bodies[b].label;
            }
            if (pickedLabel == nullptr) {
                pickedBody = list.bodyCount > 0 ? list.bodies[0].bodyId : -1;
                pickedLabel = list.bodyCount > 0 ? list.bodies[0].label : "no body";
            }

            ImGui::SetNextItemWidth(-1);
            if (ImGui::BeginCombo("##pivotBody", pickedLabel)) {
                for (int b = 0; b < list.bodyCount; ++b) {
                    ImGui::PushID(b);
                    if (ImGui::Selectable(list.bodies[b].label, pickedBody == list.bodies[b].bodyId))
                        pickedBody = list.bodies[b].bodyId;
                    ImGui::PopID();
                }
                ImGui::EndCombo();
            }
        }

        const float buttonWidth = hasRun ? (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f : -1.f;
        if (recording) {
            if (ImGui::Button("Stop", ImVec2(buttonWidth, 0)))
                channel.postCommand(StopPivot{});
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Stops storing poses; the ones stored so far stay for Apply.");
        } else {
            ImGui::BeginDisabled(pickedBody < 0);
            if (ImGui::Button(hasRun ? "Start again" : "Start pivoting", ImVec2(buttonWidth, 0))) {
                StartPivot command;
                command.bodyId = pickedBody;
                channel.postCommand(command);
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("Put the tool's tip into a dimple first. Then swivel and tilt the\nhandle around it, 15 to 25 deg in every direction, holding the tip\ndown gently.");
        }

        if (hasRun) {
            ImGui::SameLine();
            const bool enough = pivot.storedPoses >= PIVOT_FINAL_MIN_POSES;
            const bool canApply = enough && pivot.live && pivot.determined;
            ImGui::BeginDisabled(!canApply);
            if (ImGui::Button("Apply", ImVec2(buttonWidth, 0))) {
                channel.postCommand(ApplyPivot{});

                drafts.erase(pivot.bodyId);
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
                if (canApply)
                    ImGui::SetTooltip("The final solve of pivot_calibrate.mts on the stored poses: writes\n%s and gives \"%s\" its balls relative to the tip,\nso the host tracks the tip. To undo, load the body's file again\nwith Load body.", TOOL_TIP_FILE_NAME, pivot.bodyLabel);
                else if (!enough)
                    ImGui::SetTooltip("The final solve needs at least %d found poses.", PIVOT_FINAL_MIN_POSES);
                else
                    ImGui::SetTooltip("Not before the live numbers show: the poses do not give the tip yet.");
            }

            renderPivotRun(pivot);
        }

        if (pivot.result[0] != '\0') {
            ImGui::PushFont(ViewData::getInstance().fontSSH);
            const float lineHeight = ImGui::GetTextLineHeightWithSpacing();
            ImGui::PopFont();

            const int lineCount = static_cast<int>(std::count(pivot.result, pivot.result + std::strlen(pivot.result), '\n'));
            const ImGuiStyle& style = ImGui::GetStyle();
            const float height = static_cast<float>(std::clamp(lineCount, 1, 16)) * lineHeight + 2.f * style.WindowPadding.y + style.ScrollbarSize;

            ImGui::BeginChild("##pivotResult", ImVec2(-1, height), true, ImGuiWindowFlags_HorizontalScrollbar);
            ImGui::PushFont(ViewData::getInstance().fontSSH);
            ImGui::TextUnformatted(pivot.result);
            ImGui::PopFont();
            ImGui::EndChild();

            if (ImGui::SmallButton("Copy text"))
                ImGui::SetClipboardText(pivot.result);
        }

        if (pivot.status[0] != '\0')
            wrappedText(pivot.status, pivot.statusIsProblem);

        ImGui::TreePop();
    }

    static void render(const Snapshot& snapshot, Channel& channel) {
        static int editingBody = -1;
        static bool focusNameInput = false;
        static char nameBuffer[256] = {};
        static std::map<int, Draft> drafts;
        static char newBodyName[BODY_NAME_SIZE] = {};

        if (!ImGui::CollapsingHeader("Rigid Bodies", ImGuiTreeNodeFlags_DefaultOpen)) return;

        const BodyListData& list = snapshot.bodyList;

        for (auto draft = drafts.begin(); draft != drafts.end();) {
            bool bodyExists = draft->first == NEW_BODY;
            for (int i = 0; i < list.bodyCount && !bodyExists; ++i)
                bodyExists = list.bodies[i].bodyId == draft->first;

            const bool taken = draft->second.sentAs > 0 && snapshot.appliedCommandCount >= draft->second.sentAs;
            draft = taken || !bodyExists ? drafts.erase(draft) : std::next(draft);
        }

        if (list.status[0] != '\0')
            wrappedText(list.status, list.statusIsProblem);

        if (ImGui::Button("+ Add Rigid Body", ImVec2(-1, 0))) {
            if (drafts.count(NEW_BODY) == 0) {
                drafts[NEW_BODY].balls.assign(BODY_MIN_BALLS, Vec4f(0.0f, 0.0f, 0.0f, 1.0f));
                std::snprintf(newBodyName, sizeof(newBodyName), "RigidBody %d", list.bodyTotal + 1);
            }
        }

        ImGui::Spacing();

        auto newBody = drafts.find(NEW_BODY);
        if (newBody != drafts.end()) {
            ImGui::PushID("newBody");
            Draft& draft = newBody->second;

            ImGui::SetNextItemWidth(-1);
            ImGui::InputText("##newName", newBodyName, sizeof(newBodyName));

            ImGui::Indent();
            if (draft.sentAs > 0) {
                ImGui::TextDisabled("Adding...");
            } else {
                editBalls(draft.balls, NEW_BODY);

                const int count = static_cast<int>(draft.balls.size());
                const bool valid = count >= BODY_MIN_BALLS && count <= BODY_MAX_BALLS && newBodyName[0] != '\0' && list.bodyTotal < BODY_MAX_COUNT;

                ImGui::BeginDisabled(!valid);
                if (ImGui::SmallButton("Add")) {
                    AddBody command;
                    std::snprintf(command.name, sizeof(command.name), "%s", cutBodyName(newBodyName).c_str());
                    setBalls(draft.balls, command.ballCount, command.balls);
                    draft.sentAs = channel.postCommand(command);
                }
                ImGui::EndDisabled();

                ImGui::SameLine();
                const bool cancel = ImGui::SmallButton("Cancel");

                if (!valid) {
                    ImGui::SameLine();
                    ImGui::TextDisabled("%s", list.bodyTotal >= BODY_MAX_COUNT ? "16 bodies already" : "a name and 3 to 8 markers");
                }

                if (cancel)
                    drafts.erase(newBody);
            }
            ImGui::Unindent();

            ImGui::Separator();
            ImGui::PopID();
        }

        int bodyToDelete = -1;

        for (int i = 0; i < list.bodyCount; ++i) {
            const SnapshotBodyDefinition& body = list.bodies[i];
            ImGui::PushID(body.bodyId);

            float frameHeight = ImGui::GetFrameHeight();
            float deleteWidth = frameHeight;
            float spacing = ImGui::GetStyle().ItemSpacing.x;

            // Tracking
            bool tracked = body.isTracked;
            if (ImGui::Checkbox("##tracked", &tracked)) {
                SetBodyTracked command;
                command.bodyId = body.bodyId;
                command.tracked = tracked;
                channel.postCommand(command);
            }
            ImGui::SameLine();

            // Header area
            float headerStartX = ImGui::GetCursorPosX();
            float availableWidth = ImGui::GetContentRegionAvail().x;
            float deleteX = headerStartX + availableWidth - deleteWidth;

            bool open = false;

            if (editingBody == body.bodyId) {
                ImGui::SetNextItemOpen(true, ImGuiCond_Always);
                open = ImGui::TreeNodeEx("##body");

                ImGui::SameLine();
                float inputWidth = std::max(1.0f, deleteX - ImGui::GetCursorPosX() - spacing);
                ImGui::SetNextItemWidth(inputWidth);

                if (focusNameInput) {
                    ImGui::SetKeyboardFocusHere();
                    focusNameInput = false;
                }

                bool confirmed = ImGui::InputText("##name", nameBuffer, sizeof(nameBuffer), ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll);

                if (confirmed) {
                    if (std::strlen(nameBuffer) > 0) {
                        RenameBody command;
                        command.bodyId = body.bodyId;
                        std::snprintf(command.name, sizeof(command.name), "%s", cutBodyName(nameBuffer).c_str());
                        channel.postCommand(command);
                    }
                    editingBody = -1;
                } else if (ImGui::IsItemActive() && ImGui::IsKeyPressed(ImGuiKey_Escape)) {
                    editingBody = -1;
                }

            } else {
                open = ImGui::TreeNodeEx("##body", ImGuiTreeNodeFlags_DefaultOpen, "%s", body.label);

                if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                    editingBody = body.bodyId;
                    focusNameInput = true;
                    std::snprintf(nameBuffer, sizeof(nameBuffer), "%s", body.label);
                }
            }

            // Delete button
            ImGui::SameLine();
            ImGui::SetCursorPosX(deleteX);

            if (ImGui::Button("X", ImVec2(deleteWidth, frameHeight)))
                bodyToDelete = body.bodyId;

            if (open) {
                ImGui::Indent();

                ImGui::TextDisabled("%d Markers", body.ballTotal);

                // added colors for significance around < 0.5 mm :)
                if (body.groundTruthTipErrorP99 >= 0.f) {
                    const ImVec4 colour = body.groundTruthTipErrorP99 <= 0.5f ? ImVec4(0.4f, 0.9f, 0.4f, 1.f) : ImVec4(1.f, 0.6f, 0.3f, 1.f);
                    if (body.groundTruthTipError >= 0.f)
                        ImGui::TextColored(colour, "Tip error %.2f mm, P99 %.2f mm (10 s)", body.groundTruthTipError, body.groundTruthTipErrorP99);
                    else
                        ImGui::TextColored(colour, "Tip error: lost, P99 %.2f mm (10 s)", body.groundTruthTipErrorP99);
                }
                ImGui::Spacing();

                if (body.ballTotal > body.ballCount) {
                    wrappedText("Only the first " + std::to_string(body.ballCount) + " markers are shown; a body with more cannot be edited here.", false);
                    ImGui::PushFont(ViewData::getInstance().fontSmall);
                    for (int j = 0; j < body.ballCount; ++j)
                        ballRow(j, Vec4f(body.balls[j].x, body.balls[j].y, body.balls[j].z, 1.0f), false, ImGui::GetCursorPosX());
                    ImGui::PopFont();
                } else {
                    auto draft = drafts.find(body.bodyId);
                    std::vector<Vec4f> balls;
                    if (draft != drafts.end()) {
                        balls = draft->second.balls;
                    } else {
                        for (int j = 0; j < body.ballCount; ++j)
                            balls.emplace_back(body.balls[j].x, body.balls[j].y, body.balls[j].z, 1.0f);
                    }

                    if (editBalls(balls, body.bodyId)) {
                        Draft& edited = drafts[body.bodyId];
                        edited.balls = balls;
                        edited.sentAs = 0;
                        draft = drafts.find(body.bodyId);
                    }

                    if (draft != drafts.end()) {
                        if (draft->second.sentAs > 0) {
                            ImGui::TextDisabled("Applying...");
                        } else {
                            const int count = static_cast<int>(draft->second.balls.size());
                            const bool valid = count >= BODY_MIN_BALLS && count <= BODY_MAX_BALLS;

                            ImGui::BeginDisabled(!valid);
                            if (ImGui::SmallButton("Apply")) {
                                ReplaceBodyBalls command;
                                command.bodyId = body.bodyId;
                                setBalls(draft->second.balls, command.ballCount, command.balls);
                                draft->second.sentAs = channel.postCommand(command);
                            }
                            ImGui::EndDisabled();

                            ImGui::SameLine();
                            const bool revert = ImGui::SmallButton("Revert");

                            ImGui::SameLine();
                            ImGui::TextDisabled("%s", valid ? "not applied yet" : "a body has 3 to 8 markers");

                            if (revert)
                                drafts.erase(draft);
                        }
                    }
                }

                ImGui::Unindent();
                ImGui::TreePop();
            }

            ImGui::Separator();
            ImGui::PopID();
        }

        if (list.bodyTotal > list.bodyCount)
            ImGui::TextDisabled("%d more bodies are not shown.", list.bodyTotal - list.bodyCount);

        if (bodyToDelete >= 0) {
            RemoveBody command;
            command.bodyId = bodyToDelete;
            channel.postCommand(command);

            if (editingBody == bodyToDelete) {
                editingBody = -1;
                focusNameInput = false;
            }
            drafts.erase(bodyToDelete);
        }

        ImGui::Spacing();
        renderLoadBody(list, channel, drafts);

        ImGui::Spacing();
        renderMeasureBody(snapshot, channel);

        ImGui::Spacing();
        renderPivot(snapshot, channel, drafts);

        // ---------------------------------------------------------
        // Rigid Body Redefinition
        // ---------------------------------------------------------

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();

        ImGui::TextUnformatted("Rigid Body Redefinition");

        // Update selected index after potential deletion.
        const int selectedBody = list.redefineBodyId;
        const char* selectedLabel = "None";

        for (int i = 0; i < list.bodyCount; ++i) {
            if (list.bodies[i].bodyId == selectedBody) {
                selectedLabel = list.bodies[i].label;
                break;
            }
        }

        ImGui::SetNextItemWidth(-1);

        if (ImGui::BeginCombo("##redefineRigidBody", selectedLabel)) {
            if (ImGui::Selectable("None", selectedBody == -1))
                postRedefine(channel, -1, list.redefineMode);

            for (int i = 0; i < list.bodyCount; ++i) {
                ImGui::PushID(i);

                bool selected = selectedBody == list.bodies[i].bodyId;

                if (ImGui::Selectable(list.bodies[i].label, selected))
                    postRedefine(channel, list.bodies[i].bodyId, list.redefineMode);

                if (selected)
                    ImGui::SetItemDefaultFocus();

                ImGui::PopID();
            }

            ImGui::EndCombo();
        }

        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Select the rigid body to redefine.\nWhat the run changed is saved to bodies.json when it ends:\nat None, at another body, or when this body is replaced or removed.");

        // Definition mode
        ImGui::SetNextItemWidth(-1);

        const char* modeNames[] = {
            "Tool Tip Origin",
            "Centroid + PCA"
        };

        int mode = static_cast<int>(list.redefineMode);

        if (ImGui::Combo("##redefineMode", &mode, modeNames, IM_ARRAYSIZE(modeNames)))
            postRedefine(channel, selectedBody, static_cast<RigidBodyDefinitionMode>(mode));

        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Tool Tip Origin: Estimate rotation pivot, align closest marker with Y.\n"
                "Centroid + PCA: Use marker centroid and principal component axes."
                );
    }

    static void postRedefine(Channel& channel, int bodyId, RigidBodyDefinitionMode mode) {
        RedefineBody command;
        command.bodyId = bodyId;
        command.mode = mode;
        channel.postCommand(command);
    }
};
