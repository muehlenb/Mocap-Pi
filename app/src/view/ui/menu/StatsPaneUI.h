#pragma once

#include <cstdarg>
#include <cstdio>

#include <imgui_internal.h>
#include <imgui.h>

#include "src/model/Channel.h"

/**
 * The Stats pane: numbers next to the 3D view on how well the tracking
 * works, in two columns: the last 2 s and since Reset. Each row's
 * tooltip says what it counts; StatsData in Channel.h says how.
 *
 * The pane only reads the snapshot. Its Reset button posts ResetStats,
 * which the processing thread applies at the start of its next tick.
 *
 * A cell without data says why instead of showing 0:
 * - "no body": no body with tracking on (Dropouts: no body found)
 * - "lost": the body of the tip was found in none of the ticks
 * - "moving": the body was found, but the mean of its tip was moving
 * - "too few": no jitter counted yet: the body was found too rarely,
 *   or it has been still for less than 1 s (as right after Reset)
 * - "no truth": no ground truth (only synthetic data has it), or none
 *   that the GroundTruthEvaluator could compare with this body
 */
struct StatsPaneUI {

    /**
     * Draws the pane from `latest`, the newest snapshot, also while Hold
     * view is on: the statistics are live. Reset posts ResetStats on
     * `channel`.
     */
    static void render(const Snapshot& latest, Channel& channel) {
        const StatsData& stats = latest.stats;

        ImGui::PushID("StatsPane");

        if (ImGui::Button("Reset", ImVec2(ImGui::GetContentRegionAvail().x, 24)))
            channel.postCommand(ResetStats{});
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Both columns start over (the ping counter too)");

        if (latest.tickNumber == 0) {
            ImGui::TextDisabled("No tick yet");
        } else {
            renderTipNow(stats);
            renderTable(stats);
            ImGui::TextDisabled("Distances in mm; hover a row for more");
            ImGui::TextDisabled("Stats: %.3f ms per tick", stats.collectDurationMs);
        }

        ImGui::PopID();
    }

private:
    /**
     * The body whose tip the tip rows follow, and what its tip does in
     * the newest tick.
     */
    static void renderTipNow(const StatsData& stats) {
        if (stats.tipBody < 0) {
            ImGui::Text("Tip: no body with tracking on");
            return;
        }

        if (stats.tipBodyLabel[0] != '\0')
            ImGui::Text("Tip of %s", stats.tipBodyLabel);
        else
            ImGui::Text("Tip of body %d", stats.tipBody + 1);

        switch (stats.tipNow) {
        case StatsTipState::Still:
            ImGui::TextDisabled("Now: still, jitter %.3f mm", stats.jitterNow * 1000.f);
            break;
        case StatsTipState::Moving:
            ImGui::TextDisabled("Now: moving");
            break;
        case StatsTipState::TooFew:
            ImGui::TextDisabled("Now: too few ticks for jitter");
            break;
        case StatsTipState::Lost:
            ImGui::TextDisabled("Now: lost");
            break;
        case StatsTipState::NoBody:
            break;
        }
    }

    /**
     * The table: a label column, then the last 2 s and since Reset.
     */
    static void renderTable(const StatsData& stats) {
        if (!ImGui::BeginTable("StatsTable", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
            return;

        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch, 1.6f);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch, 1.f);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch, 1.f);

        char windowSeconds[16];
        std::snprintf(windowSeconds, sizeof(windowSeconds), "%g s", STATS_WINDOW_SECONDS);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(1);
        rightAligned("Last");
        rightAligned(windowSeconds);
        ImGui::TableSetColumnIndex(2);
        rightAligned("Since");
        rightAligned("Reset");

        char percentileNote[256];
        std::snprintf(percentileNote, sizeof(percentileNote),
            "Over the last %g s it is exact. Since Reset it comes from a histogram in steps of %g mm, "
            "so it can be up to one step too high; \"> %g\" means beyond the histogram's range.",
            STATS_WINDOW_SECONDS, STATS_HISTOGRAM_RANGE * 1000. / STATS_HISTOGRAM_BINS, STATS_HISTOGRAM_RANGE * 1000.);

        char label[32];

        rowLabel("Time (s)",
            "Time from the first to the last tick of the column (%llu and %llu ticks). "
            "The last %g s are a ring of %d ticks, so above %g ticks per second they cover less time.",
            static_cast<unsigned long long>(stats.window.ticks),
            static_cast<unsigned long long>(stats.sinceReset.ticks),
            STATS_WINDOW_SECONDS, STATS_RING_LENGTH, STATS_RING_LENGTH / STATS_WINDOW_SECONDS);
        cells(stats, [](const StatsColumn& column) {
            numberCell("%.1f", column.seconds);
        });

        rowLabel("Ghost cand.",
            "Ghost candidates per tick: points that no found body used. Such a point may be a ghost, "
            "where the rays of two different balls cross by chance.");
        cells(stats, [](const StatsColumn& column) {
            numberCell("%.2f", column.ghostCandidatesPerTick);
        });

        rowLabel("Dropouts",
            "Balls of a found body that got no point in the tick, as a share of all balls of the found bodies.");
        cells(stats, [](const StatsColumn& column) {
            if (column.foundBodyBalls == 0)
                gapCell("no body");
            else
                numberCell("%.1f %%", 100. * column.dropoutShare);
        });

        rowLabel("Tip found",
            "Share of the ticks in which the body of the tip was found.");
        cells(stats, [](const StatsColumn& column) {
            if (column.tipBodyTicks == 0)
                gapCell("no body");
            else
                numberCell("%.1f %%", 100. * column.tipFoundShare);
        });

        rowLabel("Jitter",
            "How much the tip shakes: its RMS distance (root mean square) from its own mean over the last %g s. "
            "A tick counts only while that mean moves less than %g mm per second, and only %g s later, if the "
            "tip has not started to move meanwhile. A column combines its ticks as an RMS again.",
            STATS_JITTER_SECONDS, STATS_STILL_SPEED * 1000., STATS_JITTER_SECONDS);
        cells(stats, [](const StatsColumn& column) {
            if (const char* reason = jitterGap(column))
                gapCell(reason);
            else
                millimetreCell(column.jitter.rms);
        });

        std::snprintf(label, sizeof(label), "Jitter P%d", STATS_PERCENTILE);
        rowLabel(label, "The jitter that %d %% of the counted ticks do not exceed. %s",
            STATS_PERCENTILE, percentileNote);
        cells(stats, [](const StatsColumn& column) {
            if (const char* reason = jitterGap(column))
                gapCell(reason);
            else
                percentileCell(column.jitter);
        });

        rowLabel("True ghosts",
            "With ground truth: points farther than %g mm from every true ball, per tick.",
            STATS_TRUTH_DISTANCE * 1000.);
        cells(stats, [](const StatsColumn& column) {
            if (column.truthTicks == 0)
                gapCell("no truth");
            else
                numberCell("%.2f", column.trueGhostsPerTick);
        });

        rowLabel("True misses",
            "With ground truth: true balls with no point within %g mm, per tick.",
            STATS_TRUTH_DISTANCE * 1000.);
        cells(stats, [](const StatsColumn& column) {
            if (column.truthTicks == 0)
                gapCell("no truth");
            else
                numberCell("%.2f", column.trueMissesPerTick);
        });

        rowLabel("Tip error",
            "With ground truth: the distance of the tip from its true position, as the GroundTruthEvaluator "
            "computes it; the mean.");
        cells(stats, [](const StatsColumn& column) {
            if (const char* reason = tipErrorGap(column))
                gapCell(reason);
            else
                millimetreCell(column.tipError.mean);
        });

        std::snprintf(label, sizeof(label), "Error P%d", STATS_PERCENTILE);
        rowLabel(label, "The tip error that %d %% of the ticks do not exceed. %s",
            STATS_PERCENTILE, percentileNote);
        cells(stats, [](const StatsColumn& column) {
            if (const char* reason = tipErrorGap(column))
                gapCell(reason);
            else
                percentileCell(column.tipError);
        });

        rowLabel("Error max", "The largest tip error.");
        cells(stats, [](const StatsColumn& column) {
            if (const char* reason = tipErrorGap(column))
                gapCell(reason);
            else
                millimetreCell(column.tipError.max);
        });

        ImGui::EndTable();
    }

    /**
     * Starts a row with its label. Hovering the label shows `tooltip`, a
     * printf format for the values that follow it.
     */
    IM_FMTARGS(2) static void rowLabel(const char* label, const char* tooltip, ...) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(label);
        if (!ImGui::IsItemHovered())
            return;

        va_list args;
        va_start(args, tooltip);
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 22.f);
        ImGui::TextV(tooltip, args);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
        va_end(args);
    }

    /**
     * Calls `cell` for the last 2 s, then for since Reset, each in its
     * column of the current row.
     */
    template <typename Cell>
    static void cells(const StatsData& stats, Cell cell) {
        ImGui::TableSetColumnIndex(1);
        cell(stats.window);
        ImGui::TableSetColumnIndex(2);
        cell(stats.sinceReset);
    }

    /**
     * Why a jitter cell has no value, or nullptr if it has one.
     */
    static const char* jitterGap(const StatsColumn& column) {
        if (column.tipBodyTicks == 0)
            return "no body";
        if (column.jitter.count > 0)
            return nullptr;
        if (column.tipFoundTicks == 0)
            return "lost";
        if (column.tipMovingTicks > 0)
            return "moving";
        return "too few";
    }

    /**
     * Why a tip error cell has no value, or nullptr if it has one. If the
     * body was found but no tick has a tip error, the ground truth did
     * not fit it (the GroundTruthEvaluator needs as many true balls as
     * the body has).
     */
    static const char* tipErrorGap(const StatsColumn& column) {
        if (column.tipBodyTicks == 0)
            return "no body";
        if (column.tipError.count > 0)
            return nullptr;
        if (column.truthTicks == 0)
            return "no truth";
        if (column.tipFoundTicks == 0)
            return "lost";
        return "no truth";
    }

    /**
     * A number in the current cell, in a printf format.
     */
    IM_FMTARGS(1) static void numberCell(const char* format, ...) {
        char text[32];
        va_list args;
        va_start(args, format);
        std::vsnprintf(text, sizeof(text), format, args);
        va_end(args);
        rightAligned(text);
    }

    /**
     * A length in metres, shown in mm.
     */
    static void millimetreCell(float metres) {
        numberCell("%.3f", metres * 1000.f);
    }

    /**
     * The percentile of a summary in mm, or "> 5" beyond the histogram.
     */
    static void percentileCell(const StatsSummary& summary) {
        if (summary.percentileAboveRange)
            numberCell("> %g", STATS_HISTOGRAM_RANGE * 1000.);
        else
            millimetreCell(summary.percentile);
    }

    /**
     * In place of a number: why there is none, greyed out.
     */
    static void gapCell(const char* reason) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        rightAligned(reason);
        ImGui::PopStyleColor();
    }

    /**
     * Text flush right in the current cell, so that the digits line up.
     */
    static void rightAligned(const char* text) {
        const float width = ImGui::CalcTextSize(text).x;
        const float room = ImGui::GetContentRegionAvail().x;
        if (width < room)
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + room - width);
        ImGui::TextUnformatted(text);
    }
};
