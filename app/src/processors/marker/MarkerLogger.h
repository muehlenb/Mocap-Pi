#pragma once

#include <cstdio>
#include <fstream>

#include "src/processors/Processor.h"

/**
 * Writes the triangulated (unlabelled) 3D markers of every tick to
 * cam_markers.csv in the working directory, one row per tick:
 * Time, Count, then x, y and z of each marker in metres with 7 decimals
 **/
class MarkerLogger final : public Processor {
public:
    MarkerLogger(DataModel& model)
        : Processor(model) {}

    bool enabled = true;

    static constexpr const char* FILE_NAME = "cam_markers.csv";
    static constexpr const char* FILE_HEADER = "Time,Count,x y z per marker (m)\n";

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
        if(!enabled)
            return;

        if(!file.is_open() && openAtFirstRow){
            file.open(FILE_NAME);
            file << FILE_HEADER;
        }

        char value[64];
        std::snprintf(value, sizeof(value), "%.6f,%zu", tick.timestamp, tick.markers.size());
        file << value;
        for(const RawMarker& marker : tick.markers){
            std::snprintf(value, sizeof(value), ",%.7f,%.7f,%.7f", marker.position.x, marker.position.y, marker.position.z);
            file << value;
        }
        file << "\n";
    }

private:
    std::ofstream file;

    /**
     * Does process() open the file at its first row (the first recording
     * of a run)? openFile() turns this off.
     */
    bool openAtFirstRow = true;
};
