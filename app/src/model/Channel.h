#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <variant>
#include <vector>

/**
 * The channel between the UI thread and the processing thread. It is
 * the only place where these two threads exchange data:
 *
 * - Commands go from the UI to processing. The UI posts them at any
 *   time; the processing thread takes all of them at the start of its
 *   next tick and applies them in the order they were posted.
 * - A snapshot goes from processing to the UI. At the end of every
 *   tick the processing thread publishes a struct of plain values; the
 *   UI takes the latest one once per frame and only reads it.
 *
 * To add a command: add a struct below, add it to Command and add a
 * ProcessorCollection::applyCommand for it. To add a value for the UI:
 * add a field to Snapshot and fill it in
 * ProcessorCollection::publishSnapshot.
 */

/**
 * Command: counts up the ping counter in the snapshot (to check that
 * commands arrive).
 */
struct Ping {};

/**
 * Command: resets the counters in the snapshot that add up over the
 * run (for now only the ping counter). The tick number keeps counting,
 * so every tick keeps its own number.
 */
struct ResetStats {};

/**
 * Every change the UI can make to the processing state. A command is
 * one of these small structs of plain values (never a lambda), so this
 * is the complete list. ProcessorCollection::applyCommands dispatches
 * with std::visit, so a command without a matching applyCommand does
 * not compile.
 */
using Command = std::variant<Ping, ResetStats>;

/**
 * Plain values that the processing thread publishes at the end of a
 * tick for the UI. Only copies, no pointers or references into
 * processing state. A published snapshot never changes again.
 */
struct Snapshot {
    /**
     * Number of the tick, counted from 1 (0: no tick processed yet).
     */
    uint64_t tickNumber = 0;

    /**
     * Time the processing thread worked on the tick in milliseconds,
     * from applying the commands until just before this snapshot was
     * filled (the wait before the tick is not included).
     */
    float tickDurationMs = 0.f;

    /**
     * Number of 3D points the triangulation found in the tick.
     */
    int triangulatedPointCount = 0;

    /**
     * Number of Ping commands applied since the start or the last
     * ResetStats.
     */
    int appliedPingCount = 0;
};

class Channel {
    /**
     * Guards pendingCommands.
     */
    std::mutex commandMutex;

    /**
     * Commands the UI posted since the processing thread last took
     * them, oldest first.
     */
    std::vector<Command> pendingCommands;

    /**
     * Guards latestSnapshot (the pointer; the snapshot it points to
     * never changes).
     */
    std::mutex snapshotMutex;

    /**
     * The latest published snapshot. Never null: it starts as an empty
     * snapshot with tickNumber 0.
     */
    std::shared_ptr<const Snapshot> latestSnapshot = std::make_shared<Snapshot>();

public:
    /**
     * UI thread: queues a command. The processing thread applies it at
     * the start of its next tick.
     */
    void postCommand(Command command){
        std::lock_guard<std::mutex> lock(commandMutex);
        pendingCommands.push_back(std::move(command));
    }

    /**
     * Processing thread, at the start of a tick: hands all pending
     * commands over in `commands` (oldest first) and leaves the queue
     * empty. The mutex is held only for the swap; the caller applies
     * the commands after it is released.
     *
     * The caller keeps `commands` from tick to tick: the two vectors
     * then trade places every tick and keep their memory, so this does
     * not allocate once both have grown to the largest burst.
     */
    void takeCommands(std::vector<Command>& commands){
        commands.clear();
        std::lock_guard<std::mutex> lock(commandMutex);
        commands.swap(pendingCommands);
    }

    /**
     * Processing thread, at the end of a tick: makes `snapshot` the
     * latest one. The previous one ends up in `snapshot` and is let go
     * after the mutex is released; it is freed once the UI does not
     * hold it either.
     */
    void publishSnapshot(std::shared_ptr<const Snapshot> snapshot){
        std::lock_guard<std::mutex> lock(snapshotMutex);
        latestSnapshot.swap(snapshot);
    }

    /**
     * UI thread, once per frame: returns the latest snapshot. Keep the
     * pointer for the frame and read only through it: the snapshot
     * stays valid and unchanged even when newer ones are published.
     * Never null.
     */
    std::shared_ptr<const Snapshot> getLatestSnapshot(){
        std::lock_guard<std::mutex> lock(snapshotMutex);
        return latestSnapshot;
    }
};
