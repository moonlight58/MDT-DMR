#include "digitalTwinBBBlockCode.hpp"

#include <fcntl.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <map>
#include <memory>
#include <queue>
#include <regex>
#include <set>
#include <sstream>
#include <thread>
#include <vector>
int MAX_BB_ID = 256;                    // adjust if needed
std::map<int, bool[6]> blockNeighbors;  // store neighbors per block ID
using namespace BlinkyBlocks;

int DigitalTwinBBBlockCode::BBCOUNT = 0;
/*
Reads data from /tmp/bbfifo, which contains messages from STM32CubeIDE (physical side).

Parses each message as hex bytes → extracts coordinates and color.

Creates blocks in VisibleSim (digital twin) at those positions and with those colors.

Implements a small broadcast algorithm (distance propagation) between virtual blocks.

Handles events and console commands for debugging or control.
*/

DigitalTwinBBBlockCode::DigitalTwinBBBlockCode(BlinkyBlocksBlock* host)
    : BlinkyBlocksBlockCode(host) {
    // @warning Do not remove block below, as a blockcode with a NULL host might be created
    //  for command line parsing
    if (not host) return;

    // Registers a callback (handleSampleMessage) to the message of type SAMPLE_MSG_ID
    addMessageEventFunc2(SAMPLE_MSG_ID,
                         std::bind(&DigitalTwinBBBlockCode::handleSampleMessage, this,
                                   std::placeholders::_1, std::placeholders::_2));

    // Set the module pointer
    module = static_cast<BlinkyBlocksBlock*>(hostBlock);
}

// Anonymous namespace → limits scope of these variables to this source file only.
// This prevents name collisions with other translation units.
namespace {
int fifoFd = -1;                     // File descriptor for the FIFO (-1 = not open)
std::string fifoBuf;                 // Buffer to accumulate raw text read from the FIFO
std::atomic<bool> fifoReady{false};  // Flag: true if FIFO successfully opened
}  // namespace

/**
 * @brief Initialize the FIFO used for communication with the physical Blinky Blocks system.
 *
 * This function tries to open the named pipe /tmp/bbfifo in non-blocking read mode.
 * It sets up the communication channel used to receive messages from the STM32
 * (the physical side of the system). If the FIFO is already open, it does nothing.
 *
 * Behavior:
 * - If fifoFd != -1, the FIFO was already opened → return immediately.
 * - Otherwise, attempt to open /tmp/bbfifo for reading (non-blocking).
 * - On success, mark fifoReady = true.
 * - On failure, print an error message to std::cerr.
 */
static void initFifo() {
    // Do nothing if the FIFO was already opened
    if (fifoFd != -1) return;

    const char* path = "/tmp/bbfifo";  // Path to the named pipe (created externally)

    // Try to open FIFO for reading, in non-blocking mode.
    // O_RDONLY = open for reading
    // O_NONBLOCK = do not wait if there's no writer yet
    fifoFd = open(path, O_RDONLY | O_NONBLOCK);

    if (fifoFd == -1) {
        // Opening failed (likely because the FIFO file doesn't exist or permissions issue)
        std::cerr << "[FIFO] Failed to open /tmp/bbfifo in non-blocking mode\n";
    } else {
        // FIFO successfully opened → mark as ready
        fifoReady.store(true);
        std::cout << "[FIFO] Successfully opened /tmp/bbfifo for reading\n";
    }
}

void DigitalTwinBBBlockCode::startup() {
    console << "start";
    cout << module->blockId << "\n";
    if (module->blockId == 999) {
        cout << "test\n";
        initFifo();

        // Call first command, then second command in callback
        // callBBCommand("-t -j 0x8010000 -q", [this]() {
        //     cout << "First command done, starting second...\n";
        //     runCommandAsync("stdbuf -oL blinkyApploaderCLI -t -s /dev/ttyUSB0 | tee /tmp/bbfifo",
        //     nullptr);
        // });

        getScheduler()->schedule(
            new InterruptionEvent(getScheduler()->now() + 300, module, FIFO_INTERRUPTION_EVENT));
    }

    // Additional initialization and algorithm start below
    // ...
}

bool DigitalTwinBBBlockCode::moduleIsReachable(BuildingBlock* block, int id) {
    // check if module is reachable via BFS
    std::set<int> visited;
    std::queue<int> q;

    q.push(block->blockId);
    visited.insert(block->blockId);
    while (!q.empty()) {
        int currentId = q.front();
        q.pop();
        if (currentId == id) return true;
        auto currentBlock = BaseSimulator::getWorld()->getBlockById(currentId);
        if (!currentBlock) continue;
        for (auto n :
             BaseSimulator::getWorld()->lattice->getActiveNeighborCells(currentBlock->position)) {
            if (BaseSimulator::getWorld()->lattice->cellHasBlock(n)) {
                int neighborId = BaseSimulator::getWorld()->lattice->getBlock(n)->blockId;
                if (visited.find(neighborId) == visited.end()) {
                    visited.insert(neighborId);
                    q.push(neighborId);
                }
            }
        }
    }
    return false;
}

bool DigitalTwinBBBlockCode::removeDisconnectedBlocks() {
    std::vector<bID> toRemove;
    for (const auto& [id, block] : BaseSimulator::getWorld()->buildingBlocksMap) {
        if (id == 999) continue;  // skip master
        if (!moduleIsReachable(block, 1)) {
            toRemove.push_back(id);
        }
    }
    for (bID id : toRemove) {
        if (BaseSimulator::getWorld()->getBlockById(id)) {
            try {
                std::cout << "Removing disconnected block ID " << id << "\n";
                BaseSimulator::getWorld()->deleteBlock(BaseSimulator::getWorld()->getBlockById(id));
            } catch (...) {
                std::cout << "Error printing block ID " << id << "\n";
            }
        }
    }
    if (!toRemove.empty()) return true;
    return false;
}

static void pollFifoOnce() {
    if (!fifoReady.load() || fifoFd == -1) {
        std::cout << "[FIFO] not ready\n";
        return;
    }
    char buf[512];
    while (true) {
        ssize_t n = read(fifoFd, buf, sizeof(buf));
        if (n > 0)
            fifoBuf.append(buf, n);
        else
            break;
    }
    static const std::regex hex_line("^[0-9A-Fa-f ]+$");
    while (true) {
        size_t nl = fifoBuf.find('\n');
        if (nl == std::string::npos) break;
        std::string line = fifoBuf.substr(0, nl);
        fifoBuf.erase(0, nl + 1);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        while (!line.empty() && line.front() == ' ') line.erase(0, 1);
        while (!line.empty() && line.back() == ' ') line.pop_back();
        if (line.empty()) continue;

        std::cout << "[FIFO] Line: " << line << std::endl;
        // if line contain BB count save the BB count value that come after :
        if(line.find("BB count:") != std::string::npos) {
            size_t pos = line.find(":");
            if (pos != std::string::npos) {
                std::string countStr = line.substr(pos + 1);
                try {
                    DigitalTwinBBBlockCode::BBCOUNT = std::stoi(countStr);
                    std::cout << "[FIFO] BB Count: " << DigitalTwinBBBlockCode::BBCOUNT << std::endl;
                } catch (...) {
                    std::cout << "[FIFO] Failed to parse BB count\n";
                }
            }
            continue;
        }

        if (!std::regex_match(line, hex_line)) {
            std::cout << "[FIFO] (Ignored non-hex)\n";
            continue;
        }
        std::istringstream iss(line);
        std::vector<int> bytes;
        std::string tok;
        while (iss >> tok) {
            try {
                bytes.push_back(std::stoi(tok, nullptr, 16) & 0xFF);
            } catch (...) {
            }
        }
        if (bytes[1] == CONFIGURATION) {
            if (bytes.size() != 8) continue;  // 7 + 1 byte for neighborhood

            Cell3DPosition pos;
            pos.pt[0] = bytes[2];
            pos.pt[1] = bytes[3];
            pos.pt[2] = bytes[4];

            int colorIdx = bytes[5];
            int BBid = bytes[6];

            uint8_t neighByte = bytes[7];  // encoded neighborhood
            bool neighbors[6];
            for (int i = 0; i < 6; i++) {
                neighbors[i] = (neighByte >> i) & 0x01;  // decode bit i
            }
            vector<int> vsneighbors;
            for (int i = 0; i < 6; i++) {
                if (neighbors[i]) {
                    vsneighbors.push_back(bbToVsDirections[BBDIRECTIONS(i)]);
                }
            }
            std::cout << "[FIFO] Queued block id=" << BBid << " colorIdx=" << colorIdx
                      << " neighbors=[";
            for (auto dir : vsneighbors) std::cout << dir << ",";
            std::cout << "]\n";

            // Add block if not present
            if (!BaseSimulator::getWorld()->lattice->cellHasBlock(pos)) {
                BaseSimulator::getWorld()->addBlock(BBid, DigitalTwinBBBlockCode::buildNewBlockCode,
                                                    pos, BBColors[colorIdx]);
            }

            auto* block = static_cast<DigitalTwinBBBlockCode*>(
                BaseSimulator::getWorld()->lattice->getBlock(pos)->blockCode);
            for (auto dir : vsneighbors) {
                Cell3DPosition neighborPos;
                cout << "Connecting to neighbor in direction " << dir << "\n";
                block->hostBlock->getNeighborPos(dir, neighborPos);
                block->bbInitialNeighbors.push_back(neighborPos);
                cout << "Face " << neighborPos << ": ";
            }
            if(BaseSimulator::getWorld()->getNbBlocks() - 1 == DigitalTwinBBBlockCode::BBCOUNT) {
                std::cout << "All blocks added\n";
                // check if bbInitialNeighbors are the same as actual neighbors
                DigitalTwinBBBlockCode::checkbbInitialNeighbors();
            }

        } else if (bytes[1] == NEIGHBOR_REMOVED) {
            if (bytes.size() < 5) continue;
            Cell3DPosition pos;
            pos.pt[0] = bytes[2];
            pos.pt[1] = bytes[3];
            pos.pt[2] = bytes[4];
            if (BaseSimulator::getWorld()->lattice->cellHasBlock(pos)) {
                if (BaseSimulator::getWorld()->lattice->getBlock(pos)) {
                    BaseSimulator::getWorld()->deleteBlock(
                        BaseSimulator::getWorld()->lattice->getBlock(pos));
                    DigitalTwinBBBlockCode::
                        removeDisconnectedBlocks();  // If a deleted block causes disconnection,
                                                     // remove blocks diconnected (no path to ) from
                                                     // block 1
                    std::cout << "[FIFO] Removed block at " << pos << "\n";
                }
            } else {
                std::cout << "[FIFO] No block found at " << pos << " to remove\n";
            }
        }
    }
}

bool DigitalTwinBBBlockCode::checkbbInitialNeighbors() {
    for(auto& blockPair : BaseSimulator::getWorld()->buildingBlocksMap) {
        auto* blockCode = static_cast<DigitalTwinBBBlockCode*>(blockPair.second->blockCode);
        auto& expectedNeighbors = blockCode->bbInitialNeighbors;
        std::set<Cell3DPosition, decltype(&Cell3DPosition::compare_ZYX)> expectedSet(
            &Cell3DPosition::compare_ZYX);
        for (const auto& pos : expectedNeighbors) {
            expectedSet.insert(pos);
        }
        auto actualNeighborCells =
            BaseSimulator::getWorld()->lattice->getActiveNeighborCells(blockPair.second->position);
        std::set<Cell3DPosition, decltype(&Cell3DPosition::compare_ZYX)> actualSet(&Cell3DPosition::compare_ZYX);
        for (const auto& pos : actualNeighborCells) {
            actualSet.insert(pos);
        }
        if (expectedSet != actualSet) {
            // print mismatch if occurs
            std::cout << "Mismatch in neighbors for block ID " << blockPair.first << " pos" << blockPair.second->position << "\n";
            std::cout << "Real BB neighbors: ";
            for (const auto& pos : expectedSet) {
                std::cout << pos << " ";
            }
            std::cout << "\nDigital Twin neighbors: ";
            for (const auto& pos : actualSet) {
                std::cout << pos << " ";
            }
            std::cout << "\n";
          
            return false;
        }
    }
    return true;
}

void DigitalTwinBBBlockCode::readFifo() {
    const char* fifo_path = "/tmp/bbfifo";
    int fd = open(fifo_path, O_RDONLY);
    if (fd == -1) {
        cerr << "Error opening FIFO\n";
        return;
    }

    char ch;
    string line;
    while (true) {
        ssize_t bytes_read = read(fd, &ch, 1);
        if (bytes_read <= 0) break;

        if (ch == '\n') {
            if (!line.empty()) {
                cout << "Received: " << line << endl;

                // --- Only process lines that look like hex bytes ---
                static const regex hex_line("^[0-9A-Fa-f ]+$");
                if (regex_match(line, hex_line)) {
                    istringstream iss(line);
                    vector<int8_t> bytes;
                    string byteStr;
                    while (iss >> byteStr) {
                        try {
                            int value = stoi(byteStr, nullptr, 16);
                            bytes.push_back(static_cast<int8_t>(value));
                        } catch (const invalid_argument&) {
                            // ignore non-hex tokens
                        }
                    }

                    cout << "Parsed bytes: ";
                    for (auto b : bytes)
                        cout << setw(2) << setfill('0') << hex
                             << static_cast<int>(static_cast<uint8_t>(b)) << " ";
                    cout << dec << endl;

                    if (bytes.size() >= 6 && bytes[1] == 0) {
                        Cell3DPosition pos;
                        pos.pt[0] = bytes[2];
                        pos.pt[1] = bytes[3];
                        pos.pt[2] = bytes[4];
                        int color = bytes[5];
                        int BBid = bytes[6];
                        cout << "Cell3dPosition: " << pos << endl;
                        BaseSimulator::getWorld()->addBlock(
                            BBid, DigitalTwinBBBlockCode::buildNewBlockCode, pos, BBColors[color]);
                    }
                } else {
                    // Non-hex message → just log it
                    cout << "(Non-hex message ignored)" << endl;
                }

                cout.flush();
                line.clear();
            }
        } else {
            line += ch;
        }
    }

    close(fd);
}

void DigitalTwinBBBlockCode::handleSampleMessage(std::shared_ptr<Message> _msg,
                                                 P2PNetworkInterface* sender) {
    MessageOf<int>* msg = static_cast<MessageOf<int>*>(_msg.get());

    int d = *msg->getData() + 1;
    console << " received d =" << d << " from " << sender->getConnectedBlockId() << "\n";

    if (distance == -1 || distance > d) {
        console << " updated distance = " << d << "\n";
        distance = d;
        module->setColor(Colors[distance % NB_COLORS]);

        // Broadcast to all neighbors but ignore sender
        sendMessageToAllNeighbors("Sample Broadcast", new MessageOf<int>(SAMPLE_MSG_ID, distance),
                                  100, 200, 1, sender);
    }
}

void DigitalTwinBBBlockCode::onMotionEnd() {
    console << " has reached its destination" << "\n";

    // do stuff
    // ...
}

void DigitalTwinBBBlockCode::processLocalEvent(EventPtr pev) {
    std::shared_ptr<Message> message;
    stringstream info;

    // Do not remove line below
    BlinkyBlocksBlockCode::processLocalEvent(pev);

    switch (pev->eventType) {
        case EVENT_INTERRUPTION: {
            auto itev = std::static_pointer_cast<InterruptionEvent<int>>(pev);
            if (itev->data == FIFO_INTERRUPTION_EVENT and module->blockId == 999) {
                pollFifoOnce();  // reads fifo bbfifo
                // Poll more frequently (e.g. 20 ms)
                getScheduler()->schedule(new InterruptionEvent(getScheduler()->now() + 20000,
                                                               module, FIFO_INTERRUPTION_EVENT));
            }
            break;
        }
        case EVENT_ADD_NEIGHBOR: {
            // Do something when a neighbor is added to an interface of the module
            break;
        }

        case EVENT_REMOVE_NEIGHBOR: {
            // Do something when a neighbor is removed from an interface of the module
            break;
        }
    }
}

/// ADVANCED BLOCKCODE FUNCTIONS BELOW

void DigitalTwinBBBlockCode::onBlockSelected() {
    // Debug stuff:
    cerr << endl << "--- PRINT MODULE " << *module << "---" << endl;
    //cerr << "calling: " << "-H 030" + to_string(module->blockId) + "00" << endl;
    //callBBCommand("-H 030" + to_string(module->blockId) + "00 -s /dev/ttyUSB0 -q", nullptr);
    //setColor(RED);
}

void DigitalTwinBBBlockCode::onAssertTriggered() {
    console << " has triggered an assert" << "\n";

    // Print debugging some info if needed below
    // ...
}
//chnaging colors based on selected numbrs from DT to physical BB
void DigitalTwinBBBlockCode::onUserKeyPressed(unsigned char c, int x, int y) {
    cout << " key pressed: " << c << " at (" << x << "," << y << ")\n";
    switch (c)
    {
    case '0':
    case '1':
    case '2':
    case '3':
    case '4':
    case '5':
    case '6':
    case '7':
    case '8':
    case '9': {
        BuildingBlock *bb = BaseSimulator::getWorld()->getSelectedBuildingBlock();
        if (bb) {
            int colorNum = c - '0';
            Color bbColor = BBColors[colorNum];
            cout << "Changed color of building block #" << bb->blockId << "to " << ColorNames[colorNum] << endl;
            bb->setColor(bbColor);
            callBBCommand("-H 030" + to_string(bb->blockId) + "0" + to_string(colorNum) + "-s /dev/ttyUSB0 -q", nullptr);
        } else {
            cout << "Cannot change color: No selected block" << endl;
        }
    }
        break;

    default:
        break;
    }

    // Do something based on key pressed
    // ...
}

bool DigitalTwinBBBlockCode::parseUserCommandLineArgument(int& argc, char** argv[]) {
    /* Reading the command line */

    if ((argc > 0) && ((*argv)[0][0] == '-')) {
        switch ((*argv)[0][1]) {
            // Single character example: -b
            case 'b': {
                cout << "-b option provided" << endl;
                return true;
            } break;

            // Composite argument example: --foo 13
            case '-': {
                string varg = string((*argv)[0] + 2);  // argv[0] without "--"
                if (varg == string("foo")) {           //
                    int fooArg;
                    try {
                        fooArg = stoi((*argv)[1]);
                        argc--;
                        (*argv)++;
                    } catch (std::logic_error&) {
                        stringstream err;
                        err << "foo must be an integer. Found foo = " << argv[1] << endl;
                        throw CLIParsingError(err.str());
                    }

                    cout << "--foo option provided with value: " << fooArg << endl;
                } else
                    return false;

                return true;
            }

            default:
                cerr << "Unrecognized command line argument: " << (*argv)[0] << endl;
        }
    }

    return false;
}

string DigitalTwinBBBlockCode::onInterfaceDraw() {
    stringstream trace;
    trace << "Some value " << 123;
    return trace.str();
}

void DigitalTwinBBBlockCode::runCommandAsync1(const string& cmd) {
    thread([cmd]() {
        unique_ptr<FILE, decltype(&pclose)> pipe(popen(cmd.c_str(), "r"), pclose);
        if (!pipe) {
            cerr << "Failed to start command: " << cmd << endl;
            return;
        }

        char buffer[256];
        string line;
        static const regex hex_line("^[0-9A-Fa-f ]+$");

        while (fgets(buffer, sizeof(buffer), pipe.get()) != nullptr) {
            line = buffer;
            if (!line.empty() && line.back() == '\n') line.pop_back();

            cout << "Received: " << line << endl;

            // Parse only hex lines
            if (regex_match(line, hex_line)) {
                istringstream iss(line);
                vector<int8_t> bytes;
                string byteStr;
                while (iss >> byteStr) {
                    try {
                        int value = stoi(byteStr, nullptr, 16);
                        bytes.push_back(static_cast<int8_t>(value));
                    } catch (...) {
                    }
                }

                cout << "Parsed bytes: ";
                for (auto b : bytes)
                    cout << hex << static_cast<int>(static_cast<uint8_t>(b)) << " ";
                cout << dec << endl;
            }
        }
    }).detach();  // Detach so it runs independently
}

void DigitalTwinBBBlockCode::runCommand(const string& cmd) {
    cout << ">>> Running command: " << cmd << endl;

    FILE* pipe = popen(cmd.c_str(), "r");
    if (!pipe) {
        cerr << "Failed to start command" << endl;
        return;
    }

    char ch;
    string line;
    static const regex hex_line("^[0-9A-Fa-f ]+$");

    while (fread(&ch, 1, 1, pipe) == 1) {  // read one char at a time
        if (ch == '\n') {
            if (!line.empty()) {
                cout << "Received: " << line << endl;

                // --- If line contains only hex bytes ---
                if (regex_match(line, hex_line)) {
                    istringstream iss(line);
                    vector<int8_t> bytes;
                    string byteStr;
                    while (iss >> byteStr) {
                        try {
                            int value = stoi(byteStr, nullptr, 16);
                            bytes.push_back(static_cast<int8_t>(value));
                        } catch (...) {
                        }
                    }

                    cout << "Parsed bytes: ";
                    for (auto b : bytes)
                        cout << setw(2) << setfill('0') << hex
                             << static_cast<int>(static_cast<uint8_t>(b)) << " ";
                    cout << dec << endl;

                    // Example: replicate readFifo logic
                    if (bytes.size() >= 6 && bytes[1] == 0) {
                        Cell3DPosition pos;
                        pos.pt[0] = bytes[2];
                        pos.pt[1] = bytes[3];
                        pos.pt[2] = bytes[4];
                        cout << "Cell3dPosition: " << pos << endl;
                        int color = bytes[5];
                        int BBid = bytes[6];
                        cout << "Cell3dPosition: " << pos << endl;
                        BaseSimulator::getWorld()->addBlock(
                            BBid, DigitalTwinBBBlockCode::buildNewBlockCode, pos, BBColors[color]);
                    }
                } else {
                    cout << "(Non-hex message ignored)" << endl;
                }

                line.clear();
            }
        } else {
            line += ch;
        }
    }

    pclose(pipe);
    cout << ">>> Command finished" << endl;
}

void DigitalTwinBBBlockCode::runCommandAsync(const std::string& command) {
    std::thread([command]() {
        pid_t pid = fork();
        if (pid == 0) {
            // Child process
            // Start a new process group (this is key!)
            setpgid(0, 0);
            execl("/bin/sh", "sh", "-c", command.c_str(), (char*)nullptr);
            _exit(127);  // Only reached if execl fails
        } else if (pid > 0) {
            // Parent thread: monitor the child
            int status = 0;
            int elapsed = 0;
            const int timeoutSeconds = 2;

            while (elapsed < timeoutSeconds) {
                pid_t result = waitpid(pid, &status, WNOHANG);
                if (result == 0) {
                    std::this_thread::sleep_for(std::chrono::seconds(1));
                    elapsed++;
                } else if (result == pid) {
                    std::cout << "Command exited with code: " << WEXITSTATUS(status) << std::endl;
                    return;
                } else {
                    std::cerr << "waitpid failed\n";
                    return;
                }
            }

            // Timeout reached: kill the whole process group
            std::cerr << "Command timed out, killing process group " << pid << std::endl;
            killpg(pid, SIGKILL);      // Kill all processes in the group
            waitpid(pid, &status, 0);  // Clean up zombie
        } else {
            std::cerr << "Fork failed" << std::endl;
        }
    }).detach();
}

void DigitalTwinBBBlockCode::runCommandAsync(const std::string& command,
                                             std::function<void()> onComplete) {
    std::thread([command, onComplete]() {
        pid_t pid = fork();
        if (pid == 0) {
            setpgid(0, 0);
            execl("/bin/sh", "sh", "-c", command.c_str(), (char*)nullptr);
            _exit(127);
        } else if (pid > 0) {
            int status = 0;
            waitpid(pid, &status, 0);  // Wait for completion

            if (onComplete) {
                onComplete();  // Call the callback when done
            }
        } else {
            std::cerr << "Fork failed" << std::endl;
        }
    }).detach();
}

int DigitalTwinBBBlockCode::callBBCommand(std::string command, std::function<void()> onComplete) {
    std::filesystem::path prog = "blinkyApploaderCLI";
    std::string fullCommand = prog.string() + " " + command;
    cout << "Command: " << fullCommand << endl;
    runCommandAsync(fullCommand, onComplete);
    return 0;
}
