#include "digitalTwinBBBlockCode.hpp"
#include <sstream>
#include <vector>
#include <cstdint>
#include <iomanip>
#include <fcntl.h>
#include <unistd.h>
#include <thread>
#include <cstdio>
#include <memory>
#include <regex>
#include <queue>
#include <mutex>
using namespace BlinkyBlocks;

/*
Reads data from /tmp/bbfifo, which contains messages from STM32CubeIDE (physical side).

Parses each message as hex bytes → extracts coordinates and color.

Creates blocks in VisibleSim (digital twin) at those positions and with those colors.

Implements a small broadcast algorithm (distance propagation) between virtual blocks.

Handles events and console commands for debugging or control.
*/

DigitalTwinBBBlockCode::DigitalTwinBBBlockCode(BlinkyBlocksBlock *host) : BlinkyBlocksBlockCode(host) {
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

namespace {
    int fifoFd = -1;
    std::string fifoBuf;
    std::atomic<bool> fifoReady{false};

    struct PendingAdd {
        int id;
        Cell3DPosition pos;
        int colorIdx;
    };
    std::mutex addQueueMutex;
    std::queue<PendingAdd> addQueue;
    std::atomic<bool> glReady{false}; // set true after first interface draw
}

static void queueAddBlock(int id, const Cell3DPosition& pos, int colorIdx) {
    std::lock_guard<std::mutex> lk(addQueueMutex);
    addQueue.push(PendingAdd{id,pos,colorIdx});
}

static void flushPendingAdds() {
    if (!glReady) return;
    std::lock_guard<std::mutex> lk(addQueueMutex);
    while (!addQueue.empty()) {
        cout << "Adding block from FIFO\n";
        auto p = addQueue.front(); addQueue.pop();
        if (p.colorIdx >= 0 && p.colorIdx < NB_COLORS) {
            cout << "Adding block ID " << p.id << " at " << p.pos.to_string() << " color " << p.colorIdx << "\n";
            BaseSimulator::getWorld()->addBlock(
                p.id,
                DigitalTwinBBBlockCode::buildNewBlockCode,
                p.pos,
                BBColors[p.colorIdx]
            );
        }
    }
}

// Open FIFO nonblocking
static void initFifo() {
    if (fifoFd != -1) return;
    const char* path = "/tmp/bbfifo";
    fifoFd = open(path, O_RDONLY | O_NONBLOCK);
    if (fifoFd == -1) {
        std::cerr << "Failed to open FIFO nonblocking\n";
    } else {
        fifoReady.store(true);
    }
}

void DigitalTwinBBBlockCode::startup() {
    console << "start";
    cout << module->blockId << "\n";
    if (module->blockId == 999) { // Master ID is 1
        cout << "test\n";
        // runCommand("blinkyApploaderCLI -t -j 0x8010000 -s /dev/ttyUSB0 -q");
        // cout << "-j done rinning -t...\n";
        // runCommand("stdbuf -oL blinkyApploaderCLI -t -s /dev/ttyUSB0");
        initFifo();
        getScheduler()->schedule(
                new InterruptionEvent(getScheduler()->now() + 300, // example delay in us
                                        module, FIFO_INTERRUPTION_EVENT));
        // module->setColor(RED);
        // distance = 0;
        // sendMessageToAllNeighbors("Sample Broadcast",
        //                           new MessageOf<int>(SAMPLE_MSG_ID,distance),100,200,0);
    } else {
        distance = -1; // Unknown distance
        hostBlock->setColor(LIGHTGREY);
    }

    // Additional initialization and algorithm start below
    // ...
}




void DigitalTwinBBBlockCode::readFifo() {
    const char * fifo_path = "/tmp/bbfifo";
    int fd = open(fifo_path, O_RDONLY);
    if (fd == -1) {
        cerr << "Error opening FIFO\n";
        return;
    }
    char ch;
    string line;
    while (true) {
        ssize_t bytes_read = read(fd, &ch, 1);
        if (bytes_read <= 0) {
            cout << "No more data to read from FIFO\n";
            close(fd);
            return;
        }
        if (ch == '\n') {
            if (!line.empty()) {
                cout << "Received: " << line << endl;
                static const regex hex_line("^[0-9A-Fa-f ]+$");
                if (regex_match(line, hex_line)) {
                    istringstream iss(line);
                    vector<int> bytes; string byteStr;
                    while (iss >> byteStr) {
                        try { bytes.push_back(stoi(byteStr, nullptr, 16) & 0xFF); }
                        catch (...) {}
                    }
                    if (bytes.size() >= 7 && bytes[1] == 0) {
                        Cell3DPosition pos;
                        pos.pt[0] = bytes[2];
                        pos.pt[1] = bytes[3];
                        pos.pt[2] = bytes[4];
                        int color = bytes[5];
                        int BBid = bytes[6];
                        queueAddBlock(BBid, pos, color); // defer to GUI thread
                    }
                } else {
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




static void pollFifoOnce() {
    if (!fifoReady.load() || fifoFd == -1) {
        std::cout << "[FIFO] not ready\n";
        return;
    }
    char buf[512];
    while (true) {
        ssize_t n = read(fifoFd, buf, sizeof(buf));
        if (n > 0) fifoBuf.append(buf, n);
        else break;
    }
    static const std::regex hex_line("^[0-9A-Fa-f ]+$");
    while (true) {
        size_t nl = fifoBuf.find('\n');
        if (nl == std::string::npos) break;
        std::string line = fifoBuf.substr(0, nl);
        fifoBuf.erase(0, nl + 1);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        while (!line.empty() && line.front() == ' ') line.erase(0,1);
        while (!line.empty() && line.back() == ' ') line.pop_back();
        if (line.empty()) continue;

        std::cout << "[FIFO] Line: " << line << std::endl;
        if (!std::regex_match(line, hex_line)) {
            std::cout << "[FIFO] (Ignored non-hex)\n";
            continue;
        }
        std::istringstream iss(line);
        std::vector<int> bytes; std::string tok;
        while (iss >> tok) {
            try { bytes.push_back(std::stoi(tok, nullptr, 16) & 0xFF); }
            catch (...) {}
        }
        if (bytes.size() < 7 || bytes[1] != 0) continue;

        Cell3DPosition pos;
        pos.pt[0] = bytes[2];
        pos.pt[1] = bytes[3];
        pos.pt[2] = bytes[4];
        int colorIdx = bytes[5];
        int BBid = bytes[6];

        queueAddBlock(BBid, pos, colorIdx);
        std::cout << "[FIFO] Queued block id=" << BBid << " colorIdx=" << colorIdx << "\n";
    }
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
        sendMessageToAllNeighbors("Sample Broadcast",
                                  new MessageOf<int>(SAMPLE_MSG_ID,distance),100,200,1,sender);
    }
}

void DigitalTwinBBBlockCode::onMotionEnd() {
    console << " has reached its destination" << "\n";

    // do stuff
    // ...
}

void DigitalTwinBBBlockCode::processLocalEvent(EventPtr pev) {
    BlinkyBlocksBlockCode::processLocalEvent(pev);
    switch (pev->eventType) {
        case EVENT_INTERRUPTION: {
            auto itev = std::static_pointer_cast<InterruptionEvent<int>>(pev);
            if (itev->data == FIFO_INTERRUPTION_EVENT and module->blockId == 999) {
                pollFifoOnce();
                // Poll more frequently (e.g. 20 ms)
                flushPendingAdds();
                getScheduler()->schedule(
                    new InterruptionEvent(getScheduler()->now() + 20000, module, FIFO_INTERRUPTION_EVENT)
                );
            }
            break;
        }
        default: break;
    }
}

/// ADVANCED BLOCKCODE FUNCTIONS BELOW

void DigitalTwinBBBlockCode::onBlockSelected() {
    // Debug stuff:
    cerr << endl << "--- PRINT MODULE " << *module << "---" << endl;
}

void DigitalTwinBBBlockCode::onAssertTriggered() {
    console << " has triggered an assert" << "\n";

    // Print debugging some info if needed below
    // ...
}

bool DigitalTwinBBBlockCode::parseUserCommandLineArgument(int &argc, char **argv[]) {
    /* Reading the command line */
 
    if ((argc > 0) && ((*argv)[0][0] == '-')) {
        switch((*argv)[0][1]) {

            // Single character example: -b
            case 'b':   {
                cout << "-b option provided" << endl;
                return true;
            } break;

            // Composite argument example: --foo 13
            case '-': {
                string varg = string((*argv)[0] + 2); // argv[0] without "--"
                if (varg == string("foo")) { //
                    int fooArg;
                    try {
                        fooArg = stoi((*argv)[1]);
                        argc--;
                        (*argv)++;
                    } catch(std::logic_error&) {
                        stringstream err;
                        err << "foo must be an integer. Found foo = " << argv[1] << endl;
                        throw CLIParsingError(err.str());
                    }

                    cout << "--foo option provided with value: " << fooArg << endl;
                } else return false;

                return true;
            }

            default: cerr << "Unrecognized command line argument: " << (*argv)[0] << endl;
        }
    }

    return false;
}

string DigitalTwinBBBlockCode::onInterfaceDraw() {
    if (!glReady.load()) {
        glReady.store(true);
    }
    //flushPendingAdds(); // safe: GUI/GL thread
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
                    } catch (...) {}
                }

                cout << "Parsed bytes: ";
                for (auto b : bytes)
                    cout << hex << static_cast<int>(static_cast<uint8_t>(b)) << " ";
                cout << dec << endl;
            }
        }
    }).detach();  // Detach so it runs independently
}

void DigitalTwinBBBlockCode::runCommand(const string &cmd) {
    cout << ">>> Running command: " << cmd << endl;
    FILE* pipe = popen(cmd.c_str(), "r");
    if (!pipe) {
        cerr << "Failed to start command" << endl;
        return;
    }
    char ch;
    string line;
    static const regex hex_line("^[0-9A-Fa-f ]+$");
    while (fread(&ch, 1, 1, pipe) == 1) {
        if (ch == '\n') {
            if (!line.empty()) {
                cout << "Received: " << line << endl;
                if (regex_match(line, hex_line)) {
                    istringstream iss(line);
                    vector<int> bytes; string byteStr;
                    while (iss >> byteStr) {
                        try { bytes.push_back(stoi(byteStr, nullptr, 16) & 0xFF); }
                        catch (...) {}
                    }
                    if (bytes.size() >= 7 && bytes[1] == 0) {
                        Cell3DPosition pos;
                        pos.pt[0] = bytes[2];
                        pos.pt[1] = bytes[3];
                        pos.pt[2] = bytes[4];
                        int color = bytes[5];
                        int BBid = bytes[6];
                        queueAddBlock(BBid, pos, color); // defer to GUI thread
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