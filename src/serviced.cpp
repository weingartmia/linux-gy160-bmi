#include <atomic>
#include <csignal>
#include <chrono>
#include <cstdio>
#include <thread>

static std::atomic<bool> g_run{true};

static void onSignal(int) { g_run = false; }      // only set a flag in a handler

int main() {
    std::signal(SIGTERM, onSignal);
    std::signal(SIGINT,  onSignal);               // Ctrl+C when run by hand

    // ... open I2C, configure the sensor, start the reader ...
    std::puts("started");                         // goes to the journal
    std::fflush(stdout);                          // stdout is buffered when it isn't a terminal

    while (g_run) {
        // poll the status, handle events
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // ... clean up: stop the reader, close the bus ...
    std::puts("stopped");
    return 0;
}