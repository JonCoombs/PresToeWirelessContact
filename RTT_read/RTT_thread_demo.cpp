#include <iostream>
#include <thread>

extern "C" {
int RTT_reader_run(void);
void RTT_reader_stop(void);
}

int main()
{
    std::thread rtt_thread(RTT_reader_run);

    std::cout << "Monitoring RTT. Press Enter to stop.\n";
    std::cin.get();

    RTT_reader_stop();
    rtt_thread.join();

    return 0;
}
