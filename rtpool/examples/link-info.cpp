#include "linux_link.hpp"

#include <exception>
#include <iostream>

int main(int argc, char **argv)
{
    if (argc != 2) {
        std::cerr << "Usage: link-info <unused-rtpool-device>\n";
        return 2;
    }

    try {
        rtpool::LinuxLink link;
        const auto info = link.open_link(argv[1]);
        std::cout << "Protocol " << info.version << ", " << info.ring_size
                  << " frames of " << info.frame_size << " bytes\n";
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
