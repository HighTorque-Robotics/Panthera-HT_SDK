#pragma once
#include <memory>
#include <string>
namespace panthera {
// Shared trajectory service; C++ and C# provide their own HTTP/console host.
// Opening a studio never opens a serial port. Only an explicit start/play/record does.
class TrajectoryStudio {
    struct Impl;
    std::unique_ptr<Impl> impl;

  public:
    TrajectoryStudio(const std::string &config, const std::string &directory, bool simulate, bool execute);
    ~TrajectoryStudio();
    std::string request(const std::string &json);
};
} // namespace panthera
