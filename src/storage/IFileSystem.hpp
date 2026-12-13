#pragma once

#include <string>

namespace RouterLift {

/// Minimal filesystem interface enabling LittleFS persistence on ESP32 and in-memory testing on host.
class IFileSystem {
public:
    virtual ~IFileSystem() = default;

    virtual bool begin() = 0;
    virtual bool exists(const char* path) const = 0;
    virtual bool readFile(const char* path, std::string& outContent) const = 0;
    virtual bool writeFileAtomic(const char* path, const std::string& content) = 0;
    virtual bool removeFile(const char* path) = 0;
};

} // namespace RouterLift
