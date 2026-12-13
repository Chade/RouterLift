#pragma once

#include "IFileSystem.hpp"

namespace RouterLift {

/// ESP32 LittleFS backend with write-temp-and-rename atomic persistence.
class LittleFsFileSystem : public IFileSystem {
public:
    explicit LittleFsFileSystem(bool formatOnFail = true);

    bool begin() override;
    bool exists(const char* path) const override;
    bool readFile(const char* path, std::string& outContent) const override;
    bool writeFileAtomic(const char* path, const std::string& content) override;
    bool removeFile(const char* path) override;

private:
    bool formatOnFail_ = true;
    bool mounted_ = false;
};

} // namespace RouterLift
