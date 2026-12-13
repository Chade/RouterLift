#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include "LittleFsFileSystem.hpp"

#include <LittleFS.h>

namespace RouterLift {

LittleFsFileSystem::LittleFsFileSystem(bool formatOnFail)
    : formatOnFail_(formatOnFail) {}

bool LittleFsFileSystem::begin() {
    if (mounted_) {
        return true;
    }
    mounted_ = LittleFS.begin(formatOnFail_);
    return mounted_;
}

bool LittleFsFileSystem::exists(const char* path) const {
    if (!mounted_ || path == nullptr) {
        return false;
    }
    return LittleFS.exists(path);
}

bool LittleFsFileSystem::readFile(const char* path, std::string& outContent) const {
    if (!mounted_ || path == nullptr || !LittleFS.exists(path)) {
        return false;
    }

    File file = LittleFS.open(path, FILE_READ);
    if (!file || file.isDirectory()) {
        if (file) {
            file.close();
        }
        return false;
    }

    const size_t size = file.size();
    outContent.resize(size);
    size_t offset = 0;
    while (offset < size && file.available()) {
        const int readBytes = file.read(reinterpret_cast<uint8_t*>(&outContent[offset]), size - offset);
        if (readBytes <= 0) {
            break;
        }
        offset += static_cast<size_t>(readBytes);
    }
    file.close();
    outContent.resize(offset);
    return offset == size;
}

bool LittleFsFileSystem::writeFileAtomic(const char* path, const std::string& content) {
    if (!mounted_ || path == nullptr) {
        return false;
    }

    const std::string tmpPath = std::string(path) + ".tmp";
    if (LittleFS.exists(tmpPath.c_str())) {
        LittleFS.remove(tmpPath.c_str());
    }

    File file = LittleFS.open(tmpPath.c_str(), FILE_WRITE);
    if (!file) {
        return false;
    }

    const size_t expected = content.size();
    const size_t written = expected > 0
        ? file.write(reinterpret_cast<const uint8_t*>(content.data()), expected)
        : 0;
    file.flush();
    file.close();

    if (written != expected) {
        LittleFS.remove(tmpPath.c_str());
        return false;
    }

    if (LittleFS.rename(tmpPath.c_str(), path)) {
        return true;
    }

    // Some VFS implementations require removing the destination before renaming.
    if (LittleFS.exists(path)) {
        LittleFS.remove(path);
        if (LittleFS.rename(tmpPath.c_str(), path)) {
            return true;
        }
    }

    LittleFS.remove(tmpPath.c_str());
    return false;
}

bool LittleFsFileSystem::removeFile(const char* path) {
    if (!mounted_ || path == nullptr) {
        return false;
    }
    if (!LittleFS.exists(path)) {
        return true;
    }
    return LittleFS.remove(path);
}

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
