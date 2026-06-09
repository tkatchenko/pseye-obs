#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace pseye {

using CameraHandle = void *;

enum class OutputFormat : int {
    Bayer = 0,
    Bgr = 1,
    Rgb = 2,
    Bgra = 3,
};

enum class Control : int {
    AutoGain = 0,
    Gain,
    AutoWhiteBalance,
    Exposure,
    Sharpness,
    Contrast,
    Brightness,
    Hue,
    RedBalance,
    BlueBalance,
    GreenBalance,
    HorizontalFlip,
    VerticalFlip,
    Led,
};

class UsbDriver {
public:
    UsbDriver();
    ~UsbDriver();

    UsbDriver(const UsbDriver &) = delete;
    UsbDriver &operator=(const UsbDriver &) = delete;

    bool load();
    const char *lastError() const;

    void initialise();
    void shutdown();
    int countConnected();

    CameraHandle open(int deviceIndex, int width, int height, int fps, OutputFormat format);
    void close(CameraHandle camera);

    bool readIdentifier(CameraHandle camera, char *buffer, std::size_t bufferSize);
    bool grabFrame(CameraHandle camera, std::uint8_t *frame);
    bool setControl(CameraHandle camera, Control control, int value);

private:
    struct Impl;

    std::unique_ptr<Impl> impl_;
    std::string lastError_;
};

} // namespace pseye
