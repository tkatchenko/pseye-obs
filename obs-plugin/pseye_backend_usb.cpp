#include "pseye_backend.h"
#include "pseye_macos.h"

#include <libusb.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <sys/time.h>
#include <thread>
#include <vector>

namespace pseye {
namespace {

constexpr std::uint16_t kVendorId = 0x1415;
constexpr std::uint16_t kProductId = 0x2000;
constexpr int kInterfaceNumber = 0;
constexpr int kBulkTransferSize = 64 * 1024;
constexpr int kBulkPayloadSize = 2048;
constexpr int kAsyncTransferCount = 5;
constexpr unsigned int kControlTimeoutMs = 500;
constexpr auto kFrameWaitTimeout = std::chrono::milliseconds(100);
constexpr std::uint8_t kSensorAddress = 0x42;

constexpr std::uint16_t kBridgeSensorAddress = 0xf1;
constexpr std::uint16_t kBridgeSensorSubAddress = 0xf2;
constexpr std::uint16_t kBridgeSensorWrite = 0xf3;
constexpr std::uint16_t kBridgeSensorRead = 0xf4;
constexpr std::uint16_t kBridgeSensorOperation = 0xf5;
constexpr std::uint16_t kBridgeSensorStatus = 0xf6;

constexpr std::uint8_t kSensorWrite = 0x37;
constexpr std::uint8_t kSensorReadAddress = 0x33;
constexpr std::uint8_t kSensorReadValue = 0xf9;
constexpr std::uint8_t kUvcHeaderLength = 12;
constexpr std::uint8_t kUvcHeaderError = 1 << 6;
constexpr std::uint8_t kUvcHeaderPts = 1 << 2;
constexpr std::uint8_t kUvcHeaderEof = 1 << 1;
constexpr std::uint8_t kUvcHeaderFid = 1 << 0;

struct RegisterWrite {
    std::uint16_t address;
    std::uint8_t value;
};

struct RateSetting {
    int fps;
    std::uint8_t clock;
    std::uint8_t common;
    std::uint8_t bridge;
};

constexpr RegisterWrite kBridgeInit[] = {
    {0xe7, 0x3a}, {kBridgeSensorAddress, kSensorAddress}, {0x92, 0x01}, {0x93, 0x18},
    {0x94, 0x10}, {0x95, 0x10}, {0xe2, 0x00}, {0xe7, 0x3e}, {0x96, 0x00},
    {0x97, 0x20}, {0x97, 0x20}, {0x97, 0x20}, {0x97, 0x0a}, {0x97, 0x3f},
    {0x97, 0x4a}, {0x97, 0x20}, {0x97, 0x15}, {0x97, 0x0b}, {0x8e, 0x40},
    {0x1f, 0x81}, {0xc0, 0x50}, {0xc1, 0x3c}, {0xc2, 0x01}, {0xc3, 0x01},
    {0x50, 0x89}, {0x88, 0x08}, {0x8d, 0x00}, {0x8e, 0x00}, {0x1c, 0x00},
    {0x1d, 0x00}, {0x1d, 0x02}, {0x1d, 0x00}, {0x1d, 0x01}, {0x1d, 0x2c},
    {0x1d, 0x00}, {0x1c, 0x0a}, {0x1d, 0x08}, {0x1d, 0x0e}, {0x34, 0x05},
    {0xe3, 0x04}, {0x89, 0x00}, {0x76, 0x00}, {0xe7, 0x2e}, {0x31, 0xf9},
    {0x25, 0x42}, {0x21, 0xf0}, {0xe5, 0x04},
};

constexpr RegisterWrite kSensorInit[] = {
    {0x12, 0x80}, {0x3d, 0x00}, {0x12, 0x01}, {0x11, 0x01}, {0x14, 0x40},
    {0x15, 0x00}, {0x63, 0xaa}, {0x64, 0x87}, {0x66, 0x00}, {0x67, 0x02},
    {0x17, 0x26}, {0x18, 0xa0}, {0x19, 0x07}, {0x1a, 0xf0}, {0x29, 0xa0},
    {0x2a, 0x00}, {0x2c, 0xf0}, {0x20, 0x10}, {0x4e, 0x0f}, {0x3e, 0xf3},
    {0x0d, 0x41}, {0x32, 0x00}, {0x13, 0xf0}, {0x22, 0x7f}, {0x23, 0x03},
    {0x24, 0x40}, {0x25, 0x30}, {0x26, 0xa1}, {0x2a, 0x00}, {0x2b, 0x00},
    {0x13, 0xf7}, {0x0c, 0xc0}, {0x11, 0x00}, {0x0d, 0x41}, {0x8e, 0x00},
};

constexpr RegisterWrite kBridgeVga[] = {
    {0x1c, 0x00}, {0x1d, 0x00}, {0x1d, 0x02}, {0x1d, 0x00}, {0x1d, 0x01},
    {0x1d, 0x2c}, {0x1d, 0x00}, {0xc0, 0x50}, {0xc1, 0x3c},
};

constexpr RegisterWrite kSensorVga[] = {
    {0x12, 0x01}, {0x17, 0x26}, {0x18, 0xa0}, {0x19, 0x07}, {0x1a, 0xf0},
    {0x29, 0xa0}, {0x2c, 0xf0}, {0x65, 0x20},
};

constexpr RegisterWrite kBridgeQvga[] = {
    {0x1c, 0x00}, {0x1d, 0x00}, {0x1d, 0x02}, {0x1d, 0x00}, {0x1d, 0x00},
    {0x1d, 0x4b}, {0x1d, 0x00}, {0xc0, 0x28}, {0xc1, 0x1e},
};

constexpr RegisterWrite kSensorQvga[] = {
    {0x12, 0x41}, {0x17, 0x3f}, {0x18, 0x50}, {0x19, 0x03}, {0x1a, 0x78},
    {0x29, 0x50}, {0x2c, 0x78}, {0x65, 0x2f},
};

constexpr RateSetting kVgaRates[] = {
    {75, 0x01, 0x81, 0x02}, {60, 0x00, 0x41, 0x04}, {50, 0x01, 0x41, 0x02},
    {40, 0x02, 0xc1, 0x04}, {30, 0x04, 0x81, 0x02}, {25, 0x00, 0x01, 0x02},
    {20, 0x04, 0x41, 0x02}, {15, 0x09, 0x81, 0x02}, {10, 0x09, 0x41, 0x02},
    {8, 0x02, 0x01, 0x02}, {5, 0x04, 0x01, 0x02}, {3, 0x06, 0x01, 0x02},
    {2, 0x09, 0x01, 0x02},
};

constexpr RateSetting kQvgaRates[] = {
    {187, 0x01, 0x81, 0x02}, {150, 0x00, 0x41, 0x04}, {137, 0x02, 0xc1, 0x02},
    {125, 0x01, 0x41, 0x02}, {100, 0x02, 0xc1, 0x04}, {90, 0x03, 0x81, 0x02},
    {75, 0x04, 0x81, 0x02}, {60, 0x04, 0xc1, 0x04}, {50, 0x04, 0x41, 0x02},
    {40, 0x06, 0x81, 0x03}, {37, 0x00, 0x01, 0x04}, {30, 0x04, 0x41, 0x04},
    {17, 0x18, 0xc1, 0x02}, {15, 0x18, 0x81, 0x02}, {12, 0x02, 0x01, 0x04},
    {10, 0x18, 0x41, 0x02}, {7, 0x04, 0x01, 0x04}, {5, 0x06, 0x01, 0x04},
    {3, 0x09, 0x01, 0x04}, {2, 0x18, 0x01, 0x02},
};

template <std::size_t N>
const RateSetting &selectRate(int requestedFps, const RateSetting (&rates)[N]) {
    for (const RateSetting &rate : rates) {
        if (requestedFps >= rate.fps) {
            return rate;
        }
    }
    return rates[N - 1];
}

template <std::size_t N, typename Writer>
bool writeSequence(const RegisterWrite (&sequence)[N], Writer write) {
    for (const RegisterWrite &entry : sequence) {
        if (!write(entry.address, entry.value)) {
            return false;
        }
    }
    return true;
}

std::uint8_t average2(std::uint8_t a, std::uint8_t b) {
    return static_cast<std::uint8_t>((static_cast<unsigned>(a) + b + 1) / 2);
}

std::uint8_t average4(std::uint8_t a, std::uint8_t b, std::uint8_t c, std::uint8_t d) {
    return static_cast<std::uint8_t>((static_cast<unsigned>(a) + b + c + d + 2) / 4);
}

std::uint8_t bayerAt(const std::vector<std::uint8_t> &frame, int width, int height, int x, int y) {
    const int safeX = std::clamp(x, 0, width - 1);
    const int safeY = std::clamp(y, 0, height - 1);
    return frame[static_cast<std::size_t>(safeY) * static_cast<std::size_t>(width) +
                 static_cast<std::size_t>(safeX)];
}

void writePixel(std::uint8_t *pixel, OutputFormat format, std::uint8_t red, std::uint8_t green, std::uint8_t blue) {
    if (format == OutputFormat::Rgb) {
        pixel[0] = red;
        pixel[1] = green;
        pixel[2] = blue;
        return;
    }

    pixel[0] = blue;
    pixel[1] = green;
    pixel[2] = red;
    if (format == OutputFormat::Bgra) {
        pixel[3] = 255;
    }
}

void convertGrbgToColour(const std::vector<std::uint8_t> &bayer,
                         int width,
                         int height,
                         OutputFormat format,
                         std::uint8_t *output) {
    const int bytesPerPixel = format == OutputFormat::Bgra ? 4 : 3;
    for (int y = 0; y < height; ++y) {
        const bool yAtEdge = y == 0 || y == height - 1;
        const std::uint8_t *previousRow = y > 0 ? bayer.data() + static_cast<std::size_t>(y - 1) * width : nullptr;
        const std::uint8_t *currentRow = bayer.data() + static_cast<std::size_t>(y) * width;
        const std::uint8_t *nextRow = y + 1 < height ? bayer.data() + static_cast<std::size_t>(y + 1) * width : nullptr;
        std::uint8_t *outputRow = output + static_cast<std::size_t>(y) * width * bytesPerPixel;

        for (int x = 0; x < width; ++x) {
            std::uint8_t red = 0;
            std::uint8_t green = 0;
            std::uint8_t blue = 0;
            const bool evenRow = (y % 2) == 0;
            const bool evenColumn = (x % 2) == 0;
            const bool atEdge = yAtEdge || x == 0 || x == width - 1;
            const std::uint8_t centre = currentRow[x];

            if (evenRow && evenColumn) {
                green = centre;
                red = atEdge ? average2(bayerAt(bayer, width, height, x - 1, y), bayerAt(bayer, width, height, x + 1, y))
                             : average2(currentRow[x - 1], currentRow[x + 1]);
                blue = atEdge ? average2(bayerAt(bayer, width, height, x, y - 1), bayerAt(bayer, width, height, x, y + 1))
                              : average2(previousRow[x], nextRow[x]);
            } else if (evenRow) {
                red = centre;
                green = atEdge ? average4(bayerAt(bayer, width, height, x - 1, y),
                                          bayerAt(bayer, width, height, x + 1, y),
                                          bayerAt(bayer, width, height, x, y - 1),
                                          bayerAt(bayer, width, height, x, y + 1))
                               : average4(currentRow[x - 1], currentRow[x + 1], previousRow[x], nextRow[x]);
                blue = atEdge ? average4(bayerAt(bayer, width, height, x - 1, y - 1),
                                         bayerAt(bayer, width, height, x + 1, y - 1),
                                         bayerAt(bayer, width, height, x - 1, y + 1),
                                         bayerAt(bayer, width, height, x + 1, y + 1))
                              : average4(previousRow[x - 1], previousRow[x + 1], nextRow[x - 1], nextRow[x + 1]);
            } else if (evenColumn) {
                blue = centre;
                green = atEdge ? average4(bayerAt(bayer, width, height, x - 1, y),
                                          bayerAt(bayer, width, height, x + 1, y),
                                          bayerAt(bayer, width, height, x, y - 1),
                                          bayerAt(bayer, width, height, x, y + 1))
                               : average4(currentRow[x - 1], currentRow[x + 1], previousRow[x], nextRow[x]);
                red = atEdge ? average4(bayerAt(bayer, width, height, x - 1, y - 1),
                                        bayerAt(bayer, width, height, x + 1, y - 1),
                                        bayerAt(bayer, width, height, x - 1, y + 1),
                                        bayerAt(bayer, width, height, x + 1, y + 1))
                             : average4(previousRow[x - 1], previousRow[x + 1], nextRow[x - 1], nextRow[x + 1]);
            } else {
                green = centre;
                red = atEdge ? average2(bayerAt(bayer, width, height, x, y - 1), bayerAt(bayer, width, height, x, y + 1))
                             : average2(previousRow[x], nextRow[x]);
                blue = atEdge ? average2(bayerAt(bayer, width, height, x - 1, y), bayerAt(bayer, width, height, x + 1, y))
                              : average2(currentRow[x - 1], currentRow[x + 1]);
            }

            writePixel(outputRow + static_cast<std::size_t>(x) * bytesPerPixel, format, red, green, blue);
        }
    }
}

std::string usbError(int code) {
    return libusb_error_name(code);
}

} // namespace

struct UsbEventPump {
    libusb_context *context = nullptr;
    std::mutex eventMutex;
    std::thread eventThread;
    std::atomic<bool> eventRunning{false};
    int eventUsers = 0;

    void retainEventThread() {
        std::lock_guard<std::mutex> lock(eventMutex);
        ++eventUsers;
        if (eventUsers != 1) {
            return;
        }

        eventRunning.store(true, std::memory_order_release);
        eventThread = std::thread([this]() {
            eventLoop();
        });
    }

    void releaseEventThread() {
        std::thread threadToJoin;
        {
            std::lock_guard<std::mutex> lock(eventMutex);
            if (eventUsers <= 0) {
                return;
            }

            --eventUsers;
            if (eventUsers != 0) {
                return;
            }

            eventRunning.store(false, std::memory_order_release);
            threadToJoin = std::move(eventThread);
        }

        if (threadToJoin.joinable()) {
            threadToJoin.join();
        }
    }

    void stopEventThread() {
        std::thread threadToJoin;
        {
            std::lock_guard<std::mutex> lock(eventMutex);
            eventUsers = 0;
            eventRunning.store(false, std::memory_order_release);
            threadToJoin = std::move(eventThread);
        }

        if (threadToJoin.joinable()) {
            threadToJoin.join();
        }
    }

    void eventLoop() {
        setCurrentThreadRealtimePriority();

        while (eventRunning.load(std::memory_order_acquire)) {
            timeval timeout{};
            timeout.tv_sec = 0;
            timeout.tv_usec = 50 * 1000;
            const int result = libusb_handle_events_timeout_completed(context, &timeout, nullptr);
            if (result == LIBUSB_ERROR_INTERRUPTED) {
                continue;
            }
        }
    }
};

struct UsbDriver::Impl {
    libusb_context *context = nullptr;
    std::vector<libusb_device *> devices;
    UsbEventPump events;
};

struct Camera {
    Camera(UsbEventPump &eventPump, libusb_device *selectedDevice) : events(eventPump), device(selectedDevice) {
        libusb_ref_device(device);
    }

    ~Camera() {
        stop();
        if (claimed) {
            libusb_release_interface(handle, kInterfaceNumber);
        }
        if (handle) {
            libusb_close(handle);
        }
        if (device) {
            libusb_unref_device(device);
        }
    }

    bool open(int requestedWidth, int requestedHeight, int requestedFps, OutputFormat requestedFormat, std::string &error) {
        width = (requestedWidth <= 320 && requestedHeight <= 240) ? 320 : 640;
        height = (width == 320) ? 240 : 480;
        fps = requestedFps;
        outputFormat = requestedFormat;
        frameBytes = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
        assemblyFrame.assign(frameBytes, 0);
        latestBayer.assign(frameBytes, 0);
        scratchBayer.assign(frameBytes, 0);

        int result = libusb_open(device, &handle);
        if (result != 0) {
            error = "opening PS Eye failed: " + usbError(result);
            return false;
        }

        libusb_set_auto_detach_kernel_driver(handle, 1);
        result = libusb_claim_interface(handle, kInterfaceNumber);
        if (result != 0) {
            error = "claiming PS Eye interface failed: " + usbError(result);
            return false;
        }
        claimed = true;

        bulkEndpoint = findBulkEndpoint();
        if (bulkEndpoint == 0) {
            error = "PS Eye bulk endpoint was not found";
            return false;
        }

        if (!configureDevice(error) || !start(error)) {
            return false;
        }

        return true;
    }

    bool readIdentifier(char *buffer, std::size_t bufferSize) const {
        if (!buffer || bufferSize == 0) {
            return false;
        }

        std::memset(buffer, 0, bufferSize);
        const int bus = libusb_get_bus_number(device);
        std::array<std::uint8_t, 8> ports{};
        const int portCount = libusb_get_port_numbers(device, ports.data(), static_cast<int>(ports.size()));

        std::string identifier = "b" + std::to_string(bus);
        for (int i = 0; i < portCount; ++i) {
            identifier += (i == 0) ? "_p" : ".";
            identifier += std::to_string(ports[static_cast<std::size_t>(i)]);
        }

        if (identifier.size() + 1 > bufferSize) {
            return false;
        }

        std::memcpy(buffer, identifier.c_str(), identifier.size() + 1);
        return true;
    }

    bool grab(std::uint8_t *output) {
        if (!output) {
            return false;
        }

        {
            std::unique_lock<std::mutex> lock(latestMutex);
            latestFrameReady.wait_for(lock, kFrameWaitTimeout, [this]() {
                return latestSequence != deliveredSequence || !readerRunning;
            });

            if (latestSequence == deliveredSequence) {
                return false;
            }

            scratchBayer = latestBayer;
            deliveredSequence = latestSequence;
        }

        if (outputFormat == OutputFormat::Bayer) {
            std::memcpy(output, scratchBayer.data(), scratchBayer.size());
            return true;
        }

        convertGrbgToColour(scratchBayer, width, height, outputFormat, output);
        return true;
    }

    bool setControl(Control control, int value) {
        switch (control) {
        case Control::AutoGain:
            autoGain = value > 0;
            return setAutoGain(autoGain);
        case Control::Gain:
            gain = std::clamp(value, 0, 63);
            return writeGain();
        case Control::AutoWhiteBalance:
            autoWhiteBalance = value > 0;
            return sensorWrite(0x63, autoWhiteBalance ? 0xe0 : 0xaa);
        case Control::Exposure:
            exposure = std::clamp(value, 0, 255);
            return sensorWrite(0x08, static_cast<std::uint8_t>(exposure >> 7)) &&
                   sensorWrite(0x10, static_cast<std::uint8_t>((exposure << 1) & 0xff));
        case Control::Sharpness:
            sharpness = std::clamp(value, 0, 63);
            return sensorWrite(0x91, static_cast<std::uint8_t>(sharpness)) &&
                   sensorWrite(0x8e, static_cast<std::uint8_t>(sharpness));
        case Control::Contrast:
            contrast = std::clamp(value, 0, 255);
            return sensorWrite(0x9c, static_cast<std::uint8_t>(contrast));
        case Control::Brightness:
            brightness = std::clamp(value, 0, 255);
            return sensorWrite(0x9b, static_cast<std::uint8_t>(brightness));
        case Control::Hue:
            hue = std::clamp(value, 0, 255);
            return sensorWrite(0x01, static_cast<std::uint8_t>(hue));
        case Control::RedBalance:
            redBalance = std::clamp(value, 0, 255);
            return sensorWrite(0x43, static_cast<std::uint8_t>(redBalance));
        case Control::BlueBalance:
            blueBalance = std::clamp(value, 0, 255);
            return sensorWrite(0x42, static_cast<std::uint8_t>(blueBalance));
        case Control::GreenBalance:
            greenBalance = std::clamp(value, 0, 255);
            return sensorWrite(0x44, static_cast<std::uint8_t>(greenBalance));
        case Control::HorizontalFlip:
            flipHorizontal = value > 0;
            return writeFlip();
        case Control::VerticalFlip:
            flipVertical = value > 0;
            return writeFlip();
        case Control::Led:
            led = value > 0;
            return setLed(led);
        }

        return false;
    }

private:
    std::uint8_t findBulkEndpoint() {
        libusb_config_descriptor *config = nullptr;
        if (libusb_get_active_config_descriptor(device, &config) != 0 || !config) {
            return 0;
        }

        std::uint8_t endpoint = 0;
        for (std::uint8_t interfaceIndex = 0; interfaceIndex < config->bNumInterfaces && endpoint == 0; ++interfaceIndex) {
            const libusb_interface &usbInterface = config->interface[interfaceIndex];
            for (int alternateIndex = 0; alternateIndex < usbInterface.num_altsetting && endpoint == 0; ++alternateIndex) {
                const libusb_interface_descriptor &descriptor = usbInterface.altsetting[alternateIndex];
                if (descriptor.bInterfaceNumber != kInterfaceNumber) {
                    continue;
                }

                for (std::uint8_t i = 0; i < descriptor.bNumEndpoints; ++i) {
                    const libusb_endpoint_descriptor &candidate = descriptor.endpoint[i];
                    const bool isBulk = (candidate.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) == LIBUSB_TRANSFER_TYPE_BULK;
                    const bool isInput = (candidate.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) == LIBUSB_ENDPOINT_IN;
                    if (isBulk && isInput && candidate.wMaxPacketSize > 0) {
                        endpoint = candidate.bEndpointAddress;
                        break;
                    }
                }
            }
        }

        libusb_free_config_descriptor(config);
        return endpoint;
    }

    bool configureDevice(std::string &error) {
        if (!bridgeWrite(0xe7, 0x3a) || !bridgeWrite(0xe0, 0x08)) {
            error = "resetting PS Eye bridge failed";
            return false;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (!bridgeWrite(kBridgeSensorAddress, kSensorAddress) || !sensorWrite(0x12, 0x80)) {
            error = "resetting PS Eye sensor failed";
            return false;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const std::uint16_t sensorId = static_cast<std::uint16_t>((sensorRead(0x0a) << 8) | sensorRead(0x0b));
        if (sensorId == 0 || sensorId == 0xffff) {
            error = "PS Eye sensor did not respond";
            return false;
        }

        const bool configured =
            writeSequence(kBridgeInit, [this](std::uint16_t address, std::uint8_t value) {
                return bridgeWrite(address, value);
            }) &&
            setLed(true) &&
            writeSequence(kSensorInit, [this](std::uint16_t address, std::uint8_t value) {
                return sensorWrite(static_cast<std::uint8_t>(address), value);
            }) &&
            bridgeWrite(0xe0, 0x09) &&
            setLed(false);

        if (!configured) {
            error = "configuring PS Eye bridge and sensor failed";
        }
        return configured;
    }

    bool start(std::string &error) {
        const bool lowResolution = width == 320;
        const bool modeReady = lowResolution
                                   ? writeSequence(kBridgeQvga, [this](std::uint16_t address, std::uint8_t value) {
                                         return bridgeWrite(address, value);
                                     }) &&
                                         writeSequence(kSensorQvga, [this](std::uint16_t address, std::uint8_t value) {
                                             return sensorWrite(static_cast<std::uint8_t>(address), value);
                                         })
                                   : writeSequence(kBridgeVga, [this](std::uint16_t address, std::uint8_t value) {
                                         return bridgeWrite(address, value);
                                     }) &&
                                         writeSequence(kSensorVga, [this](std::uint16_t address, std::uint8_t value) {
                                             return sensorWrite(static_cast<std::uint8_t>(address), value);
                                         });

        if (!modeReady || !writeFrameRate()) {
            error = "setting PS Eye video mode failed";
            return false;
        }

        setControl(Control::AutoGain, autoGain ? 1 : 0);
        setControl(Control::AutoWhiteBalance, autoWhiteBalance ? 1 : 0);
        setControl(Control::Gain, gain);
        setControl(Control::Hue, hue);
        setControl(Control::Exposure, exposure);
        setControl(Control::Brightness, brightness);
        setControl(Control::Contrast, contrast);
        setControl(Control::Sharpness, sharpness);
        setControl(Control::RedBalance, redBalance);
        setControl(Control::BlueBalance, blueBalance);
        setControl(Control::GreenBalance, greenBalance);
        writeFlip();
        setLed(led);

        if (!bridgeWrite(0xe0, 0x00)) {
            error = "starting PS Eye stream failed";
            return false;
        }

        libusb_clear_halt(handle, bulkEndpoint);
        captureActivity = std::make_unique<CaptureActivity>();
        streaming = true;
        readerRunning = true;
        events.retainEventThread();
        eventThreadHeld = true;

        if (!startTransfers(error)) {
            readerRunning = false;
            stopTransfers();
            events.releaseEventThread();
            eventThreadHeld = false;
            bridgeWrite(0xe0, 0x09);
            setLed(false);
            streaming = false;
            captureActivity.reset();
            return false;
        }

        return true;
    }

    void stop() {
        readerRunning = false;
        stopTransfers();
        latestFrameReady.notify_all();

        if (eventThreadHeld) {
            events.releaseEventThread();
            eventThreadHeld = false;
        }

        if (streaming) {
            bridgeWrite(0xe0, 0x09);
            setLed(false);
            streaming = false;
        }
        captureActivity.reset();
    }

    bool bridgeWrite(std::uint16_t address, std::uint8_t value) {
        std::uint8_t payload = value;
        const int result = libusb_control_transfer(handle,
                                                   LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR |
                                                       LIBUSB_RECIPIENT_DEVICE,
                                                   0x01,
                                                   0x00,
                                                   address,
                                                   &payload,
                                                   1,
                                                   kControlTimeoutMs);
        return result == 1;
    }

    std::uint8_t bridgeRead(std::uint16_t address) {
        std::uint8_t payload = 0;
        const int result = libusb_control_transfer(handle,
                                                   LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR |
                                                       LIBUSB_RECIPIENT_DEVICE,
                                                   0x01,
                                                   0x00,
                                                   address,
                                                   &payload,
                                                   1,
                                                   kControlTimeoutMs);
        return result == 1 ? payload : 0;
    }

    bool sensorReady() {
        for (int attempt = 0; attempt < 5; ++attempt) {
            const std::uint8_t status = bridgeRead(kBridgeSensorStatus);
            if (status == 0x00) {
                return true;
            }
            if (status == 0x04) {
                return false;
            }
        }
        return false;
    }

    bool sensorWrite(std::uint8_t address, std::uint8_t value) {
        return bridgeWrite(kBridgeSensorSubAddress, address) &&
               bridgeWrite(kBridgeSensorWrite, value) &&
               bridgeWrite(kBridgeSensorOperation, kSensorWrite) &&
               sensorReady();
    }

    std::uint8_t sensorRead(std::uint8_t address) {
        if (!bridgeWrite(kBridgeSensorSubAddress, address) ||
            !bridgeWrite(kBridgeSensorOperation, kSensorReadAddress) ||
            !sensorReady() ||
            !bridgeWrite(kBridgeSensorOperation, kSensorReadValue) ||
            !sensorReady()) {
            return 0;
        }
        return bridgeRead(kBridgeSensorRead);
    }

    bool setLed(bool enabled) {
        std::uint8_t direction = bridgeRead(0x21);
        direction |= 0x80;
        if (!bridgeWrite(0x21, direction)) {
            return false;
        }

        std::uint8_t output = bridgeRead(0x23);
        output = enabled ? static_cast<std::uint8_t>(output | 0x80) : static_cast<std::uint8_t>(output & ~0x80);
        if (!bridgeWrite(0x23, output)) {
            return false;
        }

        if (!enabled) {
            direction = bridgeRead(0x21);
            direction &= static_cast<std::uint8_t>(~0x80);
            return bridgeWrite(0x21, direction);
        }

        return true;
    }

    bool setAutoGain(bool enabled) {
        if (enabled) {
            const std::uint8_t control = sensorRead(0x64);
            return sensorWrite(0x13, 0xf7) &&
                   sensorWrite(0x64, static_cast<std::uint8_t>(control | 0x03));
        }

        const std::uint8_t control = sensorRead(0x64);
        return sensorWrite(0x13, 0xf0) &&
               sensorWrite(0x64, static_cast<std::uint8_t>(control & 0xfc)) &&
               writeGain() &&
               setControl(Control::Exposure, exposure);
    }

    bool writeGain() {
        const std::uint8_t base = static_cast<std::uint8_t>(gain & 0x0f);
        std::uint8_t encoded = base;
        switch ((gain >> 4) & 0x03) {
        case 1:
            encoded = static_cast<std::uint8_t>(base | 0x30);
            break;
        case 2:
            encoded = static_cast<std::uint8_t>(base | 0x70);
            break;
        case 3:
            encoded = static_cast<std::uint8_t>(base | 0xf0);
            break;
        default:
            break;
        }

        return sensorWrite(0x00, encoded);
    }

    bool writeFlip() {
        std::uint8_t value = sensorRead(0x0c);
        value &= static_cast<std::uint8_t>(~0xc0);
        if (!flipHorizontal) {
            value |= 0x40;
        }
        if (!flipVertical) {
            value |= 0x80;
        }
        return sensorWrite(0x0c, value);
    }

    bool writeFrameRate() {
        const RateSetting &rate = width == 320 ? selectRate(fps, kQvgaRates) : selectRate(fps, kVgaRates);
        return sensorWrite(0x11, rate.clock) &&
               sensorWrite(0x0d, rate.common) &&
               bridgeWrite(0xe5, rate.bridge);
    }

    bool startTransfers(std::string &error) {
        transferStorage.assign(static_cast<std::size_t>(kBulkTransferSize) *
                                   static_cast<std::size_t>(kAsyncTransferCount),
                               0);
        assemblyFrame.assign(frameBytes, 0);
        resetAssembly();

        {
            std::lock_guard<std::mutex> lock(transferMutex);
            transfers.fill(nullptr);
            activeTransfers = 0;
        }

        for (std::size_t i = 0; i < transfers.size(); ++i) {
            libusb_transfer *transfer = libusb_alloc_transfer(0);
            if (!transfer) {
                error = "allocating PS Eye USB transfer failed";
                return false;
            }

            auto *buffer = reinterpret_cast<unsigned char *>(transferStorage.data() +
                                                             i * static_cast<std::size_t>(kBulkTransferSize));
            libusb_fill_bulk_transfer(transfer,
                                      handle,
                                      bulkEndpoint,
                                      buffer,
                                      kBulkTransferSize,
                                      &Camera::transferCallback,
                                      this,
                                      0);

            {
                std::lock_guard<std::mutex> lock(transferMutex);
                transfers[i] = transfer;
                ++activeTransfers;
            }

            const int result = libusb_submit_transfer(transfer);
            if (result != 0) {
                {
                    std::lock_guard<std::mutex> lock(transferMutex);
                    if (transfers[i] == transfer) {
                        transfers[i] = nullptr;
                        --activeTransfers;
                    }
                }
                libusb_free_transfer(transfer);
                error = "starting PS Eye USB transfer failed: " + usbError(result);
                return false;
            }
        }

        return true;
    }

    void stopTransfers() {
        std::unique_lock<std::mutex> lock(transferMutex);
        for (libusb_transfer *transfer : transfers) {
            if (transfer) {
                libusb_cancel_transfer(transfer);
            }
        }

        transferStopped.wait(lock, [this]() {
            return activeTransfers == 0;
        });
        transfers.fill(nullptr);
        transferStorage.clear();
    }

    static void LIBUSB_CALL transferCallback(libusb_transfer *transfer) {
        auto *camera = static_cast<Camera *>(transfer->user_data);
        if (!camera) {
            libusb_free_transfer(transfer);
            return;
        }

        if (camera->readerRunning.load(std::memory_order_acquire) &&
            transfer->status == LIBUSB_TRANSFER_COMPLETED &&
            transfer->actual_length > 0) {
            camera->scanTransfer(transfer->buffer, transfer->actual_length);

            if (camera->readerRunning.load(std::memory_order_acquire)) {
                const int result = libusb_submit_transfer(transfer);
                if (result == 0) {
                    return;
                }
            }
        }

        camera->finishTransfer(transfer);
    }

    void finishTransfer(libusb_transfer *transfer) {
        bool notify = false;
        {
            std::lock_guard<std::mutex> lock(transferMutex);
            for (libusb_transfer *&active : transfers) {
                if (active == transfer) {
                    active = nullptr;
                    if (activeTransfers > 0) {
                        --activeTransfers;
                    }
                    notify = activeTransfers == 0;
                    break;
                }
            }
        }

        libusb_free_transfer(transfer);
        if (notify) {
            transferStopped.notify_all();
        }
    }

    void scanTransfer(const unsigned char *data, int length) {
        int offset = 0;
        while (readerRunning.load(std::memory_order_acquire) && offset < length) {
            const int chunkLength = std::min(kBulkPayloadSize, length - offset);
            const std::uint8_t *chunk = data + offset;
            offset += chunkLength;

            if (chunkLength < kUvcHeaderLength || chunk[0] != kUvcHeaderLength ||
                (chunk[1] & kUvcHeaderError) != 0 || (chunk[1] & kUvcHeaderPts) == 0) {
                resetAssembly();
                continue;
            }

            const std::uint32_t pts = static_cast<std::uint32_t>(chunk[2]) |
                                      (static_cast<std::uint32_t>(chunk[3]) << 8) |
                                      (static_cast<std::uint32_t>(chunk[4]) << 16) |
                                      (static_cast<std::uint32_t>(chunk[5]) << 24);
            const int fid = (chunk[1] & kUvcHeaderFid) ? 1 : 0;
            const auto *payload = chunk + kUvcHeaderLength;
            const std::size_t payloadLength = static_cast<std::size_t>(chunkLength - kUvcHeaderLength);

            if (!assembling || pts != assemblyPts || fid != assemblyFid) {
                beginAssembly(pts, fid);
            }

            if (!appendPayload(payload, payloadLength)) {
                continue;
            }

            if ((chunk[1] & kUvcHeaderEof) != 0) {
                if (assembling && assemblyUsed == assemblyFrame.size()) {
                    publishFrame();
                }
                resetAssembly();
            }
        }
    }

    void beginAssembly(std::uint32_t pts, int fid) {
        assemblyPts = pts;
        assemblyFid = fid;
        assemblyUsed = 0;
        assembling = true;
    }

    bool appendPayload(const std::uint8_t *payload, std::size_t payloadLength) {
        if (!assembling || assemblyUsed + payloadLength > assemblyFrame.size()) {
            resetAssembly();
            return false;
        }

        if (payloadLength > 0) {
            std::memcpy(assemblyFrame.data() + assemblyUsed, payload, payloadLength);
            assemblyUsed += payloadLength;
        }
        return true;
    }

    void resetAssembly() {
        assembling = false;
        assemblyUsed = 0;
        assemblyPts = 0;
        assemblyFid = -1;
    }

    void publishFrame() {
        {
            std::lock_guard<std::mutex> lock(latestMutex);
            latestBayer = assemblyFrame;
            ++latestSequence;
        }
        latestFrameReady.notify_one();
    }

    UsbEventPump &events;
    libusb_device *device = nullptr;
    libusb_device_handle *handle = nullptr;
    bool claimed = false;
    bool streaming = false;
    std::uint8_t bulkEndpoint = 0;

    int width = 640;
    int height = 480;
    int fps = 60;
    std::size_t frameBytes = 640 * 480;
    OutputFormat outputFormat = OutputFormat::Bgr;
    std::vector<std::uint8_t> assemblyFrame;
    std::vector<std::uint8_t> latestBayer;
    std::vector<std::uint8_t> scratchBayer;
    std::vector<std::uint8_t> transferStorage;
    std::mutex latestMutex;
    std::condition_variable latestFrameReady;
    std::mutex transferMutex;
    std::condition_variable transferStopped;
    std::array<libusb_transfer *, kAsyncTransferCount> transfers{};
    std::atomic<bool> readerRunning{false};
    int activeTransfers = 0;
    bool eventThreadHeld = false;
    bool assembling = false;
    std::uint32_t assemblyPts = 0;
    int assemblyFid = -1;
    std::size_t assemblyUsed = 0;
    std::unique_ptr<CaptureActivity> captureActivity;
    std::uint64_t latestSequence = 0;
    std::uint64_t deliveredSequence = 0;

    bool autoGain = false;
    int gain = 20;
    bool autoWhiteBalance = false;
    int exposure = 120;
    int sharpness = 0;
    int contrast = 37;
    int brightness = 20;
    int hue = 143;
    int redBalance = 128;
    int blueBalance = 128;
    int greenBalance = 128;
    bool flipHorizontal = false;
    bool flipVertical = false;
    bool led = true;
};

UsbDriver::UsbDriver() : impl_(std::make_unique<Impl>()) {}

UsbDriver::~UsbDriver() {
    shutdown();
}

bool UsbDriver::load() {
    if (impl_->context) {
        return true;
    }

    const int result = libusb_init(&impl_->context);
    if (result != 0) {
        lastError_ = "libusb initialisation failed: " + usbError(result);
        impl_->context = nullptr;
        impl_->events.context = nullptr;
        return false;
    }

    impl_->events.context = impl_->context;
    lastError_.clear();
    return true;
}

const char *UsbDriver::lastError() const {
    return lastError_.empty() ? "no driver error" : lastError_.c_str();
}

void UsbDriver::initialise() {
    if (!load()) {
        return;
    }

    for (libusb_device *device : impl_->devices) {
        libusb_unref_device(device);
    }
    impl_->devices.clear();

    libusb_device **list = nullptr;
    const ssize_t count = libusb_get_device_list(impl_->context, &list);
    if (count < 0) {
        lastError_ = "listing USB devices failed: " + usbError(static_cast<int>(count));
        return;
    }

    for (ssize_t i = 0; i < count; ++i) {
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(list[i], &descriptor) != 0) {
            continue;
        }

        if (descriptor.idVendor == kVendorId && descriptor.idProduct == kProductId) {
            libusb_ref_device(list[i]);
            impl_->devices.push_back(list[i]);
        }
    }

    libusb_free_device_list(list, 1);
    lastError_.clear();
}

void UsbDriver::shutdown() {
    if (!impl_) {
        return;
    }

    impl_->events.stopEventThread();

    for (libusb_device *device : impl_->devices) {
        libusb_unref_device(device);
    }
    impl_->devices.clear();

    if (impl_->context) {
        libusb_exit(impl_->context);
        impl_->context = nullptr;
        impl_->events.context = nullptr;
    }
}

int UsbDriver::countConnected() {
    if (!load()) {
        return 0;
    }
    return static_cast<int>(impl_->devices.size());
}

CameraHandle UsbDriver::open(int deviceIndex, int width, int height, int fps, OutputFormat format) {
    if (!load()) {
        return nullptr;
    }
    if (deviceIndex < 0 || static_cast<std::size_t>(deviceIndex) >= impl_->devices.size()) {
        lastError_ = "PS Eye device index is out of range";
        return nullptr;
    }

    auto camera = std::make_unique<Camera>(impl_->events, impl_->devices[static_cast<std::size_t>(deviceIndex)]);
    std::string error;
    if (!camera->open(width, height, fps, format, error)) {
        lastError_ = error;
        return nullptr;
    }

    lastError_.clear();
    return camera.release();
}

void UsbDriver::close(CameraHandle camera) {
    delete static_cast<Camera *>(camera);
}

bool UsbDriver::readIdentifier(CameraHandle camera, char *buffer, std::size_t bufferSize) {
    auto *instance = static_cast<Camera *>(camera);
    return instance && instance->readIdentifier(buffer, bufferSize);
}

bool UsbDriver::grabFrame(CameraHandle camera, std::uint8_t *frame) {
    auto *instance = static_cast<Camera *>(camera);
    return instance && instance->grab(frame);
}

bool UsbDriver::setControl(CameraHandle camera, Control control, int value) {
    auto *instance = static_cast<Camera *>(camera);
    return instance && instance->setControl(control, value);
}

} // namespace pseye
