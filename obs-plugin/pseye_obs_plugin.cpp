#include "pseye_backend.h"
#include "pseye_macos.h"

#include <obs-module.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

OBS_DECLARE_MODULE()
OBS_MODULE_AUTHOR("Thomas Tkatchenko")

namespace {

constexpr const char *kSourceId = "pseye_source";
constexpr const char *kDeviceIndex = "device_index";
constexpr const char *kWidth = "width";
constexpr const char *kHeight = "height";
constexpr const char *kFps = "fps";
constexpr const char *kDiscardFrames = "discard_frames";
constexpr const char *kHFlip = "hflip";
constexpr const char *kVFlip = "vflip";
constexpr const char *kAutoGain = "auto_gain";
constexpr const char *kGain = "gain";
constexpr const char *kAutoWhiteBalance = "auto_white_balance";
constexpr const char *kExposure = "exposure";
constexpr const char *kSharpness = "sharpness";
constexpr const char *kContrast = "contrast";
constexpr const char *kBrightness = "brightness";
constexpr const char *kHue = "hue";
constexpr const char *kWarmth = "warmth";
constexpr const char *kRedBalance = "red_balance";
constexpr const char *kBlueBalance = "blue_balance";
constexpr const char *kGreenBalance = "green_balance";
constexpr const char *kLed = "led";
constexpr int kDefaultSensorHue = 143;
constexpr int kDefaultWarmth = 255 - kDefaultSensorHue;
constexpr int kVgaFrameRates[] = {75, 60, 50, 40, 30, 25, 20, 15, 10, 8, 5, 3, 2};
constexpr int kQvgaFrameRates[] = {187, 150, 137, 125, 100, 90, 75, 60, 50, 40, 37, 30, 17, 15, 12, 10, 7, 5, 3, 2};

int clampInt(long long value, int minValue, int maxValue) {
    return static_cast<int>(std::clamp(value, static_cast<long long>(minValue), static_cast<long long>(maxValue)));
}

bool isQvgaMode(int width, int height) {
    return width <= 320 && height <= 240;
}

template <size_t N>
int closestStableFrameRate(int requestedFps, const int (&rates)[N]) {
    for (const int rate : rates) {
        if (requestedFps >= rate) {
            return rate;
        }
    }
    return rates[N - 1];
}

int closestStableFrameRate(long long requestedFps, int width, int height) {
    const int fps = clampInt(requestedFps, 1, 187);
    if (isQvgaMode(width, height)) {
        return closestStableFrameRate(fps, kQvgaFrameRates);
    }
    return closestStableFrameRate(fps, kVgaFrameRates);
}

template <size_t N>
void addFrameRateOptions(obs_property_t *property, const int (&rates)[N]) {
    for (const int rate : rates) {
        char label[16] = {};
        std::snprintf(label, sizeof(label), "%d fps", rate);
        obs_property_list_add_int(property, label, rate);
    }
}

void rebuildFrameRateOptions(obs_property_t *property, int width, int height) {
    obs_property_list_clear(property);
    if (isQvgaMode(width, height)) {
        addFrameRateOptions(property, kQvgaFrameRates);
        return;
    }
    addFrameRateOptions(property, kVgaFrameRates);
}

int readWarmth(obs_data_t *settings) {
    if (obs_data_has_user_value(settings, kWarmth)) {
        return clampInt(obs_data_get_int(settings, kWarmth), 0, 255);
    }

    if (obs_data_has_user_value(settings, kHue)) {
        return 255 - clampInt(obs_data_get_int(settings, kHue), 0, 255);
    }

    if (obs_data_has_default_value(settings, kWarmth)) {
        return clampInt(obs_data_get_int(settings, kWarmth), 0, 255);
    }

    return kDefaultWarmth;
}

uint64_t nowNs() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

struct PSEyeSettings {
    int deviceIndex = 0;
    int width = 640;
    int height = 480;
    int fps = 60;
    int discardFrames = 5;
    bool hflip = false;
    bool vflip = false;
    bool autoGain = false;
    int gain = 20;
    bool autoWhiteBalance = false;
    int exposure = 120;
    int sharpness = 0;
    int contrast = 37;
    int brightness = 20;
    int warmth = kDefaultWarmth;
    int redBalance = 128;
    int blueBalance = 128;
    int greenBalance = 128;
    bool led = true;
};

struct PSEyeSource {
    obs_source_t *source = nullptr;
    pseye::UsbDriver driver;
    pseye::CameraHandle camera = nullptr;
    std::thread captureThread;
    std::atomic<bool> running{false};
    std::mutex cameraMutex;
    PSEyeSettings settings;
};

PSEyeSettings readSettings(obs_data_t *settings) {
    PSEyeSettings values;
    values.deviceIndex = clampInt(obs_data_get_int(settings, kDeviceIndex), 0, 16);
    values.width = clampInt(obs_data_get_int(settings, kWidth), 160, 1280);
    values.height = clampInt(obs_data_get_int(settings, kHeight), 120, 960);
    values.fps = closestStableFrameRate(obs_data_get_int(settings, kFps), values.width, values.height);
    values.discardFrames = clampInt(obs_data_get_int(settings, kDiscardFrames), 0, 120);
    values.hflip = obs_data_get_bool(settings, kHFlip);
    values.vflip = obs_data_get_bool(settings, kVFlip);
    values.autoGain = obs_data_get_bool(settings, kAutoGain);
    values.gain = clampInt(obs_data_get_int(settings, kGain), 0, 63);
    values.autoWhiteBalance = obs_data_get_bool(settings, kAutoWhiteBalance);
    values.exposure = clampInt(obs_data_get_int(settings, kExposure), 0, 255);
    values.sharpness = clampInt(obs_data_get_int(settings, kSharpness), 0, 63);
    values.contrast = clampInt(obs_data_get_int(settings, kContrast), 0, 255);
    values.brightness = clampInt(obs_data_get_int(settings, kBrightness), 0, 255);
    values.warmth = readWarmth(settings);
    values.redBalance = clampInt(obs_data_get_int(settings, kRedBalance), 0, 255);
    values.blueBalance = clampInt(obs_data_get_int(settings, kBlueBalance), 0, 255);
    values.greenBalance = clampInt(obs_data_get_int(settings, kGreenBalance), 0, 255);
    values.led = obs_data_get_bool(settings, kLed);
    return values;
}

bool captureSettingsEqual(const PSEyeSettings &left, const PSEyeSettings &right) {
    return left.deviceIndex == right.deviceIndex &&
           left.width == right.width &&
           left.height == right.height &&
           left.fps == right.fps &&
           left.discardFrames == right.discardFrames;
}

bool hardwareSettingsEqual(const PSEyeSettings &left, const PSEyeSettings &right) {
    return left.autoGain == right.autoGain &&
           left.gain == right.gain &&
           left.autoWhiteBalance == right.autoWhiteBalance &&
           left.exposure == right.exposure &&
           left.sharpness == right.sharpness &&
           left.contrast == right.contrast &&
           left.brightness == right.brightness &&
           left.warmth == right.warmth &&
           left.redBalance == right.redBalance &&
           left.blueBalance == right.blueBalance &&
           left.greenBalance == right.greenBalance &&
           left.hflip == right.hflip &&
           left.vflip == right.vflip &&
           left.led == right.led;
}

void setCameraParameter(pseye::UsbDriver &driver,
                        pseye::CameraHandle camera,
                        pseye::Control control,
                        int value,
                        const char *name) {
    if (!driver.setControl(camera, control, value)) {
        blog(LOG_WARNING, "[pseye] failed to set %s", name);
    }
}

void applyHardwareSettings(pseye::UsbDriver &driver, pseye::CameraHandle camera, const PSEyeSettings &settings) {
    if (!camera) {
        return;
    }

    setCameraParameter(driver, camera, pseye::Control::Gain, settings.gain, kGain);
    setCameraParameter(driver, camera, pseye::Control::Exposure, settings.exposure, kExposure);
    setCameraParameter(driver, camera, pseye::Control::Sharpness, settings.sharpness, kSharpness);
    setCameraParameter(driver, camera, pseye::Control::Contrast, settings.contrast, kContrast);
    setCameraParameter(driver, camera, pseye::Control::Brightness, settings.brightness, kBrightness);
    setCameraParameter(driver, camera, pseye::Control::Hue, 255 - settings.warmth, kWarmth);
    setCameraParameter(driver, camera, pseye::Control::RedBalance, settings.redBalance, kRedBalance);
    setCameraParameter(driver, camera, pseye::Control::BlueBalance, settings.blueBalance, kBlueBalance);
    setCameraParameter(driver, camera, pseye::Control::GreenBalance, settings.greenBalance, kGreenBalance);
    setCameraParameter(driver, camera, pseye::Control::HorizontalFlip, settings.hflip ? 1 : 0, kHFlip);
    setCameraParameter(driver, camera, pseye::Control::VerticalFlip, settings.vflip ? 1 : 0, kVFlip);
    setCameraParameter(driver, camera, pseye::Control::Led, settings.led ? 1 : 0, kLed);
    setCameraParameter(driver, camera, pseye::Control::AutoWhiteBalance, settings.autoWhiteBalance ? 1 : 0, kAutoWhiteBalance);
    setCameraParameter(driver, camera, pseye::Control::AutoGain, settings.autoGain ? 1 : 0, kAutoGain);
}

void applyHardwareSettingsToOpenCamera(PSEyeSource *context, const PSEyeSettings &settings) {
    std::lock_guard<std::mutex> lock(context->cameraMutex);
    applyHardwareSettings(context->driver, context->camera, settings);
}

void stopCapture(PSEyeSource *context) {
    if (!context) {
        return;
    }

    context->running = false;
    if (context->captureThread.joinable()) {
        context->captureThread.join();
    }

    std::lock_guard<std::mutex> lock(context->cameraMutex);
    if (context->camera) {
        context->driver.close(context->camera);
        context->camera = nullptr;
    }
    context->driver.shutdown();
}

void startCapture(PSEyeSource *context) {
    const PSEyeSettings settings = context->settings;

    if (!context->driver.load()) {
        blog(LOG_ERROR, "[pseye] PS Eye driver not available: %s", context->driver.lastError());
        return;
    }

    context->driver.initialise();
    const int deviceCount = context->driver.countConnected();
    blog(LOG_INFO, "[pseye] detected %d PS Eye device(s)", deviceCount);

    if (deviceCount <= settings.deviceIndex) {
        blog(LOG_ERROR, "[pseye] no PS Eye device at index %d", settings.deviceIndex);
        context->driver.shutdown();
        return;
    }

    {
        std::lock_guard<std::mutex> lock(context->cameraMutex);
        context->camera = context->driver.open(settings.deviceIndex,
                                               settings.width,
                                               settings.height,
                                               settings.fps,
                                               pseye::OutputFormat::Bgra);
        if (!context->camera) {
            blog(LOG_ERROR,
                 "[pseye] failed to open PS Eye at %dx%d@%d: %s",
                 settings.width,
                 settings.height,
                 settings.fps,
                 context->driver.lastError());
            context->driver.shutdown();
            return;
        }

        applyHardwareSettings(context->driver, context->camera, settings);

        char identifier[256] = {};
        if (context->driver.readIdentifier(context->camera, identifier, sizeof(identifier))) {
            blog(LOG_INFO, "[pseye] opened camera USB path %s", identifier);
        }
    }

    context->running = true;
    context->captureThread = std::thread([context, settings]() {
        pseye::setCurrentThreadRealtimePriority();

        const size_t pixelCount = static_cast<size_t>(settings.width) * static_cast<size_t>(settings.height);
        std::vector<uint8_t> bgra(pixelCount * 4);

        for (int i = 0; i < settings.discardFrames && context->running; ++i) {
            std::lock_guard<std::mutex> lock(context->cameraMutex);
            if (context->camera) {
                context->driver.grabFrame(context->camera, bgra.data());
            }
        }

        while (context->running) {
            {
                std::lock_guard<std::mutex> lock(context->cameraMutex);
                if (!context->camera) {
                    break;
                }
                if (!context->driver.grabFrame(context->camera, bgra.data())) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }
            }

            obs_source_frame frame = {};
            frame.data[0] = bgra.data();
            frame.linesize[0] = static_cast<uint32_t>(settings.width * 4);
            frame.width = static_cast<uint32_t>(settings.width);
            frame.height = static_cast<uint32_t>(settings.height);
            frame.timestamp = nowNs();
            frame.format = VIDEO_FORMAT_BGRA;
            frame.full_range = true;

            obs_source_output_video(context->source, &frame);
        }

        obs_source_output_video(context->source, nullptr);
    });
}

const char *pseyeGetName(void *) {
    return "PS Eye Camera";
}

void pseyeGetDefaults(obs_data_t *settings) {
    obs_data_set_default_int(settings, kDeviceIndex, 0);
    obs_data_set_default_int(settings, kWidth, 640);
    obs_data_set_default_int(settings, kHeight, 480);
    obs_data_set_default_int(settings, kFps, 60);
    obs_data_set_default_int(settings, kDiscardFrames, 5);
    obs_data_set_default_bool(settings, kHFlip, false);
    obs_data_set_default_bool(settings, kVFlip, false);
    obs_data_set_default_bool(settings, kAutoGain, false);
    obs_data_set_default_int(settings, kGain, 20);
    obs_data_set_default_bool(settings, kAutoWhiteBalance, false);
    obs_data_set_default_int(settings, kExposure, 120);
    obs_data_set_default_int(settings, kSharpness, 0);
    obs_data_set_default_int(settings, kContrast, 37);
    obs_data_set_default_int(settings, kBrightness, 20);
    obs_data_set_default_int(settings, kWarmth, kDefaultWarmth);
    obs_data_set_default_int(settings, kRedBalance, 128);
    obs_data_set_default_int(settings, kBlueBalance, 128);
    obs_data_set_default_int(settings, kGreenBalance, 128);
    obs_data_set_default_bool(settings, kLed, true);
}

bool captureSizeChanged(obs_properties_t *props, obs_property_t *, obs_data_t *settings) {
    obs_property_t *frameRate = obs_properties_get(props, kFps);
    if (!frameRate) {
        return false;
    }

    const int width = clampInt(obs_data_get_int(settings, kWidth), 160, 1280);
    const int height = clampInt(obs_data_get_int(settings, kHeight), 120, 960);
    const int fps = closestStableFrameRate(obs_data_get_int(settings, kFps), width, height);

    rebuildFrameRateOptions(frameRate, width, height);
    obs_data_set_int(settings, kFps, fps);
    return true;
}

obs_properties_t *pseyeGetProperties(void *data) {
    obs_properties_t *props = obs_properties_create();
    const auto *context = static_cast<const PSEyeSource *>(data);
    const int width = context ? context->settings.width : 640;
    const int height = context ? context->settings.height : 480;

    obs_properties_t *capture = obs_properties_create();
    obs_properties_add_int(capture, kDeviceIndex, "Device index", 0, 16, 1);
    obs_property_t *widthProperty = obs_properties_add_int(capture, kWidth, "Width", 160, 1280, 1);
    obs_property_t *heightProperty = obs_properties_add_int(capture, kHeight, "Height", 120, 960, 1);
    obs_property_t *frameRate = obs_properties_add_list(capture, kFps, "Frame rate", OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT);
    rebuildFrameRateOptions(frameRate, width, height);
    obs_property_set_modified_callback(widthProperty, captureSizeChanged);
    obs_property_set_modified_callback(heightProperty, captureSizeChanged);
    obs_properties_add_int(capture, kDiscardFrames, "Discard warm-up frames", 0, 120, 1);
    obs_properties_add_group(props, "capture_settings", "Capture", OBS_GROUP_NORMAL, capture);

    obs_properties_t *image = obs_properties_create();
    obs_properties_add_bool(image, kAutoGain, "Auto exposure/gain");
    obs_properties_add_int_slider(image, kGain, "Gain", 0, 63, 1);
    obs_properties_add_int_slider(image, kExposure, "Exposure", 0, 255, 1);
    obs_properties_add_bool(image, kAutoWhiteBalance, "Auto white balance");
    obs_properties_add_int_slider(image, kRedBalance, "Red balance", 0, 255, 1);
    obs_properties_add_int_slider(image, kGreenBalance, "Green balance", 0, 255, 1);
    obs_properties_add_int_slider(image, kBlueBalance, "Blue balance", 0, 255, 1);
    obs_properties_add_int_slider(image, kWarmth, "Warmth", 0, 255, 1);
    obs_properties_add_group(props, "image_settings", "Image controls", OBS_GROUP_NORMAL, image);

    obs_properties_t *advanced = obs_properties_create();
    obs_properties_add_int_slider(advanced, kBrightness, "Brightness register", 0, 255, 1);
    obs_properties_add_int_slider(advanced, kContrast, "Contrast register", 0, 255, 1);
    obs_properties_add_int_slider(advanced, kSharpness, "Sharpness register", 0, 63, 1);
    obs_properties_add_group(props, "advanced_registers", "Advanced sensor registers", OBS_GROUP_NORMAL, advanced);

    obs_properties_t *hardware = obs_properties_create();
    obs_properties_add_bool(hardware, kHFlip, "Horizontal flip");
    obs_properties_add_bool(hardware, kVFlip, "Vertical flip");
    obs_properties_add_bool(hardware, kLed, "LED");
    obs_properties_add_group(props, "hardware_settings", "Hardware", OBS_GROUP_NORMAL, hardware);

    return props;
}

void *pseyeCreate(obs_data_t *settings, obs_source_t *source) {
    auto *context = new PSEyeSource();
    context->source = source;
    context->settings = readSettings(settings);
    startCapture(context);
    return context;
}

void pseyeDestroy(void *data) {
    auto *context = static_cast<PSEyeSource *>(data);
    stopCapture(context);
    delete context;
}

void pseyeUpdate(void *data, obs_data_t *settings) {
    auto *context = static_cast<PSEyeSource *>(data);
    const PSEyeSettings updatedSettings = readSettings(settings);
    if (captureSettingsEqual(context->settings, updatedSettings) &&
        hardwareSettingsEqual(context->settings, updatedSettings)) {
        return;
    }

    if (!captureSettingsEqual(context->settings, updatedSettings)) {
        stopCapture(context);
        context->settings = updatedSettings;
        startCapture(context);
        return;
    }

    applyHardwareSettingsToOpenCamera(context, updatedSettings);
    context->settings = updatedSettings;
}

uint32_t pseyeGetWidth(void *data) {
    const auto *context = static_cast<const PSEyeSource *>(data);
    return context ? static_cast<uint32_t>(context->settings.width) : 640;
}

uint32_t pseyeGetHeight(void *data) {
    const auto *context = static_cast<const PSEyeSource *>(data);
    return context ? static_cast<uint32_t>(context->settings.height) : 480;
}

obs_source_info makeSourceInfo() {
    obs_source_info info = {};
    info.id = kSourceId;
    info.type = OBS_SOURCE_TYPE_INPUT;
    info.output_flags = OBS_SOURCE_ASYNC_VIDEO;
    info.get_name = pseyeGetName;
    info.create = pseyeCreate;
    info.destroy = pseyeDestroy;
    info.get_width = pseyeGetWidth;
    info.get_height = pseyeGetHeight;
    info.get_defaults = pseyeGetDefaults;
    info.get_properties = pseyeGetProperties;
    info.update = pseyeUpdate;
    return info;
}

} // namespace

MODULE_EXPORT const char *obs_module_name(void) {
    return "PS Eye OBS Plugin";
}

MODULE_EXPORT const char *obs_module_description(void) {
    return "Adds a PlayStation Eye camera source to OBS Studio.";
}

MODULE_EXPORT bool obs_module_load(void) {
    static obs_source_info sourceInfo = makeSourceInfo();
    obs_register_source(&sourceInfo);
    blog(LOG_INFO, "[pseye] source registered");
    return true;
}
