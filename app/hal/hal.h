/*
 * SPDX-FileCopyrightText: 2025 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <cstdint>
#include <memory>
#include <queue>
#include <string>
#include <lvgl.h>
#include <mutex>
#include <vector>
#include <deque>

/**
 * @brief Hardware abstraction layer
 *
 */
namespace hal {

/**
 * @brief
 *
 */
class HalBase {
public:
    virtual ~HalBase() = default;

    /**
     * @brief
     *
     * @return std::string
     */
    virtual std::string type()
    {
        return "Base";
    }

    /**
     * @brief
     *
     */
    virtual void init()
    {
    }

    /* --------------------------------- System --------------------------------- */
    virtual void delay(uint32_t ms)
    {
    }
    virtual uint32_t millis()
    {
        return 0;
    }
    virtual int getCpuTemp()
    {
        return 0.0f;
    }

    /* --------------------------------- Display -------------------------------- */
    virtual int getDisplayWidth()
    {
        return 1280;
    }
    virtual int getDisplayHeight()
    {
        return 720;
    }
    virtual void setDisplayBrightness(uint8_t brightness)
    {
    }
    virtual uint8_t getDisplayBrightness()
    {
        return 0;
    }
    virtual std::string getDisplayPanelIc()
    {
        return "ILI9881C";
        // return "ST7123";
    }

    /* ---------------------------------- Lvgl ---------------------------------- */
    lv_indev_t* lvTouchpad = nullptr;
    virtual void lvglLock()
    {
    }
    virtual void lvglUnlock()
    {
    }

    /* ---------------------------------- Power --------------------------------- */
    struct PMData_t {
        float busVoltage   = 0.0f;
        float busPower     = 0.0f;
        float shuntVoltage = 0.0f;
        float shuntCurrent = 0.0f;
    };
    PMData_t powerMonitorData;
    virtual void updatePowerMonitorData()
    {
    }
    virtual void setChargeQcEnable(bool enable)
    {
    }
    virtual bool getChargeQcEnable()
    {
        return false;
    }
    virtual void setChargeEnable(bool enable)
    {
    }
    virtual bool getChargeEnable()
    {
        return false;
    }
    virtual void setUsb5vEnable(bool enable)
    {
    }
    virtual bool getUsb5vEnable()
    {
        return false;
    }
    virtual void setExt5vEnable(bool enable)
    {
    }
    virtual bool getExt5vEnable()
    {
        return false;
    }
    virtual void powerOff()
    {
    }
    virtual void sleepAndTouchWakeup()
    {
    }
    virtual void sleepAndShakeWakeup()
    {
    }
    virtual void sleepAndRtcWakeup()
    {
    }

    /* ----------------------------------- IMU ---------------------------------- */
    struct IMUData_t {
        float accelX = 0.0f;
        float accelY = 0.0f;
        float accelZ = 0.0f;
        float gyroX  = 0.0f;
        float gyroY  = 0.0f;
        float gyroZ  = 0.0f;
    };
    IMUData_t imuData;
    virtual void updateImuData()
    {
    }
    virtual void clearImuIrq()
    {
    }

    /* ----------------------------------- RTC ---------------------------------- */
    virtual void getRtcTime(tm* time)
    {
    }
    virtual void setRtcTime(tm time)
    {
    }
    virtual void clearRtcIrq()
    {
    }

    /* --------------------------------- Camera --------------------------------- */
    virtual void startCameraCapture(lv_obj_t* imgCanvas)
    {
    }
    virtual void stopCameraCapture()
    {
    }
    virtual bool isCameraCapturing()
    {
        return false;
    }

    /* ------------------------------ Kiss sensing ------------------------------ */
    // Face detections in camera-frame pixels (1280x720), already mirrored to match the preview
    struct FaceDet_t {
        float x = 0, y = 0, w = 0, h = 0, score = 0;
        float kp[5][2] = {};  // 5 keypoints as reported by the model (order not assumed)
        // Lip extent measured from lip colour around the mouth keypoints (camera-frame px)
        bool lipValid = false;
        float lipW = 0, lipH = 0;
        // No detection on this frame: the last face's keypoints were reused to measure the lips (the model often
        // loses a puckered face for a few frames while the head hasn't moved)
        bool held = false;
    };
    struct VisionData_t {
        std::mutex mutex;
        std::vector<FaceDet_t> faces;
        uint32_t timeMs  = 0;  // millis() of the frame the faces came from
        uint32_t frameId = 0;  // id of the camera frame this result came from (increases)
        float fps        = 0;
    };
    VisionData_t visionData;

    struct AudioEvents_t {
        std::mutex mutex;
        std::deque<uint32_t> smackTimesMs;  // onset times of detected smacks
        float levelDb = 0, floorDb = 0;
        bool paused   = false;  // listener paused (tone playing)
    };
    AudioEvents_t audioEvents;

    // Starts/stops face inference on camera frames and the mic smack listener
    virtual void setKissSensingEnable(bool enable)
    {
    }
    // Kiss photo: grab the current (mirrored) camera frame into a snapshot buffer, then later encode it as a
    // JPEG and write it to the SD card (/sd/kiss/). Saving happens in the background.
    virtual void captureKissFrame()
    {
    }
    // Keep a specific recent frame (by VisionData_t::frameId) as the kiss photo. The HAL keeps the last few
    // analysed frames at full resolution; if that one is gone it falls back to the current frame.
    virtual void holdKissFrame(uint32_t frameId)
    {
        captureKissFrame();
    }
    // Copying full frames for holdKissFrame() costs ~60 ms each, so it only happens while the detector says a
    // pucker may be under way
    virtual void setKissFrameCapture(bool on)
    {
    }
    // Keep this ring frame (the current photo candidate) from being overwritten; 0 = none
    virtual void keepKissFrame(uint32_t frameId)
    {
    }
    virtual void saveKissFrame(const std::string& label)
    {
    }
    // Serial (ESC/POS) printer on Port A: raw bytes, non-blocking
    virtual void printerWrite(const std::string& data)
    {
    }
    // The last captured kiss frame (1280x720 RGB565, mirrored), or nullptr. Valid until the next
    // captureKissFrame(): copy it if it must outlive that.
    virtual const uint8_t* getKissFrame()
    {
        return nullptr;
    }
    // Kiss ticket: prints the head, then a random story from /sd/kiss/stories, then feeds the paper.
    // Queued to a background task.
    virtual void printerWriteTicket(const std::string& head)
    {
        printerWrite(head);
    }
    // Photo review: paths of all kiss photos on the SD card, oldest first
    virtual std::vector<std::string> listKissPhotos()
    {
        return {};
    }
    // Delete every kiss photo; returns how many were deleted
    virtual int deleteKissPhotos()
    {
        return 0;
    }
    // Decode a photo to RGB565 (hardware JPEG decoder). Returns a buffer owned by the HAL, reused on the next
    // call, or nullptr on failure.
    virtual const uint8_t* loadKissPhoto(const std::string& path, int& w, int& h)
    {
        return nullptr;
    }
    // Whether kiss tickets include a random story (saved in NVS, survives power cycles)
    virtual bool getPrintStories()
    {
        return true;
    }
    virtual void setPrintStories(bool enable)
    {
    }
    // Face detector confidence threshold, 0.1..0.9 (saved in NVS when save is true)
    virtual float getFaceDetThreshold()
    {
        return 0.3f;
    }
    virtual void setFaceDetThreshold(float thr, bool save)
    {
    }
    // Name of the last photo written (empty if none), or an error note
    virtual std::string getLastKissPhoto()
    {
        return "";
    }

    /* ---------------------------------- USB-A --------------------------------- */
    struct HidMouseData_t {
        std::mutex mutex;
        int x         = 0;
        int y         = 0;
        bool btnLeft  = false;
        bool btnRight = false;
    };
    HidMouseData_t hidMouseData;

    /* ---------------------------------- Audio --------------------------------- */
    virtual void setSpeakerVolume(uint8_t volume)
    {
    }
    virtual uint8_t getSpeakerVolume()
    {
        return 0;
    }
    // [MIC-L, AEC, MIC-R, MIC-HP]
    virtual void audioRecord(std::vector<int16_t>& data, uint16_t durationMs, float gain = 80.0f)
    {
    }
    virtual void audioPlay(std::vector<int16_t>& data, bool async = true)
    {
    }

    // Mic record test
    enum MicTestState_t {
        MIC_TEST_IDLE,
        MIC_TEST_RECORDING,
        MIC_TEST_PLAYING,
    };
    virtual void startDualMicRecordTest()
    {
    }
    virtual MicTestState_t getDualMicRecordTestState()
    {
        return MIC_TEST_IDLE;
    }
    virtual void startHeadphoneMicRecordTest()
    {
    }
    virtual MicTestState_t getHeadphoneMicRecordTestState()
    {
        return MIC_TEST_IDLE;
    }

    // Play music test
    enum MusicPlayState_t {
        MUSIC_PLAY_IDLE,
        MUSIC_PLAY_PLAYING,
    };
    virtual void startPlayMusicTest()
    {
    }
    virtual MusicPlayState_t getMusicPlayTestState()
    {
        return MUSIC_PLAY_IDLE;
    }
    virtual void stopPlayMusicTest()
    {
    }

    // Sfx
    virtual void playStartupSfx()
    {
    }
    virtual void playShutdownSfx()
    {
    }

    /* --------------------------------- Network -------------------------------- */
    virtual void setExtAntennaEnable(bool enable)
    {
    }
    virtual bool getExtAntennaEnable()
    {
        return false;
    }
    virtual void startWifiAp()
    {
    }

    /* --------------------------------- SD Card -------------------------------- */
    struct FileEntry_t {
        std::string name;
        bool isDir;
    };
    virtual bool isSdCardMounted()
    {
        return false;
    }
    virtual std::vector<FileEntry_t> scanSdCard(const std::string& dirPath)
    {
        return {};
    }

    /* -------------------------------- Interface ------------------------------- */
    virtual bool usbCDetect()
    {
        return false;
    }
    virtual bool usbADetect()
    {
        return false;
    }
    virtual bool headPhoneDetect()
    {
        return false;
    }
    virtual std::vector<uint8_t> i2cScan(bool isInternal)
    {
        return {};
    }
    virtual void initPortAI2c()
    {
    }
    virtual void deinitPortAI2c()
    {
    }

    virtual void gpioInitOutput(uint8_t pin)
    {
    }
    virtual void gpioSetLevel(uint8_t pin, bool level)
    {
    }
    virtual void gpioReset(uint8_t pin)
    {
    }

    /* ------------------------------ UART monitor ------------------------------ */
    struct UartMonitorData_t {
        std::mutex mutex;
        std::queue<uint8_t> rxQueue;
        std::queue<uint8_t> txQueue;
    };
    UartMonitorData_t uartMonitorData;
    virtual void uartMonitorSend(std::string msg, bool newLine = true)
    {
        std::lock_guard<std::mutex> lock(uartMonitorData.mutex);
        for (auto c : msg) {
            uartMonitorData.txQueue.push(c);
        }
        if (newLine) {
            uartMonitorData.txQueue.push('\n');
        }
    }
};

/**
 * @brief Get the HAL instance
 *
 * @return HalBase&
 */
HalBase* Get();

/**
 * @brief Inject the HAL, which will call init() to initialize the HAL
 *
 * @param hal
 */
void Inject(std::unique_ptr<HalBase> hal);

/**
 * @brief Destroy the HAL instance
 *
 */
void Destroy();

/**
 * @brief Check if the HAL instance exists
 *
 * @return true
 * @return false
 */
bool Check();

}  // namespace hal

/**
 * @brief Get the HAL instance
 *
 * @return hal::HalBase&
 */
inline hal::HalBase* GetHAL()
{
    return hal::Get();
}

/**
 * @brief
 *
 */
class LvglLockGuard {
public:
    LvglLockGuard()
    {
        GetHAL()->lvglLock();
    }
    ~LvglLockGuard()
    {
        GetHAL()->lvglUnlock();
    }
};
