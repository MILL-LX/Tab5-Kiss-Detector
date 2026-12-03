/*
 * SPDX-FileCopyrightText: 2025 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal/hal_esp32.h"
#include <mooncake_log.h>
#include <vector>
#include <memory>
#include <string.h>
#include <bsp/m5stack_tab5.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <thread>
#include <mutex>
#include <algorithm>
#include <cstdlib>
#include <atomic>
#include <cmath>
#include <esp_timer.h>
#include <audio_player.h>

static const char* TAG = "audio";

static uint8_t _current_speaker_volume = 60;

// Held while the speaker is being reconfigured/written, so the kiss mic listener pauses during tones
static std::mutex _codec_play_mutex;
static std::atomic<uint32_t> _last_play_end_ms{0};

void HalEsp32::setSpeakerVolume(uint8_t volume)
{
    _current_speaker_volume = std::clamp((int)volume, 0, 100);
    mclog::tagInfo(TAG, "set speaker volume: {}%", _current_speaker_volume);
}

uint8_t HalEsp32::getSpeakerVolume()
{
    return _current_speaker_volume;
}

void HalEsp32::audioRecord(std::vector<int16_t>& data, uint16_t durationMs, float gain)
{
    data.resize(48000 * 4 * durationMs / 1000);

    // ESP_LOGI(TAG, "start record");
    bsp_codec_config_t* codec_handle = bsp_get_codec_handle();
    codec_handle->set_in_gain(gain);
    size_t bytes_read = 0;
    codec_handle->i2s_read((char*)data.data(), (48000 * 4 * durationMs / 1000) * sizeof(uint16_t), &bytes_read,
                           portMAX_DELAY);
    // ESP_LOGI(TAG, "record done, %d bytes", bytes_read);
}

struct AudioTaskData_t {
    std::mutex mutex;
    bool is_task_running  = false;
    bool is_audio_ready   = false;
    bool is_audio_playing = false;
    std::vector<int16_t> audio_data;
};
static AudioTaskData_t _audio_task_data;

void _audio_play_task(void* param)
{
    size_t bytes_written = 0;

    while (true) {
        _audio_task_data.mutex.lock();

        if (_audio_task_data.is_audio_ready) {
            _audio_task_data.is_audio_playing = true;
            _audio_task_data.mutex.unlock();

            {
                std::lock_guard<std::mutex> play_lock(_codec_play_mutex);
                bsp_codec_config_t* codec_handle = bsp_get_codec_handle();
                esp_err_t e_vol = codec_handle->set_volume(_current_speaker_volume);
                esp_err_t e_clk = codec_handle->i2s_reconfig_clk_fn(48000, 16, I2S_SLOT_MODE_STEREO);
                esp_err_t e_wr  = codec_handle->i2s_write(_audio_task_data.audio_data.data(),
                                                          _audio_task_data.audio_data.size() * sizeof(uint16_t),
                                                          &bytes_written, portMAX_DELAY);
                mclog::tagInfo(TAG, "play: volume {} reconfig {} write {}", (int)e_vol, (int)e_clk, (int)e_wr);
                _last_play_end_ms = esp_timer_get_time() / 1000;
                mclog::tagInfo(TAG, "played {} of {} bytes at volume {}%", bytes_written,
                               _audio_task_data.audio_data.size() * sizeof(uint16_t), _current_speaker_volume);
            }

            _audio_task_data.mutex.lock();
            _audio_task_data.is_audio_playing = false;
            _audio_task_data.is_audio_ready   = false;
            _audio_task_data.mutex.unlock();

            continue;
        }

        _audio_task_data.mutex.unlock();
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

void HalEsp32::audioPlay(std::vector<int16_t>& data, bool async)
{
    if (async) {
        std::lock_guard<std::mutex> lock(_audio_task_data.mutex);

        if (_audio_task_data.is_audio_playing) {
            mclog::tagWarn(TAG, "audio is playing");
            return;
        }

        if (!_audio_task_data.is_task_running) {
            _audio_task_data.is_task_running = true;
            xTaskCreate(_audio_play_task, "audio", 4096, nullptr, 5, nullptr);
        }

        _audio_task_data.audio_data     = data;
        _audio_task_data.is_audio_ready = true;
    } else {
        bsp_codec_config_t* codec_handle = bsp_get_codec_handle();
        codec_handle->set_volume(_current_speaker_volume);
        size_t bytes_written = 0;
        codec_handle->i2s_reconfig_clk_fn(48000, 16, I2S_SLOT_MODE_STEREO);
        codec_handle->i2s_write(data.data(), data.size() * sizeof(uint16_t), &bytes_written, portMAX_DELAY);
    }
}

/* -------------------------------------------------------------------------- */
/*                            Record and play test                            */
/* -------------------------------------------------------------------------- */
struct RecTestData_t {
    std::mutex mutex;
    bool isDualMic                     = true;
    hal::HalBase::MicTestState_t state = hal::HalBase::MIC_TEST_IDLE;
    int16_t* audio_buffer              = nullptr;
    int16_t* read_buffer               = nullptr;
};
static RecTestData_t _rec_test_data;

static void _rec_test_task(void* param)
{
    mclog::tagInfo(TAG, "start record test");

    const size_t read_buffer_size  = 48000 * 4 * 3;
    const size_t audio_buffer_size = 48000 * 2 * 3;

    // Create buffers
    if (_rec_test_data.audio_buffer == nullptr) {
        _rec_test_data.audio_buffer = new int16_t[audio_buffer_size](0);
    }
    if (_rec_test_data.read_buffer == nullptr) {
        _rec_test_data.read_buffer = new int16_t[read_buffer_size](0);
    }

    const size_t sample_rate   = 48000;
    const size_t total_samples = sample_rate * 4 * 3;  // 4通道，3秒
    const size_t chunk_samples = 4096 * 4;             // 4通道一帧
    const size_t chunk_bytes   = chunk_samples * sizeof(int16_t);

    size_t total_read_samples = 0;
    size_t total_read_bytes   = 0;

    bsp_codec_config_t* codec_handle = bsp_get_codec_handle();
    codec_handle->set_in_gain(240);

    int16_t* read_buf = _rec_test_data.read_buffer;
    memset(read_buf, 0, total_samples * sizeof(int16_t));  // 清零

    mclog::tagInfo(TAG, "start record");

    while (total_read_samples < total_samples) {
        size_t bytes_to_read = chunk_bytes;
        if (total_read_samples + chunk_samples > total_samples) {
            bytes_to_read = (total_samples - total_read_samples) * sizeof(int16_t);
        }

        size_t bytes_read = 0;
        codec_handle->i2s_read((char*)(read_buf + total_read_samples), bytes_to_read, &bytes_read, portMAX_DELAY);

        total_read_samples += bytes_read / sizeof(int16_t);
        total_read_bytes += bytes_read;

        vTaskDelay(pdMS_TO_TICKS(5));
    }

    mclog::tagInfo(TAG, "record done");

    // Create audio data  [MIC-L, AEC, MIC-R, MIC-HP]
    int num_frames = audio_buffer_size / 2;  // 每帧一组 stereo 输出
    for (int i = 0; i < num_frames; ++i) {
        int16_t* in  = _rec_test_data.read_buffer;
        int16_t* out = _rec_test_data.audio_buffer;

        if (_rec_test_data.isDualMic) {
            out[i * 2 + 0] = in[i * 4 + 0];  // MIC-L
            out[i * 2 + 1] = in[i * 4 + 2];  // MIC-R
        } else {
            out[i * 2 + 0] = in[i * 4 + 3];  // MIC-HP
            out[i * 2 + 1] = in[i * 4 + 3];  // MIC-HP (duplicate for stereo)
        }
    }

    // Normalize: raw mic samples are quiet, so scale the recording so its peak
    // reaches ~90% of full scale (gain capped at 32x to avoid blowing up silence)
    {
        int16_t* out = _rec_test_data.audio_buffer;
        int peak     = 1;
        for (size_t i = 0; i < audio_buffer_size; ++i) {
            int v = std::abs((int)out[i]);
            if (v > peak) peak = v;
        }
        float scale = std::min(29490.0f / peak, 32.0f);
        if (scale > 1.0f) {
            for (size_t i = 0; i < audio_buffer_size; ++i) {
                out[i] = (int16_t)std::clamp((int)(out[i] * scale), -32768, 32767);
            }
        }
        mclog::tagInfo(TAG, "rec peak {}, playback gain x{:.1f}", peak, scale);
    }

    _rec_test_data.mutex.lock();
    _rec_test_data.state = hal::HalBase::MIC_TEST_PLAYING;
    _rec_test_data.mutex.unlock();

    size_t bytes_written = 0;
    // Launcher volume slider is removed on this branch, so play back recordings at full volume
    codec_handle->set_volume(100);
    codec_handle->i2s_reconfig_clk_fn(48000, 16, I2S_SLOT_MODE_STEREO);

    mclog::tagInfo(TAG, "start playback");
    codec_handle->i2s_write(_rec_test_data.audio_buffer, (48000 * 2 * 3) * sizeof(uint16_t), &bytes_written,
                            portMAX_DELAY);
    mclog::tagInfo(TAG, "playback done");

    _rec_test_data.mutex.lock();
    _rec_test_data.state = hal::HalBase::MIC_TEST_IDLE;
    _rec_test_data.mutex.unlock();

    vTaskDelete(NULL);
}

static void try_create_rec_test_task(bool isDualMic)
{
    _rec_test_data.mutex.lock();

    if (_rec_test_data.state == hal::HalBase::MIC_TEST_IDLE) {
        _rec_test_data.mutex.unlock();
        vTaskDelay(pdMS_TO_TICKS(20));
        _rec_test_data.mutex.lock();
        if (_rec_test_data.state == hal::HalBase::MIC_TEST_IDLE) {
            _rec_test_data.isDualMic = isDualMic;
            _rec_test_data.state     = hal::HalBase::MIC_TEST_RECORDING;
            xTaskCreate(_rec_test_task, "rec", 4096, nullptr, 5, nullptr);
            _rec_test_data.mutex.unlock();
            return;
        }
    }

    _rec_test_data.mutex.unlock();
    mclog::tagWarn(TAG, "rec test is running");
}

void HalEsp32::startDualMicRecordTest()
{
    try_create_rec_test_task(true);
}

hal::HalBase::MicTestState_t HalEsp32::getDualMicRecordTestState()
{
    std::lock_guard<std::mutex> lock(_rec_test_data.mutex);
    return _rec_test_data.state;
}

void HalEsp32::startHeadphoneMicRecordTest()
{
    try_create_rec_test_task(false);
}

hal::HalBase::MicTestState_t HalEsp32::getHeadphoneMicRecordTestState()
{
    std::lock_guard<std::mutex> lock(_rec_test_data.mutex);
    return _rec_test_data.state;
}

/* -------------------------------------------------------------------------- */
/*                         Kiss sensing: smack listener                        */
/* -------------------------------------------------------------------------- */
// Reads 20 ms chunks of [MIC-L, AEC, MIC-R, MIC-HP], high-passes (L+R)/2 at ~300 Hz, tracks the noise floor,
// and reports short bursts (>= 12 dB over floor right after a quiet frame, over within ~150 ms) as smacks.
static std::atomic<bool> _kiss_listen_enabled{false};
static TaskHandle_t _kiss_listen_task = nullptr;

static constexpr int KL_FRAMES          = 960;  // 20 ms at 48 kHz
static constexpr int KL_CH              = 4;
static constexpr float KL_ONSET_DB      = 12.0f;
static constexpr float KL_QUIET_DB      = 6.0f;
static constexpr int KL_MAX_BURST_CHUNK = 8;     // onset chunk + up to 7 more = 160 ms
static constexpr uint32_t KL_POST_TONE_MS = 200;

static void _kiss_listen_task_fn(void* param)
{
    mclog::tagInfo(TAG, "kiss mic listener start");
    std::vector<int16_t> buf(KL_FRAMES * KL_CH);
    bsp_codec_config_t* codec_handle = bsp_get_codec_handle();

    const float hp_a = 0.9623f;  // RC / (RC + dt), fc = 300 Hz, fs = 48 kHz
    float hp_y = 0, hp_x_prev = 0;
    float floor_db      = -1;
    float prev_level_db = 0;
    bool in_burst       = false;
    int burst_chunks    = 0;
    uint32_t burst_onset_ms = 0;
    uint32_t log_time       = 0;
    bool was_paused         = false;

    while (true) {
        if (!_kiss_listen_enabled) {
            vTaskDelay(pdMS_TO_TICKS(50));
            in_burst = false;
            continue;
        }

        size_t bytes_read = 0;
        bool paused       = false;
        {
            std::unique_lock<std::mutex> lock(_codec_play_mutex, std::try_to_lock);
            if (!lock.owns_lock()) {
                paused = true;  // a tone is playing
            } else {
                uint32_t now = esp_timer_get_time() / 1000;
                uint32_t last_end = _last_play_end_ms;
                if (last_end != 0 && now - last_end < KL_POST_TONE_MS) {
                    paused = true;
                }
                codec_handle->set_in_gain(80);
                codec_handle->i2s_read((char*)buf.data(), buf.size() * sizeof(int16_t), &bytes_read, portMAX_DELAY);
            }
        }

        if (paused != was_paused) {
            was_paused = paused;
            std::lock_guard<std::mutex> lock(GetHAL()->audioEvents.mutex);
            GetHAL()->audioEvents.paused = paused;
        }
        if (paused) {
            in_burst = false;
            if (bytes_read == 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
            continue;
        }

        uint32_t chunk_ms = esp_timer_get_time() / 1000;

        // Energy of high-passed (L+R)/2 and of the AEC (speaker loopback) channel
        double acc = 0, aec_acc = 0;
        for (int i = 0; i < KL_FRAMES; i++) {
            float x = 0.5f * ((float)buf[i * KL_CH + 0] + (float)buf[i * KL_CH + 2]);
            hp_y    = hp_a * (hp_y + x - hp_x_prev);
            hp_x_prev = x;
            acc += hp_y * hp_y;
            float a = buf[i * KL_CH + 1];
            aec_acc += a * a;
        }
        float level_db = 10.0f * log10f((float)(acc / KL_FRAMES) + 1.0f);
        float aec_db   = 10.0f * log10f((float)(aec_acc / KL_FRAMES) + 1.0f);
        bool speaker_active = aec_db > 55.0f;  // ~560 rms on the loopback channel

        if (floor_db < 0) {
            floor_db = level_db;
        }

        if (!speaker_active) {
            if (!in_burst) {
                if (level_db >= floor_db + KL_ONSET_DB && prev_level_db < floor_db + KL_QUIET_DB) {
                    in_burst       = true;
                    burst_chunks   = 1;
                    burst_onset_ms = chunk_ms - 20;
                }
            } else {
                burst_chunks++;
                if (level_db < floor_db + KL_QUIET_DB) {
                    in_burst = false;
                    if (burst_chunks <= KL_MAX_BURST_CHUNK) {
                        mclog::tagInfo(TAG, "smack @{} ({} ms, floor {:.1f} dB)", burst_onset_ms,
                                       (burst_chunks - 1) * 20, floor_db);
                        std::lock_guard<std::mutex> lock(GetHAL()->audioEvents.mutex);
                        auto& q = GetHAL()->audioEvents.smackTimesMs;
                        q.push_back(burst_onset_ms);
                        while (q.size() > 16) {
                            q.pop_front();
                        }
                    }
                } else if (burst_chunks > KL_MAX_BURST_CHUNK + 50) {
                    in_burst = false;  // long sound (speech, music): give up and let the floor follow
                }
            }

            // Noise floor: drops quickly, rises slowly (not while a burst is in progress)
            if (level_db < floor_db) {
                floor_db += 0.3f * (level_db - floor_db);
            } else if (!in_burst) {
                floor_db += 0.01f * (level_db - floor_db);
            }
        }
        prev_level_db = level_db;

        {
            std::lock_guard<std::mutex> lock(GetHAL()->audioEvents.mutex);
            GetHAL()->audioEvents.levelDb = level_db;
            GetHAL()->audioEvents.floorDb = floor_db;
        }

        if (chunk_ms - log_time > 3000) {
            log_time = chunk_ms;
            mclog::tagInfo(TAG, "mic level {:.1f} dB, floor {:.1f} dB, aec {:.1f} dB", level_db, floor_db, aec_db);
        }
    }
}

void kiss_mic_listener_set_enable(bool enable)
{
    if (enable && _kiss_listen_task == nullptr) {
        // Core 1: core 0 is kept for face detection, which now outranks LVGL there
        xTaskCreatePinnedToCore(_kiss_listen_task_fn, "kiss_mic", 8 * 1024, nullptr, 4, &_kiss_listen_task, 1);
    }
    _kiss_listen_enabled = enable;
    if (!enable) {
        std::lock_guard<std::mutex> lock(GetHAL()->audioEvents.mutex);
        GetHAL()->audioEvents.smackTimesMs.clear();
    }
}

/* -------------------------------------------------------------------------- */
/*                               Music play test                              */
/* -------------------------------------------------------------------------- */
extern const uint8_t canon_in_d_mp3_start[] asm("_binary_canon_in_d_mp3_start");
extern const uint8_t canon_in_d_mp3_end[] asm("_binary_canon_in_d_mp3_end");
extern const uint8_t startup_sfx_mp3_start[] asm("_binary_startup_sfx_mp3_start");
extern const uint8_t startup_sfx_mp3_end[] asm("_binary_startup_sfx_mp3_end");
extern const uint8_t shutdown_sfx_mp3_start[] asm("_binary_shutdown_sfx_mp3_start");
extern const uint8_t shutdown_sfx_mp3_end[] asm("_binary_shutdown_sfx_mp3_end");

enum Mp3PlayTarget_t {
    MP3_PLAY_TARGET_CANON_IN_D,
    MP3_PLAY_TARGET_STARTUP_SFX,
    MP3_PLAY_TARGET_SHUTDOWN_SFX,
};

struct MusicTestData_t {
    std::mutex mutex;
    bool killSignal                      = false;
    hal::HalBase::MusicPlayState_t state = hal::HalBase::MUSIC_PLAY_IDLE;
    Mp3PlayTarget_t target               = MP3_PLAY_TARGET_CANON_IN_D;
};
static MusicTestData_t _music_test_data;

static esp_err_t audio_mute_function(AUDIO_PLAYER_MUTE_SETTING setting)
{
    bsp_codec_config_t* codec_handle = bsp_get_codec_handle();
    codec_handle->set_mute(setting == AUDIO_PLAYER_MUTE ? true : false);
    return ESP_OK;
}

static void audio_player_callback(audio_player_cb_ctx_t* ctx)
{
    mclog::tagInfo(TAG, "audio event: {}", (int)ctx->audio_event);

    audio_player_state_t state = audio_player_get_state();
    mclog::tagInfo(TAG, "audio state: {}", (int)state);

    if (state == AUDIO_PLAYER_STATE_IDLE) {
        GetHAL()->stopPlayMusicTest();
    }
}

static void _music_play_task(void* param)
{
    bsp_codec_config_t* codec_handle = bsp_get_codec_handle();
    codec_handle->set_volume(_current_speaker_volume);
    codec_handle->i2s_reconfig_clk_fn(48000, 16, I2S_SLOT_MODE_STEREO);

    audio_player_config_t config = {
        .mute_fn    = audio_mute_function,
        .clk_set_fn = codec_handle->i2s_reconfig_clk_fn,
        .write_fn   = codec_handle->i2s_write,
        .priority   = 8,
        .coreID     = 1,
    };
    ESP_ERROR_CHECK(audio_player_new(config));
    audio_player_callback_register(audio_player_callback, NULL);

    size_t mp3_size = 0;
    FILE* fp        = nullptr;
    switch (_music_test_data.target) {
        case MP3_PLAY_TARGET_CANON_IN_D:
            mp3_size = (canon_in_d_mp3_end - canon_in_d_mp3_start) - 1;
            fp       = fmemopen((void*)canon_in_d_mp3_start, mp3_size, "rb");
            break;
        case MP3_PLAY_TARGET_STARTUP_SFX:
            mp3_size = (startup_sfx_mp3_end - startup_sfx_mp3_start) - 1;
            fp       = fmemopen((void*)startup_sfx_mp3_start, mp3_size, "rb");
            break;
        case MP3_PLAY_TARGET_SHUTDOWN_SFX:
            mp3_size = (shutdown_sfx_mp3_end - shutdown_sfx_mp3_start) - 1;
            fp       = fmemopen((void*)shutdown_sfx_mp3_start, mp3_size, "rb");
            break;
    }

    esp_err_t ret = audio_player_play(fp);
    if (ret != ESP_OK) {
        mclog::tagError(TAG, "audio play failed");
        vTaskDelete(NULL);
        return;
    }

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));

        std::lock_guard<std::mutex> lock(_music_test_data.mutex);
        if (_music_test_data.killSignal) {
            break;
        }
    }

    ret = audio_player_delete();
    if (ret != ESP_OK) {
        mclog::tagError(TAG, "audio player delete failed");
    }

    _music_test_data.mutex.lock();
    _music_test_data.state      = hal::HalBase::MUSIC_PLAY_IDLE;
    _music_test_data.killSignal = false;
    _music_test_data.mutex.unlock();

    vTaskDelete(NULL);
}

void try_create_music_play_task(Mp3PlayTarget_t target)
{
    if (_music_test_data.state == hal::HalBase::MUSIC_PLAY_IDLE) {
        _music_test_data.state      = hal::HalBase::MUSIC_PLAY_PLAYING;
        _music_test_data.target     = target;
        _music_test_data.killSignal = false;
        xTaskCreate(_music_play_task, "music", 3000, nullptr, 5, nullptr);
    } else {
        mclog::tagWarn(TAG, "music play is running");
    }
}

void HalEsp32::startPlayMusicTest()
{
    std::lock_guard<std::mutex> lock(_music_test_data.mutex);
    try_create_music_play_task(MP3_PLAY_TARGET_CANON_IN_D);
}

hal::HalBase::MusicPlayState_t HalEsp32::getMusicPlayTestState()
{
    std::lock_guard<std::mutex> lock(_music_test_data.mutex);
    return _music_test_data.state;
}

void HalEsp32::stopPlayMusicTest()
{
    std::lock_guard<std::mutex> lock(_music_test_data.mutex);
    _music_test_data.killSignal = true;
}

/* -------------------------------------------------------------------------- */
/*                                     SFX                                    */
/* -------------------------------------------------------------------------- */
void HalEsp32::playStartupSfx()
{
    std::lock_guard<std::mutex> lock(_music_test_data.mutex);
    try_create_music_play_task(MP3_PLAY_TARGET_STARTUP_SFX);
}

void HalEsp32::playShutdownSfx()
{
    std::lock_guard<std::mutex> lock(_music_test_data.mutex);
    try_create_music_play_task(MP3_PLAY_TARGET_SHUTDOWN_SFX);
}
