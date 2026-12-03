/*
 * SPDX-FileCopyrightText: 2025 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal/hal_esp32.h"
#include "../utils/task_controller/task_controller.h"
#include <mooncake_log.h>
#include <vector>
#include <driver/gpio.h>
#include <memory>
#include "bsp/esp-bsp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <string.h>
#include <strings.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/param.h>
#include <sys/errno.h>
#include "linux/videodev2.h"
#include "esp_video_init.h"
#include "esp_video_device.h"
#include "driver/i2c_master.h"
#include "driver/ppa.h"
#include "imlib.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/idf_additions.h"
#include <atomic>
#include <mutex>
#include <cmath>
#include <algorithm>
#include "human_face_detect.hpp"
#include "driver/jpeg_encode.h"
#include "driver/jpeg_decode.h"
#include "esp_cache.h"
#include <dirent.h>
#include <sys/stat.h>
#include <ctime>
#include <string>

#define CAMERA_WIDTH  1280
#define CAMERA_HEIGHT 720

static lv_obj_t* camera_canvas;
// extern uint8_t* frame_buf;
static QueueHandle_t queue_camera_ctrl = NULL;
// 定义任务控制标志
#define TASK_CONTROL_PAUSE  0
#define TASK_CONTROL_RESUME 1
#define TASK_CONTROL_EXIT   2

static bool is_camera_capturing = false;
static std::mutex camera_mutex;

static const char* TAG = "camera";

#define EXAMPLE_VIDEO_BUFFER_COUNT 2
#define MEMORY_TYPE                V4L2_MEMORY_MMAP
#define CAM_DEV_PATH               ESP_VIDEO_MIPI_CSI_DEVICE_NAME
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(arr) (sizeof(arr) / sizeof(arr[0]))
#endif

typedef struct cam {
    int fd;
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;
    uint8_t* buffer[EXAMPLE_VIDEO_BUFFER_COUNT];
} cam_t;

/*
 * The image format type definition used in the example.
 */
typedef enum {
    EXAMPLE_VIDEO_FMT_RAW8   = V4L2_PIX_FMT_SBGGR8,
    EXAMPLE_VIDEO_FMT_RAW10  = V4L2_PIX_FMT_SBGGR10,
    EXAMPLE_VIDEO_FMT_GREY   = V4L2_PIX_FMT_GREY,
    EXAMPLE_VIDEO_FMT_RGB565 = V4L2_PIX_FMT_RGB565,
    EXAMPLE_VIDEO_FMT_RGB888 = V4L2_PIX_FMT_RGB24,
    EXAMPLE_VIDEO_FMT_YUV422 = V4L2_PIX_FMT_YUV422P,
    EXAMPLE_VIDEO_FMT_YUV420 = V4L2_PIX_FMT_YUV420,
} example_fmt_t;

/**
 * @brief   Open the video device and initialize the video device to use `init_fmt` as the output format.
 * @note    When the sensor outputs data in RAW format, the ISP module can interpolate its data into RGB or YUV format.
 *          However, when the sensor works in RGB or YUV format, the output data can only be in RGB or YUV format.
 * @param dev device name(eg, "/dev/video0")
 * @param init_fmt output format.
 *
 * @return
 *     - Device descriptor   Success
 *     - -1 error
 */
int app_video_open(char* dev, example_fmt_t init_fmt)
{
    struct v4l2_format default_format;
    struct v4l2_capability capability;
    const int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

    int fd = open(dev, O_RDONLY);
    if (fd < 0) {
        ESP_LOGE(TAG, "Open video failed");
        return -1;
    }

    if (ioctl(fd, VIDIOC_QUERYCAP, &capability)) {
        ESP_LOGE(TAG, "failed to get capability");
        goto exit_0;
    }

    ESP_LOGI(TAG, "version: %d.%d.%d", (uint16_t)(capability.version >> 16), (uint8_t)(capability.version >> 8),
             (uint8_t)capability.version);
    ESP_LOGI(TAG, "driver:  %s", capability.driver);
    ESP_LOGI(TAG, "card:    %s", capability.card);
    ESP_LOGI(TAG, "bus:     %s", capability.bus_info);

    memset(&default_format, 0, sizeof(struct v4l2_format));
    default_format.type = type;
    if (ioctl(fd, VIDIOC_G_FMT, &default_format) != 0) {
        ESP_LOGE(TAG, "failed to get format");
        goto exit_0;
    }

    ESP_LOGI(TAG, "width=%" PRIu32 " height=%" PRIu32, default_format.fmt.pix.width, default_format.fmt.pix.height);

    if (default_format.fmt.pix.pixelformat != init_fmt) {
        struct v4l2_format format = {.type = type,
                                     .fmt  = {.pix = {.width       = default_format.fmt.pix.width,
                                                      .height      = default_format.fmt.pix.height,
                                                      .pixelformat = init_fmt}}};

        if (ioctl(fd, VIDIOC_S_FMT, &format) != 0) {
            ESP_LOGE(TAG, "failed to set format");
            goto exit_0;
        }
    }

    return fd;
exit_0:
    close(fd);
    return -1;
}

static esp_err_t new_cam(int cam_fd, cam_t** ret_wc)
{
    int ret;
    struct v4l2_format format;
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    struct v4l2_requestbuffers req;
    cam_t* wc;

    memset(&format, 0, sizeof(struct v4l2_format));
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(cam_fd, VIDIOC_G_FMT, &format) != 0) {
        ESP_LOGE(TAG, "Failed get fmt");
        return ESP_FAIL;
    }

    wc = (cam_t*)malloc(sizeof(cam_t));
    if (!wc) {
        return ESP_ERR_NO_MEM;
    }

    wc->fd           = cam_fd;
    wc->width        = format.fmt.pix.width;
    wc->height       = format.fmt.pix.height;
    wc->pixel_format = format.fmt.pix.pixelformat;

    memset(&req, 0, sizeof(req));
    req.count  = ARRAY_SIZE(wc->buffer);
    req.type   = type;
    req.memory = MEMORY_TYPE;
    if (ioctl(wc->fd, VIDIOC_REQBUFS, &req) != 0) {
        ESP_LOGE(TAG, "failed to req buffers");
        ret = ESP_FAIL;
        goto errout;
    }

    for (int i = 0; i < ARRAY_SIZE(wc->buffer); i++) {
        struct v4l2_buffer buf;

        memset(&buf, 0, sizeof(buf));
        buf.type   = type;
        buf.memory = MEMORY_TYPE;
        buf.index  = i;
        if (ioctl(wc->fd, VIDIOC_QUERYBUF, &buf) != 0) {
            ESP_LOGE(TAG, "failed to query buffer");
            ret = ESP_FAIL;
            goto errout;
        }

        wc->buffer[i] = (uint8_t*)mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, wc->fd, buf.m.offset);
        if (!wc->buffer[i]) {
            ESP_LOGE(TAG, "failed to map buffer");
            ret = ESP_FAIL;
            goto errout;
        }

        if (ioctl(wc->fd, VIDIOC_QBUF, &buf) != 0) {
            ESP_LOGE(TAG, "failed to queue frame buffer");
            ret = ESP_FAIL;
            goto errout;
        }
    }

    if (ioctl(wc->fd, VIDIOC_STREAMON, &type)) {
        ESP_LOGE(TAG, "failed to start stream");
        ret = ESP_FAIL;
        goto errout;
    }

    *ret_wc = wc;
    return ESP_OK;

errout:
    free(wc);
    return ret;
}

/* ------------------------------ Kiss sensing ------------------------------ */
// Every Nth camera frame is scaled 0.25x (1280x720 -> 320x180, mirrored like the preview) by the PPA
// into a small buffer and handed to an inference task on core 0 through a 1-slot handoff.
#define DET_W           640
#define DET_H           360
#define DET_SCALE       2
#define DET_FRAME_EVERY 1
#define FACE_HOLD_MS    800  // reuse the last face for this long when the detector misses it
#define FACE_SMOOTH     0.4f // weight of a new detection blended into the tracked face

static std::atomic<bool> kiss_sensing_enabled{false};
static std::atomic<bool> det_buf_busy{false};
static uint8_t* det_buf                = nullptr;
static const size_t det_buf_size       = DET_W * DET_H * 2;  // RGB565, 460800 = 3600 * 128
static SemaphoreHandle_t det_frame_sem = nullptr;
static TaskHandle_t det_task_handle    = nullptr;
static std::atomic<uint32_t> det_seq{0};  // id of the frame in det_buf
static std::atomic<uint32_t> det_handoff_ms{0};  // when det_buf was filled

// Full-resolution copies of the last few analysed frames, so the kiss photo can be the exact frame where the
// pucker was last seen (the decision comes a few frames later)
#define RING_N 5
#define RING_FRAME_SIZE (1280 * 720 * 2)
static uint8_t* ring_buf[RING_N] = {};
static uint32_t ring_id[RING_N]  = {};
static std::mutex ring_mutex;
static bool ring_ok = false;
static std::atomic<bool> ring_armed{false};
static std::atomic<uint32_t> ring_keep_id{0};  // photo candidate: never overwritten while kept  // copy frames into the ring only while a pucker may be happening

extern void kiss_mic_listener_set_enable(bool enable);

// Face detector confidence threshold, set from the UI; applied by the inference task between runs
static std::atomic<float> face_thr_req{-1.0f};
void kiss_face_threshold_apply(float thr)
{
    face_thr_req = thr;
}


// Measure lip width/height from colour inside a box around the mouth keypoints of the detection image.
// Lips are redder relative to green than skin: threshold (r - g) with Otsu inside the box, then take the
// contiguous run of lip columns/rows around the mouth centre.
static void measure_lips(const uint16_t* img, int img_w, int img_h, hal::HalBase::FaceDet_t& f)
{
    // Keypoints are in camera px; work in detection px
    float px[5], py[5];
    for (int i = 0; i < 5; i++) {
        px[i] = f.kp[i][0] / DET_SCALE;
        py[i] = f.kp[i][1] / DET_SCALE;
    }
    int idx[5] = {0, 1, 2, 3, 4};
    std::sort(idx, idx + 5, [&](int a, int b) { return py[a] < py[b]; });
    float ex = px[idx[1]] - px[idx[0]], ey = py[idx[1]] - py[idx[0]];
    float d  = sqrtf(ex * ex + ey * ey);
    if (d < 12) {
        return;
    }
    float cx = 0.5f * (px[idx[3]] + px[idx[4]]);
    float cy = 0.5f * (py[idx[3]] + py[idx[4]]);
    int x0 = std::max(0, (int)(cx - 0.9f * d)), x1 = std::min(img_w - 1, (int)(cx + 0.9f * d));
    int y0 = std::max(0, (int)(cy - 0.45f * d)), y1 = std::min(img_h - 1, (int)(cy + 0.5f * d));
    int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
    if (bw < 8 || bh < 6) {
        return;
    }

    static std::vector<uint8_t> av;
    av.resize(bw * bh);
    int hist[256] = {0};
    for (int y = 0; y < bh; y++) {
        const uint16_t* row = img + (y0 + y) * img_w + x0;
        for (int x = 0; x < bw; x++) {
            uint16_t v = row[x];
            int r      = ((v >> 11) & 0x1F) << 3;
            int g      = ((v >> 5) & 0x3F) << 2;
            int a      = (r - g + 256) >> 1;  // 0..255
            av[y * bw + x] = (uint8_t)a;
            hist[a]++;
        }
    }
    // Otsu threshold
    int total = bw * bh;
    double sum = 0;
    for (int i = 0; i < 256; i++) sum += (double)i * hist[i];
    double sumB = 0, best = -1;
    int wB = 0, thr = 128;
    for (int t = 0; t < 256; t++) {
        wB += hist[t];
        if (wB == 0) continue;
        int wF = total - wB;
        if (wF == 0) break;
        sumB += (double)t * hist[t];
        double mB = sumB / wB, mF = (sum - sumB) / wF;
        double between = (double)wB * wF * (mB - mF) * (mB - mF);
        if (between > best) {
            best = between;
            thr  = t;
        }
    }

    static std::vector<int> colc, rowc;
    colc.assign(bw, 0);
    rowc.assign(bh, 0);
    int lip_px = 0;
    for (int y = 0; y < bh; y++) {
        for (int x = 0; x < bw; x++) {
            if (av[y * bw + x] > thr) {
                colc[x]++;
                rowc[y]++;
                lip_px++;
            }
        }
    }
    float frac = (float)lip_px / total;
    if (frac < 0.03f || frac > 0.6f) {
        return;
    }

    auto run_extent = [](const std::vector<int>& c, int centre, int min_count) -> int {
        int n = c.size();
        centre = std::clamp(centre, 0, n - 1);
        // nearest lip bin to the centre
        int start = -1;
        for (int k = 0; k < n && start < 0; k++) {
            if (centre - k >= 0 && c[centre - k] >= min_count) start = centre - k;
            else if (centre + k < n && c[centre + k] >= min_count) start = centre + k;
        }
        if (start < 0) return 0;
        int lo = start, hi = start, gap = 0;
        for (int i = start - 1; i >= 0; i--) {
            if (c[i] >= min_count) { lo = i; gap = 0; } else if (++gap > 2) break;
        }
        gap = 0;
        for (int i = start + 1; i < n; i++) {
            if (c[i] >= min_count) { hi = i; gap = 0; } else if (++gap > 2) break;
        }
        return hi - lo + 1;
    };
    int maxc = *std::max_element(colc.begin(), colc.end());
    int maxr = *std::max_element(rowc.begin(), rowc.end());
    int w    = run_extent(colc, (int)cx - x0, std::max(2, maxc / 5));
    int h    = run_extent(rowc, (int)cy - y0, std::max(2, maxr / 5));
    if (w < 4 || h < 2 || w >= bw - 1) {
        return;
    }
    f.lipValid = true;
    f.lipW     = w * DET_SCALE;
    f.lipH     = h * DET_SCALE;
}

static void face_inference_task(void* arg)
{
    mclog::tagInfo(TAG, "face inference task start");
    HumanFaceDetect* detector = new HumanFaceDetect();
    // Default 0.5 confidence lost the face on most frames, often while puckering or with a hand near the
    // mouth; accept weaker detections in both stages (the largest face is still the one tracked)
    float face_thr = GetHAL()->getFaceDetThreshold();
    detector->set_score_thr(face_thr, 0);
    detector->set_score_thr(face_thr, 1);
    uint32_t fps_window_start = 0;
    int fps_count             = 0;
    bool logged_kp_order      = false;
    hal::HalBase::FaceDet_t last_face;
    uint32_t last_face_ms = 0;

    while (true) {
        if (xSemaphoreTake(det_frame_sem, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        uint32_t frame_time = esp_timer_get_time() / 1000;
        uint32_t frame_seq  = det_seq;  // read now: a new frame may be handed off once det_buf is released
        uint32_t wait_ms    = frame_time - det_handoff_ms;

        dl::image::img_t img = {
            .data     = det_buf,
            .width    = DET_W,
            .height   = DET_H,
            .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE,
        };
        float thr_req = face_thr_req.exchange(-1.0f);
        if (thr_req > 0 && thr_req != face_thr) {
            face_thr = thr_req;
            detector->set_score_thr(face_thr, 0);
            detector->set_score_thr(face_thr, 1);
        }
        auto& results = detector->run(img);

        std::vector<hal::HalBase::FaceDet_t> faces;
        for (auto& r : results) {
            if (r.box.size() < 4) {
                continue;
            }
            hal::HalBase::FaceDet_t f;
            f.x     = r.box[0] * DET_SCALE;
            f.y     = r.box[1] * DET_SCALE;
            f.w     = (r.box[2] - r.box[0]) * DET_SCALE;
            f.h     = (r.box[3] - r.box[1]) * DET_SCALE;
            f.score = r.score;
            for (int k = 0; k < 5 && (size_t)(k * 2 + 1) < r.keypoint.size(); k++) {
                f.kp[k][0] = r.keypoint[k * 2] * DET_SCALE;
                f.kp[k][1] = r.keypoint[k * 2 + 1] * DET_SCALE;
            }
            if (!logged_kp_order && r.keypoint.size() >= 10) {
                logged_kp_order = true;
                ESP_LOGI(TAG, "face kp (det px): (%d,%d) (%d,%d) (%d,%d) (%d,%d) (%d,%d) box %d,%d,%d,%d score %.2f",
                         r.keypoint[0], r.keypoint[1], r.keypoint[2], r.keypoint[3], r.keypoint[4], r.keypoint[5],
                         r.keypoint[6], r.keypoint[7], r.keypoint[8], r.keypoint[9], r.box[0], r.box[1], r.box[2],
                         r.box[3], r.score);
            }
            // Steady the tracked face: its box and keypoints jitter by 10-20% between frames even when the head
            // is still, which moved the lip measurement window around. A detection close to the tracked face is
            // blended into it; a far or much different one restarts the track.
            if (last_face_ms && frame_time - last_face_ms < FACE_HOLD_MS) {
                float cx0 = last_face.x + last_face.w / 2, cy0 = last_face.y + last_face.h / 2;
                float cx1 = f.x + f.w / 2, cy1 = f.y + f.h / 2;
                float near = 0.25f * last_face.w;
                float size = f.w / std::max(1.0f, last_face.w);
                if (std::fabs(cx1 - cx0) < near && std::fabs(cy1 - cy0) < near && size > 0.7f && size < 1.4f) {
                    const float a = FACE_SMOOTH;
                    f.x = last_face.x + a * (f.x - last_face.x);
                    f.y = last_face.y + a * (f.y - last_face.y);
                    f.w = last_face.w + a * (f.w - last_face.w);
                    f.h = last_face.h + a * (f.h - last_face.h);
                    for (int k = 0; k < 5; k++) {
                        f.kp[k][0] = last_face.kp[k][0] + a * (f.kp[k][0] - last_face.kp[k][0]);
                        f.kp[k][1] = last_face.kp[k][1] + a * (f.kp[k][1] - last_face.kp[k][1]);
                    }
                }
            }
            measure_lips((const uint16_t*)det_buf, DET_W, DET_H, f);
            faces.push_back(f);
        }
        int detected = (int)faces.size();
        if (!faces.empty()) {
            auto best = std::max_element(faces.begin(), faces.end(), [](const auto& a, const auto& b) {
                return a.w * a.h < b.w * b.h;
            });
            last_face    = *best;
            last_face_ms = frame_time;
        } else if (last_face_ms && frame_time - last_face_ms < FACE_HOLD_MS) {
            // Missed detection: measure the lips where the face was a moment ago
            hal::HalBase::FaceDet_t f = last_face;
            f.held     = true;
            f.lipValid = false;
            measure_lips((const uint16_t*)det_buf, DET_W, DET_H, f);
            faces.push_back(f);
        }

        det_buf_busy = false;

        uint32_t now = esp_timer_get_time() / 1000;
        fps_count++;
        float fps = -1;
        if (fps_window_start == 0) {
            fps_window_start = now;
        } else if (now - fps_window_start >= 2000) {
            fps              = fps_count * 1000.0f / (now - fps_window_start);
            fps_window_start = now;
            fps_count        = 0;
            ESP_LOGI(TAG, "face det %.1f fps, %d face(s)%s, last run %lu ms (waited %lu ms)", fps, detected,
                     faces.size() > (size_t)detected ? " +held" : "",
                     (unsigned long)(now - frame_time), (unsigned long)wait_ms);
        }

        {
            auto& vd = GetHAL()->visionData;
            std::lock_guard<std::mutex> lock(vd.mutex);
            vd.faces  = std::move(faces);
            vd.timeMs = frame_time;
            vd.frameId = frame_seq;
            if (fps >= 0) {
                vd.fps = fps;
            }
        }

        // Let lower priority work (and the idle task) on core 0 breathe
        vTaskDelay(1);
    }
}

// The frame ring takes ~9 MB of PSRAM, so it only exists while Kiss mode is on (photo review needs the room)
static void ring_free_locked()
{
    for (int i = 0; i < RING_N; i++) {
        if (ring_buf[i]) heap_caps_free(ring_buf[i]);
        ring_buf[i] = nullptr;
        ring_id[i]  = 0;
    }
    ring_ok = false;
}

static void ring_alloc()
{
    std::lock_guard<std::mutex> lock(ring_mutex);
    if (ring_ok) {
        return;
    }
    bool ok = true;
    for (int i = 0; i < RING_N && ok; i++) {
        ring_buf[i] = (uint8_t*)heap_caps_aligned_calloc(128, RING_FRAME_SIZE, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
        ok          = ring_buf[i] != nullptr;
    }
    if (!ok) {
        ring_free_locked();
    }
    ring_ok = ok;
    ESP_LOGI(TAG, "frame ring %s, free PSRAM %u", ok ? "ready" : "alloc FAILED",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

static void ring_release()
{
    std::lock_guard<std::mutex> lock(ring_mutex);
    if (ring_ok) {
        ring_free_locked();
        ESP_LOGI(TAG, "frame ring freed, free PSRAM %u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    }
}

static void ensure_face_inference_ready()
{
    if (det_buf == nullptr) {
        det_buf = (uint8_t*)heap_caps_aligned_calloc(128, det_buf_size, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
        if (det_buf == nullptr) {
            ESP_LOGE(TAG, "det buf alloc failed");
            return;
        }
    }
    if (det_frame_sem == nullptr) {
        det_frame_sem = xSemaphoreCreateBinary();
    }
    if (det_task_handle == nullptr) {
        // Internal-RAM stack: model loading touches flash, which asserts if the stack is in PSRAM
        ESP_LOGI(TAG, "free internal heap before face_det task: %u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        // Priority 5, above LVGL (4): a frame is analysed as soon as it arrives instead of waiting for a screen
        // render to finish (that wait halved the detection rate and delayed every result)
        if (xTaskCreatePinnedToCore(face_inference_task, "face_det", 24 * 1024, NULL, 5, &det_task_handle, 0) != pdPASS) {
            ESP_LOGE(TAG, "face_det task create failed");
            det_task_handle = nullptr;
        }
    }
}

/* ------------------------------- Kiss photos ------------------------------ */
// captureKissFrame() asks the camera loop to PPA-copy the next frame (mirrored, like the preview) into a
// snapshot buffer. saveKissFrame() hands that snapshot to a writer task on core 0, which encodes it with the
// P4's hardware JPEG encoder and writes /sd/kiss/photos/kiss_YYYYMMDD_HHMMSS_<label>.jpg.
#define SNAP_SIZE (CAMERA_WIDTH * CAMERA_HEIGHT * 2)  // RGB565, 1843200 = 14400 * 128

// In Kiss mode the live preview is a small corner view (the UI shows kiss photos big instead), so LVGL
// renders ~1/7 of the pixels per frame and the camera loop / face detection run faster
#define PREVIEW_SMALL_W     480
#define PREVIEW_SMALL_H     270
#define PREVIEW_SMALL_SCALE 0.375f  // 1280x720 -> 480x270
static std::atomic<bool> preview_small{false};

static std::atomic<bool> snap_requested{false};
static std::atomic<bool> snap_taken{false};  // snap_buf holds a frame
static std::atomic<bool> snap_ready{false};
static std::atomic<bool> snap_saving{false};
static uint8_t* snap_buf             = nullptr;
static QueueHandle_t photo_queue     = nullptr;  // holds a label (char[24])
static std::mutex photo_mutex;
static std::string last_photo;

static void set_last_photo(const std::string& s)
{
    std::lock_guard<std::mutex> lock(photo_mutex);
    last_photo = s;
}

// SD card, shared by the photo writer and the printer's story picker. Layout:
//   /sd/kiss/photos/   kiss photos (written here)
//   /sd/kiss/stories/  text files, one is picked at random for each kiss ticket
static std::mutex sd_mutex;
static bool sd_mounted = false;
static esp_err_t sd_mount_err = ESP_OK;

bool kiss_sd_mount()
{
    std::lock_guard<std::mutex> lock(sd_mutex);
    if (!sd_mounted) {
        esp_err_t err = bsp_sdcard_init((char*)"/sd", 5);
        sd_mounted    = (err == ESP_OK || err == ESP_ERR_INVALID_STATE);
        sd_mount_err  = err;
        if (!sd_mounted) {
            ESP_LOGE(TAG, "sd card mount failed: %s", esp_err_to_name(err));
            return false;
        }
        mkdir("/sd/kiss", 0775);
        mkdir("/sd/kiss/photos", 0775);
        mkdir("/sd/kiss/stories", 0775);
    }
    return true;
}

void kiss_sd_unmount()  // after a write error: the card may have been removed, remount next time
{
    std::lock_guard<std::mutex> lock(sd_mutex);
    if (sd_mounted) {
        bsp_sdcard_deinit((char*)"/sd");
        sd_mounted = false;
    }
}

static void kiss_photo_task(void* arg)
{
    jpeg_encoder_handle_t encoder = nullptr;
    jpeg_encode_engine_cfg_t eng_cfg = {.intr_priority = 0, .timeout_ms = 500};
    if (jpeg_new_encoder_engine(&eng_cfg, &encoder) != ESP_OK) {
        ESP_LOGE(TAG, "jpeg encoder init failed");
        set_last_photo("JPEG encoder failed");
        vTaskDelete(NULL);
        return;
    }
    jpeg_encode_memory_alloc_cfg_t out_mem = {.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER};
    size_t out_cap   = 0;
    uint8_t* out_buf = (uint8_t*)jpeg_alloc_encoder_mem(512 * 1024, &out_mem, &out_cap);

    char label[24];

    while (true) {
        if (xQueueReceive(photo_queue, label, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (!snap_ready || out_buf == nullptr) {
            snap_saving = false;
            continue;
        }

        if (!kiss_sd_mount()) {
            // ESP_FAIL = card answered but has no FAT filesystem (exFAT cards are not supported by IDF)
            set_last_photo(sd_mount_err == ESP_FAIL ? "SD card not FAT32" : "No SD card");
            snap_saving = false;
            continue;
        }
        jpeg_encode_cfg_t cfg = {
            .height        = CAMERA_HEIGHT,
            .width         = CAMERA_WIDTH,
            .src_type      = JPEG_ENCODE_IN_FORMAT_RGB565,
            .sub_sample    = JPEG_DOWN_SAMPLING_YUV420,
            .image_quality = 85,
        };
        uint32_t jpg_size = 0;
        uint32_t t0       = esp_timer_get_time() / 1000;
        esp_err_t err     = jpeg_encoder_process(encoder, &cfg, snap_buf, SNAP_SIZE, out_buf, out_cap, &jpg_size);
        snap_ready        = false;
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "jpeg encode failed: %s", esp_err_to_name(err));
            set_last_photo("JPEG encode failed");
            snap_saving = false;
            continue;
        }

        // Name by wall-clock time (system time is synced from the RTC at boot): kiss_YYYYMMDD_HHMMSS_<label>.jpg,
        // with a _2, _3... suffix if two kisses land in the same second
        char stamp[24];
        time_t now_t = time(nullptr);
        struct tm now_tm;
        localtime_r(&now_t, &now_tm);
        strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &now_tm);
        char path[80];
        snprintf(path, sizeof(path), "/sd/kiss/photos/kiss_%s_%s.jpg", stamp, label);
        struct stat st;
        for (int n = 2; stat(path, &st) == 0 && n < 100; n++) {
            snprintf(path, sizeof(path), "/sd/kiss/photos/kiss_%s_%s_%d.jpg", stamp, label, n);
        }
        FILE* f = fopen(path, "wb");
        if (f == nullptr) {
            ESP_LOGE(TAG, "open %s failed", path);
            set_last_photo("SD write failed");
            kiss_sd_unmount();
            snap_saving = false;
            continue;
        }
        size_t written = fwrite(out_buf, 1, jpg_size, f);
        fclose(f);
        uint32_t t1 = esp_timer_get_time() / 1000;
        if (written != jpg_size) {
            ESP_LOGE(TAG, "short write %s", path);
            set_last_photo("SD write failed");
        } else {
            ESP_LOGI(TAG, "saved %s (%lu bytes, %lu ms)", path, (unsigned long)jpg_size, (unsigned long)(t1 - t0));
            set_last_photo(path + 16);  // drop "/sd/kiss/photos/"
        }
        snap_saving = false;
    }
}

void HalEsp32::captureKissFrame()
{
    if (snap_saving) {
        return;  // previous photo still being written
    }
    if (snap_buf == nullptr) {
        snap_buf = (uint8_t*)heap_caps_aligned_calloc(128, SNAP_SIZE, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
        if (snap_buf == nullptr) {
            ESP_LOGE(TAG, "snapshot buffer alloc failed");
            return;
        }
    }
    snap_ready     = false;
    snap_requested = true;
}

void HalEsp32::setKissFrameCapture(bool on)
{
    ring_armed = on;
}

void HalEsp32::keepKissFrame(uint32_t frameId)
{
    ring_keep_id = frameId;
}

void HalEsp32::holdKissFrame(uint32_t frameId)
{
    if (snap_saving) {
        return;  // previous photo still being written
    }
    if (snap_buf == nullptr) {
        snap_buf = (uint8_t*)heap_caps_aligned_calloc(128, SNAP_SIZE, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
        if (snap_buf == nullptr) {
            ESP_LOGE(TAG, "snapshot buffer alloc failed");
            return;
        }
    }
    {
        std::lock_guard<std::mutex> lock(ring_mutex);
        for (int i = 0; ring_ok && i < RING_N; i++) {
            if (ring_id[i] == frameId && frameId != 0) {
                // Mirror while copying, to match the preview and the other photos
                const uint16_t* src = (const uint16_t*)ring_buf[i];
                uint16_t* dst       = (uint16_t*)snap_buf;
                for (int y = 0; y < CAMERA_HEIGHT; y++) {
                    const uint16_t* s = src + y * CAMERA_WIDTH;
                    uint16_t* d       = dst + y * CAMERA_WIDTH + CAMERA_WIDTH - 1;
                    for (int x = 0; x < CAMERA_WIDTH; x++) {
                        *d-- = *s++;
                    }
                }
                snap_ready = true;
                snap_taken = true;
                ESP_LOGI(TAG, "kiss photo: frame %lu (latest %lu)", (unsigned long)frameId,
                         (unsigned long)(uint32_t)det_seq);
                return;
            }
        }
    }
    ESP_LOGW(TAG, "kiss photo: frame %lu no longer kept (latest %lu), using the current frame",
             (unsigned long)frameId, (unsigned long)(uint32_t)det_seq);
    captureKissFrame();
}

void HalEsp32::saveKissFrame(const std::string& label)
{
    if (photo_queue == nullptr) {
        photo_queue = xQueueCreate(1, 24);
        xTaskCreatePinnedToCore(kiss_photo_task, "kiss_photo", 6 * 1024, NULL, 1, NULL, 0);
    }
    if (!snap_ready || snap_saving) {
        ESP_LOGW(TAG, "no kiss frame to save");
        return;
    }
    char buf[24] = {0};
    strncpy(buf, label.c_str(), sizeof(buf) - 1);
    snap_saving = true;
    if (xQueueSend(photo_queue, buf, 0) != pdTRUE) {
        snap_saving = false;
    }
}

const uint8_t* HalEsp32::getKissFrame()
{
    return snap_taken ? snap_buf : nullptr;
}

/* ------------------------------ Photo review ------------------------------ */
static bool has_jpg_ext(const char* name)
{
    size_t n = strlen(name);
    return n > 4 && strcasecmp(name + n - 4, ".jpg") == 0;
}

static void list_jpgs(const char* dir_path, std::vector<std::string>& out)
{
    DIR* dir = opendir(dir_path);
    if (dir == nullptr) {
        return;
    }
    while (struct dirent* e = readdir(dir)) {
        if (e->d_type == DT_REG && e->d_name[0] != '.' && has_jpg_ext(e->d_name)) {
            out.push_back(std::string(dir_path) + "/" + e->d_name);
        }
    }
    closedir(dir);
}

std::vector<std::string> HalEsp32::listKissPhotos()
{
    std::vector<std::string> files;
    if (!kiss_sd_mount()) {
        return files;
    }
    list_jpgs("/sd/kiss", files);  // photos saved before the photos/ folder existed
    list_jpgs("/sd/kiss/photos", files);
    // Names start with kiss_YYYYMMDD_HHMMSS, so sorting by file name is oldest first
    std::sort(files.begin(), files.end(), [](const std::string& a, const std::string& b) {
        return a.substr(a.rfind('/')) < b.substr(b.rfind('/'));
    });
    mclog::tagInfo(TAG, "review: {} photos", files.size());
    return files;
}

// Review decode buffers (~2.3 MB PSRAM): only needed while reviewing, freed when Kiss mode turns on so the
// frame ring has room
static jpeg_decoder_handle_t decoder = nullptr;
static uint8_t* in_buf               = nullptr;
static size_t in_cap                 = 0;
static uint8_t* out_buf              = nullptr;
static size_t out_cap                = 0;

static void review_buffers_free()
{
    if (in_buf) heap_caps_free(in_buf);
    if (out_buf) heap_caps_free(out_buf);
    in_buf  = nullptr;
    out_buf = nullptr;
    in_cap = out_cap = 0;
}

int HalEsp32::deleteKissPhotos()
{
    int n = 0;
    for (auto& path : listKissPhotos()) {
        if (unlink(path.c_str()) == 0) {
            n++;
        } else {
            ESP_LOGE(TAG, "delete failed: %s", path.c_str());
        }
    }
    ESP_LOGI(TAG, "deleted %d photos", n);
    return n;
}

const uint8_t* HalEsp32::loadKissPhoto(const std::string& path, int& w, int& h)
{
    const size_t max_in = 512 * 1024;  // photos are ~150 KB

    if (decoder == nullptr) {
        jpeg_decode_engine_cfg_t eng = {.intr_priority = 0, .timeout_ms = 1000};
        if (jpeg_new_decoder_engine(&eng, &decoder) != ESP_OK) {
            ESP_LOGE(TAG, "jpeg decoder init failed");
            return nullptr;
        }
    }
    // Allocate (or retry) the buffers; never use them if missing
    jpeg_decode_memory_alloc_cfg_t in_mem  = {.buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER};
    jpeg_decode_memory_alloc_cfg_t out_mem = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    if (in_buf == nullptr) {
        in_buf = (uint8_t*)jpeg_alloc_decoder_mem(max_in, &in_mem, &in_cap);
    }
    if (out_buf == nullptr) {
        out_buf = (uint8_t*)jpeg_alloc_decoder_mem(CAMERA_WIDTH * CAMERA_HEIGHT * 2, &out_mem, &out_cap);
    }
    if (in_buf == nullptr || out_buf == nullptr) {
        ESP_LOGE(TAG, "jpeg decoder buffers alloc failed, free PSRAM %u",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        return nullptr;
    }
    if (!kiss_sd_mount()) {
        return nullptr;
    }

    uint32_t t0 = esp_timer_get_time() / 1000;
    FILE* f     = fopen(path.c_str(), "rb");
    if (f == nullptr) {
        ESP_LOGE(TAG, "review: can't open %s", path.c_str());
        return nullptr;
    }
    size_t n = fread(in_buf, 1, in_cap, f);
    fclose(f);
    if (n == 0 || n >= in_cap) {
        ESP_LOGE(TAG, "review: %s is empty or too big", path.c_str());
        return nullptr;
    }

    jpeg_decode_picture_info_t info;
    if (jpeg_decoder_get_info(in_buf, n, &info) != ESP_OK || info.width > CAMERA_WIDTH ||
        info.height > CAMERA_HEIGHT) {
        ESP_LOGE(TAG, "review: %s is not a photo this device can show", path.c_str());
        return nullptr;
    }
    jpeg_decode_cfg_t cfg = {
        .output_format = JPEG_DECODE_OUT_FORMAT_RGB565,
        .rgb_order     = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,
        .conv_std      = JPEG_YUV_RGB_CONV_STD_BT601,
    };
    uint32_t out_size = 0;
    if (jpeg_decoder_process(decoder, &cfg, in_buf, n, out_buf, out_cap, &out_size) != ESP_OK) {
        ESP_LOGE(TAG, "review: decode failed for %s", path.c_str());
        return nullptr;
    }
    w = info.width;
    h = info.height;

    // Colour check for the log: mean R and B over a centre patch (skin and indoor light are usually R > B)
    {
        const uint16_t* px = (const uint16_t*)out_buf;
        uint32_t r = 0, b = 0, cnt = 0;
        for (int y = h / 4; y < h * 3 / 4; y += 8) {
            for (int x = w / 4; x < w * 3 / 4; x += 8) {
                uint16_t p = px[y * w + x];
                r += (p >> 11) & 0x1F;
                b += p & 0x1F;
                cnt++;
            }
        }
        ESP_LOGI(TAG, "review: %s %dx%d, %u bytes, %lu ms, mean R %lu B %lu", path.c_str(), w, h, (unsigned)n,
                 (unsigned long)(esp_timer_get_time() / 1000 - t0), (unsigned long)(r / cnt),
                 (unsigned long)(b / cnt));
    }
    return out_buf;
}

std::string HalEsp32::getLastKissPhoto()
{
    std::lock_guard<std::mutex> lock(photo_mutex);
    return last_photo;
}

void HalEsp32::setKissSensingEnable(bool enable)
{
    mclog::tagInfo(TAG, "kiss sensing: {}", enable);
    if (enable) {
        ensure_face_inference_ready();
    }
    kiss_sensing_enabled = enable;
    preview_small        = enable;
    if (enable) {
        review_buffers_free();  // review is closed while Kiss mode is on
        ring_alloc();
    } else {
        ring_release();
    }
    if (!enable) {
        std::lock_guard<std::mutex> lock(visionData.mutex);
        visionData.faces.clear();
    }
    kiss_mic_listener_set_enable(enable);
}

static bool cam_is_initial = false;
static cam_t* camera       = NULL;

void app_camera_display(void* arg)
{
    /* camera config */
    static esp_video_init_csi_config_t csi_config = {
        .sccb_config =
            {
                .init_sccb  = false,
                .i2c_handle = NULL,
                .freq       = 400000,  // TAB5_MIPI_CSI_SCCB_I2C_FREQ,
            },
        .reset_pin = -1,  // TAB5_MIPI_CSI_CAM_SENSOR_RESET_PIN,
        .pwdn_pin  = -1,  // TAB5_MIPI_CSI_CAM_SENSOR_PWDN_PIN,
    };
    csi_config.sccb_config.i2c_handle = bsp_i2c_get_handle();

    esp_video_init_config_t cam_config = {
        .csi  = &csi_config,  // Point to CSI config
        .dvp  = NULL,         // No DVP configuration
        .jpeg = NULL,         // No JPEG configuration
    };

    if (!cam_is_initial) {
        camera = (cam_t*)malloc(sizeof(cam_t));
        printf("\n============= video init ==============\n");
        cam_is_initial = true;
        ESP_ERROR_CHECK(esp_video_init(&cam_config));
        printf("\n============= video open ==============\n");
        int video_cam_fd = app_video_open(CAM_DEV_PATH, EXAMPLE_VIDEO_FMT_RGB565);
        if (video_cam_fd < 0) {
            ESP_LOGE(TAG, "video cam open failed");
            return;
        }
        ESP_ERROR_CHECK(new_cam(video_cam_fd, &camera));
    }

    struct v4l2_buffer buf;

    /* */
    uint16_t screen_width  = 1280;  // 640;//lcd_height();
    uint16_t screen_height = 720;   // 480;//lcd_width();
    uint8_t* img_show_data = NULL;
    uint32_t img_show_size = screen_width * screen_height * 2;
    // uint32_t img_offset = 280 * 720 * 2;
    uint32_t img_offset = 0;
    static image_t* img_show;  // 初始化静态变量时不能使用非常量表达式
    if (img_show == NULL) {
        img_show    = (image_t*)malloc(sizeof(image_t));
        img_show->w = 720,            // screen_width;
                                      // img_show->h = 720, // screen_height;
            img_show->h      = 1280,  // screen_height;
            img_show->pixfmt = PIXFORMAT_RGB565;
        img_show->size       = img_show->w * img_show->h * img_show->bpp;
        img_show_data        = (uint8_t*)heap_caps_calloc(img_show_size, 1, MALLOC_CAP_DMA | MALLOC_CAP_SPIRAM);
        img_show->data       = img_show_data + img_offset;
        if (img_show->data == NULL) {
            ESP_LOGE(TAG, "malloc for img_show->data failed");
        }
    }

    ppa_client_handle_t ppa_srm_handle = NULL;
    ppa_client_config_t ppa_srm_config = {
        .oper_type             = PPA_OPERATION_SRM,
        .max_pending_trans_num = 1,
    };
    ESP_ERROR_CHECK(ppa_register_client(&ppa_srm_config, &ppa_srm_handle));

    int task_control       = 0;
    uint32_t frame_counter = 0;
    // Loop timing breakdown (ms, summed over the 5 s log window)
    uint32_t tm_dq = 0, tm_sense = 0, tm_prev = 0, tm_rest = 0, n_prev = 0;
    while (1) {
        memset(&buf, 0, sizeof(buf));
        buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = MEMORY_TYPE;
        uint32_t t_a = esp_timer_get_time() / 1000;
        if (ioctl(camera->fd, VIDIOC_DQBUF, &buf) != 0) {
            ESP_LOGE(TAG, "failed to receive video frame");
            break;
        }
        uint32_t t_b = esp_timer_get_time() / 1000;
        tm_dq += t_b - t_a;

        ppa_srm_oper_config_t srm_config = {.in             = {.buffer         = camera->buffer[buf.index],
                                                               .pic_w          = 1280,
                                                               .pic_h          = 720,
                                                               .block_w        = 1280,
                                                               .block_h        = 720,
                                                               .block_offset_x = 0,
                                                               .block_offset_y = 0,
                                                               .srm_cm         = PPA_SRM_COLOR_MODE_RGB565},
                                            .out            = {.buffer         = img_show_data,
                                                               .buffer_size    = img_show_size,
                                                               .pic_w          = 1280,
                                                               .pic_h          = 720,
                                                               .block_offset_x = 0,
                                                               .block_offset_y = 0,
                                                               .srm_cm         = PPA_SRM_COLOR_MODE_RGB565},
                                            .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
                                            .scale_x        = 1,
                                            .scale_y        = 1,
                                            .mirror_x       = true,
                                            .mirror_y       = false,
                                            .rgb_swap       = false,
                                            .byte_swap      = false,
                                            .mode           = PPA_TRANS_MODE_BLOCKING};

        // Kiss photo snapshot (full resolution, mirrored like the preview)
        if (snap_requested && snap_buf != nullptr && !snap_saving) {
            ppa_srm_oper_config_t snap_config = srm_config;
            snap_config.out.buffer            = snap_buf;
            snap_config.out.buffer_size       = SNAP_SIZE;
            if (ppa_do_scale_rotate_mirror(ppa_srm_handle, &snap_config) == ESP_OK) {
                snap_ready = true;
                snap_taken = true;
            }
            snap_requested = false;
        }

        // Kiss sensing: downscale (and mirror, like the preview) every Nth frame for face detection
        frame_counter++;
        {
            static uint32_t cam_fps_t0 = 0, cam_fps_n = 0;
            uint32_t t = esp_timer_get_time() / 1000;
            cam_fps_n++;
            if (cam_fps_t0 == 0) cam_fps_t0 = t;
            if (t - cam_fps_t0 >= 5000) {
                ESP_LOGI(TAG, "camera loop %.1f fps (per frame: wait %lu, sensing %lu, preview %lu, rest %lu ms; preview drawn %lu/%lu)",
                         cam_fps_n * 1000.0f / (t - cam_fps_t0), (unsigned long)(tm_dq / cam_fps_n),
                         (unsigned long)(tm_sense / cam_fps_n), (unsigned long)(tm_prev / cam_fps_n),
                         (unsigned long)(tm_rest / cam_fps_n), (unsigned long)n_prev, (unsigned long)cam_fps_n);
                cam_fps_t0 = t;
                cam_fps_n  = 0;
                tm_dq = tm_sense = tm_prev = tm_rest = n_prev = 0;
            }
        }
        if (kiss_sensing_enabled && det_buf != nullptr && (frame_counter % DET_FRAME_EVERY) == 0 && !det_buf_busy) {
            ppa_srm_oper_config_t det_config = {.in             = {.buffer         = camera->buffer[buf.index],
                                                                   .pic_w          = 1280,
                                                                   .pic_h          = 720,
                                                                   .block_w        = 1280,
                                                                   .block_h        = 720,
                                                                   .block_offset_x = 0,
                                                                   .block_offset_y = 0,
                                                                   .srm_cm         = PPA_SRM_COLOR_MODE_RGB565},
                                                .out            = {.buffer         = det_buf,
                                                                   .buffer_size    = det_buf_size,
                                                                   .pic_w          = DET_W,
                                                                   .pic_h          = DET_H,
                                                                   .block_offset_x = 0,
                                                                   .block_offset_y = 0,
                                                                   .srm_cm         = PPA_SRM_COLOR_MODE_RGB565},
                                                .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
                                                .scale_x        = 1.0f / DET_SCALE,
                                                .scale_y        = 1.0f / DET_SCALE,
                                                .mirror_x       = true,
                                                .mirror_y       = false,
                                                .rgb_swap       = false,
                                                .byte_swap      = false,
                                                .mode           = PPA_TRANS_MODE_BLOCKING};
            if (ppa_do_scale_rotate_mirror(ppa_srm_handle, &det_config) == ESP_OK) {
                uint32_t seq = det_seq + 1;
                {
                    std::lock_guard<std::mutex> lock(ring_mutex);
                    if (ring_ok && ring_armed) {
                    // Plain CPU copy of the raw (unmirrored) frame: a PPA mirror-copy of a full frame took ~60 ms
                    // here and halved the camera loop. The mirror is done once, when a frame becomes the photo.
                    // Oldest slot that isn't the kept photo candidate (the release is confirmed several frames
                    // after the photo frame, which a plain round-robin had already overwritten)
                    int slot = -1;
                    for (int i = 0; i < RING_N; i++) {
                        if (ring_id[i] != 0 && ring_id[i] == ring_keep_id) continue;
                        if (slot < 0 || ring_id[i] < ring_id[slot]) slot = i;
                    }
                    esp_cache_msync(camera->buffer[buf.index], RING_FRAME_SIZE,
                                    ESP_CACHE_MSYNC_FLAG_DIR_M2C);  // frame buffers are cache-line aligned
                    memcpy(ring_buf[slot], camera->buffer[buf.index], RING_FRAME_SIZE);
                    ring_id[slot] = seq;
                    }
                }
                det_seq        = seq;
                det_handoff_ms = esp_timer_get_time() / 1000;
                det_buf_busy   = true;
                xSemaphoreGive(det_frame_sem);
            }
        }

        uint32_t t_c = esp_timer_get_time() / 1000;
        tm_sense += t_c - t_b;
        // Preview: in kiss mode don't wait for LVGL (a full-screen render takes ~200 ms); skip the preview
        // update if the display is busy so face detection keeps getting frames. The PPA write happens under
        // the display lock so LVGL never renders a half-written frame.
        if (bsp_display_lock(kiss_sensing_enabled ? 1 : 0)) {
            if (preview_small) {
                srm_config.out.pic_w = PREVIEW_SMALL_W;
                srm_config.out.pic_h = PREVIEW_SMALL_H;
                srm_config.scale_x   = PREVIEW_SMALL_SCALE;
                srm_config.scale_y   = PREVIEW_SMALL_SCALE;
                ppa_do_scale_rotate_mirror(ppa_srm_handle, &srm_config);
                lv_canvas_set_buffer(camera_canvas, img_show->data, PREVIEW_SMALL_W, PREVIEW_SMALL_H,
                                     LV_COLOR_FORMAT_RGB565);
            } else {
                ppa_do_scale_rotate_mirror(ppa_srm_handle, &srm_config);
                lv_canvas_set_buffer(camera_canvas, img_show->data, CAMERA_WIDTH, CAMERA_HEIGHT,
                                     LV_COLOR_FORMAT_RGB565);
            }
            bsp_display_unlock();
            n_prev++;
        }
        uint32_t t_d = esp_timer_get_time() / 1000;
        tm_prev += t_d - t_c;

        if (ioctl(camera->fd, VIDIOC_QBUF, &buf) != 0) {
            ESP_LOGE(TAG, "failed to free video frame");
        }

        if (xQueueReceive(queue_camera_ctrl, &task_control, 0) == pdPASS) {
            if (task_control == TASK_CONTROL_PAUSE) {
                ESP_LOGI(TAG, "task pause");
                if (xQueueReceive(queue_camera_ctrl, &task_control, portMAX_DELAY) == pdPASS) {
                    if (task_control == TASK_CONTROL_EXIT) {
                        break;
                    } else {
                        ESP_LOGI(TAG, "task resume");
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(kiss_sensing_enabled ? 2 : 10));
        tm_rest += esp_timer_get_time() / 1000 - t_d;
    }

    ESP_LOGI(TAG, "task exit");
    ppa_unregister_client(ppa_srm_handle);
    // delete human_face_detector;
    if (img_show_data) {
        heap_caps_free(img_show_data);
        img_show_data = NULL;
    }
    if (img_show) {
        heap_caps_free(img_show);
        img_show = NULL;
    }
    // close(camera->fd);

    camera_mutex.lock();
    is_camera_capturing = false;
    camera_mutex.unlock();

    vTaskDelete(NULL);
}

void HalEsp32::startCameraCapture(lv_obj_t* imgCanvas)
{
    mclog::tagInfo(TAG, "start camera capture");

    camera_canvas = imgCanvas;

    queue_camera_ctrl = xQueueCreate(10, sizeof(int));
    if (queue_camera_ctrl == NULL) {
        ESP_LOGD(TAG, "Failed to create semaphore\n");
    }

    is_camera_capturing = true;
    xTaskCreatePinnedToCore(app_camera_display, "cam", 8 * 1024, NULL, 5, NULL, 1);
}

void HalEsp32::stopCameraCapture()
{
    mclog::tagInfo(TAG, "stop camera capture");

    int control_state = 0;  // pause
    xQueueSend(queue_camera_ctrl, &control_state, portMAX_DELAY);

    control_state = 2;  // exit
    xQueueSend(queue_camera_ctrl, &control_state, portMAX_DELAY);
}

bool HalEsp32::isCameraCapturing()
{
    std::lock_guard<std::mutex> lock(camera_mutex);
    return is_camera_capturing;
}
