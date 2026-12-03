/*
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <cstdint>
#include <deque>
#include <vector>
#include <hal/hal.h>

namespace kiss {

/**
 * @brief Air kiss rule v1 (no LVGL). Feed it the HAL's vision and audio data every UI update.
 *
 * Video leads: a pucker is mouth-corner distance / eye distance dropping below 0.75x the person's own
 * resting value for at least 2 inference frames, lasting 0.15 to 1.5 s. A smack heard within the pucker
 * window +/- 0.5 s makes it a confirmed kiss; without one it is a silent kiss. A smack alone is reported
 * but not counted.
 */
class AirKissDetector {
public:
    enum class State { NoFace, Calibrating, Watching, Pucker, Cooldown };
    enum class Event { None, PuckerStart, PuckerEnd, Confirmed, Silent, SmackOnly };

    struct Point {
        float x = 0, y = 0;
    };

    struct Output {
        State state       = State::NoFace;
        bool hasFace      = false;
        hal::HalBase::FaceDet_t face;  // tracked face (camera-frame px)
        Point mouthL, mouthR, eyeL, eyeR;
        float ratio       = 0;  // current mouth/eye ratio (smoothed)
        bool lipMetric    = false;  // ratio came from lip colour (else keypoints)
        float kpRatio = 0, lipRatio = 0, lipAspect = 0;  // lipAspect = height / width
        float baseline    = 0;  // resting ratio
        float puckerLevel = 0;  // 0..1, 1 = at the pucker threshold or beyond
        float soundLevel  = 0;  // 0..1 above noise floor (0 dB .. 18 dB)
        bool micPaused    = false;
        float fps         = 0;
        int confirmedCount = 0;
        int silentCount    = 0;
        uint32_t photoFrameId = 0;
        bool puckerLikely     = false;  // mouth narrower than resting, or pucker under way: keep frames for the photo  // last frame where the pucker was still seen (valid at PuckerEnd)
    };

    void reset();

    // Returns the event that happened during this update (if any)
    Event update(uint32_t nowMs, hal::HalBase::VisionData_t& vision, hal::HalBase::AudioEvents_t& audio);

    const Output& output() const
    {
        return _out;
    }

    // Tuning (starting guesses from the design doc)
    // Tuned after first device test (face det ~2.4 fps, pucker missed): looser threshold, and a strong
    // drop counts on a single frame
    // Device test 2: lip width drops 30-45% on a clear pucker, rests within about +/-6% of baseline
    float puckerFactor        = 0.90f;  // 2 smoothed frames below this
    float strongPuckerFactor  = 0.84f;  // or 1 smoothed frame below this
    float recoverFactor       = 0.94f;
    uint32_t minPuckerMs      = 250;  // single-frame dips (~135 ms) were firing false silent kisses
    uint32_t maxPuckerMs      = 4000;
    uint32_t smackWindowMs    = 500;  // a smack this long before the pucker starts still confirms it
    // Video decides: the kiss is declared when the pucker ends. Audio only labels it confirmed vs silent, and
    // gets this short grace after the pucker end for a smack that is still being detected.
    uint32_t smackLateMs      = 150;
    uint32_t cooldownMs       = 1000;
    uint32_t baselineWindowMs = 3000;
    uint32_t faceLostMs       = 600;  // after the HAL's own 800 ms hold
    // Release = this many consecutive smoothed frames back near the resting width. The lip measurement flickers
    // during a held pucker, and single wide readings were ending the pucker while it was still held.
    int releaseFrames         = 2;
    // Face moving toward/away from the camera: eye distance changing by more than movingScale within
    // movingWindowMs suspends detection
    uint32_t movingWindowMs   = 500;
    // Settling: a face that appears, returns after turning away (no frontal face for settleGapMs) or moves must
    // stay steady for settleMs before a pucker can start; gone longer than newPersonMs = new baselines
    uint32_t settleMs         = 1500;
    uint32_t settleGapMs      = 300;
    uint32_t newPersonMs      = 3000;
    float movingScale         = 0.20f;

private:
    struct Sample {
        uint32_t t;
        float r;
    };

    Output _out;
    uint32_t _last_frame_id = 0;
    uint32_t _last_face_ms  = 0;
    // Two mouth metrics, each with its own baseline: lip-colour width / eye distance (preferred) and
    // mouth-keypoint distance / eye distance (fallback when lips can't be segmented)
    std::deque<Sample> _baseline_lip, _baseline_kp;
    std::deque<float> _recent_n;  // last 5 values / their metric's baseline (median-of-3 and median-of-5)
    std::deque<Sample>* _bs = &_baseline_kp;
    std::deque<uint32_t> _smacks;      // smacks not yet used
    std::deque<uint32_t> _smack_seen;  // to de-dup HAL queue entries

    int _low_frames            = 0;
    uint32_t _first_low_ms     = 0;
    bool _pucker_active        = false;
    bool _pucker_too_long      = false;
    uint32_t _pucker_start_ms  = 0;
    uint32_t _pucker_end_ms    = 0;
    bool _pending_decision     = false;
    bool _pucker_started_evt   = false;
    bool _pucker_closed_evt    = false;  // a valid pucker just ended
    float _last_raw            = 0;      // latest unsmoothed ratio
    float _release_r           = 0;      // median of the last 5, for the release check
    int _recover_frames        = 0;      // consecutive raw frames back at the resting width
    uint32_t _recover_start_ms = 0;
    uint32_t _last_rest_ms     = 0;
    std::deque<Sample> _eye_hist;     // recent face sizes (smoothed box width)
    std::deque<float> _box_recent;    // last 3 box widths, for a median-of-3
    float _baseline_eye        = 0;   // face size the baselines were built at
    bool _moving               = false;
    uint32_t _settle_until     = 0;  // no pucker can start before this (face just arrived, returned or moved)  // last frame added to the baseline
    uint32_t _cooldown_until   = 0;

    bool pick_face(const std::vector<hal::HalBase::FaceDet_t>& faces);
    void on_ratio(uint32_t t, float r);
    void close_pucker(uint32_t t);
    float baseline() const;
};

}  // namespace kiss
