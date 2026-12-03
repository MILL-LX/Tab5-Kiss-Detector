/*
 * SPDX-License-Identifier: MIT
 */
#include "air_kiss_detector.h"
#include <algorithm>
#include <cmath>
#include <mooncake_log.h>

using namespace kiss;

static const std::string _tag = "air-kiss";

void AirKissDetector::reset()
{
    int confirmed = _out.confirmedCount;
    int silent    = _out.silentCount;
    _out          = Output();
    _out.confirmedCount = confirmed;
    _out.silentCount    = silent;
    _baseline_lip.clear();
    _baseline_kp.clear();
    _recent_n.clear();
    _eye_hist.clear();
    _box_recent.clear();
    _baseline_eye = 0;
    _settle_until = 0;
    _moving       = false;
    _smacks.clear();
    _low_frames       = 0;
    _recover_frames   = 0;
    _pucker_active    = false;
    _pucker_too_long  = false;
    _pending_decision = false;
    _pucker_started_evt = false;
    _pucker_closed_evt  = false;
    _cooldown_until   = 0;
}

static float dist(const AirKissDetector::Point& a, const AirKissDetector::Point& b)
{
    return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

bool AirKissDetector::pick_face(const std::vector<hal::HalBase::FaceDet_t>& faces)
{
    const hal::HalBase::FaceDet_t* best = nullptr;
    for (auto& f : faces) {
        // No score filter here: the HAL's detector already applies the confidence threshold set on screen
        if (!best || f.w * f.h > best->w * best->h) {
            best = &f;
        }
    }
    if (!best) {
        return false;
    }

    // Don't rely on the model's keypoint order: on a roughly frontal face the two highest points are the
    // eyes, the two lowest are the mouth corners, and the middle one is the nose.
    Point p[5];
    for (int i = 0; i < 5; i++) {
        p[i] = {best->kp[i][0], best->kp[i][1]};
    }
    std::sort(p, p + 5, [](const Point& a, const Point& b) { return a.y < b.y; });
    Point eyeA = p[0], eyeB = p[1], nose = p[2], mouthA = p[3], mouthB = p[4];
    if (eyeA.x > eyeB.x) std::swap(eyeA, eyeB);
    if (mouthA.x > mouthB.x) std::swap(mouthA, mouthB);

    float eye_dx = eyeB.x - eyeA.x;
    float eye_dy = eyeB.y - eyeA.y;
    if (eye_dx <= 1.0f) {
        return false;
    }
    float tilt_deg = std::atan2(std::fabs(eye_dy), eye_dx) * 180.0f / 3.14159265f;
    if (tilt_deg > 20.0f) {
        return false;
    }
    if (nose.x < eyeA.x || nose.x > eyeB.x) {
        return false;  // turned too far sideways
    }

    _out.face   = *best;
    _out.eyeL   = eyeA;
    _out.eyeR   = eyeB;
    _out.mouthL = mouthA;
    _out.mouthR = mouthB;
    float eye_d   = dist(eyeA, eyeB);
    _out.kpRatio  = dist(mouthA, mouthB) / eye_d;
    _out.lipRatio  = best->lipValid ? best->lipW / eye_d : 0;
    _out.lipAspect = best->lipValid && best->lipW > 0 ? best->lipH / best->lipW : 0;
    return true;
}

float AirKissDetector::baseline() const
{
    if (_bs->size() < 5) {
        return 0;
    }
    std::vector<float> v;
    v.reserve(_bs->size());
    for (auto& s : *_bs) {
        v.push_back(s.r);
    }
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

void AirKissDetector::close_pucker(uint32_t t)
{
    uint32_t duration = t - _pucker_start_ms;
    bool valid        = !_pucker_too_long && duration >= minPuckerMs && duration <= maxPuckerMs;
    mclog::tagInfo(_tag, "pucker closed: {} ms{}", duration, valid ? "" : " (ignored)");
    _pucker_active   = false;
    _pucker_too_long = false;
    _low_frames      = 0;
    _recover_frames  = 0;
    if (valid) {
        _pending_decision  = true;
        _pucker_end_ms     = t;
        _pucker_closed_evt = true;
    }
}

void AirKissDetector::on_ratio(uint32_t t, float r)
{
    // Keep the baseline window, but never drop below the newest 8 samples
    while (_bs->size() > 8 && t - _bs->front().t > baselineWindowMs) {
        _bs->pop_front();
    }

    float b = baseline();
    _out.baseline = b;
    if (b <= 0) {
        _bs->push_back({t, r});
        _out.puckerLevel = 0;
        return;
    }

    _out.puckerLevel = std::clamp((1.0f - r / b) / (1.0f - strongPuckerFactor), 0.0f, 1.0f);
    static uint32_t last_log = 0;
    if (t - last_log > 500 || r < 0.95f * b) {
        last_log = t;
        mclog::tagInfo(_tag, "{} r {:.3f} / baseline {:.3f} = {:.2f} (kp {:.3f}, lip {:.3f}, h/w {:.2f}, box {:.0f})",
                       _out.lipMetric ? "lip" : "kp", r, b, r / b, _out.kpRatio, _out.lipRatio, _out.lipAspect,
                       _out.face.w);
    }

    bool low = r < puckerFactor * b;
    if (_pucker_active) {
        if (t - _pucker_start_ms > maxPuckerMs) {
            // Held too long to be a kiss (or the baseline went stale and it never reads as released): drop it now
            // rather than waiting for a release, which left detection stuck for 18 s once
            _pucker_too_long = true;
            close_pucker(t);
            return;
        }
        // Released when the smoothed width has been back near rest for releaseFrames frames in a row (the raw
        // lip width flickers back to rest on single frames during a held pucker); the kiss time is the first
        // of those frames
        if (_release_r >= recoverFactor * b) {
            if (_recover_frames++ == 0) {
                _recover_start_ms = t;
            }
            if (_recover_frames >= releaseFrames) {
                close_pucker(_recover_start_ms);
            }
        } else {
            _recover_frames = 0;
        }
        return;
    }

    if (low && !_pending_decision && t >= _cooldown_until && t >= _settle_until) {
        if (_low_frames == 0) {
            _first_low_ms = t;
        }
        _low_frames++;
        if (_low_frames >= 2 || r < strongPuckerFactor * b) {
            _pucker_active   = true;
            _pucker_too_long = false;
            _pucker_start_ms = _first_low_ms;
            _pucker_started_evt = true;
            _recover_frames     = 0;
            mclog::tagInfo(_tag, "pucker start: r {:.3f}, baseline {:.3f}", r, b);
        }
        return;
    }

    _low_frames = 0;
    // Only resting frames update the baseline. Frames part-way into a pucker (between the recover and pucker
    // thresholds) used to be added too, which dragged the baseline down as the lips closed and delayed the
    // pucker start until it had been held for a while. If nothing has counted as resting for 2 s, the rest
    // position has really moved, so accept the frame anyway.
    if (r >= recoverFactor * b || t - _last_rest_ms > 2000) {
        _bs->push_back({t, r});
        _last_rest_ms = t;
    }
}

AirKissDetector::Event AirKissDetector::update(uint32_t nowMs, hal::HalBase::VisionData_t& vision,
                                               hal::HalBase::AudioEvents_t& audio)
{
    Event event = Event::None;

    // Audio snapshot
    {
        std::lock_guard<std::mutex> lock(audio.mutex);
        for (auto t : audio.smackTimesMs) {
            if (std::find(_smack_seen.begin(), _smack_seen.end(), t) == _smack_seen.end()) {
                _smack_seen.push_back(t);
                _smacks.push_back(t);
            }
        }
        while (_smack_seen.size() > 32) {
            _smack_seen.pop_front();
        }
        _out.soundLevel = std::clamp((audio.levelDb - audio.floorDb) / 18.0f, 0.0f, 1.0f);
        _out.micPaused  = audio.paused;
    }

    // Vision snapshot
    std::vector<hal::HalBase::FaceDet_t> faces;
    uint32_t frame_id = 0, frame_ms = 0;
    {
        std::lock_guard<std::mutex> lock(vision.mutex);
        frame_id = vision.frameId;
        if (frame_id != _last_frame_id) {
            faces    = vision.faces;
            frame_ms = vision.timeMs;
        }
        _out.fps = vision.fps;
    }

    if (frame_id != _last_frame_id) {
        _last_frame_id = frame_id;
        if (pick_face(faces)) {
            // Settle after a major change: a face arriving, or coming back after turning away (no usable frontal
            // face for a moment), fired false kisses while the expression and the measurements settled. Nothing
            // can start a pucker until the face has been steady for settleMs; a face gone for a long time is
            // treated as a new person and its baselines are rebuilt.
            uint32_t gap = _last_face_ms ? frame_ms - _last_face_ms : UINT32_MAX;
            if (gap > newPersonMs) {
                _baseline_lip.clear();
                _baseline_kp.clear();
                _recent_n.clear();
            }
            if (gap > settleGapMs) {
                _settle_until = frame_ms + settleMs;
                mclog::tagInfo(_tag, "face back after {} ms: settling", gap == UINT32_MAX ? 0 : gap);
            }
            _out.hasFace  = true;
            _last_face_ms = frame_ms;
            // Distance changes: the lip measurement doesn't scale perfectly with the face, so moving away from
            // the camera read as a narrowing mouth. While the face size is changing, nothing counts. (Rebuilding
            // the baselines at each new size was tried and dropped: the box jumps so much that it kept blinding
            // the detector for ~0.7 s at a time.) Face size = detection box
            // width, median of 3: the eye keypoints jump by ~20% on a pucker, so eye distance can't be used.
            bool moving = false;
            if (!_out.face.held) {
                _box_recent.push_back(_out.face.w);
                while (_box_recent.size() > 3) {
                    _box_recent.pop_front();
                }
                std::vector<float> bm(_box_recent.begin(), _box_recent.end());
                std::sort(bm.begin(), bm.end());
                float eye_d = bm[bm.size() / 2];
                _eye_hist.push_back({frame_ms, eye_d});
                while (!_eye_hist.empty() && frame_ms - _eye_hist.front().t > movingWindowMs) {
                    _eye_hist.pop_front();
                }
                float lo = eye_d, hi = eye_d;
                for (auto& s : _eye_hist) {
                    lo = std::min(lo, s.r);
                    hi = std::max(hi, s.r);
                }
                moving = hi > lo * (1.0f + movingScale);
            } else {
                moving = _moving;  // stale keypoints: keep the last verdict
            }
            if (moving) {
                _settle_until = frame_ms + settleMs;
                _low_frames = 0;
                _recent_n.clear();
                if (_pucker_active) {
                    mclog::tagInfo(_tag, "face moving: pucker dropped");
                    _pucker_too_long = true;
                    close_pucker(frame_ms);
                }
            }
            _moving = moving;
            // A held face (detector missed it) only gives a lip measurement: its keypoints are stale
            if (!moving && !(_out.face.held && _out.lipRatio <= 0)) {
                // The lip measurement drops out on many frames (often on the pucker itself), so the two metrics
                // alternate. Each is compared with its own resting baseline, and the smoothing and pucker counts run
                // on that normalised value, so alternating metrics neither reset nor end a pucker.
                bool use_lip   = _out.lipRatio > 0;
                _out.lipMetric = use_lip;
                _bs            = use_lip ? &_baseline_lip : &_baseline_kp;
                float raw_m    = use_lip ? _out.lipRatio : _out.kpRatio;
                float b_m      = baseline();
                if (b_m > 0) {
                    _recent_n.push_back(raw_m / b_m);
                    while (_recent_n.size() > 5) {
                        _recent_n.pop_front();
                    }
                } else {
                    _recent_n.clear();
                }
                // Start: median of the last 3 (quick). Release: median of the last 5, so a pucker survives two
                // wide readings in a row while it is held.
                std::vector<float> m3(_recent_n.size() > 3 ? _recent_n.end() - 3 : _recent_n.begin(), _recent_n.end());
                std::vector<float> m5(_recent_n.begin(), _recent_n.end());
                std::sort(m3.begin(), m3.end());
                std::sort(m5.begin(), m5.end());
                _out.ratio = m3.empty() ? raw_m : m3[m3.size() / 2] * b_m;
                _release_r = m5.empty() ? raw_m : m5[m5.size() / 2] * b_m;
                _last_raw  = raw_m;
                bool was_active = _pucker_active;
                on_ratio(frame_ms, _out.ratio);
                // Kiss photo frame: the last frame where the raw (unsmoothed) ratio still showed the pucker, so the
                // photo is taken just before the pucker ends rather than after it
                float raw = raw_m;
                if (_pucker_active && (!was_active || raw < puckerFactor * _out.baseline)) {
                    _out.photoFrameId = frame_id;
                }
            }
        } else {
            _low_frames = 0;
            if (_pucker_active && frame_ms - _last_face_ms > faceLostMs) {
                // Face gone mid-pucker: the release wasn't seen, so it doesn't count as a kiss
                _pucker_too_long = true;
                close_pucker(_last_face_ms);
            }
            if (frame_ms - _last_face_ms > faceLostMs) {
                _out.hasFace     = false;
                _out.puckerLevel = 0;
            }
        }
    }

    // Decide a closed pucker once the late-smack window has passed
    // Never decide in the same update that closed the pucker: the UI must get PuckerEnd first, because that is
    // when it takes the photo frame. (The release is confirmed a few frames late, so the late-smack window
    // has often already passed by then.)
    if (_pending_decision && !_pucker_closed_evt && nowMs >= _pucker_end_ms + smackLateMs) {
        _pending_decision = false;
        uint32_t from     = _pucker_start_ms - smackWindowMs;
        uint32_t to       = _pucker_end_ms + smackLateMs;
        bool heard        = false;
        for (auto it = _smacks.begin(); it != _smacks.end();) {
            if (*it >= from && *it <= to) {
                heard = true;
                it    = _smacks.erase(it);
            } else {
                ++it;
            }
        }
        if (heard) {
            event = Event::Confirmed;
            _out.confirmedCount++;
        } else {
            event = Event::Silent;
            _out.silentCount++;
        }
        _cooldown_until = nowMs + cooldownMs;
        mclog::tagInfo(_tag, "{} (pucker {}..{} ms)", heard ? "AIR KISS, confirmed" : "air kiss, silent",
                       _pucker_start_ms, _pucker_end_ms);
    }

    if (_pucker_closed_evt) {
        _pucker_closed_evt = false;
        if (event == Event::None) {
            event = Event::PuckerEnd;
        }
    }

    if (_pucker_started_evt) {
        _pucker_started_evt = false;
        if (event == Event::None) {
            event = Event::PuckerStart;
        }
    }

    // Smacks that no pucker claimed
    while (!_smacks.empty() && nowMs >= _smacks.front() + smackWindowMs) {
        uint32_t s   = _smacks.front();
        bool claimed = (_pucker_active && s + smackWindowMs >= _pucker_start_ms) ||
                       (_pending_decision && s + smackWindowMs >= _pucker_start_ms);
        if (claimed) {
            break;  // keep it for the pucker decision
        }
        _smacks.pop_front();
        if (event == Event::None) {
            event = Event::SmackOnly;
            mclog::tagInfo(_tag, "smack only");
        }
    }

    _out.puckerLikely = _pucker_active || (_out.hasFace && _out.baseline > 0 && _out.ratio < recoverFactor * _out.baseline);

    // State
    if (nowMs < _cooldown_until) {
        _out.state = State::Cooldown;
    } else if (_pucker_active) {
        _out.state = State::Pucker;
    } else if (!_out.hasFace) {
        _out.state = State::NoFace;
    } else if (_out.baseline <= 0 || nowMs < _settle_until) {
        _out.state = State::Calibrating;
    } else {
        _out.state = State::Watching;
    }

    return event;
}
