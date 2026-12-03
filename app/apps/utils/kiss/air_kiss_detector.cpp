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
    _recent_lip.clear();
    _recent_kp.clear();
    _smacks.clear();
    _low_frames       = 0;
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
        if (f.score < 0.5f) {
            continue;
        }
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
        mclog::tagInfo(_tag, "{} r {:.3f} / baseline {:.3f} = {:.2f} (kp {:.3f}, lip {:.3f}, h/w {:.2f})",
                       _out.lipMetric ? "lip" : "kp", r, b, r / b, _out.kpRatio, _out.lipRatio, _out.lipAspect);
    }

    bool low = r < puckerFactor * b;
    if (_pucker_active) {
        if (t - _pucker_start_ms > maxPuckerMs) {
            _pucker_too_long = true;
        }
        if (r >= recoverFactor * b) {
            close_pucker(t);
        }
        return;
    }

    if (low && !_pending_decision && t >= _cooldown_until) {
        if (_low_frames == 0) {
            _first_low_ms = t;
        }
        _low_frames++;
        if (_low_frames >= 2 || r < strongPuckerFactor * b) {
            _pucker_active   = true;
            _pucker_too_long = false;
            _pucker_start_ms = _first_low_ms;
            _pucker_started_evt = true;
            mclog::tagInfo(_tag, "pucker start: r {:.3f}, baseline {:.3f}", r, b);
        }
        return;
    }

    _low_frames = 0;
    if (!low) {
        _bs->push_back({t, r});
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
            _out.hasFace  = true;
            _last_face_ms = frame_ms;
            bool use_lip  = _out.lipRatio > 0;
            if (use_lip != _out.lipMetric) {
                _low_frames = 0;  // metric switched: don't mix low-frame counts
            }
            _out.lipMetric = use_lip;
            auto& recent   = use_lip ? _recent_lip : _recent_kp;
            _bs            = use_lip ? &_baseline_lip : &_baseline_kp;
            recent.push_back(use_lip ? _out.lipRatio : _out.kpRatio);
            while (recent.size() > 3) {
                recent.pop_front();
            }
            std::vector<float> m(recent.begin(), recent.end());
            std::sort(m.begin(), m.end());
            _out.ratio = m[m.size() / 2];
            bool was_active = _pucker_active;
            on_ratio(frame_ms, _out.ratio);
            // Kiss photo frame: the last frame where the raw (unsmoothed) ratio still showed the pucker, so the
            // photo is taken just before the pucker ends rather than after it
            float raw = recent.back();
            if (_pucker_active && (!was_active || raw < puckerFactor * _out.baseline)) {
                _out.photoFrameId = frame_id;
            }
        } else {
            _low_frames = 0;
            if (_pucker_active) {
                // Face lost mid-pucker (e.g. hand over the mouth): let it close the window
                close_pucker(frame_ms);
            }
            if (frame_ms - _last_face_ms > faceLostMs) {
                _out.hasFace     = false;
                _out.puckerLevel = 0;
            }
        }
    }

    // Decide a closed pucker once the late-smack window has passed
    if (_pending_decision && nowMs >= _pucker_end_ms + smackWindowMs) {
        _pending_decision = false;
        uint32_t from     = _pucker_start_ms - smackWindowMs;
        uint32_t to       = _pucker_end_ms + smackWindowMs;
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

    // State
    if (nowMs < _cooldown_until) {
        _out.state = State::Cooldown;
    } else if (_pucker_active) {
        _out.state = State::Pucker;
    } else if (!_out.hasFace) {
        _out.state = State::NoFace;
    } else if (_out.baseline <= 0) {
        _out.state = State::Calibrating;
    } else {
        _out.state = State::Watching;
    }

    return event;
}
