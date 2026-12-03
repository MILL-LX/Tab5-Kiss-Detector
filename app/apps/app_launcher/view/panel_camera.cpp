/*
 * SPDX-FileCopyrightText: 2025 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "view.h"
#include <lvgl.h>
#include <hal/hal.h>
#include <mooncake_log.h>
#include <smooth_ui_toolkit.h>
#include <smooth_lvgl.h>
#include <apps/utils/audio/audio.h>
#include <apps/utils/kiss/air_kiss_detector.h>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <ctime>
#include <string>
#include <vector>

using namespace launcher_view;
using namespace smooth_ui_toolkit;
using namespace smooth_ui_toolkit::lvgl_cpp;

static const std::string _tag = "panel-camera";

static const ui::Window::KeyFrame_t _kf_camera_close = {598, 0, 74, 74, 0};
static const ui::Window::KeyFrame_t _kf_camera_open  = {0, 0, 1280, 720, 255};  // full screen

class CameraWindow : public ui::Window {
public:
    CameraWindow()
    {
        config.kfClosed = _kf_camera_close;
        config.kfOpened = _kf_camera_open;
        // Kiosk: the camera view is the whole app, so there's no way to close it
        config.closeBtn     = false;
        config.clickBgClose = false;
    }

    void close(bool teleport = false, bool triggerCallback = true) override
    {
        return;  // kiosk: never close the camera view
        if (!_is_camera_opened) {
            ui::Window::close(teleport, triggerCallback);
            return;
        }

        if (!_is_camera_closing) {
            _is_camera_closing = true;
            set_kiss_mode(false);
            _camera_canvas->setOpa(0);
            _label_msg->setText("Closing Camera ...");
            GetHAL()->stopCameraCapture();
        }
    }

    void onOpen() override
    {
        _window->setScrollbarMode(LV_SCROLLBAR_MODE_OFF);

        _label_msg = std::make_unique<Label>(_window->get());
        _label_msg->align(LV_ALIGN_CENTER, 0, -24);
        _label_msg->setTextFont(&lv_font_montserrat_24);
        _label_msg->setText("Opening Camera ...");

        _camera_canvas = std::make_unique<Canvas>(lv_screen_active());
        _camera_canvas->setAlign(LV_ALIGN_CENTER);
        _camera_canvas->addFlag(LV_OBJ_FLAG_CLICKABLE);
        _camera_canvas->setOpa(0);
        // Stays clickable so taps don't reach the launcher underneath; no tap-to-minimize in kiosk mode

        update_camera_canvas();
    }

    void onUpdate() override
    {
        if (_is_camera_closing) {
            if (GetHAL()->isCameraCapturing()) {
                return;
            }
            _is_camera_closing = false;
            _label_msg->setText("Camera Closed");
            ui::Window::close();
        }

        if (_state != State_t::Opened) {
            return;
        }

        if (!_is_camera_opened) {
            GetHAL()->startCameraCapture(_camera_canvas->get());
            _is_camera_opened = true;
            _camera_canvas->setOpa(255);
            _label_msg->setText("");  // the preview covers it full screen, but not the small Kiss mode view
            create_kiss_ui();
        }

        if (_kiss_mode) {
            update_kiss_ui();
        }
    }

    void onClose() override
    {
        audio::play_next_tone_progression();
    }

private:
    std::unique_ptr<Label> _label_msg;
    std::unique_ptr<Canvas> _camera_canvas;
    bool _is_camera_opened    = false;
    bool _is_camera_minimized = false;  // always full screen
    bool _is_camera_closing   = false;

    /* ------------------------------- Kiss mode ------------------------------- */
    bool _kiss_mode = false;
    kiss::AirKissDetector _detector;
    lv_obj_t* _btn_kiss       = nullptr;
    lv_obj_t* _btn_kiss_label = nullptr;
    lv_obj_t* _still          = nullptr;  // last kiss photo, shown big for a few seconds
    lv_image_dsc_t _still_dsc = {};
    uint8_t* _still_buf       = nullptr;
    uint32_t _still_until     = 0;
    lv_obj_t* _prompt         = nullptr;  // "Blow a kiss" while a face is seen and no photo is showing
    lv_obj_t* _btn_time       = nullptr;  // "Set time" (hidden in Kiss mode)
    lv_obj_t* _btn_review     = nullptr;  // "Photos" (hidden in Kiss mode)
    lv_obj_t* _btn_stories    = nullptr;  // story printing on/off (shown only in Kiss mode)
    lv_obj_t* _btn_stories_label = nullptr;
    lv_obj_t* _face_thr_box      = nullptr;  // face detection confidence slider (shown only in Kiss mode)
    lv_obj_t* _face_thr_label    = nullptr;
    lv_obj_t* _review         = nullptr;  // full-screen photo viewer, created on demand
    lv_obj_t* _review_img     = nullptr;
    lv_obj_t* _review_label   = nullptr;
    lv_obj_t* _review_msg     = nullptr;
    lv_obj_t* _review_prev    = nullptr;
    lv_obj_t* _review_next    = nullptr;
    lv_obj_t* _review_delete  = nullptr;  // "Delete all" button
    lv_obj_t* _review_confirm = nullptr;  // "Delete all N photos?" dialog
    lv_image_dsc_t _review_dsc = {};
    std::vector<std::string> _review_files;
    int _review_idx = 0;
    lv_obj_t* _time_panel     = nullptr;  // date/time picker, created on demand
    lv_obj_t* _time_roller[5] = {};       // year, month, day, hour, minute
    lv_obj_t* _kiss_layer     = nullptr;  // everything below is a child of this
    lv_obj_t* _face_box       = nullptr;
    lv_obj_t* _mouth_dot[2]   = {nullptr, nullptr};
    lv_obj_t* _hud            = nullptr;
    lv_obj_t* _icon_cam       = nullptr;
    lv_obj_t* _icon_mic       = nullptr;
    lv_obj_t* _label_state    = nullptr;
    lv_obj_t* _bar_pucker     = nullptr;
    lv_obj_t* _bar_sound      = nullptr;
    lv_obj_t* _label_counts   = nullptr;
    lv_obj_t* _banner         = nullptr;
    lv_obj_t* _heart          = nullptr;
    uint32_t _banner_until    = 0;
    uint32_t _heart_start     = 0;
    bool _heart_big           = false;
    uint32_t _cam_lit_until   = 0;
    uint32_t _mic_lit_until   = 0;
    uint32_t _last_smack_seen = 0;

    static constexpr uint32_t COLOR_KISS = 0xFF4F8B;
    // Kiss mode layout: small live preview in the top-right corner (must match the HAL's small preview size)
    static constexpr int32_t PV_W       = 480;
    static constexpr int32_t PV_H       = 270;
    static constexpr int32_t PV_X       = 1280 - PV_W - 16;
    static constexpr int32_t PV_Y       = 16;
    static constexpr float PV_SCALE     = 0.375f;
    static constexpr uint32_t STILL_MS  = 4000;
    static constexpr uint32_t COLOR_DIM  = 0x5A5A5A;

    static lv_obj_t* make_plain(lv_obj_t* parent)
    {
        lv_obj_t* o = lv_obj_create(parent);
        lv_obj_remove_style_all(o);
        lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
        return o;
    }

    static lv_obj_t* make_label(lv_obj_t* parent, const lv_font_t* font, uint32_t color, const char* text)
    {
        lv_obj_t* l = lv_label_create(parent);
        lv_obj_set_style_text_font(l, font, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
        lv_label_set_text(l, text);
        return l;
    }

    static lv_obj_t* make_bar(lv_obj_t* parent, uint32_t color)
    {
        lv_obj_t* b = lv_bar_create(parent);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_size(b, 220, 14);
        lv_bar_set_range(b, 0, 100);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x303030), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(b, LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_style_bg_color(b, lv_color_hex(color), LV_PART_INDICATOR);
        return b;
    }

    static void on_kiss_btn_clicked(lv_event_t* e)
    {
        auto* self = static_cast<CameraWindow*>(lv_event_get_user_data(e));
        self->set_kiss_mode(!self->_kiss_mode);
    }

    static void on_stories_btn_clicked(lv_event_t* e)
    {
        GetHAL()->setPrintStories(!GetHAL()->getPrintStories());
        static_cast<CameraWindow*>(lv_event_get_user_data(e))->update_stories_btn();
    }
    static void on_face_thr_changed(lv_event_t* e)
    {
        auto* self   = static_cast<CameraWindow*>(lv_event_get_user_data(e));
        auto* slider = static_cast<lv_obj_t*>(lv_event_get_target(e));
        float thr    = lv_slider_get_value(slider) / 100.0f;
        // Live while dragging; saved to NVS only on release
        GetHAL()->setFaceDetThreshold(thr, lv_event_get_code(e) == LV_EVENT_RELEASED);
        self->update_face_thr_label(thr);
    }
    void update_face_thr_label(float thr)
    {
        char buf[48];
        snprintf(buf, sizeof(buf), "Face confidence: %.2f", thr);
        lv_label_set_text(_face_thr_label, buf);
    }

    void update_stories_btn()
    {
        bool on = GetHAL()->getPrintStories();
        lv_label_set_text(_btn_stories_label, on ? LV_SYMBOL_FILE "  Stories: ON" : LV_SYMBOL_FILE "  Stories: OFF");
        lv_obj_set_style_bg_color(_btn_stories, lv_color_hex(on ? COLOR_KISS : 0x383838), 0);
    }

    /* ------------------------------ Photo review ------------------------------ */
    static void on_review_btn_clicked(lv_event_t* e)
    {
        static_cast<CameraWindow*>(lv_event_get_user_data(e))->open_review();
    }
    static void on_review_close(lv_event_t* e)
    {
        static_cast<CameraWindow*>(lv_event_get_user_data(e))->close_review();
    }
    static void on_review_prev(lv_event_t* e)
    {
        auto* self = static_cast<CameraWindow*>(lv_event_get_user_data(e));
        self->show_review_photo(self->_review_idx - 1);
    }
    static void on_review_next(lv_event_t* e)
    {
        auto* self = static_cast<CameraWindow*>(lv_event_get_user_data(e));
        self->show_review_photo(self->_review_idx + 1);
    }
    static void on_review_delete(lv_event_t* e)
    {
        static_cast<CameraWindow*>(lv_event_get_user_data(e))->open_delete_confirm();
    }
    static void on_review_delete_cancel(lv_event_t* e)
    {
        auto* self = static_cast<CameraWindow*>(lv_event_get_user_data(e));
        if (self->_review_confirm) {
            lv_obj_delete_async(self->_review_confirm);
            self->_review_confirm = nullptr;
        }
    }
    static void on_review_delete_yes(lv_event_t* e)
    {
        // Deferred: delete_all_photos() removes the button whose click is being handled
        lv_async_call([](void* self) { static_cast<CameraWindow*>(self)->delete_all_photos(); },
                      lv_event_get_user_data(e));
    }
    static void on_review_done_timer(lv_timer_t* t)
    {
        static_cast<CameraWindow*>(lv_timer_get_user_data(t))->close_review();
    }

    // Deleting can't be undone and anyone can tap the kiosk, so ask once before deleting
    void open_delete_confirm()
    {
        if (_review == nullptr || _review_confirm || _review_files.empty()) {
            return;
        }
        _review_confirm = lv_obj_create(_review);
        lv_obj_set_size(_review_confirm, 620, 280);
        lv_obj_center(_review_confirm);
        lv_obj_remove_flag(_review_confirm, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_color(_review_confirm, lv_color_hex(0x1C1C1C), 0);
        lv_obj_set_style_border_width(_review_confirm, 0, 0);
        lv_obj_set_style_radius(_review_confirm, 24, 0);
        char text[64];
        snprintf(text, sizeof(text), "Delete all %d photos?", (int)_review_files.size());
        lv_obj_t* l = make_label(_review_confirm, &lv_font_montserrat_32, 0xFFFFFF, text);
        lv_obj_align(l, LV_ALIGN_TOP_MID, 0, 24);
        l = make_label(_review_confirm, &lv_font_montserrat_20, 0xAAAAAA, "This can't be undone.");
        lv_obj_align(l, LV_ALIGN_TOP_MID, 0, 80);
        lv_obj_t* cancel = make_panel_btn(_review_confirm, "Cancel", 0x383838, on_review_delete_cancel);
        lv_obj_align(cancel, LV_ALIGN_BOTTOM_MID, -110, -16);
        lv_obj_t* del = make_panel_btn(_review_confirm, "Delete", 0xD03030, on_review_delete_yes);
        lv_obj_align(del, LV_ALIGN_BOTTOM_MID, 110, -16);
    }

    void delete_all_photos()
    {
        if (_review == nullptr) {
            return;
        }
        int n = GetHAL()->deleteKissPhotos();
        // Clear the viewer down to a message, then go back to the camera
        lv_obj_clean(_review);
        _review_img = _review_label = _review_prev = _review_next = _review_delete = _review_confirm = nullptr;
        _review_files.clear();
        char text[48];
        snprintf(text, sizeof(text), n > 0 ? "Photos deleted" : "No photos deleted");
        _review_msg = make_label(_review, &lv_font_montserrat_44, 0xFFFFFF, text);
        lv_obj_center(_review_msg);
        lv_timer_t* t = lv_timer_create(on_review_done_timer, 1500, this);
        lv_timer_set_repeat_count(t, 1);
    }

    static void on_review_gesture(lv_event_t* e)
    {
        auto* self    = static_cast<CameraWindow*>(lv_event_get_user_data(e));
        lv_indev_t* i = lv_indev_active();
        if (i == nullptr) return;
        lv_dir_t dir = lv_indev_get_gesture_dir(i);
        if (dir == LV_DIR_LEFT) {
            self->show_review_photo(self->_review_idx + 1);  // swipe left: next (newer) photo
        } else if (dir == LV_DIR_RIGHT) {
            self->show_review_photo(self->_review_idx - 1);  // swipe right: previous (older) photo
        }
        lv_indev_wait_release(i);
    }

    lv_obj_t* make_round_btn(lv_obj_t* parent, const char* text, int32_t w, lv_event_cb_t cb)
    {
        lv_obj_t* b = lv_button_create(parent);
        lv_obj_set_size(b, w, 64);
        lv_obj_set_style_radius(b, 32, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(b, LV_OPA_50, 0);
        lv_obj_set_style_shadow_width(b, 0, 0);
        // Greyed out when there's nothing further in that direction
        lv_obj_set_style_bg_opa(b, LV_OPA_20, LV_STATE_DISABLED);
        lv_obj_set_style_text_color(b, lv_color_hex(0x555555), LV_STATE_DISABLED);
        lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, this);
        lv_obj_center(make_label(b, &lv_font_montserrat_28, 0xFFFFFF, text));
        return b;
    }

    void open_review()
    {
        if (_review || _kiss_mode) {
            return;
        }
        close_time_panel();
        _camera_canvas->addFlag(LV_OBJ_FLAG_HIDDEN);  // stop drawing the live preview underneath

        _review = lv_obj_create(lv_screen_active());
        lv_obj_remove_style_all(_review);
        lv_obj_set_size(_review, 1280, 720);
        lv_obj_set_pos(_review, 0, 0);
        lv_obj_set_style_bg_color(_review, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(_review, LV_OPA_COVER, 0);
        lv_obj_add_flag(_review, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(_review, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(_review, on_review_gesture, LV_EVENT_GESTURE, this);

        _review_img = lv_image_create(_review);
        lv_obj_center(_review_img);
        lv_obj_remove_flag(_review_img, LV_OBJ_FLAG_CLICKABLE);

        _review_msg = make_label(_review, &lv_font_montserrat_32, 0xBBBBBB, "");
        lv_obj_center(_review_msg);

        _review_label = make_label(_review, &lv_font_montserrat_22, 0xFFFFFF, "");
        lv_obj_set_style_bg_color(_review_label, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(_review_label, LV_OPA_50, 0);
        lv_obj_set_style_pad_hor(_review_label, 16, 0);
        lv_obj_set_style_pad_ver(_review_label, 8, 0);
        lv_obj_set_style_radius(_review_label, 12, 0);
        lv_obj_align(_review_label, LV_ALIGN_TOP_LEFT, 16, 16);

        lv_obj_t* close = make_round_btn(_review, LV_SYMBOL_CLOSE "  Close", 180, on_review_close);
        lv_obj_align(close, LV_ALIGN_TOP_RIGHT, -16, 16);
        _review_prev = make_round_btn(_review, LV_SYMBOL_LEFT, 80, on_review_prev);
        lv_obj_align(_review_prev, LV_ALIGN_LEFT_MID, 16, 0);
        _review_next = make_round_btn(_review, LV_SYMBOL_RIGHT, 80, on_review_next);
        lv_obj_align(_review_next, LV_ALIGN_RIGHT_MID, -16, 0);
        lv_obj_add_state(_review_prev, LV_STATE_DISABLED);
        lv_obj_add_state(_review_next, LV_STATE_DISABLED);

        _review_delete = make_round_btn(_review, LV_SYMBOL_TRASH "  Delete all", 240, on_review_delete);
        lv_obj_set_style_bg_color(_review_delete, lv_color_hex(0xD03030), 0);
        lv_obj_set_style_bg_opa(_review_delete, LV_OPA_70, 0);
        lv_obj_align(_review_delete, LV_ALIGN_BOTTOM_MID, 0, -16);

        _review_files = GetHAL()->listKissPhotos();
        if (_review_files.empty()) {
            // Nothing to review: say so, then go back to the camera on its own
            lv_obj_clean(_review);
            _review_img = _review_label = _review_prev = _review_next = _review_delete = nullptr;
            _review_msg = make_label(_review, &lv_font_montserrat_44, 0xFFFFFF, "No saved photos");
            lv_obj_center(_review_msg);
            lv_timer_t* t = lv_timer_create(on_review_done_timer, 1500, this);
            lv_timer_set_repeat_count(t, 1);
            return;
        }
        // Kept oldest to newest, but opens on the newest: swipe right / < for older
        show_review_photo((int)_review_files.size() - 1);
    }

    void show_review_photo(int idx)
    {
        if (_review == nullptr || _review_files.empty()) {
            return;
        }
        idx = std::clamp(idx, 0, (int)_review_files.size() - 1);
        bool same = idx == _review_idx && lv_image_get_src(_review_img) != nullptr;
        _review_idx = idx;
        // The label sets the button's text colour explicitly, so grey it too
        auto set_enabled = [](lv_obj_t* b, bool en) {
            if (en) lv_obj_remove_state(b, LV_STATE_DISABLED);
            else lv_obj_add_state(b, LV_STATE_DISABLED);
            lv_obj_set_style_text_color(lv_obj_get_child(b, 0), lv_color_hex(en ? 0xFFFFFF : 0x555555), 0);
        };
        set_enabled(_review_prev, idx > 0);
        set_enabled(_review_next, idx < (int)_review_files.size() - 1);
        if (same) {
            return;  // already at the first/last photo
        }
        const std::string& path = _review_files[idx];
        std::string name        = path.substr(path.rfind('/') + 1);
        char text[96];
        snprintf(text, sizeof(text), "%d / %d   %s", idx + 1, (int)_review_files.size(), name.c_str());
        lv_label_set_text(_review_label, text);

        int w = 0, h = 0;
        const uint8_t* px = GetHAL()->loadKissPhoto(path, w, h);
        if (px == nullptr) {
            lv_obj_add_flag(_review_img, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(_review_msg, "Can't show this photo");
            return;
        }
        _review_dsc.header.magic  = LV_IMAGE_HEADER_MAGIC;
        _review_dsc.header.cf     = LV_COLOR_FORMAT_RGB565;
        _review_dsc.header.w      = w;
        _review_dsc.header.h      = h;
        _review_dsc.header.stride = w * 2;
        _review_dsc.data_size     = w * h * 2;
        _review_dsc.data          = px;
        lv_image_cache_drop(&_review_dsc);
        lv_image_set_src(_review_img, &_review_dsc);
        lv_obj_center(_review_img);
        lv_obj_invalidate(_review_img);
        lv_obj_remove_flag(_review_img, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(_review_msg, "");
    }

    void close_review()
    {
        if (_review == nullptr) {
            return;
        }
        lv_obj_delete_async(_review);  // called from its own Close button
        _review       = nullptr;
        _review_img   = nullptr;
        _review_label = nullptr;
        _review_msg   = nullptr;
        _review_prev    = nullptr;
        _review_next    = nullptr;
        _review_delete  = nullptr;
        _review_confirm = nullptr;
        _review_files.clear();
        _review_idx = 0;
        _camera_canvas->removeFlag(LV_OBJ_FLAG_HIDDEN);
    }

    /* ---------------------------- Date/time picker ---------------------------- */
    static constexpr int TIME_YEAR_MIN = 2024;
    static constexpr int TIME_YEAR_MAX = 2040;

    static void on_time_btn_clicked(lv_event_t* e)
    {
        static_cast<CameraWindow*>(lv_event_get_user_data(e))->open_time_panel();
    }
    static void on_time_cancel(lv_event_t* e)
    {
        static_cast<CameraWindow*>(lv_event_get_user_data(e))->close_time_panel();
    }
    static void on_time_save(lv_event_t* e)
    {
        auto* self = static_cast<CameraWindow*>(lv_event_get_user_data(e));
        tm t       = {};
        t.tm_year  = TIME_YEAR_MIN + lv_roller_get_selected(self->_time_roller[0]) - 1900;
        t.tm_mon   = lv_roller_get_selected(self->_time_roller[1]);
        t.tm_mday  = lv_roller_get_selected(self->_time_roller[2]) + 1;
        t.tm_hour  = lv_roller_get_selected(self->_time_roller[3]);
        t.tm_min   = lv_roller_get_selected(self->_time_roller[4]);
        t.tm_sec   = 0;
        // Clamp the day to the month's length (e.g. Feb 31 -> Feb 28/29)
        static const int mdays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        int y   = t.tm_year + 1900;
        int max = mdays[t.tm_mon] + ((t.tm_mon == 1 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) ? 1 : 0);
        if (t.tm_mday > max) t.tm_mday = max;
        GetHAL()->setRtcTime(t);
        self->close_time_panel();
    }

    lv_obj_t* make_roller(lv_obj_t* parent, const std::string& opts, int sel, const char* title)
    {
        lv_obj_t* col = make_plain(parent);
        lv_obj_set_size(col, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(col, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_row(col, 8, 0);
        make_label(col, &lv_font_montserrat_20, 0xAAAAAA, title);
        lv_obj_t* r = lv_roller_create(col);
        lv_roller_set_options(r, opts.c_str(), LV_ROLLER_MODE_NORMAL);
        lv_roller_set_visible_row_count(r, 3);
        lv_obj_set_width(r, title[0] == 'Y' ? 130 : 100);
        lv_obj_set_style_text_font(r, &lv_font_montserrat_32, 0);
        lv_obj_set_style_text_font(r, &lv_font_montserrat_32, LV_PART_SELECTED);
        lv_obj_set_style_bg_color(r, lv_color_hex(0x2A2A2A), 0);
        lv_obj_set_style_text_color(r, lv_color_hex(0x9A9A9A), 0);
        lv_obj_set_style_border_width(r, 0, 0);
        lv_obj_set_style_bg_color(r, lv_color_hex(COLOR_KISS), LV_PART_SELECTED);
        lv_obj_set_style_text_color(r, lv_color_hex(0xFFFFFF), LV_PART_SELECTED);
        lv_roller_set_selected(r, sel, LV_ANIM_OFF);
        return r;
    }

    static std::string range_opts(int from, int to, bool pad)
    {
        std::string o;
        char b[8];
        for (int i = from; i <= to; i++) {
            snprintf(b, sizeof(b), pad ? "%02d" : "%d", i);
            if (!o.empty()) o += "\n";
            o += b;
        }
        return o;
    }

    lv_obj_t* make_panel_btn(lv_obj_t* parent, const char* text, uint32_t color, lv_event_cb_t cb)
    {
        lv_obj_t* b = lv_button_create(parent);
        lv_obj_set_size(b, 180, 60);
        lv_obj_set_style_radius(b, 30, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(color), 0);
        lv_obj_set_style_shadow_width(b, 0, 0);
        lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, this);
        lv_obj_center(make_label(b, &lv_font_montserrat_24, 0xFFFFFF, text));
        return b;
    }

    void open_time_panel()
    {
        if (_time_panel || _kiss_mode) {
            return;
        }
        time_t now_t = time(nullptr);
        tm now;
        localtime_r(&now_t, &now);
        int year = std::clamp(now.tm_year + 1900, TIME_YEAR_MIN, TIME_YEAR_MAX);

        _time_panel = lv_obj_create(lv_screen_active());
        lv_obj_set_size(_time_panel, 760, 440);
        lv_obj_center(_time_panel);
        lv_obj_remove_flag(_time_panel, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_bg_color(_time_panel, lv_color_hex(0x1C1C1C), 0);
        lv_obj_set_style_bg_opa(_time_panel, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(_time_panel, 0, 0);
        lv_obj_set_style_radius(_time_panel, 24, 0);

        lv_obj_t* title = make_label(_time_panel, &lv_font_montserrat_28, 0xF4F3F3, "Set date and time");
        lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 8);

        lv_obj_t* row = make_plain(_time_panel);
        lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_align(row, LV_ALIGN_TOP_MID, 0, 64);
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
        lv_obj_set_style_pad_column(row, 14, 0);

        _time_roller[0] = make_roller(row, range_opts(TIME_YEAR_MIN, TIME_YEAR_MAX, false), year - TIME_YEAR_MIN, "Year");
        _time_roller[1] = make_roller(row, range_opts(1, 12, true), now.tm_mon, "Month");
        _time_roller[2] = make_roller(row, range_opts(1, 31, true), now.tm_mday - 1, "Day");
        _time_roller[3] = make_roller(row, range_opts(0, 23, true), now.tm_hour, "Hour");
        _time_roller[4] = make_roller(row, range_opts(0, 59, true), now.tm_min, "Min");

        lv_obj_t* cancel = make_panel_btn(_time_panel, "Cancel", 0x383838, on_time_cancel);
        lv_obj_align(cancel, LV_ALIGN_BOTTOM_MID, -110, -8);
        lv_obj_t* save = make_panel_btn(_time_panel, "Save", COLOR_KISS, on_time_save);
        lv_obj_align(save, LV_ALIGN_BOTTOM_MID, 110, -8);
    }

    void close_time_panel()
    {
        if (_time_panel) {
            lv_obj_delete_async(_time_panel);  // may be called from one of its own buttons
            _time_panel = nullptr;
            for (auto& r : _time_roller) r = nullptr;
        }
    }

    void create_kiss_ui()
    {
        lv_obj_t* screen = lv_screen_active();

        // Kiss photo still (full screen, under the live preview)
        _still = lv_image_create(screen);
        lv_obj_set_pos(_still, 0, 0);
        lv_obj_remove_flag(_still, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(_still, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(_camera_canvas->get());

        // Overlay layer (full screen), never takes touches
        _kiss_layer = make_plain(screen);
        lv_obj_set_size(_kiss_layer, 1280, 720);
        lv_obj_set_pos(_kiss_layer, 0, 0);
        lv_obj_add_flag(_kiss_layer, LV_OBJ_FLAG_HIDDEN);

        _prompt = make_label(_kiss_layer, &lv_font_montserrat_44, 0xF4F3F3, "Blow a kiss at the camera!");
        lv_obj_align(_prompt, LV_ALIGN_CENTER, 0, 120);
        lv_obj_add_flag(_prompt, LV_OBJ_FLAG_HIDDEN);

        // Toggle button (always visible)
        _btn_kiss = lv_button_create(screen);
        lv_obj_set_size(_btn_kiss, 190, 56);
        lv_obj_align(_btn_kiss, LV_ALIGN_BOTTOM_RIGHT, -16, -16);
        lv_obj_set_style_radius(_btn_kiss, 28, 0);
        lv_obj_set_style_bg_color(_btn_kiss, lv_color_hex(0x383838), 0);
        lv_obj_set_style_shadow_width(_btn_kiss, 0, 0);
        lv_obj_add_event_cb(_btn_kiss, on_kiss_btn_clicked, LV_EVENT_CLICKED, this);
        _btn_kiss_label = make_label(_btn_kiss, &lv_font_montserrat_20, 0xF4F3F3, "Kiss mode");
        lv_obj_center(_btn_kiss_label);

        // Set date/time button, left of the Kiss mode button
        _btn_time = lv_button_create(screen);
        lv_obj_set_size(_btn_time, 170, 56);
        lv_obj_align(_btn_time, LV_ALIGN_BOTTOM_RIGHT, -16 - 190 - 16, -16);
        lv_obj_set_style_radius(_btn_time, 28, 0);
        lv_obj_set_style_bg_color(_btn_time, lv_color_hex(0x383838), 0);
        lv_obj_set_style_shadow_width(_btn_time, 0, 0);
        lv_obj_add_event_cb(_btn_time, on_time_btn_clicked, LV_EVENT_CLICKED, this);
        lv_obj_center(make_label(_btn_time, &lv_font_montserrat_20, 0xF4F3F3, "Set time"));

        // Story printing toggle (Kiss mode only), where Set time sits otherwise
        _btn_stories = lv_button_create(screen);
        lv_obj_set_size(_btn_stories, 220, 56);
        lv_obj_align(_btn_stories, LV_ALIGN_BOTTOM_RIGHT, -16 - 190 - 16, -16);
        lv_obj_set_style_radius(_btn_stories, 28, 0);
        lv_obj_set_style_shadow_width(_btn_stories, 0, 0);
        lv_obj_add_event_cb(_btn_stories, on_stories_btn_clicked, LV_EVENT_CLICKED, this);
        _btn_stories_label = make_label(_btn_stories, &lv_font_montserrat_20, 0xF4F3F3, "");
        lv_obj_center(_btn_stories_label);
        lv_obj_add_flag(_btn_stories, LV_OBJ_FLAG_HIDDEN);
        update_stories_btn();

        // Face detection confidence: lower finds more (and weaker) faces, higher rejects false faces
        _face_thr_box = make_plain(screen);
        lv_obj_set_size(_face_thr_box, 440, 96);
        lv_obj_align(_face_thr_box, LV_ALIGN_BOTTOM_LEFT, 16, -16);
        lv_obj_set_style_bg_color(_face_thr_box, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(_face_thr_box, LV_OPA_60, 0);
        lv_obj_set_style_radius(_face_thr_box, 16, 0);
        lv_obj_remove_flag(_face_thr_box, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(_face_thr_box, LV_OBJ_FLAG_CLICKABLE);
        _face_thr_label = make_label(_face_thr_box, &lv_font_montserrat_20, 0xF4F3F3, "");
        lv_obj_set_pos(_face_thr_label, 20, 10);
        {
            lv_obj_t* s = lv_slider_create(_face_thr_box);
            lv_obj_set_size(s, 380, 20);
            lv_obj_set_pos(s, 30, 54);
            lv_slider_set_range(s, 10, 90);
            float thr = GetHAL()->getFaceDetThreshold();
            lv_slider_set_value(s, (int32_t)lroundf(thr * 100), LV_ANIM_OFF);
            lv_obj_set_style_bg_color(s, lv_color_hex(COLOR_KISS), LV_PART_INDICATOR);
            lv_obj_set_style_bg_color(s, lv_color_hex(0xFFFFFF), LV_PART_KNOB);
            lv_obj_set_ext_click_area(s, 20);
            lv_obj_add_event_cb(s, on_face_thr_changed, LV_EVENT_VALUE_CHANGED, this);
            lv_obj_add_event_cb(s, on_face_thr_changed, LV_EVENT_RELEASED, this);
            update_face_thr_label(thr);
        }
        lv_obj_add_flag(_face_thr_box, LV_OBJ_FLAG_HIDDEN);

        // Photo review button, left of Set time
        _btn_review = lv_button_create(screen);
        lv_obj_set_size(_btn_review, 170, 56);
        lv_obj_align(_btn_review, LV_ALIGN_BOTTOM_RIGHT, -16 - 190 - 16 - 170 - 16, -16);
        lv_obj_set_style_radius(_btn_review, 28, 0);
        lv_obj_set_style_bg_color(_btn_review, lv_color_hex(0x383838), 0);
        lv_obj_set_style_shadow_width(_btn_review, 0, 0);
        lv_obj_add_event_cb(_btn_review, on_review_btn_clicked, LV_EVENT_CLICKED, this);
        lv_obj_center(make_label(_btn_review, &lv_font_montserrat_20, 0xF4F3F3, LV_SYMBOL_IMAGE "  Photos"));

        _face_box = make_plain(_kiss_layer);
        lv_obj_set_style_border_width(_face_box, 2, 0);
        lv_obj_set_style_border_color(_face_box, lv_color_hex(0x7FD1FF), 0);
        lv_obj_set_style_radius(_face_box, 10, 0);
        lv_obj_add_flag(_face_box, LV_OBJ_FLAG_HIDDEN);

        for (auto& dot : _mouth_dot) {
            dot = make_plain(_kiss_layer);
            lv_obj_set_size(dot, 8, 8);
            lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(dot, lv_color_hex(COLOR_KISS), 0);
            lv_obj_add_flag(dot, LV_OBJ_FLAG_HIDDEN);
        }

        // HUD: signal icons, state, meters, counts
        _hud = make_plain(_kiss_layer);
        lv_obj_set_size(_hud, 430, 236);
        lv_obj_set_pos(_hud, 16, 16);
        lv_obj_set_style_bg_color(_hud, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(_hud, LV_OPA_60, 0);
        lv_obj_set_style_radius(_hud, 14, 0);
        lv_obj_set_style_pad_all(_hud, 14, 0);

        _icon_cam = make_label(_hud, &lv_font_montserrat_36, COLOR_DIM, LV_SYMBOL_VIDEO);
        lv_obj_set_pos(_icon_cam, 0, 0);
        _icon_mic = make_label(_hud, &lv_font_montserrat_36, COLOR_DIM, LV_SYMBOL_AUDIO);
        lv_obj_set_pos(_icon_mic, 64, 0);
        _label_state = make_label(_hud, &lv_font_montserrat_18, 0xF4F3F3, "");
        lv_obj_set_pos(_label_state, 120, 10);

        lv_obj_t* l = make_label(_hud, &lv_font_montserrat_16, 0xBBBBBB, "Pucker");
        lv_obj_set_pos(l, 0, 52);
        _bar_pucker = make_bar(_hud, COLOR_KISS);
        lv_obj_set_pos(_bar_pucker, 0, 74);
        l = make_label(_hud, &lv_font_montserrat_16, 0xBBBBBB, "Sound");
        lv_obj_set_pos(l, 0, 96);
        _bar_sound = make_bar(_hud, 0x7FD1FF);
        lv_obj_set_pos(_bar_sound, 0, 118);
        _label_counts = make_label(_hud, &lv_font_montserrat_16, 0xF4F3F3, "");
        lv_obj_set_pos(_label_counts, 0, 144);

        // Result banner
        _banner = make_label(_kiss_layer, &lv_font_montserrat_44, COLOR_KISS, "");
        lv_obj_align(_banner, LV_ALIGN_BOTTOM_MID, 0, -100);  // clear of the corner preview
        lv_obj_set_style_bg_color(_banner, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(_banner, LV_OPA_50, 0);
        lv_obj_set_style_pad_hor(_banner, 24, 0);
        lv_obj_set_style_pad_ver(_banner, 8, 0);
        lv_obj_set_style_radius(_banner, 16, 0);
        lv_obj_add_flag(_banner, LV_OBJ_FLAG_HIDDEN);

        // Heart burst: two circles and a rotated square
        _heart = make_plain(_kiss_layer);
        lv_obj_set_size(_heart, 160, 150);
        lv_obj_align(_heart, LV_ALIGN_CENTER, 0, 0);
        lv_obj_set_style_transform_pivot_x(_heart, 80, 0);
        lv_obj_set_style_transform_pivot_y(_heart, 75, 0);
        lv_obj_add_flag(_heart, LV_OBJ_FLAG_HIDDEN);
        for (int i = 0; i < 2; i++) {
            lv_obj_t* c = make_plain(_heart);
            lv_obj_set_size(c, 84, 84);
            lv_obj_set_pos(c, i == 0 ? 8 : 68, 10);
            lv_obj_set_style_radius(c, LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(c, lv_color_hex(COLOR_KISS), 0);
        }
        lv_obj_t* sq = make_plain(_heart);
        lv_obj_set_size(sq, 84, 84);
        lv_obj_set_pos(sq, 38, 40);
        lv_obj_set_style_bg_opa(sq, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(sq, lv_color_hex(COLOR_KISS), 0);
        lv_obj_set_style_transform_pivot_x(sq, 42, 0);
        lv_obj_set_style_transform_pivot_y(sq, 42, 0);
        lv_obj_set_style_transform_rotation(sq, 450, 0);
    }

    void set_kiss_mode(bool on)
    {
        if (on == _kiss_mode || _btn_kiss == nullptr) {
            return;
        }
        _kiss_mode = on;
        mclog::tagInfo(_tag, "kiss mode {}", on);
        GetHAL()->setKissSensingEnable(on);
        if (on) {
            _detector.reset();
            {
                std::lock_guard<std::mutex> lock(GetHAL()->audioEvents.mutex);
                _last_smack_seen = GetHAL()->audioEvents.smackTimesMs.empty()
                                       ? 0
                                       : GetHAL()->audioEvents.smackTimesMs.back();
            }
            // Small live preview in the corner; kiss photos are shown big
            update_camera_canvas();
            hide_still();
            lv_obj_remove_flag(_kiss_layer, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(_btn_kiss_label, "Kiss mode: ON");
            close_time_panel();
            lv_obj_add_flag(_btn_time, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(_btn_review, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(_btn_stories, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(_face_thr_box, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(_btn_kiss, lv_color_hex(COLOR_KISS), 0);
        } else {
            lv_obj_add_flag(_kiss_layer, LV_OBJ_FLAG_HIDDEN);
            hide_still();
            if (_still_buf) {  // give the 1.8 MB back for photo review
                lv_image_set_src(_still, nullptr);
                free(_still_buf);
                _still_buf = nullptr;
            }
            update_camera_canvas();
            lv_label_set_text(_btn_kiss_label, "Kiss mode");
            lv_obj_remove_flag(_btn_time, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(_btn_review, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(_btn_stories, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(_face_thr_box, LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_style_bg_color(_btn_kiss, lv_color_hex(0x383838), 0);
        }
    }

    // Camera-frame (1280x720) point to screen coordinates inside the small Kiss mode preview
    void frame_to_canvas(float fx, float fy, int32_t& x, int32_t& y)
    {
        x = PV_X + (int32_t)(fx * PV_SCALE);
        y = PV_Y + (int32_t)(fy * PV_SCALE);
    }

    // Copy the captured kiss frame and show it full screen for a few seconds
    void show_still(uint32_t now)
    {
        const uint8_t* frame = GetHAL()->getKissFrame();
        if (frame == nullptr) {
            return;
        }
        const uint32_t size = 1280 * 720 * 2;
        if (_still_buf == nullptr) {
            _still_buf = (uint8_t*)malloc(size);  // PSRAM (large allocations go there)
            if (_still_buf == nullptr) {
                return;
            }
        }
        memcpy(_still_buf, frame, size);
        _still_dsc.header.magic  = LV_IMAGE_HEADER_MAGIC;
        _still_dsc.header.cf     = LV_COLOR_FORMAT_RGB565;
        _still_dsc.header.w      = 1280;
        _still_dsc.header.h      = 720;
        _still_dsc.header.stride = 1280 * 2;
        _still_dsc.data_size     = size;
        _still_dsc.data          = _still_buf;
        lv_image_cache_drop(&_still_dsc);
        lv_image_set_src(_still, &_still_dsc);
        lv_obj_invalidate(_still);
        lv_obj_remove_flag(_still, LV_OBJ_FLAG_HIDDEN);
        set_visible(_prompt, false);
        _still_until = now + STILL_MS;
    }

    void hide_still()
    {
        _still_until = 0;
        if (_still) lv_obj_add_flag(_still, LV_OBJ_FLAG_HIDDEN);
    }

    void show_banner(const char* text, uint32_t color, const lv_font_t* font, uint32_t now)
    {
        lv_label_set_text(_banner, text);
        lv_obj_set_style_text_color(_banner, lv_color_hex(color), 0);
        lv_obj_set_style_text_font(_banner, font, 0);
        lv_obj_remove_flag(_banner, LV_OBJ_FLAG_HIDDEN);
        _banner_until = now + 1800;
    }

    // ESC/POS ticket for a detected kiss
    void print_kiss_ticket(bool confirmed, int total)
    {
        char stamp[32] = "";
        time_t now_t   = time(nullptr);
        struct tm tm_now;
        localtime_r(&now_t, &tm_now);
        strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &tm_now);

        // Command bytes contain 0x00, so build them byte by byte (a string literal would stop at the NUL)
        std::string t;
        auto cmd = [&t](std::initializer_list<uint8_t> bytes) {
            for (uint8_t b : bytes) t.push_back((char)b);
        };
        cmd({0x1B, 0x40});        // ESC @      init
        cmd({0x1B, 0x61, 0x01});  // ESC a 1    centre
        cmd({0x1B, 0x21, 0x38});  // ESC ! 0x38 bold + double height + double width (Adafruit printer print mode)
        t += confirmed ? "AIR KISS!\n" : "Silent air kiss\n";
        cmd({0x1B, 0x21, 0x00});  // normal print mode
        t += confirmed ? "seen + heard\n" : "seen\n";
        t += stamp;
        t += "\n";
        char line[32];
        snprintf(line, sizeof(line), "Kiss #%d\n", total);
        t += line;
        GetHAL()->printerWriteTicket(t);  // appends a random story from /sd/kiss/stories, then feeds
    }

    // Kiss mode redraw economy: every LVGL invalidation makes the screen render, which holds the display lock
    // and freezes the live preview, so only touch widgets whose content actually changed
    static void set_text_if_changed(lv_obj_t* label, const char* text)
    {
        if (strcmp(lv_label_get_text(label), text) != 0) {
            lv_label_set_text(label, text);
        }
    }
    static void set_visible(lv_obj_t* obj, bool visible)
    {
        if (visible == lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN)) {
            if (visible) lv_obj_remove_flag(obj, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
        }
    }
    static void set_text_color_if_changed(lv_obj_t* obj, uint32_t color)
    {
        if (lv_color_to_u32(lv_obj_get_style_text_color(obj, 0)) != lv_color_to_u32(lv_color_hex(color))) {
            lv_obj_set_style_text_color(obj, lv_color_hex(color), 0);
        }
    }

    void update_kiss_ui()
    {
        uint32_t now = GetHAL()->millis();
        auto event   = _detector.update(now, GetHAL()->visionData, GetHAL()->audioEvents);
        auto& out    = _detector.output();
        GetHAL()->setKissFrameCapture(out.puckerLikely);
        GetHAL()->keepKissFrame(out.photoFrameId);

        // Any new smack flashes the mic icon right away
        {
            std::lock_guard<std::mutex> lock(GetHAL()->audioEvents.mutex);
            auto& q = GetHAL()->audioEvents.smackTimesMs;
            if (!q.empty() && q.back() != _last_smack_seen) {
                _last_smack_seen = q.back();
                _mic_lit_until   = now + 700;
            }
        }

        switch (event) {
            case kiss::AirKissDetector::Event::Confirmed:
                show_banner("Air kiss!", COLOR_KISS, &lv_font_montserrat_44, now);
                _cam_lit_until = now + 1800;
                _mic_lit_until = now + 1800;
                _heart_start   = now;
                _heart_big     = true;
                GetHAL()->setSpeakerVolume(100);  // the default 60% was inaudible in a room
                {
                    // Timing of each step: the UI froze for ~4 s after a kiss
                    uint32_t t0 = GetHAL()->millis();
                    audio::play_melody({84, 88, 91}, 0.15);  // rising C-E-G, two octaves up: the speaker barely plays below ~600 Hz
                    uint32_t t1 = GetHAL()->millis();
                    GetHAL()->saveKissFrame("confirmed");
                    uint32_t t2 = GetHAL()->millis();
                    show_still(now);
                    uint32_t t3 = GetHAL()->millis();
                    print_kiss_ticket(true, out.confirmedCount + out.silentCount);
                    uint32_t t4 = GetHAL()->millis();
                    mclog::tagInfo("panel-camera", "kiss handling: melody {} ms, save {} ms, still {} ms, ticket {} ms",
                                   t1 - t0, t2 - t1, t3 - t2, t4 - t3);
                }
                break;
            case kiss::AirKissDetector::Event::Silent:
                show_banner("Silent air kiss", COLOR_KISS, &lv_font_montserrat_38, now);
                _cam_lit_until = now + 1800;
                _heart_start   = now;
                _heart_big     = false;
                GetHAL()->setSpeakerVolume(100);
                {
                    // Timing of each step: the UI froze for ~4 s after a kiss
                    uint32_t t0 = GetHAL()->millis();
                    audio::play_melody({88, 84}, 0.15);  // falling E-C, high enough for the small speaker
                    uint32_t t1 = GetHAL()->millis();
                    GetHAL()->saveKissFrame("silent");
                    uint32_t t2 = GetHAL()->millis();
                    show_still(now);
                    uint32_t t3 = GetHAL()->millis();
                    print_kiss_ticket(false, out.confirmedCount + out.silentCount);
                    uint32_t t4 = GetHAL()->millis();
                    mclog::tagInfo("panel-camera", "kiss handling: melody {} ms, save {} ms, still {} ms, ticket {} ms",
                                   t1 - t0, t2 - t1, t3 - t2, t4 - t3);
                }
                break;
            case kiss::AirKissDetector::Event::PuckerStart:
                show_banner("Pucker detected", 0xBBBBBB, &lv_font_montserrat_28, now);
                _cam_lit_until = now + 1200;
                break;
            case kiss::AirKissDetector::Event::PuckerEnd:
                // Photo = the last frame where the pucker was still seen; saved only if this becomes a kiss
                GetHAL()->holdKissFrame(out.photoFrameId);
                break;
            case kiss::AirKissDetector::Event::SmackOnly:
                // Audio alone never counts as a kiss: just flash the mic icon
                _mic_lit_until = now + 1200;
                break;
            default:
                break;
        }

        // Face box and mouth corners
        if (out.hasFace) {
            int32_t x, y;
            frame_to_canvas(out.face.x, out.face.y, x, y);
            lv_obj_set_pos(_face_box, x, y);
            lv_obj_set_size(_face_box, (int32_t)(out.face.w * PV_SCALE), (int32_t)(out.face.h * PV_SCALE));
            {
                lv_color_t c = lv_color_hex(out.state == kiss::AirKissDetector::State::Pucker ? COLOR_KISS : 0x7FD1FF);
                if (lv_color_to_u32(lv_obj_get_style_border_color(_face_box, 0)) != lv_color_to_u32(c)) {
                    lv_obj_set_style_border_color(_face_box, c, 0);
                }
            }
            set_visible(_face_box, true);
            const kiss::AirKissDetector::Point* m[2] = {&out.mouthL, &out.mouthR};
            for (int i = 0; i < 2; i++) {
                frame_to_canvas(m[i]->x, m[i]->y, x, y);
                lv_obj_set_pos(_mouth_dot[i], x - 4, y - 4);
                set_visible(_mouth_dot[i], true);
            }
        } else {
            set_visible(_face_box, false);
            set_visible(_mouth_dot[0], false);
            set_visible(_mouth_dot[1], false);
        }
        // The prompt shows only while a face is in view, and not over a kiss photo
        if (_prompt) {
            set_visible(_prompt, out.hasFace && _still_until == 0);
            // While the detector settles on a face that just arrived or moved, ask for stillness instead
            set_text_if_changed(_prompt, out.state == kiss::AirKissDetector::State::Calibrating
                                             ? "Hold still..."
                                             : "Blow a kiss at the camera!");
        }

        // Meters
        lv_bar_set_value(_bar_pucker, (int32_t)(out.puckerLevel * 100), LV_ANIM_OFF);
        lv_bar_set_value(_bar_sound, out.micPaused ? 0 : (int32_t)(out.soundLevel * 100), LV_ANIM_OFF);

        // Signal icons: camera lit while puckering or after a kiss, mic lit after a smack
        bool cam_lit = out.state == kiss::AirKissDetector::State::Pucker || now < _cam_lit_until;
        bool mic_lit = now < _mic_lit_until;
        set_text_color_if_changed(_icon_cam, cam_lit ? COLOR_KISS : COLOR_DIM);
        set_text_color_if_changed(_icon_mic, mic_lit ? COLOR_KISS : COLOR_DIM);

        const char* state_text = "";
        switch (out.state) {
            case kiss::AirKissDetector::State::NoFace: state_text = "No face"; break;
            case kiss::AirKissDetector::State::Calibrating: state_text = "Hold still..."; break;
            case kiss::AirKissDetector::State::Watching: state_text = "Watching"; break;
            case kiss::AirKissDetector::State::Pucker: state_text = "Pucker!"; break;
            case kiss::AirKissDetector::State::Cooldown: state_text = "Got it"; break;
        }
        set_text_if_changed(_label_state, state_text);
        std::string photo = GetHAL()->getLastKissPhoto();
        // Use libc snprintf: LVGL's built-in printf has no float support, which shifts the following args
        char counts[160];
        snprintf(counts, sizeof(counts), "Kisses: %d (%d silent)\nFace det: %.1f fps\n%s%s",
                 out.confirmedCount + out.silentCount, out.silentCount, out.fps, photo.empty() ? "" : "Photo: ",
                 photo.c_str());
        set_text_if_changed(_label_counts, counts);

        // Kiss photo timeout
        if (_still_until != 0 && now >= _still_until) {
            hide_still();
        }

        // Banner timeout
        if (_banner_until != 0 && now >= _banner_until) {
            _banner_until = 0;
            lv_obj_add_flag(_banner, LV_OBJ_FLAG_HIDDEN);
        }

        // Heart burst animation (0.9 s)
        if (_heart_start != 0) {
            float p = (now - _heart_start) / 900.0f;
            if (p >= 1.0f) {
                _heart_start = 0;
                lv_obj_add_flag(_heart, LV_OBJ_FLAG_HIDDEN);
            } else {
                float max_scale = _heart_big ? 2.2f : 1.4f;
                int32_t scale   = (int32_t)(256 * (0.4f + p * (max_scale - 0.4f)));
                lv_obj_set_style_transform_scale(_heart, scale, 0);
                lv_obj_set_style_opa(_heart, (lv_opa_t)(255 * (1.0f - p * p)), 0);
                lv_obj_remove_flag(_heart, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    void update_camera_canvas()
    {
        if (_kiss_mode) {
            // The canvas is center-aligned, so its position is an offset from the screen center
            _camera_canvas->setPos(PV_X + PV_W / 2 - 640, PV_Y + PV_H / 2 - 360);
            _camera_canvas->setSize(PV_W, PV_H);
            _camera_canvas->setRadius(12);
        } else if (_is_camera_minimized) {
            _camera_canvas->setPos(141, 0);
            _camera_canvas->setSize(760, 440);
            _camera_canvas->setRadius(12);
        } else {
            _camera_canvas->setPos(0, 0);
            _camera_canvas->setSize(1280, 720);
            _camera_canvas->setRadius(0);
        }
    }
};

void PanelCamera::init()
{
    _btn_camera = std::make_unique<Container>(lv_screen_active());
    _btn_camera->align(LV_ALIGN_CENTER, 598, 10);
    _btn_camera->setSize(83, 97);
    _btn_camera->setOpa(0);
    _btn_camera->onClick().connect([&] {
        audio::play_next_tone_progression();

        // Create window
        _window = std::make_unique<CameraWindow>();
        _window->init(lv_screen_active());
        _window->open();
    });

    // Startup ticket on the thermal printer
    {
        char stamp[32] = "";
        time_t now_t   = time(nullptr);
        struct tm tm_now;
        localtime_r(&now_t, &tm_now);
        strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", &tm_now);
        std::string t = "Air Kiss Detector\nstarted ";
        t += stamp;
        t += "\n\n\n\n";
        GetHAL()->printerWrite(t);
    }

    // Boot straight into the camera feed (closing the window returns to the launcher)
    _window = std::make_unique<CameraWindow>();
    _window->init(lv_screen_active());
    _window->open(true);  // no opening animation
}

void PanelCamera::update(bool isStacked)
{
    if (_window) {
        _window->update();
        if (_window->getState() == ui::Window::State_t::Closed) {
            _window.reset();
        }
    }
}
