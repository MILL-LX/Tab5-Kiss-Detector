/*
 * SPDX-License-Identifier: MIT
 *
 * Adafruit Mini Thermal Receipt Printer (TTL serial). Only the Tab5's TX is needed: leave the printer's TX
 * unconnected, since it may drive 5 V. Power the printer from its own 5-9 V / 2 A supply, grounds joined.
 *
 * Serial thermal printer on Grove Port A: G54 = TX (white wire), G53 = RX (yellow wire), 3.3 V logic.
 * Port A's pins are normally the external I2C bus, but that is only used by the I2C scan panel, which is not
 * in this build. Do not power the printer from the Grove 5 V pin; use its own supply with a common ground.
 */
#include "hal/hal_esp32.h"
#include <mooncake_log.h>
#include <driver/uart.h>
#include <mutex>
#include <string>
#include <vector>
#include <cstdio>
#include <algorithm>
#include <cmath>
#include <dirent.h>
#include <esp_random.h>
#include <nvs_flash.h>
#include <nvs.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

#define PRINTER_UART      UART_NUM_2  // UART1 is the RS-485 port
#define PRINTER_TX_PIN    54
#define PRINTER_RX_PIN    53
#define PRINTER_BAUD      9600  // Mo's Adafruit Mini Thermal Receipt Printer runs at 9600 (per its self-test page; some ship at 19200)
#define PRINTER_TX_BUFFER 4096

static const char* TAG = "printer";
static std::mutex printer_mutex;
static bool printer_ready = false;

static bool printer_init()
{
    if (printer_ready) {
        return true;
    }
    uart_config_t cfg = {
        .baud_rate  = PRINTER_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    // TX buffer large enough for a ticket, so writes return immediately
    if (uart_driver_install(PRINTER_UART, 256, PRINTER_TX_BUFFER, 0, nullptr, 0) != ESP_OK ||
        uart_param_config(PRINTER_UART, &cfg) != ESP_OK ||
        uart_set_pin(PRINTER_UART, PRINTER_TX_PIN, PRINTER_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        mclog::tagError(TAG, "uart init failed");
        return false;
    }
    mclog::tagInfo(TAG, "printer uart{} ready: tx G{}, rx G{}, {} baud", (int)PRINTER_UART, PRINTER_TX_PIN,
                   PRINTER_RX_PIN, PRINTER_BAUD);
    printer_ready = true;
    return true;
}

void HalEsp32::printerWrite(const std::string& data)
{
    std::lock_guard<std::mutex> lock(printer_mutex);
    if (!printer_init()) {
        return;
    }
    int n = uart_write_bytes(PRINTER_UART, data.data(), data.size());
    mclog::tagInfo(TAG, "sent {} bytes", n);
}

/* ------------------------------ Kiss stories ------------------------------ */
// Each kiss ticket gets the text of a random file from /sd/kiss/stories appended. Reading the card and
// printing a long story both take time, so tickets are queued to a background task.

#define PRINTER_COLUMNS   32     // characters per line in the printer's normal font
#define STORY_MAX_BYTES   4096   // longer files are cut off
#define LINE_PRINT_MS     120    // let the printer keep up (no flow control): pause after each line

bool kiss_sd_mount();  // hal_camera.cpp

static QueueHandle_t ticket_queue = nullptr;  // holds std::string* (ticket head)

// Story printing on/off, kept in NVS ("kiss" namespace, key "stories") so it survives power cycles
static std::atomic<int> print_stories{-1};  // -1 = not loaded yet

static bool nvs_ready()
{
    static bool ready = false;
    if (!ready) {
        esp_err_t err = nvs_flash_init();
        if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            nvs_flash_erase();
            err = nvs_flash_init();
        }
        ready = (err == ESP_OK);
    }
    return ready;
}

bool HalEsp32::getPrintStories()
{
    if (print_stories < 0) {
        uint8_t v = 1;  // default: on
        nvs_handle_t h;
        if (nvs_ready() && nvs_open("kiss", NVS_READONLY, &h) == ESP_OK) {
            nvs_get_u8(h, "stories", &v);
            nvs_close(h);
        }
        print_stories = v ? 1 : 0;
    }
    return print_stories == 1;
}

void HalEsp32::setPrintStories(bool enable)
{
    print_stories = enable ? 1 : 0;
    nvs_handle_t h;
    if (nvs_ready() && nvs_open("kiss", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "stories", enable ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    mclog::tagInfo(TAG, "print stories: {}", enable);
}

// Face detector confidence (lives here with the other "kiss" NVS settings); the inference task picks it up
// between runs
extern void kiss_face_threshold_apply(float thr);
static int face_thr_pct = -1;

float HalEsp32::getFaceDetThreshold()
{
    if (face_thr_pct < 0) {
        uint8_t v = 30;  // default 0.30
        nvs_handle_t h;
        if (nvs_ready() && nvs_open("kiss", NVS_READONLY, &h) == ESP_OK) {
            nvs_get_u8(h, "face_thr", &v);
            nvs_close(h);
        }
        face_thr_pct = std::clamp((int)v, 10, 90);
    }
    return face_thr_pct / 100.0f;
}

void HalEsp32::setFaceDetThreshold(float thr, bool save)
{
    face_thr_pct = std::clamp((int)lroundf(thr * 100), 10, 90);
    kiss_face_threshold_apply(face_thr_pct / 100.0f);
    if (save) {
        nvs_handle_t h;
        if (nvs_ready() && nvs_open("kiss", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u8(h, "face_thr", (uint8_t)face_thr_pct);
            nvs_commit(h);
            nvs_close(h);
        }
        mclog::tagInfo(TAG, "face det threshold: {:.2f}", face_thr_pct / 100.0f);
    }
}

// The printer's built-in font is ASCII-only here, so map UTF-8 to ASCII: accented Latin letters lose their
// accents (Portuguese stays readable: "coração" -> "coracao"), common punctuation becomes its ASCII twin,
// anything else is dropped
static std::string to_printable(const std::string& in)
{
    // U+00C0..U+00FF without accents
    static const char* latin1 =
        "AAAAAAACEEEEIIII"   // C0-CF
        "DNOOOOOxOUUUUYPs"   // D0-DF
        "aaaaaaaceeeeiiii"   // E0-EF
        "dnooooo/ouuuuypy";  // F0-FF
    std::string out;
    for (size_t i = 0; i < in.size();) {
        unsigned char c = in[i];
        uint32_t cp;
        int len;
        if (c < 0x80) { cp = c; len = 1; }
        else if ((c & 0xE0) == 0xC0) { cp = c & 0x1F; len = 2; }
        else if ((c & 0xF0) == 0xE0) { cp = c & 0x0F; len = 3; }
        else if ((c & 0xF8) == 0xF0) { cp = c & 0x07; len = 4; }
        else { i++; continue; }
        if (i + len > in.size()) break;
        for (int k = 1; k < len; k++) cp = (cp << 6) | (in[i + k] & 0x3F);
        i += len;

        if (cp == '\n' || (cp >= 0x20 && cp < 0x7F)) out.push_back((char)cp);
        else if (cp == '\t') out.push_back(' ');
        else if (cp >= 0xC0 && cp <= 0xFF) {
            if (cp == 0xC6) out += "AE";
            else if (cp == 0xE6) out += "ae";
            else if (cp == 0xDF) out += "ss";
            else out.push_back(latin1[cp - 0xC0]);
        }
        else if (cp == 0x2018 || cp == 0x2019) out += "'";
        else if (cp == 0x201C || cp == 0x201D || cp == 0xAB || cp == 0xBB) out += "\"";
        else if (cp == 0x2013 || cp == 0x2014) out += "-";
        else if (cp == 0x2026) out += "...";
        else if (cp == 0xA0) out += " ";
        else if (cp == 0xBA) out += "o";   // numero ordinal: 1º
        else if (cp == 0xAA) out += "a";   // 1ª
        else if (cp == 0x20AC) out += "EUR";
    }
    return out;
}

// Word-wrap to the printer width so words aren't split mid-way
static std::vector<std::string> wrap_lines(const std::string& text)
{
    std::vector<std::string> lines;
    size_t start = 0;
    while (start <= text.size()) {
        size_t nl         = text.find('\n', start);
        std::string para  = text.substr(start, nl == std::string::npos ? std::string::npos : nl - start);
        std::string line;
        size_t p = 0;
        while (p < para.size()) {
            size_t sp        = para.find(' ', p);
            std::string word = para.substr(p, sp == std::string::npos ? std::string::npos : sp - p);
            p                = (sp == std::string::npos) ? para.size() : sp + 1;
            while (word.size() > PRINTER_COLUMNS) {  // very long word: hard split
                if (!line.empty()) { lines.push_back(line); line.clear(); }
                lines.push_back(word.substr(0, PRINTER_COLUMNS));
                word = word.substr(PRINTER_COLUMNS);
            }
            if (line.empty()) line = word;
            else if (line.size() + 1 + word.size() <= PRINTER_COLUMNS) line += " " + word;
            else { lines.push_back(line); line = word; }
        }
        lines.push_back(line);
        if (nl == std::string::npos) break;
        start = nl + 1;
    }
    while (!lines.empty() && lines.back().empty()) lines.pop_back();
    return lines;
}

static std::string random_story()
{
    if (!kiss_sd_mount()) {
        return "";
    }
    std::vector<std::string> files;
    DIR* dir = opendir("/sd/kiss/stories");
    if (dir == nullptr) {
        return "";
    }
    while (struct dirent* e = readdir(dir)) {
        // Skip hidden files, including the "._name" files macOS writes next to every file it copies
        if (e->d_type == DT_REG && e->d_name[0] != '.') {
            files.push_back(e->d_name);
        }
    }
    closedir(dir);
    if (files.empty()) {
        mclog::tagInfo(TAG, "no story files in /sd/kiss/stories");
        return "";
    }
    const std::string& name = files[esp_random() % files.size()];
    std::string path        = "/sd/kiss/stories/" + name;
    FILE* f                 = fopen(path.c_str(), "rb");
    if (f == nullptr) {
        mclog::tagError(TAG, "can't open {}", path);
        return "";
    }
    std::string text(STORY_MAX_BYTES, '\0');
    size_t n = fread(text.data(), 1, STORY_MAX_BYTES, f);
    fclose(f);
    text.resize(n);
    if (text.size() >= 3 && (uint8_t)text[0] == 0xEF && (uint8_t)text[1] == 0xBB && (uint8_t)text[2] == 0xBF) {
        text.erase(0, 3);  // UTF-8 byte order mark
    }
    mclog::tagInfo(TAG, "story: {} ({} of {} files)", name, n, files.size());
    return text;
}

static void ticket_task(void* arg)
{
    std::string* head = nullptr;
    while (true) {
        if (xQueueReceive(ticket_queue, &head, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        std::string story = print_stories == 0 ? "" : to_printable(random_story());
        {
            std::lock_guard<std::mutex> lock(printer_mutex);
            if (printer_init()) {
                uart_write_bytes(PRINTER_UART, head->data(), head->size());
                uart_wait_tx_done(PRINTER_UART, pdMS_TO_TICKS(2000));
                vTaskDelay(pdMS_TO_TICKS(LINE_PRINT_MS * 6));  // the header's big lines take longer to print
                int lines = 0;
                if (!story.empty()) {
                    uart_write_bytes(PRINTER_UART, "\n", 1);
                    for (auto& line : wrap_lines(story)) {
                        std::string l = line + "\n";
                        uart_write_bytes(PRINTER_UART, l.data(), l.size());
                        uart_wait_tx_done(PRINTER_UART, pdMS_TO_TICKS(500));
                        vTaskDelay(pdMS_TO_TICKS(LINE_PRINT_MS));
                        lines++;
                    }
                }
                const char feed[] = {0x1B, 0x64, 0x04};  // ESC d 4: feed 4 lines so the ticket clears the cutter
                uart_write_bytes(PRINTER_UART, feed, sizeof(feed));
                mclog::tagInfo(TAG, "ticket sent: {} byte header + {} story lines", head->size(), lines);
            }
        }
        delete head;
    }
}

void HalEsp32::printerWriteTicket(const std::string& head)
{
    if (ticket_queue == nullptr) {
        ticket_queue = xQueueCreate(4, sizeof(std::string*));
        xTaskCreatePinnedToCore(ticket_task, "ticket", 8 * 1024, nullptr, 1, nullptr, 0);
    }
    auto* job = new std::string(head);
    if (xQueueSend(ticket_queue, &job, 0) != pdTRUE) {
        mclog::tagWarn(TAG, "ticket queue full, dropped");
        delete job;
    }
}
