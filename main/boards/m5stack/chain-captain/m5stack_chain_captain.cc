#include "wifi_board.h"
#include "codecs/es8311_audio_codec.h"
#include "display/lcd_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "i2c_device.h"
#include "assets/lang_config.h"
#include "backlight.h"
#include "power_save_timer.h"
#include "settings.h"
#include "display/lvgl_display/lvgl_theme.h"
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_gc9a01.h>
#include <driver/spi_common.h>
#include <esp_log.h>
#include <wifi_manager.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "M5IOE1.h"
#include "M5PM1.h"
#include "esp_timer.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <memory>
#include <mutex>

#define TAG "M5StackChainCaptainBoard"

// HSD015BPN2-A0 240x240 panel with JD9853A controller.
// Initialization values are aligned with M5GFX Panel_JD9853.
static const gc9a01_lcd_init_cmd_t kJd9853aInitCommands[] = {
    {0x01, nullptr, 0, 20},
    {0xDF, (uint8_t[]){0x98, 0x53}, 2, 0},
    {0xDE, (uint8_t[]){0x00}, 1, 0},
    {0xB2, (uint8_t[]){0x38}, 1, 0},
    {0xB7, (uint8_t[]){0x00, 0x29, 0x00, 0x51}, 4, 0},
    {0xBB, (uint8_t[]){0x28, 0x2F, 0x55, 0x73, 0x63, 0xF0}, 6, 0},
    {0xC0, (uint8_t[]){0x22, 0xA2}, 2, 0},
    {0xC1, (uint8_t[]){0x12}, 1, 0},
    {0xC3, (uint8_t[]){0x7D, 0x08, 0x08, 0x0C, 0xC2, 0x72, 0x22, 0x88}, 8, 0},
    {0xC4, (uint8_t[]){0x00, 0x00, 0xA0, 0x79, 0x0A, 0x0B, 0x16, 0x79,
                       0x0A, 0x0B, 0x16, 0x82}, 12, 0},
    {0xC8, (uint8_t[]){0x3F, 0x29, 0x23, 0x20, 0x27, 0x2D, 0x2A, 0x2B,
                       0x2A, 0x28, 0x25, 0x17, 0x12, 0x0D, 0x07, 0x02,
                       0x3F, 0x29, 0x23, 0x20, 0x27, 0x2D, 0x2A, 0x2B,
                       0x2A, 0x28, 0x25, 0x17, 0x12, 0x0D, 0x07, 0x02}, 32, 0},
    {0xD0, (uint8_t[]){0x04, 0x04, 0x6A, 0x1C, 0x03}, 5, 0},
    {0xD7, (uint8_t[]){0x00, 0x20}, 2, 0},
    {0xE6, (uint8_t[]){0x10}, 1, 0},
    {0xDE, (uint8_t[]){0x01}, 1, 0},
    {0xBB, (uint8_t[]){0x04}, 1, 0},
    {0xD7, (uint8_t[]){0x12}, 1, 0},
    {0xB7, (uint8_t[]){0x03, 0x13, 0xE5, 0x38, 0x38}, 5, 0},
    {0xC1, (uint8_t[]){0x14, 0x15, 0xC0}, 3, 0},
    {0xC2, (uint8_t[]){0x06, 0x3A}, 2, 0},
    {0xC4, (uint8_t[]){0x72, 0x12}, 2, 0},
    {0xBE, (uint8_t[]){0x00}, 1, 0},
    {0xDE, (uint8_t[]){0x00}, 1, 0},
    {0x35, (uint8_t[]){0x00}, 1, 0},
    {0x36, (uint8_t[]){0x00}, 1, 0},
    {0x3A, (uint8_t[]){0x05}, 1, 0},
    {0x2A, (uint8_t[]){0x00, 0x00, 0x00, 0xEF}, 4, 0},
    {0x2B, (uint8_t[]){0x00, 0x00, 0x00, 0xEF}, 4, 0},
    {0x11, nullptr, 0, 120},
    {0x29, nullptr, 0, 10},
};



typedef enum {
    BSP_PA_MODE_1 = 1,
    BSP_PA_MODE_2 = 2,
    BSP_PA_MODE_3 = 3,
    BSP_PA_MODE_4 = 4,
} bsp_pa_mode_t;

class M5Ioe1Backlight : public Backlight {
public:
    explicit M5Ioe1Backlight(M5IOE1& ioe) : ioe_(ioe) {
        brightness_ = 100;
        target_brightness_ = 100;
    }

protected:
    void SetBrightnessImpl(uint8_t brightness) override {
        if (brightness != target_brightness_ && brightness != 0 && brightness != 100 && (brightness % 5) != 0) {
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        ioe_.setPwmDuty(M5IOE1_PWM_CH3, brightness, false, true);
    }

private:
    M5IOE1& ioe_;
    std::mutex mutex_;
};

class ChainCaptainDisplay : public SpiLcdDisplay {
public:
    using SpiLcdDisplay::SpiLcdDisplay;

    ~ChainCaptainDisplay() override {
        if (vol_hud_timer_ != nullptr) {
            esp_timer_stop(vol_hud_timer_);
            esp_timer_delete(vol_hud_timer_);
            vol_hud_timer_ = nullptr;
        }
    }

    void SetupUI() override {
        SpiLcdDisplay::SetupUI();
        DisplayLockGuard lock(this);

        if (bottom_bar_ != nullptr) {
            lv_obj_set_style_max_height(bottom_bar_, 82, 0);
            lv_obj_set_style_clip_corner(bottom_bar_, true, 0);
        }

        auto* screen = lv_screen_active();
        vol_up_hint_ = CreateHintPill(screen, "+", LV_ALIGN_TOP_RIGHT, -2, 34, &vol_up_hint_label_);
        vol_down_hint_ = CreateHintPill(screen, "-", LV_ALIGN_BOTTOM_RIGHT, -2, -36, &vol_down_hint_label_);

        // 60s sleep clock pill (shown only during power-save mode above sleeping fatfish)
        sleep_clock_box_ = lv_obj_create(screen);
        lv_obj_set_size(sleep_clock_box_, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_style_radius(sleep_clock_box_, 10, 0);
        lv_obj_set_style_border_width(sleep_clock_box_, 1, 0);
        lv_obj_set_style_pad_top(sleep_clock_box_, 3, 0);
        lv_obj_set_style_pad_bottom(sleep_clock_box_, 3, 0);
        lv_obj_set_style_pad_left(sleep_clock_box_, 10, 0);
        lv_obj_set_style_pad_right(sleep_clock_box_, 10, 0);
        lv_obj_set_style_pad_row(sleep_clock_box_, 1, 0);
        lv_obj_set_scrollbar_mode(sleep_clock_box_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_set_flex_flow(sleep_clock_box_, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(sleep_clock_box_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_align(sleep_clock_box_, LV_ALIGN_TOP_MID, 0, 32);

        sleep_time_label_ = lv_label_create(sleep_clock_box_);
        lv_label_set_text(sleep_time_label_, "--:--");
        sleep_date_label_ = lv_label_create(sleep_clock_box_);
        lv_label_set_text(sleep_date_label_, "");
        lv_obj_add_flag(sleep_clock_box_, LV_OBJ_FLAG_HIDDEN);

        // Physical curtain remote overlay card (double-click USER to toggle)
        curtain_hud_ = lv_obj_create(screen);
        lv_obj_set_size(curtain_hud_, 214, 92);
        lv_obj_set_style_radius(curtain_hud_, 12, 0);
        lv_obj_set_style_border_width(curtain_hud_, 1, 0);
        lv_obj_set_style_pad_all(curtain_hud_, 6, 0);
        lv_obj_set_style_pad_row(curtain_hud_, 4, 0);
        lv_obj_set_scrollbar_mode(curtain_hud_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_set_flex_flow(curtain_hud_, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(curtain_hud_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_align(curtain_hud_, LV_ALIGN_BOTTOM_MID, 0, -10);

        curtain_title_label_ = lv_label_create(curtain_hud_);
        lv_obj_set_style_text_align(curtain_title_label_, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(curtain_title_label_, "窗帘遥控 · 双窗帘");

        curtain_status_label_ = lv_label_create(curtain_hud_);
        lv_obj_set_style_text_align(curtain_status_label_, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(curtain_status_label_, "短按K2停止 / 长按换帘");

        curtain_hint_label_ = lv_label_create(curtain_hud_);
        lv_obj_set_style_text_align(curtain_hint_label_, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_text(curtain_hint_label_, "上+开  下-关  双击退出");
        lv_obj_add_flag(curtain_hud_, LV_OBJ_FLAG_HIDDEN);

        vol_hud_ = lv_obj_create(screen);
        lv_obj_set_size(vol_hud_, 28, 118);
        lv_obj_set_style_radius(vol_hud_, 12, 0);
        lv_obj_set_style_border_width(vol_hud_, 1, 0);
        lv_obj_set_style_pad_all(vol_hud_, 4, 0);
        lv_obj_set_style_pad_row(vol_hud_, 4, 0);
        lv_obj_set_scrollbar_mode(vol_hud_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_set_flex_flow(vol_hud_, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(vol_hud_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_align(vol_hud_, LV_ALIGN_RIGHT_MID, -4, 0);

        vol_track_ = lv_obj_create(vol_hud_);
        lv_obj_set_size(vol_track_, 8, 76);
        lv_obj_set_style_radius(vol_track_, 4, 0);
        lv_obj_set_style_border_width(vol_track_, 0, 0);
        lv_obj_set_style_pad_all(vol_track_, 0, 0);
        lv_obj_set_scrollbar_mode(vol_track_, LV_SCROLLBAR_MODE_OFF);

        vol_fill_ = lv_obj_create(vol_track_);
        lv_obj_set_size(vol_fill_, 8, 54);
        lv_obj_set_style_radius(vol_fill_, 4, 0);
        lv_obj_set_style_border_width(vol_fill_, 0, 0);
        lv_obj_set_style_pad_all(vol_fill_, 0, 0);
        lv_obj_set_scrollbar_mode(vol_fill_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_align(vol_fill_, LV_ALIGN_BOTTOM_MID, 0, 0);

        vol_label_ = lv_label_create(vol_hud_);
        lv_label_set_text(vol_label_, "70");
        lv_obj_add_flag(vol_hud_, LV_OBJ_FLAG_HIDDEN);

        const esp_timer_create_args_t timer_args = {
            .callback = [](void* arg) {
                Application::GetInstance().Schedule([self = static_cast<ChainCaptainDisplay*>(arg)]() {
                    self->HideVolumeOverlay();
                });
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "vol_hud_timer",
            .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &vol_hud_timer_));

        ApplyOverlayTheme();
    }

    void SetTheme(Theme* theme) override {
        SpiLcdDisplay::SetTheme(theme);
        DisplayLockGuard lock(this);
        ApplyOverlayTheme();
    }

    void SetPowerSaveMode(bool on) override {
        SpiLcdDisplay::SetPowerSaveMode(on);
        in_power_save_ = on;
        if (!setup_ui_called_ || sleep_clock_box_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        if (on) {
            RefreshSleepClockLocked();
            lv_obj_remove_flag(sleep_clock_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(sleep_clock_box_);
        } else {
            lv_obj_add_flag(sleep_clock_box_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    void UpdateStatusBar(bool update_all = false) override {
        SpiLcdDisplay::UpdateStatusBar(update_all);
        if (in_power_save_ && setup_ui_called_ && sleep_clock_box_ != nullptr) {
            DisplayLockGuard lock(this);
            RefreshSleepClockLocked();
        }
    }

    void SetCurtainRemoteMode(bool active, const char* target_label, const char* status_text = nullptr) {
        if (!setup_ui_called_ || curtain_hud_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        if (active) {
            if (vol_up_hint_label_ != nullptr) {
                lv_label_set_text(vol_up_hint_label_, "开");
            }
            if (vol_down_hint_label_ != nullptr) {
                lv_label_set_text(vol_down_hint_label_, "关");
            }
            UpdateCurtainStatusLocked(target_label, status_text ? status_text : "短按K2停止 / 长按换帘");
            lv_obj_remove_flag(curtain_hud_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(curtain_hud_);
        } else {
            if (vol_up_hint_label_ != nullptr) {
                lv_label_set_text(vol_up_hint_label_, "+");
            }
            if (vol_down_hint_label_ != nullptr) {
                lv_label_set_text(vol_down_hint_label_, "-");
            }
            lv_obj_add_flag(curtain_hud_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    void UpdateCurtainStatus(const char* target_label, const char* status_text) {
        if (!setup_ui_called_ || curtain_hud_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        UpdateCurtainStatusLocked(target_label, status_text);
    }

    void ShowVolumeOverlay(int volume, bool muted, int active_dir) {
        if (!setup_ui_called_ || vol_hud_ == nullptr) {
            return;
        }
        volume = std::clamp(volume, 0, 100);
        {
            DisplayLockGuard lock(this);
            const int fill_h = (volume * 76) / 100;
            if (vol_fill_ != nullptr) {
                lv_obj_set_height(vol_fill_, std::max(fill_h, 2));
                lv_obj_set_style_bg_color(vol_fill_, lv_color_hex(muted ? 0xF87171 : 0x38BDF8), 0);
                lv_obj_align(vol_fill_, LV_ALIGN_BOTTOM_MID, 0, 0);
            }
            if (vol_label_ != nullptr) {
                std::string txt = muted ? "M" : std::to_string(volume);
                lv_label_set_text(vol_label_, txt.c_str());
            }
            if (vol_up_hint_ != nullptr) {
                lv_obj_set_style_bg_opa(vol_up_hint_, active_dir > 0 ? LV_OPA_90 : LV_OPA_40, 0);
            }
            if (vol_down_hint_ != nullptr) {
                lv_obj_set_style_bg_opa(vol_down_hint_, active_dir < 0 ? LV_OPA_90 : LV_OPA_40, 0);
            }
            lv_obj_remove_flag(vol_hud_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(vol_hud_);
        }
        if (vol_hud_timer_ != nullptr) {
            esp_timer_stop(vol_hud_timer_);
            esp_timer_start_once(vol_hud_timer_, 2000 * 1000);
        }
    }

    void HideVolumeOverlay() {
        if (!setup_ui_called_ || vol_hud_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        lv_obj_add_flag(vol_hud_, LV_OBJ_FLAG_HIDDEN);
        if (vol_up_hint_ != nullptr) {
            lv_obj_set_style_bg_opa(vol_up_hint_, LV_OPA_40, 0);
        }
        if (vol_down_hint_ != nullptr) {
            lv_obj_set_style_bg_opa(vol_down_hint_, LV_OPA_40, 0);
        }
    }

private:
    lv_obj_t* CreateHintPill(lv_obj_t* parent, const char* symbol, lv_align_t align, int32_t x_ofs, int32_t y_ofs, lv_obj_t** out_label) {
        lv_obj_t* pill = lv_obj_create(parent);
        lv_obj_set_size(pill, 18, 24);
        lv_obj_set_style_radius(pill, 9, 0);
        lv_obj_set_style_border_width(pill, 1, 0);
        lv_obj_set_style_pad_all(pill, 0, 0);
        lv_obj_set_style_bg_opa(pill, LV_OPA_40, 0);
        lv_obj_set_scrollbar_mode(pill, LV_SCROLLBAR_MODE_OFF);
        lv_obj_align(pill, align, x_ofs, y_ofs);

        lv_obj_t* lbl = lv_label_create(pill);
        lv_label_set_text(lbl, symbol);
        lv_obj_center(lbl);
        if (out_label != nullptr) {
            *out_label = lbl;
        }
        return pill;
    }

    void UpdateCurtainStatusLocked(const char* target_label, const char* status_text) {
        if (curtain_title_label_ != nullptr && target_label != nullptr) {
            std::string title = std::string("窗帘遥控 · ") + target_label;
            lv_label_set_text(curtain_title_label_, title.c_str());
        }
        if (curtain_status_label_ != nullptr && status_text != nullptr) {
            lv_label_set_text(curtain_status_label_, status_text);
        }
    }

    void RefreshSleepClockLocked() {
        time_t now = time(nullptr);
        struct tm tm_now = {};
        localtime_r(&now, &tm_now);
        if (tm_now.tm_year >= 2025 - 1900) {
            char tbuf[16];
            std::snprintf(tbuf, sizeof(tbuf), "%02d:%02d", tm_now.tm_hour, tm_now.tm_min);
            if (sleep_time_label_ != nullptr) {
                lv_label_set_text(sleep_time_label_, tbuf);
            }
            static const char* const kWeekdays[] = {"日", "一", "二", "三", "四", "五", "六"};
            char dbuf[32];
            std::snprintf(dbuf, sizeof(dbuf), "%d月%d日 周%s",
                          tm_now.tm_mon + 1, tm_now.tm_mday, kWeekdays[tm_now.tm_wday % 7]);
            if (sleep_date_label_ != nullptr) {
                lv_label_set_text(sleep_date_label_, dbuf);
            }
        }
    }

    void ApplyOverlayTheme() {
        auto* lvgl_theme = static_cast<LvglTheme*>(current_theme_);
        if (lvgl_theme == nullptr) {
            return;
        }
        const lv_color_t bg = lvgl_theme->background_color();
        const lv_color_t fg = lvgl_theme->text_color();
        const lv_color_t border = lv_color_hex(0x38BDF8);

        for (lv_obj_t* pill : {vol_up_hint_, vol_down_hint_}) {
            if (pill != nullptr) {
                lv_obj_set_style_bg_color(pill, bg, 0);
                lv_obj_set_style_text_color(pill, fg, 0);
                lv_obj_set_style_border_color(pill, fg, 0);
                lv_obj_set_style_border_opa(pill, LV_OPA_30, 0);
            }
        }
        if (vol_hud_ != nullptr) {
            lv_obj_set_style_bg_color(vol_hud_, bg, 0);
            lv_obj_set_style_bg_opa(vol_hud_, LV_OPA_80, 0);
            lv_obj_set_style_border_color(vol_hud_, border, 0);
            lv_obj_set_style_border_opa(vol_hud_, LV_OPA_60, 0);
            lv_obj_set_style_text_color(vol_hud_, fg, 0);
        }
        if (vol_track_ != nullptr) {
            lv_obj_set_style_bg_color(vol_track_, fg, 0);
            lv_obj_set_style_bg_opa(vol_track_, LV_OPA_20, 0);
        }
        if (sleep_clock_box_ != nullptr) {
            lv_obj_set_style_bg_color(sleep_clock_box_, bg, 0);
            lv_obj_set_style_bg_opa(sleep_clock_box_, LV_OPA_50, 0);
            lv_obj_set_style_border_color(sleep_clock_box_, fg, 0);
            lv_obj_set_style_border_opa(sleep_clock_box_, LV_OPA_20, 0);
            lv_obj_set_style_text_color(sleep_clock_box_, fg, 0);
        }
        if (curtain_hud_ != nullptr) {
            lv_obj_set_style_bg_color(curtain_hud_, bg, 0);
            lv_obj_set_style_bg_opa(curtain_hud_, LV_OPA_80, 0);
            lv_obj_set_style_border_color(curtain_hud_, border, 0);
            lv_obj_set_style_border_opa(curtain_hud_, LV_OPA_70, 0);
            lv_obj_set_style_text_color(curtain_hud_, fg, 0);
        }
        if (curtain_hint_label_ != nullptr) {
            lv_obj_set_style_text_color(curtain_hint_label_, border, 0);
        }
    }

    lv_obj_t* vol_up_hint_ = nullptr;
    lv_obj_t* vol_up_hint_label_ = nullptr;
    lv_obj_t* vol_down_hint_ = nullptr;
    lv_obj_t* vol_down_hint_label_ = nullptr;
    lv_obj_t* vol_hud_ = nullptr;
    lv_obj_t* vol_track_ = nullptr;
    lv_obj_t* vol_fill_ = nullptr;
    lv_obj_t* vol_label_ = nullptr;
    lv_obj_t* sleep_clock_box_ = nullptr;
    lv_obj_t* sleep_time_label_ = nullptr;
    lv_obj_t* sleep_date_label_ = nullptr;
    lv_obj_t* curtain_hud_ = nullptr;
    lv_obj_t* curtain_title_label_ = nullptr;
    lv_obj_t* curtain_status_label_ = nullptr;
    lv_obj_t* curtain_hint_label_ = nullptr;
    bool in_power_save_ = false;
    esp_timer_handle_t vol_hud_timer_ = nullptr;
};

class M5StackChainCaptainBoard : public WifiBoard {
private:
    Button boot_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    ChainCaptainDisplay* display_;
    M5Ioe1Backlight* backlight_ = nullptr;
    PowerSaveTimer* power_save_timer_ = nullptr;
    int saved_volume_ = 70;
    bool ptt_active_ = false;
    bool curtain_mode_ = false;
    int curtain_target_idx_ = 0;
    std::atomic<bool> curtain_busy_{false};
    esp_timer_handle_t curtain_mode_timer_ = nullptr;
    i2c_master_bus_handle_t i2c_bus_;
    M5PM1 pmic_;
    M5IOE1 ioe_;
    bool pa_pin_configured = false;

    esp_err_t bsp_audio_set_pa_mode(bsp_pa_mode_t mode) {
        if (!pa_pin_configured) {
            gpio_config_t pa_io_conf = {
                .pin_bit_mask = (1ULL << AUDIO_CODEC_GPIO_PA),
                .mode = GPIO_MODE_OUTPUT,
                .pull_up_en = GPIO_PULLUP_DISABLE,
                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                .intr_type = GPIO_INTR_DISABLE,
            };
            gpio_config(&pa_io_conf);
            gpio_set_level(AUDIO_CODEC_GPIO_PA, 1);
            pa_pin_configured = true;
        }

        if (mode < BSP_PA_MODE_1 || mode > BSP_PA_MODE_4) {
            ESP_LOGE(TAG, "Invalid PA mode: %d", mode);
            return ESP_ERR_INVALID_ARG;
        }
        if (!pa_pin_configured) {
            ESP_LOGE(TAG, "PA pin not configured");
            return ESP_ERR_INVALID_STATE;
        }

        ESP_LOGI(TAG, "Setting PA mode to %d", mode);
        gpio_set_level(AUDIO_CODEC_GPIO_PA, 0);
        vTaskDelay(pdMS_TO_TICKS(2));
        for (int i = 0; i < mode; i++) {
            gpio_set_level(AUDIO_CODEC_GPIO_PA, 1);
            esp_rom_delay_us(5);
            gpio_set_level(AUDIO_CODEC_GPIO_PA, 0);
            esp_rom_delay_us(5);
        }
        gpio_set_level(AUDIO_CODEC_GPIO_PA, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        ESP_LOGI(TAG, "PA mode %d set successfully", mode);
        return ESP_OK;
    }

    void InitializeI2c() {
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));

        if (ioe_.begin(i2c_bus_, 0x4F, M5IOE1_I2C_FREQ_100K, M5IOE1_INT_MODE_POLLING) != M5IOE1_OK) {
            ESP_LOGE(TAG, "M5IOE1 begin failed");
            return;
        }

        if (pmic_.begin(i2c_bus_, M5PM1_DEFAULT_ADDR, M5PM1_I2C_FREQ_100K) != M5PM1_OK) {
            ESP_LOGE(TAG, "M5PM1 begin failed");
            return;
        }
        // PORT.B power enable
        pmic_.gpioSetMode(PMIC_PIN_BOOST_ENABLE, M5PM1_GPIO_MODE_OUTPUT);
        pmic_.digitalWrite(PMIC_PIN_BOOST_ENABLE, HIGH);
        // PORT.A power enable
        pmic_.setBoostEnable(true);
        // charge enable
        pmic_.setChargeEnable(true);
        // charge state
        pmic_.gpioSetMode(PMIC_PIN_CHARGE_STATE, M5PM1_GPIO_MODE_INPUT);

        // LCD power enable
        ioe_.pinMode(IOE_PIN_LCD_POWER, OUTPUT);
        ioe_.setDriveMode(IOE_PIN_LCD_POWER, M5IOE1_DRIVE_PUSHPULL);
        ioe_.digitalWrite(IOE_PIN_LCD_POWER, HIGH);
        // LCD reset
        ioe_.pinMode(IOE_PIN_LCD_RESET, OUTPUT);
        ioe_.setDriveMode(IOE_PIN_LCD_RESET, M5IOE1_DRIVE_PUSHPULL);
        ioe_.digitalWrite(IOE_PIN_LCD_RESET, LOW);
        vTaskDelay(pdMS_TO_TICKS(10));
        ioe_.digitalWrite(IOE_PIN_LCD_RESET, HIGH);
        vTaskDelay(pdMS_TO_TICKS(20));
        // LCD backlight
        ioe_.pinMode(IOE_PIN_BACKLIGHT, OUTPUT);
        ioe_.setDriveMode(IOE_PIN_BACKLIGHT, M5IOE1_DRIVE_PUSHPULL);
        ioe_.setPwmFrequency(1000);
        ioe_.setPwmDuty(M5IOE1_PWM_CH3, 100, false, true);

        // CODEC power enable
        ioe_.pinMode(IOE_PIN_CODEC_POWER, OUTPUT);
        ioe_.setDriveMode(IOE_PIN_CODEC_POWER, M5IOE1_DRIVE_PUSHPULL);
        ioe_.digitalWrite(IOE_PIN_CODEC_POWER, HIGH);
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
        gc9a01_vendor_config_t vendor_config = {
            .init_cmds = kJd9853aInitCommands,
            .init_cmds_size = sizeof(kJd9853aInitCommands) / sizeof(kJd9853aInitCommands[0]),
        };
        panel_config.vendor_config = &vendor_config;
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));

        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_set_gap(panel, DISPLAY_PANEL_GAP_X, DISPLAY_PANEL_GAP_Y);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        esp_lcd_panel_disp_on_off(panel, true);

        display_ = new ChainCaptainDisplay(panel_io, panel,
                                             DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
                                             DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    static const char* TargetKey(int idx) {
        static const char* const kKeys[] = {"both", "left", "right"};
        return kKeys[((idx % 3) + 3) % 3];
    }

    static const char* TargetLabel(int idx) {
        static const char* const kLabels[] = {"双窗帘", "左窗帘", "右窗帘"};
        return kLabels[((idx % 3) + 3) % 3];
    }

    void ResetCurtainTimer() {
        if (curtain_mode_timer_ != nullptr) {
            esp_timer_stop(curtain_mode_timer_);
            esp_timer_start_once(curtain_mode_timer_, 10000 * 1000);
        }
    }

    void EnterCurtainMode() {
        if (ptt_active_) {
            ptt_active_ = false;
            Application::GetInstance().StopListening();
        }
        curtain_mode_ = true;
        display_->SetCurtainRemoteMode(true, TargetLabel(curtain_target_idx_));
        ResetCurtainTimer();
    }

    void ExitCurtainMode() {
        if (!curtain_mode_) {
            return;
        }
        curtain_mode_ = false;
        if (curtain_mode_timer_ != nullptr) {
            esp_timer_stop(curtain_mode_timer_);
        }
        display_->SetCurtainRemoteMode(false, TargetLabel(curtain_target_idx_));
    }

    static std::string ExtractServerHost(const std::string& ota_url) {
        auto pos = ota_url.find("://");
        if (pos == std::string::npos) {
            return {};
        }
        size_t start = pos + 3;
        size_t end = ota_url.find_first_of(":/", start);
        if (end == std::string::npos) {
            return ota_url.substr(start);
        }
        return ota_url.substr(start, end - start);
    }

    struct CurtainReqCtx {
        M5StackChainCaptainBoard* board;
        std::string url;
        std::string payload;
        std::string target_label;
    };

    void SendCurtainCommand(const char* action) {
        ResetCurtainTimer();
        if (curtain_busy_.exchange(true)) {
            display_->UpdateCurtainStatus(TargetLabel(curtain_target_idx_), "正在执行上一条...");
            return;
        }
        Settings wifi_settings("wifi", false);
        std::string ota_url = wifi_settings.GetString("ota_url");
        if (ota_url.empty()) {
            ota_url = CONFIG_OTA_URL;
        }
        std::string host = ExtractServerHost(ota_url);
        if (host.empty()) {
            curtain_busy_ = false;
            display_->UpdateCurtainStatus(TargetLabel(curtain_target_idx_), "ERR: 未配服务端");
            return;
        }
        const char* act_label = (std::strcmp(action, "open") == 0) ? "正在开窗帘..."
                              : (std::strcmp(action, "close") == 0) ? "正在关窗帘..."
                                                                    : "正在停止窗帘...";
        display_->UpdateCurtainStatus(TargetLabel(curtain_target_idx_), act_label);

        auto* ctx = new CurtainReqCtx{
            .board = this,
            .url = "http://" + host + ":8004/curtain/control",
            .payload = std::string("{\"action\":\"") + action + "\",\"target\":\"" + TargetKey(curtain_target_idx_) + "\"}",
            .target_label = TargetLabel(curtain_target_idx_),
        };
        if (xTaskCreate(
                [](void* arg) {
                    std::unique_ptr<CurtainReqCtx> req(static_cast<CurtainReqCtx*>(arg));
                    bool ok = false;
                    auto network = Board::GetInstance().GetNetwork();
                    if (network != nullptr) {
                        auto http = network->CreateHttp(0);
                        if (http) {
                            http->SetTimeout(15000);
                            http->SetHeader("Content-Type", "application/json");
                            http->SetContent(std::string(req->payload));
                            if (auto opened = http->Open("POST", req->url); opened) {
                                auto code = http->GetStatusCode();
                                std::string body = http->ReadAll();
                                ok = code && (*code == 200) &&
                                     (body.find("\"ok\": true") != std::string::npos ||
                                      body.find("\"ok\":true") != std::string::npos);
                                http->Close();
                            }
                        }
                    }
                    req->board->curtain_busy_ = false;
                    Application::GetInstance().Schedule([board = req->board, label = req->target_label, ok]() {
                        if (board->curtain_mode_) {
                            board->ResetCurtainTimer();
                            board->display_->UpdateCurtainStatus(label.c_str(), ok ? "OK 窗帘已响应" : "ERR 控制失败");
                        } else {
                            board->display_->ShowNotification(ok ? "窗帘已响应" : "窗帘控制失败");
                        }
                    });
                    vTaskDelete(nullptr);
                },
                "curtain_http", 4096, ctx, 4, nullptr) != pdPASS) {
            delete ctx;
            curtain_busy_ = false;
            display_->UpdateCurtainStatus(TargetLabel(curtain_target_idx_), "ERR 任务启动失败");
        }
    }

    void InitializePowerSaveTimer() {
        const esp_timer_create_args_t curtain_timer_args = {
            .callback = [](void* arg) {
                Application::GetInstance().Schedule([self = static_cast<M5StackChainCaptainBoard*>(arg)]() {
                    self->ExitCurtainMode();
                });
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "curtain_mode_timer",
            .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&curtain_timer_args, &curtain_mode_timer_));

        power_save_timer_ = new PowerSaveTimer(-1, 60, -1);
        power_save_timer_->OnEnterSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(true);
            if (backlight_ != nullptr) {
                backlight_->SetBrightness(15);
            }
        });
        power_save_timer_->OnExitSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(false);
            if (backlight_ != nullptr) {
                backlight_->RestoreBrightness();
            }
        });
        power_save_timer_->SetEnabled(true);
    }

    void InitializeButtons() {
        boot_button_.OnLongPress([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_) {
                curtain_target_idx_ = (curtain_target_idx_ + 1) % 3;
                ResetCurtainTimer();
                display_->UpdateCurtainStatus(TargetLabel(curtain_target_idx_), "已切换目标窗帘");
                return;
            }
            ptt_active_ = true;
            Application::GetInstance().StartListening();
        });

        boot_button_.OnPressUp([this]() {
            if (ptt_active_) {
                ptt_active_ = false;
                Application::GetInstance().StopListening();
            }
        });

        boot_button_.OnClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_) {
                SendCurtainCommand("stop");
                return;
            }
            auto& app = Application::GetInstance();
            auto state = app.GetDeviceState();
            if (state == kDeviceStateStarting && !WifiManager::GetInstance().IsConnected()) {
                EnterWifiConfigMode();
                return;
            }
            if (state == kDeviceStateSpeaking) {
                app.AbortSpeaking(kAbortReasonNone);
            } else if (state == kDeviceStateListening) {
                app.ToggleChatState();
            } else if (state == kDeviceStateNotifying) {
                app.ToggleChatState();
            } else {
                display_->ShowNotification("按住讲话 / 双击控窗帘");
            }
        });

        boot_button_.OnDoubleClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_) {
                ExitCurtainMode();
            } else {
                EnterCurtainMode();
            }
        });

        volume_up_button_.OnClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_) {
                SendCurtainCommand("open");
                return;
            }
            auto* codec = GetAudioCodec();
            int volume = codec->output_volume() + 10;
            if (volume > 100) volume = 100;
            codec->SetOutputVolume(volume);
            if (volume > 0) {
                saved_volume_ = volume;
            }
            display_->ShowVolumeOverlay(volume, volume == 0, +1);
        });

        volume_up_button_.OnDoubleClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_ || backlight_ == nullptr) {
                return;
            }
            static const int kPresets[] = {100, 60, 25, 5};
            int cur = backlight_->brightness();
            int next = kPresets[0];
            for (size_t i = 0; i < sizeof(kPresets) / sizeof(kPresets[0]); ++i) {
                if (cur >= kPresets[i] - 5) {
                    next = kPresets[(i + 1) % (sizeof(kPresets) / sizeof(kPresets[0]))];
                    break;
                }
            }
            backlight_->SetBrightness(next, true);
            display_->ShowNotification("亮度:" + std::to_string(next) + "%");
        });

        volume_up_button_.OnLongPress([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_) {
                return;
            }
            auto* cur_theme = display_->GetTheme();
            const bool is_dark = (cur_theme != nullptr && cur_theme->name() == "dark");
            const char* next_name = is_dark ? "light" : "dark";
            auto* next_theme = LvglThemeManager::GetInstance().GetTheme(next_name);
            if (next_theme != nullptr) {
                display_->SetTheme(next_theme);
                display_->ShowNotification(is_dark ? "浅水海洋主题" : "深海星光主题");
            }
        });

        volume_down_button_.OnClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_) {
                SendCurtainCommand("close");
                return;
            }
            auto* codec = GetAudioCodec();
            int volume = codec->output_volume() - 10;
            if (volume < 0) volume = 0;
            codec->SetOutputVolume(volume);
            if (volume > 0) {
                saved_volume_ = volume;
            }
            display_->ShowVolumeOverlay(volume, volume == 0, -1);
        });

        volume_down_button_.OnLongPress([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (curtain_mode_) {
                return;
            }
            auto* codec = GetAudioCodec();
            int cur = codec->output_volume();
            if (cur > 0) {
                saved_volume_ = cur;
                codec->SetOutputVolume(0);
                display_->ShowVolumeOverlay(0, true, -1);
            } else {
                int restored = (saved_volume_ > 0) ? saved_volume_ : 70;
                codec->SetOutputVolume(restored);
                display_->ShowVolumeOverlay(restored, false, +1);
            }
        });
    }

public:
    M5StackChainCaptainBoard()
        : boot_button_(USER_BUTTON_GPIO, false, 350),
          volume_up_button_(VOLUME_UP_BUTTON_GPIO),
          volume_down_button_(VOLUME_DOWN_BUTTON_GPIO),
          display_(nullptr),
          i2c_bus_(nullptr) {
        InitializeI2c();
        backlight_ = new M5Ioe1Backlight(ioe_);
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializePowerSaveTimer();
        backlight_->RestoreBrightness();
        bsp_audio_set_pa_mode(BSP_PA_MODE_4);
    }

    virtual AudioCodec* GetAudioCodec() override {
        static Es8311AudioCodec audio_codec(
            i2c_bus_,
            I2C_NUM_0,
            AUDIO_INPUT_SAMPLE_RATE,
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DOUT,
            AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_GPIO_PA,
            AUDIO_CODEC_ES8311_ADDR,
            false);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        return backlight_;
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (level == PowerSaveLevel::PERFORMANCE && power_save_timer_ != nullptr) {
            power_save_timer_->WakeUp();
        }
        WifiBoard::SetPowerSaveLevel(level);
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        uint16_t voltage_mv = 0;
        if (pmic_.readVbat(&voltage_mv) != M5PM1_OK) {
            return false;
        }
        charging = (pmic_.digitalRead(PMIC_PIN_CHARGE_STATE) == 0);
        discharging = !charging;
        const int BATTERY_MIN_VOLTAGE = 3000;
        const int BATTERY_MAX_VOLTAGE = 4200;
        if (voltage_mv < BATTERY_MIN_VOLTAGE) {
            level = 0;
        } else if (voltage_mv > BATTERY_MAX_VOLTAGE) {
            level = 100;
        } else {
            level = ((voltage_mv - BATTERY_MIN_VOLTAGE) * 100) / (BATTERY_MAX_VOLTAGE - BATTERY_MIN_VOLTAGE);
        }
        ESP_LOGD(TAG, "Battery: %d%% (%dmV), Charging: %s", level, voltage_mv, charging ? "Yes" : "No");
        return true;
    }
};

DECLARE_BOARD(M5StackChainCaptainBoard);
