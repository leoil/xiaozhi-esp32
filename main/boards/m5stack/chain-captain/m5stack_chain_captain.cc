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
#include <functional>
#include <material_symbols.h>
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

enum class AppPage {
    kAssistant = 0,
    kCurtain = 1,
    kClock = 2,
    kPomodoro = 3,
    kLauncher = 4,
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

    void SetVoiceWakeCallback(std::function<void()> cb) {
        on_voice_wake_cb_ = std::move(cb);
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

        // 60s sleep clock pill (shown only during power-save mode on Assistant page)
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

        BuildLauncherPage(screen);
        BuildCurtainPage(screen);
        BuildClockPage(screen);
        BuildPomodoroPage(screen);
        ApplyOverlayTheme();
    }

    void SetTheme(Theme* theme) override {
        SpiLcdDisplay::SetTheme(theme);
        DisplayLockGuard lock(this);
        ApplyOverlayTheme();
    }

    void SetStatus(const char* status) override {
        SpiLcdDisplay::SetStatus(status);
        if (active_page_ != AppPage::kAssistant && on_voice_wake_cb_) {
            auto state = Application::GetInstance().GetDeviceState();
            if (state == kDeviceStateConnecting ||
                state == kDeviceStateListening ||
                state == kDeviceStateSpeaking) {
                Application::GetInstance().Schedule([cb = on_voice_wake_cb_]() {
                    if (cb) {
                        cb();
                    }
                });
            }
        }
    }

    void SetPowerSaveMode(bool on) override {
        SpiLcdDisplay::SetPowerSaveMode(on);
        in_power_save_ = on;
        if (!setup_ui_called_ || sleep_clock_box_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        if (on && active_page_ == AppPage::kAssistant) {
            RefreshSleepClockLocked();
            lv_obj_remove_flag(sleep_clock_box_, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(sleep_clock_box_);
        } else {
            lv_obj_add_flag(sleep_clock_box_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    void UpdateStatusBar(bool update_all = false) override {
        SpiLcdDisplay::UpdateStatusBar(update_all);
        if (in_power_save_ && active_page_ == AppPage::kAssistant &&
            setup_ui_called_ && sleep_clock_box_ != nullptr) {
            DisplayLockGuard lock(this);
            RefreshSleepClockLocked();
        }
    }

    void SetActivePage(AppPage page) {
        if (!setup_ui_called_) {
            return;
        }
        DisplayLockGuard lock(this);
        active_page_ = page;

        lv_obj_t* pages[] = {launcher_page_, curtain_page_, clock_page_, pomodoro_page_};
        for (lv_obj_t* p : pages) {
            if (p != nullptr) {
                lv_obj_add_flag(p, LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (vol_hud_ != nullptr && page != AppPage::kAssistant) {
            lv_obj_add_flag(vol_hud_, LV_OBJ_FLAG_HIDDEN);
        }
        if (sleep_clock_box_ != nullptr) {
            if (page == AppPage::kAssistant && in_power_save_) {
                RefreshSleepClockLocked();
                lv_obj_remove_flag(sleep_clock_box_, LV_OBJ_FLAG_HIDDEN);
                lv_obj_move_foreground(sleep_clock_box_);
            } else {
                lv_obj_add_flag(sleep_clock_box_, LV_OBJ_FLAG_HIDDEN);
            }
        }

        lv_obj_t* target = nullptr;
        switch (page) {
            case AppPage::kLauncher: target = launcher_page_; break;
            case AppPage::kCurtain: target = curtain_page_; break;
            case AppPage::kClock: target = clock_page_; break;
            case AppPage::kPomodoro: target = pomodoro_page_; break;
            case AppPage::kAssistant: target = nullptr; break;
        }
        if (target != nullptr) {
            lv_obj_remove_flag(target, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(target);
        }
    }

    void SetLauncherSelection(int idx) {
        if (!setup_ui_called_ || launcher_page_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        launcher_selected_idx_ = ((idx % 4) + 4) % 4;
        ApplyLauncherSelectionLocked();
    }

    void UpdateLauncherStatus(const std::string& time_str, const std::string& batt_str) {
        if (!setup_ui_called_ || launcher_page_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        if (launcher_time_label_ != nullptr) {
            lv_label_set_text(launcher_time_label_, time_str.c_str());
        }
        if (launcher_batt_label_ != nullptr) {
            lv_label_set_text(launcher_batt_label_, batt_str.c_str());
        }
    }

    void UpdateCurtainUI(int target_idx, const char* active_action,
                         const char* header_tag, uint32_t header_col,
                         const char* status_text, uint32_t status_col) {
        if (!setup_ui_called_ || curtain_page_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        static const char* const kTargetNames[] = {"双帘", "左帘", "右帘"};
        const int idx = ((target_idx % 3) + 3) % 3;
        if (curtain_target_label_ != nullptr) {
            lv_label_set_text(curtain_target_label_, kTargetNames[idx]);
        }
        for (int i = 0; i < 3; ++i) {
            if (curtain_dot_[i] != nullptr) {
                const bool sel = (i == idx);
                lv_obj_set_size(curtain_dot_[i], sel ? 8 : 6, sel ? 8 : 6);
                lv_obj_set_style_radius(curtain_dot_[i], sel ? 4 : 3, 0);
                lv_obj_set_style_bg_color(curtain_dot_[i], lv_color_hex(sel ? 0x22D3EE : 0x28344A), 0);
            }
        }
        if (curtain_header_dot_ != nullptr) {
            lv_obj_set_style_bg_color(curtain_header_dot_, lv_color_hex(header_col), 0);
        }
        if (curtain_header_tag_ != nullptr && header_tag != nullptr) {
            lv_label_set_text(curtain_header_tag_, header_tag);
            lv_obj_set_style_text_color(curtain_header_tag_, lv_color_hex(header_col), 0);
        }
        if (curtain_status_label_ != nullptr && status_text != nullptr) {
            lv_label_set_text(curtain_status_label_, status_text);
            lv_obj_set_style_text_color(curtain_status_label_, lv_color_hex(status_col), 0);
        }

        auto style_btn = [](lv_obj_t* card, lv_obj_t* main_lbl, lv_obj_t* sub_lbl,
                            bool pressed, uint32_t fill_hex, uint32_t border_hex, uint32_t sub_hex) {
            if (card == nullptr) {
                return;
            }
            lv_obj_set_style_bg_color(card, lv_color_hex(pressed ? border_hex : fill_hex), 0);
            if (main_lbl != nullptr) {
                lv_obj_set_style_text_color(main_lbl, lv_color_hex(pressed ? 0x0C121E : 0xFFFFFF), 0);
            }
            if (sub_lbl != nullptr) {
                lv_obj_set_style_text_color(sub_lbl, lv_color_hex(pressed ? 0x0C121E : sub_hex), 0);
            }
        };
        const bool is_open = (active_action != nullptr && std::strcmp(active_action, "open") == 0);
        const bool is_stop = (active_action != nullptr && std::strcmp(active_action, "stop") == 0);
        const bool is_close = (active_action != nullptr && std::strcmp(active_action, "close") == 0);
        style_btn(curtain_open_card_, curtain_open_label_, curtain_open_sub_, is_open, 0x10562E, 0x22C55E, 0x86EFAC);
        style_btn(curtain_stop_card_, curtain_stop_label_, curtain_stop_sub_, is_stop, 0x704608, 0xF59E0B, 0xFDE68A);
        style_btn(curtain_close_card_, curtain_close_label_, curtain_close_sub_, is_close, 0x183A8A, 0x3B82F6, 0x93C5FD);
    }

    void UpdateClockUI(const std::string& date_str, const std::string& hhmm_str,
                       const std::string& sec_bright_str, int batt_level, bool charging,
                       bool batt_valid, const std::string& batt_text) {
        if (!setup_ui_called_ || clock_page_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        if (clock_date_label_ != nullptr) {
            lv_label_set_text(clock_date_label_, date_str.c_str());
        }
        if (clock_time_label_ != nullptr) {
            lv_label_set_text(clock_time_label_, hhmm_str.c_str());
        }
        if (clock_sec_bright_label_ != nullptr) {
            lv_label_set_text(clock_sec_bright_label_, sec_bright_str.c_str());
        }
        if (clock_batt_fill_ != nullptr) {
            const int pct = batt_valid ? std::clamp(batt_level, 0, 100) : 100;
            const int w = std::max((pct * 166) / 100, 8);
            lv_obj_set_width(clock_batt_fill_, w);
            uint32_t col = 0x22C55E;
            if (!batt_valid) {
                col = 0x38BDF8;
            } else if (charging) {
                col = 0x38BDF8;
            } else if (pct <= 20) {
                col = 0xEF4444;
            } else if (pct <= 45) {
                col = 0xF59E0B;
            }
            lv_obj_set_style_bg_color(clock_batt_fill_, lv_color_hex(col), 0);
        }
        if (clock_batt_label_ != nullptr) {
            lv_label_set_text(clock_batt_label_, batt_text.c_str());
        }
    }

    void UpdatePomodoroUI(const char* mode_name, int remaining_sec, int total_sec,
                          bool running, bool finished, int completed_rounds) {
        if (!setup_ui_called_ || pomodoro_page_ == nullptr) {
            return;
        }
        DisplayLockGuard lock(this);
        if (pomo_mode_label_ != nullptr && mode_name != nullptr) {
            lv_label_set_text(pomo_mode_label_, mode_name);
        }
        if (pomo_time_label_ != nullptr) {
            const int clamped = std::max(remaining_sec, 0);
            char tbuf[16];
            std::snprintf(tbuf, sizeof(tbuf), "%02d:%02d", clamped / 60, clamped % 60);
            lv_label_set_text(pomo_time_label_, tbuf);
        }
        if (pomo_state_label_ != nullptr) {
            char sbuf[40];
            if (finished) {
                std::snprintf(sbuf, sizeof(sbuf), "本轮完成! %d轮", completed_rounds);
            } else if (running) {
                std::snprintf(sbuf, sizeof(sbuf), "运行中 · %d轮", completed_rounds);
            } else {
                std::snprintf(sbuf, sizeof(sbuf), "已暂停 · %d轮", completed_rounds);
            }
            lv_label_set_text(pomo_state_label_, sbuf);
        }
        uint32_t accent = 0xF43F5E;
        if (finished) {
            accent = 0x22C55E;
        } else if (running) {
            accent = 0xFB7185;
        } else {
            accent = 0xF59E0B;
        }
        if (pomo_arc_ != nullptr) {
            int val = 0;
            if (total_sec > 0 && remaining_sec > 0) {
                val = std::clamp((remaining_sec * 1000) / total_sec, 0, 1000);
            }
            lv_arc_set_value(pomo_arc_, val);
            lv_obj_set_style_arc_color(pomo_arc_, lv_color_hex(accent), LV_PART_INDICATOR);
        }
        if (pomo_mode_label_ != nullptr) {
            lv_obj_set_style_text_color(pomo_mode_label_, lv_color_hex(accent), 0);
        }
    }

    void ShowVolumeOverlay(int volume, bool muted, int active_dir) {
        if (!setup_ui_called_ || vol_hud_ == nullptr || active_page_ != AppPage::kAssistant) {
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
    static lv_obj_t* CreateFullScreenPage(lv_obj_t* screen) {
        lv_obj_t* page = lv_obj_create(screen);
        lv_obj_set_size(page, 240, 240);
        lv_obj_set_pos(page, 0, 0);
        lv_obj_set_style_radius(page, 0, 0);
        lv_obj_set_style_border_width(page, 0, 0);
        lv_obj_set_style_pad_all(page, 0, 0);
        lv_obj_set_style_bg_opa(page, LV_OPA_COVER, 0);
        lv_obj_set_scrollbar_mode(page, LV_SCROLLBAR_MODE_OFF);
        lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
        return page;
    }

    lv_obj_t* CreateHintPill(lv_obj_t* parent, const char* symbol, lv_align_t align,
                             int32_t x_ofs, int32_t y_ofs, lv_obj_t** out_label) {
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

    void BuildLauncherPage(lv_obj_t* screen) {
        launcher_page_ = CreateFullScreenPage(screen);

        launcher_time_label_ = lv_label_create(launcher_page_);
        lv_label_set_text(launcher_time_label_, "--:--");
        lv_obj_align(launcher_time_label_, LV_ALIGN_TOP_LEFT, 10, 7);

        launcher_title_label_ = lv_label_create(launcher_page_);
        lv_label_set_text(launcher_title_label_, "应用桌面");
        lv_obj_align(launcher_title_label_, LV_ALIGN_TOP_MID, 0, 7);

        launcher_batt_label_ = lv_label_create(launcher_page_);
        lv_label_set_text(launcher_batt_label_, "--%");
        lv_obj_align(launcher_batt_label_, LV_ALIGN_TOP_RIGHT, -10, 7);

        launcher_divider_ = lv_obj_create(launcher_page_);
        lv_obj_set_size(launcher_divider_, 240, 1);
        lv_obj_set_pos(launcher_divider_, 0, 30);
        lv_obj_set_style_border_width(launcher_divider_, 0, 0);
        lv_obj_set_style_pad_all(launcher_divider_, 0, 0);

        struct TileSpec {
            const char* title;
            const char* sub;
            uint32_t accent;
            int32_t x;
            int32_t y;
        };
        static constexpr TileSpec kSpecs[4] = {
            {"小P助手", "语音对话", 0x38BDF8, 8, 38},
            {"窗帘遥控", "蓝牙直控", 0x22C55E, 124, 38},
            {"桌面时钟", "时间电量", 0xF59E0B, 8, 124},
            {"番茄专注", "倒计时", 0xF43F5E, 124, 124},
        };
        auto* lvgl_theme = static_cast<LvglTheme*>(current_theme_);

        for (int i = 0; i < 4; ++i) {
            const auto& sp = kSpecs[i];
            launcher_accents_[i] = sp.accent;

            lv_obj_t* tile = lv_obj_create(launcher_page_);
            lv_obj_set_size(tile, 108, 78);
            lv_obj_set_pos(tile, sp.x, sp.y);
            lv_obj_set_style_radius(tile, 14, 0);
            lv_obj_set_style_border_width(tile, 1, 0);
            lv_obj_set_style_pad_all(tile, 0, 0);
            lv_obj_set_style_bg_opa(tile, LV_OPA_COVER, 0);
            lv_obj_set_scrollbar_mode(tile, LV_SCROLLBAR_MODE_OFF);
            launcher_tiles_[i] = tile;

            lv_obj_t* dot = lv_obj_create(tile);
            lv_obj_set_size(dot, 6, 6);
            lv_obj_set_style_radius(dot, 3, 0);
            lv_obj_set_style_border_width(dot, 0, 0);
            lv_obj_set_style_bg_color(dot, lv_color_hex(sp.accent), 0);
            lv_obj_align(dot, LV_ALIGN_TOP_RIGHT, -7, 7);
            launcher_dots_[i] = dot;

            if (i == 0) {
                lv_obj_t* icon = lv_label_create(tile);
                if (lvgl_theme != nullptr && lvgl_theme->large_icon_font() != nullptr) {
                    lv_obj_set_style_text_font(icon, lvgl_theme->large_icon_font()->font(), 0);
                }
                lv_obj_set_style_text_color(icon, lv_color_hex(sp.accent), 0);
                lv_label_set_text(icon, MATERIAL_SYMBOLS_ROBOT_2);
                lv_obj_align(icon, LV_ALIGN_TOP_MID, 0, 5);
            } else if (i == 1) {
                // Miniature curtain rails & two panels
                lv_obj_t* box = lv_obj_create(tile);
                lv_obj_set_size(box, 34, 28);
                lv_obj_set_style_bg_opa(box, LV_OPA_TRANSP, 0);
                lv_obj_set_style_border_width(box, 0, 0);
                lv_obj_set_style_pad_all(box, 0, 0);
                lv_obj_set_scrollbar_mode(box, LV_SCROLLBAR_MODE_OFF);
                lv_obj_align(box, LV_ALIGN_TOP_MID, 0, 6);

                lv_obj_t* rail = lv_obj_create(box);
                lv_obj_set_size(rail, 32, 3);
                lv_obj_set_style_radius(rail, 1, 0);
                lv_obj_set_style_border_width(rail, 0, 0);
                lv_obj_set_style_bg_color(rail, lv_color_hex(sp.accent), 0);
                lv_obj_align(rail, LV_ALIGN_TOP_MID, 0, 1);

                for (int px : {-8, 8}) {
                    lv_obj_t* panel = lv_obj_create(box);
                    lv_obj_set_size(panel, 12, 20);
                    lv_obj_set_style_radius(panel, 2, 0);
                    lv_obj_set_style_border_width(panel, 0, 0);
                    lv_obj_set_style_bg_color(panel, lv_color_hex(sp.accent), 0);
                    lv_obj_set_style_bg_opa(panel, LV_OPA_80, 0);
                    lv_obj_align(panel, LV_ALIGN_TOP_MID, px, 6);
                }
            } else if (i == 2) {
                // Miniature analog clock face
                lv_obj_t* dial = lv_obj_create(tile);
                lv_obj_set_size(dial, 28, 28);
                lv_obj_set_style_radius(dial, 14, 0);
                lv_obj_set_style_bg_opa(dial, LV_OPA_TRANSP, 0);
                lv_obj_set_style_border_width(dial, 2, 0);
                lv_obj_set_style_border_color(dial, lv_color_hex(sp.accent), 0);
                lv_obj_set_style_pad_all(dial, 0, 0);
                lv_obj_set_scrollbar_mode(dial, LV_SCROLLBAR_MODE_OFF);
                lv_obj_align(dial, LV_ALIGN_TOP_MID, 0, 6);

                lv_obj_t* h_hand = lv_obj_create(dial);
                lv_obj_set_size(h_hand, 2, 7);
                lv_obj_set_style_border_width(h_hand, 0, 0);
                lv_obj_set_style_bg_color(h_hand, lv_color_hex(sp.accent), 0);
                lv_obj_align(h_hand, LV_ALIGN_CENTER, 0, -3);

                lv_obj_t* m_hand = lv_obj_create(dial);
                lv_obj_set_size(m_hand, 7, 2);
                lv_obj_set_style_border_width(m_hand, 0, 0);
                lv_obj_set_style_bg_color(m_hand, lv_color_hex(sp.accent), 0);
                lv_obj_align(m_hand, LV_ALIGN_CENTER, 3, 0);
            } else {
                // Miniature focus ring + green stem
                lv_obj_t* badge = lv_obj_create(tile);
                lv_obj_set_size(badge, 30, 29);
                lv_obj_set_style_bg_opa(badge, LV_OPA_TRANSP, 0);
                lv_obj_set_style_border_width(badge, 0, 0);
                lv_obj_set_style_pad_all(badge, 0, 0);
                lv_obj_set_scrollbar_mode(badge, LV_SCROLLBAR_MODE_OFF);
                lv_obj_align(badge, LV_ALIGN_TOP_MID, 0, 5);

                lv_obj_t* stem = lv_obj_create(badge);
                lv_obj_set_size(stem, 8, 4);
                lv_obj_set_style_radius(stem, 2, 0);
                lv_obj_set_style_border_width(stem, 0, 0);
                lv_obj_set_style_bg_color(stem, lv_color_hex(0x22C55E), 0);
                lv_obj_align(stem, LV_ALIGN_TOP_MID, 0, 0);

                lv_obj_t* ring = lv_obj_create(badge);
                lv_obj_set_size(ring, 24, 24);
                lv_obj_set_style_radius(ring, 12, 0);
                lv_obj_set_style_bg_color(ring, lv_color_hex(sp.accent), 0);
                lv_obj_set_style_bg_opa(ring, LV_OPA_30, 0);
                lv_obj_set_style_border_width(ring, 3, 0);
                lv_obj_set_style_border_color(ring, lv_color_hex(sp.accent), 0);
                lv_obj_align(ring, LV_ALIGN_BOTTOM_MID, 0, 0);
            }

            lv_obj_t* t_lbl = lv_label_create(tile);
            lv_label_set_text(t_lbl, sp.title);
            lv_obj_align(t_lbl, LV_ALIGN_TOP_MID, 0, 39);
            launcher_tile_titles_[i] = t_lbl;

            lv_obj_t* s_lbl = lv_label_create(tile);
            lv_label_set_text(s_lbl, sp.sub);
            lv_obj_align(s_lbl, LV_ALIGN_TOP_MID, 0, 58);
            launcher_tile_subs_[i] = s_lbl;
        }

        launcher_hint_label_ = lv_label_create(launcher_page_);
        lv_label_set_text(launcher_hint_label_, "上/下选应用 · 左下打开");
        lv_obj_align(launcher_hint_label_, LV_ALIGN_BOTTOM_MID, 0, -6);
    }

    lv_obj_t* CreateCurtainQuadrantCard(lv_obj_t* parent, int32_t x, int32_t y,
                                        uint32_t fill_hex, uint32_t border_hex) {
        lv_obj_t* card = lv_obj_create(parent);
        lv_obj_set_size(card, 108, 74);
        lv_obj_set_pos(card, x, y);
        lv_obj_set_style_radius(card, 10, 0);
        lv_obj_set_style_border_width(card, 2, 0);
        lv_obj_set_style_border_color(card, lv_color_hex(border_hex), 0);
        lv_obj_set_style_bg_color(card, lv_color_hex(fill_hex), 0);
        lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
        lv_obj_set_style_pad_all(card, 0, 0);
        lv_obj_set_scrollbar_mode(card, LV_SCROLLBAR_MODE_OFF);
        return card;
    }

    void BuildCurtainPage(lv_obj_t* screen) {
        curtain_page_ = CreateFullScreenPage(screen);
        lv_obj_set_style_bg_color(curtain_page_, lv_color_hex(0x0C121E), 0);

        lv_obj_t* hdr = lv_label_create(curtain_page_);
        lv_obj_set_style_text_color(hdr, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(hdr, "窗帘遥控");
        lv_obj_set_pos(hdr, 10, 7);

        curtain_header_dot_ = lv_obj_create(curtain_page_);
        lv_obj_set_size(curtain_header_dot_, 10, 10);
        lv_obj_set_style_radius(curtain_header_dot_, 5, 0);
        lv_obj_set_style_border_width(curtain_header_dot_, 0, 0);
        lv_obj_set_style_bg_color(curtain_header_dot_, lv_color_hex(0x22C55E), 0);
        lv_obj_set_pos(curtain_header_dot_, 146, 12);

        curtain_header_tag_ = lv_label_create(curtain_page_);
        lv_obj_set_style_text_color(curtain_header_tag_, lv_color_hex(0x22C55E), 0);
        lv_label_set_text(curtain_header_tag_, "就绪");
        lv_obj_set_pos(curtain_header_tag_, 162, 7);

        lv_obj_t* div = lv_obj_create(curtain_page_);
        lv_obj_set_size(div, 240, 1);
        lv_obj_set_pos(div, 0, 34);
        lv_obj_set_style_border_width(div, 0, 0);
        lv_obj_set_style_bg_color(div, lv_color_hex(0x28344A), 0);

        // Top-Left: Target selector card
        curtain_target_card_ = CreateCurtainQuadrantCard(curtain_page_, 8, 42, 0x0E6078, 0x22D3EE);
        curtain_target_label_ = lv_label_create(curtain_target_card_);
        lv_obj_set_style_text_color(curtain_target_label_, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(curtain_target_label_, "双帘");
        lv_obj_align(curtain_target_label_, LV_ALIGN_TOP_MID, 0, 14);
        for (int i = 0; i < 3; ++i) {
            curtain_dot_[i] = lv_obj_create(curtain_target_card_);
            const bool sel = (i == 0);
            lv_obj_set_size(curtain_dot_[i], sel ? 8 : 6, sel ? 8 : 6);
            lv_obj_set_style_radius(curtain_dot_[i], sel ? 4 : 3, 0);
            lv_obj_set_style_border_width(curtain_dot_[i], 0, 0);
            lv_obj_set_style_bg_color(curtain_dot_[i], lv_color_hex(sel ? 0x22D3EE : 0x28344A), 0);
            lv_obj_align(curtain_dot_[i], LV_ALIGN_BOTTOM_MID, (i - 1) * 16, -13);
        }

        // Top-Right: Open (K1)
        curtain_open_card_ = CreateCurtainQuadrantCard(curtain_page_, 124, 42, 0x10562E, 0x22C55E);
        curtain_open_label_ = lv_label_create(curtain_open_card_);
        lv_obj_set_style_text_color(curtain_open_label_, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(curtain_open_label_, "开");
        lv_obj_align(curtain_open_label_, LV_ALIGN_CENTER, 0, -6);
        curtain_open_sub_ = lv_label_create(curtain_open_card_);
        lv_obj_set_style_text_color(curtain_open_sub_, lv_color_hex(0x86EFAC), 0);
        lv_label_set_text(curtain_open_sub_, "右上");
        lv_obj_align(curtain_open_sub_, LV_ALIGN_BOTTOM_MID, 0, -6);

        // Bottom-Left: Stop / Long-press switch target (K2)
        curtain_stop_card_ = CreateCurtainQuadrantCard(curtain_page_, 8, 124, 0x704608, 0xF59E0B);
        curtain_stop_label_ = lv_label_create(curtain_stop_card_);
        lv_obj_set_style_text_color(curtain_stop_label_, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(curtain_stop_label_, "停");
        lv_obj_align(curtain_stop_label_, LV_ALIGN_CENTER, 0, -6);
        curtain_stop_sub_ = lv_label_create(curtain_stop_card_);
        lv_obj_set_style_text_color(curtain_stop_sub_, lv_color_hex(0xFDE68A), 0);
        lv_label_set_text(curtain_stop_sub_, "长按换帘");
        lv_obj_align(curtain_stop_sub_, LV_ALIGN_BOTTOM_MID, 0, -6);

        // Bottom-Right: Close (K3)
        curtain_close_card_ = CreateCurtainQuadrantCard(curtain_page_, 124, 124, 0x183A8A, 0x3B82F6);
        curtain_close_label_ = lv_label_create(curtain_close_card_);
        lv_obj_set_style_text_color(curtain_close_label_, lv_color_hex(0xFFFFFF), 0);
        lv_label_set_text(curtain_close_label_, "关");
        lv_obj_align(curtain_close_label_, LV_ALIGN_CENTER, 0, -6);
        curtain_close_sub_ = lv_label_create(curtain_close_card_);
        lv_obj_set_style_text_color(curtain_close_sub_, lv_color_hex(0x93C5FD), 0);
        lv_label_set_text(curtain_close_sub_, "右下");
        lv_obj_align(curtain_close_sub_, LV_ALIGN_BOTTOM_MID, 0, -6);

        curtain_status_label_ = lv_label_create(curtain_page_);
        lv_obj_set_width(curtain_status_label_, 228);
        lv_obj_set_style_text_align(curtain_status_label_, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(curtain_status_label_, lv_color_hex(0x94A3B8), 0);
        lv_label_set_text(curtain_status_label_, "双击左下回桌面");
        lv_obj_align(curtain_status_label_, LV_ALIGN_BOTTOM_MID, 0, -9);
    }

    void BuildClockPage(lv_obj_t* screen) {
        clock_page_ = CreateFullScreenPage(screen);

        clock_date_pill_ = lv_obj_create(clock_page_);
        lv_obj_set_size(clock_date_pill_, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_style_radius(clock_date_pill_, 12, 0);
        lv_obj_set_style_border_width(clock_date_pill_, 1, 0);
        lv_obj_set_style_pad_top(clock_date_pill_, 4, 0);
        lv_obj_set_style_pad_bottom(clock_date_pill_, 4, 0);
        lv_obj_set_style_pad_left(clock_date_pill_, 14, 0);
        lv_obj_set_style_pad_right(clock_date_pill_, 14, 0);
        lv_obj_set_scrollbar_mode(clock_date_pill_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_align(clock_date_pill_, LV_ALIGN_TOP_MID, 0, 14);

        clock_date_label_ = lv_label_create(clock_date_pill_);
        lv_label_set_text(clock_date_label_, "等待同步时间");
        lv_obj_center(clock_date_label_);

        clock_time_label_ = lv_label_create(clock_page_);
#if defined(LV_FONT_MONTSERRAT_48) && LV_FONT_MONTSERRAT_48
        lv_obj_set_style_text_font(clock_time_label_, &lv_font_montserrat_48, 0);
#endif
        lv_label_set_text(clock_time_label_, "--:--");
        lv_obj_align(clock_time_label_, LV_ALIGN_TOP_MID, 0, 56);

        clock_sec_bright_label_ = lv_label_create(clock_page_);
        lv_label_set_text(clock_sec_bright_label_, ":00  |  亮度 75%");
        lv_obj_align(clock_sec_bright_label_, LV_ALIGN_TOP_MID, 0, 118);

        clock_batt_track_ = lv_obj_create(clock_page_);
        lv_obj_set_size(clock_batt_track_, 168, 26);
        lv_obj_set_style_radius(clock_batt_track_, 13, 0);
        lv_obj_set_style_border_width(clock_batt_track_, 1, 0);
        lv_obj_set_style_pad_all(clock_batt_track_, 0, 0);
        lv_obj_set_scrollbar_mode(clock_batt_track_, LV_SCROLLBAR_MODE_OFF);
        lv_obj_align(clock_batt_track_, LV_ALIGN_TOP_MID, 0, 154);

        clock_batt_fill_ = lv_obj_create(clock_batt_track_);
        lv_obj_set_size(clock_batt_fill_, 120, 24);
        lv_obj_set_style_radius(clock_batt_fill_, 12, 0);
        lv_obj_set_style_border_width(clock_batt_fill_, 0, 0);
        lv_obj_set_style_bg_color(clock_batt_fill_, lv_color_hex(0x22C55E), 0);
        lv_obj_set_style_bg_opa(clock_batt_fill_, LV_OPA_80, 0);
        lv_obj_align(clock_batt_fill_, LV_ALIGN_LEFT_MID, 0, 0);

        clock_batt_label_ = lv_label_create(clock_batt_track_);
        lv_label_set_text(clock_batt_label_, "电量 --%");
        lv_obj_center(clock_batt_label_);

        clock_hint_label_ = lv_label_create(clock_page_);
        lv_label_set_text(clock_hint_label_, "上/下调亮度 · 双击回桌面");
        lv_obj_align(clock_hint_label_, LV_ALIGN_BOTTOM_MID, 0, -8);
    }

    void BuildPomodoroPage(lv_obj_t* screen) {
        pomodoro_page_ = CreateFullScreenPage(screen);

        pomo_arc_ = lv_arc_create(pomodoro_page_);
        lv_obj_set_size(pomo_arc_, 166, 166);
        lv_obj_align(pomo_arc_, LV_ALIGN_CENTER, 0, -10);
        lv_arc_set_bg_angles(pomo_arc_, 0, 360);
        lv_arc_set_rotation(pomo_arc_, 270);
        lv_arc_set_range(pomo_arc_, 0, 1000);
        lv_arc_set_value(pomo_arc_, 1000);
        lv_obj_remove_style(pomo_arc_, nullptr, LV_PART_KNOB);
        lv_obj_remove_flag(pomo_arc_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_arc_width(pomo_arc_, 10, LV_PART_MAIN);
        lv_obj_set_style_arc_width(pomo_arc_, 10, LV_PART_INDICATOR);
        lv_obj_set_style_arc_rounded(pomo_arc_, true, LV_PART_INDICATOR);
        lv_obj_set_style_arc_color(pomo_arc_, lv_color_hex(0xF59E0B), LV_PART_INDICATOR);

        pomo_mode_label_ = lv_label_create(pomodoro_page_);
        lv_label_set_text(pomo_mode_label_, "专注");
        lv_obj_set_style_text_color(pomo_mode_label_, lv_color_hex(0xF59E0B), 0);
        lv_obj_align(pomo_mode_label_, LV_ALIGN_CENTER, 0, -40);

        pomo_time_label_ = lv_label_create(pomodoro_page_);
#if defined(LV_FONT_MONTSERRAT_32) && LV_FONT_MONTSERRAT_32
        lv_obj_set_style_text_font(pomo_time_label_, &lv_font_montserrat_32, 0);
#endif
        lv_label_set_text(pomo_time_label_, "25:00");
        lv_obj_align(pomo_time_label_, LV_ALIGN_CENTER, 0, -8);

        pomo_state_label_ = lv_label_create(pomodoro_page_);
        lv_label_set_text(pomo_state_label_, "已暂停 · 0轮");
        lv_obj_align(pomo_state_label_, LV_ALIGN_CENTER, 0, 26);

        pomo_hint_label_ = lv_label_create(pomodoro_page_);
        lv_label_set_text(pomo_hint_label_, "左下启停/长按重置 · 双击回桌面");
        lv_obj_align(pomo_hint_label_, LV_ALIGN_BOTTOM_MID, 0, -10);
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

    void ApplyLauncherSelectionLocked() {
        auto* lvgl_theme = static_cast<LvglTheme*>(current_theme_);
        const bool is_dark = (lvgl_theme == nullptr || lvgl_theme->name() == "dark");
        const lv_color_t idle_bg = lv_color_hex(is_dark ? 0x132238 : 0xFFFFFF);
        const lv_color_t sel_bg = lv_color_hex(is_dark ? 0x18304D : 0xEFF6FF);
        const lv_color_t idle_border = lv_color_hex(is_dark ? 0x263A57 : 0xCBD5E1);
        const lv_color_t title_col = lv_color_hex(is_dark ? 0xF1F5F9 : 0x0F172A);
        const lv_color_t sub_col = lv_color_hex(is_dark ? 0x94A3B8 : 0x475569);

        for (int i = 0; i < 4; ++i) {
            if (launcher_tiles_[i] == nullptr) {
                continue;
            }
            const bool sel = (i == launcher_selected_idx_);
            lv_obj_set_style_bg_color(launcher_tiles_[i], sel ? sel_bg : idle_bg, 0);
            lv_obj_set_style_border_width(launcher_tiles_[i], sel ? 2 : 1, 0);
            lv_obj_set_style_border_color(launcher_tiles_[i],
                                          sel ? lv_color_hex(launcher_accents_[i]) : idle_border, 0);
            if (launcher_dots_[i] != nullptr) {
                if (sel) {
                    lv_obj_remove_flag(launcher_dots_[i], LV_OBJ_FLAG_HIDDEN);
                } else {
                    lv_obj_add_flag(launcher_dots_[i], LV_OBJ_FLAG_HIDDEN);
                }
            }
            if (launcher_tile_titles_[i] != nullptr) {
                lv_obj_set_style_text_color(launcher_tile_titles_[i], title_col, 0);
            }
            if (launcher_tile_subs_[i] != nullptr) {
                lv_obj_set_style_text_color(launcher_tile_subs_[i], sub_col, 0);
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
        const bool is_dark = (lvgl_theme->name() == "dark");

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

        // Launcher theme
        if (launcher_page_ != nullptr) {
            lv_obj_set_style_bg_color(launcher_page_, lv_color_hex(is_dark ? 0x0A1526 : 0xEEF6FC), 0);
            const lv_color_t hdr_fg = lv_color_hex(is_dark ? 0xE2E8F0 : 0x0F172A);
            const lv_color_t muted_fg = lv_color_hex(is_dark ? 0x94A3B8 : 0x475569);
            if (launcher_time_label_ != nullptr) lv_obj_set_style_text_color(launcher_time_label_, muted_fg, 0);
            if (launcher_title_label_ != nullptr) lv_obj_set_style_text_color(launcher_title_label_, hdr_fg, 0);
            if (launcher_batt_label_ != nullptr) lv_obj_set_style_text_color(launcher_batt_label_, lv_color_hex(0x38BDF8), 0);
            if (launcher_divider_ != nullptr) lv_obj_set_style_bg_color(launcher_divider_, lv_color_hex(is_dark ? 0x1E293B : 0xCBD5E1), 0);
            if (launcher_hint_label_ != nullptr) lv_obj_set_style_text_color(launcher_hint_label_, muted_fg, 0);
            ApplyLauncherSelectionLocked();
        }

        // Clock theme
        if (clock_page_ != nullptr) {
            lv_obj_set_style_bg_color(clock_page_, lv_color_hex(is_dark ? 0x07101F : 0xEEF6FC), 0);
            const lv_color_t main_fg = lv_color_hex(is_dark ? 0xF8FAFC : 0x0F172A);
            const lv_color_t sub_fg = lv_color_hex(is_dark ? 0x94A3B8 : 0x475569);
            if (clock_date_pill_ != nullptr) {
                lv_obj_set_style_bg_color(clock_date_pill_, lv_color_hex(is_dark ? 0x122238 : 0xFFFFFF), 0);
                lv_obj_set_style_border_color(clock_date_pill_, lv_color_hex(is_dark ? 0x263A57 : 0xCBD5E1), 0);
            }
            if (clock_date_label_ != nullptr) lv_obj_set_style_text_color(clock_date_label_, main_fg, 0);
            if (clock_time_label_ != nullptr) lv_obj_set_style_text_color(clock_time_label_, main_fg, 0);
            if (clock_sec_bright_label_ != nullptr) lv_obj_set_style_text_color(clock_sec_bright_label_, border, 0);
            if (clock_batt_track_ != nullptr) {
                lv_obj_set_style_bg_color(clock_batt_track_, lv_color_hex(is_dark ? 0x122238 : 0xE2E8F0), 0);
                lv_obj_set_style_border_color(clock_batt_track_, lv_color_hex(is_dark ? 0x263A57 : 0xCBD5E1), 0);
            }
            if (clock_batt_label_ != nullptr) lv_obj_set_style_text_color(clock_batt_label_, main_fg, 0);
            if (clock_hint_label_ != nullptr) lv_obj_set_style_text_color(clock_hint_label_, sub_fg, 0);
        }

        // Pomodoro theme
        if (pomodoro_page_ != nullptr) {
            lv_obj_set_style_bg_color(pomodoro_page_, lv_color_hex(is_dark ? 0x0D101B : 0xF8FAFC), 0);
            const lv_color_t main_fg = lv_color_hex(is_dark ? 0xF8FAFC : 0x0F172A);
            const lv_color_t sub_fg = lv_color_hex(is_dark ? 0x94A3B8 : 0x475569);
            if (pomo_arc_ != nullptr) {
                lv_obj_set_style_arc_color(pomo_arc_, lv_color_hex(is_dark ? 0x1E293B : 0xE2E8F0), LV_PART_MAIN);
            }
            if (pomo_time_label_ != nullptr) lv_obj_set_style_text_color(pomo_time_label_, main_fg, 0);
            if (pomo_state_label_ != nullptr) lv_obj_set_style_text_color(pomo_state_label_, sub_fg, 0);
            if (pomo_hint_label_ != nullptr) lv_obj_set_style_text_color(pomo_hint_label_, sub_fg, 0);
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

    lv_obj_t* launcher_page_ = nullptr;
    lv_obj_t* launcher_time_label_ = nullptr;
    lv_obj_t* launcher_title_label_ = nullptr;
    lv_obj_t* launcher_batt_label_ = nullptr;
    lv_obj_t* launcher_divider_ = nullptr;
    lv_obj_t* launcher_hint_label_ = nullptr;
    lv_obj_t* launcher_tiles_[4] = {};
    lv_obj_t* launcher_dots_[4] = {};
    lv_obj_t* launcher_tile_titles_[4] = {};
    lv_obj_t* launcher_tile_subs_[4] = {};
    uint32_t launcher_accents_[4] = {};
    int launcher_selected_idx_ = 0;

    lv_obj_t* curtain_page_ = nullptr;
    lv_obj_t* curtain_header_dot_ = nullptr;
    lv_obj_t* curtain_header_tag_ = nullptr;
    lv_obj_t* curtain_target_card_ = nullptr;
    lv_obj_t* curtain_target_label_ = nullptr;
    lv_obj_t* curtain_dot_[3] = {};
    lv_obj_t* curtain_open_card_ = nullptr;
    lv_obj_t* curtain_open_label_ = nullptr;
    lv_obj_t* curtain_open_sub_ = nullptr;
    lv_obj_t* curtain_stop_card_ = nullptr;
    lv_obj_t* curtain_stop_label_ = nullptr;
    lv_obj_t* curtain_stop_sub_ = nullptr;
    lv_obj_t* curtain_close_card_ = nullptr;
    lv_obj_t* curtain_close_label_ = nullptr;
    lv_obj_t* curtain_close_sub_ = nullptr;
    lv_obj_t* curtain_status_label_ = nullptr;

    lv_obj_t* clock_page_ = nullptr;
    lv_obj_t* clock_date_pill_ = nullptr;
    lv_obj_t* clock_date_label_ = nullptr;
    lv_obj_t* clock_time_label_ = nullptr;
    lv_obj_t* clock_sec_bright_label_ = nullptr;
    lv_obj_t* clock_batt_track_ = nullptr;
    lv_obj_t* clock_batt_fill_ = nullptr;
    lv_obj_t* clock_batt_label_ = nullptr;
    lv_obj_t* clock_hint_label_ = nullptr;

    lv_obj_t* pomodoro_page_ = nullptr;
    lv_obj_t* pomo_arc_ = nullptr;
    lv_obj_t* pomo_mode_label_ = nullptr;
    lv_obj_t* pomo_time_label_ = nullptr;
    lv_obj_t* pomo_state_label_ = nullptr;
    lv_obj_t* pomo_hint_label_ = nullptr;

    AppPage active_page_ = AppPage::kAssistant;
    bool in_power_save_ = false;
    esp_timer_handle_t vol_hud_timer_ = nullptr;
    std::function<void()> on_voice_wake_cb_;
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
    AppPage active_page_ = AppPage::kAssistant;
    AppPage last_app_page_ = AppPage::kAssistant;
    int launcher_idx_ = 0;
    int curtain_target_idx_ = 0;
    std::atomic<bool> curtain_busy_{false};

    struct PomoPreset {
        const char* name;
        int duration_sec;
        bool is_focus;
    };
    static const PomoPreset& GetPomoPreset(int idx) {
        static constexpr PomoPreset kPresets[4] = {
            {"专注", 25 * 60, true},
            {"短休", 5 * 60, false},
            {"长休", 15 * 60, false},
            {"快闪", 10 * 60, true},
        };
        return kPresets[((idx % 4) + 4) % 4];
    }
    int pomo_preset_idx_ = 0;
    int pomo_remaining_sec_ = 25 * 60;
    bool pomo_running_ = false;
    int pomo_completed_ = 0;
    bool pomo_finished_ = false;
    int launcher_tick_count_ = 0;
    esp_timer_handle_t app_tick_timer_ = nullptr;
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
        static const char* const kLabels[] = {"双帘", "左帘", "右帘"};
        return kLabels[((idx % 3) + 3) % 3];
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

    void RefreshLauncherBar() {
        time_t now = time(nullptr);
        struct tm tm_now = {};
        localtime_r(&now, &tm_now);
        std::string time_str = "--:--";
        if (tm_now.tm_year >= 2025 - 1900) {
            char tbuf[16];
            std::snprintf(tbuf, sizeof(tbuf), "%02d:%02d", tm_now.tm_hour, tm_now.tm_min);
            time_str = tbuf;
        }
        int lvl = 0;
        bool chg = false, dis = false;
        std::string batt_str = "--%";
        if (GetBatteryLevel(lvl, chg, dis)) {
            batt_str = (chg ? "充电 " : "") + std::to_string(lvl) + "%";
        }
        display_->UpdateLauncherStatus(time_str, batt_str);
    }

    void RefreshClockUI() {
        time_t now = time(nullptr);
        struct tm tm_now = {};
        localtime_r(&now, &tm_now);
        std::string date_str = "等待同步时间";
        std::string hhmm_str = "--:--";
        std::string sec_str = ":--";
        if (tm_now.tm_year >= 2025 - 1900) {
            static const char* const kWeekdays[] = {"日", "一", "二", "三", "四", "五", "六"};
            char dbuf[32];
            std::snprintf(dbuf, sizeof(dbuf), "%d月%d日 周%s",
                          tm_now.tm_mon + 1, tm_now.tm_mday, kWeekdays[tm_now.tm_wday % 7]);
            date_str = dbuf;
            char tbuf[16];
            std::snprintf(tbuf, sizeof(tbuf), "%02d:%02d", tm_now.tm_hour, tm_now.tm_min);
            hhmm_str = tbuf;
            char sbuf[8];
            std::snprintf(sbuf, sizeof(sbuf), ":%02d", tm_now.tm_sec);
            sec_str = sbuf;
        }
        const int br = (backlight_ != nullptr) ? static_cast<int>(backlight_->brightness()) : 75;
        std::string sec_bright = sec_str + "  |  亮度 " + std::to_string(br) + "%";

        int lvl = 0;
        bool chg = false, dis = false;
        const bool batt_valid = GetBatteryLevel(lvl, chg, dis);
        std::string batt_text = batt_valid
            ? ((chg ? "充电 " : "电量 ") + std::to_string(lvl) + "%")
            : "电源供电";
        display_->UpdateClockUI(date_str, hhmm_str, sec_bright, lvl, chg, batt_valid, batt_text);
    }

    void RefreshPomodoroUI() {
        const auto& preset = GetPomoPreset(pomo_preset_idx_);
        display_->UpdatePomodoroUI(preset.name, pomo_remaining_sec_, preset.duration_sec,
                                   pomo_running_, pomo_finished_, pomo_completed_);
    }

    void ToggleTheme() {
        auto* cur_theme = display_->GetTheme();
        const bool is_dark = (cur_theme != nullptr && cur_theme->name() == "dark");
        const char* next_name = is_dark ? "light" : "dark";
        auto* next_theme = LvglThemeManager::GetInstance().GetTheme(next_name);
        if (next_theme != nullptr) {
            display_->SetTheme(next_theme);
            if (active_page_ == AppPage::kAssistant) {
                display_->ShowNotification(is_dark ? "浅水海洋主题" : "深海星光主题");
            }
        }
    }

    void SwitchToPage(AppPage page) {
        if (ptt_active_) {
            ptt_active_ = false;
            Application::GetInstance().StopListening();
        }
        if (page != AppPage::kLauncher) {
            last_app_page_ = page;
        }
        active_page_ = page;
        display_->SetActivePage(page);

        if (page == AppPage::kLauncher) {
            launcher_tick_count_ = 0;
            display_->SetLauncherSelection(launcher_idx_);
            RefreshLauncherBar();
        } else if (page == AppPage::kCurtain) {
            display_->UpdateCurtainUI(curtain_target_idx_, nullptr, "就绪", 0x22C55E,
                                      "双击左下回桌面", 0x94A3B8);
        } else if (page == AppPage::kClock) {
            RefreshClockUI();
        } else if (page == AppPage::kPomodoro) {
            RefreshPomodoroUI();
        }
    }

    struct CurtainReqCtx {
        M5StackChainCaptainBoard* board;
        std::string url;
        std::string payload;
        int target_idx;
        std::string action_name;
    };

    void SendCurtainCommand(const char* action) {
        if (curtain_busy_.exchange(true)) {
            display_->UpdateCurtainUI(curtain_target_idx_, nullptr, "忙线", 0xF59E0B,
                                      "正在执行上一条...", 0xF59E0B);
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
            display_->UpdateCurtainUI(curtain_target_idx_, nullptr, "失败", 0xEF4444,
                                      "未配置服务端", 0xEF4444);
            return;
        }
        const char* act_label = (std::strcmp(action, "open") == 0) ? "正在发送开..."
                              : (std::strcmp(action, "close") == 0) ? "正在发送关..."
                                                                    : "正在发送停...";
        display_->UpdateCurtainUI(curtain_target_idx_, action, "发送中", 0xF59E0B,
                                  act_label, 0xF59E0B);

        auto* ctx = new CurtainReqCtx{
            .board = this,
            .url = "http://" + host + ":8004/curtain/control",
            .payload = std::string("{\"action\":\"") + action + "\",\"target\":\"" + TargetKey(curtain_target_idx_) + "\"}",
            .target_idx = curtain_target_idx_,
            .action_name = action,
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
                    Application::GetInstance().Schedule([board = req->board,
                                                         tidx = req->target_idx,
                                                         act = req->action_name,
                                                         ok]() {
                        const char* act_cn = (act == "open") ? "开" : (act == "close") ? "关" : "停";
                        std::string msg = std::string(TargetLabel(tidx)) + ": " + act_cn + (ok ? " 成功" : " 失败");
                        if (board->active_page_ == AppPage::kCurtain) {
                            board->display_->UpdateCurtainUI(board->curtain_target_idx_, nullptr,
                                                             ok ? "就绪" : "失败",
                                                             ok ? 0x22C55E : 0xEF4444,
                                                             msg.c_str(),
                                                             ok ? 0x22C55E : 0xEF4444);
                        } else if (board->active_page_ == AppPage::kAssistant) {
                            board->display_->ShowNotification(msg);
                        }
                    });
                    vTaskDelete(nullptr);
                },
                "curtain_http", 4096, ctx, 4, nullptr) != pdPASS) {
            delete ctx;
            curtain_busy_ = false;
            display_->UpdateCurtainUI(curtain_target_idx_, nullptr, "失败", 0xEF4444,
                                      "任务启动失败", 0xEF4444);
        }
    }

    void OnAppTick() {
        if (pomo_running_) {
            if (pomo_remaining_sec_ > 0) {
                --pomo_remaining_sec_;
            }
            if (pomo_remaining_sec_ <= 0) {
                pomo_running_ = false;
                pomo_finished_ = true;
                if (GetPomoPreset(pomo_preset_idx_).is_focus) {
                    ++pomo_completed_;
                }
                if (power_save_timer_ != nullptr) {
                    power_save_timer_->WakeUp();
                }
                Application::GetInstance().PlaySound(Lang::Sounds::OGG_SUCCESS);
                if (active_page_ == AppPage::kAssistant) {
                    display_->ShowNotification("专注计时完成!");
                }
            }
            if (active_page_ == AppPage::kPomodoro) {
                RefreshPomodoroUI();
            }
        }
        if (active_page_ == AppPage::kClock) {
            RefreshClockUI();
        } else if (active_page_ == AppPage::kLauncher) {
            if ((launcher_tick_count_++ % 5) == 0) {
                RefreshLauncherBar();
            }
        }
    }

    void InitializePowerSaveTimer() {
        const esp_timer_create_args_t tick_args = {
            .callback = [](void* arg) {
                Application::GetInstance().Schedule([self = static_cast<M5StackChainCaptainBoard*>(arg)]() {
                    self->OnAppTick();
                });
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "app_tick_timer",
            .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&tick_args, &app_tick_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(app_tick_timer_, 1000 * 1000));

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
            switch (active_page_) {
                case AppPage::kAssistant:
                    ptt_active_ = true;
                    Application::GetInstance().StartListening();
                    break;
                case AppPage::kCurtain:
                    curtain_target_idx_ = (curtain_target_idx_ + 1) % 3;
                    display_->UpdateCurtainUI(curtain_target_idx_, nullptr, "就绪", 0x22C55E,
                                              (std::string("已切目标: ") + TargetLabel(curtain_target_idx_)).c_str(),
                                              0x22D3EE);
                    break;
                case AppPage::kPomodoro:
                    pomo_running_ = false;
                    pomo_finished_ = false;
                    pomo_remaining_sec_ = GetPomoPreset(pomo_preset_idx_).duration_sec;
                    Application::GetInstance().PlaySound(Lang::Sounds::OGG_POPUP);
                    RefreshPomodoroUI();
                    break;
                case AppPage::kLauncher:
                    SwitchToPage(static_cast<AppPage>(launcher_idx_));
                    break;
                case AppPage::kClock:
                    RefreshClockUI();
                    break;
            }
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
            switch (active_page_) {
                case AppPage::kLauncher:
                    SwitchToPage(static_cast<AppPage>(launcher_idx_));
                    break;
                case AppPage::kCurtain:
                    SendCurtainCommand("stop");
                    break;
                case AppPage::kClock:
                    RefreshClockUI();
                    break;
                case AppPage::kPomodoro:
                    if (pomo_finished_ || pomo_remaining_sec_ <= 0) {
                        pomo_remaining_sec_ = GetPomoPreset(pomo_preset_idx_).duration_sec;
                        pomo_finished_ = false;
                        pomo_running_ = true;
                    } else {
                        pomo_running_ = !pomo_running_;
                    }
                    Application::GetInstance().PlaySound(Lang::Sounds::OGG_POPUP);
                    RefreshPomodoroUI();
                    break;
                case AppPage::kAssistant: {
                    auto& app = Application::GetInstance();
                    auto state = app.GetDeviceState();
                    if (state == kDeviceStateStarting && !WifiManager::GetInstance().IsConnected()) {
                        EnterWifiConfigMode();
                        return;
                    }
                    if (state == kDeviceStateSpeaking) {
                        app.AbortSpeaking(kAbortReasonNone);
                    } else if (state == kDeviceStateListening || state == kDeviceStateNotifying) {
                        app.ToggleChatState();
                    } else {
                        display_->ShowNotification("按住讲话 / 双击回桌面");
                    }
                    break;
                }
            }
        });

        boot_button_.OnDoubleClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (active_page_ == AppPage::kLauncher) {
                SwitchToPage(last_app_page_);
            } else {
                launcher_idx_ = static_cast<int>(active_page_);
                SwitchToPage(AppPage::kLauncher);
            }
        });

        volume_up_button_.OnClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            switch (active_page_) {
                case AppPage::kLauncher:
                    launcher_idx_ = (launcher_idx_ + 3) % 4;
                    display_->SetLauncherSelection(launcher_idx_);
                    break;
                case AppPage::kCurtain:
                    SendCurtainCommand("open");
                    break;
                case AppPage::kClock: {
                    if (backlight_ != nullptr) {
                        static const int kUpSteps[] = {5, 25, 60, 100};
                        int cur = backlight_->brightness();
                        int next = 100;
                        for (int s : kUpSteps) {
                            if (cur < s - 2) {
                                next = s;
                                break;
                            }
                        }
                        if (cur >= 98) next = 5;
                        backlight_->SetBrightness(next, true);
                        RefreshClockUI();
                    }
                    break;
                }
                case AppPage::kPomodoro:
                    pomo_preset_idx_ = (pomo_preset_idx_ + 3) % 4;
                    pomo_running_ = false;
                    pomo_finished_ = false;
                    pomo_remaining_sec_ = GetPomoPreset(pomo_preset_idx_).duration_sec;
                    RefreshPomodoroUI();
                    break;
                case AppPage::kAssistant: {
                    auto* codec = GetAudioCodec();
                    int volume = codec->output_volume() + 10;
                    if (volume > 100) volume = 100;
                    codec->SetOutputVolume(volume);
                    if (volume > 0) {
                        saved_volume_ = volume;
                    }
                    display_->ShowVolumeOverlay(volume, volume == 0, +1);
                    break;
                }
            }
        });

        volume_up_button_.OnDoubleClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (active_page_ != AppPage::kAssistant || backlight_ == nullptr) {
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
            if (active_page_ == AppPage::kCurtain) {
                return;
            }
            ToggleTheme();
        });

        volume_down_button_.OnClick([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            switch (active_page_) {
                case AppPage::kLauncher:
                    launcher_idx_ = (launcher_idx_ + 1) % 4;
                    display_->SetLauncherSelection(launcher_idx_);
                    break;
                case AppPage::kCurtain:
                    SendCurtainCommand("close");
                    break;
                case AppPage::kClock: {
                    if (backlight_ != nullptr) {
                        static const int kDownSteps[] = {100, 60, 25, 5};
                        int cur = backlight_->brightness();
                        int next = 5;
                        for (int s : kDownSteps) {
                            if (cur > s + 2) {
                                next = s;
                                break;
                            }
                        }
                        if (cur <= 7) next = 100;
                        backlight_->SetBrightness(next, true);
                        RefreshClockUI();
                    }
                    break;
                }
                case AppPage::kPomodoro:
                    pomo_preset_idx_ = (pomo_preset_idx_ + 1) % 4;
                    pomo_running_ = false;
                    pomo_finished_ = false;
                    pomo_remaining_sec_ = GetPomoPreset(pomo_preset_idx_).duration_sec;
                    RefreshPomodoroUI();
                    break;
                case AppPage::kAssistant: {
                    auto* codec = GetAudioCodec();
                    int volume = codec->output_volume() - 10;
                    if (volume < 0) volume = 0;
                    codec->SetOutputVolume(volume);
                    if (volume > 0) {
                        saved_volume_ = volume;
                    }
                    display_->ShowVolumeOverlay(volume, volume == 0, -1);
                    break;
                }
            }
        });

        volume_down_button_.OnLongPress([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (active_page_ != AppPage::kAssistant) {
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
        display_->SetVoiceWakeCallback([this]() {
            if (power_save_timer_ != nullptr) {
                power_save_timer_->WakeUp();
            }
            if (active_page_ != AppPage::kAssistant) {
                SwitchToPage(AppPage::kAssistant);
            }
        });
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
