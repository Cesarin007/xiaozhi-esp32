#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "display/oled_display.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_sh1106.h>

// ===== Bocina inteligente: control desde el STM32 =====
#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include <esp_timer.h>
#include <string>

#define MODO_GPIO          GPIO_NUM_35  // Desde STM32 PA2: HIGH = bocina, LOW = asistente
#define VOL_MAS_GPIO       GPIO_NUM_13  // Desde STM32 PA3: pulso LOW = volumen +
#define VOL_MENOS_GPIO     GPIO_NUM_16  // Desde STM32 PA4: pulso LOW = volumen -
#define ESCUCHAR_GPIO      GPIO_NUM_17  // Desde STM32 PA5: pulso LOW = empezar a escuchar

#define TAG "ESP32-MarsbearSupport"

class CompactWifiBoard : public WifiBoard {
private:
    Button boot_button_;
    Button touch_button_;
    Button asr_button_;

    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;

    // ===== Bocina inteligente: control desde el STM32 =====
    Button vol_mas_button_;
    Button vol_menos_button_;
    Button escuchar_button_;
    esp_timer_handle_t modo_timer_ = nullptr;
    bool modo_bocina_ = false;       // true = la musica usa el amplificador
    int tomar_en_ticks_ = 0;         // espera antes de volver a usar el amplificador
    bool escuchar_pendiente_ = true; // escuchar solo al estar listo / al volver a asistente
    int ticks_en_idle_ = 0;
    int ticks_desde_cierre_ = 100;

    // Suelta el amplificador: pines I2S en alta impedancia
    void SoltarAmplificador() {
        gpio_set_direction(AUDIO_I2S_SPK_GPIO_BCLK, GPIO_MODE_INPUT);
        gpio_set_direction(AUDIO_I2S_SPK_GPIO_LRCK, GPIO_MODE_INPUT);
        gpio_set_direction(AUDIO_I2S_SPK_GPIO_DOUT, GPIO_MODE_INPUT);
    }

    // Vuelve a conectar los pines al I2S0 (salida de la bocina de XiaoZhi)
    void TomarAmplificador() {
        gpio_set_direction(AUDIO_I2S_SPK_GPIO_BCLK, GPIO_MODE_OUTPUT);
        gpio_set_direction(AUDIO_I2S_SPK_GPIO_LRCK, GPIO_MODE_OUTPUT);
        gpio_set_direction(AUDIO_I2S_SPK_GPIO_DOUT, GPIO_MODE_OUTPUT);
        esp_rom_gpio_connect_out_signal(AUDIO_I2S_SPK_GPIO_BCLK, I2S0O_BCK_OUT_IDX, false, false);
        esp_rom_gpio_connect_out_signal(AUDIO_I2S_SPK_GPIO_LRCK, I2S0O_WS_OUT_IDX, false, false);
        esp_rom_gpio_connect_out_signal(AUDIO_I2S_SPK_GPIO_DOUT, I2S0O_DATA_OUT23_IDX, false, false);
    }

    void CambiarVolumen(int cambio) {
        Application::GetInstance().Schedule([this, cambio]() {
            auto codec = GetAudioCodec();
            int volumen = codec->output_volume() + cambio;
            if (volumen > 100) volumen = 100;
            if (volumen < 0) volumen = 0;
            codec->SetOutputVolume(volumen);
            GetDisplay()->ShowNotification("Volumen " + std::to_string(volumen));
        });
    }

    // Se ejecuta cada 100 ms
    void RevisarModo() {
        auto& app = Application::GetInstance();
        bool bocina = gpio_get_level(MODO_GPIO) == 1;

        if (bocina != modo_bocina_) {
            modo_bocina_ = bocina;
            if (bocina) {
                ESP_LOGI(TAG, "Modo BOCINA: suelto el amplificador");
                SoltarAmplificador();
                tomar_en_ticks_ = 0;
                app.Schedule([this]() { GetDisplay()->ShowNotification("Modo bocina", 3000); });
            } else {
                ESP_LOGI(TAG, "Modo ASISTENTE: tomo el amplificador en 300 ms");
                tomar_en_ticks_ = 3;
            }
        }

        if (modo_bocina_) {
            // Mantener los pines liberados (el driver de audio podria reconfigurarlos)
            SoltarAmplificador();
            // Cerrar la conversacion si estaba hablando o escuchando
            ticks_desde_cierre_++;
            auto estado = app.GetDeviceState();
            if ((estado == kDeviceStateListening || estado == kDeviceStateSpeaking) && ticks_desde_cierre_ > 10) {
                ticks_desde_cierre_ = 0;
                app.ToggleChatState();
            }
            return;
        }

        // ----- Modo asistente -----
        if (tomar_en_ticks_ > 0) {
            if (--tomar_en_ticks_ == 0) {
                TomarAmplificador();
                escuchar_pendiente_ = true;
                ticks_en_idle_ = 0;
                app.Schedule([this]() { GetDisplay()->ShowNotification("Modo asistente", 2000); });
            }
            return;
        }

        // Escucha automatica: al estar listo por primera vez y al volver de modo bocina
        auto estado = app.GetDeviceState();
        if (estado == kDeviceStateIdle) {
            ticks_en_idle_++;
            // Intenta a los 1.5 s en reposo y reintenta cada 3 s si no arranco
            if (escuchar_pendiente_ && ticks_en_idle_ % 30 == 15) {
                ESP_LOGI(TAG, "Escucha automatica");
                app.ToggleChatState();
            }
        } else {
            if (estado == kDeviceStateConnecting || estado == kDeviceStateListening ||
                estado == kDeviceStateSpeaking) {
                escuchar_pendiente_ = false;
            }
            ticks_en_idle_ = 0;
        }
    }

    void InitializeModoBocina() {
        gpio_config_t modo_conf = {
            .pin_bit_mask = 1ULL << MODO_GPIO,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&modo_conf);

        vol_mas_button_.OnPressDown([this]() {
            if (!modo_bocina_) CambiarVolumen(10);
        });
        vol_menos_button_.OnPressDown([this]() {
            if (!modo_bocina_) CambiarVolumen(-10);
        });
        escuchar_button_.OnPressDown([this]() {
            if (modo_bocina_) return;
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateIdle) {
                app.ToggleChatState();
            }
        });

        esp_timer_create_args_t timer_args = {
            .callback = [](void* arg) {
                static_cast<CompactWifiBoard*>(arg)->RevisarModo();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "modo_bocina",
            .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &modo_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(modo_timer_, 100 * 1000));
    }

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        // SSD1306 config
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = {
                .dc_low_on_data = 0,
                .disable_control_phase = 0,
            },
        };

        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        ESP_LOGI(TAG, "Install SSD1306 driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_));
        ESP_LOGI(TAG, "SSD1306 driver installed");

        // Reset the display
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to initialize display");
            display_ = new NoDisplay();
            return;
        }

        // Set the display to on
        ESP_LOGI(TAG, "Turning display on");
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    void InitializeButtons() {
        
        // 配置 GPIO
        gpio_config_t io_conf = {
            .pin_bit_mask = 1ULL << BUILTIN_LED_GPIO,  // 设置需要配置的 GPIO 引脚
            .mode = GPIO_MODE_OUTPUT,           // 设置为输出模式
            .pull_up_en = GPIO_PULLUP_DISABLE,  // 禁用上拉
            .pull_down_en = GPIO_PULLDOWN_DISABLE,  // 禁用下拉
            .intr_type = GPIO_INTR_DISABLE      // 禁用中断
        };
        gpio_config(&io_conf);  // 应用配置

        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            gpio_set_level(BUILTIN_LED_GPIO, 1);
            app.ToggleChatState();
        });

        asr_button_.OnClick([this]() {
            std::string wake_word="你好小智";
            Application::GetInstance().WakeWordInvoke(wake_word);
        });

        touch_button_.OnPressDown([this]() {
            gpio_set_level(BUILTIN_LED_GPIO, 1);
            Application::GetInstance().StartListening();
        });
        touch_button_.OnPressUp([this]() {
            gpio_set_level(BUILTIN_LED_GPIO, 0);
            Application::GetInstance().StopListening();
        });
    }

    // 物联网初始化，添加对 AI 可见设备
    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
    }

public:
    CompactWifiBoard() : WifiBoard(), boot_button_(BOOT_BUTTON_GPIO), touch_button_(TOUCH_BUTTON_GPIO), asr_button_(ASR_BUTTON_GPIO),
        vol_mas_button_(VOL_MAS_GPIO), vol_menos_button_(VOL_MENOS_GPIO), escuchar_button_(ESCUCHAR_GPIO)
    {
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        InitializeButtons();
        InitializeModoBocina();
        InitializeTools();
    }

    virtual AudioCodec* GetAudioCodec() override 
    {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

};

DECLARE_BOARD(CompactWifiBoard);
