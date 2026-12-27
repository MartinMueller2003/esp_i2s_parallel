#pragma once

#if defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

#if defined(USE_GDMA)

#include "driver/gpio.h"
#include "driver/i2s.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_private/gdma.h"
#include "hal/dma_types.h"
#include "hal/lcd_hal.h"

typedef enum
{
    I2S_PARALLEL_WIDTH_8,
    I2S_PARALLEL_WIDTH_16,
    I2S_PARALLEL_WIDTH_24,
    I2S_PARALLEL_WIDTH_MAX
} i2s_parallel_sample_width_t;

typedef void (*I2S_intr_handler_t)(void *arg1, void *buffer);
typedef struct
{
    i2s_port_t port;
    int gpio_clk;
    gpio_num_t gpios_bus[24];
    i2s_parallel_sample_width_t sample_width;
    int sample_rate;
    bool invert_clk;
    I2S_intr_handler_t irq_hndlr;
    void *arg1;
} i2s_parallel_config_t;

class esp_i2s_parallel_GDMA
{
private:
    static constexpr uint32_t LCD_CLOCK_HZ = 160000000;

    lcd_hal_context_t LcdHal{};
    gdma_channel_handle_t TxChannel = nullptr;
    i2s_parallel_config_t Config{};
    double ClockTimeNS = 0.0;
    bool PeripheralEnabled = false;
    bool ChannelConnected = false;
    bool DmaStarted = false;

    void Cleanup();
    esp_err_t ConfigureClock();
    static bool IRAM_ATTR OnTransferEof(gdma_channel_handle_t channel, gdma_event_data_t *eventData, void *userData);

public:
    esp_i2s_parallel_GDMA() = default;
    ~esp_i2s_parallel_GDMA();

    esp_err_t driver_install(i2s_parallel_config_t &conf);
    void iomux_set_signal(gpio_num_t gpio, int signal);
    esp_err_t send_dma(dma_descriptor_t *dma_descriptor);
    double get_clockNS() const { return ClockTimeNS; }
};

#endif // CONFIG_IDF_TARGET_ESP32S3
