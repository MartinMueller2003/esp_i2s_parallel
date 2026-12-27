#if defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif
#include "i2s_parallel_GDMA.hpp"

#if defined(USE_GDMA)

#include <math.h>

#include "driver/gpio.h"
#include "driver/periph_ctrl.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "hal/lcd_ll.h"
#include "hal/lcd_types.h"
#include "rom/gpio.h"
#include "soc/gpio_sig_map.h"

//----------------------------------------------------------------------------
esp_i2s_parallel_GDMA::~esp_i2s_parallel_GDMA()
{
    Cleanup();
}

//----------------------------------------------------------------------------
void esp_i2s_parallel_GDMA::Cleanup()
{
    if (DmaStarted)
    {
        lcd_ll_stop(LcdHal.dev);
        gdma_stop(TxChannel);
        DmaStarted = false;
    }

    if (ChannelConnected)
    {
        gdma_disconnect(TxChannel);
        ChannelConnected = false;
    }

    if (nullptr != TxChannel)
    {
        gdma_del_channel(TxChannel);
        TxChannel = nullptr;
    }

    if (PeripheralEnabled)
    {
        periph_module_disable(PERIPH_LCD_CAM_MODULE);
        PeripheralEnabled = false;
    }
}

//----------------------------------------------------------------------------
esp_err_t esp_i2s_parallel_GDMA::ConfigureClock()
{
    if (Config.sample_rate < 1)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const double targetDivisor = static_cast<double>(LCD_CLOCK_HZ) / Config.sample_rate;
    uint32_t pixelClockPrescale = 1;
    if (targetDivisor > 256.0)
    {
        pixelClockPrescale = static_cast<uint32_t>(ceil(targetDivisor / 256.0));
    }
    if (pixelClockPrescale > 64)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const double moduleDivisor = targetDivisor / pixelClockPrescale;
    uint32_t integralPart = static_cast<uint32_t>(moduleDivisor);
    if ((integralPart < 2) || (integralPart > 256))
    {
        return ESP_ERR_INVALID_ARG;
    }

    constexpr uint32_t fractionalDenominator = 63;
    uint32_t fractionalNumerator = static_cast<uint32_t>(
        round((moduleDivisor - integralPart) * fractionalDenominator));
    if (fractionalNumerator >= fractionalDenominator)
    {
        ++integralPart;
        fractionalNumerator = 0;
    }
    if (integralPart > 256)
    {
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t denominator = fractionalNumerator == 0 ? 0 : fractionalDenominator;
    lcd_ll_select_clk_src(LcdHal.dev, LCD_CLK_SRC_PLL160M);
    lcd_ll_set_group_clock_coeff(LcdHal.dev, integralPart, denominator, fractionalNumerator);
    lcd_ll_set_pixel_clock_prescale(LcdHal.dev, pixelClockPrescale);

    const double actualDivisor = integralPart +
        (denominator == 0 ? 0.0 : static_cast<double>(fractionalNumerator) / denominator);
    ClockTimeNS = (actualDivisor * pixelClockPrescale * 1000000000.0) / LCD_CLOCK_HZ;
    return ESP_OK;
}

//----------------------------------------------------------------------------
bool IRAM_ATTR esp_i2s_parallel_GDMA::OnTransferEof(
    gdma_channel_handle_t channel,
    gdma_event_data_t *eventData,
    void *userData)
{
    (void)channel;
    auto *driver = static_cast<esp_i2s_parallel_GDMA *>(userData);
    if ((nullptr == driver) || (nullptr == eventData) || (nullptr == driver->Config.irq_hndlr))
    {
        return false;
    }

    driver->Config.irq_hndlr(
        driver->Config.arg1,
        reinterpret_cast<void *>(eventData->tx_eof_desc_addr));
    return false;
}

//----------------------------------------------------------------------------
esp_err_t esp_i2s_parallel_GDMA::driver_install(i2s_parallel_config_t &conf)
{
    if (TxChannel != nullptr)
    {
        return ESP_ERR_INVALID_STATE;
    }
    if ((conf.sample_width != I2S_PARALLEL_WIDTH_8) ||
        (conf.port != I2S_NUM_1) ||
        (conf.sample_rate < 1) ||
        (conf.sample_rate > static_cast<int>(LCD_CLOCK_HZ / 2)) ||
        (conf.irq_hndlr == nullptr))
    {
        return ESP_ERR_INVALID_ARG;
    }

    Config = conf;
    periph_module_reset(PERIPH_LCD_CAM_MODULE);
    periph_module_enable(PERIPH_LCD_CAM_MODULE);
    PeripheralEnabled = true;
    lcd_hal_init(&LcdHal, 0);
    lcd_ll_reset(LcdHal.dev);
    lcd_ll_fifo_reset(LcdHal.dev);
    lcd_ll_enable_clock(LcdHal.dev, true);
    lcd_ll_set_pixel_clock_edge(LcdHal.dev, conf.invert_clk);
    lcd_ll_enable_rgb_mode(LcdHal.dev, false);
    lcd_ll_set_data_width(LcdHal.dev, 8);
    lcd_ll_set_phase_cycles(LcdHal.dev, 0, 0, 1);
    lcd_ll_enable_output_always_on(LcdHal.dev, true);
    lcd_ll_enable_rgb_yuv_convert(LcdHal.dev, true);
    lcd_ll_reverse_bit_order(LcdHal.dev, false);
    lcd_ll_swap_byte_order(LcdHal.dev, 8, false);

    esp_err_t err = ConfigureClock();
    if (err != ESP_OK)
    {
        Cleanup();
        return err;
    }

    gdma_channel_alloc_config_t channelConfig{};
    channelConfig.direction = GDMA_CHANNEL_DIRECTION_TX;
    err = gdma_new_channel(&channelConfig, &TxChannel);
    if (err != ESP_OK)
    {
        Cleanup();
        return err;
    }

    err = gdma_connect(TxChannel, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0));
    if (err != ESP_OK)
    {
        Cleanup();
        return err;
    }
    ChannelConnected = true;

    gdma_strategy_config_t strategyConfig{};
    strategyConfig.auto_update_desc = true;
    strategyConfig.owner_check = true;
    err = gdma_apply_strategy(TxChannel, &strategyConfig);
    if (err != ESP_OK)
    {
        Cleanup();
        return err;
    }

    gdma_transfer_ability_t transferAbility{};
    transferAbility.sram_trans_align = 4;
    transferAbility.psram_trans_align = 0;
    err = gdma_set_transfer_ability(TxChannel, &transferAbility);
    if (err != ESP_OK)
    {
        Cleanup();
        return err;
    }

    gdma_tx_event_callbacks_t callbacks{};
    callbacks.on_trans_eof = OnTransferEof;
    err = gdma_register_tx_event_callbacks(TxChannel, &callbacks, this);
    if (err != ESP_OK)
    {
        Cleanup();
        return err;
    }

    return ESP_OK;
}

//----------------------------------------------------------------------------
void esp_i2s_parallel_GDMA::iomux_set_signal(gpio_num_t gpio, int signal)
{
    if ((gpio < 0) || (gpio >= GPIO_NUM_MAX))
    {
        return;
    }

    PIN_FUNC_SELECT(GPIO_PIN_MUX_REG[gpio], PIN_FUNC_GPIO);
    gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
    gpio_matrix_out(gpio, signal, false, false);
}

//----------------------------------------------------------------------------
esp_err_t esp_i2s_parallel_GDMA::send_dma(dma_descriptor_t *dma_descriptor)
{
    if ((nullptr == TxChannel) || (nullptr == dma_descriptor))
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (DmaStarted)
    {
        lcd_ll_stop(LcdHal.dev);
        esp_err_t err = gdma_stop(TxChannel);
        if (err != ESP_OK)
        {
            return err;
        }
        err = gdma_reset(TxChannel);
        if (err != ESP_OK)
        {
            return err;
        }
        DmaStarted = false;
    }

    lcd_ll_fifo_reset(LcdHal.dev);
    esp_err_t err = gdma_start(TxChannel, reinterpret_cast<intptr_t>(dma_descriptor));
    if (err != ESP_OK)
    {
        return err;
    }

    esp_rom_delay_us(1);
    lcd_ll_start(LcdHal.dev);
    DmaStarted = true;
    return ESP_OK;
}

#endif // CONFIG_IDF_TARGET_ESP32S3
