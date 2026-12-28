/*
*  This program is provided free for you to use in any way that you wish,
*  subject to the laws and regulations where you are using it.  Due diligence
*  is strongly suggested before using this code.  Please give credit where due.
*
*  The Author makes no warranty of any kind, express or implied, with regard
*  to this program or the documentation contained in this document.  The
*  Author shall not be liable in any event for incidental or consequential
*  damages in connection with, or arising out of, the furnishing, performance
*  or use of these programs.
*
*/

#include "soc/soc_caps.h"

#if defined(SOC_LCDCAM_SUPPORTED ) && defined(SOC_GDMA_SUPPORTED)

extern "C"
{
    #include <string.h>
    #include "esp_private/gdma.h"
    #include "hal/dma_types.h"
    #include <driver/periph_ctrl.h>
    #include <rom/gpio.h>
    #include <soc/gpio_sig_map.h>
    #include <hal/lcd_ll.h>
}
#include "i2s_parallel.hpp"

static dma_descriptor_t TransmitDmaEntries[I2S_NumSendBuffers] DRAM_ATTR __attribute__ ( (aligned (4)));

static gdma_channel_handle_t TxChannel = nullptr;
static bool TxChannelConnected = false;
static bool TxStarted = false;
static i2s_parallel_config_t TxConfig{};

//----------------------------------------------------------------------------
static bool IRAM_ATTR OnTransferEof ( gdma_channel_handle_t channel,
                                      gdma_event_data_t *eventData,
                                      void *userData)
{
    (void)channel;
    (void)userData;

    do // once
    {
        if (eventData == nullptr || eventData->tx_eof_desc_addr == 0)
        {
            break;
        }

        auto *descriptor = reinterpret_cast<dma_descriptor_t *> (eventData->tx_eof_desc_addr);

        if (TxConfig.irq_hndlr != nullptr)
        {
            TxConfig.irq_hndlr (TxConfig.arg1, descriptor->buffer);
        }

        descriptor->dw0.suc_eof = 1;
        descriptor->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
    } while (false);

    return false;
} // OnTransferEof

//----------------------------------------------------------------------------
void IRAM_ATTR esp_i2s_parallel::ISR_Handler ()
{
    // ESP32-S3 DMA completion is handled by OnTransferEof.
}

//----------------------------------------------------------------------------
esp_i2s_parallel::esp_i2s_parallel()
{
    uint BufferId = 0;
    for (auto &CurrentDmaEntry : TransmitDmaEntries)
    {
        CurrentDmaEntry.dw0.size = 0;
        CurrentDmaEntry.dw0.length = 0;
        CurrentDmaEntry.dw0.suc_eof = true; // cause an end of buffer interrupt
        CurrentDmaEntry.buffer = nullptr;
        CurrentDmaEntry.next = &TransmitDmaEntries[(BufferId + 1) % I2S_NumSendBuffers];
        CurrentDmaEntry.dw0.owner = I2sParallelDmaBufferOwnerCPU;

        // next buffer ID
        ++BufferId;
    }

} // esp_i2s_parallel

//----------------------------------------------------------------------------
esp_err_t esp_i2s_parallel::driver_install (i2s_parallel_config_t & _conf)
{
    // save a copy of the config
    conf = _conf;
    if (conf.port < I2S_NUM_0 || conf.port >= I2S_NUM_MAX)
    {
        // printf ("Invalid port number %u\n", port);
        return ESP_ERR_INVALID_ARG;
    }
    if (conf.sample_width < I2S_PARALLEL_WIDTH_8 || conf.sample_width >= I2S_PARALLEL_WIDTH_MAX)
    {
        // printf ("Invalid width %u\n", conf.sample_width);
        return ESP_ERR_INVALID_ARG;
    }
    if (conf.sample_rate > I2S_PARALLEL_CLOCK_HZ || conf.sample_rate < 1)
    {
        // printf ("Invalid Sample Rate %u\n", conf.sample_width);
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t clk_div_main = I2S_PARALLEL_CLOCK_HZ / conf.sample_rate / get_memory_width ();
    if (clk_div_main < 2 || clk_div_main > 0xFF)
    {
        // printf ("Invalid target sample rate %u\n", clk_div_main);
        return ESP_ERR_INVALID_ARG;
    }

    if (conf.sample_width == I2S_PARALLEL_WIDTH_24 ||
        conf.DataBufferArray == nullptr ||
        conf.IndividualBufferSize == 0 ||
        conf.IndividualBufferSize > DMA_DESCRIPTOR_BUFFER_MAX_SIZE_4B_ALIGNED ||
        (conf.IndividualBufferSize & 3) != 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (TxChannel != nullptr)
    {
        return ESP_ERR_INVALID_STATE;
    }

    periph_module_enable (PERIPH_LCD_CAM_MODULE);
    periph_module_reset (PERIPH_LCD_CAM_MODULE);

    lcd_cam_dev_t *dev = LCD_LL_GET_HW (0);
    lcd_ll_enable_clock (dev, true);
    lcd_ll_select_clk_src (dev, LCD_CLK_SRC_PLL160M);
    lcd_ll_reset (dev);
    lcd_ll_fifo_reset (dev);
    lcd_ll_set_data_width (dev, get_bus_width ());
    lcd_ll_set_pixel_clock_edge (dev, conf.invert_clk);
    lcd_ll_set_clock_idle_level (dev, false);
    lcd_ll_set_pixel_clock_prescale (dev, 1);
    SetClockValues ();

    lcd_ll_enable_rgb_mode (dev, false);
    lcd_ll_enable_output_always_on (dev, true);
    lcd_ll_enable_auto_next_frame (dev, false);
    lcd_ll_set_phase_cycles (dev, 0, 0, 1);

    for (int i = 0; i < get_bus_width (); ++i)
    {
        iomux_set_signal (conf.gpios_bus[i], LCD_DATA_OUT0_IDX + i);
    }
    if (conf.gpio_clk >= 0)
    {
        iomux_set_signal (static_cast<gpio_num_t> (conf.gpio_clk), LCD_PCLK_IDX);
    }

    memset (TransmitDmaEntries, 0, sizeof (TransmitDmaEntries));
    for (size_t i = 0; i < I2S_NumSendBuffers; ++i)
    {
        auto &entry = TransmitDmaEntries[i];
        entry.dw0.size = conf.IndividualBufferSize;
        entry.dw0.length = conf.IndividualBufferSize;
        entry.dw0.suc_eof = 1;
        entry.dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_CPU;
        entry.buffer = conf.DataBufferArray + i * conf.IndividualBufferSize;
        entry.next = &TransmitDmaEntries[ (i + 1) % I2S_NumSendBuffers];
    }

    gdma_channel_alloc_config_t channelConfig{};
    channelConfig.direction = GDMA_CHANNEL_DIRECTION_TX;
    esp_err_t err = gdma_new_channel (&channelConfig, &TxChannel);
    if (err != ESP_OK)
    {
        return err;
    }

    gdma_trigger_t trigger = GDMA_MAKE_TRIGGER (GDMA_TRIG_PERIPH_LCD, 0);
    err = gdma_connect (TxChannel, trigger);
    if (err == ESP_OK)
    {
        TxChannelConnected = true;
        gdma_strategy_config_t strategy{};
        strategy.owner_check = true;
        strategy.auto_update_desc = true;
        err = gdma_apply_strategy (TxChannel, &strategy);
    }

    if (err == ESP_OK && conf.irq_hndlr != nullptr)
    {
        gdma_tx_event_callbacks_t callbacks{};
        callbacks.on_trans_eof = OnTransferEof;
        err = gdma_register_tx_event_callbacks (TxChannel, &callbacks, nullptr);
    }

    if (err != ESP_OK)
    {
        if (TxChannelConnected)
        {
            gdma_disconnect (TxChannel);
            TxChannelConnected = false;
        }
        gdma_del_channel (TxChannel);
        TxChannel = nullptr;
        return err;
    }

    TxConfig = conf;
    return ESP_OK;
}

//----------------------------------------------------------------------------
void esp_i2s_parallel::SetClockValues ()
{
    double divisor = static_cast<double> (I2S_PARALLEL_CLOCK_HZ) /
                     static_cast<double> (conf.sample_rate);
    uint32_t integer = static_cast<uint32_t> (divisor);
    uint32_t numerator = static_cast<uint32_t> ( (divisor - integer) * 64.0);

    lcd_ll_set_group_clock_coeff (LCD_LL_GET_HW (0), integer, 64, numerator);
    ClockTimeNS = 1000000000.0 / conf.sample_rate;
}

//----------------------------------------------------------------------------
esp_err_t esp_i2s_parallel::StartDma ()
{
    if (TxChannel == nullptr || !TxChannelConnected)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (TxStarted)
    {
        esp_err_t err = gdma_stop (TxChannel);
        if (err != ESP_OK)
        {
            return err;
        }
        TxStarted = false;
    }

    esp_err_t err = gdma_start (TxChannel, reinterpret_cast<intptr_t> (&TransmitDmaEntries[0]));

    if (err != ESP_OK)
    {
        return err;
    }

    TxStarted = true;
    return ESP_OK;
} // StartDma

//----------------------------------------------------------------------------
void esp_i2s_parallel::dma_reset ()
{
    if (TxChannel != nullptr)
    {
        gdma_reset (TxChannel);
    }
}

//----------------------------------------------------------------------------
void esp_i2s_parallel::fifo_reset ()
{
    lcd_ll_fifo_reset (LCD_LL_GET_HW (0));
}

//----------------------------------------------------------------------------
void esp_i2s_parallel::dev_reset ()
{
    lcd_ll_reset (LCD_LL_GET_HW (0));
    fifo_reset ();
    dma_reset ();
}

//----------------------------------------------------------------------------
int esp_i2s_parallel::get_memory_width ()
{
    i2s_parallel_sample_width_t width = conf.sample_width;
    switch (width)
    {
        case I2S_PARALLEL_WIDTH_8:
        {
            // IS21 supports space saving single byte 8 bit parallel access
            if (conf.port == I2S_NUM_1)
            {
                return 1;
            }
        }
        case I2S_PARALLEL_WIDTH_16:
        {
            return 2;
        }
        case I2S_PARALLEL_WIDTH_24:
        {
            return 4;
        }
        default:
        {
            return -ESP_ERR_INVALID_ARG;
        }
    } // switch (width)
} // get_memory_width

//----------------------------------------------------------------------------
int esp_i2s_parallel::get_bus_width ()
{
    switch (conf.sample_width)
    {
    case I2S_PARALLEL_WIDTH_8:
        return 8;
    case I2S_PARALLEL_WIDTH_16:
        return 16;
    case I2S_PARALLEL_WIDTH_24:
        return 24;
    default:
        return -ESP_ERR_INVALID_ARG;
    }
} // get_bus_width

//----------------------------------------------------------------------------
void esp_i2s_parallel::iomux_set_signal (gpio_num_t gpio, int signal)
{
    if (gpio < 0)
    {
        return;
    }
    PIN_FUNC_SELECT (GPIO_PIN_MUX_REG[gpio], PIN_FUNC_GPIO);
    gpio_set_direction (gpio, gpio_mode_t::GPIO_MODE_OUTPUT);
    gpio_matrix_out (gpio, signal, false, false);
} // iomux_set_signal

#endif // SOC_GDMA_SUPPORTED

