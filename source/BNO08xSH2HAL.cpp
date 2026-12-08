/**
 * @file BNO08xSH2HAL.cpp
 * @author Myles Parfeniuk
 */

#include "BNO08xSH2HAL.hpp"
#include "BNO08x.hpp"

#include <cstring>

BNO08x* BNO08xSH2HAL::imu;
alignas(4) uint8_t BNO08xSH2HAL::rx_stash[SH2_HAL_MAX_TRANSFER_IN];
volatile uint16_t BNO08xSH2HAL::rx_stash_len = 0U;
uint32_t BNO08xSH2HAL::rx_stash_t_us = 0UL;

/**
 * @brief Sets the BNO08x driver object to be used with sh2 HAL lib callbacks.
 *
 * @param hal_imu Pointer to BNO08x driver object to be used with sh2 HAL lib callbacks.
 *
 * @return void, nothing to return
 */
void BNO08xSH2HAL::set_hal_imu(BNO08x* hal_imu)
{
    imu = hal_imu;
}

/**
 * @brief Opens SPI instance by waiting for interrupt.
 *
 * @return Always returns 0.
 */
int BNO08xSH2HAL::spi_open(sh2_Hal_t* self)
{
    spi_wait_for_int();

    return 0;
}

/**
 * @brief Closes SPI instance (nothing to do here, but required by sh2 HAL lib for cases where other
 * communication protocols are used.)
 *
 * @return void, nothing to return
 */
void BNO08xSH2HAL::spi_close(sh2_Hal_t* self)
{
    // do nothing
}

/**
 * @brief SPI rx callback for sh2 HAL lib.
 *
 * @param self sh2 HAL lib object being used with BNO08x driver instance.
 * @param pBuffer Buffer to store received packet.
 * @param len Length of bytes to read.
 * @param t_us Pointer to receive packet timestamp in microseconds.
 *
 * @return Size of received packet in bytes, 0 on failure.
 */
int BNO08xSH2HAL::spi_read(sh2_Hal_t* self, uint8_t* pBuffer, unsigned len, uint32_t* t_us)
{
    uint16_t packet_sz = 0;

    // deliver a packet received during the last write first (see spi_write())
    if (rx_stash_len != 0U)
    {
        packet_sz = rx_stash_len;
        if (packet_sz > len)
        {
            rx_stash_len = 0U;
            return 0;
        }
        memcpy(pBuffer, rx_stash, packet_sz);
        if (t_us != nullptr)
            *t_us = rx_stash_t_us;
        rx_stash_len = 0U;
        return packet_sz;
    }

    // hint never asserted, fail transaction
    if (!spi_wait_for_int())
        return 0;

    if (t_us != nullptr)
    {
        uint32_t ts = imu->last_hint_ts_us;
        *t_us = (ts != 0U) ? ts : get_time_us(self);
    }

    // assert chip select
    gpio_set_level(imu->imu_config.io_cs, 0);

    packet_sz = spi_read_sh2_packet_header(pBuffer);

    if ((packet_sz > len) || (packet_sz < 4U))
    {
        gpio_set_level(imu->imu_config.io_cs, 1);
        return 0;
    }

    packet_sz = spi_read_sh2_packet_body(pBuffer, packet_sz);

    // de-assert chip select
    gpio_set_level(imu->imu_config.io_cs, 1);

    return packet_sz;
}

/**
 * @brief SPI tx callback for sh2 HAL lib.
 *
 * If HINTN is currently idle HIGH and PS0/WAKE (imu_config.io_wake) is configured,
 * pulses PS0/WAKE active-LOW to wake a sleeping/idle BNO08x so it asserts HINTN.
 *
 * SPI is full duplex and SHTP uses it: if the BNO08x has a packet waiting, it clocks that packet
 * out while the host sends. The transfer is extended to the longer of the two packets and the
 * received packet is held for the next spi_read(), so neither side's packet is lost (a lost
 * command response would stall the waiting sh2 command and end in a hardware reset).
 *
 * @param self sh2 HAL lib object being used with BNO08x driver instance.
 * @param pBuffer Buffer containing data to write.
 * @param len Length in bytes to write.
 *
 * @return Size of sent data (len param), 0 if nothing was sent (sh2 HAL lib then services reads
 * and retries).
 */
int BNO08xSH2HAL::spi_write(sh2_Hal_t* self, uint8_t* pBuffer, unsigned len)
{
    // a packet from the last write has not been read yet: let the sh2 HAL lib read it first
    if (rx_stash_len != 0U)
        return 0;

    if ((len < 4U) || (len > SH2_HAL_MAX_TRANSFER_IN))
        return -1;

    // If BNO08x is idle/asleep (HINTN HIGH) and PS0/WAKE is wired, assert wake before waiting for HINTN
    if ((imu->imu_config.io_wake != GPIO_NUM_NC) && (gpio_get_level(imu->imu_config.io_int) != 0))
    {
        imu->pulse_wake();
    }

    // hint never asserted, fail transaction
    if (!spi_wait_for_int())
        return 0;

    const uint32_t t_us = get_time_us(self);
    esp_err_t tx_err = ESP_OK;
    uint16_t rx_sz = 0U;

    gpio_set_level(imu->imu_config.io_cs, 0); // assert chip select

    // send our packet while receiving whatever the BNO08x sends
    imu->spi_transaction.length = len * 8;
    imu->spi_transaction.rxlength = len * 8;
    imu->spi_transaction.tx_buffer = pBuffer;
    imu->spi_transaction.rx_buffer = rx_stash;
    imu->spi_transaction.flags = 0;
    tx_err = spi_device_polling_transmit(imu->spi_hdl, &imu->spi_transaction);

    if (tx_err == ESP_OK)
    {
        rx_sz = PARSE_PACKET_LENGTH(rx_stash) & ~0x8000U; // clear continuation bit

        // the BNO08x's packet is longer than ours: clock out the rest of it
        if ((rx_sz > len) && (rx_sz <= SH2_HAL_MAX_TRANSFER_IN))
        {
            imu->spi_transaction.length = (rx_sz - len) * 8;
            imu->spi_transaction.rxlength = (rx_sz - len) * 8;
            imu->spi_transaction.tx_buffer = NULL;
            imu->spi_transaction.rx_buffer = rx_stash + len;
            imu->spi_transaction.flags = 0;
            if (spi_device_polling_transmit(imu->spi_hdl, &imu->spi_transaction) != ESP_OK)
                rx_sz = 0U;
        }
    }

    gpio_set_level(imu->imu_config.io_cs, 1); // always de-assert chip select

    if (tx_err != ESP_OK)
        return 0;

    if ((rx_sz >= 4U) && (rx_sz <= SH2_HAL_MAX_TRANSFER_IN))
    {
        rx_stash_t_us = t_us;
        rx_stash_len = rx_sz;
        // wake sh2_HAL_service_task() in case no sh2 command is waiting to read it
        xEventGroupSetBits(imu->sync_ctx.evt_grp_task, BNO08xPrivateTypes::EVT_GRP_BNO08x_TASK_HINT_ASSRT_BIT);
    }

    return len;
}

/**
 * @brief Whether a packet received during a write is waiting for spi_read().
 *
 * @return True if a packet is waiting.
 */
bool BNO08xSH2HAL::rx_pending()
{
    return rx_stash_len != 0U;
}

/**
 * @brief Drops a packet received during a write that has not been read yet (on BNO08x reset).
 *
 * @return void, nothing to return
 */
void BNO08xSH2HAL::rx_discard()
{
    rx_stash_len = 0U;
}

/**
 * @brief Get time in microseconds callback for sh2 HAL lib.
 *
 * @param self sh2 HAL lib object being used with BNO08x driver instance.
 *
 * @return Time in microseconds (wrapping naturally at 32-bit boundary).
 */
uint32_t BNO08xSH2HAL::get_time_us(sh2_Hal_t* self)
{
    return static_cast<uint32_t>(esp_timer_get_time());
}

/**
 * @brief General event callback for sh2 HAL lib, used to notify tasks of reset.
 *
 * @param cookie User set input parameter as void pointer (unused), see sh2_Open().
 * @param pEvent Pointer to asynchronous event.
 *
 * @return void, nothing to return
 */
void BNO08xSH2HAL::hal_cb(void* cookie, sh2_AsyncEvent_t* pEvent)
{
    if (pEvent->eventId == SH2_RESET)
        xEventGroupSetBits(imu->sync_ctx.evt_grp_task, BNO08xPrivateTypes::EVT_GRP_BNO08x_TASK_RESET_OCCURRED);
}

/**
 * @brief Sensor event callback for sh2 HAL lib, sends received reports to data_proc_task().
 *
 * @param cookie User set input parameter as void pointer (unused), see sh2_Open().
 * @param event Pointer to sensor event.
 *
 * @return void, nothing to return
 */
void BNO08xSH2HAL::sensor_event_cb(void* cookie, sh2_SensorEvent_t* event)
{
    xQueueSend(imu->queue_rx_sensor_event, event, 0);
}

/**
 * @brief Hardware reset callback for sh2 HAL lib, toggle RST gpio.
 *
 * @return void, nothing to return
 */
void BNO08xSH2HAL::hardware_reset()
{
    imu->toggle_reset();
}

/**
 * @brief SPI wait for HINT sh2 HAL lib callback.
 *
 * @return True if interrupt was detected before timeout.
 */
bool BNO08xSH2HAL::spi_wait_for_int()
{
    if (imu->wait_for_hint() != ESP_OK)
    {
        hardware_reset();
        return false;
    }

    return true;
}

/**
 * @brief SPI rx packet header (invoked from SPI rx callback.)
 *
 * @param pBuffer Buffer to store received header.
 *
 * @return Packet size (should always be 4), 0 on failure.
 */
uint16_t BNO08xSH2HAL::spi_read_sh2_packet_header(uint8_t* pBuffer)
{
    uint8_t dummy_header_tx[4] = {0};
    uint16_t packet_sz = 0;

    // setup transaction to receive first 4 bytes (packet header)
    imu->spi_transaction.rx_buffer = pBuffer;
    imu->spi_transaction.tx_buffer = dummy_header_tx;
    imu->spi_transaction.length = 4 * 8;
    imu->spi_transaction.rxlength = 4 * 8;
    imu->spi_transaction.flags = 0;

    if (spi_device_polling_transmit(imu->spi_hdl, &imu->spi_transaction) != ESP_OK)
        return 0;

    packet_sz = PARSE_PACKET_LENGTH(pBuffer);

    // clear continuation/batch bit
    packet_sz &= ~0x8000U;

    return packet_sz;
}

/**
 * @brief SPI rx packet body (invoked from SPI rx callback.)
 *
 * @param pBuffer Buffer to store received packet body (header occupies bytes 0..3).
 * @param packet_sz Total SHTP packet size including the 4-byte header.
 *
 * @return Total packet size (including 4-byte header), 0 on failure.
 */
int BNO08xSH2HAL::spi_read_sh2_packet_body(uint8_t* pBuffer, uint16_t packet_sz)
{
    if (packet_sz <= 4U)
        return packet_sz;

    uint16_t body_sz = packet_sz - 4U;

    imu->spi_transaction.rx_buffer = pBuffer + 4;
    imu->spi_transaction.tx_buffer = NULL;
    imu->spi_transaction.length = body_sz * 8;
    imu->spi_transaction.rxlength = body_sz * 8;
    imu->spi_transaction.flags = 0;

    if (spi_device_polling_transmit(imu->spi_hdl, &imu->spi_transaction) != ESP_OK)
        return 0;
    else
        return packet_sz;
}
