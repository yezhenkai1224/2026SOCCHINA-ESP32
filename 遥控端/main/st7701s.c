#include "st7701s.h"

static spi_device_handle_t spi;

void spi_9bit_init(void)
{
    spi_bus_config_t spibuscfg = {
        .sclk_io_num = 48,
        .mosi_io_num = 47,
        .miso_io_num = -1,
        .quadhd_io_num = -1,
        .quadwp_io_num = -1,
        .flags = SPICOMMON_BUSFLAG_MASTER,
        .max_transfer_sz = 4096,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &spibuscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .clock_speed_hz = 80 * 1000 * 1000,
        .command_bits = 1,
        .mode = 0,
        .spics_io_num = 39,
        .queue_size = 1,
        .flags = SPI_DEVICE_3WIRE | SPI_DEVICE_HALFDUPLEX,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &devcfg, &spi));
}

// void spi_writecmd(uint8_t cmd)
// {
//     int ret = 0;
//     spi_transaction_t spi_tran = {
//         .cmd = 0,
//         .length = 8,
//         .tx_buffer = &cmd,
//     };
//     memset(&spi_tran, 0, sizeof(spi_tran));
//     ret = spi_device_polling_transmit(spi, &spi_tran);
//     assert(ret == ESP_OK);
// }

// void spi_writedata(uint8_t data)
// {
//     int ret = 0;
//     spi_transaction_t spi_tran = {
//         .cmd = 1,
//         .length = 8,
//         .tx_buffer = &data,
//     };
//     memset(&spi_tran, 0, sizeof(spi_tran));
//     ret = spi_device_polling_transmit(spi, &spi_tran);
//     assert(ret == ESP_OK);
// }

void spi_writecmd(uint8_t cmd)
{
    int ret = 0;
    spi_transaction_t spi_tran = {};
   
    memset(&spi_tran, 0, sizeof(spi_tran));
    spi_tran.cmd = 0;
    spi_tran.length = 8;
    spi_tran.tx_buffer = &cmd;
    ret = spi_device_polling_transmit(spi, &spi_tran);
    assert(ret == ESP_OK);
}

void spi_writedata(uint8_t data)
{
    int ret = 0;
    spi_transaction_t spi_tran = {};
   
    memset(&spi_tran, 0, sizeof(spi_tran));
    spi_tran.cmd = 1;
    spi_tran.length = 8;
    spi_tran.tx_buffer = &data;
    ret = spi_device_polling_transmit(spi, &spi_tran);
    assert(ret == ESP_OK);
}


void st7701s_init(void)
{
    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x13);
    spi_writecmd(0xEF);
    spi_writedata(0x08);
    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x10);
    spi_writecmd(0xC0);
    spi_writedata(0x3B);
    spi_writedata(0x00);
    spi_writecmd(0xC1);
    spi_writedata(0x0D);
    spi_writedata(0x02);
    spi_writecmd(0xC2);
    spi_writedata(0x21);
    spi_writedata(0x08);
    spi_writecmd(0xCD);
    spi_writedata(0x08); // 18-bit/pixel: MDT=0:D[21:16]=R,D[13:8]=G,D[5:0]=B(CDH=00) ;
                         //               MDT=1:D[17:12]=R,D[11:6]=G,D[5:0]=B(CDH=08) ;
    spi_writecmd(0xB0);
    spi_writedata(0x00);
    spi_writedata(0x11);
    spi_writedata(0x18);
    spi_writedata(0x0E);
    spi_writedata(0x11);
    spi_writedata(0x06);
    spi_writedata(0x07);
    spi_writedata(0x08);
    spi_writedata(0x07);
    spi_writedata(0x22);
    spi_writedata(0x04);
    spi_writedata(0x12);
    spi_writedata(0x0F);
    spi_writedata(0xAA);
    spi_writedata(0x31);
    spi_writedata(0x18);
    spi_writecmd(0xB1);
    spi_writedata(0x00);
    spi_writedata(0x11);
    spi_writedata(0x19);
    spi_writedata(0x0E);
    spi_writedata(0x12);
    spi_writedata(0x07);
    spi_writedata(0x08);
    spi_writedata(0x08);
    spi_writedata(0x08);
    spi_writedata(0x22);
    spi_writedata(0x04);
    spi_writedata(0x11);
    spi_writedata(0x11);
    spi_writedata(0xA9);
    spi_writedata(0x32);
    spi_writedata(0x18);
    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x11);
    spi_writecmd(0xB0);
    spi_writedata(0x60);
    spi_writecmd(0xB1);
    spi_writedata(0x30);
    spi_writecmd(0xB2);
    spi_writedata(0x87);
    spi_writecmd(0xB3);
    spi_writedata(0x80);
    spi_writecmd(0xB5);
    spi_writedata(0x49);
    spi_writecmd(0xB7);
    spi_writedata(0x85);
    spi_writecmd(0xB8);
    spi_writedata(0x21);
    spi_writecmd(0xC1);
    spi_writedata(0x78);
    spi_writecmd(0xC2);
    spi_writedata(0x78);
    vTaskDelay(20 / portTICK_PERIOD_MS);
    spi_writecmd(0xE0);
    spi_writedata(0x00);
    spi_writedata(0x1B);
    spi_writedata(0x02);
    spi_writecmd(0xE1);
    spi_writedata(0x08);
    spi_writedata(0xA0);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x07);
    spi_writedata(0xA0);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x44);
    spi_writedata(0x44);
    spi_writecmd(0xE2);
    spi_writedata(0x11);
    spi_writedata(0x11);
    spi_writedata(0x44);
    spi_writedata(0x44);
    spi_writedata(0xED);
    spi_writedata(0xA0);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0xEC);
    spi_writedata(0xA0);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writecmd(0xE3);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x11);
    spi_writedata(0x11);
    spi_writecmd(0xE4);
    spi_writedata(0x44);
    spi_writedata(0x44);
    spi_writecmd(0xE5);
    spi_writedata(0x0A);
    spi_writedata(0xE9);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writedata(0x0C);
    spi_writedata(0xEB);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writedata(0x0E);
    spi_writedata(0xED);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writedata(0x10);
    spi_writedata(0xEF);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writecmd(0xE6);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x11);
    spi_writedata(0x11);
    spi_writecmd(0xE7);
    spi_writedata(0x44);
    spi_writedata(0x44);
    spi_writecmd(0xE8);
    spi_writedata(0x09);
    spi_writedata(0xE8);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writedata(0x0B);
    spi_writedata(0xEA);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writedata(0x0D);
    spi_writedata(0xEC);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writedata(0x0F);
    spi_writedata(0xEE);
    spi_writedata(0xD8);
    spi_writedata(0xA0);
    spi_writecmd(0xEB);
    spi_writedata(0x02);
    spi_writedata(0x00);
    spi_writedata(0xE4);
    spi_writedata(0xE4);
    spi_writedata(0x88);
    spi_writedata(0x00);
    spi_writedata(0x40);
    spi_writecmd(0xEC);
    spi_writedata(0x3C);
    spi_writedata(0x00);
    spi_writecmd(0xED);
    spi_writedata(0xAB);
    spi_writedata(0x89);
    spi_writedata(0x76);
    spi_writedata(0x54);
    spi_writedata(0x02);
    spi_writedata(0xFF);
    spi_writedata(0xFF);
    spi_writedata(0xFF);
    spi_writedata(0xFF);
    spi_writedata(0xFF);
    spi_writedata(0xFF);
    spi_writedata(0x20);
    spi_writedata(0x45);
    spi_writedata(0x67);
    spi_writedata(0x98);
    spi_writedata(0xBA);
    spi_writecmd(0xEF);
    spi_writedata(0x10);
    spi_writedata(0x0D);
    spi_writedata(0x04);
    spi_writedata(0x08);
    spi_writedata(0x3F);
    spi_writedata(0x1F);
    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writecmd(0x3A);
    spi_writedata(0x66); // 55/50=16bit(RGB565);66=18bit(RGB666);77=24bit(RGB888)

    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x13);
    spi_writecmd(0xE8);
    spi_writedata(0x00);
    spi_writedata(0x0E);
    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writecmd(0x11);
    vTaskDelay(120 / portTICK_PERIOD_MS);
    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x13);
    spi_writecmd(0xE8);
    spi_writedata(0x00);
    spi_writedata(0x0C);
    vTaskDelay(10 / portTICK_PERIOD_MS);
    spi_writecmd(0xE8);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writecmd(0xFF);
    spi_writedata(0x77);
    spi_writedata(0x01);
    spi_writedata(0x00);
    spi_writedata(0x00);
    spi_writedata(0x00);

    spi_writecmd(0x35);
    spi_writedata(0x00); // TE ON

    spi_writecmd(0x36);
    spi_writedata(0x08); // FW:00  BW:10

    spi_writecmd(0x21);

    ///////////////BIST////////////////
    // spi_writecmd(0xFF);
    // spi_writedata(0x77);
    // spi_writedata(0x01);
    // spi_writedata(0x00);
    // spi_writedata(0x00);
    // spi_writedata(0x12);
    // spi_writecmd(0xD1);
    // spi_writedata(0x81);
    // spi_writecmd(0xD2);
    // spi_writedata(0x06);

    spi_writecmd(0x11);
    vTaskDelay(120 / portTICK_PERIOD_MS);

    spi_writecmd(0x29);
    vTaskDelay(120 / portTICK_PERIOD_MS);
}