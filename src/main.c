#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2c.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_check.h"

#define NODE_ID 1

#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_SCL_IO 22
#define I2C_MASTER_SDA_IO 21
#define I2C_MASTER_FREQ_HZ 100000
#define I2C_MASTER_TX_BUF_DISABLE 0
#define I2C_MASTER_RX_BUF_DISABLE 0

#define TMP117_ADDR 0x48
#define TMP117_TEMP_REG 0x00

#define PIN_NUM_MISO 19
#define PIN_NUM_MOSI 23
#define PIN_NUM_CLK 18
#define PIN_NUM_CS 5
#define PIN_NUM_GDO0 4

#define SPI_HOST_USED VSPI_HOST

static const char *TAG = "NODE";

#define CC1101_IOCFG2   0x00
#define CC1101_IOCFG1   0x01
#define CC1101_IOCFG0   0x02
#define CC1101_FIFOTHR  0x03
#define CC1101_SYNC1    0x04
#define CC1101_SYNC0    0x05
#define CC1101_PKTLEN   0x06
#define CC1101_PKTCTRL1 0x07
#define CC1101_PKTCTRL0 0x08
#define CC1101_ADDR     0x09
#define CC1101_CHANNR   0x0A
#define CC1101_FSCTRL1  0x0B
#define CC1101_FSCTRL0  0x0C
#define CC1101_FREQ2    0x0D
#define CC1101_FREQ1    0x0E
#define CC1101_FREQ0    0x0F
#define CC1101_MDMCFG4  0x10
#define CC1101_MDMCFG3  0x11
#define CC1101_MDMCFG2  0x12
#define CC1101_MDMCFG1  0x13
#define CC1101_MDMCFG0  0x14
#define CC1101_DEVIATN  0x15
#define CC1101_MCSM2    0x16
#define CC1101_MCSM1    0x17
#define CC1101_MCSM0    0x18
#define CC1101_FOCCFG   0x19
#define CC1101_BSCFG    0x1A
#define CC1101_AGCCTRL2 0x1B
#define CC1101_AGCCTRL1 0x1C
#define CC1101_AGCCTRL0 0x1D
#define CC1101_WOREVT1  0x1E
#define CC1101_WOREVT0  0x1F
#define CC1101_WORCTRL  0x20
#define CC1101_FREND1   0x21
#define CC1101_FREND0   0x22
#define CC1101_FSCAL3   0x23
#define CC1101_FSCAL2   0x24
#define CC1101_FSCAL1   0x25
#define CC1101_FSCAL0   0x26
#define CC1101_TEST2    0x2C
#define CC1101_TEST1    0x2D
#define CC1101_TEST0    0x2E

#define CC1101_SRES     0x30
#define CC1101_SFSTXON  0x31
#define CC1101_SXOFF    0x32
#define CC1101_SCAL     0x33
#define CC1101_SRX      0x34
#define CC1101_STX      0x35
#define CC1101_SIDLE    0x36
#define CC1101_SFRX     0x3A
#define CC1101_SFTX     0x3B

#define CC1101_TXFIFO   0x3F
#define CC1101_RXFIFO   0x3F

#define CC1101_RXBYTES  0x3B

typedef struct __attribute__((packed)) {
    uint8_t node_id;
    int16_t temp_c_x100;
    uint32_t timestamp_s;
} greenhouse_frame_t;

static spi_device_handle_t cc1101_dev;

static esp_err_t i2c_master_init(void){

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    
    ESP_RETURN_ON_ERROR(i2c_param_config(I2C_MASTER_NUM, &conf), TAG, "i2c_param_config failed");
    ESP_RETURN_ON_ERROR(i2c_driver_install(I2C_MASTER_NUM, conf.mode, I2C_MASTER_RX_BUF_DISABLE, I2C_MASTER_TX_BUF_DISABLE, 0), TAG, "i2c_driver_install failed");

    return ESP_OK;
}

static esp_err_t tmp117_read_reg(uint8_t reg, uint16_t *out){

    uint8_t data[2];
    esp_err_t err = i2c_master_write_read_device(I2C_MASTER_NUM, TMP117_ADDR, &reg, 1, data, 2, pdMS_TO_TICKS(1000));
    if(err != ESP_OK)
        return err;

    *out = (data[0] << 8) | data[1];
    return ESP_OK;
}

static float tmp117_read_temperature_c(void){

    uint16_t raw;
    esp_err_t err = tmp117_read_reg(TMP117_TEMP_REG, &raw);
    if(err != ESP_OK){
        ESP_LOGE(TAG, "Failed to read TMP117 temperature register: %s", esp_err_to_name(err));
        return NAN;
    }

    int16_t sraw = (int16_t)raw;
    return sraw * 0.0078125f;
}

static esp_err_t cc1101_spi_init(void)
{
    esp_err_t ret;
    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_NUM_MISO,
        .mosi_io_num = PIN_NUM_MOSI,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 128
    };

    ret = spi_bus_initialize(SPI_HOST_USED, &buscfg, SPI_DMA_CH_AUTO);

    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Failed to initialize SPI bus: %s", esp_err_to_name(ret));
        return ret;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 4000000,
        .mode = 0,
        .spics_io_num = PIN_NUM_CS,
        .queue_size = 3,
        .flags =0
    };
    
    ret = spi_bus_add_device(SPI_HOST_USED, &devcfg, &cc1101_dev);

    if(ret != ESP_OK){
        ESP_LOGE(TAG, "spi_bus_add_device failed");
        return ret;
    }

    return ESP_OK;

}

static void cc1101_strobe(uint8_t cmd){
    spi_transaction_t t;

    memset(&t, 0, sizeof(t));
    t.length = 8;
    t.tx_buffer = &cmd;

    esp_err_t ret = spi_device_transmit(cc1101_dev, &t);
    if(ret != ESP_OK){
        ESP_LOGE(TAG, "CC11-1 strobe failed");
    }

}

static void cc1101_write_reg(uint8_t addr, uint8_t value){
    uint8_t tx[2] = {addr, value};
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = 16;
    t.tx_buffer = tx;
    
    esp_err_t ret = spi_device_transmit(cc1101_dev, &t);

    if(ret != ESP_OK){
        ESP_LOGE(TAG, "CC1101 writeREG failed addr: 0x%02X failed, err: %s", addr, esp_err_to_name(ret));
    }

}


static void cc1101_write_burst(uint8_t addr, const uint8_t *data, size_t len)
{
    uint8_t buf[64];

    if(len + 1 > sizeof(buf)){
        ESP_LOGE(TAG, "CC1101 write burst too long: %d", len);
        return;
    }
    buf[0] = addr | 0x40;
    memcpy(&buf[1], data, len);

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = (len + 1) * 8;
    t.tx_buffer = buf;

    esp_err_t ret = spi_device_transmit(cc1101_dev, &t);
    if(ret != ESP_OK){
        ESP_LOGE(TAG, "CC1101 writeBURST failed addr: 0x%02X", addr);
    }

}

typedef struct {
    uint8_t addr;
    uint8_t value;
}cc1101_reg_pair_t;


static const cc1101_reg_pair_t cc1101_config[] = {
    {CC1101_IOCFG2, 0x06},
    {CC1101_IOCFG0, 0X06},
    {CC1101_FIFOTHR, 0x47},
    {CC1101_PKTLEN, 0x3F},
    {CC1101_PKTCTRL1, 0x04},
    {CC1101_PKTCTRL0, 0x05},
    {CC1101_FSCTRL1, 0x06},
    {CC1101_FSCTRL0, 0x00},
    {CC1101_FREQ2, 0x10},
    {CC1101_FREQ1, 0xA7},
    {CC1101_FREQ0, 0x62},
    {CC1101_MDMCFG4, 0xCA},
    {CC1101_MDMCFG3, 0x83},
    {CC1101_MDMCFG2, 0x13},
    {CC1101_MDMCFG1, 0x22},
    {CC1101_MDMCFG0, 0xF8},
    {CC1101_DEVIATN, 0x35},
    {CC1101_MCSM0, 0x18},
    {CC1101_FOCCFG, 0x16},
    {CC1101_BSCFG, 0x6C},
    {CC1101_AGCCTRL2, 0x03},
    {CC1101_AGCCTRL1, 0x40},
    {CC1101_AGCCTRL0, 0x91},
    {CC1101_WORCTRL, 0xFB},
    {CC1101_FREND1, 0x56},
    {CC1101_FREND0, 0x10},
    {CC1101_FSCAL3, 0xE9},
    {CC1101_FSCAL2, 0x2A},
    {CC1101_FSCAL1, 0x00},
    {CC1101_FSCAL0, 0x1F},
    {CC1101_TEST2, 0x81},
    {CC1101_TEST1, 0x35},
    {CC1101_TEST0, 0x09},
};

static void cc1101_init(void){
    ESP_ERROR_CHECK(cc1101_spi_init());

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_NUM_GDO0),
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    gpio_config(&io_conf);

    vTaskDelay(pdMS_TO_TICKS(10));
    cc1101_strobe(CC1101_SRES);
    vTaskDelay(pdMS_TO_TICKS(5));

    for(size_t i = 0; i < sizeof(cc1101_config)/sizeof(cc1101_reg_pair_t); i++){
        cc1101_write_reg(cc1101_config[i].addr, cc1101_config[i].value);
    }


    cc1101_strobe(CC1101_SFRX);
    cc1101_strobe(CC1101_SFTX);
}

static void cc1101_send_frame(const greenhouse_frame_t *frame){
    
    uint8_t payload[64];
    uint8_t payload_len = sizeof(greenhouse_frame_t);

    memcpy(payload, frame, payload_len);

    uint8_t txbuf[64+1];
    txbuf[0] = payload_len;
    memcpy(&txbuf[1], payload, payload_len);

    cc1101_strobe(CC1101_SIDLE);
    cc1101_strobe(CC1101_SFTX);

    cc1101_write_burst(CC1101_TXFIFO, txbuf, payload_len + 1);

    cc1101_strobe(CC1101_STX);

    ESP_LOGI(TAG, "Frame sent: NodeID=%u Temp=%.2fC Timestamp=%u",
             frame->node_id,
             frame->temp_c_x100 / 100.0f,
             frame->timestamp_s);
}


void app_main() {

    esp_err_t err = i2c_master_init();
    if(err != ESP_OK){
        ESP_LOGE(TAG, "I2C master initialization failed: %s", esp_err_to_name(err));
        return;
    }

    cc1101_init();

    while(1){
        float temp_c = tmp117_read_temperature_c();
        if(isnan(temp_c)){
            ESP_LOGE(TAG, "Failed to read temperature");
        } else {
            greenhouse_frame_t frame;
            frame.node_id = NODE_ID;
            frame.temp_c_x100 = (int16_t)(temp_c * 100.0f);
            frame.timestamp_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);

            cc1101_send_frame(&frame);
        }

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

/*
static uint8_t cc1101_read_status(uint8_t addr){
    uint8_t tx[2] = {addr | 0xC0, 0x00};
    uint8_t rx[2] = {0};
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = 16;
    t.tx_buffer = tx;
    t.rx_buffer = rx;

    esp_err_t ret = spi_device_transmit(cc1101_dev, &t);
    if(ret != ESP_OK){
        ESP_LOGE(TAG, "CC1101 readSTATUS failed addr: 0x%02X", addr);
        return 0;
    }

    return rx[1];
}

static void cc1101_read_burst(uint8_t addr, uint8_t *data, size_t len)
{
    if(len == 0) return;

    uint8_t tx[1] = { (uint8_t)(addr | 0xC0)};
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = len * 8 + 8;
    uint8_t dummy_tx[64] = {0};
    uint8_t rx[64] = {0};
    
    if(len + 1 > sizeof(rx)){
        ESP_LOGE(TAG, "CC1101 read burst too long: %d", len);
        return;
    }

    dummy_tx[0] = tx[0];
    t.tx_buffer = dummy_tx;
    t.rx_buffer = rx;

    esp_err_t ret = spi_device_transmit(cc1101_dev, &t);
    if(ret != ESP_OK){
        ESP_LOGE(TAG, "CC1101 readBURST failed addr: 0x%02X", addr);
        return;
    }

    memcpy(data, &rx[1], len);

}

*/