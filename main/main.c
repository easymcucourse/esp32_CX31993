/*
 * CX31993 UAC2 host playback test for ESP32-S3.
 *
 * This app is intentionally small: it waits for the CX31993 HIFI DAC,
 * applies the control sequence observed from the Windows/USBPcap capture,
 * then streams a continuous sine wave to EP 0x01 OUT.
 */

#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb/usb_host.h"
#include "usb/uac2_desc.h"
#include "usb/uac2_host.h"

#define CX31993_VID                 0x06CB
#define CX31993_PID                 0x1594

#define HOST_TASK_STACK_SIZE        4096
#define DRIVER_TASK_STACK_SIZE      6144
#define DEVICE_TASK_STACK_SIZE      8192
#define HOST_TASK_PRIORITY          21
#define DRIVER_TASK_PRIORITY        20

/*
 * CX31993 alt3 is what Windows chose for 48 kHz 32-bit slot playback, but its
 * MPS=768 exceeds the ESP32-S3 full-speed periodic OUT limit of 600 bytes.
 * Use alt2 instead: 24-bit stereo, MPS=576, which fits and allows 96 kHz.
 */
#define PLAYBACK_SAMPLE_RATE        96000
#define PLAYBACK_CHANNELS           2
#define PLAYBACK_BIT_RESOLUTION     24
#define PLAYBACK_TONE_HZ            997.0f
#define PLAYBACK_AMPLITUDE          0.18f
#define CHUNK_FRAMES                96

#define CX31993_WINDOWS_50PCT_DB256 ((int16_t)0xF580)  /* -10.5 dB from capture */

static const char *TAG = "cx31993_player";

typedef struct {
    uint8_t addr;
    uint8_t iface_num;
    volatile bool dev_connected;
    TaskHandle_t device_task_hdl;
    _Atomic bool disconnect_seen;
} app_state_t;

static app_state_t s_app;

static void fill_sine_24_stereo(uint8_t *dst, size_t frames, float *phase)
{
    const float phase_inc = 2.0f * (float)M_PI * PLAYBACK_TONE_HZ /
                            (float)PLAYBACK_SAMPLE_RATE;

    for (size_t i = 0; i < frames; i++) {
        const float sample_f = sinf(*phase) * PLAYBACK_AMPLITUDE;
        const int32_t sample = (int32_t)(sample_f * 8388607.0f);

        dst[0] = (uint8_t)(sample & 0xFF);
        dst[1] = (uint8_t)((sample >> 8) & 0xFF);
        dst[2] = (uint8_t)((sample >> 16) & 0xFF);
        dst[3] = dst[0];
        dst[4] = dst[1];
        dst[5] = dst[2];
        dst += 6;

        *phase += phase_inc;
        if (*phase >= 2.0f * (float)M_PI) {
            *phase -= 2.0f * (float)M_PI;
        }
    }
}

static bool is_cx31993(uac2_host_device_handle_t dev)
{
    uac2_device_info_t info;
    if (uac2_host_device_get_info(dev, &info) != ESP_OK) {
        return false;
    }

    ESP_LOGI(TAG, "USB audio device: VID=0x%04X PID=0x%04X manufacturer='%s' product='%s'",
             info.vid, info.pid, info.manufacturer, info.product);
    ESP_LOGI(TAG, "UAC version bcdADC=0x%04X, AC iface=%d",
             info.bcdADC, info.ac_iface_num);

    for (int i = 0; i < info.num_clock_sources; i++) {
        ESP_LOGI(TAG, "ClockSource[%d]: id=%d attr=0x%02X ctrl=0x%02X",
                 i, info.clock_sources[i].clock_id,
                 info.clock_sources[i].attributes,
                 info.clock_sources[i].controls);
    }

    for (int i = 0; i < info.num_feature_units; i++) {
        ESP_LOGI(TAG, "FeatureUnit[%d]: id=%d src=%d channels=%d mute_map=0x%08" PRIX32
                 " volume_map=0x%08" PRIX32,
                 i, info.feature_units[i].unit_id,
                 info.feature_units[i].source_id,
                 info.feature_units[i].nr_channels,
                 info.feature_units[i].mute_ch_map,
                 info.feature_units[i].volume_ch_map);
    }

    for (int i = 0; i < info.num_as_ifaces; i++) {
        const uac2_as_iface_t *as = &info.as_ifaces[i];
        ESP_LOGI(TAG, "AS[%d]: iface=%d alt=%d link=%d ch=%d subslot=%d bit=%d ep=0x%02X mps=%d fb=0x%02X",
                 i, as->interface_num, as->alt_setting, as->terminal_link,
                 as->nr_channels, as->sub_slot_size, as->bit_resolution,
                 as->ep_addr, as->ep_max_packet_size, as->fb_ep_addr);
    }

    return info.vid == CX31993_VID && info.pid == CX31993_PID;
}

static void device_event_cb(uac2_host_device_handle_t dev,
                            const uac2_host_device_event_t event,
                            void *arg)
{
    (void)dev;
    app_state_t *app = (app_state_t *)arg;

    switch (event) {
    case UAC2_HOST_DEVICE_EVENT_DISCONNECTED:
        atomic_store(&app->disconnect_seen, true);
        ESP_LOGW(TAG, "CX31993 disconnected");
        break;
    case UAC2_HOST_DEVICE_EVENT_TRANSFER_ERROR:
        ESP_LOGW(TAG, "Isochronous transfer error");
        break;
    case UAC2_HOST_DEVICE_EVENT_STREAM_ERROR:
        ESP_LOGE(TAG, "Stream stopped after repeated transfer errors");
        atomic_store(&app->disconnect_seen, true);
        break;
    default:
        break;
    }
}

static void apply_cx31993_controls(uac2_host_device_handle_t dev)
{
    esp_err_t err;

    err = uac2_host_device_set_mute(dev, 0, false);
    ESP_LOGI(TAG, "Mute master OFF: %s", esp_err_to_name(err));

    err = uac2_host_device_set_volume(dev, 1, CX31993_WINDOWS_50PCT_DB256);
    ESP_LOGI(TAG, "Volume left  -10.50 dB: %s", esp_err_to_name(err));

    err = uac2_host_device_set_volume(dev, 2, CX31993_WINDOWS_50PCT_DB256);
    ESP_LOGI(TAG, "Volume right -10.50 dB: %s", esp_err_to_name(err));

    bool mute = true;
    if (uac2_host_device_get_mute(dev, 0, &mute) == ESP_OK) {
        ESP_LOGI(TAG, "Mute readback master: %s", mute ? "muted" : "unmuted");
    }

    int16_t vol = 0;
    if (uac2_host_device_get_volume(dev, 1, &vol) == ESP_OK) {
        ESP_LOGI(TAG, "Volume readback left: %.2f dB", vol / 256.0f);
    }
    if (uac2_host_device_get_volume(dev, 2, &vol) == ESP_OK) {
        ESP_LOGI(TAG, "Volume readback right: %.2f dB", vol / 256.0f);
    }
}

static void playback_task(void *arg)
{
    app_state_t *app = (app_state_t *)arg;
    uac2_host_device_handle_t dev = NULL;
    uint8_t pcm[CHUNK_FRAMES * PLAYBACK_CHANNELS * (PLAYBACK_BIT_RESOLUTION / 8)];
    float phase = 0.0f;

    uac2_host_device_config_t dev_cfg = {
        .addr = app->addr,
        .iface_num = app->iface_num,
        .buffer_size = sizeof(pcm) * 24,
        .buffer_threshold = sizeof(pcm) * 8,
        .callback = device_event_cb,
        .callback_arg = app,
    };

    ESP_LOGI(TAG, "Opening UAC2 playback interface addr=%d iface=%d",
             app->addr, app->iface_num);
    esp_err_t err = uac2_host_device_open(&dev_cfg, &dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uac2_host_device_open failed: %s", esp_err_to_name(err));
        goto done;
    }

    if (!is_cx31993(dev)) {
        ESP_LOGW(TAG, "Connected UAC2 device is not CX31993; closing without playback");
        goto done;
    }

    apply_cx31993_controls(dev);

    uac2_host_stream_config_t stream_cfg = {
        .channels = PLAYBACK_CHANNELS,
        .bit_resolution = PLAYBACK_BIT_RESOLUTION,
        .sample_freq = PLAYBACK_SAMPLE_RATE,
        .flags = 0,
    };

    err = uac2_host_device_start(dev, &stream_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uac2_host_device_start failed: %s", esp_err_to_name(err));
        goto done;
    }

    ESP_LOGI(TAG, "Playing %.1f Hz sine: %d Hz, %d-bit slot, %d channels",
             PLAYBACK_TONE_HZ, PLAYBACK_SAMPLE_RATE,
             PLAYBACK_BIT_RESOLUTION, PLAYBACK_CHANNELS);

    while (!atomic_load(&app->disconnect_seen)) {
        fill_sine_24_stereo(pcm, CHUNK_FRAMES, &phase);
        err = uac2_host_device_write(dev, pcm, sizeof(pcm), 1000);
        if (err == ESP_OK) {
            continue;
        }
        if (err == ESP_ERR_INVALID_STATE && atomic_load(&app->disconnect_seen)) {
            break;
        }
        ESP_LOGW(TAG, "uac2_host_device_write failed: %s", esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(20));
    }

done:
    if (dev) {
        ESP_LOGI(TAG, "Closing UAC2 device");
        (void)uac2_host_device_close(dev);
    }

    app->dev_connected = false;
    app->device_task_hdl = NULL;
    atomic_store(&app->disconnect_seen, false);
    vTaskDelete(NULL);
}

static void driver_event_cb(uint8_t addr, uint8_t iface_num,
                            const uac2_host_driver_event_t event,
                            void *arg)
{
    app_state_t *app = (app_state_t *)arg;

    if (event == UAC2_HOST_DRIVER_EVENT_RX_CONNECTED) {
        ESP_LOGI(TAG, "RX interface available addr=%d iface=%d, ignored", addr, iface_num);
        return;
    }

    if (event != UAC2_HOST_DRIVER_EVENT_TX_CONNECTED || app->dev_connected) {
        return;
    }

    app->addr = addr;
    app->iface_num = iface_num;
    app->dev_connected = true;
    atomic_store(&app->disconnect_seen, false);

    ESP_LOGI(TAG, "TX interface connected addr=%d iface=%d", addr, iface_num);
    BaseType_t ok = xTaskCreatePinnedToCore(playback_task, "cx31993_play",
                                            DEVICE_TASK_STACK_SIZE, app,
                                            DRIVER_TASK_PRIORITY + 1,
                                            &app->device_task_hdl, 0);
    if (ok != pdPASS) {
        app->dev_connected = false;
        app->device_task_hdl = NULL;
        ESP_LOGE(TAG, "Failed to create playback task");
    }
}

static void usb_host_lib_task(void *arg)
{
    TaskHandle_t init_task = (TaskHandle_t)arg;
    usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };

    ESP_LOGI(TAG, "Installing USB Host Library");
    ESP_ERROR_CHECK(usb_host_install(&host_config));
    xTaskNotifyGive(init_task);

    while (true) {
        uint32_t event_flags = 0;
        (void)usb_host_lib_handle_events(portMAX_DELAY, &event_flags);

        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) {
            ESP_LOGI(TAG, "All USB devices freed");
        }
    }
}

void app_main(void)
{
    memset(&s_app, 0, sizeof(s_app));

    ESP_LOGI(TAG, "CX31993 UAC2 host player");
    ESP_LOGI(TAG, "Expected device VID=0x%04X PID=0x%04X", CX31993_VID, CX31993_PID);
    ESP_LOGI(TAG, "Playback target: IF1 alt2, EP0x01 OUT, Clock Source 9, FU2");

    xTaskCreatePinnedToCore(usb_host_lib_task, "usb_host", HOST_TASK_STACK_SIZE,
                            xTaskGetCurrentTaskHandle(), HOST_TASK_PRIORITY, NULL, 0);
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));

    uac2_host_driver_config_t driver_cfg = {
        .create_background_task = true,
        .task_priority = DRIVER_TASK_PRIORITY,
        .stack_size = DRIVER_TASK_STACK_SIZE,
        .core_id = 0,
        .callback = driver_event_cb,
        .callback_arg = &s_app,
    };

    ESP_ERROR_CHECK(uac2_host_install(&driver_cfg));
    ESP_LOGI(TAG, "Ready. Plug CX31993 HIFI into the ESP32-S3 USB host port.");
}
