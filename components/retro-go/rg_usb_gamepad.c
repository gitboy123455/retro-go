#include "rg_system.h"
#include "rg_usb_gamepad.h"

#if defined(RG_GAMEPAD_USB_HID) && defined(ESP_PLATFORM) && ESP_IDF_VERSION_MAJOR >= 5

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_intr_alloc.h"
#include "usb/hid_host.h"
#include "usb/usb_host.h"

#define USB_HID_MAX_FIELDS 64
#define USB_HID_MAX_USAGES 32
#define USB_HID_MAX_REPORT_SIZE 1024

typedef struct
{
    uint16_t usage_page;
    uint16_t usage;
    uint16_t usage_min;
    uint16_t usage_max;
    uint8_t report_id;
    uint8_t bit_size;
    uint16_t bit_offset;
    int32_t logical_min;
    int32_t logical_max;
} usb_hid_field_t;

typedef struct
{
    uint16_t usage_page;
    int32_t logical_min;
    int32_t logical_max;
    uint32_t report_size;
    uint32_t report_count;
    uint8_t report_id;
} usb_hid_global_t;

typedef struct
{
    uint16_t usage[USB_HID_MAX_USAGES];
    size_t usage_count;
    uint16_t usage_min;
    uint16_t usage_max;
    bool has_usage_range;
} usb_hid_local_t;

static usb_hid_field_t s_fields[USB_HID_MAX_FIELDS];
static size_t s_field_count;
static uint16_t s_report_bits[256];
static bool s_has_report_ids;
static uint32_t s_gamepad_state;
static uint32_t s_report_state[256];
static volatile bool s_running;
static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;
static hid_host_device_handle_t s_device;
static bool s_is_enter_egpv;

static int32_t hid_signed_value(uint32_t value, uint8_t size)
{
    if (size < 32 && (value & (1u << (size - 1))))
        value |= ~((1u << size) - 1);
    return (int32_t)value;
}

static void hid_local_reset(usb_hid_local_t *local)
{
    local->usage_count = 0;
    local->usage_min = 0;
    local->usage_max = 0;
    local->has_usage_range = false;
}

static uint16_t hid_local_usage(const usb_hid_local_t *local, uint32_t index)
{
    if (local->has_usage_range && local->usage_max >= local->usage_min &&
        index <= (uint32_t)(local->usage_max - local->usage_min))
        return local->usage_min + index;
    if (index < local->usage_count)
        return local->usage[index];
    if (local->usage_count)
        return local->usage[local->usage_count - 1];
    return 0;
}

static bool hid_parse_report_descriptor(const uint8_t *desc, size_t length)
{
    usb_hid_global_t global = {0}, global_stack[4];
    usb_hid_local_t local = {0};
    size_t global_stack_depth = 0;

    s_field_count = 0;
    s_has_report_ids = false;
    memset(s_report_bits, 0, sizeof(s_report_bits));
    memset(s_report_state, 0, sizeof(s_report_state));

    for (size_t pos = 0; pos < length;)
    {
        uint8_t prefix = desc[pos++];
        uint32_t value = 0;
        uint8_t size, type, tag;

        if (prefix == 0xFE)
        {
            if (pos + 2 > length)
                return false;
            size = desc[pos];
            pos += 2;
            if (pos + size > length)
                return false;
            pos += size;
            continue;
        }

        size = prefix & 0x03;
        if (size == 3)
            size = 4;
        type = (prefix >> 2) & 0x03;
        tag = prefix >> 4;
        if (pos + size > length)
            return false;
        for (uint8_t i = 0; i < size; ++i)
            value |= (uint32_t)desc[pos + i] << (i * 8);
        pos += size;

        if (type == 1)
        {
            switch (tag)
            {
            case 0: global.usage_page = value; break;
            case 1: global.logical_min = size ? hid_signed_value(value, size * 8) : 0; break;
            case 2:
                global.logical_max = global.logical_min < 0 && size
                    ? hid_signed_value(value, size * 8) : (int32_t)value;
                break;
            case 7: global.report_size = value; break;
            case 8:
                global.report_id = value & 0xFF;
                s_has_report_ids = true;
                if (s_report_bits[global.report_id] == 0)
                    s_report_bits[global.report_id] = 8;
                break;
            case 9: global.report_count = value; break;
            case 10:
                if (global_stack_depth >= RG_COUNT(global_stack))
                    return false;
                global_stack[global_stack_depth++] = global;
                break;
            case 11:
                if (!global_stack_depth)
                    return false;
                global = global_stack[--global_stack_depth];
                break;
            default: break;
            }
            continue;
        }

        if (type == 2)
        {
            switch (tag)
            {
            case 0:
                if (local.usage_count < USB_HID_MAX_USAGES)
                    local.usage[local.usage_count++] = (uint16_t)value;
                break;
            case 1: local.usage_min = value; local.has_usage_range = true; break;
            case 2: local.usage_max = value; break;
            default: break;
            }
            continue;
        }

        if (type != 0)
            continue;

        if (tag == 8)
        {
            if (global.report_size > 32 ||
                global.report_count > USB_HID_MAX_REPORT_SIZE ||
                (global.report_size &&
                 global.report_count > USB_HID_MAX_REPORT_SIZE / global.report_size))
                return false;

            uint16_t offset = s_report_bits[global.report_id];
            for (uint32_t i = 0; i < global.report_count; ++i)
            {
                uint16_t usage = hid_local_usage(&local, i);
                bool is_button = global.usage_page == 0x09 && usage > 0;
                bool is_hat = global.usage_page == 0x01 &&
                    (usage == 0x39 || (usage >= 0x90 && usage <= 0x93));
                if (!(value & 1) && (is_button || is_hat) &&
                    global.report_size && s_field_count < USB_HID_MAX_FIELDS)
                {
                    s_fields[s_field_count++] = (usb_hid_field_t){
                        .usage_page = global.usage_page,
                        .usage = usage,
                        .report_id = global.report_id,
                        .bit_size = global.report_size,
                        .bit_offset = offset + i * global.report_size,
                        .logical_min = global.logical_min,
                        .logical_max = global.logical_max,
                    };
                }
            }
            uint32_t report_bits = offset + global.report_size * global.report_count;
            if (report_bits > USB_HID_MAX_REPORT_SIZE)
                return false;
            s_report_bits[global.report_id] = report_bits;
        }
        hid_local_reset(&local);
    }
    return s_field_count > 0;
}

static uint32_t hid_extract_bits(const uint8_t *report, size_t length, uint16_t offset, uint8_t size)
{
    uint32_t result = 0;
    for (uint8_t i = 0; i < size; ++i)
    {
        size_t bit = offset + i;
        if (bit / 8 >= length)
            return 0;
        result |= ((report[bit / 8] >> (bit % 8)) & 1u) << i;
    }
    return result;
}

static uint32_t hid_report_to_keys(const uint8_t *report, size_t length)
{
    if (!report || !length)
        return 0;

    if (s_is_enter_egpv)
    {
        if (length < 7)
            return 0;

        uint32_t keys = 0;
        switch (report[5] & 0x0F)
        {
        case 0: keys |= RG_KEY_UP; break;
        case 1: keys |= RG_KEY_UP | RG_KEY_RIGHT; break;
        case 2: keys |= RG_KEY_RIGHT; break;
        case 3: keys |= RG_KEY_RIGHT | RG_KEY_DOWN; break;
        case 4: keys |= RG_KEY_DOWN; break;
        case 5: keys |= RG_KEY_DOWN | RG_KEY_LEFT; break;
        case 6: keys |= RG_KEY_LEFT; break;
        case 7: keys |= RG_KEY_LEFT | RG_KEY_UP; break;
        default: break;
        }
        if (report[5] & 0x10) keys |= RG_KEY_A;
        if (report[5] & 0x20) keys |= RG_KEY_B;
        if (report[5] & 0x40) keys |= RG_KEY_MENU;
        if (report[5] & 0x80) keys |= RG_KEY_OPTION;
        if (report[6] & 0x10) keys |= RG_KEY_SELECT;
        if (report[6] & 0x20) keys |= RG_KEY_START;
        return keys;
    }

    uint8_t report_id = s_has_report_ids ? report[0] : 0;
    uint32_t keys = 0;

    for (size_t i = 0; i < s_field_count; ++i)
    {
        const usb_hid_field_t *field = &s_fields[i];
        if (field->report_id != report_id || !field->bit_size)
            continue;

        uint32_t raw = hid_extract_bits(report, length, field->bit_offset, field->bit_size);
        int32_t value = field->logical_min < 0
            ? hid_signed_value(raw, field->bit_size) : (int32_t)raw;
        if (field->usage_page == 0x09)
        {
            if (!value)
                continue;
            switch (field->usage)
            {
            case 1: keys |= RG_KEY_A; break;
            case 2: keys |= RG_KEY_B; break;
            case 3: keys |= RG_KEY_MENU; break;
            case 4: keys |= RG_KEY_OPTION; break;
            case 7: keys |= RG_KEY_SELECT; break;
            case 8: keys |= RG_KEY_START; break;
            default: break;
            }
        }
        else if (field->usage_page == 0x01)
        {
            if (field->usage == 0x39)
            {
                int32_t direction = value - field->logical_min;
                if (direction >= 0 && direction < 8)
                {
                    if (direction == 0 || direction == 1 || direction == 7) keys |= RG_KEY_UP;
                    if (direction == 1 || direction == 2 || direction == 3) keys |= RG_KEY_RIGHT;
                    if (direction == 3 || direction == 4 || direction == 5) keys |= RG_KEY_DOWN;
                    if (direction == 5 || direction == 6 || direction == 7) keys |= RG_KEY_LEFT;
                }
            }
            else if (field->usage >= 0x90 && field->usage <= 0x93)
            {
                if (value)
                    keys |= (uint32_t[]){RG_KEY_UP, RG_KEY_DOWN, RG_KEY_RIGHT, RG_KEY_LEFT}[field->usage - 0x90];
            }
        }
    }
    return keys;
}

static void usb_hid_interface_callback(hid_host_device_handle_t device,
                                      hid_host_interface_event_t event,
                                      void *arg)
{
    if (event == HID_HOST_INTERFACE_EVENT_INPUT_REPORT)
    {
        uint8_t report[128];
        size_t length = 0;
        esp_err_t err = hid_host_device_get_raw_input_report_data(device, report, sizeof(report), &length);
        if (err == ESP_OK)
        {
            uint32_t keys = hid_report_to_keys(report, length);
            portENTER_CRITICAL(&s_state_lock);
            s_report_state[s_has_report_ids ? report[0] : 0] = keys;
            s_gamepad_state = 0;
            for (size_t i = 0; i < RG_COUNT(s_report_state); ++i)
                s_gamepad_state |= s_report_state[i];
            portEXIT_CRITICAL(&s_state_lock);
        }
        else
            RG_LOGE("Could not read USB HID report: %s", esp_err_to_name(err));
    }
    else if (event == HID_HOST_INTERFACE_EVENT_DISCONNECTED)
    {
        portENTER_CRITICAL(&s_state_lock);
        s_gamepad_state = 0;
        memset(s_report_state, 0, sizeof(s_report_state));
        s_device = NULL;
        portEXIT_CRITICAL(&s_state_lock);
        s_is_enter_egpv = false;
        esp_err_t err = hid_host_device_close(device);
        if (err != ESP_OK)
            RG_LOGE("Could not close disconnected USB HID interface: %s", esp_err_to_name(err));
    }
    else if (event == HID_HOST_INTERFACE_EVENT_TRANSFER_ERROR)
    {
        portENTER_CRITICAL(&s_state_lock);
        s_gamepad_state = 0;
        memset(s_report_state, 0, sizeof(s_report_state));
        portEXIT_CRITICAL(&s_state_lock);
        RG_LOGW("USB HID input transfer failed.");
    }
}

static void usb_hid_device_callback(hid_host_device_handle_t device,
                                    hid_host_driver_event_t event,
                                    void *arg)
{
    if (!s_running || event != HID_HOST_DRIVER_EVENT_CONNECTED || s_device)
        return;

    const hid_host_device_config_t config = {
        .callback = usb_hid_interface_callback,
        .callback_arg = NULL,
    };
    esp_err_t err = hid_host_device_open(device, &config);
    if (err != ESP_OK)
    {
        RG_LOGE("Could not open USB HID interface: %s", esp_err_to_name(err));
        return;
    }

    hid_host_dev_info_t info;
    err = hid_host_get_device_info(device, &info);
    if (err != ESP_OK)
    {
        RG_LOGE("Could not read USB HID device information: %s", esp_err_to_name(err));
        err = hid_host_device_close(device);
        if (err != ESP_OK)
            RG_LOGE("Could not close USB HID interface: %s", esp_err_to_name(err));
        return;
    }

    s_is_enter_egpv = info.VID == 0x0079 && info.PID == 0x0006;
    if (s_is_enter_egpv)
    {
        s_has_report_ids = false;
    }
    else
    {
        size_t desc_length = 0;
        uint8_t *desc = hid_host_get_report_descriptor(device, &desc_length);
        if (!desc || !hid_parse_report_descriptor(desc, desc_length))
        {
            RG_LOGW("USB HID device has no supported gamepad reports.");
            err = hid_host_device_close(device);
            if (err != ESP_OK)
                RG_LOGE("Could not close unsupported USB HID interface: %s", esp_err_to_name(err));
            return;
        }
    }

    s_device = device;
    err = hid_host_device_start(device);
    if (err != ESP_OK)
    {
        RG_LOGE("Could not start USB HID input: %s", esp_err_to_name(err));
        s_device = NULL;
        s_is_enter_egpv = false;
        err = hid_host_device_close(device);
        if (err != ESP_OK)
            RG_LOGE("Could not close USB HID interface: %s", esp_err_to_name(err));
        return;
    }
    RG_LOGI("USB HID gamepad connected.");
}

static void usb_host_task(void *arg)
{
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    esp_err_t err = usb_host_install(&host_config);
    if (err != ESP_OK)
    {
        RG_LOGE("Could not install USB host: %s", esp_err_to_name(err));
        s_running = false;
        return;
    }

    const hid_host_driver_config_t hid_config = {
        .create_background_task = true,
        .task_priority = 5,
        .stack_size = 4096,
        .core_id = 0,
        .callback = usb_hid_device_callback,
        .callback_arg = NULL,
    };
    err = hid_host_install(&hid_config);
    if (err != ESP_OK)
    {
        RG_LOGE("Could not install USB HID host: %s", esp_err_to_name(err));
        err = usb_host_uninstall();
        if (err != ESP_OK)
            RG_LOGE("Could not uninstall USB host after HID startup failure: %s", esp_err_to_name(err));
        s_running = false;
        return;
    }

    RG_LOGI("USB HID host ready.");
    while (s_running)
    {
        uint32_t event_flags = 0;
        err = usb_host_lib_handle_events(pdMS_TO_TICKS(100), &event_flags);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT)
        {
            RG_LOGE("USB host event handling failed: %s", esp_err_to_name(err));
            s_running = false;
            break;
        }
    }

    if (s_device)
    {
        err = hid_host_device_stop(s_device);
        if (err != ESP_OK)
            RG_LOGE("Could not stop USB HID input: %s", esp_err_to_name(err));
        err = hid_host_device_close(s_device);
        if (err != ESP_OK)
            RG_LOGE("Could not close USB HID interface: %s", esp_err_to_name(err));
        s_device = NULL;
        s_is_enter_egpv = false;
    }
    portENTER_CRITICAL(&s_state_lock);
    s_gamepad_state = 0;
    memset(s_report_state, 0, sizeof(s_report_state));
    portEXIT_CRITICAL(&s_state_lock);
    err = hid_host_uninstall();
    if (err != ESP_OK)
    {
        RG_LOGE("Could not uninstall USB HID host: %s", esp_err_to_name(err));
        s_running = false;
        return;
    }

    for (;;)
    {
        uint32_t event_flags = 0;
        err = usb_host_lib_handle_events(pdMS_TO_TICKS(100), &event_flags);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT)
        {
            RG_LOGE("USB host shutdown event handling failed: %s", esp_err_to_name(err));
            break;
        }
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS)
            break;
    }
    err = usb_host_device_free_all();
    if (err != ESP_OK)
        RG_LOGE("Could not free USB host devices: %s", esp_err_to_name(err));
    err = usb_host_uninstall();
    if (err != ESP_OK)
        RG_LOGE("Could not uninstall USB host: %s", esp_err_to_name(err));

    s_running = false;
}

void rg_usb_gamepad_init(void)
{
    if (s_running)
        return;
    s_running = true;
    if (!rg_task_create("rg_usb_host", usb_host_task, NULL, 5 * 1024, RG_TASK_PRIORITY_5, 0))
    {
        s_running = false;
        RG_LOGE("Could not create USB host task.");
        return;
    }
}

void rg_usb_gamepad_deinit(void)
{
    s_running = false;
    portENTER_CRITICAL(&s_state_lock);
    s_gamepad_state = 0;
    portEXIT_CRITICAL(&s_state_lock);
}

uint32_t rg_usb_gamepad_read(void)
{
    uint32_t state;
    portENTER_CRITICAL(&s_state_lock);
    state = s_gamepad_state;
    portEXIT_CRITICAL(&s_state_lock);
    return state;
}

#else

void rg_usb_gamepad_init(void)
{
}

void rg_usb_gamepad_deinit(void)
{
}

uint32_t rg_usb_gamepad_read(void)
{
    return 0;
}

#endif
