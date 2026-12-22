/*!
    \file
    \brief Task class for Bluetooth logic.
    \authors Bliznets R.A.(r.bliznets@gmail.com)
    \version 1.0.0.0
    \date 17.10.2023

    One object per application.
*/

#include "CBTTask.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "esp_sleep.h"
#include "freertos/idf_additions.h"

#ifdef CONFIG_BT_NIMBLE_ENABLED
#include "nimble/ble.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/util/util.h"
#include "console/console.h"

#include "nvs.h"
#include "esp_random.h"

#include "CTrace.h"
#include <algorithm>
#include <climits>
#include <cstring>

#ifdef CONFIG_ESP_TASK_WDT
#if CONFIG_ESP_TASK_WDT_TIMEOUT_S >= 3
#define TASK_MAX_BLOCK_TIME pdMS_TO_TICKS((CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000) / 3)
#else
#define TASK_MAX_BLOCK_TIME pdMS_TO_TICKS(500)
#endif
#else
#define TASK_MAX_BLOCK_TIME portMAX_DELAY
#endif

#define BT_TX_RETRY_MS (10)      ///< Period of offering the waiting main channel data to the stack.
#define BT_TX_TIMEOUT_MS (10000) ///< The waiting data is dropped if the stack refuses it for this long.

extern "C" void ble_store_config_init(void);

// Handle for reading the value of the SPP service characteristic
static uint16_t ble_spp_svc_gatt_read_val_handle = 0x30;

/* 16 Bit SPP Service UUID */
#define BLE_SVC_SPP_UUID16 0xABF0
/* 16 Bit SPP Service Characteristic UUID */
#define BLE_SVC_SPP_CHR_UUID16 0xABF1

const ble_uuid16_t CBTTask::svs_uuid = BLE_UUID16_INIT(BLE_SVC_SPP_UUID16);
const ble_uuid16_t CBTTask::chr_uuid = BLE_UUID16_INIT(BLE_SVC_SPP_CHR_UUID16);

// Second data channel (if enabled in configuration)
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
const ble_uuid16_t CBTTask::chr_uuid2 = BLE_UUID16_INIT(BLE_SVC_SPP_CHR_UUID16 + 1);
static uint16_t ble_spp_svc_gatt_read_val_handle2 = 0x31;
#endif

// Запись в каналы данных — только по зашифрованному каналу, если так задано в
// конфигурации; иначе обслуживаются и клиенты без сопряжения
#ifdef CONFIG_BLE_DATA_REQUIRE_ENCRYPTION
#define BLE_DATA_CHR_FLAGS (BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_NOTIFY)
#else
#define BLE_DATA_CHR_FLAGS (BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY)
#endif

// Definition of GATT service characteristics
const struct ble_gatt_chr_def CBTTask::gatt_svr_chrs[] = {
    {
        /* SPP service support */
        .uuid = (ble_uuid_t *)&chr_uuid,
        .access_cb = ble_svc_gatt_handler,               // Callback for handling characteristic access
        .arg = nullptr,                                  // No user argument
        .descriptors = nullptr,                          // No descriptors
        .flags = BLE_DATA_CHR_FLAGS,                     // Write and notify allowed
        .min_key_size = 0,                               // No additional key size requirement
        .val_handle = &ble_spp_svc_gatt_read_val_handle, // Pointer to the value handle
        .cpfd = nullptr,                                 // No presentation format descriptor
    },
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
    {
        .uuid = (ble_uuid_t *)&chr_uuid2,
        .access_cb = ble_svc_gatt_handler2, // Callback for second channel
        .arg = nullptr,                     // No user argument
        .descriptors = nullptr,             // No descriptors
        .flags = BLE_DATA_CHR_FLAGS,
        .min_key_size = 0,
        .val_handle = &ble_spp_svc_gatt_read_val_handle2,
        .cpfd = nullptr,
    },
#endif
    { /* No more characteristics in this service */ }};

// Definition of GATT service
const struct ble_gatt_svc_def CBTTask::gatt_svr_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY, // Primary service
        .uuid = (ble_uuid_t *)&svs_uuid,   // Service UUID
        .includes = nullptr,               // No included services
        .characteristics = gatt_svr_chrs   // Array of characteristics
    },
    { /* No more services */ }};

static const char *TAG = "BTTask"; // Tag for logging

const char *CBTTask::device_name = CONFIG_BLE_DATA_DEVICE_NAME; // Device name from configuration

/**
 * @brief GATT characteristic write handler
 * @param om Pointer to the data buffer
 * @param chn Channel number (1 or 2)
 * @return BLE error code
 */
int CBTTask::gatt_svr_chr_write(struct os_mbuf *om, uint16_t chn)
{
    if (om == nullptr)
        return BLE_ATT_ERR_UNLIKELY;

    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if ((inst == nullptr) || !inst->CBaseTask::isRun())
        return BLE_ATT_ERR_INSUFFICIENT_RES;

    uint16_t om_len;  // Length of received data
    int rc;           // Return code
    STaskMessage msg; // Message to send to the task

    om_len = OS_MBUF_PKTLEN(om); // Get the packet length
    if (om_len < 1)
    {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN; // Error: empty packet
    }

    uint8_t *buf = nullptr;
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
    // Determine message type based on channel
    if (chn == 2)
        buf = allocNewMsg(&msg, MSG_READ_DATA2, om_len, true); // Second channel
    else
#endif
        buf = allocNewMsg(&msg, MSG_READ_DATA, om_len, true); // First channel
    if (buf == nullptr)
    {
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    // Copy data from the BLE buffer to our message
    rc = ble_hs_mbuf_to_flat(om, msg.msgBody, om_len, nullptr);
    if (rc != 0)
    {
        vPortFree(msg.msgBody);
        return BLE_ATT_ERR_UNLIKELY; // Copy error
    }

    // Non-blocking send from NimBLE host task: blocking here with portMAX_DELAY
    // can deadlock with CBTTask waiting for NimBLE to release mbufs.
    if (!inst->sendMessage(&msg, 0, true))
    {
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return 0;
}

/**
 * @brief GATT characteristic access event handler (channel 1)
 * @param conn_handle Connection identifier
 * @param attr_handle Attribute identifier
 * @param ctxt Access context
 * @param arg Additional arguments
 * @return Error code
 */
int CBTTask::ble_svc_gatt_handler(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    int rc = 0;
    switch (ctxt->op)
    {
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        // Handle write operation to the characteristic
        rc = gatt_svr_chr_write(ctxt->om);
        return rc;
    default:
        return BLE_ATT_ERR_UNLIKELY; // Unknown operation
    }
    return 0;
}

#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
/**
 * @brief GATT characteristic access event handler (channel 2)
 * @param conn_handle Connection identifier
 * @param attr_handle Attribute identifier
 * @param ctxt Access context
 * @param arg Additional arguments
 * @return Error code
 */
int CBTTask::ble_svc_gatt_handler2(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    int rc = 0;
    switch (ctxt->op)
    {
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        // Handle write operation to the second characteristic
        rc = gatt_svr_chr_write(ctxt->om, 2);
        return rc;
    default:
        return BLE_ATT_ERR_UNLIKELY; // Unknown operation
    }
    return 0;
}
#endif

// Pointer to the single instance of the class
CBTTask *CBTTask::theSingleInstance = nullptr;

/**
 * @brief Get the single instance of the class (Singleton)
 * @return Pointer to the CBTTask instance
 */
CBTTask *CBTTask::Instance()
{
    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if (inst == nullptr)
    {
        // Create a new instance if it doesn't exist yet
        inst = new CBTTask();
        // Подписка на task watchdog: ожидание в цикле ограничено TASK_MAX_BLOCK_TIME
        inst->mWdtSubscribe = true;
        __atomic_store_n(&theSingleInstance, inst, __ATOMIC_RELEASE);
        // Initialize the base task
        inst->CBaseTask::init(BTTASK_NAME, BTTASK_STACKSIZE, BTTASK_PRIOR, BTTASK_LENGTH, BTTASK_CPU, BTTASK_PSRAM);
    }
    return inst;
};

/**
 * @brief Free resources and delete the instance
 */
void CBTTask::free()
{
    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if (inst != nullptr)
    {
        // Send a high-priority command to terminate the task
        if (inst->CBaseTask::isRun())
        {
            STaskMessage msg{};
            msg.msgID = MSG_END_TASK;
            inst->sendMessageFront(&msg, portMAX_DELAY, false);
        }
        // Wait for run() and NimBLE deinit to complete before clearing/deleting instance
        inst->waitForExit();
        __atomic_store_n(&theSingleInstance, nullptr, __ATOMIC_RELEASE);
        delete inst;
    }
}

/**
 * @brief Constructor for the class
 */
CBTTask::CBTTask() : CBaseTask(), CLock(true)
{
    // Initialize class members with default values
    mManufacturerData = nullptr;
    mManufacturerDataSize = 0;
    mMode.store(EBTMode::Off, std::memory_order_relaxed);
    mConnect.store(false);
    mConnHandle.store(BLE_HS_CONN_HANDLE_NONE);
    mOnRx = nullptr;
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
    mOnRx2 = nullptr;
#endif
    mOnConnect.store(nullptr, std::memory_order_relaxed);
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
    mOnBeacon = nullptr;
    mBeaconSleep = false;
    mBeaconSleepTime = 0;
#endif
#ifdef CONFIG_BLE_DATA_IBEACON_TX
    mBeaconTx = 0;
    mBeaconMajor = 0;
    mBeaconMinor = 0;
#endif
#ifdef CONFIG_SPIRAM
    mTxQueue = xQueueCreateWithCaps(BTTASK_TX_LENGTH, sizeof(STaskMessage), MALLOC_CAP_SPIRAM);
#else
    mTxQueue = xQueueCreate(BTTASK_TX_LENGTH, sizeof(STaskMessage));
#endif
    if (mTxQueue == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create mTxQueue");
    }
}

/**
 * @brief Destructor for the class
 */
CBTTask::~CBTTask()
{
    if (mTxQueue != nullptr)
    {
#ifdef CONFIG_SPIRAM
        vQueueDeleteWithCaps(mTxQueue);
#else
        vQueueDelete(mTxQueue);
#endif
        mTxQueue = nullptr;
    }
}

/**
 * @brief BLE stack reset handler
 * @param reason Reason for the reset
 */
void CBTTask::ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "Resetting state; reason=%d\n", reason);
}

#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
/**
 * @brief Synchronization handler for iBeacon scanning mode
 */
void CBTTask::ble_on_sync_rx()
{
    ESP_LOGD(TAG, "BLE rx");
    int rc;

    /* Ensure the correct device address is set (preferably public) */
    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error ble_hs_util_ensure_addr; rc=%d", rc);
        return;
    }

    /* Start scanning to find peripheral devices */
    ble_scan();
}

/**
 * @brief Start BLE device scanning
 */
void CBTTask::ble_scan()
{
    uint8_t own_addr_type; // Type of the own device address
    int rc;

    /* Determine the address type to use for advertising (without privacy) */
    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error determining address type; rc=%d", rc);
        return;
    }

#ifdef CONFIG_BT_NIMBLE_EXT_ADV
    // Extended scanning parameters, the same for 1M and Coded PHY.
    // Zeroed: disable_observer_mode = 0, otherwise reports without discoverable Flags are dropped
    struct ble_gap_ext_disc_params disc_params = {};
    disc_params.passive = 1; // Passive scanning

    /* Use default values for other parameters */
    disc_params.itvl = 0;   // BLE_GAP_SCAN_ITVL_MS(600);
    disc_params.window = 0; // BLE_GAP_SCAN_ITVL_MS(300);

    // Start extended scanning: no time limit, filter duplicates
    rc = ble_gap_ext_disc(own_addr_type, 0, 0, 1, 0, 0,
                          &disc_params, &disc_params, ble_rx_gap_event, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Error initiating extended GAP discovery procedure; rc=%d", rc);
    }

#else
    // Standard scanning parameters.
    // Zeroed: disable_observer_mode = 0, otherwise reports without discoverable Flags are dropped
    struct ble_gap_disc_params disc_params = {};
    /* Filter duplicates - do not process repeated advertisements from one device */
    disc_params.filter_duplicates = 1;

    /**
     * Perform passive scanning. I.e., do not send scan requests
     * to each advertiser.
     */
    disc_params.passive = 1;

    /* Use default values for other parameters */
    disc_params.itvl = 0;
    disc_params.window = 0;
    disc_params.filter_policy = 0;
    disc_params.limited = 0;

    // Start standard scanning
    rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &disc_params,
                      ble_rx_gap_event, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Error initiating GAP discovery procedure; rc=%d", rc);
    }
#endif
}

/**
 * @brief Parse one advertising report
 *
 * With the beacon filter on, iBeacon and Eddystone-UID frames go to MSG_BEACON_DATA;
 * any other device with a public address goes to MSG_MAC_DATA.
 *
 * @param data Advertising data
 * @param length Advertising data length
 * @param addr Advertiser address
 * @param rssi Received signal strength
 */
void CBTTask::ble_rx_adv(const uint8_t *data, uint8_t length, const ble_addr_t &addr, int8_t rssi)
{
    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if (inst == nullptr)
        return;

    struct ble_hs_adv_fields fields; // Advertising data fields
    STaskMessage msg;
    SBeacon *beacon; // Structure for iBeacon data
    SMac *mac;       // Structure for MAC address

    if (inst->mBeaconFilter.load(std::memory_order_acquire) && (data != nullptr) && (length > 0))
    {
        // Parse advertising fields
        if (ble_hs_adv_parse_fields(&fields, data, length) == 0)
        {
            // Eddystone-UID only: service data = UUID 0xFEAA (2) + frame type 0x00 (1) + Tx power (1)
            // + namespace (10) + instance (6) [+ RFU (2)]. URL/TLM/EID frames carry no stable ID.
            if (fields.uuids16_is_complete && (fields.num_uuids16 > 0) && (fields.uuids16 != nullptr) &&
                (fields.uuids16->value == 0xFEAA) &&
                (fields.svc_data_uuid16 != nullptr) &&
                (fields.svc_data_uuid16_len >= 20) &&
                (fields.svc_data_uuid16[0] == 0xAA) && (fields.svc_data_uuid16[1] == 0xFE) &&
                (fields.svc_data_uuid16[2] == 0x00))
            {
                // Create a message with Eddystone data
                beacon = (SBeacon *)allocNewMsg(&msg, MSG_BEACON_DATA, sizeof(SBeacon), true);
                if (beacon == nullptr)
                    return;
                std::memcpy(beacon->uuid.data(), &fields.svc_data_uuid16[4], 16);           // Namespace + Instance
                beacon->major = fields.svc_data_uuid16[1] + fields.svc_data_uuid16[0] * 256; // 0xAAFE
                beacon->minor = fields.svc_data_uuid16[2];                                   // Type
                beacon->power = static_cast<int8_t>(fields.svc_data_uuid16[3]);              // Signed dBm Tx power
                beacon->rssi = rssi;                                                         // RSSI
                inst->sendMessage(&msg, 10, true);                                           // Send message
                return;
            }

            // Check if the device is an iBeacon
            if ((fields.mfg_data != nullptr) && (fields.mfg_data_len == 25) &&
                (fields.mfg_data[0] == 0x4c) && (fields.mfg_data[1] == 0) &&
                (fields.mfg_data[2] == 0x02) && (fields.mfg_data[3] == 0x15))
            {
                // Create a message with iBeacon data
                beacon = (SBeacon *)allocNewMsg(&msg, MSG_BEACON_DATA, sizeof(SBeacon), true);
                if (beacon == nullptr)
                    return;
                std::memcpy(beacon->uuid.data(), &fields.mfg_data[4], 16);       // Copy UUID
                beacon->major = fields.mfg_data[21] + fields.mfg_data[20] * 256; // Major
                beacon->minor = fields.mfg_data[23] + fields.mfg_data[22] * 256; // Minor
                beacon->power = static_cast<int8_t>(fields.mfg_data[24]);        // Power
                beacon->rssi = rssi;                                             // RSSI
                inst->sendMessage(&msg, 10, true);                               // Send message
                return;
            }
        }
    }
    // Process public device MAC addresses
    if (addr.type == BLE_ADDR_PUBLIC)
    {
        mac = (SMac *)allocNewMsg(&msg, MSG_MAC_DATA, sizeof(SMac), true);
        if (mac == nullptr)
            return;
        std::memcpy(mac->mac.data(), addr.val, 6); // Copy MAC
        mac->rssi = rssi;                          // RSSI (before sending: the receiver frees the body)
        inst->sendMessage(&msg, 10, true);
    }
}

/**
 * @brief GAP event handler for scanning
 * @param event GAP event
 * @param arg Additional arguments
 * @return Return code
 */
int CBTTask::ble_rx_gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type)
    {
    case BLE_GAP_EVENT_DISC_COMPLETE:
        // Scanning completed
        return 0;

#ifdef CONFIG_BT_NIMBLE_EXT_ADV
    case BLE_GAP_EVENT_EXT_DISC:
        // Extended device discovery: legacy and extended PDUs, 1M and Coded PHY.
        // Chained data comes in parts and each part is reported separately: parts with
        // "more data to come" and truncated ones are skipped. Beacons are never chained.
        if (event->ext_disc.data_status == BLE_GAP_EXT_ADV_DATA_STATUS_COMPLETE)
            ble_rx_adv(event->ext_disc.data, event->ext_disc.length_data, event->ext_disc.addr, event->ext_disc.rssi);
        return 0;
#else
    case BLE_GAP_EVENT_DISC:
        // Standard device discovery
        // ESP_LOGW(TAG,"rssi %d, type %d (%d)",event->disc.rssi, event->disc.event_type,event->disc.addr.type);
        // ESP_LOG_BUFFER_HEX("mac", event->disc.addr.val, 6);
        ble_rx_adv(event->disc.data, event->disc.length_data, event->disc.addr, event->disc.rssi);
        return 0;
#endif

    default:
        return 0;
    }
}
#endif

#ifdef CONFIG_BLE_DATA_IBEACON_TX
/**
 * @brief Synchronization handler for iBeacon transmission mode
 */
void CBTTask::ble_on_sync_beacon()
{
    ESP_LOGD(TAG, "BLE sync beacon");
    /* Generate a non-resolvable private address */
    ble_app_set_addr();
    /* Start advertising indefinitely */
    ble_advertise_beacon();
}

/**
 * @brief Set the BLE device address
 */
void CBTTask::ble_app_set_addr()
{
    ble_addr_t addr; // Address structure
    int rc;

    // Generate a random address
    rc = ble_hs_id_gen_rnd(1, &addr);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error ble_hs_id_gen_rnd; rc=%d", rc);
        return;
    }

    // Set the random address
    rc = ble_hs_id_set_rnd(addr.val);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error ble_app_set_addr; rc=%d", rc);
        return;
    }
}

/**
 * @brief Start iBeacon advertising
 */
void CBTTask::ble_advertise_beacon()
{
    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if (inst == nullptr)
        return;
    struct ble_gap_adv_params adv_params; // Advertising parameters
    int rc;

    // Set the advertising data for iBeacon
    rc = ble_ibeacon_set_adv_data(inst->mBeaconID,
                                  inst->mBeaconMajor,
                                  inst->mBeaconMinor,
                                  inst->mBeaconTx);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error setting advertisement iBeacon; rc=%d", rc);
        return;
    }

    /* Start advertising */
    adv_params = (struct ble_gap_adv_params){0};
    rc = ble_gap_adv_start(BLE_OWN_ADDR_RANDOM, nullptr, BLE_HS_FOREVER,
                           &adv_params, nullptr, nullptr);
    if (rc == 0)
        ESP_LOGD(TAG, "iBeacon advertisement started");
    else
        ESP_LOGE(TAG, "error setting advertisement iBeacon; rc=%d", rc);
}
#endif

/**
 * @brief GAP event handler for the data server
 * @param event GAP event
 * @param arg Additional arguments
 * @return Return code
 */
int CBTTask::ble_server_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if ((inst == nullptr) || (event == nullptr))
        return 0;

    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        // Connection event
        if (event->connect.status != 0)
        {
            ESP_LOGW(TAG, "Connection failed");
            inst->mConnHandle.store(BLE_HS_CONN_HANDLE_NONE);
            inst->mConnect.store(false);
            /* Connection failed - resume advertising */
            ble_advertise_data();
        }
        else
        {
            ESP_LOGI(TAG, "Connection established");
            inst->mConnHandle.store(event->connect.conn_handle);
            inst->mConnect.store(true);
#ifdef CONFIG_BLE_DATA_PAIRING
            {
                // Сопряжение предлагаем сами: новый клиент сопрягается по Just Works,
                // а с привязанным канал сразу шифруется сохранённым ключом
                int rc = ble_gap_security_initiate(event->connect.conn_handle);
                if (rc != 0)
                    ESP_LOGW(TAG, "security initiate failed; rc=%d", rc);
            }
#endif
            // Call the connection callback
            if (onBLEConnect *cb = inst->mOnConnect.load(std::memory_order_acquire))
                cb(true);
        }
        return 0;

#ifdef CONFIG_BLE_DATA_PAIRING
    case BLE_GAP_EVENT_ENC_CHANGE:
        // Итог сопряжения либо шифрования сохранённым ключом
        if (event->enc_change.status == 0)
            ESP_LOGI(TAG, "link encrypted");
        else
            ESP_LOGW(TAG, "link encryption failed; status=%d", event->enc_change.status);
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
    {
        // Клиент потерял ключи привязки (переустановка, устройство удалили в ОС) и
        // сопрягается заново: старую привязку забываем, иначе стек ему откажет
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0)
            ble_store_util_delete_peer(&desc.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
#endif

    case BLE_GAP_EVENT_DISCONNECT:
        // Disconnection event
        ESP_LOGW(TAG, "disconnect; reason=%d", event->disconnect.reason);
        inst->mConnect.store(false);
        inst->mConnHandle.store(BLE_HS_CONN_HANDLE_NONE);
        // Call the disconnection callback
        if (onBLEConnect *cb = inst->mOnConnect.load(std::memory_order_acquire))
            cb(false);
        ble_advertise_data(); // Resume advertising
        return 0;

    default:
        return 0;
    }
}

/**
 * @brief Start data advertising
 */
void CBTTask::ble_advertise_data()
{
    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if (inst == nullptr)
        return;

    uint8_t mfgCopy[255];
    uint8_t mfgLen = 0;
    inst->lock();
    if ((inst->mManufacturerData != nullptr) && (inst->mManufacturerDataSize > 0))
    {
        mfgLen = inst->mManufacturerDataSize;
        std::memcpy(mfgCopy, inst->mManufacturerData, mfgLen);
    }
    inst->unlock();

#ifdef CONFIG_BT_NIMBLE_EXT_ADV
    int rc;
    struct ble_gap_ext_adv_params params; // Extended advertising parameters
    struct ble_hs_adv_fields adv_fields;  // Advertising data fields
    struct os_mbuf *data = nullptr;       // Buffer for advertising data

    memset(&params, 0, sizeof(params));

#ifdef CONFIG_BLE_DATA_EXT_ADV_RANDOM_ADDR
    /* Random (NRPA) address: it is generated once, so it changes on every start */
    if (inst->mAddr.type == 0)
    {
        rc = ble_hs_id_gen_rnd(1, &(inst->mAddr));
        if (rc != 0)
        {
            ESP_LOGE(TAG, "ble_hs_id_gen_rnd failed; rc=%d", rc);
            return;
        }
    }
    params.own_addr_type = BLE_OWN_ADDR_RANDOM;
#else
    /* Device identity address, the same as legacy advertising uses.
     * A device without a public address has a static random one. */
    params.own_addr_type = inst->own_addr_type;
    if (params.own_addr_type == BLE_OWN_ADDR_RANDOM)
    {
        inst->mAddr.type = BLE_ADDR_RANDOM;
        rc = ble_hs_id_copy_addr(BLE_ADDR_RANDOM, inst->mAddr.val, NULL);
        if (rc != 0)
        {
            ESP_LOGE(TAG, "ble_hs_id_copy_addr failed; rc=%d", rc);
            return;
        }
    }
#endif
    params.primary_phy = BLE_HCI_LE_PHY_1M;
    /* 1M on the secondary channel too: 2M has worse sensitivity, and a weak
     * advertiser (about -75 dBm) was reported by a PC scanner ten times less
     * often than legacy advertisers of the same level. */
    params.secondary_phy = BLE_HCI_LE_PHY_1M;
    params.sid = 1;
    params.connectable = 1; // Connectable advertising

    const char *name = ble_svc_gap_device_name(); // Get the device name
    if (name == nullptr)
        name = "";
    const size_t nameLen = std::strlen(name);

    const size_t size = static_cast<size_t>(mfgLen) + nameLen;
    // Allocate buffer for advertising data
    if (size > 20)
    {
        data = os_msys_get_pkthdr(size + (BLE_HS_ADV_MAX_SZ - 20), 0);
    }
    else
    {
        data = os_msys_get_pkthdr(BLE_HS_ADV_MAX_SZ, 0);
        params.scannable = 1;
        params.legacy_pdu = 1;
    }
    if (data == nullptr)
    {
        ESP_LOGE(TAG, "os_msys_get_pkthdr failed");
        return;
    }

    /* Configure instance 1 */
    rc = ble_gap_ext_adv_configure(1, &params, NULL, CBTTask::ble_server_gap_event, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "ble_gap_ext_adv_configure failed; rc=%d", rc);
        os_mbuf_free_chain(data);
        return;
    }

    /* A random address has to be given to the instance explicitly */
    if (params.own_addr_type == BLE_OWN_ADDR_RANDOM)
    {
        rc = ble_gap_ext_adv_set_addr(1, &(inst->mAddr));
        if (rc != 0)
        {
            ESP_LOGE(TAG, "ble_gap_ext_adv_set_addr failed; rc=%d", rc);
            os_mbuf_free_chain(data);
            return;
        }
    }

    memset(&adv_fields, 0, sizeof(adv_fields));

    /* Advertise two flags:
     *     o Discoverability in subsequent advertising (general)
     *     o BLE only (BR/EDR not supported).
     */
    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN |
                       BLE_HS_ADV_F_BREDR_UNSUP;

    adv_fields.name = (const uint8_t *)name;
    adv_fields.name_len = static_cast<uint8_t>(std::min<size_t>(nameLen, UINT8_MAX));
    adv_fields.name_is_complete = 1;

    // Set the service UUID
    ble_uuid16_t t[1] = {BLE_UUID16_INIT(BLE_SVC_SPP_UUID16)};
    adv_fields.uuids16 = t;
    adv_fields.num_uuids16 = 1;
    adv_fields.uuids16_is_complete = 1;

    // Set the manufacturer data
    adv_fields.mfg_data = (mfgLen > 0) ? mfgCopy : nullptr;
    adv_fields.mfg_data_len = mfgLen;

    rc = ble_hs_adv_set_fields_mbuf(&adv_fields, data);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "ble_hs_adv_set_fields_mbuf failed; rc=%d", rc);
        os_mbuf_free_chain(data);
        return;
    }

    // ble_gap_ext_adv_set_data unconditionally frees `data` on both success and error.
    rc = ble_gap_ext_adv_set_data(1, data);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "ble_gap_ext_adv_set_data failed; rc=%d", rc);
        return;
    }

    /* Start advertising */
    rc = ble_gap_ext_adv_start(1, 0, 0);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "ble_gap_ext_adv_start failed; rc=%d", rc);
        return;
    }
#else
    // Standard advertising
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    const char *name;
    int rc;

    name = ble_svc_gap_device_name();
    if (name == nullptr)
        name = "";
    const size_t nameLen = std::strlen(name);
    bool compact = (static_cast<size_t>(mfgLen) + nameLen) > 16;
    struct ble_hs_adv_fields scan_response_fields;
    memset(&scan_response_fields, 0, sizeof scan_response_fields);

    /**
     *  Set the advertising data:
     *     o Flags (indicate the type of advertising and other general info).
     *     o Transmission power level.
     *     o Device name.
     *     o 16-bit service UUIDs.
     */

    memset(&fields, 0, sizeof fields);

    /* Advertise two flags:
     *     o Discoverability in subsequent advertising (general)
     *     o BLE only (BR/EDR not supported).
     */
    fields.flags = BLE_HS_ADV_F_DISC_GEN |
                   BLE_HS_ADV_F_BREDR_UNSUP;

    /* Indicate that the transmission power level field should be included */
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;

    fields.name = (uint8_t *)name;
    if (compact && (nameLen > 11))
    {
        // Compact name in main advertisement
        fields.name_len = 11;
        fields.name_is_complete = 0;

        // Full name in scan response
        scan_response_fields.name = (uint8_t *)name;
        scan_response_fields.name_len = static_cast<uint8_t>(std::min<size_t>(nameLen, UINT8_MAX));
        scan_response_fields.name_is_complete = 1;
    }
    else
    {
        fields.name_len = static_cast<uint8_t>(std::min<size_t>(nameLen, UINT8_MAX));
        fields.name_is_complete = 1;
    }

    // Set the service UUID
    ble_uuid16_t t[1] = {BLE_UUID16_INIT(BLE_SVC_SPP_UUID16)};
    fields.uuids16 = t;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    fields.mfg_data = (mfgLen > 0) ? mfgCopy : nullptr;
    if (compact)
    {
        // Compact manufacturer data
        fields.mfg_data_len = std::min<uint8_t>(mfgLen, 5);
        scan_response_fields.mfg_data = (mfgLen > 0) ? mfgCopy : nullptr;
        scan_response_fields.mfg_data_len = mfgLen;

        rc = ble_gap_adv_rsp_set_fields(&scan_response_fields);
        if (rc != 0)
        {
            ESP_LOGE(TAG, "error setting response data; rc=%d", rc);
        }
    }
    else
    {
        fields.mfg_data_len = mfgLen;
    }

    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error setting advertisement data; rc=%d", rc);
        return;
    }

    /* Start advertising */
    memset(&adv_params, 0, sizeof adv_params);
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND; // Undirected advertising
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN; // General discovery
    rc = ble_gap_adv_start(inst->own_addr_type, nullptr, BLE_HS_FOREVER,
                           &adv_params, ble_server_gap_event, nullptr);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error enabling advertisement; rc=%d", rc);
        return;
    }
    ESP_LOGD(TAG, "Data advertisement started");
#endif
}

/**
 * @brief Synchronization handler for data transmission mode
 */
void CBTTask::ble_on_sync_data()
{
    CBTTask *inst = __atomic_load_n(&theSingleInstance, __ATOMIC_ACQUIRE);
    if (inst == nullptr)
        return;
    int rc;

    // Ensure the address is set correctly
    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error ble_hs_util_ensure_addr ; rc=%d", rc);
        return;
    }

    /* Determine the address type to use for advertising */
    rc = ble_hs_id_infer_auto(0, &inst->own_addr_type);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "error determining address type; rc=%d", rc);
        return;
    }

    /* Start data advertising */
    ble_advertise_data();
}

/**
 * @brief Initialize the GATT server
 * @return Error code
 */
int CBTTask::gatt_svr_init()
{
    int rc = 0;
    ble_svc_gap_init();  // Initialize GAP service
    ble_svc_gatt_init(); // Initialize GATT service

    rc = ble_gatts_count_cfg(gatt_svr_svcs); // Count service configuration

    if (rc != 0)
    {
        return rc;
    }

    rc = ble_gatts_add_svcs(gatt_svr_svcs); // Add services
    if (rc != 0)
    {
        return rc;
    }

    return 0;
}

/**
 * @brief Initialize Bluetooth
 * @param mode Bluetooth operation mode
 * @return Current operation mode
 */
EBTMode CBTTask::init_bt(EBTMode mode)
{
    // Check if Bluetooth is already initialized or mode is Off
    const EBTMode curMode = mMode.load(std::memory_order_acquire);
    if ((curMode != EBTMode::Off) || (mode == EBTMode::Off))
        return curMode;

    esp_err_t ret = nimble_port_init(); // Initialize the NimBLE port
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to init nimble %d ", ret);
        return curMode;
    }

    // Set callback functions
    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    // Choose the callback depending on the mode
    switch (mode)
    {
#ifdef CONFIG_BLE_DATA_IBEACON_TX
    case EBTMode::iBeaconTx:
        ble_hs_cfg.sync_cb = ble_on_sync_beacon; // iBeacon transmission mode
        break;
#endif
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
    case EBTMode::iBeaconRx:
        ble_hs_cfg.sync_cb = ble_on_sync_rx; // iBeacon scanning mode
        break;
#endif
    case EBTMode::Data:
        ble_hs_cfg.sync_cb = ble_on_sync_data; // Data transmission mode
#ifdef CONFIG_BLE_DATA_PAIRING
        // Сопряжение Just Works: ни экрана, ни клавиатуры, кода для сверки нет.
        // LE Secure Connections (ECDH P-256) закрывает канал от прослушивания, но
        // не от посредника — кого пускать, решает приложение. Привязки переживают
        // перезагрузку только с BT_NIMBLE_NVS_PERSIST
        ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
        ble_hs_cfg.sm_bonding = 1;
        ble_hs_cfg.sm_mitm = 0;
        ble_hs_cfg.sm_sc = 1;
        ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
        ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
#endif
        if (gatt_svr_init() != 0)
        {
            ESP_LOGE(TAG, "Register custom service failed");
            nimble_port_deinit();
            return curMode;
        }
        if (ble_svc_gap_device_name_set(CBTTask::device_name) != 0)
            ESP_LOGE(TAG, "Set the default device name failed");
        break;
    default:
        ESP_LOGE(TAG, "Wrong mode %d ", (int)mode);
        nimble_port_deinit();
        return curMode;
    }

    // Initialize the store configuration
    ble_store_config_init();

    // Start the BLE host task
    nimble_port_freertos_init(ble_host_task);

#if CONFIG_PM_ENABLE
    // Источник пробуждения от BT держим ровно на время жизни контроллера (парно с
    // deinit_bt): выставленный однократно бит RTC_BT_TRIG_EN остаётся в
    // s_config.wakeup_triggers и после выключения BT, где он бессмыслен и вдобавок
    // ломает условие safe_pd для отключения VDDSDIO в light sleep (лишний ток).
    // Код возврата намеренно не проверяем: на SoC без поддержки пробуждения от BT
    // это ESP_ERR_NOT_SUPPORTED, а init_bt() в режиме сканера вызывается каждые
    // несколько секунд - лог был бы спамом.
    esp_sleep_enable_bt_wakeup();
#endif

    mMode.store(mode, std::memory_order_release);
    return mode;
}

/**
 * @brief Deinitialize Bluetooth
 */
void CBTTask::deinit_bt()
{
    if (mMode.load(std::memory_order_acquire) == EBTMode::Off)
        return;
    // ble_hs_start() выполняется не здесь, а в задаче nimble_host, которую init_bt()
    // создаёт последней. Пока хост не поднялся, ble_hs_stop() внутри nimble_port_stop()
    // возвращает BLE_HS_EALREADY, событие остановки в очередь хоста не ставится и
    // задача nimble_host остаётся жить. nimble_port_deinit() при этом удаляет из-под
    // неё очередь событий, а следующий init_bt() поднимает ВТОРУЮ задачу nimble_host.
    // Поэтому перед остановкой ждём (ограниченно) готовности хоста.
    for (int i = 0; (i < 20) && (!ble_hs_is_enabled()); i++)
        vTaskDelay(pdMS_TO_TICKS(10));
    int rc = nimble_port_stop(); // Stop the NimBLE port
    if (rc != 0)
    {
        TRACE_ERROR("nimble_port_stop failed", rc);
    }
    else
    {
        esp_err_t deinitErr = nimble_port_deinit(); // Deinitialize the NimBLE port
        if (deinitErr != ESP_OK)
            ESP_LOGE(TAG, "nimble_port_deinit failed: %d", deinitErr);
    }
#if CONFIG_PM_ENABLE
    esp_sleep_disable_bt_wakeup(); // парно с init_bt, см. комментарий там
#endif
    mOnRx = nullptr;
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
    mOnRx2 = nullptr;
#endif
    mOnConnect.store(nullptr, std::memory_order_release);
    mMode.store(EBTMode::Off, std::memory_order_release);
    mConnect.store(false);
    mConnHandle.store(BLE_HS_CONN_HANDLE_NONE);
}

/**
 * @brief BLE host task
 * @param param Task parameters
 */
void CBTTask::ble_host_task(void *param)
{
    /* This function returns only when nimble_port_stop() is called */
    nimble_port_run();
    nimble_port_freertos_deinit();
}

/**
 * @brief Drop the main channel data waiting for transmission
 */
void CBTTask::dropWaiting()
{
    if (mTxQueue == nullptr)
    {
        mTxWait = false;
        return;
    }
    STaskMessage msg;

    while (xQueueReceive(mTxQueue, &msg, 0) == pdTRUE)
    {
        vPortFree(msg.msgBody);
    }
    mTxWait = false;
}

/**
 * @brief Pass the main channel data to the stack
 *
 * The stack keeps a notification in mbufs until the controller transmits it, so a long
 * sequence of messages exhausts the mbuf pool and the stack refuses the next one. Such a
 * message stays in mTxQueue and is offered again: the task wakes up every BT_TX_RETRY_MS
 * while the queue is not empty. The task does not wait for the stack here, because the
 * mbufs are released by the NimBLE host task, which itself may be waiting for a place in
 * the queue of this task (gatt_svr_chr_write).
 */
void CBTTask::sendWaiting()
{
    if (mTxQueue == nullptr)
        return;
    STaskMessage msg;
    struct os_mbuf *txom;
    int er;

    while (xQueuePeek(mTxQueue, &msg, 0) == pdTRUE)
    {
        const uint16_t connHandle = mConnHandle.load();
        if (!mConnect.load() || (connHandle == BLE_HS_CONN_HANDLE_NONE))
        {
            TRACE_WARNING("BLE Tx: not connected", msg.shortParam);
            dropWaiting();
            return;
        }

        er = BLE_HS_ENOMEM;
        txom = ble_hs_mbuf_from_flat(msg.msgBody, msg.shortParam);
        if (txom != nullptr)
        {
            // A quarter of the pool is left to the stack: without mbufs it rejects
            // the requests of the peer (ATT error "insufficient resources").
            struct os_mempool *pool = txom->om_omp->omp_pool;
            if (pool->mp_num_free > (pool->mp_num_blocks / 4))
                er = ble_gatts_notify_custom(connHandle, ble_spp_svc_gatt_read_val_handle, txom);
            else
                os_mbuf_free_chain(txom);
        }

        if (er == BLE_HS_ENOMEM)
        {
            // No free mbufs yet
            if (!mTxWait)
            {
                mTxWait = true;
                mTxTime = xTaskGetTickCount();
            }
            else if ((xTaskGetTickCount() - mTxTime) >= pdMS_TO_TICKS(BT_TX_TIMEOUT_MS))
            {
                TRACE_ERROR("bt: notifications dropped", (int)uxQueueMessagesWaiting(mTxQueue));
                dropWaiting();
            }
            return;
        }

        if (er != 0)
        {
            TRACE_ERROR("bt: Error in sending notification", er);
        }
        mTxWait = false;
        xQueueReceive(mTxQueue, &msg, 0);
        vPortFree(msg.msgBody);
    }
}

/**
 * @brief Main function for the Bluetooth task execution
 */
void CBTTask::run()
{
#ifndef CONFIG_FREERTOS_CHECK_STACKOVERFLOW_NONE
    UBaseType_t m1 = uxTaskGetStackHighWaterMark2(nullptr);
#endif
    STaskMessage msg;

#ifdef CONFIG_BLE_DATA_IBEACON_TX
    // Load iBeacon parameters from NVS
    nvs_handle_t nvs_handle;
    if (nvs_open("nvs", NVS_READWRITE, &nvs_handle) == ESP_OK)
    {
        size_t sz = sizeof(mBeaconID);
        esp_err_t btxErr = nvs_get_u8(nvs_handle, "btx", &mBeaconTx);
        if ((btxErr != ESP_OK) && (btxErr != ESP_ERR_NVS_NOT_FOUND))
            ESP_LOGW(TAG, "nvs_get_u8(btx) failed: %d", btxErr);
        if ((nvs_get_blob(nvs_handle, "beacon", mBeaconID, &sz) != ESP_OK) || (sz != sizeof(mBeaconID)))
        {
            esp_fill_random(mBeaconID, sizeof(mBeaconID)); // Generate a random ID
            if (nvs_set_blob(nvs_handle, "beacon", mBeaconID, sizeof(mBeaconID)) == ESP_OK)
                nvs_commit(nvs_handle);
        }
        nvs_close(nvs_handle);
    }
    else
    {
        ESP_LOGE(TAG, "nvs_open failed");
        esp_fill_random(mBeaconID, sizeof(mBeaconID)); // Generate a random ID
    }
#endif

#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
    struct os_mbuf *txom; // Buffer for data transmission
    int er;
    bool skip = false; // Flag to skip transmission
    int n;
#endif
    for (;;)
    {
        // Process incoming messages. While the main channel data waits for the stack,
        // the task wakes up by timeout to offer it again.
        while (getMessage(&msg, ((mTxQueue == nullptr) || (uxQueueMessagesWaiting(mTxQueue) == 0)) ? TASK_MAX_BLOCK_TIME : pdMS_TO_TICKS(BT_TX_RETRY_MS)))
        {
            switch (msg.msgID)
            {
#ifdef CONFIG_BLE_DATA_IBEACON_TX
            case MSG_INIT_BEACON_TX:
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
                mBeaconTimer.reset(); // до deinit_bt() - см. комментарий в endTask
#endif
                deinit_bt();
                mBeaconMajor = msg.shortParam;
                mBeaconMinor = msg.paramID;
                init_bt(EBTMode::iBeaconTx);
                break;
#endif
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
            case MSG_INIT_BEACON_RX:
                mBeaconTimer.reset(); // до deinit_bt() - см. комментарий в endTask
                deinit_bt();
                mOnBeacon = (onBeaconRx *)msg.msgBody;
                mBeaconSleepTime = (msg.shortParam & 0x7fff) * 1000U;
                mBeaconFilter.store((msg.shortParam & 0x8000) != 0, std::memory_order_release);
                init_bt(EBTMode::iBeaconRx);
                if (!mBeaconTimer)
                {
                    mBeaconTimer = std::make_unique<CSoftwareTimer>(0, MSG_BEACON_TIMER);
                }
                mBeaconTimer->start(this, ETimerEvent::SendBack, CONFIG_BLE_DATA_IBEACON_SCAN_TIMER);
                mBeaconSleep = false;
                break;
            case MSG_BEACON_DATA:
                if (mOnBeacon != nullptr)
                    mOnBeacon((SBeacon *)msg.msgBody, nullptr);
                else
                {
                    TRACEDATA("beacon", (uint8_t *)msg.msgBody, msg.shortParam);
                    vPortFree(msg.msgBody);
                }
                break;
            case MSG_MAC_DATA:
                if (mOnBeacon != nullptr)
                {
                    mOnBeacon(nullptr, (SMac *)msg.msgBody);
                }
                else
                {
                    TRACEDATA("mac", (uint8_t *)msg.msgBody, msg.shortParam);
                    vPortFree(msg.msgBody);
                }
                break;
            case MSG_BEACON_TIMER:
                if (mBeaconTimer)
                {
                    if (mBeaconSleep)
                    {
                        if (mMode.load(std::memory_order_acquire) == EBTMode::Off)
                        {
                            init_bt(EBTMode::iBeaconRx);
                            mBeaconTimer->start(this, ETimerEvent::SendBack, CONFIG_BLE_DATA_IBEACON_SCAN_TIMER);
                            mBeaconSleep = false;
                        }
                    }
                    else if (mMode.load(std::memory_order_acquire) == EBTMode::iBeaconRx)
                    {
                        if (mBeaconSleepTime > 0)
                        {
                            deinit_bt();
                            if (mOnBeacon != nullptr)
                                mOnBeacon(nullptr, nullptr);
                            mBeaconTimer->start(this, ETimerEvent::SendBack, mBeaconSleepTime);
                            mBeaconSleep = true;
                        }
                        else
                        {
                            // Continuous scan (sleep == 0): never call CSoftwareTimer::start() with 0 ms.
                            if (mOnBeacon != nullptr)
                                mOnBeacon(nullptr, nullptr);
                            mBeaconTimer->start(this, ETimerEvent::SendBack, CONFIG_BLE_DATA_IBEACON_SCAN_TIMER);
                            mBeaconSleep = false;
                        }
                    }
                }
                break;
#endif
            case MSG_INIT_DATA:
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
                mBeaconTimer.reset(); // до deinit_bt() - см. комментарий в endTask
#endif
                deinit_bt();
                mOnRx = (onBLEDataRx *)msg.msgBody;
                init_bt(EBTMode::Data);
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
                skip = false;
#endif
                break;
            case MSG_OFF:
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
                mBeaconTimer.reset(); // до deinit_bt() - см. комментарий в endTask
#endif
                deinit_bt();
                break;
            case MSG_WRITE_DATA:
                // Send data via BLE notification: the data is in mTxQueue,
                // the message only wakes the task up
                sendWaiting();
                break;
            case MSG_READ_DATA:
                // Receive data via BLE
                if (mOnRx != nullptr)
                    mOnRx((uint8_t *)msg.msgBody, msg.shortParam);
                else
                {
                    TRACEDATA("BLE Rx", (uint8_t *)msg.msgBody, msg.shortParam);
                }
                vPortFree(msg.msgBody);
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
                skip = false;
#endif
                break;
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
            case MSG_SKIP_WRITE:
                skip = true;
                break;
            case MSG_WRITE_DATA2:
                // Send data via the second channel
                if (mConnect.load() && (mConnHandle.load() != BLE_HS_CONN_HANDLE_NONE) && (!skip))
                {
                    for (n = 0; n < 5; n++)
                    {
                        const uint16_t connHandle = mConnHandle.load();
                        if (!mConnect.load() || (connHandle == BLE_HS_CONN_HANDLE_NONE))
                            break;
                        txom = ble_hs_mbuf_from_flat(msg.msgBody, msg.shortParam);
                        if (txom == nullptr)
                        {
                            vTaskDelay(pdMS_TO_TICKS(100));
                            continue;
                        }
                        if ((er = ble_gatts_notify_custom(connHandle, ble_spp_svc_gatt_read_val_handle2, txom)) != 0)
                        {
                            vTaskDelay(pdMS_TO_TICKS(100));
                        }
                        else
                        {
                            break;
                        }
                    }
                }
                else
                {
                    TRACE_WARNING("BLE Tx: not connected", msg.shortParam);
                }
                vPortFree(msg.msgBody);
                break;
            case MSG_INIT_DATA2:
                mOnRx2 = (onBLEDataRx *)msg.msgBody;
                break;
            case MSG_READ_DATA2:
                // Receive data via the second channel
                if (mOnRx2 != nullptr)
                    mOnRx2((uint8_t *)msg.msgBody, msg.shortParam);
                else
                {
                    TRACEDATA("BLE Rx 2", (uint8_t *)msg.msgBody, msg.shortParam);
                }
                vPortFree(msg.msgBody);
                break;
#endif
            case MSG_INIT_DATA3:
                mOnConnect.store((onBLEConnect *)msg.msgBody, std::memory_order_release);
                break;
            case MSG_SET_ADV_DATA:
                // Set advertising data
                lock();
                if (mManufacturerData != nullptr)
                    vPortFree(mManufacturerData);
                mManufacturerData = (uint8_t *)msg.msgBody;
                mManufacturerDataSize = msg.shortParam;
                unlock();
                if ((mMode.load(std::memory_order_acquire) == EBTMode::Data) && (!mConnect.load()) && (ble_hs_synced()))
                {
#ifdef CONFIG_BT_NIMBLE_EXT_ADV
                    ble_gap_ext_adv_stop(1);
#else
                    ble_gap_adv_stop();
#endif
                    ble_advertise_data();
                }
                break;
            case MSG_END_TASK:
                goto endTask;
            default:
                TRACE_WARNING("CBTTask:unknown message", msg.msgID);
                break;
            }
#ifndef CONFIG_FREERTOS_CHECK_STACKOVERFLOW_NONE
            UBaseType_t m2 = uxTaskGetStackHighWaterMark2(nullptr);
            if (m2 != m1)
            {
                m1 = m2;
                TDEC("free bttask stack", m2);
            }
#endif
        }
        sendWaiting();
    }
endTask:
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
    // Таймер сканера гасим ДО deinit_bt(): остановка nimble при активном скане
    // занимает заметное время, очередь задачи в это время не разгребается и
    // забивается отчётами скана. Оставленный на этот период таймер успевает
    // выстрелить и упереться в переполненную очередь, а сразу после выхода из
    // run() очередь и сам объект задачи удаляются.
    mBeaconTimer.reset();
#endif
    deinit_bt();
    dropWaiting();
    if (mManufacturerData != nullptr)
        vPortFree(mManufacturerData);
    while (getMessage(&msg, 0))
    {
        switch (msg.msgID)
        {
#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
        case MSG_WRITE_DATA2:
        case MSG_READ_DATA2:
#endif
#ifdef CONFIG_BLE_DATA_IBEACON_SCAN
        case MSG_BEACON_DATA:
        case MSG_MAC_DATA:
#endif
        case MSG_READ_DATA:
        case MSG_SET_ADV_DATA:
            vPortFree(msg.msgBody);
            break;
        default:
            break;
        }
    }
}

/**
 * @brief Send data via BLE
 *
 * The data is put into mTxQueue, where it waits until the stack is able to take it.
 *
 * @param data Pointer to data
 * @param size Data size
 * @param xTicksToWait Wait time for a place in the transmit queue
 * @return true if successful, false if error
 */
bool CBTTask::sendData(uint8_t *data, size_t size, TickType_t xTicksToWait)
{
    if ((data == nullptr) || (size == 0) || (size > UINT16_MAX) || (mTxQueue == nullptr) || !CBaseTask::isRun())
        return false;

    STaskMessage msg;
    uint8_t *dt = allocNewMsg(&msg, MSG_WRITE_DATA, static_cast<uint16_t>(size), true);
    if (dt == nullptr)
        return false;
    std::memcpy(dt, data, size);
    if (xQueueSend(mTxQueue, &msg, xTicksToWait) != pdPASS)
    {
        vPortFree(dt);
        return false;
    }
    // Wake the task up. If its queue is full, the task is running and will see the data anyway.
    sendCmd(MSG_WRITE_DATA);
    return true;
}

#ifdef CONFIG_BLE_DATA_SECOND_CHANNEL
/**
 * @brief Send data via the second BLE channel
 * @param data Pointer to data
 * @param size Data size
 * @param index Data index
 * @param xTicksToWait Wait time
 * @return true if successful, false if error
 */
bool CBTTask::sendData2(uint8_t *data, size_t size, uint16_t index, TickType_t xTicksToWait)
{
    if ((data == nullptr) || (size == 0) || (size > (UINT16_MAX - 2)) || !CBaseTask::isRun())
        return false;

    STaskMessage msg;
    uint8_t *dt = allocNewMsg(&msg, MSG_WRITE_DATA2, static_cast<uint16_t>(size + 2), true);
    if (dt == nullptr)
        return false;
    std::memcpy(&dt[2], data, size);
    dt[0] = (uint8_t)index;
    dt[1] = (uint8_t)(index >> 8);
    return sendMessage(&msg, xTicksToWait, true);
}
#endif

/**
 * @brief Set manufacturer data for advertising
 * @param data Pointer to data
 * @param size Data size
 * @param xTicksToWait Wait time
 * @return true if successful, false if error
 */
bool CBTTask::setManufacturerData(uint8_t *data, size_t size, TickType_t xTicksToWait)
{
    if (!CBaseTask::isRun())
        return false;
    if (size > 255)
        return false;
    if ((data == nullptr) && (size > 0))
        return false;

    STaskMessage msg{};
    if ((data != nullptr) && (size > 0))
    {
        uint8_t *dt = allocNewMsg(&msg, MSG_SET_ADV_DATA, static_cast<uint16_t>(size), true);
        if (dt == nullptr)
            return false;
        std::memcpy(dt, data, size);
    }
    else
    {
        msg.msgID = MSG_SET_ADV_DATA;
        msg.msgBody = nullptr;
        msg.shortParam = 0;
    }
    return sendMessage(&msg, xTicksToWait, true);
}
#endif
