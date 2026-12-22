/*!
    \file
    \brief BLE Location.
    \authors Bliznets R.A.(r.bliznets@gmail.com)
    \version 1.0.0.0
    \date 16.09.2025
*/
#include "CMacStore.h"
#include <climits>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include "esp_log.h"

#if CONFIG_LOG_DEFAULT_LEVEL > 2
static const char *TAG = "CMacStore"; ///< Tag for logging
#endif

static constexpr size_t kMaxStoreEntries = 255;

/**
 * @brief Constructor for the CMacStore class
 *
 * Initializes the MAC address and iBeacon data storage with the given parameters.
 * It ensures that at least one of the tracking modes (iBeacon or MAC) is enabled.
 * Allocates memory for four lists: two for storing data from the previous scan (old)
 * and two for storing data from the current scan (new).
 *
 * @param beacon Flag to enable iBeacon tracking
 * @param mac Flag to enable MAC address tracking
 * @param white Pointer to the MAC address whitelist (can be nullptr).
 *              If provided, only MAC addresses in this list will be stored.
 */
CMacStore::CMacStore(bool beacon, bool mac, CMacStoreList<std::array<uint8_t, 6>> *white) : mBeaconEnable(beacon), mMacEnable(mac), mWhiteList(white)
{
    // Check that at least one mode is enabled. This is a critical requirement.
    assert(beacon || mac);
}

/**
 * @brief Add iBeacon data to the storage
 *
 * Adds information about a found iBeacon to the list of new data (mNewBeacons),
 * if iBeacon tracking is enabled (mBeaconEnable is true).
 * The data is copied into the list.
 *
 * @param[in] data Pointer to the SBeacon structure containing the iBeacon information.
 *                 This pointer is expected to be valid and pointing to a complete SBeacon object.
 */
void CMacStore::addBeacon(SBeacon *data)
{
    if (!mBeaconEnable || (data == nullptr))
        return;

    auto it = std::find(mNewBeacons.begin(), mNewBeacons.end(), *data);
    if (it != mNewBeacons.end())
    {
        it->rssi = data->rssi;
        it->power = data->power;
        return;
    }
    if (mNewBeacons.size() < kMaxStoreEntries)
    {
        mNewBeacons.push_back(*data);
    }
}

/**
 * @brief Add MAC address to the storage
 *
 * Adds a MAC address and its RSSI value to the list of new data (mNewMacs),
 * if MAC address tracking is enabled (mMacEnable is true).
 * If a whitelist (mWhiteList) is provided, the MAC address is only added if it exists in the whitelist.
 * The data is copied into the list.
 *
 * @param[in] mac Pointer to the SMac structure containing the MAC address and RSSI.
 *                This pointer is expected to be valid and pointing to a complete SMac object.
 */
void CMacStore::addMac(SMac *mac)
{
    if (!mMacEnable || (mac == nullptr))
        return;

    // Check if there is a whitelist configured
    if (mWhiteList != nullptr)
    {
        if (std::find(mWhiteList->begin(), mWhiteList->end(), mac->mac) == mWhiteList->end())
            return;
    }

    auto it = std::find(mNewMacs.begin(), mNewMacs.end(), *mac);
    if (it != mNewMacs.end())
    {
        it->rssi = mac->rssi;
        return;
    }
    if (mNewMacs.size() < kMaxStoreEntries)
    {
        mNewMacs.push_back(*mac);
    }
}

/**
 * @brief Calculate changes in scan data
 *
 * Compares the data from the current scan (mNewMacs, mNewBeacons) with the data from
 * the previous scan (mOldMacs, mOldBeacons). It checks for additions and removals.
 * If any changes are detected, it swaps the old and new lists (so the new data becomes the old data
 * for the next comparison) and returns true. The new lists are cleared ready for the next scan.
 *
 * @return true if changes (additions or removals) are detected between the old and new scans,
 *         false if the sets of MAC addresses and iBeacons are identical.
 */
namespace
{

template <typename T>
bool syncDeviceList(CMacStoreList<T> &oldList, CMacStoreList<T> &newList)
{
    bool changed = false;
    for (const auto &var : oldList)
    {
        if (std::find(newList.begin(), newList.end(), var) == newList.end())
        {
            changed = true;
            break;
        }
    }
    if (!changed)
    {
        for (const auto &var : newList)
        {
            if (std::find(oldList.begin(), oldList.end(), var) == oldList.end())
            {
                changed = true;
                break;
            }
        }
    }
    if (changed)
        std::swap(oldList, newList);
    newList.clear();
    return changed;
}

} // namespace

bool CMacStore::calculate()
{
    bool res = false;
    if (mBeaconEnable)
        res |= syncDeviceList(mOldBeacons, mNewBeacons);
    if (mMacEnable)
        res |= syncDeviceList(mOldMacs, mNewMacs);
    return res;
}

#if CONFIG_LOG_DEFAULT_LEVEL > 2
/**
 * @brief Debug output of data
 *
 * Prints information about the MAC addresses and iBeacons stored in the 'old' lists
 * (mOldMacs, mOldBeacons) to the ESP log. This is useful for debugging and verifying
 * the data collection and comparison logic.
 */
void CMacStore::debug()
{
    ESP_LOGI(TAG, "== olds ==");
    // Print information about MAC addresses from the previous scan
    for (auto &var : mOldMacs)
    {
        ESP_LOGW(TAG, "mac rssi:%d dBm", var.rssi); // Log RSSI value
        ESP_LOG_BUFFER_HEX(TAG, var.mac.data(), 6); // Log the 6-byte MAC address in hex
    }

    // Print information about iBeacons from the previous scan
    for (auto &var : mOldBeacons)
    {
        ESP_LOGE(TAG, "Beacon %d:%d rssi:%d dBm, pwr: %d dBm", var.major, var.minor, var.rssi, var.power);
        ESP_LOG_BUFFER_HEX(TAG, var.uuid.data(), 16); // Log the 16-byte UUID in hex
    }
}
#endif

/**
 * @brief Get serialized data
 *
 * Forms a binary buffer containing data about the devices found in the *previous* scan
 * (stored in mOldMacs and mOldBeacons). The buffer format is:
 * [format id: 1 byte][MAC count: 1 byte][MAC entries: N * 7 bytes][Beacon count: 1 byte][Beacon entries: M * 22 bytes].
 * The caller is responsible for freeing the returned buffer using delete[].
 *
 * @param[out] size Reference to a uint16_t where the size of the allocated buffer will be stored.
 * @return Pointer to the allocated data buffer (needs to be freed with delete[] by the caller),
 *         or nullptr if no data is available (size would be 3 in that case).
 */
uint8_t *CMacStore::getData(uint16_t &size)
{
    // Calculate the total size of the output buffer in size_t to prevent uint16_t overflow:
    // 3 bytes header (format id + MAC count + Beacon count, always written below)
    //               + (number of MACs in old list * 7 bytes per MAC [6 for addr + 1 for RSSI])
    //               + (number of iBeacons in old list * 22 bytes per Beacon [16 UUID + 2 Major + 2 Minor + 1 Pwr + 1 RSSI])
    const size_t macCount = std::min<size_t>(mOldMacs.size(), kMaxStoreEntries);
    const size_t beaconCount = std::min<size_t>(mOldBeacons.size(), kMaxStoreEntries);
    const size_t totalSize = 3 + (macCount * 7) + (beaconCount * 22);

    // If there is no actual device data (only the 3-byte header) or size overflows uint16_t, return nullptr
    if ((totalSize == 3) || (totalSize > UINT16_MAX))
    {
        size = 0;
        return nullptr;
    }
    size = static_cast<uint16_t>(totalSize);

    // Allocate memory for the data buffer based on the calculated size
    uint8_t *data = new uint8_t[size];

    // Form the header at the beginning of the buffer
    data[0] = 0x08;                           // Data format identifier (arbitrary, defined by application protocol)
    data[1] = static_cast<uint8_t>(macCount); // Number of MAC addresses included in the buffer

    size_t index = 2; // Index for writing data into the buffer

    // Copy MAC address data into the buffer
    size_t writtenMacs = 0;
    for (const auto &var : mOldMacs)
    {
        if (writtenMacs >= macCount)
            break;
        std::memcpy(&data[index], var.mac.data(), 6); // Copy the 6-byte MAC address
        index += 6;                                   // Move index forward by 6 bytes
        data[index] = static_cast<uint8_t>(var.rssi); // Copy the RSSI value (cast to uint8_t)
        index++;                                      // Move index forward by 1 byte
        ++writtenMacs;
    }

    data[index] = static_cast<uint8_t>(beaconCount); // Number of iBeacons included in the buffer
    index++;

    // Copy iBeacon data into the buffer
    size_t writtenBeacons = 0;
    for (const auto &var : mOldBeacons)
    {
        if (writtenBeacons >= beaconCount)
            break;
        std::memcpy(&data[index], var.uuid.data(), 16); // Copy the 16-byte UUID
        index += 16;                                    // Move index forward by 16 bytes
        std::memcpy(&data[index], &var.major, 2);       // Copy the 2-byte Major number (assumes little-endian storage in buffer)
        index += 2;                                     // Move index forward by 2 bytes
        std::memcpy(&data[index], &var.minor, 2);       // Copy the 2-byte Minor number (assumes little-endian storage in buffer)
        index += 2;                                     // Move index forward by 2 bytes
        data[index] = static_cast<uint8_t>(var.power);  // Copy the power value (cast to uint8_t)
        index++;                                        // Move index forward by 1 byte
        data[index] = static_cast<uint8_t>(var.rssi);   // Copy the RSSI value (cast to uint8_t)
        index++;                                        // Move index forward by 1 byte
        ++writtenBeacons;
    }

    return data; // Return the pointer to the allocated buffer
}

/**
 * @brief Get stored data as a JSON array
 *
 * Converts the data stored in the 'old' lists (mOldMacs, mOldBeacons) into a JSON array.
 * Each MAC address and iBeacon is represented as an individual JSON object within the array.
 *
 * @return A nlohmann::json object containing an array of device data.
 */
json CMacStore::getJSON()
{
    json beacon = json::array(); // Initialize the root JSON array

    // Process MAC addresses from the old list
    for (const auto &var : mOldMacs)
    {
        json j;               // Create a JSON object for this MAC entry
        std::string str = ""; // String to hold the MAC address in hex format
        char tmp[4];          // Temporary buffer for sprintf (e.g., "AA\0")
        // Convert each byte of the MAC address to a two-digit hex string
        for (const auto &x : var.mac)
        {
            std::snprintf(tmp, sizeof(tmp), "%02x", x); // Format byte as two-digit hex (e.g., 255 -> "ff")
            str += tmp;                   // Append to the full MAC string
        }
        j["mac"] = str;       // Add the formatted MAC string to the JSON object
        j["rssi"] = var.rssi; // Add the RSSI value
        beacon.push_back(j);  // Add this MAC's JSON object to the main array
    }

    // Process iBeacons from the old list
    for (const auto &var : mOldBeacons)
    {
        json j;               // Create a JSON object for this iBeacon entry
        std::string str = ""; // String to hold the UUID in hex format
        char tmp[4];          // Temporary buffer for sprintf
        // Convert each byte of the UUID to a two-digit hex string
        for (const auto &x : var.uuid)
        {
            std::snprintf(tmp, sizeof(tmp), "%02x", x); // Format byte as two-digit hex
            str += tmp;                   // Append to the full UUID string
        }
        j["uuid"] = str;        // Add the formatted UUID string to the JSON object
        j["major"] = var.major; // Add the Major number
        j["minor"] = var.minor; // Add the Minor number
        j["pwr"] = var.power;   // Add the power value
        j["rssi"] = var.rssi;   // Add the RSSI value
        beacon.push_back(j);    // Add this iBeacon's JSON object to the main array
    }

    return beacon; // Return the complete JSON array
}

/**
 * @brief Parse binary data buffer into a JSON array
 *
 * Takes a binary buffer previously created by getData() and converts it back into
 * a nlohmann::json array, reconstructing the MAC address and iBeacon information.
 *
 * @param data Pointer to the binary buffer (format: [format id][MAC count][MAC entries][beacon count][beacon entries]).
 * @return A nlohmann::json object containing an array of device data parsed from the buffer.
 */
json CMacStore::data2json(const uint8_t *data, size_t len)
{
    json beacon = json::array(); // Initialize the root JSON array
    if ((data == nullptr) || (len < 3))
        return beacon;

    const uint16_t szmac = data[1]; // Read the number of MAC addresses from the header (byte 1)
    size_t index = 2;               // MAC data follows immediately after the 2-byte format id/MAC count
    if ((static_cast<size_t>(szmac) * 7 + 1) > (len - index))
        return beacon;

    // Parse MAC address entries
    for (uint16_t i = 0; i < szmac; i++)
    {
        json j;               // Create a JSON object for this MAC entry
        std::string str;      // String to hold the MAC address in hex format
        str.reserve(12);
        char tmp[4];          // Temporary buffer for sprintf
        // Convert the next 6 bytes (the MAC address) to a hex string
        for (size_t k = 0; k < 6; k++)
        {
            std::snprintf(tmp, sizeof(tmp), "%02x", data[index + k]); // Format byte as two-digit hex
            str += tmp;                                               // Append to the full MAC string
        }
        j["mac"] = str;                                     // Add the formatted MAC string to the JSON object
        j["rssi"] = static_cast<int8_t>(data[index + 6]);   // Read the RSSI value and cast back to int8_t
        index += 7;                                         // Move index forward by 7 bytes (6 for MAC + 1 for RSSI)
        beacon.push_back(j);                                // Add this MAC's JSON object to the main array
    }

    // The iBeacon count byte follows right after the MAC entries, not at a fixed offset
    const uint16_t szgbeacon = data[index];
    index++;
    if ((static_cast<size_t>(szgbeacon) * 22) > (len - index))
        return beacon;

    // Parse iBeacon entries
    for (uint16_t i = 0; i < szgbeacon; i++)
    {
        json j;               // Create a JSON object for this iBeacon entry
        std::string str;      // String to hold the UUID in hex format
        str.reserve(32);
        char tmp[4];          // Temporary buffer for sprintf
        // Convert the next 16 bytes (the UUID) to a hex string
        for (size_t k = 0; k < 16; k++)
        {
            std::snprintf(tmp, sizeof(tmp), "%02x", data[index + k]); // Format byte as two-digit hex
            str += tmp;                                               // Append to the full UUID string
        }
        j["uuid"] = str; // Add the formatted UUID string to the JSON object
        // Read the Major number (2 bytes, little-endian format in buffer)
        j["major"] = static_cast<uint16_t>(data[index + 16]) | (static_cast<uint16_t>(data[index + 17]) << 8);
        // Read the Minor number (2 bytes, little-endian format in buffer)
        j["minor"] = static_cast<uint16_t>(data[index + 18]) | (static_cast<uint16_t>(data[index + 19]) << 8);
        j["pwr"] = static_cast<int8_t>(data[index + 20]);  // Read the power value and cast back to int8_t
        j["rssi"] = static_cast<int8_t>(data[index + 21]); // Read the RSSI value and cast back to int8_t
        index += 22;                            // Move index forward by 22 bytes (16 UUID + 2 Major + 2 Minor + 1 Pwr + 1 RSSI)
        beacon.push_back(j);                    // Add this iBeacon's JSON object to the main array
    }

    return beacon; // Return the complete JSON array reconstructed from the buffer
}

/**
 * @brief Clear the stored 'old' data lists.
 *
 * Empties the lists containing data from the previous scan (mOldBeacons and mOldMacs).
 * This is useful if you want to reset the stored state, for example, when starting a new tracking session.
 */
void CMacStore::clear()
{
    mOldBeacons.clear(); // Remove all elements from the old iBeacon list
    mOldMacs.clear();    // Remove all elements from the old MAC list
}
