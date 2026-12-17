
#include "WandRadio.h"
#include "Globals.h"


std::atomic<uint32_t> WandRadio::txAccepted_{0};
std::atomic<uint32_t> WandRadio::txRejected_{0};
std::atomic<uint32_t> WandRadio::txDelivered_{0};
std::atomic<uint32_t> WandRadio::txFailed_{0};


bool WandRadio::begin(const uint8_t panelMac[6]) {
    memcpy(peerMac, panelMac, 6);

    // ESP-NOW can operate through the station interface.
    WiFi.mode(WIFI_STA);

    Serial.print("Wand WiFi MAC: ");
    Serial.println(WiFi.macAddress());

    // Initialize ESP-NOW.
    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW initialization failed.");
        return false;
    }

    // Optional, but very useful while bringing the link up.
    if (esp_now_register_send_cb(onDataSent) != ESP_OK) {
        Serial.println("ESP-NOW send callback registration failed.");
        return false;
    }

    // Describe the PixelPanel as our peer.
    esp_now_peer_info_t peerInfo{};
    memcpy(peerInfo.peer_addr, peerMac, 6);

    // Channel 0 means use the current WiFi channel.
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("Failed to add PixelPanel ESP-NOW peer.");
        return false;
    }
    initialized = true;
    Serial.println("ESP-NOW initialized.");
    return true;
}

bool WandRadio::send(const WandPacket &wandPacket) {
    if (!initialized) {
        return false;
    }

    esp_err_t result = esp_now_send(
                           peerMac, 
                           reinterpret_cast<const uint8_t*>(&wandPacket),
                           sizeof(wandPacket));
    if (result == ESP_OK) {
        ++txAccepted_;
    } else {
        ++txRejected_;
    }

    if (DEBUG_PRINT == 4 && result != ESP_OK) {
        Serial.printf("%lu ESP-NOW: %s (0x%x)\n", millis(),
                  esp_err_to_name(result), static_cast<unsigned>(result));
    }

    return result == ESP_OK;
}

void WandRadio::printLocalMac() const {
    Serial.print("Local MAC: ");
    Serial.println(WiFi.macAddress());
}

void WandRadio::onDataSent( const uint8_t *macAddr, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) {
        ++txDelivered_;
    } else {
        ++txFailed_;
    }
}

void WandRadio::printStats() const {
    const uint32_t accepted = txAccepted_.load();
    const uint32_t rejected = txRejected_.load();
    const uint32_t delivered = txDelivered_.load();
    const uint32_t failed = txFailed_.load();

    const uint32_t completed = delivered + failed;

    const float successRate = completed > 0
        ? 100.0f * delivered / completed
        : 0.0f;

    Serial.printf(
        "TX: accepted=%lu rejected=%lu "
        "delivered=%lu failed=%lu success=%.2f%%\n",
        accepted, rejected, delivered, failed,
        successRate);
}