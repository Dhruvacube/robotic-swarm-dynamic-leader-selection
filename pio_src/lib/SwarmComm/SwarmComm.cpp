/*
 * SwarmComm.cpp
 *
 * Dual-transport (ESP-NOW + nRF24L01+) swarm communication with ring-buffered
 * RX queue, CRC-8 frame verification, and 802.11 promiscuous RSSI capture.
 */

#include "SwarmComm.h"
#include <string.h>

#if defined(ESP32)
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#if __has_include(<esp_idf_version.h>)
#include <esp_idf_version.h>
#endif
#endif

SwarmComm* SwarmComm::activeInstance = nullptr;

const uint8_t SwarmComm::PIPE_ADDRESSES[][6] = {
    "Swrm0", "Swrm1", "Swrm2", "Swrm3", "Swrm4", "Swrm5"
};

const uint8_t SwarmComm::ESPNOW_BROADCAST_MAC[6] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

#if defined(ESP32)
#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
// ESP-IDF v5+ / Arduino-ESP32 v3.x provides per-frame rx_ctrl->rssi directly in esp_now_recv_info_t!
static void onEspNowRecv(const esp_now_recv_info_t* recvInfo, const uint8_t* incomingData, int len) {
    if (SwarmComm::activeInstance == nullptr || recvInfo == nullptr) return;
    if (len != (int)sizeof(SwarmPacket)) return;

    int8_t rssi = (recvInfo->rx_ctrl != nullptr) ? (int8_t)recvInfo->rx_ctrl->rssi : -55;
    SwarmPacket pkt;
    memcpy(&pkt, incomingData, sizeof(SwarmPacket));
    SwarmComm::activeInstance->enqueueFromISR(pkt, rssi);
}
#else
static volatile int8_t g_lastPromiscRssi = -55;

static void wifiPromiscuousSniffer(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA) return;
    const wifi_promiscuous_pkt_t* pkt = (const wifi_promiscuous_pkt_t*)buf;
    g_lastPromiscRssi = pkt->rx_ctrl.rssi;
}

static void onEspNowRecv(const uint8_t* /*mac*/, const uint8_t* incomingData, int len) {
    if (SwarmComm::activeInstance == nullptr) return;
    if (len != (int)sizeof(SwarmPacket)) return;

    SwarmPacket pkt;
    memcpy(&pkt, incomingData, sizeof(SwarmPacket));
    SwarmComm::activeInstance->enqueueFromISR(pkt, g_lastPromiscRssi);
}
#endif
#endif

SwarmComm::SwarmComm(uint8_t cePin, uint8_t csnPin)
    : _radio(cePin, csnPin),
      _myId(0), _swarmSize(1), _transportMode(2),
      _nrfOk(false), _espNowOk(false), _seqNum(0),
      _broadcastIntervalMs(200), _lastBroadcastMs(0),
      _txCount(0), _rxCount(0), _failCount(0), _crcDropCount(0),
      _qHead(0), _qTail(0) {
    SwarmComm::activeInstance = this;
}

bool SwarmComm::begin(uint8_t myRobotId, uint8_t swarmSize, uint8_t transportMode) {
    _myId = myRobotId;
    _swarmSize = min(swarmSize, (uint8_t)MAX_SWARM_SIZE);
    _transportMode = transportMode;

    if (_transportMode == 1 || _transportMode == 2) {
        _espNowOk = initESPNOW();
    }
    if (_transportMode == 0 || _transportMode == 2) {
        _nrfOk = initNRF24();
    }

    _lastBroadcastMs = millis();
    return (_espNowOk || _nrfOk);
}

bool SwarmComm::initESPNOW() {
#if defined(ESP32)
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
#if !(defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)))
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_promiscuous_rx_cb(&wifiPromiscuousSniffer);
#endif

    if (esp_now_init() != ESP_OK) {
        Serial.println(F("[SwarmComm] ESP-NOW init FAIL"));
        return false;
    }
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, ESPNOW_BROADCAST_MAC, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (!esp_now_is_peer_exist(ESPNOW_BROADCAST_MAC)) {
        if (esp_now_add_peer(&peerInfo) != ESP_OK) {
            Serial.println(F("[SwarmComm] ESP-NOW broadcast peer FAIL"));
            return false;
        }
    }
    Serial.println(F("[SwarmComm] ESP-NOW mesh broadcast OK"));
    return true;
#else
    return false;
#endif
}

bool SwarmComm::initNRF24() {
    if (!_radio.begin()) {
        Serial.println(F("[SwarmComm] nRF24 hardware not detected"));
        return false;
    }
    uint8_t nrfNodes = min(_swarmSize, (uint8_t)6);
    _radio.setPALevel(RF24_PA_LOW);
    _radio.setDataRate(RF24_1MBPS);
    _radio.setChannel(108);
    _radio.enableDynamicPayloads();
    _radio.enableAckPayload();
    _radio.setRetries(2, 3);

    if (_myId < 6) {
        _radio.openWritingPipe(PIPE_ADDRESSES[_myId]);
    }
    uint8_t pipeIdx = 1;
    for (uint8_t i = 0; i < nrfNodes; i++) {
        if (i != _myId && pipeIdx <= 5) {
            _radio.openReadingPipe(pipeIdx, PIPE_ADDRESSES[i]);
            pipeIdx++;
        }
    }
    _radio.startListening();
    Serial.println(F("[SwarmComm] nRF24L01+ radio OK"));
    return true;
}

void SwarmComm::setBroadcastInterval(unsigned long intervalMs) {
    _broadcastIntervalMs = intervalMs;
}

void SwarmComm::enqueueFromISR(const SwarmPacket& pkt, int8_t rssiDbm) {
    if (pkt.senderId == _myId) return;
    if (!pkt.isValidCRC()) {
        _crcDropCount++;
        return;
    }
    uint8_t nextHead = (uint8_t)((_qHead + 1) % MAX_RX_QUEUE);
    if (nextHead == _qTail) {
        // Drop oldest frame on overflow so newest state always wins
        _qTail = (uint8_t)((_qTail + 1) % MAX_RX_QUEUE);
    }
    _rxQueue[_qHead].packet = pkt;
    _rxQueue[_qHead].rssiDbm = rssiDbm;
    _qHead = nextHead;
    _rxCount++;
}

void SwarmComm::pollNRF24(const RobotScoreData& myData,
                          uint8_t currentLeader,
                          const MasterCommand& cmd) {
    if (!_nrfOk) return;

    uint8_t pipe;
    while (_radio.available(&pipe)) {
        SwarmPacket rxPkt;
        _radio.read(&rxPkt, sizeof(SwarmPacket));
        // Estimate pseudo-RSSI via RPD (-50 dBm strong, -72 dBm weak)
        int8_t rssiEst = _radio.testRPD() ? -50 : -72;
        enqueueFromISR(rxPkt, rssiEst);

        SwarmPacket ackPkt;
        ackPkt.packFrom(myData, currentLeader, cmd, _seqNum);
        _radio.writeAckPayload(pipe, &ackPkt, sizeof(SwarmPacket));
    }
}

void SwarmComm::broadcastESPNOW(const SwarmPacket& txPkt) {
#if defined(ESP32)
    if (!_espNowOk) return;
    esp_err_t res = esp_now_send(ESPNOW_BROADCAST_MAC,
                                 (const uint8_t*)&txPkt,
                                 sizeof(SwarmPacket));
    if (res == ESP_OK) {
        _txCount++;
    } else {
        _failCount++;
    }
#else
    (void)txPkt;
#endif
}

void SwarmComm::broadcastNRF24(const SwarmPacket& txPkt) {
    if (!_nrfOk || _myId >= 6) return;

    uint8_t nrfNodes = min(_swarmSize, (uint8_t)6);
    _radio.stopListening();
    for (uint8_t i = 0; i < nrfNodes; i++) {
        if (i == _myId) continue;
        _radio.openWritingPipe(PIPE_ADDRESSES[i]);
        if (_radio.write(&txPkt, sizeof(SwarmPacket))) {
            _txCount++;
            while (_radio.isAckPayloadAvailable()) {
                SwarmPacket ackPkt;
                _radio.read(&ackPkt, sizeof(SwarmPacket));
                int8_t rssiEst = _radio.testRPD() ? -50 : -72;
                enqueueFromISR(ackPkt, rssiEst);
            }
        } else {
            _failCount++;
        }
    }
    _radio.openWritingPipe(PIPE_ADDRESSES[_myId]);
    _radio.startListening();
}

void SwarmComm::update(const RobotScoreData& myData,
                       uint8_t currentLeader,
                       const MasterCommand& masterCmd) {
    unsigned long now = millis();
    pollNRF24(myData, currentLeader, masterCmd);

    if (now - _lastBroadcastMs >= _broadcastIntervalMs) {
        _lastBroadcastMs = now;
        _seqNum++;

        SwarmPacket txPkt;
        txPkt.packFrom(myData, currentLeader, masterCmd, _seqNum);

        if (_espNowOk) broadcastESPNOW(txPkt);
        if (_nrfOk)    broadcastNRF24(txPkt);
    }
}

bool SwarmComm::popReceived(SwarmPacket& outPacket, int8_t& outRssiDbm) {
    if (_qTail == _qHead) return false;
    outPacket  = _rxQueue[_qTail].packet;
    outRssiDbm = _rxQueue[_qTail].rssiDbm;
    _qTail = (uint8_t)((_qTail + 1) % MAX_RX_QUEUE);
    return true;
}

void SwarmComm::recordLeaderCommand(uint8_t activeLeaderId, const SwarmPacket& pkt) {
    if (pkt.senderId == activeLeaderId) {
        _lastLeaderCmd = pkt.toMasterCommand();
    }
}

void SwarmComm::printStatus() const {
    Serial.print(F("[SwarmComm] TX="));
    Serial.print(_txCount);
    Serial.print(F(" RX="));
    Serial.print(_rxCount);
    Serial.print(F(" FAIL="));
    Serial.print(_failCount);
    Serial.print(F(" CRC_DROP="));
    Serial.println(_crcDropCount);
}
