/*
 * SwarmComm.h
 *
 * Dual-Transport (ESP-NOW 802.11 Broadcast + nRF24L01+ Radio) Swarm Protocol.
 *
 * Key upgrades over original implementation:
 *   1. Lock-free ring buffer (MAX_RX_QUEUE = 16) eliminates multi-peer packet overwrite
 *   2. Compact 26-byte CRC-8 protected SwarmPacket carrying health, battery, 2-D pose,
 *      consensus vote, election term, and Master->Slave formation navigation commands
 *   3. Native ESP-NOW connectionless broadcast scaling beyond nRF24's 6-pipe limit
 *      with promiscuous 802.11 RSSI capture for real link-quality & proximity estimation
 */

#ifndef SWARM_COMM_H
#define SWARM_COMM_H

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include "LeaderElection.h"

#define MAX_RX_QUEUE 16

enum SwarmNavCommand : uint8_t {
    CMD_IDLE           = 0,
    CMD_CRUISE_HEADING = 1,
    CMD_FORMATION_V    = 2,
    CMD_AVOID_OBSTACLE = 3,
    CMD_EMERGENCY_STOP = 4
};

struct MasterCommand {
    SwarmNavCommand cmdType;
    float           targetYawDeg;
    uint8_t         targetSpeedPwm;

    MasterCommand()
        : cmdType(CMD_FORMATION_V), targetYawDeg(0.0f), targetSpeedPwm(170) {}
};

// 26-byte over-the-air frame (fits well inside nRF24's 32-byte limit & ESP-NOW's 250-byte limit)
struct __attribute__((packed)) SwarmPacket {
    uint8_t  senderId;                        // 1 B
    uint8_t  leaderId;                        // 1 B: active leader recognised by sender
    uint8_t  votedLeaderId;                   // 1 B: sender's consensus vote
    uint16_t electionTerm;                    // 2 B: monotonic election term
    uint8_t  sensorHealthPacked[NUM_SENSORS]; // 5 B: health * 200
    uint8_t  batteryPacked;                   // 1 B: battery % * 2
    uint8_t  flags;                           // 1 B: bit0 = hasPose, bits1..3 = cmdType
    int16_t  posX_cm;                         // 2 B: local ENU X in centimetres (-327m..+327m)
    int16_t  posY_cm;                         // 2 B: local ENU Y in centimetres
    int16_t  cmdYaw_cdeg;                     // 2 B: commanded yaw * 100 (-18000..+18000)
    uint8_t  cmdSpeedPwm;                     // 1 B: commanded PWM [0..255]
    uint16_t sequenceNum;                     // 2 B: deduplication sequence counter
    uint8_t  crc8;                            // 1 B: CRC-8/MAXIM integrity check
    // Total = 22 bytes!

    static uint8_t computeCRC8(const uint8_t* bytes, size_t len) {
        uint8_t crc = 0x00;
        for (size_t i = 0; i < len; i++) {
            crc ^= bytes[i];
            for (uint8_t b = 0; b < 8; b++) {
                crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
            }
        }
        return crc;
    }

    void packFrom(const RobotScoreData& data,
                  uint8_t activeLeader,
                  const MasterCommand& cmd,
                  uint16_t seq) {
        senderId      = data.robotId;
        leaderId      = activeLeader;
        votedLeaderId = data.votedLeaderId;
        electionTerm  = data.electionTerm;
        for (int i = 0; i < NUM_SENSORS; i++) {
            sensorHealthPacked[i] = (uint8_t)(constrain(data.sensorHealth[i], 0.0f, 1.0f) * 200.0f);
        }
        batteryPacked = (uint8_t)(constrain(data.batteryLevel, 0.0f, 100.0f) * 2.0f);
        flags = (data.hasPose ? 0x01 : 0x00) | (((uint8_t)cmd.cmdType & 0x07) << 1);
        posX_cm = (int16_t)constrain(data.posX * 100.0f, -32000.0f, 32000.0f);
        posY_cm = (int16_t)constrain(data.posY * 100.0f, -32000.0f, 32000.0f);
        cmdYaw_cdeg = (int16_t)constrain(cmd.targetYawDeg * 100.0f, -18000.0f, 18000.0f);
        cmdSpeedPwm = cmd.targetSpeedPwm;
        sequenceNum = seq;
        crc8 = computeCRC8((const uint8_t*)this, sizeof(SwarmPacket) - 1);
    }

    bool isValidCRC() const {
        return crc8 == computeCRC8((const uint8_t*)this, sizeof(SwarmPacket) - 1);
    }

    RobotScoreData toScoreData() const {
        RobotScoreData d;
        d.robotId = senderId;
        d.reportedLeaderId = leaderId;
        d.votedLeaderId = votedLeaderId;
        d.electionTerm = electionTerm;
        for (int i = 0; i < NUM_SENSORS; i++) {
            d.sensorHealth[i] = sensorHealthPacked[i] / 200.0f;
        }
        d.batteryLevel = batteryPacked / 2.0f;
        d.hasPose = (flags & 0x01) != 0;
        d.posX = posX_cm * 0.01f;
        d.posY = posY_cm * 0.01f;
        d.lastSeqNum = sequenceNum;
        d.isAlive = true;
        d.lastHeartbeatMs = millis();
        return d;
    }

    MasterCommand toMasterCommand() const {
        MasterCommand c;
        c.cmdType = (SwarmNavCommand)((flags >> 1) & 0x07);
        c.targetYawDeg = cmdYaw_cdeg * 0.01f;
        c.targetSpeedPwm = cmdSpeedPwm;
        return c;
    }
};

struct QueuedRxFrame {
    SwarmPacket packet;
    int8_t      rssiDbm;
};

class SwarmComm {
public:
    SwarmComm(uint8_t cePin, uint8_t csnPin);

    bool begin(uint8_t myRobotId, uint8_t swarmSize, uint8_t transportMode = 2);
    void setBroadcastInterval(unsigned long intervalMs);

    // Transmits periodically and drains radio hardware into the RX ring buffer
    void update(const RobotScoreData& myData,
                uint8_t currentLeader,
                const MasterCommand& masterCmd);

    // Pop next validated frame from RX ring buffer (returns true if popped)
    bool popReceived(SwarmPacket& outPacket, int8_t& outRssiDbm);

    // Latest navigation command received from the active Master
    const MasterCommand& getLeaderCommand() const { return _lastLeaderCmd; }
    void recordLeaderCommand(uint8_t activeLeaderId, const SwarmPacket& pkt);

    unsigned long getTxCount() const   { return _txCount; }
    unsigned long getRxCount() const   { return _rxCount; }
    unsigned long getFailCount() const { return _failCount; }
    unsigned long getCrcDropCount() const { return _crcDropCount; }

    void enqueueFromISR(const SwarmPacket& pkt, int8_t rssiDbm);
    void printStatus() const;

    static SwarmComm* activeInstance;

private:
    bool initNRF24();
    bool initESPNOW();
    void pollNRF24(const RobotScoreData& myData, uint8_t currentLeader, const MasterCommand& cmd);
    void broadcastNRF24(const SwarmPacket& txPkt);
    void broadcastESPNOW(const SwarmPacket& txPkt);

    RF24          _radio;
    uint8_t       _myId;
    uint8_t       _swarmSize;
    uint8_t       _transportMode;
    bool          _nrfOk;
    bool          _espNowOk;
    uint16_t      _seqNum;
    unsigned long _broadcastIntervalMs;
    unsigned long _lastBroadcastMs;

    unsigned long _txCount;
    unsigned long _rxCount;
    unsigned long _failCount;
    unsigned long _crcDropCount;

    volatile uint8_t _qHead;
    volatile uint8_t _qTail;
    QueuedRxFrame    _rxQueue[MAX_RX_QUEUE];
    MasterCommand    _lastLeaderCmd;

    static const uint8_t PIPE_ADDRESSES[][6];
    static const uint8_t ESPNOW_BROADCAST_MAC[6];
};

#endif // SWARM_COMM_H
