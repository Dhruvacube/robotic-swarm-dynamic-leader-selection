/*
 * LeaderElection.h
 *
 * Decentralized Aerospace-Grade Dynamic Leader Selection Engine for ESP32.
 *
 * Implements:
 *   1. 4-factor composite MCDM scoring (Sensors + Centroid Proximity + Battery + RF Link)
 *   2. Real spatial centroid computation from peer (x, y) coordinates with RSSI fallback
 *   3. Adaptive mission-phase weight tuning & noise-aware optimal hysteresis tau*(sigma,Q,N)
 *   4. Distributed majority-vote consensus with monotonic election terms & split-brain healing
 *   5. Lightweight Byzantine / stuck-sensor reputation trust filtering
 */

#ifndef LEADER_ELECTION_H
#define LEADER_ELECTION_H

#include <Arduino.h>

#define MAX_SWARM_SIZE      16
#define NUM_SENSORS         5

enum SensorIndex {
    SENSOR_IMU        = 0,
    SENSOR_ULTRASONIC = 1,
    SENSOR_IR         = 2,
    SENSOR_GPS        = 3,
    SENSOR_ENCODER    = 4
};

struct SensorWeightProfile {
    float weights[NUM_SENSORS];

    SensorWeightProfile()
        : weights{0.20f, 0.15f, 0.10f, 0.30f, 0.25f} {}

    float normalise() {
        float sum = 0.0f;
        for (int i = 0; i < NUM_SENSORS; i++) sum += weights[i];
        if (sum > 1e-6f) {
            for (int i = 0; i < NUM_SENSORS; i++) weights[i] /= sum;
        }
        return sum;
    }
};

struct ElectionConfig {
    float alpha;                  // Sensor health weight
    float beta;                   // Centroid proximity weight
    float gamma;                  // Battery SoC weight
    float delta;                  // RF link quality weight
    float hysteresisThreshold;    // Baseline hysteresis margin tau
    float consensusQuorum;        // Required fraction of alive swarm votes [0.5 .. 1.0]
    float arenaRadiusM;           // Characteristic spatial decay scale (metres)
    bool  adaptiveHysteresis;     // Use analytical tau*(sigma, Q, N)
    bool  adaptiveWeights;        // Shift weights under battery drain / link loss
    float minEligibleTrust;       // Minimum reputation trust to become leader

    ElectionConfig()
        : alpha(0.45f), beta(0.20f), gamma(0.20f), delta(0.15f),
          hysteresisThreshold(0.075f), consensusQuorum(0.50f),
          arenaRadiusM(10.0f), adaptiveHysteresis(true),
          adaptiveWeights(true), minEligibleTrust(0.40f) {}
};

struct RobotScoreData {
    uint8_t       robotId;
    float         sensorHealth[NUM_SENSORS];
    float         batteryLevel;         // [0 .. 100]
    float         posX;                 // Local ENU X (metres)
    float         posY;                 // Local ENU Y (metres)
    bool          hasPose;              // True if peer reports valid odometry/GPS
    float         linkQuality;          // Normalised RSSI / PRR [0 .. 1]
    float         proximityScore;       // Computed centroid proximity [0 .. 1]
    float         trustScore;           // Byzantine reputation trust [0 .. 1]
    float         compositeScore;       // Effective leader score L_i * trust
    uint8_t       votedLeaderId;        // Candidate this robot currently votes for
    uint8_t       reportedLeaderId;     // Active leader reported by this peer
    uint16_t      electionTerm;         // Monotonic term counter
    uint16_t      lastSeqNum;           // Packet sequence number
    bool          isAlive;
    unsigned long lastHeartbeatMs;

    RobotScoreData()
        : robotId(0), batteryLevel(100.0f), posX(0.0f), posY(0.0f),
          hasPose(false), linkQuality(0.85f), proximityScore(0.5f),
          trustScore(1.0f), compositeScore(0.0f),
          votedLeaderId(0), reportedLeaderId(0),
          electionTerm(0), lastSeqNum(0),
          isAlive(false), lastHeartbeatMs(0) {
        for (int i = 0; i < NUM_SENSORS; i++) sensorHealth[i] = 0.0f;
    }
};

class LeaderElection {
public:
    LeaderElection();

    void begin(uint8_t myRobotId, uint8_t swarmSize);
    void setWeights(const SensorWeightProfile& profile);
    void setElectionConfig(const ElectionConfig& config);

    // Local state updates
    void updateSensorHealth(SensorIndex sensor, float health);
    void updateAllSensorHealth(const float health[NUM_SENSORS]);
    void updateBattery(float batteryPercent);
    void updateOwnPose(float xM, float yM);
    void updateOwnNoiseStd(float sigma);
    void updateProximity(float proximityScore); // Manual override if needed

    // Peer reception & Byzantine trust evaluation
    void updatePeerData(uint8_t peerId, const RobotScoreData& incoming, int8_t rssiDbm = -55);
    void markPeerAlive(uint8_t peerId, unsigned long timestampMs);

    // Core distributed election + majority-vote consensus
    uint8_t runElection();
    bool    amILeader() const;
    uint8_t getCurrentLeader() const   { return _currentLeader; }
    uint8_t getMyVote() const          { return _myVote; }
    uint16_t getElectionTerm() const   { return _electionTerm; }
    float   getEffectiveTau() const    { return _effectiveTau; }
    float   getMyScore() const         { return _robots[_myId].compositeScore; }
    float   getPeerScore(uint8_t id) const;
    const RobotScoreData& getPeerData(uint8_t id) const;
    const RobotScoreData& getMyData() const { return _robots[_myId]; }

    // Fault detection
    void    checkHeartbeats(unsigned long nowMs, unsigned long timeoutMs = 2500);
    uint8_t getAliveCount() const;
    uint32_t getTransitionCount() const { return _transitionCount; }

    void    printScores() const;

private:
    void  recomputeCentroidAndProximity();
    void  computeEffectiveWeights(float& a, float& b, float& g, float& d) const;
    float computeAnalyticalTau(uint8_t aliveCount) const;
    float computeSensorScore(const RobotScoreData& data) const;
    float computeCompositeScore(const RobotScoreData& data,
                                float a, float b, float g, float d) const;
    bool  tallyConsensusVotes(uint8_t candidateId, uint8_t aliveCount) const;
    void  evaluatePeerTrust(uint8_t peerId, const RobotScoreData& incoming);

    uint8_t             _myId;
    uint8_t             _swarmSize;
    uint8_t             _currentLeader;
    uint8_t             _myVote;
    uint16_t            _electionTerm;
    uint32_t            _transitionCount;
    bool                _leaderKnown;
    float               _noiseSigma;
    float               _effectiveTau;
    float               _centroidX;
    float               _centroidY;
    SensorWeightProfile _weights;
    ElectionConfig      _electionCfg;
    RobotScoreData      _robots[MAX_SWARM_SIZE];
};

#endif // LEADER_ELECTION_H
