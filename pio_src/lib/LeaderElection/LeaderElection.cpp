/*
 * LeaderElection.cpp
 *
 * Decentralized leader election with 4-factor MCDM scoring, spatial/RSSI
 * centroid proximity, analytical noise-aware hysteresis, majority-vote
 * consensus over radio votes, monotonic terms, and Byzantine trust filtering.
 */

#include "LeaderElection.h"
#include <math.h>

LeaderElection::LeaderElection()
    : _myId(0), _swarmSize(1), _currentLeader(0), _myVote(0),
      _electionTerm(1), _transitionCount(0), _leaderKnown(false),
      _noiseSigma(0.025f), _effectiveTau(0.075f),
      _centroidX(0.0f), _centroidY(0.0f) {
    _weights.normalise();
}

void LeaderElection::begin(uint8_t myRobotId, uint8_t swarmSize) {
    _myId = (myRobotId < MAX_SWARM_SIZE) ? myRobotId : 0;
    _swarmSize = min(swarmSize, (uint8_t)MAX_SWARM_SIZE);
    if (_swarmSize == 0) _swarmSize = 1;

    _leaderKnown = false;
    _currentLeader = _myId;
    _myVote = _myId;
    _electionTerm = 1;
    _transitionCount = 0;

    for (uint8_t i = 0; i < MAX_SWARM_SIZE; i++) {
        _robots[i] = RobotScoreData();
        _robots[i].robotId = i;
        if (i == _myId) {
            _robots[i].isAlive = true;
            for (int s = 0; s < NUM_SENSORS; s++) {
                _robots[i].sensorHealth[s] = 0.90f;
            }
            _robots[i].batteryLevel = 100.0f;
            _robots[i].linkQuality = 1.0f;
            _robots[i].trustScore = 1.0f;
            _robots[i].hasPose = true;
            _robots[i].lastHeartbeatMs = millis();
        }
    }
}

void LeaderElection::setWeights(const SensorWeightProfile& profile) {
    _weights = profile;
    _weights.normalise();
}

void LeaderElection::setElectionConfig(const ElectionConfig& config) {
    _electionCfg = config;
    _effectiveTau = config.hysteresisThreshold;
}

void LeaderElection::updateSensorHealth(SensorIndex sensor, float health) {
    if (sensor < NUM_SENSORS) {
        _robots[_myId].sensorHealth[sensor] = constrain(health, 0.0f, 1.0f);
    }
}

void LeaderElection::updateAllSensorHealth(const float health[NUM_SENSORS]) {
    for (int i = 0; i < NUM_SENSORS; i++) {
        _robots[_myId].sensorHealth[i] = constrain(health[i], 0.0f, 1.0f);
    }
}

void LeaderElection::updateBattery(float batteryPercent) {
    _robots[_myId].batteryLevel = constrain(batteryPercent, 0.0f, 100.0f);
}

void LeaderElection::updateOwnPose(float xM, float yM) {
    _robots[_myId].posX = xM;
    _robots[_myId].posY = yM;
    _robots[_myId].hasPose = true;
}

void LeaderElection::updateOwnNoiseStd(float sigma) {
    _noiseSigma = constrain(sigma, 0.005f, 0.25f);
}

void LeaderElection::updateProximity(float proximityScore) {
    _robots[_myId].proximityScore = constrain(proximityScore, 0.0f, 1.0f);
}

// =============================================================================
// Byzantine / Stuck-Sensor Reputation Filter & Peer Reception
// =============================================================================

void LeaderElection::evaluatePeerTrust(uint8_t peerId, const RobotScoreData& incoming) {
    RobotScoreData& prev = _robots[peerId];
    float trust = prev.trustScore;
    bool anomaly = false;

    // Check 1: All 5 sensors claiming suspiciously exact perfection (>= 0.995) simultaneously
    int perfectCount = 0;
    for (int s = 0; s < NUM_SENSORS; s++) {
        if (incoming.sensorHealth[s] >= 0.995f) perfectCount++;
    }
    if (perfectCount == NUM_SENSORS && incoming.batteryLevel >= 99.5f) {
        anomaly = true;
    }

    // Check 2: Impossible upward battery jump (> 15% instant increase without reboot)
    if (prev.isAlive && (incoming.batteryLevel - prev.batteryLevel) > 15.0f) {
        anomaly = true;
    }

    // Check 3: Impossible teleportation (> 25m between consecutive 200ms packets)
    if (prev.isAlive && prev.hasPose && incoming.hasPose) {
        float dx = incoming.posX - prev.posX;
        float dy = incoming.posY - prev.posY;
        if (sqrtf(dx * dx + dy * dy) > 25.0f) {
            anomaly = true;
        }
    }

    if (anomaly) {
        trust = max(0.05f, trust - 0.25f);
    } else {
        trust = min(1.0f, trust + 0.02f);
    }
    prev.trustScore = trust;
}

void LeaderElection::updatePeerData(uint8_t peerId, const RobotScoreData& incoming, int8_t rssiDbm) {
    if (peerId >= _swarmSize || peerId == _myId) return;

    // Reject duplicate sequence numbers
    if (_robots[peerId].isAlive && incoming.lastSeqNum == _robots[peerId].lastSeqNum &&
        incoming.lastSeqNum != 0) {
        return;
    }

    evaluatePeerTrust(peerId, incoming);
    float savedTrust = _robots[peerId].trustScore;
    float prevLink   = _robots[peerId].linkQuality;

    // Map RSSI [-95 dBm .. -35 dBm] -> [0.0 .. 1.0] and EMA smooth
    float instLink = constrain(((float)rssiDbm + 95.0f) / 60.0f, 0.05f, 1.0f);
    float smoothedLink = _robots[peerId].isAlive ? (0.75f * prevLink + 0.25f * instLink) : instLink;

    _robots[peerId] = incoming;
    _robots[peerId].robotId = peerId;
    _robots[peerId].trustScore = savedTrust;
    _robots[peerId].linkQuality = smoothedLink;
    _robots[peerId].isAlive = true;
    _robots[peerId].lastHeartbeatMs = millis();

    // Adopt higher monotonic election term on partition heal
    if (incoming.electionTerm > _electionTerm && savedTrust >= _electionCfg.minEligibleTrust) {
        _electionTerm = incoming.electionTerm;
    }
}

void LeaderElection::markPeerAlive(uint8_t peerId, unsigned long timestampMs) {
    if (peerId < _swarmSize) {
        _robots[peerId].isAlive = true;
        _robots[peerId].lastHeartbeatMs = timestampMs;
    }
}

// =============================================================================
// Spatial Centroid & RSSI Proximity Computation
// =============================================================================

void LeaderElection::recomputeCentroidAndProximity() {
    uint8_t poseCount = 0;
    float sumX = 0.0f, sumY = 0.0f;
    float meanPeerLink = 0.0f;
    uint8_t peerAliveCount = 0;

    for (uint8_t i = 0; i < _swarmSize; i++) {
        if (!_robots[i].isAlive) continue;
        if (_robots[i].hasPose) {
            sumX += _robots[i].posX;
            sumY += _robots[i].posY;
            poseCount++;
        }
        if (i != _myId) {
            meanPeerLink += _robots[i].linkQuality;
            peerAliveCount++;
        }
    }

    // Own link quality reflects mean bidirectional link quality to reachable peers
    _robots[_myId].linkQuality = (peerAliveCount > 0)
                                 ? constrain(meanPeerLink / (float)peerAliveCount, 0.1f, 1.0f)
                                 : 1.0f;

    if (poseCount >= 2) {
        _centroidX = sumX / (float)poseCount;
        _centroidY = sumY / (float)poseCount;
        float scale = max(1.0f, _electionCfg.arenaRadiusM);

        for (uint8_t i = 0; i < _swarmSize; i++) {
            if (!_robots[i].isAlive) continue;
            if (_robots[i].hasPose) {
                float dx = _robots[i].posX - _centroidX;
                float dy = _robots[i].posY - _centroidY;
                float dist = sqrtf(dx * dx + dy * dy);
                _robots[i].proximityScore = expf(-dist / scale);
            } else {
                // RSSI-based fallback if a specific peer lacks coordinates
                _robots[i].proximityScore = _robots[i].linkQuality;
            }
        }
    } else {
        // Pure RSSI-derived centrality when swarm operates without spatial coordinates
        for (uint8_t i = 0; i < _swarmSize; i++) {
            if (_robots[i].isAlive) {
                _robots[i].proximityScore = _robots[i].linkQuality;
            }
        }
    }
}

// =============================================================================
// Adaptive Mission Weights & Analytical Hysteresis Bound
// =============================================================================

void LeaderElection::computeEffectiveWeights(float& a, float& b, float& g, float& d) const {
    a = _electionCfg.alpha;
    b = _electionCfg.beta;
    g = _electionCfg.gamma;
    d = _electionCfg.delta;

    if (_electionCfg.adaptiveWeights) {
        float meanBatt = 0.0f, meanLink = 0.0f;
        uint8_t n = 0;
        for (uint8_t i = 0; i < _swarmSize; i++) {
            if (_robots[i].isAlive) {
                meanBatt += _robots[i].batteryLevel;
                meanLink += _robots[i].linkQuality;
                n++;
            }
        }
        if (n > 0) {
            meanBatt /= (float)n;
            meanLink /= (float)n;
            // Boost battery conservation weight as swarm reserves drop below 45%
            if (meanBatt < 45.0f) {
                g += 0.20f * ((45.0f - meanBatt) / 45.0f);
            }
            // Boost link/proximity weights when RF environment degrades
            if (meanLink < 0.60f) {
                d += 0.15f * ((0.60f - meanLink) / 0.60f);
                b += 0.08f * ((0.60f - meanLink) / 0.60f);
            }
        }
    }

    float sum = a + b + g + d;
    if (sum > 1e-6f) {
        a /= sum; b /= sum; g /= sum; d /= sum;
    }
}

float LeaderElection::computeAnalyticalTau(uint8_t aliveCount) const {
    if (!_electionCfg.adaptiveHysteresis) {
        return _electionCfg.hysteresisThreshold;
    }
    // Analytical 3-sigma composite score differential bound:
    // Var(L_j - L_c) <= 2 * alpha^2 * sum(w_k^2) * sigma^2
    float wSqSum = 0.0f;
    for (int k = 0; k < NUM_SENSORS; k++) {
        wSqSum += _weights.weights[k] * _weights.weights[k];
    }
    float sigmaCompositeDiff = sqrtf(2.0f * wSqSum) * _electionCfg.alpha * _noiseSigma;
    // Scale slightly with log(N) for multiple-challenger extreme-value correction
    float nFactor = 1.0f + 0.15f * logf((float)max((uint8_t)1, aliveCount));
    float tauStar = 3.0f * sigmaCompositeDiff * nFactor;
    return constrain(max(tauStar, 0.035f), 0.035f, 0.20f);
}

float LeaderElection::computeSensorScore(const RobotScoreData& data) const {
    float score = 0.0f;
    for (int i = 0; i < NUM_SENSORS; i++) {
        score += _weights.weights[i] * data.sensorHealth[i];
    }
    return score;
}

float LeaderElection::computeCompositeScore(const RobotScoreData& data,
                                            float a, float b, float g, float d) const {
    float sScore = computeSensorScore(data);
    float pScore = data.proximityScore;
    float bScore = data.batteryLevel / 100.0f;
    float lScore = data.linkQuality;

    float raw = a * sScore + b * pScore + g * bScore + d * lScore;
    return raw * data.trustScore;
}

bool LeaderElection::tallyConsensusVotes(uint8_t candidateId, uint8_t aliveCount) const {
    if (aliveCount <= 1) return true;

    uint8_t votes = 0;
    for (uint8_t i = 0; i < _swarmSize; i++) {
        if (!_robots[i].isAlive) continue;
        if (_robots[i].trustScore < _electionCfg.minEligibleTrust) continue;

        uint8_t peerChoice = (i == _myId) ? _myVote : _robots[i].votedLeaderId;
        if (peerChoice == candidateId) {
            votes++;
        }
    }
    float fraction = (float)votes / (float)aliveCount;
    return fraction >= _electionCfg.consensusQuorum;
}

// =============================================================================
// Core Distributed Election & Consensus Execution
// =============================================================================

uint8_t LeaderElection::runElection() {
    recomputeCentroidAndProximity();

    float a, b, g, d;
    computeEffectiveWeights(a, b, g, d);

    uint8_t aliveCount = 0;
    for (uint8_t i = 0; i < _swarmSize; i++) {
        if (_robots[i].isAlive) {
            _robots[i].compositeScore = computeCompositeScore(_robots[i], a, b, g, d);
            aliveCount++;
        } else {
            _robots[i].compositeScore = -1.0f;
        }
    }

    if (aliveCount == 0) {
        return _myId;
    }

    _effectiveTau = computeAnalyticalTau(aliveCount);

    // Determine highest-scoring trusted candidate (deterministic tie-break: lowest ID)
    uint8_t candidateId = _myId;
    float   candidateScore = -1.0f;
    for (uint8_t i = 0; i < _swarmSize; i++) {
        if (!_robots[i].isAlive) continue;
        if (_robots[i].trustScore < _electionCfg.minEligibleTrust && aliveCount > 1) continue;

        if (_robots[i].compositeScore > candidateScore ||
            (fabsf(_robots[i].compositeScore - candidateScore) < 1e-6f && i < candidateId)) {
            candidateScore = _robots[i].compositeScore;
            candidateId = i;
        }
    }

    // Emergency initial election or dead/distrusted incumbent failover
    if (!_leaderKnown ||
        !_robots[_currentLeader].isAlive ||
        (_robots[_currentLeader].trustScore < _electionCfg.minEligibleTrust && aliveCount > 1)) {
        _myVote = candidateId;
        _robots[_myId].votedLeaderId = _myVote;
        if (!_leaderKnown || _currentLeader != candidateId) {
            _currentLeader = candidateId;
            _leaderKnown = true;
            _electionTerm++;
            _transitionCount++;
        }
        _robots[_myId].reportedLeaderId = _currentLeader;
        _robots[_myId].electionTerm = _electionTerm;
        return _currentLeader;
    }

    // Hysteresis gate: cast local vote for challenger only if margin > effectiveTau
    float incumbentScore = _robots[_currentLeader].compositeScore;
    float margin = candidateScore - incumbentScore;

    if (candidateId != _currentLeader && margin > _effectiveTau) {
        _myVote = candidateId;
    } else {
        _myVote = _currentLeader;
    }
    _robots[_myId].votedLeaderId = _myVote;

    // Commit leadership transition only if distributed majority-vote quorum agrees
    if (_myVote == candidateId && candidateId != _currentLeader) {
        if (tallyConsensusVotes(candidateId, aliveCount)) {
            _currentLeader = candidateId;
            _electionTerm++;
            _transitionCount++;
            Serial.print(F("[Election] Consensus transition -> R"));
            Serial.print(_currentLeader);
            Serial.print(F(" term="));
            Serial.print(_electionTerm);
            Serial.print(F(" margin="));
            Serial.println(margin, 3);
        }
    }

    _robots[_myId].reportedLeaderId = _currentLeader;
    _robots[_myId].electionTerm = _electionTerm;
    return _currentLeader;
}

bool LeaderElection::amILeader() const {
    return _leaderKnown && (_currentLeader == _myId);
}

float LeaderElection::getPeerScore(uint8_t id) const {
    if (id < _swarmSize) return _robots[id].compositeScore;
    return -1.0f;
}

const RobotScoreData& LeaderElection::getPeerData(uint8_t id) const {
    if (id < _swarmSize) return _robots[id];
    return _robots[_myId];
}

uint8_t LeaderElection::getAliveCount() const {
    uint8_t count = 0;
    for (uint8_t i = 0; i < _swarmSize; i++) {
        if (_robots[i].isAlive) count++;
    }
    return count;
}

void LeaderElection::checkHeartbeats(unsigned long nowMs, unsigned long timeoutMs) {
    for (uint8_t i = 0; i < _swarmSize; i++) {
        if (i == _myId) continue;
        if (_robots[i].isAlive && (nowMs - _robots[i].lastHeartbeatMs > timeoutMs)) {
            _robots[i].isAlive = false;
            Serial.print(F("[Fault] Peer R"));
            Serial.print(i);
            Serial.println(F(" heartbeat timeout -> DEAD"));
        }
    }
}

void LeaderElection::printScores() const {
    Serial.print(F("--- Swarm Election [Term "));
    Serial.print(_electionTerm);
    Serial.print(F(", tau*="));
    Serial.print(_effectiveTau, 3);
    Serial.println(F("] ---"));
    for (uint8_t i = 0; i < _swarmSize; i++) {
        Serial.print(F("  R"));
        Serial.print(i);
        if (i == _currentLeader && _leaderKnown) Serial.print(F("*"));
        else Serial.print(F(" "));
        if (!_robots[i].isAlive) {
            Serial.println(F(" [DEAD]"));
            continue;
        }
        Serial.print(F(" L="));
        Serial.print(_robots[i].compositeScore, 3);
        Serial.print(F(" vote=R"));
        Serial.print(_robots[i].votedLeaderId);
        Serial.print(F(" trust="));
        Serial.print(_robots[i].trustScore, 2);
        Serial.print(F(" link="));
        Serial.print(_robots[i].linkQuality, 2);
        Serial.print(F(" batt="));
        Serial.print(_robots[i].batteryLevel, 0);
        Serial.print(F("% pos=("));
        Serial.print(_robots[i].posX, 1);
        Serial.print(F(","));
        Serial.print(_robots[i].posY, 1);
        Serial.println(F(")"));
    }
}
