#ifndef AQUA_SIM_ROUTING_EEDBR_H
#define AQUA_SIM_ROUTING_EEDBR_H

#include "aqua-sim-routing.h"
#include "aqua-sim-address.h"
#include "ns3/vector.h"
#include "ns3/packet.h"
#include "ns3/header.h"
#include "ns3/random-variable-stream.h"
#include "ns3/timer.h"
#include "ns3/nstime.h"
#include <map>
#include <set>

namespace ns3 {

class EEDBRHeader : public Header {
public:
    EEDBRHeader();
    virtual ~EEDBRHeader();

    static TypeId GetTypeId(void);
    virtual TypeId GetInstanceTypeId(void) const;
    virtual void Print(std::ostream &os) const;
    virtual void Serialize(Buffer::Iterator start) const;
    virtual uint32_t Deserialize(Buffer::Iterator start);
    virtual uint32_t GetSerializedSize(void) const;

    Vector m_srcPos;
    Vector m_prevPos;
    double m_senderDepth;
    double m_senderResidualEnergy;
    double m_senderInitialEnergy;
    uint32_t m_seqNum;
    uint32_t m_pktId;
    uint8_t m_hopCount;
    uint8_t m_pktType; // 0=DATA, 1=BEACON
};

class NeighborInfo {
public:
    AquaSimAddress m_address;
    Vector m_position;
    double m_depth;
    double m_residualEnergy;
    double m_initialEnergy;
    Time m_lastUpdate;

    NeighborInfo() : m_depth(0), m_residualEnergy(0), m_initialEnergy(0) {}
};

class AquaSimEEDBR : public AquaSimRouting {
public:
    AquaSimEEDBR();
    virtual ~AquaSimEEDBR();
    static TypeId GetTypeId(void);
    int64_t AssignStreams(int64_t stream);

    // Must implement base class pure virtual
    virtual bool Recv(Ptr<Packet> packet, const Address &dest, uint16_t protocolNumber);
    virtual void SetNetDevice(Ptr<AquaSimNetDevice> device);

    // Energy
    double GetResidualEnergy() const;

protected:
    virtual void DoDispose();

private:
    // Beacon
    void SendBeacon();
    void HandleBeacon(Ptr<Packet> p, const Address &srcAddr);
    void StartBeacons();

    // Data packet
    void HandleDataPacket(Ptr<Packet> p);
    void HandleSourcePacket(Ptr<Packet> p);
    void ForwardPacket(Ptr<Packet> p, EEDBRHeader hdr);

    // Helpers
    double CalculateHoldingTime(EEDBRHeader* hdr);
    void UpdateNeighbor(const Address &srcAddr, EEDBRHeader* hdr);
    bool IsEligibleForwarder(EEDBRHeader* hdr);

    // Packet cache for duplicate detection
    struct PendingPacket {
        Ptr<Packet> packet;
        EEDBRHeader header;
        EventId timer;
    };
    std::vector<PendingPacket> m_pending;
    void HoldingTimerExpire(Ptr<Packet> p, EEDBRHeader hdr);

    // Parameters
    Time m_beaconInterval;
    double m_holdingTimeFactor;
    double m_voidThreshold;
    uint32_t m_maxHops;

    // State
    std::map<AquaSimAddress, NeighborInfo> m_neighbors;
    Ptr<UniformRandomVariable> m_rand;
    EventId m_beaconEvent;
    bool m_beaconsStarted;
    uint32_t m_pktCnt;
    std::set<uint32_t> m_seenPktId;
    Ptr<AquaSimEnergyModel> m_energyModel;
};

} // namespace ns3

#endif /* AQUA_SIM_ROUTING_EEDBR_H */