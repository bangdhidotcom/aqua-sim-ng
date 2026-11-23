#include "aqua-sim-routing-eedbr.h"
#include "aqua-sim-header.h"
#include "aqua-sim-header-routing.h"
#include "aqua-sim-pt-tag.h"
#include "uwsn-app-tag.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/buffer.h"
#include "ns3/double.h"
#include "ns3/uinteger.h"
#include "ns3/pointer.h"
#include "ns3/random-variable-stream.h"
#include "ns3/mobility-model.h"
#include <algorithm>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE("AquaSimEEDBR");
NS_OBJECT_ENSURE_REGISTERED(AquaSimEEDBR);

// ============================================================
// EEDBRHeader Implementation
// ============================================================
EEDBRHeader::EEDBRHeader() 
    : m_srcPos(Vector(0,0,0)), m_prevPos(Vector(0,0,0)), 
      m_senderDepth(0), m_senderResidualEnergy(0), m_senderInitialEnergy(0),
      m_seqNum(0), m_pktId(0), m_hopCount(0), m_pktType(0) {}

EEDBRHeader::~EEDBRHeader() {}

TypeId EEDBRHeader::GetTypeId(void) {
    static TypeId tid = TypeId("ns3::EEDBRHeader")
        .SetParent<Header>()
        .SetGroupName("AquaSim")
        .AddConstructor<EEDBRHeader>();
    return tid;
}
TypeId EEDBRHeader::GetInstanceTypeId(void) const { return GetTypeId(); }

void EEDBRHeader::Print(std::ostream &os) const {
    os << "srcPos=" << m_srcPos << " prevPos=" << m_prevPos 
       << " depth=" << m_senderDepth << " resEnergy=" << m_senderResidualEnergy
       << " initEnergy=" << m_senderInitialEnergy << " seq=" << m_seqNum
       << " id=" << m_pktId << " hops=" << (uint16_t)m_hopCount
       << " type=" << (uint16_t)m_pktType;
}

void EEDBRHeader::Serialize(Buffer::Iterator start) const {
    start.WriteHtonU64(m_srcPos.x); start.WriteHtonU64(m_srcPos.y); start.WriteHtonU64(m_srcPos.z);
    start.WriteHtonU64(m_prevPos.x); start.WriteHtonU64(m_prevPos.y); start.WriteHtonU64(m_prevPos.z);
    start.WriteHtonU64(m_senderDepth);
    start.WriteHtonU64(m_senderResidualEnergy);
    start.WriteHtonU64(m_senderInitialEnergy);
    start.WriteHtonU32(m_seqNum);
    start.WriteHtonU32(m_pktId);
    start.WriteU8(m_hopCount);
    start.WriteU8(m_pktType);
}

uint32_t EEDBRHeader::Deserialize(Buffer::Iterator start) {
    m_srcPos.x = start.ReadNtohU64(); m_srcPos.y = start.ReadNtohU64(); m_srcPos.z = start.ReadNtohU64();
    m_prevPos.x = start.ReadNtohU64(); m_prevPos.y = start.ReadNtohU64(); m_prevPos.z = start.ReadNtohU64();
    m_senderDepth = start.ReadNtohU64();
    m_senderResidualEnergy = start.ReadNtohU64();
    m_senderInitialEnergy = start.ReadNtohU64();
    m_seqNum = start.ReadNtohU32();
    m_pktId = start.ReadNtohU32();
    m_hopCount = start.ReadU8();
    m_pktType = start.ReadU8();
    return GetSerializedSize();
}

uint32_t EEDBRHeader::GetSerializedSize(void) const {
    // 9 doubles (srcPos, prevPos, depth, residualEnergy, initialEnergy)
    // + 2 uint32 (seqNum, pktId) + 2 uint8 (hopCount, pktType) = 82 bytes
    return 9*8 + 2*4 + 2;
}

// ============================================================
// AquaSimEEDBR Implementation
// ============================================================
AquaSimEEDBR::AquaSimEEDBR()
    : m_beaconInterval(Seconds(10.0)), m_holdingTimeFactor(1.0), m_voidThreshold(1.0),
      m_maxHops(10), m_beaconsStarted(false) {
    m_rand = CreateObject<UniformRandomVariable>();
}

AquaSimEEDBR::~AquaSimEEDBR() {}

TypeId AquaSimEEDBR::GetTypeId(void) {
    static TypeId tid = TypeId("ns3::AquaSimEEDBR")
        .SetParent<AquaSimRouting>()
        .SetGroupName("AquaSim")
        .AddConstructor<AquaSimEEDBR>()
        .AddAttribute("BeaconInterval", "Beacon interval (seconds)",
                      TimeValue(Seconds(10.0)),
                      MakeTimeAccessor(&AquaSimEEDBR::m_beaconInterval),
                      MakeTimeChecker())
        .AddAttribute("HoldingTimeFactor", "Holding time factor",
                      DoubleValue(1.0),
                      MakeDoubleAccessor(&AquaSimEEDBR::m_holdingTimeFactor),
                      MakeDoubleChecker<double>())
        .AddAttribute("VoidThreshold", "Depth threshold for void detection",
                      DoubleValue(1.0),
                      MakeDoubleAccessor(&AquaSimEEDBR::m_voidThreshold),
                      MakeDoubleChecker<double>())
        .AddAttribute("MaxHops", "Maximum hop count",
                      UintegerValue(10),
                      MakeUintegerAccessor(&AquaSimEEDBR::m_maxHops),
                      MakeUintegerChecker<uint32_t>());
    return tid;
}

int64_t AquaSimEEDBR::AssignStreams(int64_t stream) {
    m_rand->SetStream(stream);
    return 1;
}

void AquaSimEEDBR::DoDispose() {
    m_neighbors.clear();
    m_pending.clear();
    m_beaconEvent.Cancel();
    AquaSimRouting::DoDispose();
}

// ============================================================
// Recv - Main entry point (must match base class signature)
// ============================================================
bool AquaSimEEDBR::Recv(Ptr<Packet> packet, const Address &dest, uint16_t protocolNumber) {
    NS_LOG_FUNCTION(this << packet << dest << protocolNumber);
    if (!m_device) return false;

    AquaSimPtTag ptTag;
    bool isRoutingFrame = packet->PeekPacketTag(ptTag) && ptTag.GetPacketType() == AquaSimPtTag::PT_DBR;
    if (!isRoutingFrame) { HandleSourcePacket(packet); return true; }

    AquaSimHeader ash;
    packet->RemoveHeader(ash);
    EEDBRHeader hdr;
    if (!packet->PeekHeader(hdr)) { packet->AddHeader(ash); return SendUp(packet); }

    if (hdr.m_pktType == 1) { // BEACON
        HandleBeacon(packet, ash.GetSAddr());
        return true;
    } else { // DATA
        // Hand over with the protocol header at the head (AquaSimHeader already
        // stripped) so the handler parses the right bytes.
        HandleDataPacket(packet);
        return true;
    }
}

// ============================================================
// Beacon Handling
// ============================================================
void AquaSimEEDBR::SendBeacon() {
    if (!m_device) return;
    
    Ptr<Packet> pkt = Create<Packet>();
    EEDBRHeader eedbrHdr;
    AquaSimHeader ash;
    
    Ptr<MobilityModel> mobility = m_device->GetNode()->GetObject<MobilityModel>();
    Vector pos = mobility ? mobility->GetPosition() : Vector(0,0,0);
    eedbrHdr.m_srcPos = pos;
    eedbrHdr.m_prevPos = pos;
    eedbrHdr.m_senderDepth = -pos.z; // depth is negative z
    eedbrHdr.m_senderResidualEnergy = GetResidualEnergy();
    eedbrHdr.m_senderInitialEnergy = m_energyModel ? m_energyModel->GetInitialEnergy() : 100.0;
    eedbrHdr.m_seqNum = m_pktCnt++;
    eedbrHdr.m_pktId = m_pktCnt;
    eedbrHdr.m_hopCount = 0;
    eedbrHdr.m_pktType = 1; // BEACON
    
    pkt->AddHeader(eedbrHdr);
    
    ash.SetSAddr(AquaSimAddress::ConvertFrom(m_device->GetAddress()));
    ash.SetDAddr(AquaSimAddress::GetBroadcast());
    ash.SetDirection(AquaSimHeader::DOWN);
    ash.SetNextHop(AquaSimAddress::GetBroadcast());
    pkt->AddHeader(ash);
    
    AquaSimPtTag ptTag;
    ptTag.SetPacketType(AquaSimPtTag::PT_DBR);
    pkt->AddPacketTag(ptTag);
    
    SendDown(pkt, AquaSimAddress::GetBroadcast(), Seconds(m_rand->GetValue() * 0.1));
    
    if (m_beaconsStarted) {
        m_beaconEvent = Simulator::Schedule(m_beaconInterval, &AquaSimEEDBR::SendBeacon, this);
    }
}

void AquaSimEEDBR::HandleBeacon(Ptr<Packet> p, const Address &srcAddr) {
    EEDBRHeader hdr;
    if (!p->PeekHeader(hdr)) return;

    AquaSimAddress senderAddr = AquaSimAddress::ConvertFrom(srcAddr);
    NeighborInfo info;
    info.m_position = hdr.m_srcPos;
    info.m_depth = hdr.m_senderDepth;
    info.m_residualEnergy = hdr.m_senderResidualEnergy;
    info.m_initialEnergy = hdr.m_senderInitialEnergy;
    m_neighbors[senderAddr] = info;
}

void AquaSimEEDBR::HandleSourcePacket(Ptr<Packet> p) {
    uint32_t seq = m_pktCnt++;
    UwsnAppTag tag;
    if (!p->PeekPacketTag(tag)) {
        tag.Set(m_device->GetNode()->GetId(), seq, Simulator::Now().GetNanoSeconds());
        p->AddPacketTag(tag);
        uwsn::GetStats().dataGenerated++;
    }

    EEDBRHeader eedbrHdr;
    Ptr<MobilityModel> mobility = m_device->GetNode()->GetObject<MobilityModel>();
    Vector pos = mobility ? mobility->GetPosition() : Vector(0,0,0);
    eedbrHdr.m_srcPos = pos;
    eedbrHdr.m_prevPos = pos;
    eedbrHdr.m_senderDepth = -pos.z;
    eedbrHdr.m_senderResidualEnergy = GetResidualEnergy();
    eedbrHdr.m_senderInitialEnergy = m_energyModel ? m_energyModel->GetInitialEnergy() : 100.0;
    eedbrHdr.m_seqNum = seq;
    eedbrHdr.m_pktId = AquaSimRouting::MakeUniquePacketId(
        AquaSimAddress::ConvertFrom(m_device->GetAddress()), seq);
    eedbrHdr.m_hopCount = 0;
    eedbrHdr.m_pktType = 0; // DATA

    AquaSimHeader ash;
    ash.SetSAddr(AquaSimAddress::ConvertFrom(m_device->GetAddress()));
    ash.SetDAddr(AquaSimAddress::GetBroadcast());
    ash.SetNextHop(AquaSimAddress::GetBroadcast());
    ash.SetDirection(AquaSimHeader::DOWN);
    ash.SetTimeStamp(Simulator::Now());

    uint32_t size = p->GetSize() + eedbrHdr.GetSerializedSize() + ash.GetSize();
    ash.SetSize(size);
    ash.SetTxTime(m_device->GetPhy()->CalcTxTime(size));

    AquaSimPtTag ptTag;
    ptTag.SetPacketType(AquaSimPtTag::PT_DBR);
    p->AddPacketTag(ptTag);
    p->AddHeader(eedbrHdr);
    p->AddHeader(ash);

    SendDown(p, AquaSimAddress::GetBroadcast(), Seconds(0));
}

void AquaSimEEDBR::StartBeacons() {
    if (m_beaconsStarted) return;
    m_beaconsStarted = true;
    SendBeacon();
}

void AquaSimEEDBR::UpdateNeighbor(const Address &srcAddr, EEDBRHeader* hdr) {
    AquaSimAddress addr = AquaSimAddress::ConvertFrom(srcAddr);
    NeighborInfo &ni = m_neighbors[addr];
    ni.m_address = addr;
    ni.m_position = hdr->m_srcPos;
    ni.m_depth = hdr->m_senderDepth;
    ni.m_residualEnergy = hdr->m_senderResidualEnergy;
    ni.m_initialEnergy = hdr->m_senderInitialEnergy;
    ni.m_lastUpdate = Simulator::Now();
}

// ============================================================
// Data Packet Handling
// ============================================================
void AquaSimEEDBR::HandleDataPacket(Ptr<Packet> p) {
    EEDBRHeader hdr;
    if (!p->PeekHeader(hdr)) return;

    if (m_device->GetSinkStatus()) {
        p->RemoveHeader(hdr);
        SendUp(p);
        return;
    }

    // Shadow-zone suppression: if a forward for this packet is already scheduled,
    // hearing it again means another node closer to the sink took over.
    for (auto &pp : m_pending) {
        if (pp.header.m_pktId == hdr.m_pktId) {
            if (pp.timer.IsRunning()) pp.timer.Cancel();
            return;
        }
    }
    if (m_seenPktId.count(hdr.m_pktId)) return;
    m_seenPktId.insert(hdr.m_pktId);
    while (m_seenPktId.size() > 20000) {
        auto it = m_seenPktId.begin();
        m_seenPktId.erase(it);
    }

    hdr.m_hopCount++;

    Ptr<MobilityModel> mobility = m_device->GetNode()->GetObject<MobilityModel>();
    Vector myPos = mobility ? mobility->GetPosition() : Vector(0,0,0);
    double myDepth = -myPos.z;

    if (myDepth <= m_voidThreshold) {
        p->RemoveHeader(hdr);
        SendUp(p);
        return;
    }

    if (IsEligibleForwarder(&hdr)) {
        double holdingTime = CalculateHoldingTime(&hdr);

        PendingPacket pp;
        pp.packet = p->Copy();
        pp.header = hdr;
        pp.timer = Simulator::Schedule(Seconds(holdingTime),
            [this, pkt = pp.packet, header = pp.header]() {
                this->HoldingTimerExpire(pkt, header);
            });
        m_pending.push_back(pp);
    }

    p->RemoveHeader(hdr);
    SendUp(p);
}

double AquaSimEEDBR::CalculateHoldingTime(EEDBRHeader* hdr) {
    double myDepth = 0;
    Ptr<MobilityModel> mobility = m_device->GetNode()->GetObject<MobilityModel>();
    if (mobility) myDepth = -mobility->GetPosition().z;

    // Both depths are POSITIVE here (myDepth = -pos.z, and the header stores
    // -pos.z as well), so "shallower" means a SMALLER number. depthDiff must
    // therefore be sender - me, not me - sender: the original order was always
    // negative for an eligible forwarder, so the guard below returned 0 and every
    // eligible node transmitted the instant it received a packet.
    double depthDiff = hdr->m_senderDepth - myDepth;
    if (depthDiff <= 0) return 0;

    double energyFactor = hdr->m_senderResidualEnergy / hdr->m_senderInitialEnergy;
    return m_holdingTimeFactor * (depthDiff / 100.0) * (1.0 / (energyFactor + 0.1));
}

bool AquaSimEEDBR::IsEligibleForwarder(EEDBRHeader* hdr) {
    double myDepth = 0;
    Ptr<MobilityModel> mobility = m_device->GetNode()->GetObject<MobilityModel>();
    if (mobility) myDepth = -mobility->GetPosition().z;
    
    if (myDepth >= hdr->m_senderDepth) return false;
    if (hdr->m_hopCount >= m_maxHops) return false;
    
    return true;
}

void AquaSimEEDBR::HoldingTimerExpire(Ptr<Packet> p, EEDBRHeader hdr) {
    auto it = std::find_if(m_pending.begin(), m_pending.end(),
        [p](const PendingPacket& pp) { return pp.packet == p; });
    if (it != m_pending.end()) {
        it->timer.Cancel();
        m_pending.erase(it);
    }

    ForwardPacket(p, hdr);
}

void AquaSimEEDBR::ForwardPacket(Ptr<Packet> p, EEDBRHeader hdr) {
    AquaSimAddress bestNextHop;
    double bestDepth = 1e9;

    for (auto &kv : m_neighbors) {
        if (kv.second.m_depth < bestDepth && kv.second.m_depth < hdr.m_senderDepth) {
            bestDepth = kv.second.m_depth;
            bestNextHop = kv.first;
        }
    }

    if (bestNextHop == AquaSimAddress()) {
        bestNextHop = AquaSimAddress::GetBroadcast();
    }

    hdr.m_hopCount++;
    hdr.m_prevPos = hdr.m_srcPos;
    Ptr<MobilityModel> mobility = m_device->GetNode()->GetObject<MobilityModel>();
    if (mobility) hdr.m_srcPos = mobility->GetPosition();

    Ptr<Packet> outPkt = p->Copy();
    EEDBRHeader tmpHdr;
    outPkt->RemoveHeader(tmpHdr);
    outPkt->AddHeader(hdr);

    // Rebuild a fresh AquaSimHeader: SendDown() expects one at the head.
    AquaSimHeader outAsh;
    outAsh.SetDirection(AquaSimHeader::DOWN);
    outAsh.SetNextHop(bestNextHop);
    outAsh.SetSAddr(AquaSimAddress::ConvertFrom(m_device->GetAddress()));
    outAsh.SetDAddr(AquaSimAddress::GetBroadcast());
    outAsh.SetTimeStamp(Simulator::Now());
    outAsh.SetNumForwards(2);
    uint32_t outSize = outPkt->GetSize() + outAsh.GetSize();
    outAsh.SetSize(outSize);
    if (m_device && m_device->GetPhy()) outAsh.SetTxTime(m_device->GetPhy()->CalcTxTime(outSize));
    outPkt->AddHeader(outAsh);

    SendDown(outPkt, bestNextHop, Seconds(m_rand->GetValue() * 0.05));
}

// ============================================================
// Energy Helpers
// ============================================================
void AquaSimEEDBR::SetNetDevice(Ptr<AquaSimNetDevice> dev) {
    m_device = dev;
    if (dev) m_energyModel = dev->EnergyModel();
}

double AquaSimEEDBR::GetResidualEnergy() const {
    return m_energyModel ? m_energyModel->GetEnergy() : 100.0;
}

} // namespace ns3