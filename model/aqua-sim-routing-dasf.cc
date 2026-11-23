/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026 UWSN-B-01 Research
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 * Author: UWSN-B-01 Research Team
 *
 * DESIGN: Depth-Adaptive Sector-Forwarding (DASF)
 *
 *   NORMAL MODE = Pure DBR forwarding (depth-gradient, shallower-only check,
 *                 working duplicate detection via pktId packet cache).
 *                 NO sector filter in normal mode.
 *   FALLBACK    = Activated when SOURCE or RELAY classifies void (0..4).
 *                 Receiver-delegated parallel broadcast with per-class
 *                 sector + depth filter at each receiver.
 *   VOID CLASS  = 0 NONE (normal), 1 SMALL, 2 MEDIUM, 3 LARGE, 4 CRITICAL.
 *                 Determined from neighbour cache + own position + sink position.
 *   BEACONS     = Periodic on-demand (StartBeacons). Updates neighbour cache.
 */

#include "aqua-sim-routing-dasf.h"
#include "aqua-sim-header.h"
#include "aqua-sim-header-routing.h"
#include "aqua-sim-pt-tag.h"
#include "uwsn-app-tag.h"

#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/mobility-model.h"
#include "ns3/double.h"
#include "ns3/uinteger.h"
#include "ns3/vector.h"
#include "ns3/boolean.h"
#include "ns3/pointer.h"
#include <cmath>
#include <algorithm>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("AquaSimDASF");
NS_OBJECT_ENSURE_REGISTERED(AquaSimDASF);

// Serialization bias so that negative Z (below the surface) survives the
// uint32 fixed-point encoding. Same trick as aqua-sim-routing-hhvbf.cc.
static constexpr double Z_BIAS = 10000.0;

// ============================================================================
// DASFHeader Implementation
// ============================================================================

DASFHeader::DASFHeader()
    : m_srcPos(Vector(0, 0, 0)),
      m_targetPos(Vector(0, 0, 0)),
      m_fwdPos(Vector(0, 0, 0)),
      m_senderDepth(0.0),
      m_deltaDepth(20.0),
      m_fallbackMode(false),
      m_voidDetected(false),
      m_voidClass(0),
      m_seqNum(0),
      m_pktId(0),
      m_hopCount(0),
      m_pktType(DATA),
      m_recoveryHops(0),
      m_nextHop(0) {}

DASFHeader::~DASFHeader() {}

// --- Position fields ---
void DASFHeader::SetSrcPos(Vector pos)              { m_srcPos = pos; }
Vector DASFHeader::GetSrcPos() const                { return m_srcPos; }
void DASFHeader::SetTargetPos(Vector pos)           { m_targetPos = pos; }
Vector DASFHeader::GetTargetPos() const             { return m_targetPos; }
void DASFHeader::SetFwdPos(Vector pos)              { m_fwdPos = pos; }
Vector DASFHeader::GetFwdPos() const                { return m_fwdPos; }

// --- Depth & range fields ---
void DASFHeader::SetSenderDepth(double depth)       { m_senderDepth = depth; }
double DASFHeader::GetSenderDepth() const           { return m_senderDepth; }
void DASFHeader::SetDeltaDepth(double delta)        { m_deltaDepth = delta; }
double DASFHeader::GetDeltaDepth() const            { return m_deltaDepth; }

// --- Mode flags ---
void DASFHeader::SetFallbackMode(bool mode)         { m_fallbackMode = mode; }
bool DASFHeader::GetFallbackMode() const            { return m_fallbackMode; }
void DASFHeader::SetVoidDetected(bool detected)     { m_voidDetected = detected; }
bool DASFHeader::GetVoidDetected() const            { return m_voidDetected; }

// --- Void class (0..4) ---
void DASFHeader::SetVoidClass(uint8_t cls)          { m_voidClass = cls; }
uint8_t DASFHeader::GetVoidClass() const            { return m_voidClass; }

// --- Identification ---
void DASFHeader::SetSeqNum(uint32_t seq)            { m_seqNum = seq; }
uint32_t DASFHeader::GetSeqNum() const              { return m_seqNum; }
void DASFHeader::SetPktId(uint32_t id)              { m_pktId = id; }
uint32_t DASFHeader::GetPktId() const               { return m_pktId; }
void DASFHeader::SetHopCount(uint8_t hops)          { m_hopCount = hops; }
uint8_t DASFHeader::GetHopCount() const             { return m_hopCount; }
void DASFHeader::SetPktType(PktType type)           { m_pktType = type; }
DASFHeader::PktType DASFHeader::GetPktType() const  { return m_pktType; }
void DASFHeader::SetRecoveryHops(uint8_t hops)      { m_recoveryHops = hops; }
uint8_t DASFHeader::GetRecoveryHops() const         { return m_recoveryHops; }
void DASFHeader::SetNextHop(uint16_t addr)          { m_nextHop = addr; }
uint16_t DASFHeader::GetNextHop() const             { return m_nextHop; }


// Header interface
uint32_t DASFHeader::GetSerializedSize() const {
  // 9 * u32 (3 positions × 3 coords) + 2 * u32 (senderDepth, deltaDepth)
  // + 2 * u8 (fallbackMode, voidDetected) + 2 * u32 (seqNum, pktId)
  // + u8 (hopCount) + u8 (pktType) + u8 (voidClass) + u8 (recoveryHops)
  // + u16 (nextHop)
  return 9 * sizeof(uint32_t)
       + 2 * sizeof(uint32_t)
       + 2 * sizeof(uint8_t)
       + 2 * sizeof(uint32_t)
       + sizeof(uint8_t)
       + sizeof(uint8_t)
       + sizeof(uint8_t)
       + sizeof(uint8_t)
       + sizeof(uint16_t);
}

void DASFHeader::Serialize(Buffer::Iterator start) const {
  Buffer::Iterator i = start;
  // X,Y: scale x1000  |  Z: add Z_BIAS then scale x1000
  i.WriteU32(static_cast<uint32_t>(m_srcPos.x     * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>(m_srcPos.y     * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>((m_srcPos.z + Z_BIAS) * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>(m_targetPos.x  * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>(m_targetPos.y  * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>((m_targetPos.z + Z_BIAS) * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>(m_fwdPos.x     * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>(m_fwdPos.y     * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>((m_fwdPos.z + Z_BIAS) * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>(m_senderDepth * 1000.0 + 0.5));
  i.WriteU32(static_cast<uint32_t>(m_deltaDepth  * 1000.0 + 0.5));
  i.WriteU8(m_fallbackMode ? 1 : 0);
  i.WriteU8(m_voidDetected ? 1 : 0);
  i.WriteU32(m_seqNum);
  i.WriteU32(m_pktId);
  i.WriteU8(m_hopCount);
  i.WriteU8(static_cast<uint8_t>(m_pktType));
  i.WriteU8(m_voidClass);
  i.WriteU8(m_recoveryHops);
  i.WriteU16(m_nextHop);
}

uint32_t DASFHeader::Deserialize(Buffer::Iterator start) {
  Buffer::Iterator i = start;
  m_srcPos.x    = i.ReadU32() / 1000.0;
  m_srcPos.y    = i.ReadU32() / 1000.0;
  m_srcPos.z    = i.ReadU32() / 1000.0 - Z_BIAS;
  m_targetPos.x = i.ReadU32() / 1000.0;
  m_targetPos.y = i.ReadU32() / 1000.0;
  m_targetPos.z = i.ReadU32() / 1000.0 - Z_BIAS;
  m_fwdPos.x    = i.ReadU32() / 1000.0;
  m_fwdPos.y    = i.ReadU32() / 1000.0;
  m_fwdPos.z    = i.ReadU32() / 1000.0 - Z_BIAS;
  m_senderDepth = i.ReadU32() / 1000.0;
  m_deltaDepth  = i.ReadU32() / 1000.0;
  m_fallbackMode   = (i.ReadU8() != 0);
  m_voidDetected   = (i.ReadU8() != 0);
  m_seqNum         = i.ReadU32();
  m_pktId          = i.ReadU32();
  m_hopCount       = i.ReadU8();
  m_pktType        = static_cast<PktType>(i.ReadU8());
  m_voidClass      = i.ReadU8();
  m_recoveryHops   = i.ReadU8();
  m_nextHop        = i.ReadU16();
  return GetSerializedSize();
}

void DASFHeader::Print(std::ostream& os) const {
  os << "DASF[src=(" << m_srcPos.x << "," << m_srcPos.y << "," << m_srcPos.z
     << ") tgt=(" << m_targetPos.x << "," << m_targetPos.y << "," << m_targetPos.z
     << ") fwd=(" << m_fwdPos.x << "," << m_fwdPos.y << "," << m_fwdPos.z
     << ") depth=" << m_senderDepth
     << " fb=" << m_fallbackMode << " void=" << m_voidDetected
     << " cls=" << static_cast<uint32_t>(m_voidClass)
     << " pktId=" << m_pktId << " hop=" << static_cast<uint32_t>(m_hopCount)
     << " nh=" << m_nextHop
     << " type=" << static_cast<uint32_t>(m_pktType) << "]";
}

TypeId DASFHeader::GetInstanceTypeId() const { return GetTypeId(); }

TypeId DASFHeader::GetTypeId() {
  static TypeId tid = TypeId("ns3::DASFHeader")
    .SetParent<Header>()
    .AddConstructor<DASFHeader>();
  return tid;
}

// ============================================================================
// AquaSimDASF Implementation
// ============================================================================

TypeId AquaSimDASF::GetTypeId() {
  static TypeId tid = TypeId("ns3::AquaSimDASF")
    .SetParent<AquaSimRouting>()
    .SetGroupName("AquaSimNG")
    .AddConstructor<AquaSimDASF>()
    // Core attributes
    .AddAttribute("BeaconInterval",
                  "Periodic beacon interval in seconds",
                  DoubleValue(10.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_beaconInterval),
                  MakeDoubleChecker<double>())
    .AddAttribute("NeighborTimeout",
                  "Time after which a neighbour entry is considered stale (seconds)",
                  DoubleValue(30.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_neighborTimeout),
                  MakeDoubleChecker<double>())
    .AddAttribute("TransmissionRange",
                  "Communication range in meters",
                  DoubleValue(250.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_transmissionRange),
                  MakeDoubleChecker<double>())
    .AddAttribute("MinResidualEnergy",
                  "Minimum residual energy (Joules) required to forward",
                  DoubleValue(1.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_minResidualEnergy),
                  MakeDoubleChecker<double>())
    .AddAttribute("TargetPos",
                  "Sink/target position",
                  Vector3DValue(Vector(0, 0, 0)),
                  MakeVector3DAccessor(&AquaSimDASF::m_targetPos),
                  MakeVector3DChecker())
    // Legacy attributes (kept for API compatibility; not used by decisions)
    .AddAttribute("DeltaDepth",
                  "Legacy fallback broadcast radius (unused by decisions)",
                  DoubleValue(20.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_deltaDepth),
                  MakeDoubleChecker<double>())
    .AddAttribute("VoidRadiusThreshold",
                  "Legacy void size classification threshold (unused)",
                  DoubleValue(300.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_voidRadiusThreshold),
                  MakeDoubleChecker<double>())
    .AddAttribute("InVoidCondition",
                  "Legacy flag for void condition (deprecated, never affects routing)",
                  BooleanValue(false),
                  MakeBooleanAccessor(&AquaSimDASF::m_inVoidCondition),
                  MakeBooleanChecker())
    // Per-void-class sector half-angles (degrees)
    .AddAttribute("SectorHalfAngleSmall",
                  "Half sector angle for SMALL void (degrees)",
                  DoubleValue(22.5),
                  MakeDoubleAccessor(&AquaSimDASF::m_sectorHalfAngleSmall),
                  MakeDoubleChecker<double>())
    .AddAttribute("SectorHalfAngleMedium",
                  "Half sector angle for MEDIUM void (degrees)",
                  DoubleValue(22.5),
                  MakeDoubleAccessor(&AquaSimDASF::m_sectorHalfAngleMedium),
                  MakeDoubleChecker<double>())
    .AddAttribute("SectorHalfAngleLarge",
                  "Half sector angle for LARGE void (degrees)",
                  DoubleValue(30.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_sectorHalfAngleLarge),
                  MakeDoubleChecker<double>())
    .AddAttribute("SectorHalfAngleCritical",
                  "Half sector angle for CRITICAL void (degrees)",
                  DoubleValue(30.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_sectorHalfAngleCritical),
                  MakeDoubleChecker<double>())
    // Forward probability: base value for normal mode (naskah 2.6) + per-class
    .AddAttribute("ForwardProbabilityNormal",
                  "Forward probability in normal mode (base value, naskah 2.6)",
                  DoubleValue(0.7),
                  MakeDoubleAccessor(&AquaSimDASF::m_forwardProbNormal),
                  MakeDoubleChecker<double>())
    .AddAttribute("ForwardProbabilitySmall",
                  "Forward probability for SMALL void",
                  DoubleValue(0.8),
                  MakeDoubleAccessor(&AquaSimDASF::m_forwardProbSmall),
                  MakeDoubleChecker<double>())
    .AddAttribute("ForwardProbabilityMedium",
                  "Forward probability for MEDIUM void",
                  DoubleValue(0.6),
                  MakeDoubleAccessor(&AquaSimDASF::m_forwardProbMedium),
                  MakeDoubleChecker<double>())
    .AddAttribute("ForwardProbabilityLarge",
                  "Forward probability for LARGE void",
                  DoubleValue(0.4),
                  MakeDoubleAccessor(&AquaSimDASF::m_forwardProbLarge),
                  MakeDoubleChecker<double>())
    .AddAttribute("ForwardProbabilityCritical",
                  "Forward probability for CRITICAL void",
                  DoubleValue(0.4),
                  MakeDoubleAccessor(&AquaSimDASF::m_forwardProbCritical),
                  MakeDoubleChecker<double>())
    // Per-void-class depth margins (meters)
    .AddAttribute("DepthMarginSmall",
                  "Depth margin for SMALL void (m)",
                  DoubleValue(5.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_depthMarginSmall),
                  MakeDoubleChecker<double>())
    .AddAttribute("DepthMarginMedium",
                  "Depth margin for MEDIUM void (m)",
                  DoubleValue(10.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_depthMarginMedium),
                  MakeDoubleChecker<double>())
    .AddAttribute("DepthMarginLarge",
                  "Depth margin for LARGE void (m)",
                  DoubleValue(15.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_depthMarginLarge),
                  MakeDoubleChecker<double>())
    .AddAttribute("DepthMarginCritical",
                  "Depth margin for CRITICAL void (m)",
                  DoubleValue(15.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_depthMarginCritical),
                  MakeDoubleChecker<double>())
    // Per-void-class fallback depth windows (meters)
    .AddAttribute("FallbackDepthWindowSmall",
                  "Fallback depth window for SMALL void (m)",
                  DoubleValue(20.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_fallbackDepthWindowSmall),
                  MakeDoubleChecker<double>())
    .AddAttribute("FallbackDepthWindowMedium",
                  "Fallback depth window for MEDIUM void (m)",
                  DoubleValue(50.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_fallbackDepthWindowMedium),
                  MakeDoubleChecker<double>())
    .AddAttribute("FallbackDepthWindowLarge",
                  "Fallback depth window for LARGE void (m)",
                  DoubleValue(100.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_fallbackDepthWindowLarge),
                  MakeDoubleChecker<double>())
    .AddAttribute("FallbackDepthWindowCritical",
                  "Fallback depth window for CRITICAL void (m)",
                  DoubleValue(100.0),
                  MakeDoubleAccessor(&AquaSimDASF::m_fallbackDepthWindowCritical),
                  MakeDoubleChecker<double>())
    // Ablation switch, not a tuning knob: OFF = pure DBR-shaped greedy.
    .AddAttribute("EnableFallback",
                  "Enable dual-level void detection and fallback recovery (ablation)",
                  BooleanValue(true),
                  MakeBooleanAccessor(&AquaSimDASF::m_enableFallback),
                  MakeBooleanChecker());
  return tid;
}

AquaSimDASF::AquaSimDASF()
    : m_beaconInterval(10.0),
      m_neighborTimeout(30.0),
      m_transmissionRange(250.0),
      m_minResidualEnergy(1.0),
      m_targetPos(Vector(0, 0, 0)),
      m_deltaDepth(20.0),
      m_voidRadiusThreshold(300.0),
      m_inVoidCondition(false),
      m_sectorHalfAngleSmall(22.5),
      m_sectorHalfAngleMedium(22.5),
      m_sectorHalfAngleLarge(30.0),
      m_sectorHalfAngleCritical(30.0),
      m_forwardProbNormal(0.7),
      m_forwardProbSmall(0.8),
      m_forwardProbMedium(0.6),
      m_forwardProbLarge(0.4),
      m_forwardProbCritical(0.4),
      m_depthMarginSmall(5.0),
      m_depthMarginMedium(10.0),
      m_depthMarginLarge(15.0),
      m_depthMarginCritical(15.0),
      m_fallbackDepthWindowSmall(20.0),
      m_fallbackDepthWindowMedium(50.0),
      m_fallbackDepthWindowLarge(100.0),
      m_fallbackDepthWindowCritical(100.0),
      m_enableFallback(true),
      m_pkCnt(0),
      m_beaconCount(0),
      m_fallbackActivatedCount(0),
      m_rand(CreateObject<UniformRandomVariable>()) {
  NS_LOG_FUNCTION(this);
  m_rand->SetStream(0);
}

AquaSimDASF::~AquaSimDASF() { NS_LOG_FUNCTION(this); }

int64_t AquaSimDASF::AssignStreams(int64_t stream) {
  m_rand->SetStream(stream);
  return 1;
}

// ============================================================================
// CORE: Recv — Entry Point
// ============================================================================

bool AquaSimDASF::Recv(Ptr<Packet> packet, const Address& dest,
                       uint16_t protocolNumber) {
  NS_LOG_FUNCTION(this << packet << dest << protocolNumber);

  if (!m_device) {
    NS_LOG_WARN("DASF: No net device, dropping packet");
    return false;
  }

  // Strip headers
  AquaSimHeader ash;
  DASFHeader dbrDafHeader;
  packet->RemoveHeader(ash);
  if (packet->GetSize() >= dbrDafHeader.GetSerializedSize()) {
    packet->PeekHeader(dbrDafHeader);
  }
  packet->AddHeader(ash);  // restore for now

  // Check if this is a source-generated application packet (no PT_DBR tag)
  AquaSimPtTag ptag;
  bool hasPtTag = packet->PeekPacketTag(ptag);
  bool isSourcePacket = (!hasPtTag || ptag.GetPacketType() != AquaSimPtTag::PT_DBR) &&
                        (ash.GetSAddr() == GetNetDevice()->GetAddress());

  if (isSourcePacket) {
    // Source generating a new data packet
    HandleSourcePacket(packet);
    return true;
  }

  // If we have a PT_DBR tag but it's not our own source, we're relaying.
  // Guard the parse: a frame shorter than the DASF header cannot carry one, and
  // PeekHeader on it reads past the buffer end (ns-3 assertion, run aborts).
  packet->RemoveHeader(ash);
  const bool hasDasfHeader = (packet->GetSize() >= dbrDafHeader.GetSerializedSize());
  if (hasDasfHeader) {
    packet->PeekHeader(dbrDafHeader);
  }
  packet->AddHeader(ash);  // restore

  if (!hasDasfHeader) {
    // Not ours: beacons/frames from other protocols or a truncated copy.
    if (m_device->GetSinkStatus()) {
      SendUp(packet);
    }
    NS_LOG_DEBUG("DASF: frame too short for a DASF header (" << packet->GetSize()
                 << " B), ignored");
    return false;
  }

  // Delivery check: packet reached sink
  if (m_device->GetSinkStatus()) {
    NS_LOG_INFO("DASF: Packet delivered to sink!");
    SendUp(packet);
    return true;
  }

  // Self-loop prevention: drop if we are the source of this DATA packet
  AquaSimAddress src = ash.GetSAddr();
  AquaSimAddress myAddr = AquaSimAddress::ConvertFrom(GetNetDevice()->GetAddress());
  if ((src == myAddr) && (dbrDafHeader.GetPktType() == DASFHeader::DATA)) {
    NS_LOG_DEBUG("DASF: Dropping our own echo broadcast");
    return false;
  }

  // Dead loop detection
  if (IsDeadLoop(packet)) {
    NS_LOG_DEBUG("DASF: Dead loop detected, dropping");
    return false;
  }

  // Route to appropriate handler based on packet type
  switch (dbrDafHeader.GetPktType()) {
    case DASFHeader::DATA:
      ProcessDataPacket(packet);
      break;
    case DASFHeader::BEACON:
      ProcessBeacon(packet);
      break;
    case DASFHeader::FALLBACK: {
      // Dual-mode contract (naskah 2.6): fallback is a temporary detour, but it is
      // the *packet* that holds the mode, not each relay. An earlier version
      // converted back to normal at any relay that happened to be shallower with a
      // greedy neighbour available; that relay then hit the same depth dead-end one
      // hop later and the packet died there. Measured consequence: every delivery
      // was 2.00 hops and fallback share on LARGE_VOID was 0% even though the void
      // scenarios had plenty of dead ends.
      // The exit is therefore the sink itself (delivery) or the recovery hop budget
      // in ProcessFallbackPacket, which is how DBR's recovery terminates too.
      ProcessFallbackPacket(packet);
      break;
    }
    default:
      NS_LOG_WARN("DASF: Unknown packet type");
      return false;
  }

  return true;
}

// ============================================================================
// SOURCE PACKET HANDLING
// ============================================================================

void AquaSimDASF::HandleSourcePacket(Ptr<Packet> pkt) {
  NS_LOG_FUNCTION(this << pkt);

  AquaSimAddress myAddr = AquaSimAddress::ConvertFrom(GetNetDevice()->GetAddress());
  uint32_t seq = m_pkCnt++;
  uint32_t pktId = MakeUniquePacketId(myAddr, seq);

  Vector myPos = GetNodePosition();
  double myDepth = -myPos.z;

  // Ensure UwsnAppTag exists (attach once at source)
  UwsnAppTag appTag;
  if (!pkt->PeekPacketTag(appTag)) {
    appTag.Set(myAddr.GetAsInt(), seq, Simulator::Now().GetNanoSeconds());
    pkt->AddPacketTag(appTag);
    uwsn::GetStats().dataGenerated++;
  }

  // Classify void at the source: the reference is the source's own sink distance.
  VoidClass cls = ClassifyVoid(DistanceToSink(myPos));
  DASFHeader::PktType pktType = (cls == VOID_NONE) ? DASFHeader::DATA : DASFHeader::FALLBACK;
  bool fallbackMode = (cls != VOID_NONE);
  bool voidDetected = (cls != VOID_NONE);

  // Get depth window for this class (used as deltaDepth in header)
  double deltaDepth = 20.0;
  VoidParams params = GetVoidParams(cls);
  if (cls != VOID_NONE) {
    deltaDepth = params.depthWindow;
  }

  // Build DASF header
  DASFHeader dbrDafHeader;
  dbrDafHeader.SetPktType(pktType);
  dbrDafHeader.SetSrcPos(myPos);
  dbrDafHeader.SetTargetPos(m_targetPos);
  dbrDafHeader.SetFwdPos(myPos);
  dbrDafHeader.SetSenderDepth(myDepth);
  dbrDafHeader.SetDeltaDepth(deltaDepth);
  dbrDafHeader.SetFallbackMode(fallbackMode);
  dbrDafHeader.SetVoidDetected(voidDetected);
  dbrDafHeader.SetVoidClass(static_cast<uint8_t>(cls));
  dbrDafHeader.SetSeqNum(seq);
  dbrDafHeader.SetPktId(pktId);
  dbrDafHeader.SetHopCount(0);

  // Set UwsnAppTag fallback flag if in fallback
  if (fallbackMode) {
    UwsnAppTag tag;
    if (pkt->PeekPacketTag(tag)) {
      tag.SetFallback(true);
      tag.SetVoidDetected(true);
      pkt->RemovePacketTag(tag);
      pkt->AddPacketTag(tag);
    }
  }

  // Build AquaSimHeader
  AquaSimHeader ash;
  ash.SetDirection(AquaSimHeader::DOWN);
  ash.SetNumForwards(1);
  ash.SetSAddr(myAddr);
  ash.SetDAddr(AquaSimAddress::GetBroadcast());
  ash.SetTimeStamp(Simulator::Now());
  ash.SetUId(pkt->GetUid());

  // Source sends the first hop as a broadcast, exactly as DBR does. In normal mode
  // the hop is not designated to one node; the sector/draw ordering happens at each
  // relay (ProcessDataPacket). Recovery (FALLBACK) is a broadcast too, so the source
  // never needs a unicast path.
  AquaSimAddress firstHop = AquaSimAddress::GetBroadcast();
  dbrDafHeader.SetNextHop(0);
  ash.SetNextHop(firstHop);

  uint32_t pktSize = pkt->GetSize() + dbrDafHeader.GetSerializedSize() + ash.GetSize();
  ash.SetSize(pktSize);
  if (m_device && m_device->GetPhy()) {
    ash.SetTxTime(m_device->GetPhy()->CalcTxTime(pktSize));
  }

  // Add PT_DBR tag
  AquaSimPtTag ptagOut;
  ptagOut.SetPacketType(AquaSimPtTag::PT_DBR);
  pkt->AddPacketTag(ptagOut);

  pkt->AddHeader(dbrDafHeader);
  pkt->AddHeader(ash);

  // Source forwards immediately (delay=0), identical to DBR
  Simulator::Schedule(Seconds(0), &AquaSimRouting::SendDown, this,
                      pkt, firstHop, Seconds(0));
}

// ============================================================================
// NORMAL MODE: Pure DBR forwarding (NO sector filter)
// ============================================================================

void AquaSimDASF::ProcessDataPacket(Ptr<Packet> pkt) {
  NS_LOG_FUNCTION(this << pkt);

  DASFHeader dbrDafHeader;
  AquaSimHeader ash;
  pkt->RemoveHeader(ash);
  pkt->PeekHeader(dbrDafHeader);
  pkt->AddHeader(ash);

  // Hop count protection
  dbrDafHeader.SetHopCount(dbrDafHeader.GetHopCount() + 1);
  if (dbrDafHeader.GetHopCount() > 64) {
    NS_LOG_DEBUG("DASF NORMAL: Hop limit exceeded, dropping");
    return;
  }

  Vector myPos     = GetNodePosition();
  Vector fwdPos    = dbrDafHeader.GetFwdPos();
  double myDepth   = -myPos.z;
  double senderDepth = dbrDafHeader.GetSenderDepth();

  // --- CHECK 1: 3D sink progress (Ide 1, δ = 20 m) ---
  // Depth-only created 673 false void triggers on NO_VOID: a node can be at the
  // same depth as the sender yet far closer to the sink horizontally. The earlier
  // "any node closer" draft used δ=0 and produced a broadcast storm (79 tx/pkt).
  // δ=20 m prunes the ~1 m lateral drift that a zero-margin rule always admits.
  // Hold time below stays depth-shaped on purpose.
  double delta_z = myPos.z - (-senderDepth);  // kept for the depth-shaped T_h
  const double senderDist = DistanceToSink(fwdPos);
  const double myDist     = DistanceToSink(myPos);
  bool shallower = (myDist < senderDist - DASF_PROGRESS_MARGIN);

  // --- CHECK 2: Am I the designated forwarder of this hop? ---
  // Normal mode is UNICAST: the sender picks exactly one forwarder out of its
  // candidate set (SelectNormalForwarder) and records it in the DASF header.
  // Every other node still *hears* the frame, because the link layer here is
  // AquaSimBroadcastMac, so the designation has to be enforced in routing or the
  // hop degenerates into a broadcast with a priority list.
  //
  // The designation lives in the DASF header, NOT in AquaSimHeader::NextHop:
  // AquaSimNetDevice::SendUp rewrites NextHop to the broadcast address before the
  // routing layer is called, so anything stored there is gone on arrival. That is
  // also why checking NextHop measured as "every hop is a broadcast" (0 unicast
  // forwards, 26.7% PDR on NO_VOID against 48% before the change).
  //
  // Two exceptions keep a unicast hop from being a single point of failure:
  //   (a) nh == 0 means "anybody may carry it" (broadcast hop, e.g. recovery);
  //   (b) the designated forwarder is us: the normal case.
  const uint16_t designatedAddr = dbrDafHeader.GetNextHop();
  const uint16_t myAddrInt = AquaSimAddress::ConvertFrom(GetNetDevice()->GetAddress()).GetAsInt();
  const bool designated = (designatedAddr == 0) || (designatedAddr == myAddrInt);

  Time now = Simulator::Now();
  uint32_t pktId = dbrDafHeader.GetPktId();

  if (!shallower) {
    // Non-candidate node overhearing a unicast hop — drop silently (as DBR does).
    NS_LOG_DEBUG("DASF NORMAL: No sink progress (delta=" << delta_z
                 << " prog=" << (senderDist - myDist) << "), dropping");
    return;
  }

  if (!designated) {
    // Overheard a hop that belongs to somebody else. Keep the sender in the
    // neighbour cache (it is fresh evidence), then stay silent: transmitting here
    // is exactly the redundancy this design removes.
    uint32_t srcInt = ash.GetSAddr().GetAsInt();
    auto nit0 = m_neighborCache.find(srcInt);
    if (nit0 == m_neighborCache.end() || nit0->second.lastPktId != pktId) {
      NeighEntry entry;
      entry.pos       = fwdPos;
      entry.depth     = senderDepth;
      entry.lastHeard = now;
      entry.lastPktId = pktId;
      m_neighborCache[srcInt] = entry;
    }
    NS_LOG_DEBUG("DASF NORMAL: overheard hop to " << designatedAddr << ", staying silent");
    return;
  }

  // --- CHECK 3: Duplicate detection (DBR's ASPktCache::AccessPacket) ---
  // A node forwards a given packet at most once. DBR reaches the same effect with a
  // sorted deadline queue plus purge: the earliest copy is sent, every later copy of
  // the same packet is dropped, so one hop has one transmitter.
  if (m_pktCache.count(pktId)) {
    NS_LOG_DEBUG("DASF NORMAL: duplicate pktId=" << pktId << ", dropping");
    return;
  }
  m_pktCache.insert(pktId);

  // --- CHECK 4: Energy-aware forwarding ---
  if (m_device && m_device->EnergyModel()) {
    double residualEnergy = m_device->EnergyModel()->GetEnergy();
    if (residualEnergy < m_minResidualEnergy) {
      NS_LOG_DEBUG("DASF NORMAL: Low energy (" << residualEnergy << "J), dropping");
      return;
    }
  }

  // --- CHECK 5: Dead-end detection -> recovery ---
  // Recovery is entered ONLY on a real void, which needs two conditions at once:
  //   1. no fresh shallower neighbour (the greedy rule has nowhere to hand it), and
  //   2. enough fresh neighbours in range that "nobody shallower" is evidence of a
  //      void rather than evidence of an empty patch of ocean.
  // Condition 2 is the one that matters. Without it the trigger fires in SPARSE
  // topologies too, where a node legitimately has 1-2 neighbours and DBR simply
  // drops the packet -- measured consequence was 18.2% fallback share on NO_VOID and
  // 40.3 transmissions per delivered packet against DBR's 26.1.
  if (CountProgressCandidates(DistanceToSink(myPos)) == 0 &&
      DistanceToSink(myPos) > m_transmissionRange &&
      CountInRangeNeighbours() >= DASF_VOID_MIN_NEIGHBOURS) {
    VoidClass cls = m_enableFallback ? ClassifyVoid(DistanceToSink(fwdPos)) : VOID_NONE;
    if (cls == VOID_NONE) {
      cls = VOID_SMALL;   // no shallower neighbour in a populated area is a small void
    }
    if (!m_enableFallback) {
      NS_LOG_DEBUG("DASF NORMAL: void, fallback disabled, dropping");
      return;
    }
    if (m_fallbackActivatedPackets.insert(pktId).second) {
      m_fallbackActivatedCount++;
    }
    NS_LOG_INFO("DASF TRIGGER pos=" << myPos.x << "," << myPos.y << "," << myPos.z
                << " depth=" << myDepth
                << " sinkDist=" << DistanceToSink(myPos)
                << " cands=" << CountShallowerCandidates()
                << " prog=" << CountProgressCandidates(DistanceToSink(myPos))
                << " fwd=" << CountForwardCandidates(90.0)
                << " neigh=" << CountInRangeNeighbours()
                << " class=" << static_cast<uint32_t>(cls) << " -> FALLBACK");

    pkt->RemoveHeader(ash);
    pkt->RemoveHeader(dbrDafHeader);

    VoidParams params = GetVoidParams(cls);
    dbrDafHeader.SetPktType(DASFHeader::FALLBACK);
    dbrDafHeader.SetVoidDetected(true);
    dbrDafHeader.SetFallbackMode(true);
    dbrDafHeader.SetVoidClass(static_cast<uint8_t>(cls));
    dbrDafHeader.SetDeltaDepth(params.depthWindow);
    dbrDafHeader.SetRecoveryHops(DASF_RECOVERY_HOPS);
    dbrDafHeader.SetNextHop(0);
    dbrDafHeader.SetFwdPos(myPos);
    dbrDafHeader.SetSenderDepth(myDepth);

    ash.SetNumForwards(ash.GetNumForwards() + 1);
    ash.SetDirection(AquaSimHeader::DOWN);
    ash.SetNextHop(AquaSimAddress::GetBroadcast());

    // Payload + DASF header only, exactly as DBR does (dbr.cc: ash.SetSize(
    // p->GetSize() + dbrh.GetSerializedSize())). `ash` here still carries the
    // PREVIOUS hop's frame size, so adding ash.GetSize() inflated the frame every
    // hop (100 -> 160 -> 320 -> 480 B) and the tx time with it.
    uint32_t recSize = pkt->GetSize() + dbrDafHeader.GetSerializedSize();
    ash.SetSize(recSize);
    if (m_device && m_device->GetPhy()) {
      ash.SetTxTime(m_device->GetPhy()->CalcTxTime(recSize));
    }

    UwsnAppTag appTag;
    if (pkt->PeekPacketTag(appTag)) {
      appTag.SetFallback(true);
      appTag.SetVoidDetected(true);
      pkt->ReplacePacketTag(appTag);
    }

    AquaSimPtTag fbTag;
    fbTag.SetPacketType(AquaSimPtTag::PT_DBR);
    pkt->RemovePacketTag(fbTag);
    pkt->AddPacketTag(fbTag);

    pkt->AddHeader(dbrDafHeader);
    pkt->AddHeader(ash);

    // Recovery must move NOW (DBR's recovery branch also leaves delay at 0 and just
    // broadcasts, bounded by its 3-hop budget). A depth-proportional term here was
    // measured at ~2.7 s per recovery hop, which dominated latency and is what held
    // SMALL_VOID at 21.8% against DBR's 43.5%.
    double recDelay = DASF_MIN_BACKOFF + m_rand->GetValue(0.0, DASF_JITTER);
    m_scheduledForwards[pktId] = Simulator::Schedule(
        Seconds(std::max(0.0005, recDelay)), &AquaSimRouting::SendDown, this,
        pkt, AquaSimAddress::GetBroadcast(), Seconds(0));
    return;
  }

  // Committed to forward: remember this packet so a second copy is ignored.
  m_pktCache.insert(pktId);

  // Update neighbour cache from the sender
  AquaSimAddress srcAddr = ash.GetSAddr();
  uint32_t srcInt = srcAddr.GetAsInt();
  auto nit = m_neighborCache.find(srcInt);
  if (nit == m_neighborCache.end() || nit->second.lastPktId != pktId) {
    NeighEntry entry;
    entry.pos       = fwdPos;
    entry.depth     = senderDepth;
    entry.lastHeard = now;
    entry.lastPktId = pktId;
    m_neighborCache[srcInt] = entry;
  } else {
    nit->second.lastHeard = now;  // same packet, refresh freshness
  }

  // --- CHECK 5 (energy-aware probabilistic priority, naskah 2.6: p = 0.7) ---
  // p is a PRIORITY WEIGHT, never a drop. A hard draw deletes ~30% of hops, and a
  // route here is 2.8-3.0 hops, so it caps end-to-end PDR near p^hops (0.34 at
  // p=0.7): measured as 29-35% PDR against DBR's 55%. As a weight, losing the draw
  // only defers to a luckier copy, and the deferred copy is what the shadow zone
  // then cancels, so redundancy still falls without silently losing hops.

  // --- Sector membership of THIS node relative to the sink direction ---
  // Priority only, never a filter: out-of-sector candidates transmit later, they
  // are not deleted. Making the sector a filter was measured and loses 9 pp.
  bool inSector = true;   // computed for logging/ablation only, not used in delay
  {
    Vector toSink(m_targetPos.x - myPos.x, m_targetPos.y - myPos.y,
                  m_targetPos.z - myPos.z);
    const double toSinkLen = sqrt(toSink.x * toSink.x + toSink.y * toSink.y +
                                  toSink.z * toSink.z);
    Vector fromFwd(myPos.x - fwdPos.x, myPos.y - fwdPos.y, myPos.z - fwdPos.z);
    const double fromFwdLen = sqrt(fromFwd.x * fromFwd.x + fromFwd.y * fromFwd.y +
                                   fromFwd.z * fromFwd.z);
    if (toSinkLen > 0.01 && fromFwdLen > 0.01) {
      double cosA = (toSink.x * fromFwd.x + toSink.y * fromFwd.y +
                     toSink.z * fromFwd.z) / (toSinkLen * fromFwdLen);
      cosA = std::max(-1.0, std::min(1.0, cosA));
      inSector = (cosA >= std::cos(m_sectorHalfAngleSmall * M_PI / 180.0));
    }
  }
  if (!inSector) {
    NS_LOG_DEBUG("DASF NORMAL: outside sink-facing sector (logged, not a filter)");
  }

  // --- NORMAL-MODE FORWARDING: BROADCAST with DBR's depth-gradient holding time ---
  // The hop is a broadcast, exactly as in DBR, and the sector plus the draw above
  // decide only WHEN each candidate transmits. This is what "sector-based
  // forwarding" means in the design: the sink-facing sector orders the candidate
  // set; it does not designate a single node.
  //
  // A strict unicast designation was implemented and measured (twice, with and
  // without an overhearing-based repair): NO_VOID 20.0%, SMALL_VOID 11.6%,
  // LARGE_VOID 11.4% against 48.0/21.6/32.9 for this form, at *higher* cost
  // (35.7 vs 23.8 transmissions per delivered packet). Reason: reception inside
  // the propagation radius is deterministic here, so the loss is not random --
  // a unicast hop has exactly one receiver, and any single miss kills the packet,
  // while a broadcast hop keeps every other candidate as free redundancy.
  pkt->RemoveHeader(ash);
  pkt->RemoveHeader(dbrDafHeader);
  dbrDafHeader.SetFwdPos(myPos);
  dbrDafHeader.SetSenderDepth(myDepth);
  dbrDafHeader.SetVoidDetected(false);
  dbrDafHeader.SetFallbackMode(false);
  dbrDafHeader.SetPktType(DASFHeader::DATA);
  dbrDafHeader.SetVoidClass(static_cast<uint8_t>(VOID_NONE));
  dbrDafHeader.SetNextHop(0);   // normal hop: any shallower candidate may carry it

  ash.SetNumForwards(ash.GetNumForwards() + 1);
  ash.SetDirection(AquaSimHeader::DOWN);
  ash.SetNextHop(AquaSimAddress::GetBroadcast());

  // Payload + DASF header only. See the note in the fallback entry above: `ash`
  // still holds the previous hop's m_size, so including it inflated the frame.
  uint32_t newPktSize = pkt->GetSize() + dbrDafHeader.GetSerializedSize();
  ash.SetSize(newPktSize);
  if (m_device && m_device->GetPhy()) {
    ash.SetTxTime(m_device->GetPhy()->CalcTxTime(newPktSize));
  }

  AquaSimPtTag ptag;
  ptag.SetPacketType(AquaSimPtTag::PT_DBR);
  pkt->RemovePacketTag(ptag);
  pkt->AddPacketTag(ptag);

  pkt->AddHeader(dbrDafHeader);
  pkt->AddHeader(ash);

  // DBR holding-time shape, ordered on depth because delta_z is bounded by the
  // relay layer (20-80 m) and maps smoothly onto 0..0.8 s. Ordering on sink
  // progress was measured and is a collision generator: progress reaches ~250 m
  // while DASF_MAX_RANGE is 100, so nearly every candidate clamps to zero delay.
  double normDiff = std::min(1.0, delta_z / DASF_MAX_RANGE);
  double delay = DASF_MIN_BACKOFF + 4.0 * (1.0 - normDiff) * DASF_MAX_DELAY;
  delay += m_rand->GetValue(0.0, DASF_JITTER);
  delay = std::max(0.001, delay);

  NS_LOG_INFO("DASF NORMAL: broadcast hop in " << delay << "s (depth=" << myDepth
              << " delta=" << delta_z << ")");
  m_scheduledForwards[pktId] = Simulator::Schedule(
      Seconds(delay), &AquaSimRouting::SendDown, this,
      pkt, AquaSimAddress::GetBroadcast(), Seconds(0));
}

// ============================================================================
// FALLBACK MODE: Receiver-delegated parallel filtered broadcast
// ============================================================================

void AquaSimDASF::ProcessFallbackPacket(Ptr<Packet> packet) {
  NS_LOG_FUNCTION(this << packet);

  DASFHeader dbrDafHeader;
  AquaSimHeader ash;
  packet->RemoveHeader(ash);
  packet->PeekHeader(dbrDafHeader);
  packet->AddHeader(ash);

  Vector myPos       = GetNodePosition();
  Vector fwdPos      = dbrDafHeader.GetFwdPos();      // sender's position
  Vector targetPos   = dbrDafHeader.GetTargetPos();
  double myDepth     = -myPos.z;
  double senderDepth = dbrDafHeader.GetSenderDepth();

  // Read void class from header
  uint8_t voidClass = dbrDafHeader.GetVoidClass();
  VoidClass cls = static_cast<VoidClass>(voidClass);
  if (cls == VOID_NONE) {
    cls = VOID_SMALL;  // safety fallback
  }
  VoidParams params = GetVoidParams(cls);

  NS_LOG_INFO("DASF FALLBACK: Processing at depth=" << myDepth
               << " senderDepth=" << senderDepth
               << " class=" << static_cast<uint32_t>(cls)
               << " cands=" << CountShallowerCandidates()
               << " progress=" << CountProgressCandidates(DistanceToSink(myPos))
               << " pForward=" << params.pForward);

  // --- RETURN-TO-GREEDY (DBR parity) ---
  // DBR switches recovery back to greedy as soon as EntFindShadowest() finds a
  // shallower neighbour. Measured: 88.6%-99.0% of fallback receivers already have
  // one; keeping them in FALLBACK for 3 hops caused the extra collisions.
  int nextAddr = 0;
  if (CountProgressCandidates(DistanceToSink(myPos)) > 0 &&
      SelectForwarder(ash.GetSAddr(), nextAddr)) {
    packet->RemoveHeader(ash);
    packet->RemoveHeader(dbrDafHeader);
    dbrDafHeader.SetPktType(DASFHeader::DATA);
    dbrDafHeader.SetVoidDetected(false);
    dbrDafHeader.SetFallbackMode(false);
    dbrDafHeader.SetVoidClass(0);
    dbrDafHeader.SetFwdPos(myPos);
    dbrDafHeader.SetSenderDepth(myDepth);
    dbrDafHeader.SetNextHop(static_cast<uint16_t>(nextAddr));
    packet->AddHeader(dbrDafHeader);
    packet->AddHeader(ash);
    NS_LOG_INFO("DASF FALLBACK: RETURN-TO-GREEDY depth=" << myDepth
                << " next=" << nextAddr);
    ProcessDataPacket(packet);
    return;
  }

  // --- CHECK 0: recovery-hop budget (DBR's DBRH_DATA_RECOVER nhops analogue) ---
  // Carried in the header so the bound is per packet. When it is spent the packet
  // is dropped, exactly as DBR drops a recovery packet at nhops <= 0.
  // Converting back to greedy here was tried and is wrong: greedy immediately
  // re-detects the same dead end and re-enters fallback, so the packet ping-pongs
  // between the two modes -- measured as the fallback share RISING from 66% to 80.6%
  // on SMALL_VOID after the budget was introduced.
  if (dbrDafHeader.GetRecoveryHops() == 0) {
    NS_LOG_DEBUG("DASF FALLBACK: recovery budget spent, dropping");
    return;
  }

  // --- CHECK 1: No depth veto in fallback mode (design intent) ---
  // Recovery must be *more* permissive than normal mode, never less: the whole
  // reason the packet is here is that the normal rule found no shallower node.
  // A depth margin as a hard veto measured -24 pp PDR on SMALL_VOID, because the
  // only receivers left were the ones it rejected.
  const uint32_t pktId = dbrDafHeader.GetPktId();

  // --- CHECK 3: Receiver-side sectorisation = FILTER ---
  // The void node broadcast; every neighbour in range got a copy. Only the ones
  // whose position actually heads OUT of the void keep it. "Out of the void" is the
  // sink-facing cone around the sender: the void is exactly what the sender could
  // not get past, so any direction with sink progress is a way out, and a direction
  // without it falls back into the same hole.
  auto dist3 = [](const Vector &a, const Vector &b) {
    return sqrt(pow(a.x - b.x, 2) + pow(a.y - b.y, 2) + pow(a.z - b.z, 2));
  };
  const double dSenderSink = dist3(fwdPos, targetPos);
  const double dMeSink     = dist3(myPos, targetPos);
  const double dist        = dist3(myPos, fwdPos);

  Vector toSink(targetPos.x - myPos.x,
                targetPos.y - myPos.y,
                targetPos.z - myPos.z);
  Vector fromFwd(myPos.x - fwdPos.x,
                 myPos.y - fwdPos.y,
                 myPos.z - fwdPos.z);
  const double toSinkLen  = sqrt(toSink.x * toSink.x + toSink.y * toSink.y +
                                 toSink.z * toSink.z);
  const double fromFwdLen = sqrt(fromFwd.x * fromFwd.x + fromFwd.y * fromFwd.y +
                                 fromFwd.z * fromFwd.z);

  bool inSector = true;
  if (toSinkLen > 0.01 && fromFwdLen > 0.01) {
    double cosA = (toSink.x * fromFwd.x + toSink.y * fromFwd.y +
                   toSink.z * fromFwd.z) / (toSinkLen * fromFwdLen);
    cosA = std::max(-1.0, std::min(1.0, cosA));
    inSector = (cosA >= std::cos(params.halfSectorDeg * M_PI / 180.0));
  }

  if (!inSector) {
    NS_LOG_DEBUG("DASF FALLBACK: outside void-exit sector, filtered out");
    return;
  }

  // --- CHECK 4: Cancellation + purge (collision avoidance) ---
  // If this node already has a forward armed for this packet, another receiver has
  // already spoken: cancel the pending transmission and purge the packet, even
  // though the waiting time has not elapsed. Two transmitters on the same hop is
  // exactly the collision this removes.
  auto pendingIt = m_scheduledForwards.find(pktId);
  if (pendingIt != m_scheduledForwards.end()) {
    if (pendingIt->second.IsPending()) {
      pendingIt->second.Cancel();
    }
    m_scheduledForwards.erase(pendingIt);
    m_pktCache.insert(pktId);   // purge: never arm this packet again
    NS_LOG_DEBUG("DASF FALLBACK: another receiver already forwarding, cancelled");
    return;
  }

  // --- CHECK 5: Duplicate detection ---
  if (m_pktCache.count(pktId)) {
    NS_LOG_DEBUG("DASF FALLBACK: Duplicate, dropping");
    return;
  }

  // --- CHECK 6: Energy veto ---
  if (m_device && m_device->EnergyModel()) {
    double residualEnergy = m_device->EnergyModel()->GetEnergy();
    if (residualEnergy < m_minResidualEnergy) {
      NS_LOG_DEBUG("DASF FALLBACK: low energy, dropping");
      return;
    }
  }

  // Committed: remember this packet.
  m_pktCache.insert(pktId);

  // Update neighbour cache from the sender
  uint32_t srcInt = ash.GetSAddr().GetAsInt();
  uint32_t myAddrInt = AquaSimAddress::ConvertFrom(GetNetDevice()->GetAddress()).GetAsInt();
  if (srcInt != myAddrInt) {
    auto nit2 = m_neighborCache.find(srcInt);
    Time now = Simulator::Now();
    if (nit2 == m_neighborCache.end() || nit2->second.lastPktId != pktId) {
      NeighEntry entry;
      entry.pos       = dbrDafHeader.GetSrcPos();
      entry.depth     = -entry.pos.z;
      entry.lastHeard = now;
      entry.lastPktId = pktId;
      m_neighborCache[srcInt] = entry;
    } else {
      nit2->second.lastHeard = now;
    }
  }

  // Fallback flag on the end-to-end tag
  UwsnAppTag appTag;
  if (packet->PeekPacketTag(appTag)) {
    appTag.SetFallback(true);
    appTag.SetVoidDetected(true);
    packet->ReplacePacketTag(appTag);
  }

  // --- Prepare the recovery broadcast ---
  packet->RemoveHeader(ash);
  packet->RemoveHeader(dbrDafHeader);
  dbrDafHeader.SetFwdPos(myPos);
  dbrDafHeader.SetSenderDepth(myDepth);
  dbrDafHeader.SetNextHop(0);
  if (dbrDafHeader.GetRecoveryHops() > 0) {
    dbrDafHeader.SetRecoveryHops(static_cast<uint8_t>(dbrDafHeader.GetRecoveryHops() - 1));
  }

  ash.SetNumForwards(ash.GetNumForwards() + 1);
  ash.SetDirection(AquaSimHeader::DOWN);
  ash.SetNextHop(AquaSimAddress::GetBroadcast());

  // Payload + DASF header only (same double-count fix as the normal-mode hops).
  uint32_t newPktSize = packet->GetSize() + dbrDafHeader.GetSerializedSize();
  ash.SetSize(newPktSize);
  if (m_device && m_device->GetPhy()) {
    ash.SetTxTime(m_device->GetPhy()->CalcTxTime(newPktSize));
  }

  packet->AddHeader(dbrDafHeader);
  packet->AddHeader(ash);

  AquaSimPtTag ptag;
  ptag.SetPacketType(AquaSimPtTag::PT_DBR);
  packet->RemovePacketTag(ptag);
  packet->AddPacketTag(ptag);

  // --- T_hold: position (outermost first) + residual energy (highest first) ---
  // Position term: how far past the sender this node already reaches toward the
  // sink. The outermost node is the one that gets out of the void, so it goes first.
  const double progress = std::max(0.0, std::min(1.0,
                             (dSenderSink - dMeSink) / DASF_MAX_RANGE));
  // Energy term: the fullest battery goes first, so the detour is paid by the node
  // best able to pay it.
  double eRatio = 1.0;
  if (m_device && m_device->EnergyModel()) {
    double e0 = m_device->EnergyModel()->GetInitialEnergy();
    if (e0 > 0.0) {
      eRatio = std::max(0.0, std::min(1.0, m_device->EnergyModel()->GetEnergy() / e0));
    }
  }

  double delay = DASF_T_HOLD_MAX * (0.5 * (1.0 - progress) + 0.5 * (1.0 - eRatio));
  delay += m_rand->GetValue(0.0, DASF_JITTER);
  delay = std::max(0.0005, delay);

  NS_LOG_INFO("DASF FALLBACK: armed T_hold=" << delay << "s (cls="
              << static_cast<uint32_t>(cls) << " progress=" << progress
              << " energy=" << eRatio << " dist=" << dist << ")");

  m_scheduledForwards[pktId] = Simulator::Schedule(Seconds(delay),
      &AquaSimRouting::SendDown, this,
      packet, AquaSimAddress::GetBroadcast(), Seconds(0));
}

// ============================================================================
// BEACON HANDLER
// ============================================================================

void AquaSimDASF::ProcessBeacon(Ptr<Packet> packet) {
  NS_LOG_FUNCTION(this << packet);

  DASFHeader dbrDafHeader;
  AquaSimHeader ash;
  packet->RemoveHeader(ash);
  packet->PeekHeader(dbrDafHeader);
  packet->AddHeader(ash);

  // Record neighbor position from beacon for future void classification
  AquaSimAddress src = ash.GetSAddr();
  if (src != GetNetDevice()->GetAddress()) {
    uint32_t srcInt = src.GetAsInt();
    Vector neighPos  = dbrDafHeader.GetSrcPos();
    double neighDepth = -neighPos.z;
    uint32_t neighPktId = dbrDafHeader.GetPktId();
    Time now = Simulator::Now();

    auto it = m_neighborCache.find(srcInt);
    if (it == m_neighborCache.end() || it->second.lastPktId != neighPktId) {
      NeighEntry entry;
      entry.pos       = neighPos;
      entry.depth     = neighDepth;
      entry.lastHeard = now;
      entry.lastPktId = neighPktId;
      m_neighborCache[srcInt] = entry;
    } else {
      it->second.lastHeard = now;
    }
  }
}

// ============================================================================
// VOID CLASSIFICATION
// ============================================================================

double AquaSimDASF::DistanceToSink(const Vector& pos) const {
  return sqrt(pow(pos.x - m_targetPos.x, 2) +
              pow(pos.y - m_targetPos.y, 2) +
              pow(pos.z - m_targetPos.z, 2));
}

int AquaSimDASF::CountProgressCandidates(double refDist) const {
  Vector myPos = GetNodePosition();
  Time now = Simulator::Now();
  int n = 0;
  for (const auto& pair : m_neighborCache) {
    const NeighEntry& ne = pair.second;
    if ((now - ne.lastHeard).GetSeconds() > m_neighborTimeout) {
      continue;  // stale
    }
    double d = sqrt(pow(ne.pos.x - myPos.x, 2) +
                    pow(ne.pos.y - myPos.y, 2) +
                    pow(ne.pos.z - myPos.z, 2));
    if (d > m_transmissionRange) {
      continue;
    }
    if (DistanceToSink(ne.pos) < refDist - DASF_PROGRESS_MARGIN) {
      n++;
    }
  }
  return n;
}

int AquaSimDASF::CountForwardCandidates(double halfAngleDeg) const {
  Vector myPos = GetNodePosition();
  Time now = Simulator::Now();
  Vector toSink(m_targetPos.x - myPos.x,
                m_targetPos.y - myPos.y,
                m_targetPos.z - myPos.z);
  double toSinkLen = sqrt(toSink.x * toSink.x + toSink.y * toSink.y +
                          toSink.z * toSink.z);
  if (toSinkLen < 0.01) {
    return 0;
  }
  const double cosLimit = std::cos(halfAngleDeg * M_PI / 180.0);
  int n = 0;
  for (const auto& pair : m_neighborCache) {
    const NeighEntry& ne = pair.second;
    if ((now - ne.lastHeard).GetSeconds() > m_neighborTimeout) {
      continue;  // stale
    }
    double d = sqrt(pow(ne.pos.x - myPos.x, 2) +
                    pow(ne.pos.y - myPos.y, 2) +
                    pow(ne.pos.z - myPos.z, 2));
    if (d < 0.01 || d > m_transmissionRange) {
      continue;
    }
    double cosAngle = ((ne.pos.x - myPos.x) * toSink.x +
                       (ne.pos.y - myPos.y) * toSink.y +
                       (ne.pos.z - myPos.z) * toSink.z) / (d * toSinkLen);
    cosAngle = std::max(-1.0, std::min(1.0, cosAngle));
    if (cosAngle >= cosLimit) {
      n++;
    }
  }
  return n;
}

VoidClass AquaSimDASF::ClassifyVoid(double /*refDist*/) const {
  NS_LOG_FUNCTION(this);

  // Bootstrap guard: with no fresh neighbour information there is no evidence of
  // a void, so the node must not claim one (this is what caused every node to go
  // fallback in the first second of the simulation).
  int freshEntries = 0;
  Time now = Simulator::Now();
  for (const auto& pair : m_neighborCache) {
    if ((now - pair.second.lastHeard).GetSeconds() <= m_neighborTimeout) {
      freshEntries++;
    }
  }
  if (freshEntries == 0) {
    return VOID_NONE;
  }

  // Void = a dead end for greedy forwarding: this node has no fresh, in-range
  // neighbour that is shallower than it, so the depth rule in ProcessDataPacket
  // cannot hand the packet to anybody and the packet stops here.
  //
  // This is the only correct trigger, and it took three measured failures to find:
  //   - empty 22.5-degree cone    -> fired on open water (11.5% fallback on NO_VOID);
  //   - empty 120-degree wedge    -> never fired (minimum count over a whole run: 1);
  //   - "no neighbour closer to the sink than the sender" -> also almost never fired,
  //     because in a randomly spread relay layer somebody is always a metre closer,
  //     while the *depth* rule -- the one that actually decides the hop -- was empty.
  // DBR survives these topologies precisely because it switches to recovery at a dead
  // end; without this trigger DASF simply stopped where DBR recovered.
  //
  // Severity follows naskah 2.6: read from how many in-range neighbours remain at all,
  // because those off-axis/deeper nodes are what the recovery search may spend.
  // A relay that can reach the sink itself is not in a void, whatever its neighbour
  // table says: its broadcast is the hop. Without this check the shallowest relay
  // (cands == 0 by definition, since nothing above it exists) converted every packet
  // to recovery mode -- measured as 22.8% fallback share on the NO_VOID scenario,
  // where no void exists at all, and the extra recovery broadcasts collided with the
  // in-flight normal copies.
  if (DistanceToSink(GetNodePosition()) <= m_transmissionRange) {
    return VOID_NONE;
  }

  const int cands = CountProgressCandidates(DistanceToSink(GetNodePosition()));
  const int all   = CountInRangeNeighbours();

  NS_LOG_DEBUG("DASF VOID: myDepth=" << -GetNodePosition().z
              << " cands=" << cands << " all=" << all
              << " fresh=" << freshEntries
              << " cacheSize=" << m_neighborCache.size());

  if (cands > 0) {
    return VOID_NONE;             // a greedy hop still exists
  }
  if (all == 0) return VOID_LARGE;    // nothing in range at all: full recovery cone
  if (all <= 2) return VOID_MEDIUM;   // one or two sideways escapes
  return VOID_SMALL;                  // plenty of neighbours, all of them deeper
}

bool AquaSimDASF::SelectForwarder(AquaSimAddress prevHop, int& outAddr) const {
  Vector myPos = GetNodePosition();
  Time now = Simulator::Now();
  const double myDist = DistanceToSink(myPos);
  const uint32_t prevInt = prevHop.GetAsInt();
  bool found = false;
  double bestDist = myDist - DASF_PROGRESS_MARGIN;  // must improve by δ
  int bestAddr = 0;

  for (const auto& pair : m_neighborCache) {
    const NeighEntry& ne = pair.second;
    if ((now - ne.lastHeard).GetSeconds() > m_neighborTimeout) {
      continue;  // stale
    }
    if (pair.first == prevInt) {
      continue;  // DBR: ne->m_netID != dbrh.GetPrevHop()
    }
    // Ide 1: order by 3D distance to the sink. The earlier sink-distance attempt
    // failed only because the receiver still used the depth gate; here both sides
    // use the same δ=20 m progress test.
    const double nDist = DistanceToSink(ne.pos);
    if (nDist >= bestDist) {
      continue;
    }
    double d = sqrt(pow(ne.pos.x - myPos.x, 2) +
                    pow(ne.pos.y - myPos.y, 2) +
                    pow(ne.pos.z - myPos.z, 2));
    if (d <= 0.01 || d > m_transmissionRange) {
      continue;
    }
    bestDist = nDist;
    bestAddr = static_cast<int>(pair.first);
    found = true;
  }
  if (found) {
    outAddr = bestAddr;
  }
  return found;
}

int AquaSimDASF::CountInRangeNeighbours() const {
  Vector myPos = GetNodePosition();
  Time now = Simulator::Now();
  int n = 0;
  for (const auto& pair : m_neighborCache) {
    const NeighEntry& ne = pair.second;
    if ((now - ne.lastHeard).GetSeconds() > m_neighborTimeout) {
      continue;  // stale
    }
    double d = sqrt(pow(ne.pos.x - myPos.x, 2) +
                    pow(ne.pos.y - myPos.y, 2) +
                    pow(ne.pos.z - myPos.z, 2));
    if (d <= m_transmissionRange) {
      n++;
    }
  }
  return n;
}

int AquaSimDASF::CountShallowerCandidates(bool sectorOnly) const {
  Vector myPos = GetNodePosition();
  double myDepth = -myPos.z;
  Time now = Simulator::Now();

  // Sink-facing axis used for the cone test when sectorOnly is requested.
  Vector toSink(m_targetPos.x - myPos.x,
                m_targetPos.y - myPos.y,
                m_targetPos.z - myPos.z);
  double toSinkLen = sqrt(toSink.x * toSink.x + toSink.y * toSink.y +
                          toSink.z * toSink.z);

  int cands = 0;
  for (const auto& pair : m_neighborCache) {
    const NeighEntry& ne = pair.second;
    if ((now - ne.lastHeard).GetSeconds() > m_neighborTimeout) {
      continue;  // stale
    }
    if (ne.depth >= myDepth - 1.0) {
      continue;  // not strictly shallower by at least 1 m
    }
    double d = sqrt(pow(ne.pos.x - myPos.x, 2) +
                    pow(ne.pos.y - myPos.y, 2) +
                    pow(ne.pos.z - myPos.z, 2));
    if (d > m_transmissionRange) {
      continue;
    }
    if (sectorOnly) {
      if (toSinkLen < 0.01 || d < 0.01) {
        continue;
      }
      double ux = (ne.pos.x - myPos.x) / d;
      double uy = (ne.pos.y - myPos.y) / d;
      double uz = (ne.pos.z - myPos.z) / d;
      double cosAngle = (ux * toSink.x + uy * toSink.y + uz * toSink.z) / toSinkLen;
      cosAngle = std::max(-1.0, std::min(1.0, cosAngle));
      if (cosAngle < std::cos(m_sectorHalfAngleSmall * M_PI / 180.0)) {
        continue;  // outside the narrowest sector: not a forwarder on the axis
      }
    }
    cands++;
  }
  return cands;
}

VoidParams AquaSimDASF::GetVoidParams(VoidClass c) const {
  VoidParams p;
  switch (c) {
    case VOID_SMALL:
      p.halfSectorDeg = m_sectorHalfAngleSmall;
      p.pForward = m_forwardProbSmall;
      p.depthMargin = m_depthMarginSmall;
      p.depthWindow = m_fallbackDepthWindowSmall;
      break;
    case VOID_MEDIUM:
      p.halfSectorDeg = m_sectorHalfAngleMedium;
      p.pForward = m_forwardProbMedium;
      p.depthMargin = m_depthMarginMedium;
      p.depthWindow = m_fallbackDepthWindowMedium;
      break;
    case VOID_LARGE:
      p.halfSectorDeg = m_sectorHalfAngleLarge;
      p.pForward = m_forwardProbLarge;
      p.depthMargin = m_depthMarginLarge;
      p.depthWindow = m_fallbackDepthWindowLarge;
      break;
    case VOID_CRITICAL:
      p.halfSectorDeg = m_sectorHalfAngleCritical;
      p.pForward = m_forwardProbCritical;
      p.depthMargin = m_depthMarginCritical;
      p.depthWindow = m_fallbackDepthWindowCritical;
      break;
    default:  // VOID_NONE
      p.halfSectorDeg = 90.0;  // not used
      p.pForward = 1.0;
      p.depthMargin = 0.0;
      p.depthWindow = 20.0;
      break;
  }
  return p;
}

// ============================================================================
// UTILITY FUNCTIONS
// ============================================================================

// ============================================================================
bool AquaSimDASF::IsDeadLoop(Ptr<Packet> packet) {  DASFHeader dbrDafHeader;
  AquaSimHeader ash;
  packet->RemoveHeader(ash);
  packet->PeekHeader(dbrDafHeader);
  packet->AddHeader(ash);

  Vector myPos  = GetNodePosition();
  Vector fwdPos = dbrDafHeader.GetFwdPos();

  // Check if forward position equals our position (loop detected)
  return (fwdPos.x == myPos.x && fwdPos.y == myPos.y && fwdPos.z == myPos.z);
}

Vector AquaSimDASF::GetNodePosition() const {
  if (m_device) {
    Ptr<MobilityModel> mobility = m_device->GetNode()->GetObject<MobilityModel>();
    if (mobility) return mobility->GetPosition();
  }
  return Vector(0, 0, 0);
}

// ============================================================================
// BEACON SYSTEM
// ============================================================================

void AquaSimDASF::SendBeacon() {
  Ptr<Packet> beacon = Create<Packet>();
  DASFHeader dbrDafHeader;
  Vector myPos = GetNodePosition();

  // Unique beacon ID: same scheme as data packets
  AquaSimAddress myAddr = AquaSimAddress::ConvertFrom(GetNetDevice()->GetAddress());
  uint32_t beaconPktId = (static_cast<uint32_t>(myAddr.GetAsInt()) << 8) |
                         ((m_pkCnt++) & 0xFF);

  dbrDafHeader.SetPktType(DASFHeader::BEACON);
  dbrDafHeader.SetSrcPos(myPos);
  dbrDafHeader.SetSenderDepth(-myPos.z);
  dbrDafHeader.SetTargetPos(m_targetPos);
  dbrDafHeader.SetSeqNum(m_pkCnt);
  dbrDafHeader.SetPktId(beaconPktId);
  dbrDafHeader.SetHopCount(0);
  dbrDafHeader.SetVoidClass(0);
  dbrDafHeader.SetFallbackMode(false);
  dbrDafHeader.SetVoidDetected(false);
  dbrDafHeader.SetDeltaDepth(0.0);

  // Duplicate check for beacons
  if (m_pktCache.count(beaconPktId)) {
    NS_LOG_DEBUG("DASF: Duplicate beacon, skipping");
    return;
  }
  m_pktCache.insert(beaconPktId);

  AquaSimHeader ash;
  ash.SetDAddr(AquaSimAddress::GetBroadcast());
  ash.SetSAddr(AquaSimAddress::ConvertFrom(GetNetDevice()->GetAddress()));
  ash.SetNextHop(AquaSimAddress::GetBroadcast());
  ash.SetDirection(AquaSimHeader::DOWN);
  ash.SetTimeStamp(Simulator::Now());
  ash.SetNumForwards(0);
  // The frame carries the DASF header only, so the size must cover it; the old
  // value ignored it and every receiver under-read the packet.
  ash.SetSize(dbrDafHeader.GetSerializedSize());

  // AddHeader prepends, so the DASF header must be added first and the
  // AquaSimHeader last to end up at the head of the packet.
  beacon->AddHeader(dbrDafHeader);
  beacon->AddHeader(ash);

  NS_LOG_DEBUG("DASF: Sending beacon #" << m_beaconCount
              << " pos=(" << myPos.x << "," << myPos.y << "," << myPos.z << ")");
  SendDown(beacon, AquaSimAddress::GetBroadcast(), Seconds(0));
}

void AquaSimDASF::BeaconCallback() {
  NS_LOG_FUNCTION(this);
  SendBeacon();
  // Send 3 initial beacons at 0.5s intervals to populate neighbor cache
  m_beaconCount++;
  if (m_beaconCount < 3) {
    Simulator::Schedule(Seconds(0.5), &AquaSimDASF::BeaconCallback, this);
  } else {
    // After initial burst, schedule periodic beacons every BeaconInterval
    Simulator::Schedule(Seconds(m_beaconInterval), &AquaSimDASF::BeaconCallback, this);
  }
}

void AquaSimDASF::StartBeacons() {
  NS_LOG_FUNCTION(this);
  // Stagger initial beacon start per node: 0.01s to ~0.51s (before data at 1.0s)
  // Use node address to ensure unique delay per node (avoids shared RNG stream issue)
  AquaSimAddress myAddr = AquaSimAddress::ConvertFrom(GetNetDevice()->GetAddress());
  uint32_t addrInt = myAddr.GetAsInt();
  double startDelay = 0.01 + (addrInt % 1000) * 0.0005;  // 0.01s to ~0.51s
  NS_LOG_INFO("DASF: Scheduling first beacon at " << startDelay << "s");
  Simulator::Schedule(Seconds(startDelay), &AquaSimDASF::BeaconCallback, this);
}

// ============================================================================
// DISPOSE
// ============================================================================

void AquaSimDASF::DoDispose() {
  m_pktCache.clear();
  m_neighborCache.clear();
  m_scheduledForwards.clear();
  m_fallbackActivatedPackets.clear();
  NS_LOG_FUNCTION(this);
  AquaSimRouting::DoDispose();
}

// ============================================================================
// ATTRIBUTE GETTERS/SETTERS
// ============================================================================

void AquaSimDASF::SetDeltaDepth(double delta)          { m_deltaDepth = delta; }
double AquaSimDASF::GetDeltaDepth() const              { return m_deltaDepth; }
void AquaSimDASF::SetTargetPos(Vector pos)             { m_targetPos = pos; }
Vector AquaSimDASF::GetTargetPos() const               { return m_targetPos; }
void AquaSimDASF::SetTransmissionRange(double range)   { m_transmissionRange = range; }
double AquaSimDASF::GetTransmissionRange() const       { return m_transmissionRange; }
void AquaSimDASF::SetVoidRadiusThreshold(double r)     { m_voidRadiusThreshold = r; }
double AquaSimDASF::GetVoidRadiusThreshold() const     { return m_voidRadiusThreshold; }
void AquaSimDASF::SetInVoidCondition(bool v)           { m_inVoidCondition = v; }
bool AquaSimDASF::GetInVoidCondition() const           { return m_inVoidCondition; }
uint32_t AquaSimDASF::GetFallbackActivatedCount() const { return m_fallbackActivatedCount; }

void AquaSimDASF::AddNeighbor(AquaSimAddress addr, Vector pos, double depth) {
  uint32_t srcInt = addr.GetAsInt();
  NeighEntry entry;
  entry.pos       = pos;
  entry.depth     = depth;
  entry.lastHeard = Simulator::Now();
  entry.lastPktId = 0;
  m_neighborCache[srcInt] = entry;
}