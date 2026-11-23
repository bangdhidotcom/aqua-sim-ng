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

#ifndef AQUA_SIM_ROUTING_DASF_H
#define AQUA_SIM_ROUTING_DASF_H

#include "aqua-sim-routing.h"
#include "aqua-sim-address.h"
#include "aqua-sim-datastructure.h"
#include "ns3/vector.h"
#include "ns3/random-variable-stream.h"
#include "ns3/packet.h"
#include "ns3/header.h"
#include "ns3/event-id.h"
#include <set>
#include <map>
#include <cstdint>

namespace ns3 {

/**
 * \ingroup aqua-sim-ng
 * \brief DASF Header
 *
 * Serialized size: 57 bytes (56 bytes from v1 + 1 byte voidClass)
 * Field order (fixed-point x1000, Z biased by +10000):
 *   srcPos (3×u32), targetPos (3×u32), fwdPos (3×u32),
 *   senderDepth (u32), deltaDepth (u32),
 *   fallbackMode (u8), voidDetected (u8),
 *   seqNum (u32), pktId (u32),
 *   hopCount (u8), pktType (u8),
 *   voidClass (u8)  <-- NEW, written LAST
 */
class DASFHeader : public Header {
public:
  DASFHeader();
  ~DASFHeader() override;

  enum PktType { DATA = 0, BEACON = 1, FALLBACK = 2 };

  // --- Position fields ---
  void SetSrcPos(Vector pos);
  Vector GetSrcPos() const;
  void SetTargetPos(Vector pos);
  Vector GetTargetPos() const;
  void SetFwdPos(Vector pos);
  Vector GetFwdPos() const;

  // --- Depth & range fields ---
  void SetSenderDepth(double depth);
  double GetSenderDepth() const;
  void SetDeltaDepth(double delta);
  double GetDeltaDepth() const;

  // --- Mode flags ---
  void SetFallbackMode(bool mode);
  bool GetFallbackMode() const;
  void SetVoidDetected(bool detected);
  bool GetVoidDetected() const;

  // --- Void class (0..4) ---
  void SetVoidClass(uint8_t cls);
  uint8_t GetVoidClass() const;

  // --- Identification ---
  void SetSeqNum(uint32_t seq);
  uint32_t GetSeqNum() const;
  void SetPktId(uint32_t id);
  uint32_t GetPktId() const;
  void SetHopCount(uint8_t hops);
  uint8_t GetHopCount() const;
  void SetPktType(PktType type);
  PktType GetPktType() const;

  /** Recovery-hop budget, mirroring DBR's DBRH_DATA_RECOVER nhops counter. It is
   *  carried inside the packet so recovery is bounded per packet, not per node. */
  void SetRecoveryHops(uint8_t hops);
  uint8_t GetRecoveryHops() const;

  /** The single node designated to carry this hop in normal mode. Carried in the
   *  DASF header and NOT in AquaSimHeader::NextHop, because AquaSimNetDevice::SendUp
   *  overwrites NextHop with the broadcast address before the routing layer sees
   *  the frame -- anything stored there is lost on arrival. */
  void SetNextHop(uint16_t addr);
  uint16_t GetNextHop() const;


  // Header interface
  uint32_t GetSerializedSize() const override;
  void Serialize(Buffer::Iterator start) const override;
  uint32_t Deserialize(Buffer::Iterator start) override;
  void Print(std::ostream& os) const override;
  TypeId GetInstanceTypeId() const override;
  static TypeId GetTypeId();

private:
  Vector m_srcPos;
  Vector m_targetPos;
  Vector m_fwdPos;
  double m_senderDepth;
  double m_deltaDepth;
  bool m_fallbackMode;
  bool m_voidDetected;
  uint8_t m_voidClass;   // NEW: 0..4
  uint32_t m_seqNum;
  uint32_t m_pktId;
  uint8_t m_hopCount;
  PktType m_pktType;
  uint8_t m_recoveryHops;
  uint16_t m_nextHop;     // designated forwarder for this hop (0 = any/broadcast)
};

/**
 * \ingroup aqua-sim-ng
 * \brief Void severity classification (carried in header, set by sender).
 */
enum VoidClass : uint8_t {
  VOID_NONE      = 0,
  VOID_SMALL     = 1,
  VOID_MEDIUM    = 2,
  VOID_LARGE     = 3,
  VOID_CRITICAL  = 4
};

/**
 * \ingroup aqua-sim-ng
 * \brief Per-void-class forwarding parameters.
 */
struct VoidParams {
  double halfSectorDeg;   // half-angle in degrees
  double pForward;        // forwarding probability
  double depthMargin;     // allow up to this many meters deeper than sender
  double depthWindow;     // |myDepth - senderDepth| must be <= this
};

/**
 * \ingroup aqua-sim-ng
 * \brief Depth-Adaptive Sector-Forwarding (DASF) routing protocol.
 *
 * Public API used by harness:
 *   SetTargetPos/GetTargetPos, SetDeltaDepth/GetDeltaDepth,
 *   SetTransmissionRange/GetTransmissionRange,
 *   SetVoidRadiusThreshold/GetVoidRadiusThreshold (legacy, unused),
 *   SetInVoidCondition/GetInVoidCondition (deprecated, never affects routing),
 *   GetFallbackActivatedCount, AddNeighbor, StartBeacons,
 *   AssignStreams, Recv, DoDispose, static GetTypeId.
 */
class AquaSimDASF : public AquaSimRouting {
public:
  AquaSimDASF();
  ~AquaSimDASF() override;

  static TypeId GetTypeId();
  int64_t AssignStreams(int64_t stream) override;

  bool Recv(Ptr<Packet> packet, const Address& dest, uint16_t protocolNumber) override;

  // --- Configuration attributes (ns-3 Attributes) ---
  void SetDeltaDepth(double delta);
  double GetDeltaDepth() const;
  void SetTargetPos(Vector pos);
  Vector GetTargetPos() const;
  void SetTransmissionRange(double range);
  double GetTransmissionRange() const;
  void SetVoidRadiusThreshold(double r);     // legacy, unused
  double GetVoidRadiusThreshold() const;     // legacy, unused
  void SetInVoidCondition(bool v);           // deprecated, never affects routing
  bool GetInVoidCondition() const;           // deprecated, never affects routing

  uint32_t GetFallbackActivatedCount() const;

  // Neighbor cache pre-population (for simulation cold-start)
  void AddNeighbor(AquaSimAddress addr, Vector pos, double depth);

  // Beacon control (called by test harness after Simulator context exists)
  void StartBeacons();

protected:
  // Core forwarding handlers
  void HandleSourcePacket(Ptr<Packet> pkt);      // application packet -> first DATA/FALLBACK
  void ProcessDataPacket(Ptr<Packet> pkt);       // NORMAL mode (pure DBR)
  void ProcessFallbackPacket(Ptr<Packet> pkt);   // FALLBACK mode (filtered broadcast)
  void ProcessBeacon(Ptr<Packet> pkt);           // Beacon handler

  // Void classification (no oracle; neighbour cache + own pos + sink pos)
  /** Void classification from the neighbour cache only (no oracle).
   *  @param refDist sink-distance the sender already achieved; a neighbour must
   *         beat it to count as a forwarder. */
  VoidClass ClassifyVoid(double refDist) const;
  /** Number of fresh in-range neighbours strictly shallower than this node.
   *  @param sectorOnly restrict the count to the sink-facing cone. */
  int CountShallowerCandidates(bool sectorOnly = false) const;
  /** Number of fresh in-range neighbours closer to the sink than refDist. */
  int CountProgressCandidates(double refDist) const;
  /** Number of fresh in-range neighbours, any depth. Used for void severity. */
  int CountInRangeNeighbours() const;
  /** Shallowest fresh in-range neighbour that is strictly shallower than this
   *  node and is not the node the packet came from (DBR's EntFindShadowest plus
   *  the `ne->m_netID != prevHop` test in DBRH_DATA_RECOVER). Used as the fallback
   *  exit: hand the packet back to normal mode by choosing a forwarder directly.
   *  @param prevHop address the packet came from (never re-selected)
   *  @param outAddr chosen neighbour address as int
   *  @return true when one was found */
  bool SelectForwarder(AquaSimAddress prevHop, int& outAddr) const;

  /** NORMAL-MODE next-hop selection: ONE forwarder, drawn probabilistically from
   *  the fresh shallower candidates, preferring those inside the sink-facing
   *  sector. This is what "sector-based forwarding" means in DASF: the sector is
   *  the candidate set, and the draw is the multi-candidate choice -- not a
   *  broadcast with a priority list.
   *  @param prevHop   address the packet came from (never re-selected)
   *  @param outAddr   chosen neighbour address as int (0 when none)
   *  @param outGain   depth gain of the chosen neighbour (m), for logging
   *  @param outSector whether the chosen neighbour was inside the sector
   *  @return true when a forwarder was chosen */


  /** Number of fresh in-range neighbours inside a wedge of halfAngleDeg toward
   *  the sink. Shallower-only filtering is deliberately NOT applied: this is the
   *  void-detection signal, not a forwarder-selection rule. */
  int CountForwardCandidates(double halfAngleDeg) const;
  /** Euclidean distance from a position to the sink. */
  double DistanceToSink(const Vector& pos) const;
  VoidParams GetVoidParams(VoidClass c) const;

  // Utilities
  bool IsDeadLoop(Ptr<Packet> pkt) override;
  Vector GetNodePosition() const;

  // Beacon system
  void SendBeacon();
  void BeaconCallback();

  void DoDispose() override;

private:
  // --- Configurable parameters (all exposed as ns-3 Attributes) ---
  double m_beaconInterval;               // BeaconInterval = 10 s
  double m_neighborTimeout;              // NeighborTimeout = 30 s
  double m_transmissionRange;            // TransmissionRange = 250 m
  double m_minResidualEnergy;            // MinResidualEnergy = 1.0 J
  Vector m_targetPos;                    // TargetPos (sink)
  double m_deltaDepth;                   // legacy DeltaDepth (unused by decisions)
  double m_voidRadiusThreshold;          // legacy VoidRadiusThreshold (unused)
  bool m_inVoidCondition;                // legacy InVoidCondition (deprecated)

  // Per-void-class parameters (Attributes)
  double m_sectorHalfAngleSmall;         // 22.5 deg
  double m_sectorHalfAngleMedium;        // 22.5 deg
  double m_sectorHalfAngleLarge;         // 30.0 deg
  double m_sectorHalfAngleCritical;      // 30.0 deg
  double m_forwardProbNormal;            // 0.7 (normal mode base value, naskah 2.6)
  double m_forwardProbSmall;             // 0.8
  double m_forwardProbMedium;            // 0.6
  double m_forwardProbLarge;             // 0.4
  double m_forwardProbCritical;          // 0.4
  double m_depthMarginSmall;             // 5 m
  double m_depthMarginMedium;            // 10 m
  double m_depthMarginLarge;             // 15 m
  double m_depthMarginCritical;          // 15 m
  double m_fallbackDepthWindowSmall;     // 20 m
  double m_fallbackDepthWindowMedium;    // 50 m
  double m_fallbackDepthWindowLarge;     // 100 m
  double m_fallbackDepthWindowCritical;  // 100 m

  // Ablation switch: false = pure DBR-shaped greedy (no void detection, no
  // recovery). Used to attribute results to the fallback machinery, and as an
  // axis in the Bab 4 ablation table.
  bool m_enableFallback;

  // --- Packet cache (simple, correct duplicate detection) ---
  std::set<uint32_t> m_pktCache;

  // --- Neighbor position cache (for void classification & fallback) ---
  struct NeighEntry {
    Vector pos;             // known position of this neighbor
    double depth;           // known depth (= -z)
    Time lastHeard;         // simulation time of last reception
    uint32_t lastPktId;     // last packet ID seen from this neighbor (for dedup)
  };
  std::map<uint32_t, NeighEntry> m_neighborCache;  // keyed by srcAddr int

  // --- Scheduled forwards tracking (for DBR-style cancellation) ---
  std::map<uint32_t, EventId> m_scheduledForwards;  // pktId -> scheduled forward event


  // --- State ---
  uint32_t m_pkCnt;                      // per-node sequence counter
  int m_beaconCount;                     // beacon counter for initial bursts
  uint32_t m_fallbackActivatedCount;     // counter for fallback activations (per pktId)
  std::set<uint32_t> m_fallbackActivatedPackets;  // track packets that activated fallback
  Ptr<UniformRandomVariable> m_rand;

  // === DBR-compatible constants (normal mode identical to DBR) ===
  static constexpr double DASF_MAX_DELAY       = 0.2;    // maximal propagation delay per hop (s)
  static constexpr double DASF_MIN_BACKOFF     = 0.0;    // minimal backoff time (s)
  static constexpr double DASF_MAX_RANGE       = 100.0;  // max range for depth normalization (m)
  static constexpr double DASF_JITTER          = 0.005;  // tie-break jitter; must stay
                                                          // well below the depth-gradient
                                                          // spacing or it destroys the
                                                          // DBR holding-time ordering (s)
  static constexpr double DASF_BACKUP_OFFSET   = 0.6;    // extra hold for the backup copy (s)
  static constexpr double DASF_SECTOR_PENALTY  = 0.05;   // hold added outside the
                                                          // sink-facing sector. Must stay
                                                          // below DASF_BACKUP_OFFSET so an
                                                          // in-sector candidate that lost the
                                                          // draw still goes before an
                                                          // out-of-sector one that won it.
  static constexpr double DASF_DEPTH_THRESH    = 0.0;    // must be strictly shallower
  static constexpr double DASF_DETECT_HALFANGLE = 60.0; // void-detection wedge half angle (deg)
  static constexpr double DASF_PROGRESS_EPS     = 5.0;  // min sink-progress to count as forwarder (m)
  static constexpr double DASF_PROGRESS_MARGIN  = 20.0; // Ide 1: 3D greedy margin (m)
  static constexpr double Z_BIAS               = 10000.0; // Z-coordinate serialization bias
  static constexpr uint8_t DASF_RECOVERY_HOPS  = 3;      // recovery budget, DBR's DBR_MAX_HOPS
  // A void needs witnesses. "No shallower neighbour" in a patch with 1-2 neighbours is
  // just sparsity, and treating it as a void made recovery pay for nothing: measured
  // 18.2% fallback share on a NO_VOID sparse run. Requiring this many fresh neighbours
  // before declaring a void is what separates "surrounded by deeper nodes" (a real
  // void) from "nearly alone" (DBR drops those too).
  static constexpr int DASF_VOID_MIN_NEIGHBOURS = 3;
  // Ceiling for the receiver holding time in fallback mode. The design puts T_hold
  // on position and residual energy: the outermost node (a way out of the void) and
  // the fullest battery transmit first. 0.2 s is one DBR-scale hop, enough to order
  // the candidates well before the 3-hop recovery budget expires.
  static constexpr double DASF_T_HOLD_MAX = 0.2;
};

}  // namespace ns3

#endif /* AQUA_SIM_ROUTING_DASF_H */