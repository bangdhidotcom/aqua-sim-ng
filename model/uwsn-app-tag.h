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
 * UWSN end-to-end measurement tag.
 *
 * WHY THIS EXISTS
 * ---------------
 * Aqua-Sim counting tricks (device packet counters, PHY UID sets) mix
 * application data with beacons, control frames and per-hop retransmissions,
 * which makes PDR/delay/overhead impossible to compute correctly.
 *
 * This tag is attached ONCE by the routing protocol at the moment an
 * application packet is injected at its source node, and it travels with
 * every copy of that packet (ns-3 preserves packet tags across
 * Packet::Copy()/AddHeader()). At the sink the harness reads it back and can
 * therefore compute, without any oracle knowledge:
 *
 *   PDR              = unique (srcId, seq) seen at sink / uwsn::Stats::dataGenerated
 *   delay            = Now - genNs      (generation timestamp, not last-hop TxTime)
 *   hop count        = hops             (incremented once per SendDown on the path)
 *   fallback share   = IsFallback()     (set the first time a node uses fallback)
 *   packet overhead  = sum(router SendDownCount) / dataGenerated
 *
 * Only DATA packets carry this tag, so beacons can never pollute the metrics.
 */

#ifndef UWSN_APP_TAG_H
#define UWSN_APP_TAG_H

#include "ns3/tag.h"
#include "ns3/packet.h"
#include "ns3/type-id.h"
#include "ns3/nstime.h"

#include <cstdint>
#include <ostream>

namespace ns3
{

/**
 * \ingroup aqua-sim-ng
 * \brief End-to-end bookkeeping tag for application packets injected by a source.
 */
class UwsnAppTag : public Tag
{
  public:
    UwsnAppTag();
    ~UwsnAppTag() override;

    static TypeId GetTypeId();
    TypeId GetInstanceTypeId() const override;
    uint32_t GetSerializedSize() const override;
    void Serialize(TagBuffer i) const override;
    void Deserialize(TagBuffer i) override;
    void Print(std::ostream& os) const override;

    /** Initialise the tag at the source (resets hops and flags). */
    void Set(uint32_t srcId, uint32_t seq, uint64_t genNs);

    uint32_t GetSrcId() const { return m_srcId; }
    uint32_t GetSeq() const { return m_seq; }
    uint64_t GetGenNs() const { return m_genNs; }
    /** Globally unique key for the logical packet: (srcId << 32) | seq. */
    uint64_t GetKey() const { return (static_cast<uint64_t>(m_srcId) << 32) | m_seq; }

    uint8_t GetHops() const { return m_hops; }
    void SetHops(uint8_t hops) { m_hops = hops; }
    /** Called from AquaSimRouting::SendDown(): number of transmissions so far. */
    void IncHops()
    {
        if (m_hops < 255)
        {
            ++m_hops;
        }
    }

    bool IsFallback() const { return (m_flags & 0x01) != 0; }
    void SetFallback(bool v)
    {
        if (v)
        {
            m_flags |= 0x01;
        }
    }

    bool IsVoidDetected() const { return (m_flags & 0x02) != 0; }
    void SetVoidDetected(bool v)
    {
        if (v)
        {
            m_flags |= 0x02;
        }
    }

  private:
    uint32_t m_srcId;   //!< node id of the source (ns-3 Node::GetId())
    uint32_t m_seq;     //!< per-source sequence number
    uint64_t m_genNs;   //!< generation time in ns (Simulator::Now())
    uint8_t m_hops;     //!< number of transmissions so far
    uint8_t m_flags;    //!< bit0 = fallback used, bit1 = void detected
};

namespace uwsn
{

/** Process-wide counters used by the experiment harness. One run per process. */
struct Stats
{
    uint64_t dataGenerated; //!< application DATA packets injected by all sources
};

Stats& GetStats();
void ResetStats();

} // namespace uwsn

} // namespace ns3

#endif /* UWSN_APP_TAG_H */
