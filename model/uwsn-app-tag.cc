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
 */

#include "uwsn-app-tag.h"

#include "ns3/log.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("UwsnAppTag");
NS_OBJECT_ENSURE_REGISTERED(UwsnAppTag);

UwsnAppTag::UwsnAppTag()
    : m_srcId(0),
      m_seq(0),
      m_genNs(0),
      m_hops(0),
      m_flags(0)
{
}

UwsnAppTag::~UwsnAppTag() = default;

TypeId
UwsnAppTag::GetTypeId()
{
    static TypeId tid = TypeId("ns3::UwsnAppTag")
                            .SetParent<Tag>()
                            .SetGroupName("AquaSim")
                            .AddConstructor<UwsnAppTag>();
    return tid;
}

TypeId
UwsnAppTag::GetInstanceTypeId() const
{
    return GetTypeId();
}

uint32_t
UwsnAppTag::GetSerializedSize() const
{
    return 4 + 4 + 8 + 1 + 1;
}

void
UwsnAppTag::Serialize(TagBuffer i) const
{
    i.WriteU32(m_srcId);
    i.WriteU32(m_seq);
    i.WriteU64(m_genNs);
    i.WriteU8(m_hops);
    i.WriteU8(m_flags);
}

void
UwsnAppTag::Deserialize(TagBuffer i)
{
    m_srcId = i.ReadU32();
    m_seq = i.ReadU32();
    m_genNs = i.ReadU64();
    m_hops = i.ReadU8();
    m_flags = i.ReadU8();
}

void
UwsnAppTag::Print(std::ostream& os) const
{
    os << "src=" << m_srcId << " seq=" << m_seq << " genNs=" << m_genNs
       << " hops=" << static_cast<uint32_t>(m_hops) << " flags=" << static_cast<uint32_t>(m_flags);
}

void
UwsnAppTag::Set(uint32_t srcId, uint32_t seq, uint64_t genNs)
{
    m_srcId = srcId;
    m_seq = seq;
    m_genNs = genNs;
    m_hops = 0;
    m_flags = 0;
}

namespace uwsn
{

namespace
{
Stats g_stats = {0};
} // namespace

Stats&
GetStats()
{
    return g_stats;
}

void
ResetStats()
{
    g_stats.dataGenerated = 0;
}

} // namespace uwsn

} // namespace ns3
