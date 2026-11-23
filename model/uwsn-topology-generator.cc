#include "uwsn-topology-generator.h"
#include "ns3/log.h"
#include <cmath>
#include <iostream>

namespace ns3 {

NS_LOG_COMPONENT_DEFINE("UwsnTopologyGenerator");

NS_OBJECT_ENSURE_REGISTERED(UwsnTopologyGenerator);

TypeId
UwsnTopologyGenerator::GetTypeId (void)
{
    static TypeId tid = TypeId ("ns3::UwsnTopologyGenerator")
        .SetParent<Object> ()
        .SetGroupName ("AquaSim")
        .AddConstructor<UwsnTopologyGenerator> ()
        ;
    return tid;
}

UwsnTopologyGenerator::UwsnTopologyGenerator()
{
}

UwsnTopologyGenerator::~UwsnTopologyGenerator()
{
}

UwsnTopology
UwsnTopologyGenerator::Generate(Density density, VoidType voidType, uint32_t seed)
{
    UwsnTopology topo;
    Ptr<UniformRandomVariable> uv = CreateObject<UniformRandomVariable>();
    uv->SetStream(seed);

    uint32_t numNodes = static_cast<uint32_t>(density);
    
    // We stratify the node distribution: 10% sources, 80% relays, 10% sinks
    // (Adjust ratios if specific protocol requirements demand otherwise)
    uint32_t numSources = std::max(1u, numNodes / 10);
    uint32_t numSinks = std::max(1u, numNodes / 10);
    uint32_t numRelays = numNodes - numSources - numSinks;

    auto placement = [&](uint32_t count, double zMin, double zMax, UwsnNodeEntry::Role role, std::vector<UwsnNodeEntry>& targetList) {
        for (uint32_t i = 0; i < count; ++i) {
            UwsnNodeEntry node;
            node.role = role;
            node.layer = (role == UwsnNodeEntry::SOURCE ? 0 : (role == UwsnNodeEntry::RELAY ? 1 : 2));
            
            Vector pos;
            bool valid = false;
            while (!valid) {
                pos = GenerateRandomPosition(zMin, zMax, uv);
                if (!IsInVoid(pos, voidType)) {
                    valid = true;
                }
            }
            
            node.position = pos;
            node.inVoid = false; 
            
            targetList.push_back(node);
            topo.allNodes.push_back(node);
        }
    };

    // Sources at BOTTOM: z from -m_depth (-100) to m_zSourceMax (-80)
    placement(numSources, -m_depth, m_zSourceMax, UwsnNodeEntry::SOURCE, topo.sources);
    // Relays in MIDDLE: z from m_zSourceMax (-80) to m_zRelayMax (-20)
    placement(numRelays, m_zSourceMax, m_zRelayMax, UwsnNodeEntry::RELAY, topo.relays);
    // Sinks at SURFACE: z from m_zRelayMax (-20) to m_zSinkMax (0)
    placement(numSinks, m_zRelayMax, m_zSinkMax, UwsnNodeEntry::SINK, topo.sinks);

    NS_LOG_INFO("Generated topology with " << topo.allNodes.size() << " nodes. Seed: " << seed);
    return topo;
}

Vector
UwsnTopologyGenerator::GenerateRandomPosition(double zMin, double zMax, Ptr<UniformRandomVariable> uv)
{
    double x = uv->GetValue(0, m_width);
    double y = uv->GetValue(0, m_length);
    double z = uv->GetValue(zMin, zMax);
    return Vector(x, y, z);
}

bool
UwsnTopologyGenerator::IsInVoid(const Vector& pos, VoidType voidType) const
{
    if (voidType == NO_VOID) return false;

    double centerX = m_width / 2.0;
    double centerY = m_length / 2.0;
    double centerZ = -m_depth / 2.0;  // Void center at -50m (middle of water column)

    double radius = (voidType == SMALL_VOID) ? 150.0 : 300.0;
    double halfHeight = (voidType == SMALL_VOID) ? 25.0 : 40.0;

    double dx = pos.x - centerX;
    double dy = pos.y - centerY;
    double dz = std::abs(pos.z - centerZ);

    bool inCircle = (dx*dx + dy*dy) <= (radius*radius);
    bool inHeight = dz <= halfHeight;

    return inCircle && inHeight;
}

void
UwsnTopologyGenerator::Print(const UwsnTopology& topology) const
{
    std::cout << "--- UWSN Topology Report ---" << std::endl;
    std::cout << "Total Nodes: " << topology.allNodes.size() << std::endl;
    std::cout << "Sources: " << topology.sources.size() << std::endl;
    std::cout << "Relays: " << topology.relays.size() << std::endl;
    std::cout << "Sinks: " << topology.sinks.size() << std::endl;
    
    for (const auto& node : topology.allNodes) {
        std::string roleStr = (node.role == UwsnNodeEntry::SOURCE ? "SRC" : (node.role == UwsnNodeEntry::RELAY ? "RLY" : "SNK"));
        std::cout << "Node [" << roleStr << "] Pos: (" 
                  << node.position.x << ", " << node.position.y << ", " << node.position.z << ")" << std::endl;
    }
}

// Static Factory Implementations
UwsnTopology UwsnTopologyGenerator::SparseNoVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(SPARSE, NO_VOID, seed); }
UwsnTopology UwsnTopologyGenerator::SparseSmallVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(SPARSE, SMALL_VOID, seed); }
UwsnTopology UwsnTopologyGenerator::SparseLargeVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(SPARSE, LARGE_VOID, seed); }

UwsnTopology UwsnTopologyGenerator::MediumNoVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(MEDIUM, NO_VOID, seed); }
UwsnTopology UwsnTopologyGenerator::MediumSmallVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(MEDIUM, SMALL_VOID, seed); }
UwsnTopology UwsnTopologyGenerator::MediumLargeVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(MEDIUM, LARGE_VOID, seed); }

UwsnTopology UwsnTopologyGenerator::DenseNoVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(DENSE, NO_VOID, seed); }
UwsnTopology UwsnTopologyGenerator::DenseSmallVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(DENSE, SMALL_VOID, seed); }
UwsnTopology UwsnTopologyGenerator::DenseLargeVoid(uint32_t seed) { return UwsnTopologyGenerator().Generate(DENSE, LARGE_VOID, seed); }

} // namespace ns3