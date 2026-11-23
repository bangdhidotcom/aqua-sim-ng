#ifndef UWSN_TOPOLOGY_GENERATOR_H
#define UWSN_TOPOLOGY_GENERATOR_H

#include "ns3/object.h"
#include "ns3/vector.h"
#include "ns3/random-variable-stream.h"
#include <vector>

namespace ns3 {

/**
 * @brief Represents a single node's metadata in the generated topology.
 */
struct UwsnNodeEntry {
    Vector position;
    uint32_t layer;     // 0: Source Layer, 1: Relay Layer, 2: Sink Layer
    enum Role { SOURCE, RELAY, SINK } role;
    bool inVoid;        // True if it would have been in the void if not regenerated (metadata only)

    UwsnNodeEntry() : position(0,0,0), layer(0), role(RELAY), inVoid(false) {}
};

/**
 * @brief Contains the result of a topology generation.
 */
struct UwsnTopology {
    std::vector<UwsnNodeEntry> sources;
    std::vector<UwsnNodeEntry> relays;
    std::vector<UwsnNodeEntry> sinks;
    std::vector<UwsnNodeEntry> allNodes;
};

/**
 * @brief A seedable, reusable topology generator for UWSN multi-hop experiments.
 * 
 * Supports depth-stratified placement in a 1000x1000x100m volume.
 * Layer Z-bounds:
 * - Sources: [0, 20]
 * - Relays: (20, 80]
 * - Sinks: (80, 100]
 */
class UwsnTopologyGenerator : public Object {
public:
    enum Density { 
        SPARSE = 50, 
        MEDIUM = 150, 
        DENSE = 300 
    };

    enum VoidType { 
        NO_VOID, 
        SMALL_VOID, // Cylinder r=150m, h=50m at center
        LARGE_VOID  // Cylinder r=300m, h=80m at center
    };

    static TypeId GetTypeId (void);

    UwsnTopologyGenerator();
    virtual ~UwsnTopologyGenerator();

    /**
     * @brief Generates a deterministic topology based on input parameters.
     * @param density Node count level
     * @param voidType Cylindrical void configuration
     * @param seed Seed for the RandomVariableStream
     * @return UwsnTopology struct with node positions and roles
     */
    UwsnTopology Generate(Density density, VoidType voidType, uint32_t seed);

    // Static Factory Methods for the 9 Experiment Conditions
    static UwsnTopology SparseNoVoid(uint32_t seed);
    static UwsnTopology SparseSmallVoid(uint32_t seed);
    static UwsnTopology SparseLargeVoid(uint32_t seed);

    static UwsnTopology MediumNoVoid(uint32_t seed);
    static UwsnTopology MediumSmallVoid(uint32_t seed);
    static UwsnTopology MediumLargeVoid(uint32_t seed);

    static UwsnTopology DenseNoVoid(uint32_t seed);
    static UwsnTopology DenseSmallVoid(uint32_t seed);
    static UwsnTopology DenseLargeVoid(uint32_t seed);

    void Print(const UwsnTopology& topology) const;

private:
    bool IsInVoid(const Vector& pos, VoidType voidType) const;
    Vector GenerateRandomPosition(double zMin, double zMax, Ptr<UniformRandomVariable> uv);

    const double m_width = 1000.0;
    const double m_length = 1000.0;
    const double m_depth = 100.0;

    // Layer bounds (negative z = underwater depth)
    // Sources at BOTTOM (seabed): depth 80-100m (z = -100 to -80)
    // Relays in MIDDLE: depth 20-80m (z = -80 to -20)
    // Sinks at SURFACE: depth 0-20m (z = -20 to 0)
    const double m_zSourceMax = -80.0;   // Sources: z from -100 to -80
    const double m_zRelayMax = -20.0;    // Relays: z from -80 to -20
    const double m_zSinkMax = 0.0;       // Sinks: z from -20 to 0
};

} // namespace ns3

#endif // UWSN_TOPOLOGY_GENERATOR_H