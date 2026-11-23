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
 * Topology Generator Test: Verify UwsnTopologyGenerator produces valid topologies
 */

#include "ns3/core-module.h"
#include "ns3/aqua-sim-ng-module.h"
#include <iostream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("TopologyGeneratorTest");

int main(int argc, char *argv[]) {
  LogComponentEnable("TopologyGeneratorTest", LOG_LEVEL_INFO);
  LogComponentEnable("UwsnTopologyGenerator", LOG_LEVEL_INFO);

  std::cout << "=== UWSN Topology Generator Test ===" << std::endl;

  // Test 1: Sparse, No Void, Seed 1
  std::cout << "\n--- Test 1: Sparse, No Void, Seed 1 ---" << std::endl;
  {
    UwsnTopologyGenerator gen;
    UwsnTopology topo = gen.Generate(UwsnTopologyGenerator::SPARSE, UwsnTopologyGenerator::NO_VOID, 1);
    gen.Print(topo);
    NS_ASSERT(topo.allNodes.size() == 50);
    NS_ASSERT(topo.sources.size() >= 1);
    NS_ASSERT(topo.relays.size() >= 1);
    NS_ASSERT(topo.sinks.size() >= 1);
  }

  // Test 2: Reproducibility - same seed should produce same topology
  std::cout << "\n--- Test 2: Reproducibility (Seed 1 vs Seed 1) ---" << std::endl;
  {
    UwsnTopologyGenerator gen;
    UwsnTopology topo1 = gen.Generate(UwsnTopologyGenerator::MEDIUM, UwsnTopologyGenerator::SMALL_VOID, 42);
    UwsnTopology topo2 = gen.Generate(UwsnTopologyGenerator::MEDIUM, UwsnTopologyGenerator::SMALL_VOID, 42);
    
    bool identical = true;
    for (size_t i = 0; i < topo1.allNodes.size(); ++i) {
      if (topo1.allNodes[i].position.x != topo2.allNodes[i].position.x ||
          topo1.allNodes[i].position.y != topo2.allNodes[i].position.y ||
          topo1.allNodes[i].position.z != topo2.allNodes[i].position.z) {
        identical = false;
        break;
      }
    }
    std::cout << "Identical: " << (identical ? "YES" : "NO") << std::endl;
    NS_ASSERT(identical);
  }

  // Test 3: Different seeds produce different topologies
  std::cout << "\n--- Test 3: Different Seeds (42 vs 43) ---" << std::endl;
  {
    UwsnTopologyGenerator gen;
    UwsnTopology topo1 = gen.Generate(UwsnTopologyGenerator::MEDIUM, UwsnTopologyGenerator::NO_VOID, 42);
    UwsnTopology topo2 = gen.Generate(UwsnTopologyGenerator::MEDIUM, UwsnTopologyGenerator::NO_VOID, 43);
    
    bool different = false;
    for (size_t i = 0; i < topo1.allNodes.size(); ++i) {
      if (topo1.allNodes[i].position.x != topo2.allNodes[i].position.x ||
          topo1.allNodes[i].position.y != topo2.allNodes[i].position.y ||
          topo1.allNodes[i].position.z != topo2.allNodes[i].position.z) {
        different = true;
        break;
      }
    }
    std::cout << "Different: " << (different ? "YES" : "NO") << std::endl;
    NS_ASSERT(different);
  }

  // Test 4: Void exclusion - no nodes in void region
  std::cout << "\n--- Test 4: Void Exclusion (Large Void) ---" << std::endl;
  {
    UwsnTopologyGenerator gen;
    UwsnTopology topo = gen.Generate(UwsnTopologyGenerator::DENSE, UwsnTopologyGenerator::LARGE_VOID, 100);
    
    double voidCenterX = 500.0;
    double voidCenterY = 500.0;
    double voidCenterZ = 50.0;
    double radius = 300.0;
    double halfHeight = 40.0;
    
    bool anyInVoid = false;
    for (const auto& node : topo.allNodes) {
      double dx = node.position.x - voidCenterX;
      double dy = node.position.y - voidCenterY;
      double dz = std::abs(node.position.z - voidCenterZ);
      
      bool inCircle = (dx*dx + dy*dy) <= (radius*radius);
      bool inHeight = dz <= halfHeight;
      
      if (inCircle && inHeight) {
        anyInVoid = true;
        std::cout << "ERROR: Node found in void at (" << node.position.x << ", " << node.position.y << ", " << node.position.z << ")" << std::endl;
      }
    }
    std::cout << "Any node in void: " << (anyInVoid ? "YES (BAD)" : "NO (GOOD)") << std::endl;
    NS_ASSERT(!anyInVoid);
    std::cout << "Total nodes: " << topo.allNodes.size() << " (should be 300)" << std::endl;
  }

  // Test 5: Depth stratification check
  std::cout << "\n--- Test 5: Depth Stratification ---" << std::endl;
  {
    UwsnTopologyGenerator gen;
    UwsnTopology topo = gen.Generate(UwsnTopologyGenerator::MEDIUM, UwsnTopologyGenerator::NO_VOID, 999);
    
    bool stratOK = true;
    for (const auto& node : topo.allNodes) {
      if (node.role == UwsnNodeEntry::SOURCE && (node.position.z < 0 || node.position.z > 20)) {
        std::cout << "ERROR: Source at invalid depth: " << node.position.z << std::endl;
        stratOK = false;
      }
      if (node.role == UwsnNodeEntry::RELAY && (node.position.z <= 20 || node.position.z > 80)) {
        std::cout << "ERROR: Relay at invalid depth: " << node.position.z << std::endl;
        stratOK = false;
      }
      if (node.role == UwsnNodeEntry::SINK && (node.position.z <= 80 || node.position.z > 100)) {
        std::cout << "ERROR: Sink at invalid depth: " << node.position.z << std::endl;
        stratOK = false;
      }
    }
    std::cout << "Depth stratification OK: " << (stratOK ? "YES" : "NO") << std::endl;
    NS_ASSERT(stratOK);
  }

  // Test 6: Static factory methods
  std::cout << "\n--- Test 6: Static Factory Methods (9 conditions) ---" << std::endl;
  {
    UwsnTopology t1 = UwsnTopologyGenerator::SparseNoVoid(1);
    UwsnTopology t2 = UwsnTopologyGenerator::SparseSmallVoid(1);
    UwsnTopology t3 = UwsnTopologyGenerator::SparseLargeVoid(1);
    UwsnTopology t4 = UwsnTopologyGenerator::MediumNoVoid(1);
    UwsnTopology t5 = UwsnTopologyGenerator::MediumSmallVoid(1);
    UwsnTopology t6 = UwsnTopologyGenerator::MediumLargeVoid(1);
    UwsnTopology t7 = UwsnTopologyGenerator::DenseNoVoid(1);
    UwsnTopology t8 = UwsnTopologyGenerator::DenseSmallVoid(1);
    UwsnTopology t9 = UwsnTopologyGenerator::DenseLargeVoid(1);
    
    std::cout << "Sparse: " << t1.allNodes.size() << ", " << t2.allNodes.size() << ", " << t3.allNodes.size() << std::endl;
    std::cout << "Medium: " << t4.allNodes.size() << ", " << t5.allNodes.size() << ", " << t6.allNodes.size() << std::endl;
    std::cout << "Dense: " << t7.allNodes.size() << ", " << t8.allNodes.size() << ", " << t9.allNodes.size() << std::endl;
    
    NS_ASSERT(t1.allNodes.size() == 50);
    NS_ASSERT(t4.allNodes.size() == 150);
    NS_ASSERT(t7.allNodes.size() == 300);
  }

  std::cout << "\n=== All Tests PASSED ===" << std::endl;
  return 0;
}