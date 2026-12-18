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
 * UWSN Micro-Benchmark Experiment Runner
 * Evaluates routing protocols on topology conditions with comprehensive metrics
 */

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/mobility-module.h"
#include "ns3/energy-module.h"
#include "ns3/aqua-sim-ng-module.h"
#include "ns3/applications-module.h"
#include "ns3/log.h"

#include <iostream>
#include <fstream>
#include <sstream>
#include <map>
#include <vector>
#include <cmath>
#include <iomanip>
#include <cstdint>
#include <set>
#include <algorithm>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("UWSNMicroBench");

// ============================================================================
// End-to-end metric collection (tag based, no oracle, protocol independent)
// ============================================================================
struct SinkRecord
{
  uint64_t genNs;
  uint64_t rxNs;
  uint8_t hops;
  bool fallback;
};

// key = (srcId << 32) | seq  -> first arrival record at the sink
std::map<uint64_t, SinkRecord> g_sinkDelivered;

// Global protocol name for tracing
std::string g_protocolName = "DBR";

// Callback dipasang pada trace PHY "MacRx" milik node sink.
// Hanya paket DATA yang membawa UwsnAppTag yang dihitung; beacon/control
// frame tidak pernah ikut terhitung sehingga PDR tidak bisa > 100%.
void SinkPacketRecvCallback(Ptr<const Packet> packet)
{
  if (!packet) return;
  UwsnAppTag tag;
  if (!packet->PeekPacketTag(tag)) return;   // beacon / control frame
  uint64_t key = tag.GetKey();
  if (g_sinkDelivered.find(key) != g_sinkDelivered.end()) return;  // duplicate copy
  SinkRecord rec;
  rec.genNs = tag.GetGenNs();
  rec.rxNs = Simulator::Now().GetNanoSeconds();
  rec.hops = tag.GetHops();
  rec.fallback = tag.IsFallback();
  g_sinkDelivered[key] = rec;
}


// Topology generator (sama seperti sebelumnya)
struct NodeInfo {
  Vector position;
  uint32_t id;
};

struct Topology {
  std::vector<NodeInfo> sources;
  std::vector<NodeInfo> relays;
  std::vector<NodeInfo> sinks;
  std::vector<std::vector<int>> voidZones; // untuk kompatibilitas
};

enum VoidTypeEnum { NO_VOID = 0, SMALL_VOID = 1, LARGE_VOID = 2 };

class BenchTopologyGenerator {
public:
  static Topology Generate(int numSources, int numRelays, int numSinks,
                           double areaX, double areaY, double areaZ,
                           VoidTypeEnum voidType, int seed,
                           double voidRadiusOverride) {
    Topology topo;
    Ptr<UniformRandomVariable> rv = CreateObject<UniformRandomVariable>();
    rv->SetStream(seed);
    rv->SetAntithetic(false);

    double voidCenterX = areaX / 2.0;
    double voidCenterY = areaY / 2.0;
    double voidRadius = 0.0;

    if (voidType == SMALL_VOID) voidRadius = 80.0;
    else if (voidType == LARGE_VOID) voidRadius = 150.0;
    if (voidRadiusOverride > 0.0 && voidType != NO_VOID) voidRadius = voidRadiusOverride;

    // Void centre sits between the sources (far y) and the sink (near y), not on
    // top of either.
    voidCenterY = areaY * 0.45;

    // Generate sources (bottom area)
    for (int i = 0; i < numSources; ++i) {
      NodeInfo ni;
      double x, y;
      bool valid = false;
      for (int attempt = 0; attempt < 100 && !valid; ++attempt) {
        x = rv->GetValue(50.0, areaX - 50.0);
        y = rv->GetValue(areaY * 0.6, areaY - 50.0);
        if (voidType != NO_VOID) {
          double dx = x - voidCenterX;
          double dy = y - voidCenterY;
          if (dx*dx + dy*dy < (voidRadius + 20.0)*(voidRadius + 20.0)) continue;
        }
        valid = true;
      }
      if (!valid) { x = 100.0 + i * 50.0; y = areaY * 0.8; }
      ni.position = Vector(x, y, -rv->GetValue(80.0, 100.0));
      ni.id = i;
      topo.sources.push_back(ni);
    }

    // Generate relays (middle area)
    for (int i = 0; i < numRelays; ++i) {
      NodeInfo ni;
      double x, y;
      bool valid = false;
      for (int attempt = 0; attempt < 100 && !valid; ++attempt) {
        x = rv->GetValue(50.0, areaX - 50.0);
        y = rv->GetValue(50.0, areaY - 50.0);
        if (voidType != NO_VOID) {
          double dx = x - voidCenterX;
          double dy = y - voidCenterY;
          if (dx*dx + dy*dy < voidRadius*voidRadius) continue;
        }
        valid = true;
      }
      if (!valid) { x = rv->GetValue(50.0, areaX - 50.0); y = rv->GetValue(50.0, areaY - 50.0); }
      ni.position = Vector(x, y, -rv->GetValue(20.0, 80.0));
      ni.id = numSources + i;
      topo.relays.push_back(ni);
    }

    // Generate sinks (far side of the area).
    // The sink must NOT sit inside the void: that made the "void" scenarios
    // degenerate -- every relay within 150 m of the sink delivered in one hop, so
    // avgHops pinned at 2.00 and the void never obstructed anything. Placing the
    // sink at the far edge puts the void between the sources (y >= 0.6*areaY) and
    // the sink, which is the geometry the void-handling comparison is about.
    for (int i = 0; i < numSinks; ++i) {
      NodeInfo ni;
      double x = areaX / 2.0 + (i - numSinks/2.0) * 100.0;
      double y = areaY * 0.08;
      ni.position = Vector(x, y, -5.0);
      ni.id = numSources + numRelays + i;
      topo.sinks.push_back(ni);
    }

    return topo;
  }
};

int main(int argc, char *argv[]) {
  // Parameter default
  int numSources = 5;
  int numRelays = 40;
  int numSinks = 1;
  double areaX = 1000.0;
  double areaY = 500.0;
  double areaZ = 100.0;
  double simTime = 100.0;
  std::string protocol = "DBR";
  std::string density = "SPARSE";
  std::string voidType = "NO_VOID";
  uint32_t seed = 1;
  std::string outputFile = "uwsn-bench.json";
  double dataRate = 10000; // 10 kbps
  uint32_t packetSize = 100;
  double vbfWidth = 100.0;  // upstream VBF/VBVA default (m)
double pNormal = 0.7;
bool noFallback = false;
double transRange = 250.0;          // generalization sweep
double voidRadiusOverride = 0.0;    // 0 = follow voidType default (80/150)

  // Parse command line
  CommandLine cmd(__FILE__);
  cmd.AddValue("numSources", "Number of source nodes", numSources);
  cmd.AddValue("numRelays", "Number of relay nodes", numRelays);
  cmd.AddValue("numSinks", "Number of sink nodes", numSinks);
  cmd.AddValue("areaX", "Area X dimension", areaX);
  cmd.AddValue("areaY", "Area Y dimension", areaY);
  cmd.AddValue("areaZ", "Area Z dimension (depth)", areaZ);
  cmd.AddValue("simTime", "Simulation time (seconds)", simTime);
  cmd.AddValue("protocol", "Routing protocol (DBR, EEDBR, VBF, VBVA, DGSF)", protocol);
  cmd.AddValue("density", "Density (SPARSE, MEDIUM, DENSE)", density);
  cmd.AddValue("voidType", "Void type (NO_VOID, SMALL_VOID, LARGE_VOID)", voidType);
  cmd.AddValue("seed", "Random seed", seed);
  cmd.AddValue("outputFile", "Output JSON file", outputFile);
  cmd.AddValue("dataRate", "Data rate (bps)", dataRate);
  cmd.AddValue("packetSize", "Packet size (bytes)", packetSize);
  cmd.AddValue("vbfWidth", "VBF/VBVA pipe width (m)", vbfWidth);
  cmd.AddValue("pNormal", "DGSF normal-mode forward probability (ablation)", pNormal);
  cmd.AddValue("noFallback", "DGSF: disable void detection + fallback (ablation)",
               noFallback);
  cmd.AddValue("transRange", "PHY + DGSF transmission range (m)", transRange);
  cmd.AddValue("voidRadius", "Void radius override (m); 0 = voidType default", voidRadiusOverride);
  cmd.Parse(argc, argv);

  // Adjust density
  if (density == "MEDIUM") { numSources = 10; numRelays = 80; }
  else if (density == "DENSE") { numSources = 15; numRelays = 120; }

  // Map protocol names ke class ns-3
  std::map<std::string, std::string> protocolMap = {
    {"DBR", "ns3::AquaSimDBR"},
    {"EEDBR", "ns3::AquaSimEEDBR"},
    {"VBF", "ns3::AquaSimVBF"},
    {"VBVA", "ns3::AquaSimVBVA"},
    {"DGSF", "ns3::AquaSimDGSF"}
  };

  if (protocolMap.find(protocol) == protocolMap.end()) {
    std::cerr << "Error: Unknown protocol " << protocol << std::endl;
    return 1;
  }
  std::string protocolClass = protocolMap[protocol];
  g_protocolName = protocol;

  // Map void type
  VoidTypeEnum voidEnum;
  if (voidType == "NO_VOID") voidEnum = NO_VOID;
  else if (voidType == "SMALL_VOID") voidEnum = SMALL_VOID;
  else if (voidType == "LARGE_VOID") voidEnum = LARGE_VOID;
  else {
    std::cerr << "Error: Unknown void type " << voidType << std::endl;
    return 1;
  }

  double effectiveVoidRadius = (voidRadiusOverride > 0.0 && voidType != "NO_VOID")
                                 ? voidRadiusOverride
                                 : (voidType == "SMALL_VOID" ? 80.0 : (voidType == "LARGE_VOID" ? 150.0 : 0.0));

  // Enable logging (WARN only: stdout/stderr must stay clean for the runner)
  LogComponentEnable("UWSNMicroBench", LOG_LEVEL_WARN);

  // Set random seed
  RngSeedManager::SetSeed(seed);
  RngSeedManager::SetRun(1);

  // Generate topology
  Topology topo = BenchTopologyGenerator::Generate(numSources, numRelays, numSinks,
                                                   areaX, areaY, areaZ, voidEnum, seed,
                                                   voidRadiusOverride);

  // Create nodes
  NodeContainer allNodes;
  allNodes.Create(numSources + numRelays + numSinks);
  NodeContainer sourceNodes, relayNodes, sinkNodes;
  for (int i = 0; i < numSources; ++i) sourceNodes.Add(allNodes.Get(i));
  for (int i = 0; i < numRelays; ++i) relayNodes.Add(allNodes.Get(numSources + i));
  for (int i = 0; i < numSinks; ++i) sinkNodes.Add(allNodes.Get(numSources + numRelays + i));

  // Install PacketSocketFactory
  PacketSocketHelper socketHelper;
  socketHelper.Install(sourceNodes);
  socketHelper.Install(relayNodes);
  socketHelper.Install(sinkNodes);

  // Mobility
  MobilityHelper mobility;
  mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  mobility.Install(allNodes);

  // Set positions
  for (uint32_t i = 0; i < topo.sources.size(); ++i) {
    Ptr<Node> node = sourceNodes.Get(i);
    Ptr<MobilityModel> mob = node->GetObject<MobilityModel>();
    mob->SetPosition(topo.sources[i].position);
  }
  for (uint32_t i = 0; i < topo.relays.size(); ++i) {
    Ptr<Node> node = relayNodes.Get(i);
    Ptr<MobilityModel> mob = node->GetObject<MobilityModel>();
    mob->SetPosition(topo.relays[i].position);
  }
  for (uint32_t i = 0; i < topo.sinks.size(); ++i) {
    Ptr<Node> node = sinkNodes.Get(i);
    Ptr<MobilityModel> mob = node->GetObject<MobilityModel>();
    mob->SetPosition(topo.sinks[i].position);
  }

  // AquaSim channel - use helper like original
  AquaSimChannelHelper channel = AquaSimChannelHelper::Default();
  channel.SetPropagation("ns3::AquaSimRangePropagation");
  AquaSimHelper asHelper = AquaSimHelper::Default();
  asHelper.SetChannel(channel.Create());
  asHelper.SetMac("ns3::AquaSimBroadcastMac");
  asHelper.SetEnergyModel("ns3::AquaSimEnergyModel");

  // Protocol-specific parameters.
  // Final comparator set: DBR, VBF, VBVA, EEDBR (baselines) + DGSF (proposed).
  // Anything else was removed from the build so the experiment cannot drift.
  if (protocol == "DGSF") {
    asHelper.SetRouting(protocolClass, "TargetPos", VectorValue(topo.sinks[0].position),
                        "ForwardProbabilityNormal", DoubleValue(pNormal),
                        "EnableFallback", BooleanValue(!noFallback),
                         "TransmissionRange", DoubleValue(transRange));
  } else if (protocol == "VBF") {
    asHelper.SetRouting(protocolClass, "TargetPos", VectorValue(topo.sinks[0].position),
                        "Width", DoubleValue(vbfWidth));
  } else if (protocol == "VBVA") {
    asHelper.SetRouting(protocolClass, "Width", DoubleValue(vbfWidth));
  } else {
    // DBR / EEDBR: plain greedy/depth protocols. Previously these fell through
    // with NO routing installed and silently ran AquaSimStaticRouting (0 PDR).
    asHelper.SetRouting(protocolClass);
  }

  // Install devices using Create method (like original working code)
  NetDeviceContainer devices;
  Ptr<ListPositionAllocator> positions = CreateObject<ListPositionAllocator>();

  auto CreateDeviceWithPosition = [&](NodeContainer &nc, uint32_t idx,
                                      const Vector &pos) -> Ptr<AquaSimNetDevice> {
    Ptr<AquaSimNetDevice> device = CreateObject<AquaSimNetDevice>();
    positions->Add(pos);
    devices.Add(asHelper.Create(nc.Get(idx), device));
    device->GetPhy()->SetTransRange(transRange);
    return device;
  };

  for (size_t i = 0; i < topo.sources.size(); ++i) {
    CreateDeviceWithPosition(sourceNodes, i, topo.sources[i].position);
  }
  for (size_t i = 0; i < topo.relays.size(); ++i) {
    CreateDeviceWithPosition(relayNodes, i, topo.relays[i].position);
  }
  Ptr<AquaSimNetDevice> sinkDevice = CreateDeviceWithPosition(sinkNodes, 0, topo.sinks[0].position);
  sinkDevice->SetSinkStatus();  // Mark as sink for packet delivery

  // NOTE: no oracle is injected here. Protocols must discover the void from
  // neighbour information only (previously InVoidCondition was pushed into
  // every DGSF instance, which is a ground-truth leak).

  // Install mobility (static)
  mobility.SetPositionAllocator(positions);
  mobility.Install(sourceNodes);
  mobility.Install(relayNodes);
  mobility.Install(sinkNodes);

  // === SET CORRECT TargetPos PER NODE (nearest sink) ===
  if (protocol == "DGSF" || protocol == "VBF") {
    for (int i = 0; i < numSources + numRelays; ++i) {
      Ptr<AquaSimNetDevice> dev = DynamicCast<AquaSimNetDevice>(devices.Get(i));
      if (!dev || !dev->GetRouting()) continue;
      Ptr<Node> node = dev->GetNode();
      Ptr<MobilityModel> mob = node->GetObject<MobilityModel>();
      if (!mob) continue;
      Vector nodePos = mob->GetPosition();
      Vector bestSink = topo.sinks[0].position;
      double bestDist = std::numeric_limits<double>::max();
      for (size_t si = 0; si < topo.sinks.size(); ++si) {
        double d = sqrt(pow(nodePos.x - topo.sinks[si].position.x, 2) +
                        pow(nodePos.y - topo.sinks[si].position.y, 2) +
                        pow(nodePos.z - topo.sinks[si].position.z, 2));
        if (d < bestDist) { bestDist = d; bestSink = topo.sinks[si].position; }
      }
      if (protocol == "DGSF") {
        Ptr<AquaSimDGSF> r = DynamicCast<AquaSimDGSF>(dev->GetRouting());
        if (r) r->SetTargetPos(bestSink);
      } else {
        Ptr<AquaSimVBF> r = DynamicCast<AquaSimVBF>(dev->GetRouting());
        if (r) r->SetTargetPos(bestSink);
      }
    }
  }

  // Setup OnOff application (traffic generator)
  PacketSocketAddress socket;
  socket.SetAllDevices();
  socket.SetPhysicalAddress(devices.Get(numSources + numRelays)->GetAddress());
  socket.SetProtocol(0);

  // Traffic model: one 100 B packet per second per source at 10 kbps.
  // OnTime must equal packetSize*8/dataRate (= 0.08 s); a shorter OnTime makes
  // the application emit only one packet every ~13 s, which starves the run and
  // turns PDR into noise.
  OnOffHelper app("ns3::PacketSocketFactory", Address(socket));
  app.SetAttribute("OnTime",   StringValue("ns3::ConstantRandomVariable[Constant=0.08]"));
  app.SetAttribute("OffTime",  StringValue("ns3::ConstantRandomVariable[Constant=0.92]"));
  app.SetAttribute("DataRate",  DataRateValue(dataRate));
  app.SetAttribute("PacketSize", UintegerValue(packetSize));

  ApplicationContainer apps = app.Install(sourceNodes);
  apps.Start(Seconds(1.0));
  apps.Stop(Seconds(simTime));

  // Start neighbour discovery for EVERY protocol, through the base-class
  // virtual. Previously only DGSF was started, so the other protocols had an
  // empty neighbour table and silently delivered 0 packets.
  for (uint32_t i = 0; i < devices.GetN(); ++i) {
    Ptr<AquaSimNetDevice> dev = DynamicCast<AquaSimNetDevice>(devices.Get(i));
    if (dev && dev->GetRouting()) dev->GetRouting()->StartBeacons();
  }

  // Connect trace callback untuk tracking packet di sink
  Ptr<Node> sinkNode = sinkNodes.Get(0);
  Ptr<NetDevice> sinkDev = sinkNode->GetDevice(0);
  if (sinkDev) {
    Ptr<AquaSimNetDevice> aquaSinkDev = DynamicCast<AquaSimNetDevice>(sinkDev);
    if (aquaSinkDev && aquaSinkDev->GetPhy()) {
      aquaSinkDev->GetPhy()->TraceConnectWithoutContext("MacRx",
                          MakeCallback(&SinkPacketRecvCallback));
    }
  }

  Simulator::Stop(Seconds(simTime));
  Simulator::Run();

  // === COLLECT METRICS BEFORE Destroy() ===

  // Energy consumed by every device (initial - residual).
  double totalEnergyConsumed = 0.0;
  int nodeCount = 0;
  for (uint32_t i = 0; i < devices.GetN(); ++i) {
    Ptr<AquaSimNetDevice> aquaDev = DynamicCast<AquaSimNetDevice>(devices.Get(i));
    if (aquaDev && aquaDev->EnergyModel()) {
      totalEnergyConsumed += aquaDev->EnergyModel()->GetInitialEnergy()
                           - aquaDev->EnergyModel()->GetEnergy();
      nodeCount++;
    }
  }

  // Router-level transmissions: data, forwarded copies AND beacons.
  uint64_t totalRouterTx = 0;
  uint64_t totalDataTx = 0;
  for (uint32_t i = 0; i < devices.GetN(); ++i) {
    Ptr<AquaSimNetDevice> aquaDev = DynamicCast<AquaSimNetDevice>(devices.Get(i));
    if (aquaDev && aquaDev->GetRouting()) {
      totalRouterTx += aquaDev->GetRouting()->SendDownCount();
      totalDataTx  += aquaDev->GetRouting()->DataTxCount();
    }
  }
  const uint64_t totalCtrlTx = totalRouterTx - totalDataTx;

  Simulator::Destroy();

  // === PRIMARY METRICS (tag based) ===
  const uint64_t generated = uwsn::GetStats().dataGenerated;
  const uint64_t delivered = static_cast<uint64_t>(g_sinkDelivered.size());

  double pdr = (generated == 0) ? 0.0
                                : static_cast<double>(delivered) / static_cast<double>(generated);
  if (pdr > 1.0) pdr = 1.0;  // only possible if a source reuses a sequence number

  std::vector<double> delaysMs;
  delaysMs.reserve(g_sinkDelivered.size());
  double hopSum = 0.0;
  uint64_t fallbackDelivered = 0;
  std::map<uint32_t, uint64_t> hopsHist;
  for (const auto& kv : g_sinkDelivered) {
    const SinkRecord& rec = kv.second;
    double d = static_cast<double>(rec.rxNs - rec.genNs) / 1.0e6;
    delaysMs.push_back(d > 0.0 ? d : 0.0);
    hopSum += rec.hops;
    hopsHist[rec.hops]++;
    if (rec.fallback) fallbackDelivered++;
  }

  double avgDelayMs = 0.0, p50DelayMs = 0.0, maxDelayMs = 0.0;
  if (!delaysMs.empty()) {
    std::sort(delaysMs.begin(), delaysMs.end());
    double sum = 0.0;
    for (double d : delaysMs) sum += d;
    avgDelayMs = sum / delaysMs.size();
    p50DelayMs = delaysMs[delaysMs.size() / 2];
    maxDelayMs = delaysMs.back();
  }

  const double avgHops = (delivered == 0) ? 0.0
                                          : hopSum / static_cast<double>(delivered);
  // Normalised routing overhead counts DATA transmissions only; control frames
  // (beacons) are reported separately because they scale with node count, not
  // with delivered traffic.
  const double txPerDelivered = (delivered == 0) ? 0.0
                                                 : static_cast<double>(totalDataTx) / delivered;
  const double ctrlPerDelivered = (delivered == 0) ? 0.0
                                                   : static_cast<double>(totalCtrlTx) / delivered;
  const double txPerGenerated = (generated == 0) ? 0.0
                                                 : static_cast<double>(totalDataTx) / generated;
  const double energyPerDelivered = (delivered == 0) ? 0.0
                                                     : totalEnergyConsumed / delivered;
  const double fallbackSharePct = (delivered == 0) ? 0.0
                                                   : 100.0 * fallbackDelivered / delivered;
  const double throughputKbps = (simTime > 0)
      ? (static_cast<double>(delivered) * packetSize * 8.0) / simTime / 1000.0 : 0.0;

  // === OUTPUT JSON (single source of truth for the runner) ===
  std::ofstream jsonFile(outputFile);
  jsonFile << std::fixed << std::setprecision(6);
  jsonFile << "{\n";
  jsonFile << "  \"experiment\": {\n";
  jsonFile << "    \"protocol\": \"" << protocol << "\",\n";
  jsonFile << "    \"density\": \"" << density << "\",\n";
  jsonFile << "    \"voidType\": \"" << voidType << "\",\n";
  jsonFile << "    \"voidRadiusM\": " << effectiveVoidRadius << ",\n";
  jsonFile << "    \"seed\": " << seed << ",\n";
  jsonFile << "    \"simTime\": " << simTime << ",\n";
  jsonFile << "    \"dataRateBps\": " << dataRate << ",\n";
  jsonFile << "    \"packetSizeBytes\": " << packetSize << "\n";
  jsonFile << "  },\n";
  jsonFile << "  \"topology\": {\n";
  jsonFile << "    \"totalNodes\": " << numSources + numRelays + numSinks << ",\n";
  jsonFile << "    \"numSources\": " << numSources << ",\n";
  jsonFile << "    \"numRelays\": " << numRelays << ",\n";
  jsonFile << "    \"numSinks\": " << numSinks << ",\n";
  jsonFile << "    \"transmissionRangeM\": " << transRange << "\n";
  jsonFile << "  },\n";
  jsonFile << "  \"metrics\": {\n";
  jsonFile << "    \"generated\": " << generated << ",\n";
  jsonFile << "    \"delivered\": " << delivered << ",\n";
  jsonFile << "    \"pdr\": " << pdr << ",\n";
  jsonFile << "    \"avgDelayMs\": " << avgDelayMs << ",\n";
  jsonFile << "    \"p50DelayMs\": " << p50DelayMs << ",\n";
  jsonFile << "    \"maxDelayMs\": " << maxDelayMs << ",\n";
  jsonFile << "    \"avgHops\": " << avgHops << ",\n";
  jsonFile << "    \"hopsHistogram\": {";
  bool firstHopBin = true;
  for (const auto& kv : hopsHist) {
    if (!firstHopBin) jsonFile << ", ";
    jsonFile << "\"" << kv.first << "\": " << kv.second;
    firstHopBin = false;
  }
  jsonFile << "},\n";
  jsonFile << "    \"routerTx\": " << totalRouterTx << ",\n";
  jsonFile << "    \"dataTx\": " << totalDataTx << ",\n";
  jsonFile << "    \"ctrlTx\": " << totalCtrlTx << ",\n";
  jsonFile << "    \"txPerDelivered\": " << txPerDelivered << ",\n";
  jsonFile << "    \"ctrlPerDelivered\": " << ctrlPerDelivered << ",\n";
  jsonFile << "    \"txPerGenerated\": " << txPerGenerated << ",\n";
  jsonFile << "    \"totalEnergyJ\": " << totalEnergyConsumed << ",\n";
  jsonFile << "    \"energyPerDeliveredJ\": " << energyPerDelivered << ",\n";
  jsonFile << "    \"fallbackSharePct\": " << fallbackSharePct << ",\n";
  jsonFile << "    \"throughputKbps\": " << throughputKbps << ",\n";
  jsonFile << "    \"nodesWithEnergyModel\": " << nodeCount << "\n";
  jsonFile << "  }\n";
  jsonFile << "}\n";
  jsonFile.close();

  std::cout << protocol << "," << density << "," << voidType << "," << seed
            << "," << numSources + numRelays + numSinks << ","
            << generated << "," << delivered << "," << pdr << ","
            << avgDelayMs << "," << avgHops << "," << txPerDelivered << ","
            << energyPerDelivered << "," << fallbackSharePct << ","
            << throughputKbps << "\n";

  return 0;
}
