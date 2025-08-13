/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/applications-module.h"
#include "ns3/point-to-point-helper.h"
#include "ns3/random-variable-stream.h"
#include "ns3/mmwave-helper.h"
#include "ns3/mmwave-point-to-point-epc-helper.h"
#include "ns3/lte-ue-rrc.h"
#include "ns3/three-gpp-propagation-loss-model.h"
#include "ns3/flow-monitor-helper.h"
#include "ns3/flow-monitor.h"
#include "ns3/output-stream-wrapper.h"
#include "ns3/ipv4-flow-classifier.h"
#include "ns3/mmwave-spectrum-phy.h"
#include "ns3/mmwave-enb-phy.h"
#include "ns3/mmwave-ue-phy.h"
#include <cmath>
#include <iostream>
#include <fstream>

using namespace ns3;
using namespace mmwave;

NS_LOG_COMPONENT_DEFINE ("ElasticExample");

// Enhanced IRS structure with better channel modeling
struct DroneIRS {
  Ptr<Node> droneNode;
  Vector position;
  uint32_t numElements;
  std::vector<std::complex<double>> phaseShifts;
  std::vector<std::vector<std::complex<double>>> channelToEnb;
  std::vector<std::vector<std::complex<double>>> channelToUes;
  double reflectionGain;
  double carrierFreq; // Operating frequency
  double elementSpacing; // Element spacing in wavelengths
  bool isOptimized;
  std::vector<double> ueChannelGains; // Store computed gains
};

// Global variables for IRS integration
static DroneIRS* g_droneIRS = nullptr;
static double g_simStartTime = 0.0;

static void
PrintUeRntiClass (NetDeviceContainer ues)
{
  std::cout << "\n=== UE RNTI Information ===\n";
  for (uint32_t i=0;i<ues.GetN();++i)
    {
      auto dev = ues.Get(i)->GetObject<MmWaveUeNetDevice>();
      uint16_t rnti = dev ? dev->GetRrc()->GetRnti() : 0;
      std::cout << "UE" << i << "  RNTI=" << rnti << "\n";
    }
  std::cout << "===========================\n\n";
}

static void
ActivateBearerForSet (Ptr<MmWaveHelper> mmw,
                      NetDeviceContainer set,
                      const EpsBearer& b)
{
  for (auto it = set.Begin(); it != set.End(); ++it)
    {
      mmw->ActivateDataRadioBearer (*it, b);
    }
}

// Enhanced throughput monitoring with time windows
static void
PrintThroughput (Ptr<PacketSink> sink, uint32_t ueId, double startTime, std::string direction)
{
  static std::map<std::string, uint64_t> lastRxBytes;
  static std::map<std::string, double> lastTime;
  
  std::string key = direction + std::to_string(ueId);
  double currentTime = Simulator::Now().GetSeconds();
  uint64_t currentRx = sink->GetTotalRx();
  
  if (lastTime.find(key) != lastTime.end())
    {
      double timeDiff = currentTime - lastTime[key];
      uint64_t bytesDiff = currentRx - lastRxBytes[key];
      
      if (timeDiff > 0)
        {
          double instantThroughput = bytesDiff * 8.0 / timeDiff / 1e6; // Mbps
          double avgThroughput = currentRx * 8.0 / (currentTime - startTime) / 1e6;
          
          std::cout << "UE" << ueId << " " << direction << " - Instant: " << instantThroughput 
                    << " Mbps, Average: " << avgThroughput << " Mbps at " 
                    << currentTime << "s" << std::endl;
        }
    }
  
  lastRxBytes[key] = currentRx;
  lastTime[key] = currentTime;
}

// Improved IRS initialization with realistic parameters
static DroneIRS
InitializeDroneIRS(Vector dronePosition, uint32_t numElements, uint32_t numUes)
{
  DroneIRS drone;
  drone.position = dronePosition;
  drone.numElements = numElements;
  drone.reflectionGain = 15.0; // Increased reflection gain (15 dB)
  drone.carrierFreq = 28e9; // 28 GHz mmWave frequency
  drone.elementSpacing = 0.5; // Half wavelength spacing
  drone.isOptimized = false;
  
  // Create drone node
  NodeContainer droneContainer;
  droneContainer.Create(1);
  drone.droneNode = droneContainer.Get(0);
  
  // Set drone mobility
  MobilityHelper droneMobility;
  droneMobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  droneMobility.Install(droneContainer);
  drone.droneNode->GetObject<MobilityModel>()->SetPosition(dronePosition);
  
  // Initialize IRS elements with optimized initial phases
  drone.phaseShifts.resize(numElements);
  for (uint32_t i = 0; i < numElements; ++i)
    {
      // Start with zero phase shifts - will be optimized later
      drone.phaseShifts[i] = std::complex<double>(1.0, 0.0);
    }
  
  // Initialize channel matrices
  drone.channelToEnb.resize(1);
  drone.channelToEnb[0].resize(numElements);
  
  drone.channelToUes.resize(numUes);
  drone.ueChannelGains.resize(numUes);
  for (uint32_t u = 0; u < numUes; ++u)
    {
      drone.channelToUes[u].resize(numElements);
      drone.ueChannelGains[u] = 0.0;
    }
  
  std::cout << "Drone IRS initialized with " << numElements << " elements\n";
  std::cout << "Operating frequency: " << drone.carrierFreq/1e9 << " GHz\n";
  std::cout << "Element spacing: " << drone.elementSpacing << " wavelengths\n";
  
  return drone;
}

// Improved channel gain computation with better modeling
static double
ComputeIRSChannelGain(const DroneIRS& drone, uint32_t ueIndex)
{
  std::complex<double> totalGain(0.0, 0.0);
  
  // Coherent combining through IRS elements
  for (uint32_t e = 0; e < drone.numElements; ++e)
    {
      std::complex<double> pathGain = drone.channelToEnb[0][e] * drone.phaseShifts[e] * drone.channelToUes[ueIndex][e];
      totalGain += pathGain;
    }
  
  // Apply reflection gain and convert to dB
  double powerGain = std::norm(totalGain) * std::pow(10.0, drone.reflectionGain / 10.0);
  
  // Add array gain (coherent combining benefit)
  double arrayGain = 10.0 * std::log10(drone.numElements);
  
  double totalGainDb = 10.0 * std::log10(std::max(powerGain, 1e-15)) + arrayGain;
  
  return totalGainDb;
}

// Advanced IRS phase optimization using maximum ratio transmission
static void
OptimizeIRSPhaseShifts(DroneIRS& drone, uint32_t numUes)
{
  // For each IRS element, optimize phase to maximize sum capacity
  for (uint32_t e = 0; e < drone.numElements; ++e)
    {
      std::complex<double> optimalPhase(0.0, 0.0);
      
      // Weighted sum based on channel strengths
      for (uint32_t u = 0; u < numUes; ++u)
        {
          std::complex<double> channelProduct = drone.channelToEnb[0][e] * std::conj(drone.channelToUes[u][e]);
          
          // Weight by channel strength for fairness
          double weight = 1.0; // Equal weight for now, can be adjusted
          optimalPhase += weight * channelProduct;
        }
      
      // Set phase shift to align with optimal phase
      if (std::abs(optimalPhase) > 1e-12)
        {
          drone.phaseShifts[e] = std::exp(std::complex<double>(0, -std::arg(optimalPhase)));
        }
      else
        {
          drone.phaseShifts[e] = std::complex<double>(1.0, 0.0);
        }
    }
  
  // Update channel gains for all UEs
  for (uint32_t u = 0; u < numUes; ++u)
    {
      drone.ueChannelGains[u] = ComputeIRSChannelGain(drone, u);
    }
  
  drone.isOptimized = true;
  std::cout << "IRS phase shifts optimized for " << numUes << " UEs\n";
}

// Improved channel modeling with better path loss and fading
static void
UpdateIRSChannels(DroneIRS& drone, NodeContainer enbs, NodeContainer ues)
{
  // More realistic channel modeling
  Ptr<UniformRandomVariable> magnitudeRv = CreateObject<UniformRandomVariable>();
  magnitudeRv->SetAttribute("Min", DoubleValue(0.8));
  magnitudeRv->SetAttribute("Max", DoubleValue(1.2));
  
  Ptr<UniformRandomVariable> phaseRv = CreateObject<UniformRandomVariable>();
  phaseRv->SetAttribute("Min", DoubleValue(0.0));
  phaseRv->SetAttribute("Max", DoubleValue(2.0 * M_PI));
  
  // Update eNB to IRS channels
  Vector enbPos = enbs.Get(0)->GetObject<MobilityModel>()->GetPosition();
  double distEnbIrs = CalculateDistance(enbPos, drone.position);
  
  for (uint32_t e = 0; e < drone.numElements; ++e)
    {
      // Free space path loss model for mmWave
      double pathLossDb = 32.4 + 20.0 * std::log10(drone.carrierFreq/1e9) + 
                          20.0 * std::log10(std::max(distEnbIrs / 1000.0, 0.001));
      
      // Add small-scale fading
      double magnitude = std::pow(10.0, -pathLossDb / 20.0) * magnitudeRv->GetValue();
      double phase = phaseRv->GetValue();
      
      // Add spatial correlation for adjacent elements
      if (e > 0)
        {
          double correlation = 0.7; // Correlation coefficient
          phase = correlation * std::arg(drone.channelToEnb[0][e-1]) + 
                  std::sqrt(1 - correlation * correlation) * phase;
        }
      
      drone.channelToEnb[0][e] = std::complex<double>(magnitude * std::cos(phase), 
                                                      magnitude * std::sin(phase));
    }
  
  // Update IRS to UEs channels
  for (uint32_t u = 0; u < ues.GetN(); ++u)
    {
      Vector uePos = ues.Get(u)->GetObject<MobilityModel>()->GetPosition();
      double distIrsUe = CalculateDistance(drone.position, uePos);
      
      for (uint32_t e = 0; e < drone.numElements; ++e)
        {
          // Path loss calculation
          double pathLossDb = 32.4 + 20.0 * std::log10(drone.carrierFreq/1e9) + 
                              20.0 * std::log10(std::max(distIrsUe / 1000.0, 0.001));
          
          double magnitude = std::pow(10.0, -pathLossDb / 20.0) * magnitudeRv->GetValue();
          double phase = phaseRv->GetValue();
          
          // Add spatial correlation
          if (e > 0)
            {
              double correlation = 0.7;
              phase = correlation * std::arg(drone.channelToUes[u][e-1]) + 
                      std::sqrt(1 - correlation * correlation) * phase;
            }
          
          drone.channelToUes[u][e] = std::complex<double>(magnitude * std::cos(phase), 
                                                          magnitude * std::sin(phase));
        }
    }
}

// Callback to periodically update IRS configuration
static void
UpdateIRSConfiguration(DroneIRS& drone, NodeContainer enbs, NodeContainer ues)
{
  UpdateIRSChannels(drone, enbs, ues);
  OptimizeIRSPhaseShifts(drone, ues.GetN());
  
  // Print IRS performance metrics
  std::cout << "\n=== IRS Performance Update at " << Simulator::Now().GetSeconds() << "s ===\n";
  std::cout << "Drone position: (" << drone.position.x << ", " << drone.position.y 
            << ", " << drone.position.z << ")\n";
  
  double totalGain = 0.0;
  for (uint32_t u = 0; u < ues.GetN(); ++u)
    {
      double gain = drone.ueChannelGains[u];
      totalGain += gain;
      std::cout << "UE" << u << " IRS channel gain: " << gain << " dB\n";
    }
  
  std::cout << "Average IRS gain: " << totalGain / ues.GetN() << " dB\n";
  std::cout << "IRS optimization status: " << (drone.isOptimized ? "Optimized" : "Not optimized") << "\n";
  std::cout << "===============================================\n";
  
  // Schedule next update
  Simulator::Schedule(Seconds(1.0), &UpdateIRSConfiguration, std::ref(drone), enbs, ues);
}

// IRS-aware channel gain callback for mmWave PHY
static void
ApplyIRSGain(Ptr<SpectrumValue> txPsd, Ptr<const SpectrumModel> sm, 
             Vector txPos, Vector rxPos, uint32_t nodeId)
{
  if (g_droneIRS == nullptr || !g_droneIRS->isOptimized)
    return;
    
  // Simple IRS gain application - in practice, this would be more complex
  // This is a simplified approach for demonstration
  double irsGain = 0.0;
  
  // Find which UE this corresponds to and apply appropriate gain
  for (uint32_t u = 0; u < g_droneIRS->ueChannelGains.size(); ++u)
    {
      // In a real implementation, you'd need to identify the UE properly
      // Here we use a simplified approach
      irsGain = std::max(irsGain, g_droneIRS->ueChannelGains[u]);
    }
  
  if (irsGain > 0)
    {
      // Apply IRS gain boost to the received power
      double linearGain = std::pow(10.0, irsGain / 10.0);
      *txPsd *= linearGain;
    }
}

int main (int argc, char* argv[])
{
  uint16_t numEnb = 1, numUe = 2;
  double   simTime = 15.0, maxR = 50.0;
  bool     enableIRS = true;

  CommandLine cmd;
  cmd.AddValue ("numUe",   "Number of UEs",       numUe);
  cmd.AddValue ("simTime", "Simulation time (s)",  simTime);
  cmd.AddValue ("maxR",    "Max UE distance from eNB", maxR);
  cmd.AddValue ("enableIRS", "Enable IRS assistance", enableIRS);
  cmd.Parse (argc, argv);

  // Enhanced logging for better debugging
  LogComponentEnable("UdpClient", LOG_LEVEL_INFO);
  LogComponentEnable("PacketSink", LOG_LEVEL_INFO);
  LogComponentEnable("MmWaveUePhy", LOG_LEVEL_WARN);
  LogComponentEnable("MmWaveEnbPhy", LOG_LEVEL_WARN);

  g_simStartTime = 0.0;

  // ==== DRONE-MOUNTED IRS CONFIGURATION ====
  Vector dronePosition(50.0, 50.0, 30.0); // Optimized position between eNB and UEs
  uint32_t numIrsElements = 128; // Increased number of elements
  
  NS_LOG_UNCOND ("=== ENHANCED DRONE-MOUNTED IRS SIMULATION ===");
  NS_LOG_UNCOND ("Initializing drone at position (" << dronePosition.x << ", " 
                 << dronePosition.y << ", " << dronePosition.z << ")");
  NS_LOG_UNCOND ("IRS: " << numIrsElements << " elements mounted on drone");
  NS_LOG_UNCOND ("IRS assistance: " << (enableIRS ? "ENABLED" : "DISABLED"));

  // Initialize drone-mounted IRS
  DroneIRS droneIRS = InitializeDroneIRS(dronePosition, numIrsElements, numUe);
  g_droneIRS = &droneIRS;

  // ==== ENHANCED mmWave CONFIGURATION ====
  Config::SetDefault("ns3::MmWaveEnbPhy::TxPower", DoubleValue(46.0)); // Higher power
  Config::SetDefault("ns3::MmWaveUePhy::TxPower", DoubleValue(30.0));
  Config::SetDefault("ns3::MmWaveEnbPhy::NoiseFigure", DoubleValue(2.0)); // Better NF
  Config::SetDefault("ns3::MmWaveUePhy::NoiseFigure", DoubleValue(5.0));
  
  // Enable beamforming and advanced features
  Config::SetDefault("ns3::MmWavePhyMacCommon::NumHarqProcess", UintegerValue(20));
  
  // Disable shadowing for consistent results
  Config::SetDefault("ns3::ThreeGppPropagationLossModel::ShadowingEnabled", BooleanValue(false));
  
  // Enhanced MAC scheduler configuration
  Config::SetDefault("ns3::MmWaveFlexTtiMacScheduler::FixedMcsDl", BooleanValue(false));
  Config::SetDefault("ns3::MmWaveFlexTtiMacScheduler::FixedMcsUl", BooleanValue(false));
  Config::SetDefault("ns3::MmWaveFlexTtiMacScheduler::HarqEnabled", BooleanValue(true));
  Config::SetDefault("ns3::MmWaveFlexTtiMacScheduler::DlSchedOnly", BooleanValue(false));

  // EPC + remote host with improved configuration
  Ptr<MmWavePointToPointEpcHelper> epc = CreateObject<MmWavePointToPointEpcHelper>();
  Ptr<Node> pgw = epc->GetPgwNode();
  NodeContainer rhC; rhC.Create (1);
  Ptr<Node> rh = rhC.Get(0);
  InternetStackHelper().Install(rhC);

  MobilityHelper mobRh;
  mobRh.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  mobRh.Install(rhC);

  // Enhanced PGW ↔ RH link configuration
  PointToPointHelper p2p;
  p2p.SetDeviceAttribute("DataRate",StringValue("100Gbps")); // Higher capacity
  p2p.SetChannelAttribute("Delay",TimeValue(MilliSeconds(2))); // Lower latency
  p2p.SetDeviceAttribute("Mtu",UintegerValue(1500));
  auto p2pDev = p2p.Install(pgw, rh);
  
  Ipv4AddressHelper ipv4; 
  ipv4.SetBase("10.1.1.0","255.255.255.0");
  auto pgwRhIf = ipv4.Assign(p2pDev);

  // MmWave helper with optimized settings
  Ptr<MmWaveHelper> mmwave = CreateObject<MmWaveHelper>();
  mmwave->SetSchedulerType("ns3::MmWaveFlexTtiMacScheduler");
  mmwave->SetEpcHelper(epc);
  mmwave->SetPathlossModelType("ns3::ThreeGppUmaPropagationLossModel");

  // Node creation and positioning
  NodeContainer enbs; enbs.Create(numEnb);
  NodeContainer ues;  ues.Create(numUe);

  // eNB positioning
  MobilityHelper mobEnb;
  mobEnb.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  mobEnb.Install(enbs);
  enbs.Get(0)->GetObject<MobilityModel>()->SetPosition(Vector(0.0, 0.0, 30.0));

  // Optimized UE positioning for IRS assistance
  MobilityHelper mobUe;
  mobUe.SetMobilityModel("ns3::ConstantPositionMobilityModel");
  Ptr<ListPositionAllocator> pa = CreateObject<ListPositionAllocator>();
  
  // Position UEs to benefit from IRS reflection
  pa->Add(Vector(80.0, 20.0, 1.5));   // UE0 - benefits from IRS
  pa->Add(Vector(20.0, 80.0, 1.5));   // UE1 - benefits from IRS
  
  mobUe.SetPositionAllocator(pa);
  mobUe.Install(ues);
 
  // Install devices
  auto enbDevs = mmwave->InstallEnbDevice(enbs);
  auto ueDevs  = mmwave->InstallUeDevice(ues);
  InternetStackHelper().Install(ues);
  auto ueIf = epc->AssignUeIpv4Address(ueDevs);
  
  // Enhanced routing configuration
  Ipv4StaticRoutingHelper sr;
  
  for (uint32_t u = 0; u < ues.GetN(); ++u) {
    Ptr<Ipv4StaticRouting> ueRouting = sr.GetStaticRouting(ues.Get(u)->GetObject<Ipv4>());
    ueRouting->AddNetworkRouteTo(
        Ipv4Address("0.0.0.0"),
        Ipv4Mask("0.0.0.0"),
        epc->GetUeDefaultGatewayAddress(),
        1
    );
  }

  Ptr<Ipv4StaticRouting> rhRouting = sr.GetStaticRouting(rh->GetObject<Ipv4>());
  rhRouting->AddNetworkRouteTo(
      Ipv4Address("7.0.0.0"),
      Ipv4Mask("255.0.0.0"),
      pgwRhIf.GetAddress(0),
      1
  );

  // Print enhanced network configuration
  std::cout << "\n=== NETWORK CONFIGURATION ===\n";
  std::cout << "PGW: " << pgwRhIf.GetAddress(0) << std::endl;
  std::cout << "RemoteHost: " << pgwRhIf.GetAddress(1) << std::endl;
  std::cout << "UE Gateway: " << epc->GetUeDefaultGatewayAddress() << std::endl;
  for (uint32_t u = 0; u < ues.GetN(); u++)
    {
      Vector pos = ues.Get(u)->GetObject<MobilityModel>()->GetPosition();
      std::cout << "UE" << u << ": " << ueIf.GetAddress(u) 
                << " at (" << pos.x << ", " << pos.y << ", " << pos.z << ")\n";
    }
  std::cout << "============================\n";

  // Attach UEs and activate enhanced bearers
  mmwave->AttachToClosestEnb(ueDevs, enbDevs);
  
  // Use GBR bearers for better performance
  EpsBearer bearer(EpsBearer::GBR_CONV_VIDEO);
  bearer.qci = EpsBearer::GBR_CONV_VIDEO;
  Simulator::Schedule(Seconds(0.5), &ActivateBearerForSet, mmwave, ueDevs, bearer);
  Simulator::Schedule(Seconds(0.6), &PrintUeRntiClass, ueDevs);

  // ==== IRS INITIALIZATION AND SCHEDULING ====
  if (enableIRS)
    {
      Simulator::Schedule(Seconds(1.0), &UpdateIRSConfiguration, std::ref(droneIRS), enbs, ues);
    }

  // ==== ENHANCED APPLICATIONS SETUP ====
  ApplicationContainer dlSinks, dlClients;
  ApplicationContainer ulSinks, ulClients;
  uint16_t dlPort = 1234;
  uint16_t ulPort = 2000;
  uint32_t pktSize = 1400; // Larger packets for better efficiency
  
  // High-rate downlink traffic
  for (uint32_t u = 0; u < ues.GetN(); u++)
    {
      PacketSinkHelper sinkHelper("ns3::UdpSocketFactory", 
                                  InetSocketAddress(Ipv4Address::GetAny(), dlPort + u));
      dlSinks.Add(sinkHelper.Install(ues.Get(u)));
      
      UdpClientHelper clientHelper(ueIf.GetAddress(u), dlPort + u);
      clientHelper.SetAttribute("MaxPackets", UintegerValue(0));
      clientHelper.SetAttribute("Interval", TimeValue(MilliSeconds(5))); // 200 pps
      clientHelper.SetAttribute("PacketSize", UintegerValue(pktSize));
      dlClients.Add(clientHelper.Install(rh));
    }
  
  // Moderate-rate uplink traffic
  for (uint32_t u = 0; u < ues.GetN(); u++)
    {
      PacketSinkHelper sinkHelper("ns3::UdpSocketFactory", 
                                  InetSocketAddress(Ipv4Address::GetAny(), ulPort + u));
      ulSinks.Add(sinkHelper.Install(rh));
      
      UdpClientHelper clientHelper(pgwRhIf.GetAddress(1), ulPort + u);
      clientHelper.SetAttribute("MaxPackets", UintegerValue(0));
      clientHelper.SetAttribute("Interval", TimeValue(MilliSeconds(15))); // ~67 pps
      clientHelper.SetAttribute("PacketSize", UintegerValue(pktSize));
      ulClients.Add(clientHelper.Install(ues.Get(u)));
    }
  
  // Staggered application start times
  dlSinks.Start(Seconds(2.0));
  dlClients.Start(Seconds(2.5));
  ulSinks.Start(Seconds(3.0));
  ulClients.Start(Seconds(3.5));
  
  dlSinks.Stop(Seconds(simTime - 0.5));
  dlClients.Stop(Seconds(simTime - 1.0));
  ulSinks.Stop(Seconds(simTime - 0.5));
  ulClients.Stop(Seconds(simTime - 1.0));
  
  // Enhanced throughput monitoring
  for (uint32_t u = 0; u < ues.GetN(); u++)
    {
      Ptr<PacketSink> dlSink = DynamicCast<PacketSink>(dlSinks.Get(u));
      Ptr<PacketSink> ulSink = DynamicCast<PacketSink>(ulSinks.Get(u));
      
      for (double t = 4.0; t < simTime; t += 1.0) // More frequent monitoring
        {
          Simulator::Schedule(Seconds(t), &PrintThroughput, dlSink, u, 2.5, "DL");
          Simulator::Schedule(Seconds(t), &PrintThroughput, ulSink, u, 3.5, "UL");
        }
    }

  // Flow monitor setup
  FlowMonitorHelper flowHelper;
  Ptr<FlowMonitor> monitor = flowHelper.InstallAll();

  // Enable comprehensive tracing
  mmwave->EnableTraces();
  
  NS_LOG_UNCOND("=== SIMULATION STARTING ===");
  NS_LOG_UNCOND("Duration: " << simTime << " seconds");
  NS_LOG_UNCOND("UEs: " << numUe << ", max distance: " << maxR << " m");
  NS_LOG_UNCOND("Drone IRS: " << numIrsElements << " elements at (" 
                << dronePosition.x << ", " << dronePosition.y << ", " << dronePosition.z << ")");
  NS_LOG_UNCOND("IRS Status: " << (enableIRS ? "ENABLED" : "DISABLED"));

  Simulator::Stop(Seconds(simTime));
  Simulator::Run();
  
  // Enhanced final performance analysis
  std::cout << "\n=== COMPREHENSIVE PERFORMANCE ANALYSIS ===\n";
  
  // Downlink throughput
  std::cout << "\n--- Downlink Throughput (RemoteHost -> UEs) ---\n";
  double totalDlThroughput = 0.0;
  uint64_t totalDlRxBytes = 0;
  for (uint32_t u = 0; u < dlSinks.GetN(); u++)
    {
      Ptr<PacketSink> sink = DynamicCast<PacketSink>(dlSinks.Get(u));
      double duration = simTime - 2.5; // Use fixed start time
      double throughput = 0.0;
      if (duration > 0)
        {
          throughput = sink->GetTotalRx() * 8.0 / duration / 1e6;
        }
      std::cout << "UE" << u << " DL Throughput: " << throughput << " Mbps (Received: " 
                << sink->GetTotalRx() << " bytes)\n";
      totalDlThroughput += throughput;
      totalDlRxBytes += sink->GetTotalRx();
    }
  std::cout << "Total DL Throughput: " << totalDlThroughput << " Mbps (Total Received: " << totalDlRxBytes << " bytes)\n";
  std::cout << "Average DL Throughput per UE: " << totalDlThroughput / numUe << " Mbps\n";
  
  // Uplink throughput
  std::cout << "\n--- Uplink Throughput (UEs -> RemoteHost) ---\n";
  double totalUlThroughput = 0.0;
  uint64_t totalUlRxBytes = 0;
  for (uint32_t u = 0; u < ulSinks.GetN(); u++)
    {
      Ptr<PacketSink> sink = DynamicCast<PacketSink>(ulSinks.Get(u));
      double duration = simTime - 3.5; // Use fixed start time
      double throughput = 0.0;
      if (duration > 0)
        {
          throughput = sink->GetTotalRx() * 8.0 / duration / 1e6;
        }
      std::cout << "UE" << u << " UL Throughput: " << throughput << " Mbps (Received: " 
                << sink->GetTotalRx() << " bytes)\n";
      totalUlThroughput += throughput;
      totalUlRxBytes += sink->GetTotalRx();
    }
  std::cout << "Total UL Throughput: " << totalUlThroughput << " Mbps (Total Received: " << totalUlRxBytes << " bytes)\n";
  std::cout << "Average UL Throughput per UE: " << totalUlThroughput / numUe << " Mbps\n";

  // IRS performance summary
  std::cout << "\n--- IRS Performance Summary ---\n";
  std::cout << "Drone position: (" << droneIRS.position.x << ", " << droneIRS.position.y 
            << ", " << droneIRS.position.z << ")\n";
  std::cout << "IRS elements: " << droneIRS.numElements << "\n";
  std::cout << "Reflection gain: " << droneIRS.reflectionGain << " dB\n";
  
  for (uint32_t u = 0; u < numUe; ++u)
    {
      double finalGain = ComputeIRSChannelGain(droneIRS, u);
      std::cout << "UE" << u << " final IRS channel gain: " << finalGain << " dB\n";
    }
  
  
  Simulator::Destroy();
  return 0;
}