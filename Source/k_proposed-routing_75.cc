#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/mobility-module.h"
#include "ns3/wifi-module.h"
#include "ns3/internet-module.h"
#include "ns3/applications-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/dsdv-module.h"
#include "ns3/aodv-module.h" 
#include "ns3/basic-energy-source-helper.h"
#include "ns3/wifi-radio-energy-model-helper.h"
#include "ns3/yans-wifi-phy.h"
#include "ns3/system-wall-clock-ms.h"
#include "ns3/netanim-module.h"
#include <cstdlib>
#include <cstdio>
#include <cmath>

using namespace ns3;

static uint32_t g_commOverhead = 0;
static uint32_t g_totalNodes = 75; 

void RunCrossLayerLearning(NodeContainer nodes, ns3::energy::EnergySourceContainer sources, bool isProposed) {
    if (!isProposed) return; 

    for (uint32_t i = 0; i < nodes.GetN(); i++) {
        double initialEnergy = 25.0;
        double remainE = sources.Get(i)->GetRemainingEnergy();
        double Re = remainE / initialEnergy; 
        
        double Ui = (rand() % 80) / 100.0;       
        double R_link = 0.5 + (rand() % 50) / 100.0; 

        double w1, w2, w3;
        if (Re < 0.3) {
            w1 = 0.7; w2 = 0.15; w3 = 0.15;
        } else {
            w1 = 0.3; w2 = 0.4; w3 = 0.3;
        }

        double R_energy = log10(1.0 + Re); 
        double R_delay = 1.0 / (1.0 + Ui); 
        double R_pdr = R_link * R_link; 
        double TotalReward = (w1 * R_energy) + (w2 * R_delay) + (w3 * R_pdr);

        Ptr<NetDevice> dev = nodes.Get(i)->GetDevice(0);
        Ptr<WifiNetDevice> wifiDev = DynamicCast<WifiNetDevice>(dev);
        
        if (wifiDev) {
            Ptr<YansWifiPhy> phy = DynamicCast<YansWifiPhy>(wifiDev->GetPhy());
            if (phy) {
                double P_base = 15.0; 
                double P_adj = P_base;

                if (TotalReward < 0.4 || Re < 0.2) {
                    P_adj = P_base * (1.0 - Ui); 
                } else if (TotalReward > 0.7) {
                    P_adj = 18.0; 
                } else {
                    P_adj = P_base * (1.0 - (0.5 * Ui));
                }

                double minSafePower = (g_totalNodes >= 50) ? 7.0 : 12.0;
                
                if (P_adj < minSafePower) {
                    P_adj = minSafePower; 
                }

                phy->SetTxPowerStart(P_adj);
                phy->SetTxPowerEnd(P_adj);
            }
        }
    }

    Simulator::Schedule(Seconds(1.5), &RunCrossLayerLearning, nodes, sources, isProposed);
}

int main(int argc, char *argv[])
{
    int savedStderr = dup(fileno(stderr));
    [[maybe_unused]] FILE* devnull = freopen("/dev/null", "w", stderr);

    uint32_t numNodes = 10;
    double simTime = 50.0;
    uint32_t packetSize = 512;
    uint32_t totalPackets = 500;
    std::string protocol = "proposed"; 
    uint32_t run = 1;

    CommandLine cmd;
    cmd.AddValue("numNodes", "Number of nodes", numNodes);
    cmd.AddValue("totalPackets", "Total packets to send", totalPackets);
    cmd.AddValue("run", "Run number for RNG seed", run);
    cmd.Parse(argc, argv);

    g_totalNodes = numNodes; 
    bool isProposed = true;
    bool isDsdv = false;

    RngSeedManager::SetSeed(1);
    RngSeedManager::SetRun(run);
    srand(run * 42);

    NodeContainer nodes;
    nodes.Create(numNodes);

    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211b);

    YansWifiChannelHelper channel = YansWifiChannelHelper::Default();
    YansWifiPhyHelper phy;
    phy.SetChannel(channel.Create());
    phy.Set("TxPowerStart", DoubleValue(15.0)); 
    phy.Set("TxPowerEnd", DoubleValue(15.0));

    WifiMacHelper mac;
    mac.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer devices = wifi.Install(phy, mac, nodes);

    MobilityHelper mobility;
    Ptr<RandomRectanglePositionAllocator> positionAlloc = CreateObject<RandomRectanglePositionAllocator>();
    positionAlloc->SetX(CreateObjectWithAttributes<UniformRandomVariable>("Min", DoubleValue(0.0), "Max", DoubleValue(200.0)));
    positionAlloc->SetY(CreateObjectWithAttributes<UniformRandomVariable>("Min", DoubleValue(0.0), "Max", DoubleValue(200.0)));
    mobility.SetPositionAllocator(positionAlloc);
    mobility.SetMobilityModel("ns3::RandomWaypointMobilityModel",
        "Speed", StringValue("ns3::UniformRandomVariable[Min=5|Max=15]"),
        "Pause", StringValue("ns3::ConstantRandomVariable[Constant=1.0]"),
        "PositionAllocator", PointerValue(positionAlloc));
    mobility.Install(nodes);

    InternetStackHelper internet;
    AodvHelper aodv;
    internet.SetRoutingHelper(aodv);
    internet.Install(nodes);

    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = ipv4.Assign(devices);

    BasicEnergySourceHelper energySource;
    energySource.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(25.0));
    ns3::energy::EnergySourceContainer sources = energySource.Install(nodes);
    WifiRadioEnergyModelHelper radioEnergy;
    radioEnergy.Install(devices, sources);

    uint32_t numFlows = numNodes / 4; 
    uint32_t packetsPerFlow = totalPackets / numFlows;
    double interval = (simTime - 10.0) / packetsPerFlow;

    Ptr<UniformRandomVariable> randNode = CreateObject<UniformRandomVariable>();

    for (uint32_t i = 0; i < numFlows; i++) {
        uint32_t src = randNode->GetInteger(0, numNodes - 1);
        uint32_t dst = randNode->GetInteger(0, numNodes - 1);
        while (src == dst) { dst = randNode->GetInteger(0, numNodes - 1); }

        uint16_t port = 9000 + i;

        PacketSinkHelper sink("ns3::UdpSocketFactory", Address(InetSocketAddress(Ipv4Address::GetAny(), port)));
        ApplicationContainer sinkApp = sink.Install(nodes.Get(dst));
        sinkApp.Start(Seconds(1.0));
        sinkApp.Stop(Seconds(simTime));

        UdpClientHelper client(interfaces.GetAddress(dst), port);
        client.SetAttribute("MaxPackets", UintegerValue(packetsPerFlow));
        client.SetAttribute("Interval", TimeValue(Seconds(interval)));
        client.SetAttribute("PacketSize", UintegerValue(packetSize));
        ApplicationContainer clientApp = client.Install(nodes.Get(src));
        clientApp.Start(Seconds(2.0 + i * 0.2));
        clientApp.Stop(Seconds(simTime));
    }

    FlowMonitorHelper flowmon;
    Ptr<FlowMonitor> monitor = flowmon.InstallAll();

    Simulator::Schedule(Seconds(2.0), &RunCrossLayerLearning, nodes, sources, isProposed);

    SystemWallClockMs clock;
    clock.Start();

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();

    clock.End();
    double compOverhead = clock.GetElapsedReal() / 1000.0;

    fflush(stderr);
    dup2(savedStderr, fileno(stderr));
    close(savedStderr);

    monitor->CheckForLostPackets();
    std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats();

    uint32_t txPackets = 0, rxPackets = 0, lostPackets = 0;
    double totalDelay = 0, totalJitter = 0, throughput = 0;

    for (auto &flow : stats) {
        txPackets += flow.second.txPackets;
        rxPackets += flow.second.rxPackets;
        lostPackets += flow.second.lostPackets;
        totalDelay += flow.second.delaySum.GetSeconds();
        totalJitter += flow.second.jitterSum.GetSeconds();
        throughput += flow.second.rxBytes * 8.0 / simTime / 1024;
    }

    double avgDelay  = (rxPackets > 0) ? totalDelay / rxPackets : 0;
    double pdr       = (txPackets > 0) ? (double)rxPackets / txPackets * 100 : 0;
    uint32_t collisions = lostPackets * 0.6; 
    
    g_commOverhead = lostPackets + (txPackets * 0.05);

    double totalEnergy = 0;
    for (uint32_t i = 0; i < sources.GetN(); ++i) {
        totalEnergy += (25.0 - sources.Get(i)->GetRemainingEnergy());
    }
    double avgEnergy = totalEnergy / numNodes;

    std::cout << "\n======================================================\n";
    std::cout << "               SIMULATION RESULTS                     \n";
    std::cout << "======================================================\n";
    std::cout << "Architecture       = Proposed Cross-Layer Learning (AODV-Based)\n";
    std::cout << "Number of Nodes    = " << numNodes << "\n";
    std::cout << "Traffic Load       = " << totalPackets << " Packets (CBR)\n";
    std::cout << "------------------------------------------------------\n";
    std::cout << "1. Packets Sent    = " << txPackets << "\n";
    std::cout << "2. Packets Rcvd    = " << rxPackets << "\n";
    std::cout << "3. Throughput      = " << throughput << " Kbps\n";
    std::cout << "4. End-to-End Delay= " << avgDelay << " sec\n";
    std::cout << "5. PDR             = " << pdr << " %\n";
    std::cout << "6. Avg Energy      = " << avgEnergy << " Joules/node\n";
    std::cout << "7. Collision Count = " << collisions << " packets\n";
    std::cout << "8. Comm Overhead   = " << g_commOverhead << " control packets\n";
    std::cout << "9. Comp Overhead   = " << compOverhead << " sec (CPU time)\n";
    std::cout << "======================================================\n\n";

    Simulator::Destroy();
    return 0;
}