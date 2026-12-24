// Satcp.h
//
// A minimal "Satcp" TCP flavour that overrides TcpCubic, with empty overrides
// (it just forwards to TcpCubic).
//

#ifndef SATCP_TRANSPORTLAYER_TCP_FLAVOURS_SATCPFLAVOUR_H_
#define SATCP_TRANSPORTLAYER_TCP_FLAVOURS_SATCPFLAVOUR_H_

#include "../../../../../cubic/src/transportlayer/tcp/flavours/TcpCubic.h"
#include <inet/networklayer/common/L3Address.h>
#include <vector>

namespace inet {

class UserTerminalHandoverOracle;

namespace tcp {

/**
 * Satcp: a minimal TCP flavour that derives from TcpCubic.
 */
class INET_API SatcpFlavour : public TcpCubic
{
public:
    struct HandoverEvent {
            enum Type { Crash, Connect } type;
            simtime_t t;
        };

    SatcpFlavour();
    ~SatcpFlavour() override;

    void initialize() override;
    void established(bool active) override;
    void connectionClosed() override;
    void processTimer(cMessage *timer, TcpEventCode& event) override;

    void processRexmitTimer(TcpEventCode &event) override;

protected:
    simtime_t handover_end_time = SIMTIME_ZERO;
    simtime_t handoverFreezeDuration = SIMTIME_ZERO;
    simtime_t handoverReportLeadTime = SIMTIME_ZERO;
    bool handover_status = false;
    bool useLeosatellitesHandoverOracle = false;
    cMessage *handoverReportTimer = nullptr;

    std::vector<HandoverEvent> handoverEvents;
    size_t nextHandoverEventIndex = 0;

    UserTerminalHandoverOracle *handoverOracle = nullptr;
    cModule *localEndpointModule = nullptr;
    cModule *remoteEndpointModule = nullptr;
    int localUserTerminalIndex = -1;
    int remoteUserTerminalIndex = -1;
    simtime_t lastObservedLocalHandoverStartTime = SIMTIME_ZERO;
    simtime_t lastObservedRemoteHandoverStartTime = SIMTIME_ZERO;
    bool warnedAboutUnresolvedRemoteEndpoint = false;
    bool opening = true;

    void parseHandoverEventsFromScenario(cXMLElement *scenario);
    void updateHandoverStatus();
    void updateHandoverStatusFromScenario();
    void updateHandoverStatusFromLeosatellitesOracle();
    void startHandoverFreezeTimer(simtime_t handoverStartTime);
    simtime_t getHandoverReportTime(simtime_t handoverStartTime) const;
    void scheduleNextHandoverReportTimer();
    void scheduleHandoverReportTimerAt(simtime_t reportTime);
    void resolveLeosatellitesOracleEndpoints();
    bool observeLeosatellitesEndpointHandover(int userTerminalIndex, simtime_t& lastObservedStartTime);
    cModule *findHostWithAddress(const L3Address& address) const;

    void updateCubicCwnd(uint32_t acked) override;
};

} // namespace tcp
} // namespace inet

#endif /* SATCP_TRANSPORTLAYER_TCP_FLAVOURS_SATCPFLAVOUR_H_ */
