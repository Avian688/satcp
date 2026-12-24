// Satcp.cc
//
// "Satcp" flavour implementation that overrides TcpCubic.
// Parses a <scenario> XML and toggles `handover_status`:
//  - set TRUE when a hard handover is reported, unless its freeze is already over
//  - set FALSE when the freeze ends
//
// Both scenario XML and the leosatellites oracle use the same freeze timer.
//

#include "../Satcp.h"
#include "../../satcp/flavours/SatcpFlavour.h"

#include <algorithm>
#include <cstring>
#include <iostream>
#include <inet/common/ModuleAccess.h>
#include <inet/networklayer/common/L3AddressResolver.h>
#include <inet/networklayer/contract/IInterfaceTable.h>

#include "../../leosatellites/src/common/UserTerminalHandoverOracle.h"

namespace inet {
namespace tcp {

Register_Class(SatcpFlavour);

SatcpFlavour::SatcpFlavour()
    : TcpCubic()
{
}

SatcpFlavour::~SatcpFlavour()
{
    if (handoverReportTimer != nullptr)
        delete cancelEvent(handoverReportTimer);
}

static bool handoverEventLess(const SatcpFlavour::HandoverEvent& a,
                              const SatcpFlavour::HandoverEvent& b)
{
    if (a.t != b.t)
        return a.t < b.t;

    // Deterministic ordering when timestamps match
    return a.type < b.type;
}

void SatcpFlavour::parseHandoverEventsFromScenario(cXMLElement *scenario)
{
    handoverEvents.clear();
    nextHandoverEventIndex = 0;

    if (!scenario)
        return;

    for (cXMLElement *at = scenario->getFirstChild(); at; at = at->getNextSibling()) {
        if (std::strcmp(at->getTagName(), "at") != 0)
            continue;

        const char *tAttr = at->getAttribute("t");
        if (!tAttr)
            throw cRuntimeError("SatcpFlavour: <at> missing attribute 't' at %s", at->getSourceLocation());

        simtime_t t = SimTime::parse(tAttr);

        for (cXMLElement *cmd = at->getFirstChild(); cmd; cmd = cmd->getNextSibling()) {
            const char *tag = cmd->getTagName();

            if (std::strcmp(tag, "crash") == 0) {
                handoverEvents.push_back(HandoverEvent{HandoverEvent::Crash, t});
            }
            else if (std::strcmp(tag, "connect") == 0) {
                handoverEvents.push_back(HandoverEvent{HandoverEvent::Connect, t});
            }
        }
    }

    std::sort(handoverEvents.begin(), handoverEvents.end(), handoverEventLess);

    updateHandoverStatusFromScenario();
    scheduleNextHandoverReportTimer();
}

void SatcpFlavour::updateHandoverStatus()
{
    if (useLeosatellitesHandoverOracle)
        updateHandoverStatusFromLeosatellitesOracle();
    else
        updateHandoverStatusFromScenario();

    scheduleNextHandoverReportTimer();
}

void SatcpFlavour::updateHandoverStatusFromScenario()
{
    const simtime_t now = simTime();

    if (handover_status && now >= handover_end_time) {
        std::cout << "\n ENDING HANDOVER (TIMER) AT SIMTIME: " << now << std::endl;
        handover_status = false;
    }

    while (nextHandoverEventIndex < handoverEvents.size() &&
           getHandoverReportTime(handoverEvents[nextHandoverEventIndex].t) <= now)
    {
        const auto& ev = handoverEvents[nextHandoverEventIndex];

        if (ev.type == HandoverEvent::Crash) {
            startHandoverFreezeTimer(ev.t);
        }
        else {
            // Connect events do NOT end handover in this model (timer-based end instead)
        }

        nextHandoverEventIndex++;
    }

    if (handover_status && now >= handover_end_time)
        handover_status = false;
}

void SatcpFlavour::startHandoverFreezeTimer(simtime_t handoverStartTime)
{
    // A handover found while the connection opens may have been reported earlier, so only the rest of the freeze is left.
    const simtime_t now = simTime();
    const simtime_t endTime = (opening ? getHandoverReportTime(handoverStartTime) : now) + handoverFreezeDuration;
    if (opening ? now >= endTime : handover_status)
        return;

    handover_status = true;
    handover_end_time = endTime;
    std::cout << "\n HANDOVER STATUS IS TRUE AT: " << now << std::endl;
}

simtime_t SatcpFlavour::getHandoverReportTime(simtime_t handoverStartTime) const
{
    const simtime_t reportTime = handoverStartTime - handoverReportLeadTime;
    return reportTime > SIMTIME_ZERO ? reportTime : SIMTIME_ZERO;
}

void SatcpFlavour::scheduleHandoverReportTimerAt(simtime_t reportTime)
{
    if (handoverReportTimer == nullptr || conn == nullptr || reportTime <= simTime())
        return;

    if (handoverReportTimer->isScheduled()) {
        if (handoverReportTimer->getArrivalTime() == reportTime)
            return;
        cancelEvent(handoverReportTimer);
    }

    conn->scheduleAt(reportTime, handoverReportTimer);
}

void SatcpFlavour::scheduleNextHandoverReportTimer()
{
    if (handoverReportTimer == nullptr)
        return;

    if (handoverReportTimer->isScheduled())
        cancelEvent(handoverReportTimer);

    const simtime_t now = simTime();
    simtime_t nextReportTime = SIMTIME_ZERO;

    if (useLeosatellitesHandoverOracle) {
        resolveLeosatellitesOracleEndpoints();

        auto considerEndpoint = [&](int userTerminalIndex, simtime_t lastObservedStartTime) {
            if (handoverOracle == nullptr || userTerminalIndex < 0)
                return;

            const simtime_t nextHandoverStartTime = handoverOracle->getNextHandoverStartTime(userTerminalIndex);
            if (nextHandoverStartTime <= lastObservedStartTime)
                return;

            const simtime_t reportTime = getHandoverReportTime(nextHandoverStartTime);
            if (reportTime <= now)
                return;

            if (nextReportTime == SIMTIME_ZERO || reportTime < nextReportTime)
                nextReportTime = reportTime;
        };

        considerEndpoint(localUserTerminalIndex, lastObservedLocalHandoverStartTime);
        considerEndpoint(remoteUserTerminalIndex, lastObservedRemoteHandoverStartTime);
    }
    else {
        for (size_t eventIndex = nextHandoverEventIndex; eventIndex < handoverEvents.size(); eventIndex++) {
            const auto& ev = handoverEvents[eventIndex];
            if (ev.type != HandoverEvent::Crash)
                continue;

            const simtime_t reportTime = getHandoverReportTime(ev.t);
            if (reportTime > now)
                nextReportTime = reportTime;
            break;
        }
    }

    if (nextReportTime > now)
        scheduleHandoverReportTimerAt(nextReportTime);
}

void SatcpFlavour::resolveLeosatellitesOracleEndpoints()
{
    if (handoverOracle == nullptr)
        return;

    if (localUserTerminalIndex < 0) {
        localEndpointModule = getContainingNode(conn->getTcpMain());
        localUserTerminalIndex = handoverOracle->getUserTerminalIndex(localEndpointModule);
    }

    if (localUserTerminalIndex < 0 && !conn->getLocalAddr().isUnspecified()) {
        cModule *resolvedLocalEndpointModule = findHostWithAddress(conn->getLocalAddr());
        if (resolvedLocalEndpointModule != nullptr) {
            localEndpointModule = resolvedLocalEndpointModule;
            localUserTerminalIndex = handoverOracle->getUserTerminalIndex(localEndpointModule);
        }
    }

    if (remoteUserTerminalIndex < 0 && !conn->getRemoteAddr().isUnspecified()) {
        remoteEndpointModule = findHostWithAddress(conn->getRemoteAddr());
        remoteUserTerminalIndex = handoverOracle->getUserTerminalIndex(remoteEndpointModule);
    }

    if (!warnedAboutUnresolvedRemoteEndpoint && remoteEndpointModule == nullptr &&
        !conn->getRemoteAddr().isUnspecified() && conn->getFsmState() == TCP_S_ESTABLISHED) {
        EV_WARN << "SatcpFlavour: leosatellites handover oracle could not resolve remote endpoint "
                << conn->getRemoteAddr() << "; only the local user terminal will be checked.\n";
        warnedAboutUnresolvedRemoteEndpoint = true;
    }
}

cModule *SatcpFlavour::findHostWithAddress(const L3Address& address) const
{
    cModule *networkNode = L3AddressResolver().findHostWithAddress(address);
    if (networkNode != nullptr)
        return networkNode;

    if (handoverOracle == nullptr || address.isUnspecified() || address.isMulticast())
        return nullptr;

    L3AddressResolver resolver;
    for (int userTerminalIndex = 0; userTerminalIndex < handoverOracle->getNumUserTerminals(); userTerminalIndex++) {
        cModule *userTerminalModule = handoverOracle->getUserTerminalModule(userTerminalIndex);
        IInterfaceTable *interfaceTable = userTerminalModule != nullptr ? resolver.findInterfaceTableOf(userTerminalModule) : nullptr;
        if (interfaceTable != nullptr && interfaceTable->isLocalAddress(address))
            return userTerminalModule;
    }

    return nullptr;
}

bool SatcpFlavour::observeLeosatellitesEndpointHandover(int userTerminalIndex, simtime_t& lastObservedStartTime)
{
    if (handoverOracle == nullptr || userTerminalIndex < 0)
        return false;

    const simtime_t nextHandoverStartTime = handoverOracle->getNextHandoverStartTime(userTerminalIndex);
    if (nextHandoverStartTime > lastObservedStartTime &&
        getHandoverReportTime(nextHandoverStartTime) <= simTime()) {
        lastObservedStartTime = nextHandoverStartTime;
        return true;
    }

    const simtime_t handoverStartTime = handoverOracle->getHandoverStartTime(userTerminalIndex);
    if (handoverStartTime > lastObservedStartTime) {
        lastObservedStartTime = handoverStartTime;
        return true;
    }

    return false;
}

void SatcpFlavour::updateHandoverStatusFromLeosatellitesOracle()
{
    if (handoverOracle == nullptr) {
        handover_status = false;
        return;
    }

    resolveLeosatellitesOracleEndpoints();

    const simtime_t now = simTime();

    if (handover_status && now >= handover_end_time)
        handover_status = false;

    // Prefer the oracle's predicted next handover time so the report lead time
    // can arm SatCP before the actual link disruption; the actual start time is
    // still observed as a fallback if a prediction was missed.
    const bool localHandover = observeLeosatellitesEndpointHandover(localUserTerminalIndex, lastObservedLocalHandoverStartTime);
    const bool remoteHandover = observeLeosatellitesEndpointHandover(remoteUserTerminalIndex, lastObservedRemoteHandoverStartTime);

    if (localHandover || remoteHandover)
        startHandoverFreezeTimer(std::max(lastObservedLocalHandoverStartTime, lastObservedRemoteHandoverStartTime));
}

void SatcpFlavour::initialize()
{
    TcpCubic::initialize();

    handoverReportTimer = new cMessage("SATCP-HANDOVER-REPORT");
    handoverReportTimer->setContextPointer(conn);

    handover_status = false;
    handover_end_time = SIMTIME_ZERO;
    handoverFreezeDuration = conn->getTcpMain()->par("handoverFreezeDuration");
    handoverReportLeadTime = conn->getTcpMain()->par("handoverReportLeadTime");
    if (handoverFreezeDuration < SIMTIME_ZERO)
        throw cRuntimeError("SatcpFlavour: handoverFreezeDuration must be non-negative");
    if (handoverReportLeadTime < SIMTIME_ZERO)
        throw cRuntimeError("SatcpFlavour: handoverReportLeadTime must be non-negative");
    useLeosatellitesHandoverOracle = conn->getTcpMain()->par("useLeosatellitesHandoverOracle").boolValue();

    if (useLeosatellitesHandoverOracle) {
        const char *handoverOracleModulePath = conn->getTcpMain()->par("leosatellitesHandoverOracleModule").stringValue();
        handoverOracle = handoverOracleModulePath[0] != '\0' ? dynamic_cast<UserTerminalHandoverOracle *>(conn->getTcpMain()->findModuleByPath(handoverOracleModulePath)) : nullptr;
        if (handoverOracle == nullptr)
            throw cRuntimeError("SatcpFlavour: useLeosatellitesHandoverOracle is true, but no UserTerminalHandoverOracle was found at '%s'",
                                handoverOracleModulePath);
        resolveLeosatellitesOracleEndpoints();
        updateHandoverStatusFromLeosatellitesOracle();
        scheduleNextHandoverReportTimer();
    }
    else {
        cXMLElement *scenario = conn->getTcpMain()->par("scenario").xmlValue();
        if (!scenario)
            throw cRuntimeError("SatcpFlavour: tcpMain parameter 'scenario' is null or not an XML parameter");

        parseHandoverEventsFromScenario(scenario);
    }
}

void SatcpFlavour::established(bool active)
{
    TcpCubic::established(active);
    updateHandoverStatus();
    opening = false;

    // The start of a handover is marked just after its predicted time. Do not take that for another handover.
    lastObservedLocalHandoverStartTime += SimTime(1, SIMTIME_MS);
    lastObservedRemoteHandoverStartTime += SimTime(1, SIMTIME_MS);
}

void SatcpFlavour::connectionClosed()
{
    if (handoverReportTimer != nullptr)
        cancelEvent(handoverReportTimer);

    TcpCubic::connectionClosed();
}

void SatcpFlavour::processTimer(cMessage *timer, TcpEventCode& event)
{
    if (timer == handoverReportTimer)
        updateHandoverStatus();
    else
        TcpCubic::processTimer(timer, event);
}

void SatcpFlavour::updateCubicCwnd(uint32_t acked)
{
    updateHandoverStatus();

    uint64_t offs, t;
    uint32_t delta, bic_target, max_cnt;

    uint32_t cwnd = state->snd_cwnd / state->snd_mss;

    uint32_t tcp_time_stamp = simTime().inUnit(SIMTIME_MS);

    state->ack_cnt++;

    if (state->last_cwnd == cwnd
            && (int32_t)(tcp_time_stamp - state->last_time) <= HZ / 32)
        return;

    if (!(state->epoch_start && tcp_time_stamp == state->last_time)) {

        state->last_cwnd = cwnd;
        state->last_time = tcp_time_stamp;

        if (state->epoch_start == 0) {
            state->epoch_start = tcp_time_stamp;
            state->ack_cnt = 1;
            state->tcp_cwnd = cwnd;

            if (state->last_max_cwnd <= cwnd) {
                state->bic_K = 0;
                state->bic_origin_point = cwnd;
            }
            else {
                if (handover_status) {
                    uint32_t K = calculateCubicRoot(state->cube_factor * (state->last_max_cwnd - cwnd));
                    state->bic_K = K - (K * 8 / 9);
                }
                else {
                    state->bic_K = calculateCubicRoot(state->cube_factor * (state->last_max_cwnd - cwnd));
                }
                state->bic_origin_point = state->last_max_cwnd;
            }
        }

        t = (int32_t)(tcp_time_stamp - state->epoch_start);
        t += state->delay_min / 1000;
        t <<= BICTCP_HZ;
        t /= HZ;

        if (t < state->bic_K)
            offs = state->bic_K - t;
        else
            offs = t - state->bic_K;

        delta = (state->cube_rtt_scale * offs * offs * offs)
                >> (10 + 3 * BICTCP_HZ);

        if (t < state->bic_K)
            bic_target = state->bic_origin_point - delta;
        else
            bic_target = state->bic_origin_point + delta;

        if (bic_target > cwnd) {
            state->cnt = cwnd / (bic_target - cwnd);
        }
        else {
            state->cnt = 100 * cwnd;
        }

        if (state->last_max_cwnd == 0 && state->cnt > 20)
            state->cnt = 20;
    }

    if (state->tcp_friendliness) {
        uint32_t scale = state->beta_scale;

        delta = (cwnd * scale) >> 3;
        while (state->ack_cnt > delta) {
            state->ack_cnt -= delta;
            state->tcp_cwnd++;
        }

        if (state->tcp_cwnd > cwnd) {
            delta = state->tcp_cwnd - cwnd;
            max_cnt = cwnd / delta;
            if (state->cnt > max_cnt)
                state->cnt = max_cnt;
        }
    }

    state->cnt = std::max(state->cnt, 2U);

    conn->emit(cntSignal, state->cnt);
}

void SatcpFlavour::processRexmitTimer(TcpEventCode &event)
{
    updateHandoverStatus();

    TcpPacedFamily::processRexmitTimer(event);
    if (event == TCP_E_ABORT)
        return;

    std::cerr << "RTO at " << simTime() << std::endl;
    std::cerr << "cwnd=: " << state->snd_cwnd / state->snd_mss << ", in-flight="
              << (state->snd_max - state->snd_una) / state->snd_mss << std::endl;

    if (!handover_status) {
        reset();
        if (shouldApplyRtoCongestionResponse())
            recalculateSlowStartThreshold();
        state->snd_cwnd = state->snd_mss;
    }

    conn->emit(cwndSignal, state->snd_cwnd);

    state->afterRto = true;
    dynamic_cast<TcpPacedConnection *>(conn)->cancelPaceTimer();
    // Resend the oldest data even when recent segments still fill the window.
    dynamic_cast<TcpPacedConnection *>(conn)->doRetransmit();

    conn->emit(ssthreshSignal, state->ssthresh);
    conn->emit(cwndSegSignal, state->snd_cwnd / state->snd_mss);
}

} // namespace tcp
} // namespace inet
