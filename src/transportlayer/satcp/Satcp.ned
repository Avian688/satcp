//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
// 
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU Lesser General Public License for more details.
// 
// You should have received a copy of the GNU Lesser General Public License
// along with this program.  If not, see http://www.gnu.org/licenses/.
// 

package satcp.transportlayer.satcp;

import tcppaced.transportlayer.tcp.TcpPaced;

simple Satcp extends TcpPaced
{
    parameters:
        @class("inet::tcp::Satcp");
        xml scenario = default(xml("<script></script>"));
        double handoverFreezeDuration @unit(s) = default(1.3s);
        double handoverReportLeadTime @unit(s) = default(0.5s);
        bool useLeosatellitesHandoverOracle = default(false);
        string leosatellitesHandoverOracleModule = default("^.^.handoverOracle");
}
