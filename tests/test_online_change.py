"""Online change (new symbol version) in the PLC, see docs/troubleshooting.md.

The test server invalidates all handles and data notifications of the runtime,
like TwinCAT does after a download or online change.

Uses its own, freshly started IOC: the online change must be handled without
the PLC having gone through STOP/RUN before (which test_connection.py does to
the shared IOC).
"""

import time

import pytest

from conftest import Ioc

pytestmark = pytest.mark.disruptive


@pytest.fixture(scope="module")
def fresh_ioc(ads_server):
    instance = Ioc("ioc_onlinechange", prefix="ADS_OC:", pva_port=15079)
    instance.start()
    instance.wait_for_ams_state("ADSSTATE_RUN")
    yield instance
    instance.close()


@pytest.fixture(scope="module")
def ioc_after_change(plc, fresh_ioc):
    """The fresh IOC after one online change in the PLC."""
    plc.online_change()
    time.sleep(1)
    return fresh_ioc


def test_values_flow_after_online_change(plc, ioc_after_change):
    plc.write("Main.fOnlineChange", 11.0)
    ioc_after_change.wait_for("OnlineChange:Get", 11.0)
    ioc_after_change.put("OnlineChange:Set", 12.0)
    assert plc.read("Main.fOnlineChange") == 12.0


def test_polled_values_flow_after_online_change(plc, ioc_after_change):
    """The bulk read uses symbol handles too."""
    plc.write("Main.nPolled", 4712)
    ioc_after_change.wait_for("Polled:Get", 4712, timeout=3)
