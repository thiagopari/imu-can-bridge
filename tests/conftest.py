import os
import uuid
import pytest
import can

@pytest.fixture
def bus_pair():
    interface = "socketcan" if os.getenv("CAN_CHANNEL") else "virtual"
    channel = os.getenv("CAN_CHANNEL") or f"imu-test-{uuid.uuid4().hex}"
    receiver = can.Bus(interface=interface, channel=channel, receive_own_messages=False)
    sender = can.Bus(interface=interface, channel=channel, receive_own_messages=False)
    try:
        yield sender, receiver
    finally:
        sender.shutdown()
        receiver.shutdown()
