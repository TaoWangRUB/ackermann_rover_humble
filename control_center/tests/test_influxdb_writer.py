"""InfluxDB writer: the fields added with the readiness verdict and the rover network."""
import asyncio

from cc.event_bus import EventBus
from cc.influxdb_writer import InfluxDBWriter
from proto import rover_health_pb2 as pb
from tests import health_samples as samples


class FakeWriteApi:
    def __init__(self) -> None:
        self.records: list = []

    def write(self, bucket: str, record) -> None:
        self.records.append(record)


def written(health: pb.RoverHealth) -> dict[str, str]:
    """Line protocol written for one health message, by measurement and camera."""
    writer = InfluxDBWriter(EventBus(), {})
    writer._write_api = FakeWriteApi()
    asyncio.run(writer._on_health(data=health))
    lines = [record.to_line_protocol() for record in writer._write_api.records]
    result = {}
    for line in lines:
        key = line.split(" ", 1)[0]
        result[key] = line
    return result


TELEMETRY = "rover_telemetry,source=aggregator"
DEPTH = "rover_cam_telemetry,camera_id=d435i,source=aggregator"
TRACKING = "rover_cam_telemetry,camera_id=t265,source=aggregator"


def test_readiness_state_and_ready_to_arm_are_written():
    line = written(samples.check_battery_dark())[TELEMETRY]
    assert 'readiness_state="CHECK"' in line
    assert "ready_to_arm=false" in line

    line = written(samples.ready())[TELEMETRY]
    assert 'readiness_state="READY"' in line
    assert "ready_to_arm=true" in line


def test_brightness_is_written_for_the_camera_that_measures_it():
    lines = written(samples.check_battery_dark())
    assert "cam_brightness=0.25" in lines[DEPTH]
    assert "cam_brightness" not in lines[TRACKING]  # -1: not measured


def test_a_black_image_is_a_measurement():
    health = samples.check_battery_dark()
    health.cameras[0].brightness = 0.0
    assert "cam_brightness=0" in written(health)[DEPTH]


def test_older_rover_software_writes_the_fields_it_always_did():
    lines = written(samples.legacy_ready())
    assert "readiness_state" not in lines[TELEMETRY]
    assert "ready_to_arm" not in lines[TELEMETRY]
    assert "cam_brightness" not in lines[DEPTH]
    assert "network_" not in lines[TELEMETRY]
    assert "px4_connected=true" in lines[TELEMETRY]
    assert 'overall_health="OK"' in lines[TELEMETRY]
    assert "cam_stream_fps=30" in lines[DEPTH]


def test_network_state_and_joined_devices_are_written():
    line = written(samples.network_rover())[TELEMETRY]
    assert 'network_active="rover"' in line
    assert "network_clients=1i" in line

    # No device joined is a value too, as long as the rover reports its network.
    line = written(samples.network_home())[TELEMETRY]
    assert 'network_active="home"' in line
    assert "network_clients=0i" in line


def test_no_network_fields_while_the_rover_reports_no_network():
    for health in (samples.ready(), samples.network_empty()):
        assert "network_" not in written(health)[TELEMETRY]
