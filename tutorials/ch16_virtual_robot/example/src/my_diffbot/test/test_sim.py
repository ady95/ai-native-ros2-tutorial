"""Headless simulation test: launches sim.launch.py, checks topic rates and the drive contract.

ROS_DOMAIN_ID / GZ_PARTITION / GZ_IP are inherited from the environment, never set here.
Do not run it while another my_diffbot simulation is running on the same domain/partition.
"""
import os
import signal
import subprocess
import sys
import time

import pytest
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_check  # noqa: E402


@pytest.fixture(scope='module')
def sim():
    log_path = os.path.join(os.getcwd(), 'sim_launch.log')
    with open(log_path, 'w') as log:
        proc = subprocess.Popen(['ros2', 'launch', 'my_diffbot', 'sim.launch.py'],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield proc
        finally:
            for sig, wait in ((signal.SIGINT, 15), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    break
                end = time.monotonic() + wait
                while time.monotonic() < end and proc.poll() is None:
                    time.sleep(0.2)
                if proc.poll() is not None:
                    break
            # reap anything left in the group (gz server children outlive the launch parent)
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


@pytest.fixture(scope='module')
def checker(sim):
    rclpy.init()
    node = sim_check.Checker()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_topics_rates_frames_and_tf(checker):
    fails = sim_check.check_topics(checker)
    assert not fails, '\n'.join(fails)


def test_drive_forward_contract(checker):
    fails = sim_check.check_drive(checker)
    assert not fails, '\n'.join(fails)
