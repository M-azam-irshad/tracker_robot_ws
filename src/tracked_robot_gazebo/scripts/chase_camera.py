#!/usr/bin/env python3
"""Attach the Gazebo user camera once the rover appears in the GUI scene."""

import sys
import time
from threading import Event

from gz.msgs10.cameratrack_pb2 import CameraTrack
from gz.transport13 import Node


def main():
    command = CameraTrack(track_mode=CameraTrack.FOLLOW, follow_pgain=0.14, track_pgain=0.14)
    command.follow_target.name = 'tracked_robot'
    command.follow_offset.x = -1.15
    command.follow_offset.z = 0.85

    node = Node()
    publisher = node.advertise('/gui/track', CameraTrack)
    attached = Event()
    following_since = None

    def on_status(status):
        nonlocal following_since
        # An early request can briefly appear in status before the renderer
        # discovers the target is missing. Wait for stable tracking.
        if status.track_mode != command.track_mode or status.follow_target != command.follow_target:
            following_since = None
        elif following_since is None:
            following_since = time.monotonic()
        elif time.monotonic() - following_since >= 0.4:
            attached.set()

    node.subscribe(CameraTrack, '/gui/currently_tracked', on_status)
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        if publisher.has_connections():
            publisher.publish(command)
        if attached.wait(1):
            print('Gazebo chase camera attached to tracked_robot.')
            return 0
    print('Camera timed out waiting for the Gazebo GUI to follow tracked_robot.', file=sys.stderr)
    return 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
