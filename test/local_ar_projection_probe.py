#!/usr/bin/env python3
"""Offline raw VRPN Pose -> installed adapter SDK -> canonical ROS pose -> AR history.

Usage in a Noetic SDK environment: python3 local_ar_projection_probe.py NODE VRPN_PROTO_ROOT
"""
import collections
import json
import math
from pathlib import Path
import shlex
import signal
import time
import socket
import subprocess
import sys

from probe_support import Probe, frozen_robot, instance, require, robot, wait


def build_peer(directory):
    package = subprocess.check_output(['rospack', 'find', 'xgc_ros1_adapter_common'], text=True).strip()
    sdk = Path(package).parents[1]
    ros = shlex.split(subprocess.check_output(['pkg-config', '--cflags', '--libs', 'roscpp'], text=True))
    binary = str(Path(directory) / 'local_ar_projection_peer')
    subprocess.run(['c++', '-std=c++17', str(Path(__file__).with_name('local_ar_projection_peer.cpp')),
                    '-I' + str(sdk / 'include/xgc_ros1_adapter_common/proto'),
                    '-L' + str(sdk / 'lib'), '-lxgc2_robot_server_ros1', '-lxgc2_robot_server',
                    *ros, '-o', binary], check=True)
    return binary


def pose_payload(proto_root, nanos):
    sample = (f'report_time {{ nanoseconds: {nanos} clock_domain: CLOCK_DOMAIN_UNIX }} '
              'position_m { x: 2 y: 4 z: 3 } '
              'orientation_xyzw { z: 0.7071067811865476 w: 0.7071067811865476 }')
    return subprocess.check_output(['protoc', '-I' + str(proto_root), '-I/usr/share/xgc2-protobuf/proto',
                                    '--encode=xgc2.vrpn_zenoh.v1.Pose', 'xgc2/vrpn_zenoh/v1/tracker.proto'],
                                   input=sample.encode())


def check_pose(point, stamp):
    require(point.header.stamp == stamp, 'source report time changed')
    require(point.header.frame_id == 'world', 'projected pose is outside world frame')
    p, q = point.pose.position, point.pose.orientation
    # Rz(90) rotates the marker lever arm (1, .5, -.25) to (-.5, 1, -.25).
    # Position includes the (1, 2, 3) world offset exactly once.
    actual = (p.x, p.y, p.z)
    require(all(abs(a-b) < 1e-8 for a, b in zip(actual, (2.5, 7.0, 5.75))),
            'wrong translation or repeated world offset: ' + repr(actual))
    # Rz(90) * Rx(90) in XYZW is (.5, .5, .5, .5), up to quaternion sign.
    sign = math.copysign(1, q.w)
    require(all(abs(sign*v - .5) < 1e-8 for v in (q.x, q.y, q.z, q.w)),
            'marker/body rotations did not compose in order')


def main(node, proto_root):
    import zenoh
    probe = Probe(node, prefix='local-ar-')
    try:
        peer = build_peer(probe.work)
        probe.start_master()
        canonical = '/station/projected_alias'
        projected = '/station/bound_projector'
        raw_tracker = '/raw_tracker/body/pose'
        probe.start_server(world_clock='wall', arguments=[projected + ':=' + canonical, raw_tracker + ':=' + canonical])
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path as RosPath
        from foxglove_msgs.msg import SceneUpdate
        rospy.init_node('local_ar_projection_probe', anonymous=True, disable_signals=True)
        with socket.socket() as sock:
            sock.bind(('localhost', 0))
            endpoint = 'tcp/localhost:' + str(sock.getsockname()[1])
        config = zenoh.Config()
        for field, value in [('mode', 'peer'), ('listen/endpoints', [endpoint]),
                             ('scouting/multicast/enabled', False), ('scouting/gossip/enabled', False)]:
            config.insert_json5(field, json.dumps(value))
        row = robot('uav1')
        config_body = instance([row])
        frozen = frozen_robot(row, source='physical', profile_id='px4.mocap-rotor.ros1.v1', localization=projected)
        frozen['profile']['parameters'].update(zenoh_endpoint=endpoint, localization_source='station')
        config_body['context'].update(runMode='physical', robots=[frozen], localizationOffset=dict(x=1, y=2, z=3))
        config_body['settings']['robotProfiles'] = {'uav1': {'state': {
            'sources': {'arPose': {'connect': 'udp/localhost:17447', 'key': 'old/ar'}},
            'arPoseTopic': '/old/raw/pose', 'worldOffset': [1, 2, 3]}}}
        probe.rpc('PUT', '/v1/instances/local_ar', config_body)
        points, paths = collections.deque(maxlen=2), collections.deque(maxlen=2)
        pose_sub = rospy.Subscriber(canonical, PoseStamped, points.append, queue_size=1)
        labels, heights = [], []
        def view():
            return [rospy.Subscriber('/uav1/ar_path', RosPath, paths.append, queue_size=1),
                    rospy.Subscriber('/xgc/scene_ar', SceneUpdate, labels.append, queue_size=10),
                    rospy.Subscriber('/xgc/uav_height_projection_ar', SceneUpdate, heights.append, queue_size=10)]
        def populated():
            return paths and paths[-1].poses and labels and labels[-1].entities and heights and heights[-1].entities
        viewers = view()
        with zenoh.open(config) as session:
            proc = subprocess.Popen([peer, endpoint, '/station/projected_pose:=' + canonical], stdout=probe.logfile, stderr=probe.logfile,
                                    start_new_session=True)
            probe.processes.append(proc)
            key = 'xgc2/localization/vrpn/v1/{}/{}/2/pose'.format(b'station'.hex(), b'marker7'.hex())
            pub = session.declare_publisher(key, encoding=zenoh.Encoding('application/x-protobuf'),
                                            reliability=zenoh.Reliability.BEST_EFFORT,
                                            priority=zenoh.Priority.DATA_HIGH,
                                            congestion_control=zenoh.CongestionControl.DROP)
            wait(lambda: proc.poll() is not None or pub.matching_status.matching, 'SDK pose subscriber unavailable')
            require(proc.poll() is None, 'SDK projector exited during setup')
            # Wait for the visualizer's AR path demand to attach its local input.
            wait(lambda: canonical in probe.registry()[1] and pose_sub.get_num_connections() > 0,
                 'declared station-local AR input was not attached')
            stamp = rospy.Time.now()
            raw = pose_payload(proto_root, stamp.to_nsec())
            def received():
                pub.put(raw)
                return points and populated()
            wait(received, 'projected AR history did not arrive', seconds=5)
            check_pose(points[-1], stamp)
            require(paths[-1].header.frame_id == 'world' and paths[-1].header.stamp == stamp,
                    'AR path lost its frame or report time')
            check_pose(paths[-1].poses[-1], stamp)
            # Release and reconnect within poseTimeout while the real projector is silent.
            for sub in viewers: sub.unregister()
            wait(lambda: canonical not in probe.registry()[1], 'last AR subscriber did not retract its source')
            paths.clear(); labels.clear(); heights.clear()
            viewers = view()
            wait(lambda: paths and labels and heights, 'reopened AR outputs did not provide empty snapshots')
            require(not any(m.entities for m in labels + heights) and not any(m.poses for m in paths),
                    'reopened AR delivered data from the retired lease')
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=5)
        pose_sub.unregister()

        # One controlled source replaces the SDK peer, to exercise invalid and latched wire input.
        source = rospy.Publisher(canonical, PoseStamped, queue_size=1, latch=True)
        wait(lambda: source.get_num_connections() == 1, 'replacement source did not match one local AR lease')
        def send(frame, stamp):
            msg = PoseStamped()
            msg.header.stamp = stamp; msg.header.frame_id = frame
            msg.pose.orientation.w = 1.; msg.pose.position.z = 8.
            source.publish(msg)
        for frame, stamp in [('body', rospy.Time.now()), ('world', rospy.Time(0)),
                             ('world', rospy.Time.now() + rospy.Duration(60.)),
                             ('world', rospy.Time.now() - rospy.Duration(60.))]:
            send(frame, stamp)
            time.sleep(.10)
        require(not any(m.entities for m in labels + heights) and not any(m.poses for m in paths),
                'invalid AR frame/clock changed the displayed scene')
        send('world', rospy.Time.now())
        wait(populated, 'fresh world sample did not restore all AR outputs')
        wait(lambda: not paths[-1].poses and bool(labels[-1].deletions) and bool(heights[-1].deletions),
             'silent source did not expire path, identity and height', seconds=4)
        send('world', rospy.Time.now())
        wait(populated, 'second valid sample did not recover')
        for sub in viewers: sub.unregister()
        wait(lambda: source.get_num_connections() == 0, 'AR source still had a viewer')
        paths.clear(); labels.clear(); heights.clear()
        viewers = view()
        wait(lambda: source.get_num_connections() == 1 and paths and labels and heights,
             'AR source did not reconnect')
        time.sleep(.16)
        require(not any(m.entities for m in labels + heights) and not any(m.poses for m in paths),
                'upstream latched AR sample reappeared in a later lease')
        for sub in viewers: sub.unregister()
        member_route = '/v1/instances/local_ar/robots/uav1'
        accepted = probe.rpc('GET', member_route)['profile']
        unbound = json.loads(json.dumps(accepted))
        unbound['model']['scene'] = 'uav2'
        unbound['state']['arPoseTopic'] = canonical
        unbound['state']['worldOffset'] = [1, 2, 3]
        unbound_route = '/v1/instances/local_ar/robots/uav2'
        for offset in ([0, 0, 0], [1, 2, 3]):
            unbound['state']['worldOffset'] = offset
            refusal = probe.rpc('PUT', unbound_route, dict(profile=unbound), expected=400)
            require('frozen source binding' in str(refusal), 'unbound slot acquired the first projector')
        probe.rpc('GET', unbound_route, expected=404)
        unbound['state']['arPoseTopic'] = unbound['path']['arTopic'] = ''
        probe.rpc('PUT', unbound_route, dict(profile=unbound))
        ground_route = '/v1/instances/local_ar/robots/ground2'
        ground = dict(model=dict(kind='scout', scene='ground2', description=dict(
            package='scout_description', file='urdf/scout_visual.urdf')), state=dict(poseTopic=canonical))
        probe.rpc('PUT', ground_route, dict(profile=ground))
        paths.clear(); labels.clear(); heights.clear()
        viewers = view()
        ordinary = []
        viewers.append(rospy.Subscriber('/xgc/scene', SceneUpdate, ordinary.append, queue_size=10))
        slot2_paths = []
        viewers.append(rospy.Subscriber('/uav2/ar_path', RosPath, slot2_paths.append, queue_size=1))
        def slot1_visible():
            send('world', rospy.Time.now())
            return populated() and any('ground2' in entity.id for m in ordinary for entity in m.entities)
        wait(slot1_visible, 'bound slot did not display its fresh source')
        require('/uav2/ar_path' not in probe.registry()[0] and not slot2_paths and
                all('uav2' not in entity.id and 'ground2' not in entity.id
                    for msg in labels + heights for entity in msg.entities),
                'slot 2 displayed a physical measurement from slot 1')
        for sub in viewers: sub.unregister()
        source.unregister()
        probe.rpc('DELETE', ground_route)
        probe.rpc('DELETE', unbound_route)
        edited = json.loads(json.dumps(accepted)); edited['state']['worldOffset'] = [1, 2, 3]
        probe.rpc('PUT', member_route, dict(profile=edited), expected=400)
        probe.rpc('DELETE', member_route)
        probe.rpc('PUT', member_route, dict(profile=edited), expected=400)
        probe.rpc('PUT', member_route, dict(profile=accepted))
        hybrid = json.loads(json.dumps(config_body))
        hybrid['context']['runMode'] = 'hybrid'
        hybrid['robots'][0]['hybridSource'] = 'physical'
        sim = robot('uav2')
        hybrid['robots'].append(sim)
        hybrid['context']['robots'].append(frozen_robot(sim, localization='/sim/pose2'))
        probe.rpc('PUT', '/v1/instances/local_ar', hybrid)
        simulated = probe.rpc('GET', unbound_route)['profile']
        probe.rpc('DELETE', unbound_route)
        simulated['state']['arPoseTopic'] = canonical
        probe.rpc('PUT', unbound_route, dict(profile=simulated), expected=400)
        probe.rpc('GET', unbound_route, expected=404)
        raw_body = json.loads(json.dumps(config_body))
        raw_body['settings'] = {}
        raw_body['context']['robots'][0]['profile']['parameters'] = dict(
            localization_pose_topic=raw_tracker, mocap_source_root='/raw_tracker', mocap_rigid_body='body')
        refusal = probe.rpc('PUT', '/v1/instances/local_ar', raw_body, expected=400)
        require('unremapped' in str(refusal), 'ambiguous raw-to-projected remap was not refused')
        require(probe.stop() == 0, 'visualizer shutdown failed')
        print('PASS: native VRPN Pose -> station SDK projection -> canonical ROS pose -> AR path')
    finally:
        probe.close()


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], Path(sys.argv[2]).resolve())
