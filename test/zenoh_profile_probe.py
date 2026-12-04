#!/usr/bin/env python3
"""Private loopback: actual ROS visualizer, shared Zenoh router, profile switch and demand."""
import io
import os
import socket
import subprocess
import sys
import time

from probe_support import Probe, instance, require, robot, scout, wait


def wire(msg):
    data = io.BytesIO()
    msg.serialize(data)
    return data.getvalue().hex()


def main(binary, peer_binary):
    probe = Probe(binary, prefix='xgc2-zenoh-profile-')
    peer = None
    peer2 = None
    router = None
    try:
        probe.start_master()
        import rospy
        from foxglove_msgs.msg import SceneUpdate
        from geometry_msgs.msg import PoseStamped, TwistStamped, Twist
        from foxglove_msgs.msg import SceneUpdate
        from mavros_msgs.msg import State, ExtendedState
        from nav_msgs.msg import Path
        from tf2_msgs.msg import TFMessage
        rospy.init_node('zenoh_visualizer_probe', anonymous=True, disable_signals=True)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind(('127.0.0.1', 0))
            port = s.getsockname()[1]
        endpoint = 'udp/127.0.0.1:' + str(port)
        router = subprocess.Popen([peer_binary, '--router', str(port)], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=probe.logfile, text=True, bufsize=1)
        require(router.stdout.readline().strip() == 'READY', 'isolated SDK router failed to start')
        keys = ['run/uav1/pose', 'run/uav1/ar', 'run/uav1/state', 'run/uav1/extended', 'run/uav1/prediction', 'run/ugv1/pose', 'run/ugv1/twist', 'run/ugv1/cmd_vel']
        physical_pose_index = len(keys)
        keys.append('xgc2/localization/vrpn/v1/706879736963616c/7561763134/0/pose')
        probe.start_server(world_clock='wall')
        item = robot('uav1')
        sources = {name: dict(connect=endpoint, key=keys[index]) for index, name in enumerate(('pose', 'arPose', 'state', 'extendedState'))}
        overrides = {'uav1': dict(state=dict(sources=sources, worldOffset=[1, 2, 3]))}
        item2 = robot('uav2')
        overrides['uav2'] = dict(state=dict(sources=dict(pose=dict(connect=endpoint, key='run/uav2/pose'))))
        ground = scout('ugv1')
        overrides['ugv1'] = dict(state=dict(sources={name: dict(connect=endpoint, key=keys[index]) for name, index in [('pose', 5), ('twist', 6), ('cmdVel', 7)]}))
        relay = dict(source='/uav1/alg/prediction', topic='/xgc/display/uav1/alg/prediction', messageType='nav_msgs/Path',
                     role='prediction')
        relay_sources = {'/uav1/alg/prediction': dict(connect=endpoint, key=keys[4])}
        paths, paths2, ar_paths, predictions, rotor, wheel, bodies = [], [], [], [], [], [], []
        def collect_tf(message):
            for transform in message.transforms:
                if 'uav1/' in transform.child_frame_id and 'rotor' in transform.child_frame_id:
                    rotor.append(transform.transform.rotation.z)
                if 'ugv1/' in transform.child_frame_id and 'front_left_wheel_link' in transform.child_frame_id:
                    wheel.append(transform.transform.rotation.z)
                if transform.child_frame_id == 'xgc/robots/uav1/base_link':
                    bodies.append((transform.transform.translation.x, transform.header.stamp.to_nsec()))
        probe.rpc('PUT', '/v1/instances/zenoh', instance([item, item2, ground], [relay], settings=dict(robotProfiles=overrides, displayRelaySources=relay_sources)))
        peer = subprocess.Popen([peer_binary, str(port)] + keys, stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE, stderr=probe.logfile, text=True, bufsize=1)
        require(peer.stdout.readline().strip() == 'READY', 'Zenoh peer failed to start')
        peer2 = subprocess.Popen([peer_binary, str(port), 'run/uav2/pose'], stdin=subprocess.PIPE,
                                 stdout=subprocess.PIPE, stderr=probe.logfile, text=True, bufsize=1)
        require(peer2.stdout.readline().strip() == 'READY', 'second Zenoh peer failed to start')
        def command2(cmd):
            peer2.stdin.write(cmd + '\n'); peer2.stdin.flush()
            return peer2.stdout.readline().strip()

        def command(cmd):
            peer.stdin.write(cmd + '\n'); peer.stdin.flush()
            line = peer.stdout.readline().strip()
            require(bool(line), 'Zenoh peer closed')
            return line
        def matched(index):
            return command('status ' + str(index)) == 'STATUS 0 1'
        def put(index, payload):
            require(command('put %d %s' % (index, payload)) == 'PUT 0', 'Zenoh put failed')
        time.sleep(.3)
        for index in range(len(keys)):
            require(not matched(index), 'remote input subscribed without a display consumer')
        # A shared TF consumer indicates 3D demand. AR has explicit scene,
        # height and per-robot path outputs; none of its inputs should start here.
        raw_ar = rospy.Publisher('/raw/uav2', PoseStamped, queue_size=1)
        def expect_sources(wanted, other_pose, local_ar, description):
            def ready():
                return ({i for i in range(8) if matched(i)} == wanted and
                        (command2('status 0') == 'STATUS 0 1') == other_pose and
                        bool(raw_ar.get_num_connections()) == local_ar)
            wait(ready, description, 8)

        view = rospy.Subscriber('/xgc/tf', TFMessage, collect_tf, queue_size=1)
        three_d = {0, 2, 3, 5, 6, 7}
        expect_sources(three_d, True, False, '3D-only view requested AR or missed a 3D source')
        ar_scene = rospy.Subscriber('/xgc/scene_ar', SceneUpdate, lambda message: None, queue_size=1)
        expect_sources(three_d | {1}, True, True, 'combined views did not request both input sets')
        view.unregister()
        expect_sources({1, 5}, False, True, 'AR labels need only aerial AR pose and ground pose')
        ar_height = rospy.Subscriber('/xgc/uav_height_projection_ar', SceneUpdate, lambda message: None, queue_size=1)
        wait(lambda: ar_height.get_num_connections(), 'AR height output unavailable')
        ar_scene.unregister()
        expect_sources({1}, False, True, 'AR height retained ground pose or released AR input')
        view = rospy.Subscriber('/xgc/scene', SceneUpdate, lambda message: None, queue_size=1)
        expect_sources(three_d | {1}, True, True, '3D reconnect lost the active AR view')
        ar_height.unregister()
        expect_sources(three_d, True, False, 'closing AR retained an AR source for a 3D view')
        view.unregister()
        expect_sources(set(), False, False, 'last viewer did not release all observation keys')
        raw_ar.unregister()
        path_sub = rospy.Subscriber('/uav1/path', Path, paths.append, queue_size=10)
        wait(lambda: matched(0), 'member pose was not subscribed for its path', 8)
        require(not any(matched(index) for index in (1, 2, 3)), 'one path subscribed unused member inputs')
        require(not any(matched(index) for index in (5, 6, 7)), 'one robot path subscribed another robot')
        require(command2('status 0') == 'STATUS 0 0', 'one robot path subscribed the second sender')
        ar_sub = rospy.Subscriber('/uav1/ar_path', Path, ar_paths.append, queue_size=10)
        path2_sub = rospy.Subscriber('/uav2/path', Path, paths2.append, queue_size=10)
        tf_sub = rospy.Subscriber('/xgc/tf', TFMessage, collect_tf, queue_size=10)
        for index in (1, 2, 3, 5, 6, 7):
            wait(lambda index=index: matched(index), 'scene source not subscribed', 8)
        wait(lambda: command2('status 0') == 'STATUS 0 1', 'second sender not connected to shared router', 8)
        require(not matched(4), 'prediction subscribed without a display consumer')
        local = rospy.Publisher('/uav1/mavros/local_position/pose', PoseStamped, queue_size=1)
        local_pose = PoseStamped(); local_pose.header.frame_id = 'map'; local_pose.pose.position.x = 19; local_pose.pose.orientation.w = 1
        for _ in range(5):
            local_pose.header.stamp = rospy.Time.now(); local.publish(local_pose); time.sleep(.03)
        require(not any(message.poses for message in paths), 'silent remote input fell back to local ROS')
        pred_sub = rospy.Subscriber('/xgc/display/uav1/alg/prediction', Path, predictions.append, queue_size=10)
        wait(lambda: matched(4), 'prediction input not enabled by consumer', 8)
        pose = PoseStamped(); pose.header.frame_id = 'map'; pose.pose.position.x = 4; pose.pose.orientation.w = 1
        ar = PoseStamped(); ar.header.frame_id = 'world'; ar.pose.position.x = 7; ar.pose.orientation.w = 1
        state = State(); state.armed = True
        extended = ExtendedState(); extended.landed_state = 2
        prediction = Path(); prediction.header.frame_id = 'world'; prediction.poses.append(ar)
        ground_pose = PoseStamped(); ground_pose.header.frame_id = 'world'; ground_pose.pose.orientation.w = 1
        twist = TwistStamped(); twist.header.frame_id = 'world'; twist.twist.linear.x = 0.5
        command_vel = Twist(); command_vel.linear.x = 0.5
        for _ in range(35):
            pose.header.stamp = ar.header.stamp = rospy.Time.now()
            ground_pose.header.stamp = twist.header.stamp = rospy.Time.now()
            put(0, wire(pose)); put(1, wire(ar)); put(2, wire(state)); put(3, wire(extended)); put(4, wire(prediction))
            put(5, wire(ground_pose)); put(6, wire(twist)); put(7, wire(command_vel))
            require(command2('put 0 '+wire(pose)) == 'PUT 0', 'second sender put failed')
            if paths and paths[-1].poses and paths2 and paths2[-1].poses and ar_paths and ar_paths[-1].poses and predictions and len(set(round(v, 4) for v in rotor)) >= 2 and len(set(round(v, 4) for v in wheel)) >= 2:
                break
            time.sleep(.05)
        require(paths and paths[-1].poses and abs(paths[-1].poses[-1].pose.position.x-4)<1e-6, 'remote pose not consumed')
        require(paths2 and paths2[-1].poses, 'second remote pose not consumed')
        require(ar_paths and ar_paths[-1].poses and abs(ar_paths[-1].poses[-1].pose.position.x-8)<1e-6, 'AR offset was not applied exactly once')
        require(predictions and predictions[-1].header.frame_id == 'world', 'remote Path not displayed')
        require(len(set(round(v, 4) for v in rotor)) >= 2, 'remote armed state did not animate rotors')
        require(len(set(round(v, 4) for v in wheel)) >= 2, 'remote ground twist did not animate wheels')
        # A received pose remains visible with an unset or repeated source
        # stamp. Distinct payloads at the same stamp must update the body TF.
        pose.header.stamp = rospy.Time()
        for position in (12, 13):
            pose.pose.position.x = position
            for _ in range(30):
                put(0, wire(pose))
                time.sleep(.05)
                if any(abs(x-position)<1e-6 and stamp == 0 for x, stamp in bodies): break
            require(any(abs(x-position)<1e-6 and stamp == 0 for x, stamp in bodies),
                    'zero/repeated timestamp hid a received body pose')
        peer2.stdin.close(); require(peer2.wait(timeout=5) == 0, 'second sender failed to stop')
        peer2 = subprocess.Popen([peer_binary, str(port), 'run/uav2/pose'], stdin=subprocess.PIPE,
                                 stdout=subprocess.PIPE, stderr=probe.logfile, text=True, bufsize=1)
        require(peer2.stdout.readline().strip() == 'READY', 'second sender failed to restart')
        wait(lambda: command2('status 0') == 'STATUS 0 1', 'restarted sender failed to reconnect', 8)
        pose.pose.position.x = 9
        for _ in range(30):
            pose.header.stamp = rospy.Time.now()
            require(command2('put 0 '+wire(pose)) == 'PUT 0', 'restarted sender put failed')
            time.sleep(.05)
            if paths2 and paths2[-1].poses and abs(paths2[-1].poses[-1].pose.position.x-9)<1e-6: break
        require(paths2 and paths2[-1].poses and abs(paths2[-1].poses[-1].pose.position.x-9)<1e-6, 'restarted sender did not resume data')
        _, subscribers = probe.registry()
        require('/uav1/mavros/local_position/pose' not in subscribers and '/raw/uav1' not in subscribers and
                '/uav1/alg/prediction' not in subscribers, 'remote input unexpectedly republished/subscribed via ROS')
        # Short payload cannot replace the most recent valid pose or crash the server.
        for _ in range(5): put(0, '0102')
        require(probe.server.poll() is None, 'malformed payload stopped server')
        pred_sub.unregister()
        wait(lambda: not matched(4), 'prediction key survives last consumer', 8)
        pred_sub = rospy.Subscriber('/xgc/display/uav1/alg/prediction', Path, predictions.append, queue_size=10)
        wait(lambda: matched(4), 'prediction failed to resume after consumer reconnect', 8)
        pred_sub.unregister()
        wait(lambda: not matched(4), 'prediction key survived repeated consumer disconnect', 8)
        # Switching just this profile back to ROS retracts all four Zenoh keys.
        overrides.pop('uav1')
        probe.rpc('PUT', '/v1/instances/zenoh', instance([item, item2, ground], [relay], settings=dict(robotProfiles=overrides, displayRelaySources=relay_sources)))
        for index in range(4):
            wait(lambda index=index: not matched(index), 'profile replacement retained Zenoh subscription', 8)
        wait(lambda: '/uav1/mavros/local_position/pose' in probe.registry()[1], 'local ROS input was not restored')
        for _ in range(30):
            local_pose.header.stamp = rospy.Time.now(); local.publish(local_pose); time.sleep(.05)
            if paths and paths[-1].poses and abs(paths[-1].poses[-1].pose.position.x-19)<1e-6: break
        require(paths and paths[-1].poses and abs(paths[-1].poses[-1].pose.position.x-19)<1e-6, 'local ROS did not resume after profile switch')
        path_sub.unregister(); path2_sub.unregister(); ar_sub.unregister(); tf_sub.unregister(); local.unregister()
        for index in (5, 6, 7):
            wait(lambda index=index: not matched(index), 'ground input survives last display consumer', 8)
        wait(lambda: command2('status 0') == 'STATUS 0 0', 'second input survives last display consumer', 8)
        probe.rpc('DELETE', '/v1/instances/zenoh')

        # A physical Session starts AR directly from the station's generated
        # VRPN Pose wire. The rigid body and the displayed slot differ.
        physical = instance([robot('uav6')])
        physical['context'].update(runMode='physical', zenoh={'endpoint': endpoint})
        physical['context']['robots'][0]['profile']['parameters'].update(
            localization_source='physical', mocap_rigid_body='uav14', mocap_sensor='0')
        physical['settings']['robotProfiles'] = {'uav6': {'state': {'sources': {
            'arPose': {'connect': endpoint, 'key': 'obsolete/uav6/measurement'},
        }}}}
        # protoc Pose with (7, 0.25, 0.5), identity orientation, unspecified clock.
        raw_pose = '0a09090700000000000000121b090000000000001c4011000000000000d03f19000000000000e03f1a0921000000000000f03f'
        for run in ('physical-first', 'physical-reopened'):
            route = '/v1/instances/' + run
            probe.rpc('PUT', route, physical)
            require(not matched(physical_pose_index), 'physical AR subscribed without demand')
            physical_paths, labels = [], []
            physical_sub = rospy.Subscriber('/uav6/ar_path', Path, physical_paths.append, queue_size=1)
            label_sub = rospy.Subscriber('/xgc/scene_ar', SceneUpdate, labels.append, queue_size=1)
            wait(lambda: matched(physical_pose_index), 'physical AR did not subscribe to the frozen body', 8)
            for _ in range(25):
                put(physical_pose_index, raw_pose)
                time.sleep(.04)
                if any(path.poses for path in physical_paths) and any(
                    text.text == 'UAV 6' for scene in labels for entity in scene.entities for text in entity.texts
                ):
                    break
            points = [point for path in physical_paths for point in path.poses]
            require(points, 'physical AR did not publish a path from VRPN')
            position = points[-1].pose.position
            require((position.x, position.y, position.z) == (8, 2.25, 3.5),
                    'physical AR world offset was not applied once')
            require(points[-1].header.stamp.secs > 0, 'unsynchronized source did not use the station display clock')
            require(any(text.text == 'UAV 6' for scene in labels for entity in scene.entities for text in entity.texts),
                    'physical AR did not publish a label for the slot')
            require('/uav6/pose' not in probe.registry()[1], 'physical AR subscribed through local ROS')
            physical_sub.unregister()
            label_sub.unregister()
            probe.rpc('DELETE', route)
            wait(lambda: not matched(physical_pose_index), 'physical AR retained a closed Session subscription', 8)

        require(probe.stop() == 0, 'server Stop failed')
    except Exception:
        print('PRIVATE PROCESS LOG:\n' + probe.log_tail(), file=sys.stderr)
        raise
    finally:
        for process in (peer, peer2, router):
            if process is not None:
                process.stdin.close()
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired: process.kill(); process.wait()
        probe.close()


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
