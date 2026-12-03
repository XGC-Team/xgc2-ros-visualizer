"""Compare live and replay marker bytes for two independently changing layers."""
import io
import subprocess
import sys

from probe_support import Probe, instance, require, wait


def wire(message):
    buf = io.BytesIO()
    message.serialize(buf)
    return buf.getvalue()


def main(server, converter):
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from rosgraph_msgs.msg import Clock
    from visualization_msgs.msg import Marker, MarkerArray

    probe = Probe(server)
    subscriptions = []
    try:
        probe.start_master()
        probe.start_server(world_clock='wall')
        rospy.init_node('fig11_replay_probe', anonymous=True, disable_signals=True)
        live = ['/live/a', '/live/b']
        replay = ['/replay/a', '/replay/b']
        probe.rpc('PUT', '/v1/instances/fig11', instance(relays=[
            dict(source=topic, topic='/xgc/display' + topic, messageType='nav_msgs/Path',
                 role='prediction', displayStyle='tro-fig11') for topic in live]))
        child = subprocess.Popen([converter, '--ros', *replay], stdout=probe.logfile,
                                 stderr=probe.logfile, start_new_session=True)
        probe.processes.append(child)
        received = {topic: {} for topic in live + replay}
        pubs = {topic: rospy.Publisher(topic, Path, queue_size=1) for topic in received}

        def collect(message, topic):
            received[topic][message.markers[0].header.stamp.to_nsec()] = message

        for topic in received:
            subscriptions.append(rospy.Subscriber('/xgc/display' + topic, MarkerArray,
                                                   collect, callback_args=topic, queue_size=10))
        clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        wait(lambda: all(p.get_num_connections() for p in pubs.values()), 'missing live or replay input')
        wait(lambda: all(s.get_num_connections() for s in subscriptions), 'missing marker publisher')
        wait(lambda: clock.get_num_connections(), 'missing replay clock subscription')
        clock.publish(Clock(clock=rospy.Time(100)))

        def path_at(stamp, distance):
            path = Path()
            path.header.frame_id = 'world'
            path.header.stamp = rospy.Time(stamp)
            for x in (0.0, distance):
                pose = PoseStamped()
                pose.pose.position.x = x
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            return path

        def compare(layer, stamp, distance, expected):
            path = path_at(stamp, distance)
            topics = live[layer], replay[layer]
            for topic in topics:
                pubs[topic].publish(path)
            key = path.header.stamp.to_nsec()
            wait(lambda: all(key in received[t] for t in topics), 'missing parity sample at ' + str(stamp))
            first, second = (received[t][key] for t in topics)
            require(first.markers[0].action == expected, 'unexpected live Schmitt transition')
            require(wire(first) == wire(second), 'live/replay marker bytes differ at ' + str(stamp))

        compare(0, 20, 0.060, Marker.ADD)
        compare(1, 21, 0.045, Marker.DELETE)
        compare(0, 22, 0.045, Marker.ADD)
        compare(1, 23, 0.065, Marker.ADD)
        compare(0, 24, 0.030, Marker.ADD)
        compare(1, 25, 0.029, Marker.DELETE)
        compare(1, 26, 0.045, Marker.DELETE)
        clock.publish(Clock(clock=rospy.Time(10)))
        wait(lambda: all(rospy.Time(10).to_nsec() in received[t] for t in replay), 'rewind did not retract both layers')
        for topic in replay:
            require(all(m.action == Marker.DELETE for m in received[topic][rospy.Time(10).to_nsec()].markers),
                    'rewind retained future markers')
        # The first sample in the new replay interval lies in the dead band.
        path = path_at(11, 0.045)
        pubs[replay[0]].publish(path)
        key = path.header.stamp.to_nsec()
        wait(lambda: key in received[replay[0]], 'missing first post-rewind frame')
        require(received[replay[0]][key].markers[0].action == Marker.DELETE, 'rewind retained future line state')
    finally:
        for sub in subscriptions:
            sub.unregister()
        probe.close()


if __name__ == '__main__':
    main(*sys.argv[1:])
