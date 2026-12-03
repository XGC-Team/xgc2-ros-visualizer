"""Retire a displayed member while its native open is blocked in another thread."""
import os
from pathlib import Path
import sys

from probe_support import Probe, instance, require, robot, wait


def main(node, hook):
    probe = Probe(node, prefix='member-retire-')
    pipe = Path(probe.work) / 'open'
    entered = Path(str(pipe) + '.entered')
    os.mkfifo(pipe)
    barrier = os.open(pipe, os.O_RDWR | os.O_NONBLOCK)
    try:
        probe.start_master()
        probe.start_server(world_clock='wall', environment=dict(
            os.environ, LD_PRELOAD=hook, VIS_TEST_OPEN_PIPE=str(pipe)))
        import rospy
        from geometry_msgs.msg import PoseStamped
        from foxglove_msgs.msg import SceneUpdate
        rospy.init_node('member_retirement_probe', anonymous=True, disable_signals=True)
        pose = rospy.Publisher('/raw/uav1', PoseStamped, queue_size=1)
        messages = []
        ar_view = rospy.Subscriber('/xgc/scene_ar', SceneUpdate, messages.append, queue_size=20)
        scene_view = rospy.Subscriber('/xgc/scene', SceneUpdate, lambda _: None, queue_size=1)
        route = '/v1/instances/retire'
        member = route + '/robots/uav1'
        body = instance([robot('uav1'), robot('uav2')], settings=dict(robotProfiles=dict(
            uav1=dict(animation=dict(poseTimeout=60), state=dict(sources=dict(
                state=dict(connect='udp/localhost:17447', key='held/state')))))))
        def shown():
            message = PoseStamped()
            message.header.frame_id = 'world'
            message.header.stamp = rospy.Time.now()
            message.pose.orientation.w = 1.
            pose.publish(message)
            return any('uav1' in entity.id for update in messages for entity in update.entities)
        for count, operation in enumerate(('replace', 'delete'), 1):
            messages.clear()
            probe.rpc('PUT', route, body)
            wait(lambda: entered.exists() and entered.stat().st_size == count, 'SDK open never entered')
            wait(shown, 'member AR identity did not appear')
            old_id = next(entity.id for update in messages for entity in update.entities if 'uav1' in entity.id)
            messages.clear()
            if operation == 'replace':
                profile = probe.rpc('GET', member)['profile']
                profile['state'].pop('sources')
                probe.rpc('PUT', member, dict(profile=profile))
            else:
                probe.rpc('DELETE', member)
            probe.rpc('GET', route + '/robots/uav2')
            wait(lambda: any(d.id == old_id for update in messages for d in update.deletions),
                 'old identity survived retirement while SDK open remained blocked')
            os.write(barrier, b'1')
        ar_view.unregister()
        scene_view.unregister()
        require(probe.stop() == 0, 'visualizer shutdown failed')
    finally:
        os.write(barrier, b'1')
        probe.close()
        os.close(barrier)


if __name__ == '__main__':
    main(*sys.argv[1:])
