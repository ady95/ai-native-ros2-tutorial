"""35장: Isaac Sim의 UR5e를 topic_based_ros2_control 어댑터와 잇는다 (33장 ur5e_bridge.py 변형).

Isaac Sim 컨테이너 안에서 실행한다 (run_isaac.sh가 불러 준다).
    ./python.sh /work/ur5e_topic_bridge.py --realtime --duration 600

내보내는 토픽: /clock, /isaac_joint_states
받는 토픽:     /isaac_joint_commands (sensor_msgs/JointState, 위치 명령)
33장과 달리 /joint_states는 ros2_control의 joint_state_broadcaster가 발행한다.
"""
import argparse
import math
import time

T0 = time.time()
parser = argparse.ArgumentParser()
parser.add_argument('--duration', type=float, default=0.0, help='실행 시간(초), 0이면 끝날 때까지')
parser.add_argument('--gain-scale', type=float, default=1.0,
                    help='관절 구동기 강성·감쇠 배율 (어댑터 쪽 튜닝)')
parser.add_argument('--force-scale', type=float, default=1.0, help='관절 최대힘 배율 (진단용)')
parser.add_argument('--realtime', action='store_true', help='메인 루프를 60 Hz로 묶어 실시간처럼 돌림')
args, _ = parser.parse_known_args()


def log(msg):
    print(f'[ur5e_topic_bridge {time.time() - T0:6.1f}s] {msg}', flush=True)


from isaacsim import SimulationApp  # noqa: E402  (Kit을 먼저 띄운 뒤에 나머지를 import)

app = SimulationApp({'headless': True})
log('Kit 시작 완료')

import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.usd  # noqa: E402
import usdrt.Sdf  # noqa: E402
from isaacsim.core.experimental.objects import DistantLight, GroundPlane  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from isaacsim.storage.native import get_assets_root_path  # noqa: E402
from pxr import Usd, UsdPhysics  # noqa: E402

app_utils.enable_extension('isaacsim.ros2.bridge')
app.update()

ROBOT = '/ur5e'
stage_utils.set_stage_units(meters_per_unit=1.0)
root = get_assets_root_path()
GroundPlane('/World/GroundPlane')
DistantLight('/World/Light').set_intensities(intensities=[3000])
stage_utils.add_reference_to_stage(root + '/Isaac/Robots/UniversalRobots/ur5e/ur5e.usd', ROBOT)
app.update()
# 관절을 읽고 움직이려면 에셋 안에서 ArticulationRootAPI가 붙은 프림을 가리켜야 한다.
ARTICULATION = next(
    (str(p.GetPath()) for p in Usd.PrimRange(omni.usd.get_context().get_stage().GetPrimAtPath(ROBOT))
     if p.HasAPI(UsdPhysics.ArticulationRootAPI)), ROBOT)
log(f'UR5e 에셋 로드 완료 (articulation: {ARTICULATION})')

# 1) 관절 상태 발행·관절 명령 구독·시계 발행 (moveit.py 공식 예제와 같은 구성)
og.Controller.edit(
    {'graph_path': '/ActionGraph', 'evaluator_name': 'execution'},
    {
        og.Controller.Keys.CREATE_NODES: [
            ('OnPlaybackTick', 'omni.graph.action.OnPlaybackTick'),
            ('ReadSimTime', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
            ('ReadJointState', 'isaacsim.sensors.physics.IsaacReadJointState'),
            ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
            ('PublishJointState', 'isaacsim.ros2.bridge.ROS2PublishJointState'),
            ('SubscribeJointState', 'isaacsim.ros2.bridge.ROS2SubscribeJointState'),
            ('ArticulationController', 'isaacsim.core.nodes.IsaacArticulationController'),
            ('PublishClock', 'isaacsim.ros2.bridge.ROS2PublishClock'),
        ],
        og.Controller.Keys.CONNECT: [
            ('OnPlaybackTick.outputs:tick', 'ReadJointState.inputs:execIn'),
            ('ReadJointState.outputs:execOut', 'PublishJointState.inputs:execIn'),
            ('ReadJointState.outputs:jointNames', 'PublishJointState.inputs:jointNames'),
            ('ReadJointState.outputs:jointPositions', 'PublishJointState.inputs:jointPositions'),
            ('ReadJointState.outputs:jointVelocities', 'PublishJointState.inputs:jointVelocities'),
            ('ReadJointState.outputs:jointEfforts', 'PublishJointState.inputs:jointEfforts'),
            ('ReadJointState.outputs:jointDofTypes', 'PublishJointState.inputs:jointDofTypes'),
            ('ReadJointState.outputs:stageMetersPerUnit', 'PublishJointState.inputs:stageMetersPerUnit'),
            ('ReadJointState.outputs:sensorTime', 'PublishJointState.inputs:sensorTime'),
            ('OnPlaybackTick.outputs:tick', 'SubscribeJointState.inputs:execIn'),
            ('OnPlaybackTick.outputs:tick', 'PublishClock.inputs:execIn'),
            ('OnPlaybackTick.outputs:tick', 'ArticulationController.inputs:execIn'),
            ('Context.outputs:context', 'PublishJointState.inputs:context'),
            ('Context.outputs:context', 'SubscribeJointState.inputs:context'),
            ('Context.outputs:context', 'PublishClock.inputs:context'),
            ('ReadSimTime.outputs:simulationTime', 'PublishClock.inputs:timeStamp'),
            ('SubscribeJointState.outputs:jointNames', 'ArticulationController.inputs:jointNames'),
            ('SubscribeJointState.outputs:positionCommand',
             'ArticulationController.inputs:positionCommand'),
            ('SubscribeJointState.outputs:velocityCommand',
             'ArticulationController.inputs:velocityCommand'),
            ('SubscribeJointState.outputs:effortCommand',
             'ArticulationController.inputs:effortCommand'),
        ],
        og.Controller.Keys.SET_VALUES: [
            ('ArticulationController.inputs:robotPath', ARTICULATION),
            ('ReadJointState.inputs:prim', [usdrt.Sdf.Path(ARTICULATION)]),
            ('PublishJointState.inputs:topicName', 'isaac_joint_states'),
            ('SubscribeJointState.inputs:topicName', 'isaac_joint_commands'),
        ],
    },
)

# 2) 시작 자세: 관절 구동기 목표를 home으로 둬서, 제어기가 붙기 전에 다른 시뮬레이터와 같은 자세로 맞춘다
HOME = {'shoulder_pan_joint': 0.0, 'shoulder_lift_joint': -1.57, 'elbow_joint': 0.0,
        'wrist_1_joint': -1.57, 'wrist_2_joint': 0.0, 'wrist_3_joint': 0.0}


def set_home_targets(stage, robot_path):
    """관절 구동기 목표를 home으로 넣어, 제어기가 붙기 전에 자세를 맞춘다."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.GetName() in HOME and prim.IsA(UsdPhysics.RevoluteJoint):
            drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
            drive.CreateTargetPositionAttr().Set(math.degrees(HOME[prim.GetName()]))


def scale_drives(stage, robot_path, gain_scale, force_scale):
    """진단용(35-4): 구동기 강성·감쇠와 최대힘에 배율을 곱하고 원래 값을 기록한다."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.GetName() in HOME and prim.IsA(UsdPhysics.RevoluteJoint):
            drive = UsdPhysics.DriveAPI(prim, 'angular')
            k, d = drive.GetStiffnessAttr().Get(), drive.GetDampingAttr().Get()
            f = drive.GetMaxForceAttr().Get()
            if gain_scale != 1.0:
                drive.GetStiffnessAttr().Set(k * gain_scale)
                drive.GetDampingAttr().Set(d * gain_scale)
            if force_scale != 1.0:
                drive.GetMaxForceAttr().Set(f * force_scale)
            log(f'{prim.GetName()}: 강성 {k:g} 감쇠 {d:g} 최대힘 {f:g} → 배율 {gain_scale:g}·{force_scale:g}')


stage = omni.usd.get_context().get_stage()
set_home_targets(stage, ROBOT)
scale_drives(stage, ROBOT, args.gain_scale, args.force_scale)
log('시작 자세(home) 설정')

if args.realtime:   # 한 프레임 = 1/60 s(sim)이므로 60 Hz로 묶으면 sim 시간이 벽시계와 맞는다
    import carb
    carb.settings.get_settings().set('/app/runLoops/main/rateLimitEnabled', True)
    carb.settings.get_settings().set('/app/runLoops/main/rateLimitFrequency', 60)
app.update()
SimulationManager.setup_simulation(dt=1.0 / 60.0, device='cpu')
app_utils.play()
app.update()
log('시뮬레이션 재생 시작 (토픽 발행 중)')

frames, t_last, f_last = 0, time.time(), 0
t_start = time.time()
while app.is_running():
    app.update()
    frames += 1
    now = time.time()
    if now - t_last >= 10.0:
        log(f'{(frames - f_last) / (now - t_last):.1f} fps')
        t_last, f_last = now, frames
    if args.duration and now - t_start >= args.duration:
        break

log(f'종료: {frames} 프레임 / {time.time() - t_start:.0f} s')
app_utils.stop()
app.close()
