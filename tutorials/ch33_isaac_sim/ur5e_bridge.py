"""33장: Isaac Sim에 UR5e와 카메라를 올리고 ROS 2 Bridge로 토픽을 연결한다.

Isaac Sim 컨테이너 안에서 실행한다 (run_isaac.sh가 불러 준다).
    ./python.sh /work/ur5e_bridge.py --duration 120

내보내는 토픽: /clock, /joint_states, /rgb, /camera_info
받는 토픽:     /joint_command (sensor_msgs/JointState, 위치 명령)
"""
import argparse
import time

T0 = time.time()
parser = argparse.ArgumentParser()
parser.add_argument('--duration', type=float, default=0.0, help='실행 시간(초), 0이면 끝날 때까지')
parser.add_argument('--width', type=int, default=640)
parser.add_argument('--height', type=int, default=480)
parser.add_argument('--no-camera', action='store_true')
parser.add_argument('--realtime', action='store_true', help='메인 루프를 60 Hz로 묶어 실시간처럼 돌림')
args, _ = parser.parse_known_args()


def log(msg):
    print(f'[ur5e_bridge {time.time() - T0:6.1f}s] {msg}', flush=True)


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
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

app_utils.enable_extension('isaacsim.ros2.bridge')
app.update()

ROBOT = '/ur5e'
CAMERA = '/World/Camera'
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
            ('PublishJointState.inputs:topicName', 'joint_states'),
            ('SubscribeJointState.inputs:topicName', 'joint_command'),
        ],
    },
)

# 2) 카메라: 로봇을 비스듬히 내려다보는 RGB 카메라 (camera_periodic.py 공식 예제 구성)
if not args.no_camera:
    stage = omni.usd.get_context().get_stage()
    cam = UsdGeom.Camera(stage.DefinePrim(CAMERA, 'Camera'))
    cam.GetFocalLengthAttr().Set(18.0)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(1.6, 1.2, 1.3), Gf.Vec3d(0.0, 0.0, 0.4), Gf.Vec3d(0, 0, 1))
    UsdGeom.Xformable(cam).AddTransformOp().Set(view.GetInverse())
    og.Controller.edit(
        {'graph_path': '/CameraGraph', 'evaluator_name': 'execution'},
        {
            og.Controller.Keys.CREATE_NODES: [
                ('OnPlaybackTick', 'omni.graph.action.OnPlaybackTick'),
                ('RenderProduct', 'isaacsim.core.nodes.IsaacCreateRenderProduct'),
                ('Rgb', 'isaacsim.ros2.bridge.ROS2CameraHelper'),
                ('Info', 'isaacsim.ros2.bridge.ROS2CameraInfoHelper'),
            ],
            og.Controller.Keys.CONNECT: [
                ('OnPlaybackTick.outputs:tick', 'RenderProduct.inputs:execIn'),
                ('RenderProduct.outputs:execOut', 'Rgb.inputs:execIn'),
                ('RenderProduct.outputs:execOut', 'Info.inputs:execIn'),
                ('RenderProduct.outputs:renderProductPath', 'Rgb.inputs:renderProductPath'),
                ('RenderProduct.outputs:renderProductPath', 'Info.inputs:renderProductPath'),
            ],
            og.Controller.Keys.SET_VALUES: [
                ('RenderProduct.inputs:cameraPrim', [usdrt.Sdf.Path(CAMERA)]),
                ('RenderProduct.inputs:width', args.width),
                ('RenderProduct.inputs:height', args.height),
                ('Rgb.inputs:frameId', 'sim_camera'),
                ('Rgb.inputs:topicName', 'rgb'),
                ('Rgb.inputs:type', 'rgb'),
                ('Info.inputs:frameId', 'sim_camera'),
                ('Info.inputs:topicName', 'camera_info'),
            ],
        },
    )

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
