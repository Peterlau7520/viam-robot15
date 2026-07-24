import asyncio
import os

from dotenv import load_dotenv
from viam.robot.client import RobotClient
from viam.components.arm import Arm
from viam.components.gripper import Gripper
from viam.components.camera import Camera
from viam.services.generic import Generic as GenericService
from viam.services.motion import Motion
from viam.proto.common import Pose, PoseInFrame

from viam.proto.component.arm import JointPositions
from viam.components.switch import Switch
from viam.services.motion import Motion
from viam.proto.common import PoseInFrame, Pose
from viam.services.vision import VisionClient

load_dotenv()

# point A, the arm's rest/start position
POINT_A = PoseInFrame(
    reference_frame="world",
    pose=Pose(
        x=474.9497435618739, #
        y=-55.570324915597766,# 
        z=517.5931444491939, #height
        o_x=0.046534759760605664,
        o_y=-0.062078252583740126,
        o_z=-0.9969858608276104,
        theta=126.27567483203609,
    ),
)

# point B, captured from the arm's end position with object held
POINT_B = PoseInFrame(
    reference_frame="world",
    pose=Pose(
        x=676.2768377518769,
        y=-7.987998161257907,
        z=215.29080505838482,
        o_x=0.042427363170471924,
        o_y=-0.04773083711889546,
        o_z=-0.9979587596901639,
        theta=125.90843267173628,
    ),
)

async def move_to_point_b(motion: Motion):
    success = await motion.move(component_name="arm-1", destination=POINT_B)
    print(f"move to point B success: {success}")
    if not success:
        raise RuntimeError("arm-1 failed to move to point B")
async def move_to_start_pos(motion: Motion):
    success = await motion.move(component_name="arm-1", destination=POINT_A)
    print(f"move to start pos success: {success}")
    if not success:
        raise RuntimeError("arm-1 failed to move to start pos")

async def connect():
    opts = RobotClient.Options.with_api_key(
        api_key=os.environ['VIAM_API_KEY'],
        api_key_id=os.environ['VIAM_API_KEY_ID']
    )
    
    return await RobotClient.at_address('robot15-main.ag9khwy6jn.viam.cloud', opts)

async def discover(
    machine,
    arm,
    point_b_joint_values=None,  # unused now; kept so existing callers still work
    camera_name="cam-1",
    tilt_joint=None,            # default: the second-to-last joint
    tilt_min=-35.0,
    tilt_max=35.0,
):
    """Scan for the object by tilting a single joint through its range while
    polling the segmenter. Every other joint stays put, so the search perimeter is
    limited to that one arc. The sweep is one continuous move; we stop the instant
    an object is detected and return its pose (in the camera frame).
    """
    start_values = list((await arm.get_joint_positions()).values)

    # default to the second-to-last joint (e.g. the wrist tilt on a 6-DOF arm)
    if tilt_joint is None:
        tilt_joint = len(start_values) - 2

    # move to the start of the sweep, fully settled (single move in flight)
    sweep_values = list(start_values)
    sweep_values[tilt_joint] = tilt_min
    await arm.move_to_joint_positions(JointPositions(values=sweep_values))

    # sweep to the far end as one continuous move, polling concurrently
    sweep_values[tilt_joint] = tilt_max
    move_task = asyncio.create_task(
        arm.move_to_joint_positions(JointPositions(values=sweep_values))
    )

    while not move_task.done():
        target = await detection(machine, camera_name)
        if target is None:
            # nothing seen yet — don't hammer the connection with a transform
            await asyncio.sleep(0.2)
            continue

        in_world = await machine.transform_pose(target, "world")
        if in_world is not None:
            pos = await arm.get_joint_positions()
            print(f"object found at tilt={pos.values[tilt_joint]:.1f}")
            await arm.stop()
            # cancel the in-flight sweep and retire it cleanly so it doesn't
            # surface later as an orphaned "task exception never retrieved"
            move_task.cancel()
            try:
                await move_task
            except (asyncio.CancelledError, Exception):
                pass
            return in_world

    await move_task
    return None

async def detection(machine, camera_name="cam-1", segmenter_name="segmenter-1"):
        segmenter = VisionClient.from_robot(machine, segmenter_name)

        # The segmenter returns detected objects already localized in 3D. Each
        # object carries a bounding geometry (the "boundaries" of the box) with a
        # center + dimensions, expressed in the CAMERA frame.
        objects = await segmenter.get_object_point_clouds(camera_name)

        if not objects:
            print("No objects detected. Make sure the camera is pointed at the box.")
            return

        print(f"Detected {len(objects)} object(s):\n")

        for i, obj in enumerate(objects):
            g = obj.geometries.geometries[0]  # bounding geometry of the segment
            c = g.center

            # Report the box's size (its boundaries) from the bounding geometry.
            shape = g.WhichOneof("geometry_type")
            if shape == "box":
                d = g.box.dims_mm
                size = f"box dims (mm): x={d.x:.1f}, y={d.y:.1f}, z={d.z:.1f}"
            elif shape == "sphere":
                size = f"sphere radius (mm): {g.sphere.radius_mm:.1f}"
            else:
                size = f"geometry type: {shape}"

            label = g.label or f"object-{i}"
            if "red" in label:
                print(f"Found red rectangle at x={c.x:.1f}, y={c.y:.1f}, z={c.z:.1f}")
                return PoseInFrame(
                    reference_frame=camera_name,
                    pose=Pose(
                        x=c.x,
                        y=c.y,
                        z=c.z,
                        o_x=0.0,
                        o_y=0.0,
                        o_z=-1.0,  # approach straight down (must be non-zero)
                        theta=0.0
                    )
                )

async def main():
    async with await connect() as machine:
        print('Resources:')
        print(machine.resource_names)
        gripper_1 = Gripper.from_robot(machine, "gripper-1")
        await gripper_1.open()
        motion = Motion.from_robot(machine, "builtin")

        # go to start pos first
        await move_to_start_pos(motion)
        
        # # arm-1
        arm_1 = Arm.from_robot(machine, "arm-1")
        arm_1_return_value = await arm_1.get_end_position()
        print(f"arm-1 get_end_position return value: {arm_1_return_value}")

        await move_to_point_b(motion)
        point_b_joint_values = list((await arm_1.get_joint_positions()).values)
        # await move_to_start_pos(motion)

        in_world = await discover(machine, arm_1, point_b_joint_values)
        if in_world is not None:
            print(f"object found at {in_world}")
            await motion.move(component_name="gripper-1", destination=in_world)
            #await gripper_1.grab()
            
            await gripper_1.grab()


        # await move_to_point_b(motion)

        await machine.close()

if __name__ == '__main__':
    asyncio.run(main())