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

load_dotenv()

async def connect():
    opts = RobotClient.Options.with_api_key(
        api_key=os.environ['VIAM_API_KEY'],
        api_key_id=os.environ['VIAM_API_KEY_ID']
    )
    
    return await RobotClient.at_address('robot15-main.ag9khwy6jn.viam.cloud', opts)

async def pick_object(gripper: Gripper):
    grabbed = await gripper.grab()
    print(f"gripper-1 grab return value: {grabbed}")

    status = await gripper.is_holding_something()
    print(f"gripper-1 is_holding_something return value: {status}")

    if not status.is_holding_something:
        raise RuntimeError("gripper-1 failed to pick up object")

# point A, the arm's rest/start position
POINT_A = PoseInFrame(
    reference_frame="world",
    pose=Pose(
        x=574.9497435618739,
        y=-55.570324915597766,
        z=517.5931444491939,
        o_x=0.046534759760605664,
        o_y=-0.062078252583740126,
        o_z=-0.9969858608276104,
        theta=126.27567483203609,
    ),
)

async def move_to_start_pos(motion: Motion):
    success = await motion.move(component_name="arm-1", destination=POINT_A)
    print(f"move to start pos success: {success}")
    if not success:
        raise RuntimeError("arm-1 failed to move to start pos")

# point B, captured from the arm's end position with object held
POINT_B = PoseInFrame(
    reference_frame="world",
    pose=Pose(
        x=776.2768377518769,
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

async def place_object(gripper: Gripper):
    await gripper.open()
    status = await gripper.is_holding_something()
    print(f"gripper-1 is_holding_something after place: {status}")
    if status.is_holding_something:
        raise RuntimeError("gripper-1 still holding object after place")

async def main():
    async with await connect() as machine:
        print('Resources:')
        print(machine.resource_names)
        
        # arm-1
        arm_1 = Arm.from_robot(machine, "arm-1")
        arm_1_return_value = await arm_1.get_end_position()
        print(f"arm-1 get_end_position return value: {arm_1_return_value}")

        motion = Motion.from_robot(machine, "builtin")

        # go to start pos first
        await move_to_start_pos(motion)

        # gripper-1: pick object, verify it's held
        gripper_1 = Gripper.from_robot(machine, "gripper-1")
        await pick_object(gripper_1)

        # move to point B, then place
        await move_to_point_b(motion)
        await place_object(gripper_1)

        # cam-1
        cam_1 = Camera.from_robot(machine, "cam-1")
        cam_1_return_value = await cam_1.get_images()
        print(f"cam-1 get_images return value: {cam_1_return_value}")

        # table
        table = Gripper.from_robot(machine, "table")
        table_return_value = await table.is_moving()
        print(f"table is_moving return value: {table_return_value}")

        # pick-marker
        pick_marker = Gripper.from_robot(machine, "pick-marker")
        pick_marker_return_value = await pick_marker.is_moving()
        print(f"pick-marker is_moving return value: {pick_marker_return_value}")

        # place-marker
        place_marker = Gripper.from_robot(machine, "place-marker")
        place_marker_return_value = await place_marker.is_moving()
        print(f"place-marker is_moving return value: {place_marker_return_value}")

if __name__ == '__main__':
    asyncio.run(main())
