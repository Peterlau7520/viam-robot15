import asyncio
import os

from dotenv import load_dotenv
from viam.robot.client import RobotClient
from viam.components.arm import Arm
from viam.components.gripper import Gripper
from viam.components.camera import Camera
from viam.services.generic import Generic as GenericService

from viam.proto.component.arm import JointPositions
from viam.components.switch import Switch
from viam.proto.common import PoseInFrame, Pose

load_dotenv()

async def connect():
    opts = RobotClient.Options.with_api_key(
        api_key=os.environ['VIAM_API_KEY'],
        api_key_id=os.environ['VIAM_API_KEY_ID']
    )
    
    return await RobotClient.at_address('robot15-main.ag9khwy6jn.viam.cloud', opts)

async def discover(arm):



    angle = -35.0
    while angle <= 35.0:
        # 1. ROTATE — set the pan joint, leave the others alone
        current = await arm.get_joint_positions()
        values = list(current.values)
        print("values",values)
        values[0] = angle
        await arm.move_to_joint_positions(JointPositions(values=values))

        # 2. WAIT — the arm returns before it has physically stopped
        # while await arm.is_moving():
        #     await asyncio.sleep(0.1)
        #await asyncio.sleep(0.5)   # let the wobble die down

        # # 3. LOOK — this is the "discover" part
        # detections = await detector.get_detections_from_camera("camera-1")
        # if any(d.confidence > 0.5 for d in detections):
        #     print(f"red object at {angle} degrees")
        #     break

        angle += 5.0

async def main():
    async with await connect() as machine:
        print('Resources:')
        print(machine.resource_names)

        start_switch = Switch.from_robot(machine, "start-position")
        num_positions, labels = await start_switch.get_number_of_positions()
        print(f"Positions: {num_positions}, Labels: {labels}")

        # Get current position
        position = await start_switch.get_position()
        print(f"Current position: {position}")
        # Cycle through all positions
        for pos in range(num_positions):
            await start_switch.set_position(pos)
            current = await start_switch.get_position()
            label = labels[pos] if labels else str(pos)
            print(f"Set to position {pos} ({label}), read back: {current}")
            

        
        # arm-1
        arm_1 = Arm.from_robot(machine, "arm-1")
        arm_1_return_value = await arm_1.get_end_position()
        print(f"arm-1 get_end_position return value: {arm_1_return_value}")

        end_switch = Switch.from_robot(machine, "end-position")
        num_positions, labels = await end_switch.get_number_of_positions()
        print(f"Positions: {num_positions}, Labels: {labels}")
        for pos in range(num_positions):
            await end_switch.set_position(pos)
            current = await end_switch.get_position()
            label = labels[pos] if labels else str(pos)
            print(f"Set to position {pos} ({label}), read back: {current}")
            



        # motion_service = MotionClient.from_robot(machine, "builtin")


        # destination = PoseInFrame(
        #     reference_frame="world",
        #     pose=Pose(x=300, y=200, z=400, o_x=0, o_y=0, o_z=-1, theta=0)

        # await motion_service.move(
        #     component_name="my-arm",
        #     destination=destination,
        # )
        # print("Arm moved to target pose")
        # )
        #await(discover(arm_1))


        # gripper-1
        # gripper_1 = Gripper.from_robot(machine, "gripper-1")
        # gripper_1_return_value = await gripper_1.is_moving()
        # print(f"gripper-1 is_moving return value: {gripper_1_return_value}")

        # # cam-1
        # cam_1 = Camera.from_robot(machine, "cam-1")
        # cam_1_return_value = await cam_1.get_images()
        # print(f"cam-1 get_images return value: {cam_1_return_value}")

        # # table
        # table = Gripper.from_robot(machine, "table")
        # table_return_value = await table.is_moving()
        # print(f"table is_moving return value: {table_return_value}")

        # pick-marker
        # pick_marker = Gripper.from_robot(machine, "pick-marker")
        # pick_marker_return_value = await pick_marker.is_moving()
        # print(f"pick-marker is_moving return value: {pick_marker_return_value}")

        # # place-marker
        # place_marker = Gripper.from_robot(machine, "place-marker")
        # place_marker_return_value = await place_marker.is_moving()
        # print(f"place-marker is_moving return value: {place_marker_return_value}")

if __name__ == '__main__':
    asyncio.run(main())
