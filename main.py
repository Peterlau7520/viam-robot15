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
from viam.services.motion import Motion
from viam.proto.common import PoseInFrame, Pose

load_dotenv()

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
    arm,
    detector=None,
    camera_name="cam-1",
    pan_joint=0,
    tilt_joint=1,
    pan_min=-35.0,
    pan_max=35.0,
    tilt_min=-15.0,
    tilt_max=15.0,
    tilt_step=10.0,
):
    """Raster/boustrophedon scan: sweep pan continuously at each tilt row,
    stepping tilt between rows, alternating sweep direction (no wasted travel).
    tilt_joint/tilt_min/tilt_max/tilt_step are placeholders — tune to your
    arm's actual kinematics and test conservatively given past overcurrent trips.
    """
    current = await arm.get_joint_positions()
    values = list(current.values)

    tilt = tilt_min
    pan_start, pan_end = pan_min, pan_max

    while tilt <= tilt_max:
        # move to this row's start corner first, fully settled (single move in flight)
        values[tilt_joint] = tilt
        values[pan_joint] = pan_start
        await arm.move_to_joint_positions(JointPositions(values=values))

        # sweep this row as one continuous move, polling concurrently
        values[pan_joint] = pan_end
        move_task = asyncio.create_task(
            arm.move_to_joint_positions(JointPositions(values=values))
        )

        while not move_task.done():
            # if detector:
            #     detections = await detector.get_detections_from_camera(camera_name)
            #     if any(d.confidence > 0.5 for d in detections):
            #         pos = await arm.get_joint_positions()
            #         print(f"red object at pan={pos.values[pan_joint]}, tilt={pos.values[tilt_joint]}")
            #         await arm.stop()
            #         return pos.values
            await asyncio.sleep(0.1)

        await move_task

        # next row: raster back the other direction, step tilt
        pan_start, pan_end = pan_end, pan_start
        tilt += tilt_step

    return None

async def main():
    async with await connect() as machine:
        print('Resources:')
        print(machine.resource_names)

        motion = Motion.from_robot(machine, "builtin")

        # go to start pos first
        await move_to_start_pos(motion)

        # start_switch = Switch.from_robot(machine, "start-position")
        # num_positions, labels = await start_switch.get_number_of_positions()
        # print(f"Positions: {num_positions}, Labels: {labels}")

        # # Get current position
        # position = await start_switch.get_position()
        # print(f"Current position: {position}")
        # # Cycle through all positions
        # for pos in range(num_positions):
        #     await start_switch.set_position(pos)
        #     current = await start_switch.get_position()
        #     label = labels[pos] if labels else str(pos)
        #     print(f"Set to position {pos} ({label}), read back: {current}")
            
        
        
        # # arm-1
        arm_1 = Arm.from_robot(machine, "arm-1")
        arm_1_return_value = await arm_1.get_end_position()
        print(f"arm-1 get_end_position return value: {arm_1_return_value}")

        await(discover(arm_1))

        await move_to_point_b(motion)

        # end_switch = Switch.from_robot(machine, "end-position")
        # num_positions, labels = await end_switch.get_number_of_positions()
        # print(f"Positions: {num_positions}, Labels: {labels}")
        # for pos in range(num_positions):
        #     await end_switch.set_position(pos)
        #     current = await end_switch.get_position()
        #     label = labels[pos] if labels else str(pos)
        #     print(f"Set to position {pos} ({label}), read back: {current}")
            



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
