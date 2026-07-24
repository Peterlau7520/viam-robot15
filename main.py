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
        x=574.9497435618739, #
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
    machine,
    arm,
    point_b_joint_values,
    detector=None,
    camera_name="cam-1",
    pan_joint=0,
    pan_min=-35.0,
    pan_max=35.0,
    rows=4,
):
    """Raster/boustrophedon scan: sweep pan continuously at each row, while every
    other joint is interpolated between the arm's current (start) configuration
    and point_b_joint_values. Since POINT_B sits lower than POINT_A, this rides
    the tilt/elbow/wrist down toward it row by row — last row lands exactly on
    POINT_B's configuration, so that pose is guaranteed to be covered by the scan.
    """
    start_values = list((await arm.get_joint_positions()).values)
    pan_start, pan_end = pan_min, pan_max

    for row in range(rows):
        t = row / (rows - 1) if rows > 1 else 0.0
        row_values = [
            s + (e - s) * t for s, e in zip(start_values, point_b_joint_values)
        ]

        # move to this row's start corner first, fully settled (single move in flight)
        row_values[pan_joint] = pan_start
        await arm.move_to_joint_positions(JointPositions(values=row_values))

        # sweep this row as one continuous move, polling concurrently
        row_values[pan_joint] = pan_end
        move_task = asyncio.create_task(
            arm.move_to_joint_positions(JointPositions(values=row_values))
        )

        while not move_task.done():
            vision = VisionClient.from_robot(machine, "vision-1")
            # Get detections from the configured camera
            detections = await vision.get_detections_from_camera("cam-1")
            # Process each detection
            # for detection in detections:
            #     # Class name like "square-red" or "rectangle-blue"
            #     shape_color = detection.class_name
            #     # Bounding box coordinates (x_min, y_min, x_max, y_max)
            #     bbox = detection.x_min, detection.y_min, detection.x_max, detection.y_max
                
            #     # Confidence score
            #     confidence = detection.confidence
            if any(d.confidence > 0.5 for d in detections):
                pos = await arm.get_joint_positions()
                print(f"red object at pan={pos.values[pan_joint]}, row={row}")
                await arm.stop()
                return pos.values
            #await asyncio.sleep(0.1)

        await move_task

        # next row: raster back the other direction
        pan_start, pan_end = pan_end, pan_start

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

        # capture point B's joint configuration once, then return to start,
        # so discover can scan the space between start pos and point B
        await move_to_point_b(motion)
        point_b_joint_values = list((await arm_1.get_joint_positions()).values)
        await move_to_start_pos(motion)

        await discover(machine, arm_1, point_b_joint_values)

        await move_to_point_b(motion)

        await machine.close()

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
