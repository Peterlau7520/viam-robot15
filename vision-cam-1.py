import asyncio
from viam.robot.client import RobotClient
from viam.services.vision import VisionClient

# Connect to your robot
robot = await RobotClient.at_address('robot15-main.ag9khwy6jn.viam.cloud', 'b633fcnkj15twiz7qbuu9rru2nxa2p1x')

machine = await connect()
    segmenter = VisionClient.from_robot(machine, "segmenter-1")

    objects = await segmenter.get_object_point_clouds("cam-1")
    for obj in objects:
        g = obj.geometries.geometries[0]          # bounding geometry of the segment
        c = g.center                               # center point in world coords (mm)
        print(f"{g.label}: x={c.x:.1f} y={c.y:.1f} z={c.z:.1f}")

    await machine.close()