from viam.robot.client import RobotClient
from viam.services.vision import VisionClient

# Connect to your robot
robot = await RobotClient.at_address('robot15-main.ag9khwy6jn.viam.cloud', 'b633fcnkj15twiz7qbuu9rru2nxa2p1x')

# Get the vision service
vision = VisionClient.from_robot(robot, "vision-1")

# Get detections from the configured camera
detections = await vision.get_detections_from_camera("cam-1")

# Process each detection
for detection in detections:
    # Class name like "square-red" or "rectangle-blue"
    shape_color = detection.class_name
    
    # Bounding box coordinates (x_min, y_min, x_max, y_max)
    bbox = detection.x_min, detection.y_min, detection.x_max, detection.y_max
    
    # Confidence score
    confidence = detection.confidence
    
    print(f"Detected {shape_color} at {bbox} with confidence {confidence}")

await robot.close()