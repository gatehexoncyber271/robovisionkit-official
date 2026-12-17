from robovisionkit import RoboCamera, AIDetector, ArduinoBridge, PIDController, ArmKinematics

# 1. Start Zero-Lag Camera
cam = RoboCamera(source=0, width=640, height=480)

# 2. Initialize AI Tracker & PID Controller for smooth servo tracking
ai = AIDetector(model_name="yolov8n.pt")
pid_x = PIDController(kp=0.05, ki=0.001, kd=0.01, setpoint=320)

# 3. Auto-connect to Arduino/ESP32 (No manual port needed!)
robot = ArduinoBridge(auto_connect=True)

# 4. Calculate Robotic Arm Angles (Arm lengths: 10cm & 10cm)
arm = ArmKinematics(l1=10.0, l2=10.0)
theta1, theta2 = arm.solve_2dof(x=12.0, y=8.0)
print(f"Target Arm Angles -> Base: {theta1}°, Elbow: {theta2}°")

while True:
    frame = cam.get_frame()
    if frame is None:
        continue

    detections, annotated_frame = ai.track_objects(frame, target_classes=["person", "bottle"])
    
    if detections:
        obj_x, obj_y = detections[0]["center"]
        servo_adjustment = pid_x.compute(obj_x)
        robot.send_command(f"PAN:{servo_adjustment:.2f}")

    if not cam.show("RoboVisionKit Pro", annotated_frame):
        break

cam.release()
robot.close()
