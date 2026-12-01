import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial
import math
import time

class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        self.publisher = self.create_publisher(JointState, 'joint_states', 10)
        
        # --- DECLARE ROS2 PARAMETERS (Configurable via Launch or Command Line) ---
        self.declare_parameter('frequency', 0.063)
        self.declare_parameter('amplitude', 40.0)
        self.declare_parameter('midpoint', 85.0)
        self.declare_parameter('serial_port', '/dev/ttyUSB1')
        
        # Calibration Tool: Increase this value if your physical maps look squashed/flat.
        # It expands your point cloud spacing to offset structural servo deflection.
        self.declare_parameter('servo_stretch_factor', 1.15) 

        # Fetch parameter values
        freq = self.get_parameter('frequency').value
        amp = self.get_parameter('amplitude').value
        mid = self.get_parameter('midpoint').value
        port = self.get_parameter('serial_port').value
        self.stretch = self.get_parameter('servo_stretch_factor').value

        # Connect to Serial Port
        self.get_logger().info(f"Connecting to Arduino on {port}...")
        self.serial_port = serial.Serial(port, 115200, timeout=1)
        time.sleep(2) # Give Arduino time to reset
        
        # --- SYNCHRONIZED RUNTIME CONFIG SEND ---
        # Format payload string: "S,frequency,amplitude,midpoint\n"
        config_payload = f"S,{freq:.3f},{amp:.1f},{mid:.1f}\n"
        self.get_logger().info(f"Sending Configuration String: {config_payload.strip()}")
        self.serial_port.write(config_payload.encode('utf-8'))
        
        self.pc_start_time = self.get_clock().now()
        self.arduino_start_micros = None
        
        # Fast polling timer (100Hz)
        self.timer = self.create_timer(0.01, self.read_serial)

    def read_serial(self):
        while self.serial_port.in_waiting > 0:
            try:
                line = self.serial_port.readline().decode('utf-8').strip()
                if not line or ',' not in line:
                    continue
                
                parts = line.split(',')
                ard_micros = int(parts[0])
                angle_deg = float(parts[1])
                
                if self.arduino_start_micros is None:
                    self.arduino_start_micros = ard_micros
                    continue
                
                elapsed_seconds = (ard_micros - self.arduino_start_micros) / 1000000.0
                msg_stamp = self.pc_start_time + rclpy.duration.Duration(seconds=elapsed_seconds)

                # --- SQUASHED RECONSTRUCTION MULTIPLIER FIX ---
                # Multiply the relative offset angle by our stretch factor parameter
                mid_point_val = self.get_parameter('midpoint').value
                adjusted_deg = (angle_deg - mid_point_val) * self.stretch
                angle_rad = math.radians(adjusted_deg)

                # Build Joint State Message
                msg = JointState()
                msg.header.stamp = msg_stamp.to_msg()
                msg.name = ['servo_tilt_joint']
                msg.position = [angle_rad]
                
                self.publisher.publish(msg)
                
            except Exception as e:
                pass

def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
